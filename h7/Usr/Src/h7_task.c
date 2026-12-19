#include "h7_task.h"
#include "stm32h7xx_ll_gpio.h"
#include <string.h>

extern USBD_HandleTypeDef hUsbDeviceHS;
static H7_Board_TypeDef h7_board;
static WheelCommand pending[CHIP_NUMBERS];
static SPI_DATA_TypeDef wheel_data[CHIP_NUMBERS];
static volatile uint8_t receive_flag;

static uint32_t checksum(const void *buf, size_t bytes)
{
    const uint8_t *p = buf;
    uint32_t sum = 0;
    for (size_t i = 0; i < bytes; i += 4) {
        uint32_t word;
        memcpy(&word, p + i, sizeof word);
        sum ^= word;
    }
    return sum;
}

static uint8_t Receive_Usb_Cmd(uint8_t *buf)
{
    USB_CMD_PACK *in = &h7_board.h7_usb->cmd;
    memcpy(in, buf, sizeof *in);
    if (checksum(in, sizeof *in) != 0) return 0;
    for (unsigned i = 0; i < CHIP_NUMBERS; ++i)
        if (in->chip[i].magic != SWERVE_MAGIC) return 0;

    // TIM1 can preempt USB. Publish both commands together, outside DMA buffers.
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    for (unsigned i = 0; i < CHIP_NUMBERS; ++i)
        pending[i] = in->chip[i].command;
    __set_PRIMASK(mask);
    return 1;
}

static void Send_Spi_Cmd_DMA(void)
{
    for (unsigned i = 0; i < CHIP_NUMBERS; ++i) {
        SPI_PROTOCAL_TypeDef *chip = h7_board.g474_chips[i];
        if (HAL_SPI_GetState(chip->Spi_Channel) != HAL_SPI_STATE_READY) continue;
        chip->tx.command = pending[i];
        chip->tx.magic = SWERVE_MAGIC;
        chip->tx.checksum = checksum(&chip->tx, offsetof(SPI_CMD_TypeDef, checksum));
        LL_GPIO_ResetOutputPin(chip->SPI_CS_Port, chip->SPI_CS_Pin);
        if (HAL_SPI_TransmitReceive_DMA(chip->Spi_Channel, (uint8_t *)&chip->tx,
                                        (uint8_t *)&chip->rx, SPI_DATA_SIZE) != HAL_OK)
            LL_GPIO_SetOutputPin(chip->SPI_CS_Port, chip->SPI_CS_Pin);
    }
}

void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi)
{
    if (hspi != &hspi3 && hspi != &hspi1) return;
    unsigned i = hspi == &hspi3 ? 0 : 1;
    SPI_PROTOCAL_TypeDef *chip = h7_board.g474_chips[i];
    LL_GPIO_SetOutputPin(chip->SPI_CS_Port, chip->SPI_CS_Pin);
    if (chip->rx.magic != SWERVE_MAGIC || checksum(&chip->rx, sizeof chip->rx)) return;
    wheel_data[i] = chip->rx;
    receive_flag |= 1u << i;
}

static void Pack_Usb_Data(USB_DATA_PACK *out)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    // A missing link must never look like a fresh G474 response.
    for (unsigned i = 0; i < CHIP_NUMBERS; ++i) {
        if (receive_flag & (1u << i))
            out->chip[i].feedback = wheel_data[i];
        else
            memset(&out->chip[i].feedback, 0, sizeof(SPI_DATA_TypeDef));
    }
    receive_flag = 0;
    __set_PRIMASK(mask);
    out->magic = SWERVE_MAGIC;
    out->checksum = checksum(out, offsetof(USB_DATA_PACK, checksum));
}

void send_data(void)
{
    if (!h7_board.run || !receive_flag) return;
    USBD_CUSTOM_HID_HandleTypeDef *hid = hUsbDeviceHS.pClassData;
    if (!hid || hid->state != CUSTOM_HID_IDLE) return;
    USB_DATA_PACK *out = &h7_board.h7_usb->data;
    Pack_Usb_Data(out);
    USBD_CUSTOM_HID_SendReport(&hUsbDeviceHS, (uint8_t *)out, sizeof *out);
}

void init_h7_board(void)
{
    init_spi_protocals();
    h7_board.h7_usb = get_usb_handle();
    for (unsigned i = 0; i < CHIP_NUMBERS; ++i)
        h7_board.g474_chips[i] = get_spi_protocal(i);
    h7_board.receive_usb_cmd = Receive_Usb_Cmd;
    h7_board.hit_miss = 10;
    set_h7board_usb();
}

H7_Board_TypeDef *get_h7_board(void)
{
    return &h7_board;
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (h7_board.run) {
        Send_Spi_Cmd_DMA();
        h7_board.hit_miss++;
    }
}
