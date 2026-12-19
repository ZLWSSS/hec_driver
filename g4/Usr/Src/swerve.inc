// Included in G474_Motor.c only for the four-wheel build.
// One outstanding expedited SDO per bus. Node 1 drives, node 2 steers.
#define SWR_MAGIC 0x31525753u
#include "wheel_sdo.h"
#include "wheel_zero.h"

static Request request;
static Report report = {SWR_MAGIC};
static uint32_t updated;
static volatile uint8_t led_active;
// Match the original DMA-accessible CCM alias. Both directions clock 76 bytes.
static MOTOR_DATAs_U rx_dma __attribute__((section(".CCM_RAM_Data")));
static MOTOR_DATAs_U tx_dma __attribute__((section(".CCM_RAM_Data")));

void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *spi)
{
    SPI_CMD_TypeDef cmd;
    memcpy(&cmd, &rx_dma, sizeof cmd);
    if (cmd.flag_cmd[0] == SWR_MAGIC &&
        data_checksum((uint32_t *)&cmd, SPI_CMD_CHK_SIZE) == cmd.checksum_rx_message) {
        Request next;
        memcpy(&next, cmd.motor_cmd, sizeof next);
        if (next.seq != request.seq) updated = HAL_GetTick();
        request = next;
        led_active = 1;
        if (++tick_count == tick_count_times) {
            tick_count = 0;
            LL_GPIO_TogglePin(GPIOA, LED_1_Pin | LED_2_Pin);
        }
    }
    memcpy(&tx_dma, &report, sizeof report);
    tx_dma.spi_data.checksum_tx_message = data_checksum((uint32_t *)&tx_dma, SPI_DATA_CHK_SIZE);
    HAL_SPI_TransmitReceive_DMA(spi, tx_dma.spi_data_buff, rx_dma.spi_data_buff, SPI_DATA_SIZE);
}

void swerve_run(void)
{
    FDCAN_HandleTypeDef *can[] = {&hfdcan1, &hfdcan2};
    Bus bus[2] = {0};
    int32_t expected[2] = {0};
    Report local = {SWR_MAGIC};
    HAL_GPIO_WritePin(FDCAN1_STB_GPIO_Port, FDCAN1_STB_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(FDCAN2_STB_GPIO_Port, FDCAN2_STB_Pin, GPIO_PIN_RESET);
    for (int i = 0; i < 2; ++i) {
        HAL_FDCAN_ConfigGlobalFilter(can[i], FDCAN_ACCEPT_IN_RX_FIFO0, FDCAN_REJECT,
                                     FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE);
        HAL_FDCAN_Start(can[i]);
    }
    HAL_SPI_TransmitReceive_DMA(&hspi1, tx_dma.spi_data_buff, rx_dma.spi_data_buff, SPI_DATA_SIZE);
    for (;;) {
        __disable_irq();
        Request cmd = request;
        uint32_t age = HAL_GetTick() - updated;
        if (led_active && age >= 150) {
            led_active = 0;
            tick_count = 0;
            LL_GPIO_SetOutputPin(GPIOA, LED_1_Pin | LED_2_Pin);
        }
        __enable_irq();
        local.seq = cmd.seq;
        for (int i = 0; i < 2; ++i) {
            // Only a fresh CHECK -> APPLY transition can write a zero.
            // Repeated USB/SPI frames retain the result until the host clears it.
            if (age >= 150 || (cmd.enable != ZERO_CHECK+i && cmd.enable != ZERO_APPLY+i))
                local.zero[i] = Z_IDLE;
            else if (cmd.enable == ZERO_CHECK+i && local.zero[i] == Z_IDLE &&
                     bus[0].step <= READ_SPEED && bus[1].step <= READ_SPEED) {
                expected[i] = cmd.target[i].angle;
                local.zero[i] = Z_ARMED;
            } else if (cmd.enable == ZERO_APPLY+i && local.zero[i] == Z_ARMED &&
                       !bus[i].waiting && bus[i].step == READ_POS) {
                local.zero[i] = cmd.target[i].angle == expected[i] && !cmd.target[i].speed &&
                                local.wheel[i].speed >= -112 && local.wheel[i].speed <= 112
                              ? zero_position(can[i], expected[i]) : Z_MOVED;
            }
            // Bit 0 enables both buses. Bits 1/2 allow each steering axis to
            // keep tracking while rolling is zero (alignment or end-stop swap).
            int enabled = (cmd.enable & 1u) && cmd.enable <= 7 && age < 150;
            int roll = age < 150 && (cmd.enable == ROLL_IDLE || cmd.enable == ROLL_RUN);
            if (roll) enabled = cmd.enable == ROLL_RUN;
            int park = !cmd.target[i].speed && !(cmd.enable & (2u << i));
            poll_wheel(can[i], &bus[i], &local.wheel[i], cmd.target[i],
                       enabled, park, HAL_GetTick(), roll);
            local.holding[i] = 0; // Legacy drive position-hold flag in SPI report.
            local.steer_mode[i] = !bus[i].roll && local.wheel[i].ready ? 1 : 0;
            // Roll-only telemetry uses the otherwise spare word for node 2 status.
            local.torque_pct[i] = bus[i].roll ? bus[i].steer_status : 0;
        }
        __disable_irq();
        report = local;
        __enable_irq();
    }
}
