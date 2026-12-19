#ifndef USB2CAN_H7_
#define USB2CAN_H7_

#include "usr_usb.h"

#define H7_RUN 1
#define H7_STOP 0

typedef struct {
    SPI_PROTOCAL_TypeDef *g474_chips[CHIP_NUMBERS];
    USB_PROTOCAL_TypeDef *h7_usb;
    uint8_t (*receive_usb_cmd)(uint8_t *buf);
    volatile uint8_t run;
    volatile uint32_t hit_miss;
} H7_Board_TypeDef;

void init_h7_board(void);
H7_Board_TypeDef *get_h7_board(void);
void send_data(void);

#endif
