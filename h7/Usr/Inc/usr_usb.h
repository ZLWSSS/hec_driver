#ifndef USB2CAN_USB_H_
#define USB2CAN_USB_H_

#include "usbd_custom_hid_if.h"
#include "usr_spi.h"

#define USB_CMD_SIZE 376u
#define USB_DATA_SIZE 512u

// Keep the USB slot offsets used by chassis.py.
typedef struct {
    WheelCommand command;
    uint8_t reserved[96];
    uint32_t magic;
} USB_CMD_TypeDef;

typedef struct {
    SPI_DATA_TypeDef feedback;
    uint8_t reserved[92];
} USB_DATA_TypeDef;

typedef struct {
    USB_CMD_TypeDef chip[CHIP_NUMBERS];
    uint8_t reserved[124];
    uint32_t checksum;
} USB_CMD_PACK;

typedef struct {
    USB_DATA_TypeDef chip[CHIP_NUMBERS];
    uint8_t reserved[168];
    uint32_t magic, checksum;
} USB_DATA_PACK;

_Static_assert(sizeof(USB_CMD_TypeDef) == 124 && sizeof(USB_CMD_PACK) == USB_CMD_SIZE,
               "USB command layout");
_Static_assert(sizeof(USB_DATA_TypeDef) == 168 && sizeof(USB_DATA_PACK) == USB_DATA_SIZE,
               "USB feedback layout");

typedef struct {
    USB_CMD_PACK cmd;
    USB_DATA_PACK data;
} USB_PROTOCAL_TypeDef;

USB_PROTOCAL_TypeDef *get_usb_handle(void);

#endif
