#include "usr_usb.h"

USB_PROTOCAL_TypeDef *get_usb_handle(void)
{
    static USB_PROTOCAL_TypeDef usb;
    return &usb;
}
