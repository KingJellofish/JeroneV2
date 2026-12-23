#include "usb.h"
#include "usb_device.h"
#include "usbd_cdc_if.h"
#include <string.h>

extern USBD_HandleTypeDef hUsbDeviceFS;

void debug_print(const char* message) {
    static uint8_t tx_buf[256];
    USBD_CDC_HandleTypeDef *hcdc = (USBD_CDC_HandleTypeDef*)hUsbDeviceFS.pClassData;
    uint32_t start = HAL_GetTick();

    if (hcdc == NULL) {
        return;
    }
    while (hcdc->TxState != 0) {
        if (HAL_GetTick() - start > 20) {
        return;
        }
    }

    size_t len = strlen(message);
    if (len > sizeof(tx_buf)) {
        len = sizeof(tx_buf);
    }
    memcpy(tx_buf, message, len);
    CDC_Transmit_FS(tx_buf, (uint16_t)len);
}
#include "usb.h"
#include "usb_device.h"
#include "usbd_cdc_if.h"
#include <string.h>

