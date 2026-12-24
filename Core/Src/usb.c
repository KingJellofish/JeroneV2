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

// Bytes arrive in the USB interrupt and are collected here until a full line is in.
static char rx_line[64];
static size_t rx_len = 0;
static char rx_command[64];
static volatile bool rx_ready = false;

// Called from CDC_Receive_FS (interrupt), so keep it short and don't print here.
void USB_CommandReceived(const uint8_t *data, uint32_t len) {
    for (uint32_t i = 0; i < len; i++) {
        char c = (char)data[i];

        if (c == '\n' || c == '\r') {
            if (rx_len > 0) {
                rx_line[rx_len] = '\0';
                memcpy(rx_command, rx_line, rx_len + 1); // the newest command wins
                rx_ready = true;
                rx_len = 0;
            }
        } else if (rx_len < sizeof(rx_line) - 1) {
            rx_line[rx_len++] = c;
        }
    }
}

// Copies the latest line from the laptop into out. Returns false if there is none.
bool receive_command(char *out, size_t size) {
    if (!rx_ready) {
        return false;
    }

    __disable_irq(); // so the interrupt can't change the text halfway through the copy
    strncpy(out, rx_command, size - 1);
    out[size - 1] = '\0';
    rx_ready = false;
    __enable_irq();

    return true;
}

#include "usb.h"
#include "usb_device.h"
#include "usbd_cdc_if.h"
#include <string.h>

