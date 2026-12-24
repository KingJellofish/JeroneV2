#include "gps.h"
#include "usb.h"
#include <inttypes.h>
#include <stdio.h>
#include <string.h>

uint8_t gps_rx_buffer[GPS_RX_BUFFER_SIZE];
volatile uint8_t gps_rx_ready = 0;
volatile uint16_t gps_rx_size = 0;
volatile uint32_t gps_uart_error = 0;
uint8_t test_byte;

uint8_t gps_config_payload[] = {
    // VALSET header
    0x00, // Version
    0x01, // Layers: RAM
    0x00, 0x00, //  Reserved

    // CFG-UART1OUTPROT-UBX = 1
    0x01, 0x00, 0x74, 0x10,
    0x01, // true

    // CFG-MSGOUT-UBX_NAV_PVT_UART1 = 1
    0x07, 0x00, 0x91, 0x20,
    0x01 // true
};

HAL_StatusTypeDef gps_status;

volatile uint32_t gps_error_count = 0;
volatile uint32_t gps_bytes_total = 0;
volatile uint16_t gps_last_rx_size = 0;
volatile HAL_StatusTypeDef gps_rx_start_status = HAL_ERROR;

HAL_StatusTypeDef GPS_StartRx(void) {
    HAL_StatusTypeDef status = HAL_UARTEx_ReceiveToIdle_DMA(&huart6, gps_rx_buffer, GPS_RX_BUFFER_SIZE);
    if (status == HAL_OK) {
        __HAL_DMA_DISABLE_IT(&hdma_usart6_rx, DMA_IT_HT);
    }
    gps_rx_start_status = status;
    return status;
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size) {
    if (huart->Instance == USART6) {
        gps_rx_size = Size;
        gps_last_rx_size = Size;
        gps_bytes_total += Size;
        gps_rx_ready = 1;
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == USART6) {
        // gps_uart_error = HAL_UART_GetError(huart);
        gps_uart_error |= HAL_UART_GetError(huart);
        gps_error_count++;
        GPS_StartRx();
    }
}

HAL_StatusTypeDef Send_UBX_Frame(const uint8_t *payload, uint16_t payload_len) {
    if (payload_len > MAX_UBX_PAYLOAD) {
        return HAL_ERROR;
    }

    uint8_t frame[2 + 1 + 1 + 2 + MAX_UBX_PAYLOAD + 2];

    uint16_t i = 0;

    // Synchronization characters
    frame[i++] = 0xB5;
    frame[i++] = 0x62;

    // Class and ID: UBX-CFG-VALSET
    frame[i++] = 0x06;
    frame[i++] = 0x8A;

    // Payload length (little-endian)
    frame[i++] = payload_len & 0xFF;
    frame[i++] = (payload_len >> 8) & 0xFF;

    // Payload
    for (uint16_t j = 0; j < payload_len; j++) {
        frame[i++] = payload[j];
    }

    // Calculate UBX checksum
    uint8_t ck_a = 0;
    uint8_t ck_b = 0;

    // Checksum covers class, ID, length, and payload.
    // It excludes the two synchronization bytes.
    for (uint16_t j = 2; j < i; j++) {
        ck_a += frame[j];
        ck_b += ck_a;
    }

    frame[i++] = ck_a;
    frame[i++] = ck_b;

    return HAL_UART_Transmit(&huart6, frame, i, 1000);
}

void Configure_GPS() {
    gps_status = Send_UBX_Frame(gps_config_payload, sizeof(gps_config_payload));
}

void Run_GPS() {
    if (gps_rx_ready) {
        uint16_t size;

        __disable_irq();
        size = gps_rx_size;
        gps_rx_ready = 0;
        __enable_irq();

        char buffer[GPS_RX_BUFFER_SIZE + 1];

        memcpy(buffer, gps_rx_buffer, size);
        buffer[size] = '\0';

        GPS_StartRx();

        debug_print(buffer);
    }
    /*
    static uint32_t last_status_tick = 0;
    if (HAL_GetTick() - last_status_tick >= 1000) {
        last_status_tick = HAL_GetTick();

        uint32_t err_bits, err_count;
        __disable_irq();
        err_bits = gps_uart_error;
        err_count = gps_error_count;
        gps_uart_error = 0;
        __enable_irq();

        char status_buffer[160];
        snprintf(status_buffer, sizeof(status_buffer),
                "\r\n[GPS] bytes:%" PRIu32 " | errors:%" PRIu32
                " err:0x%02" PRIX32 " | rx_start:%d uart_state:0x%02X"
                " uart_err:0x%02" PRIX32 " dma_left:%lu last_chunk:%u tx:%d\r\n",
                gps_bytes_total, err_count, err_bits,
                (int)gps_rx_start_status,
                (unsigned int)HAL_UART_GetState(&huart6),
                (uint32_t)HAL_UART_GetError(&huart6),
                (unsigned long)__HAL_DMA_GET_COUNTER(huart6.hdmarx),
                (unsigned int)gps_last_rx_size, (int)gps_status);
        debug_print(status_buffer);
    }
    */
}
#include "gps.h"
#include "usb.h"
#include <inttypes.h>
#include <stdio.h>
#include <string.h>

