#include "radio.h"
#include "usb.h"
#include <stdio.h>
#include <stdlib.h>

uint8_t rx_address[5] = {
    0x6A, 0x65, 0x6C, 0x6C, 0x79 // jelly
};
uint8_t tx_address[5] = {
    0x6A, 0x65, 0x6C, 0x6C, 0x79 // jelly
};

uint8_t NRF_ReadRegister(uint8_t reg) {
    uint8_t command = reg & 0x1F;
    uint8_t value = 0;

    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_15, GPIO_PIN_RESET);
    HAL_SPI_Transmit(&hspi3, &command, 1, HAL_MAX_DELAY);
    HAL_SPI_Receive(&hspi3, &value, 1, HAL_MAX_DELAY);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_15, GPIO_PIN_SET);

    return value;
}

void NRF_WriteRegister(uint8_t reg, uint8_t value) {
    uint8_t buffer[2] = {
        (reg & 0x1F) | 0x20, value
    };

    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_15, GPIO_PIN_RESET);
    HAL_SPI_Transmit(&hspi3, buffer, 2, HAL_MAX_DELAY);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_15, GPIO_PIN_SET);
}

static void NRF_ClearInterrupts(void) {
    NRF_WriteRegister(0x07, 0x70); /* RX_DR, TX_DS, MAX_RT clear on write-1. */
}

void NRF_WriteRegisterBytes(uint8_t reg, uint8_t *data, uint8_t length) {
    uint8_t command = (reg & 0x1F) | 0x20;

    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_15, GPIO_PIN_RESET);
    HAL_SPI_Transmit(&hspi3, &command, 1, HAL_MAX_DELAY);
    HAL_SPI_Transmit(&hspi3, data, length, HAL_MAX_DELAY);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_15, GPIO_PIN_SET);
}

void NRF_ReadPayload(uint8_t *buffer, uint8_t length) {
    uint8_t command = 0x61; // receive RX

    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_15, GPIO_PIN_RESET);
    HAL_SPI_Transmit(&hspi3, &command, 1, HAL_MAX_DELAY);
    HAL_SPI_Receive(&hspi3, buffer, length, HAL_MAX_DELAY);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_15, GPIO_PIN_SET);
}

void NRF_WritePayload(uint8_t *buffer, uint8_t length) {
    uint8_t command = 0xA0; // write TX

    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_15, GPIO_PIN_RESET);
    HAL_SPI_Transmit(&hspi3, &command, 1, HAL_MAX_DELAY);
    HAL_SPI_Transmit(&hspi3, buffer, length, HAL_MAX_DELAY);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_15, GPIO_PIN_SET);
}

void NRF_Transmit(uint8_t *buffer, uint8_t length) {
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_3, GPIO_PIN_RESET);

    NRF_ClearInterrupts();
    NRF_WritePayload(buffer, length);

    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_3, GPIO_PIN_SET);
    HAL_Delay(1);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_3, GPIO_PIN_RESET);

    char print_buffer[35];
    size_t pos = 0;

    for (size_t i = 0; i < 16; ++i) {
        pos += snprintf(print_buffer + pos, sizeof print_buffer - pos, "%02X", (unsigned)buffer[i]);
    }

    snprintf(print_buffer + pos, sizeof print_buffer - pos, "\r\n");
    debug_print(print_buffer);
}

uint8_t NRF_WaitForTX(void) {
    uint8_t status;

    do {
        status = NRF_ReadRegister(0x07);
    } while (!(status & (1 << 5)) && !(status & (1 << 4)));

    NRF_ClearInterrupts();

    return (status & (1 << 5)) != 0;
}

void NRF_ConfigureReceiver() {
    NRF_WriteRegister(0x00, 0x0F);
    NRF_WriteRegister(0x01, 0x01);
    NRF_WriteRegister(0x02, 0x01);
    NRF_WriteRegister(0x03, 0x03);
    NRF_WriteRegister(0x04, 0x23);
    NRF_WriteRegister(0x05, 0x4C);
    NRF_WriteRegister(0x06, 0x06);
    NRF_WriteRegisterBytes(0x0A, rx_address, sizeof(rx_address));
    NRF_WriteRegister(0x11, 0x10);
    NRF_ClearInterrupts();
}

void NRF_ConfigureTransmitter() {
    NRF_WriteRegister(0x00, 0x0E); // TX mode
    NRF_WriteRegister(0x01, 0x01);
    NRF_WriteRegister(0x03, 0x03);
    NRF_WriteRegister(0x04, 0x23);
    NRF_WriteRegister(0x05, 0x4C);
    NRF_WriteRegister(0x06, 0x06);
    NRF_WriteRegisterBytes(0x0A, rx_address, sizeof(rx_address));
    NRF_WriteRegisterBytes(0x10, tx_address, sizeof(tx_address));
}

void Configure_Radio(uint8_t mode) {
    if (mode == RX_MODE) {
        NRF_ConfigureReceiver();
    } else if (mode == TX_MODE) {
        NRF_ConfigureTransmitter();
    }
}

static uint8_t NRF_ReadStatus(void) {
    uint8_t command = 0xFF; /* NOP returns STATUS without changing the radio. */
    uint8_t status = 0;
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_15, GPIO_PIN_RESET);
    HAL_SPI_TransmitReceive(&hspi3, &command, &status, 1, 100);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_15, GPIO_PIN_SET);
    return status;
}

uint32_t num_packets = 0;
uint8_t tx_payload[16];
void NRF_GenerateRandomPayload(void) {
    num_packets++;

    tx_payload[0] = (uint8_t)(num_packets >> 24);
    tx_payload[1] = (uint8_t)(num_packets >> 16);
    tx_payload[2] = (uint8_t)(num_packets >> 8);
    tx_payload[3] = (uint8_t)(num_packets);

    for (int i = 0; i < 12; i++) {
        tx_payload[i + 4] = (uint8_t)(rand() % 256);
    }
}

void Run_Radio(uint8_t mode) {
    if (mode == RX_MODE) {
        uint8_t status = NRF_ReadStatus();
        if ((status & 0x40U) != 0U) { // RX_DR
            while ((NRF_ReadRegister(0x17) & 0x01U) == 0U) { // RX FIFO not empty
                uint8_t payload[16];
                char line[56];
                NRF_ReadPayload(payload, sizeof(payload));
                int n = snprintf(line, sizeof(line), "RX:");
                for (uint8_t i = 0; i < sizeof(payload) && n < (int)sizeof(line) - 4; ++i) {
                n += snprintf(line + n, sizeof(line) - (size_t)n, " %02X", payload[i]);
                }
                snprintf(line + n, sizeof(line) - (size_t)n, "\r\n");
                debug_print(line);
            }
            NRF_ClearInterrupts();
        }
    } else if (mode == TX_MODE) {
        NRF_GenerateRandomPayload();
        NRF_Transmit(tx_payload, 16);

        HAL_Delay(500);
    }
}
#include "radio.h"
#include "usb.h"
#include <stdio.h>
#include <stdlib.h>

