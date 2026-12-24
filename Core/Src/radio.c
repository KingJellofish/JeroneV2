#include "radio.h"
#include "usb.h"
#include "motor.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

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
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_3, GPIO_PIN_RESET); /* CE low: registers are set in standby */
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
    HAL_Delay(5); /* crystal start-up after PWR_UP */
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_3, GPIO_PIN_SET); /* CE high: start listening */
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

/* ---- Bring-up diagnostics: is the nRF24L01+ answering, with or without RF? ---- */

static char probe_line[160];
static uint32_t rpd_hits = 0;   /* loop passes that saw a carrier (RPD, about -64 dBm or stronger) */
static uint32_t rx_packets = 0;

/* Level on MISO (PC11) with the internal pull-up, then the pull-down:
   H/L = the pin is driven, Z = it only follows the pulls (nothing driving it). */
static char NRF_MisoState(void) {
    MODIFY_REG(GPIOC->PUPDR, GPIO_PUPDR_PUPD11, GPIO_PUPDR_PUPD11_0);
    HAL_Delay(1);
    GPIO_PinState up = HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_11);
    MODIFY_REG(GPIOC->PUPDR, GPIO_PUPDR_PUPD11, GPIO_PUPDR_PUPD11_1);
    HAL_Delay(1);
    GPIO_PinState down = HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_11);
    MODIFY_REG(GPIOC->PUPDR, GPIO_PUPDR_PUPD11, 0);

    if (up == GPIO_PIN_SET && down == GPIO_PIN_RESET) return 'Z';
    if (up == GPIO_PIN_SET && down == GPIO_PIN_SET) return 'H';
    if (up == GPIO_PIN_RESET && down == GPIO_PIN_RESET) return 'L';
    return '?';
}

/* Tests the SPI link only, so it needs no radio signal. Returns 1 if the chip answers.
   Call before Configure_Radio(): it overwrites RF_CH, which Configure_Radio() then sets. */
uint8_t NRF_Probe(void) {
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_3, GPIO_PIN_RESET);  /* CE low */
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_15, GPIO_PIN_SET);   /* CSN high */

    /* A healthy chip releases MISO while CSN is high. When CSN falls it drives out
       STATUS bit 7, which is always 0, even before any clock arrives. */
    char idle = NRF_MisoState();
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_15, GPIO_PIN_RESET);
    char selected = NRF_MisoState();
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_15, GPIO_PIN_SET);

    uint8_t status = NRF_ReadStatus();
    uint8_t aw = NRF_ReadRegister(0x03);
    NRF_WriteRegister(0x05, 0x2A);
    uint8_t first = NRF_ReadRegister(0x05);
    NRF_WriteRegister(0x05, 0x55);
    uint8_t second = NRF_ReadRegister(0x05);
    uint8_t ok = (first == 0x2A && second == 0x55);

    snprintf(probe_line, sizeof probe_line,
             "[NRF] probe %s | MISO idle:%c selected:%c (want Z,L) status:%02X aw:%02X wrote 2A,55 read %02X,%02X",
             ok ? "OK" : "FAIL", idle, selected, status, aw, first, second);
    return ok;
}

/* Once a second, so the result shows up even if the port is opened late. */
static void NRF_PrintReport(void) {
    static uint32_t last = 0;
    char line[128];

    if (HAL_GetTick() - last < 1000U) return;
    last = HAL_GetTick();

    debug_print(probe_line);
    snprintf(line, sizeof line,
             "\r\n[NRF] cfg:%02X ch:%02X rf:%02X pw:%02X status:%02X fifo:%02X CE:%d IRQ:%d carrier:%lu packets:%lu\r\n",
             NRF_ReadRegister(0x00), NRF_ReadRegister(0x05), NRF_ReadRegister(0x06),
             NRF_ReadRegister(0x11), NRF_ReadStatus(), NRF_ReadRegister(0x17),
             (int)HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_3), (int)HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_4),
             (unsigned long)rpd_hits, (unsigned long)rx_packets);
    debug_print(line);
}

/* "s1:0".."s3:1" from the remote: any switch at 1 = motors on, any at 0 = motors off. */
static void Radio_HandleSwitch(const uint8_t *payload) {
    if (payload[0] != 's' || payload[1] < '1' || payload[1] > '3' || payload[2] != ':') return;
    if (payload[4] != '\r') return;
    if (payload[3] == '1') Motors_Set(true);
    else if (payload[3] == '0') Motors_Set(false);
}

void Run_Radio(uint8_t mode) {
    if (mode == RX_MODE) {
        /* If the radio resets or stops answering, the off switch is gone: stop the motors. */
        static uint32_t last_check = 0;
        if (Motors_AreOn() && HAL_GetTick() - last_check >= 50U) {
            last_check = HAL_GetTick();
            if (NRF_ReadRegister(0x00) != 0x0FU || NRF_ReadRegister(0x05) != 0x4CU) {
                debug_print("[MOTOR] radio fault\r\n");
                Motors_Set(false);
            }
        }
        // if (NRF_ReadRegister(0x09) == 0x01U) rpd_hits++;
        // NRF_PrintReport();
        uint8_t status = NRF_ReadStatus();
        if ((status & 0x40U) != 0U) { // RX_DR
            while ((NRF_ReadRegister(0x17) & 0x01U) == 0U) { // RX FIFO not empty
                uint8_t payload[16];
                char line[56];
                NRF_ReadPayload(payload, sizeof(payload));
                // rx_packets++;
                int len = 0;
                while (len < (int)sizeof(payload) && payload[len] >= ' ' && payload[len] <= '~') len++;
                snprintf(line, sizeof(line), "RX:%.*s\r\n", len, (const char *)payload);

                Radio_HandleSwitch(payload); /* before printing, which can wait up to 20 ms */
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
#include <string.h>
