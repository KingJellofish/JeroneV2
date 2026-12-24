#ifndef RADIO_H
#define RADIO_H

#include "main.h"

extern SPI_HandleTypeDef hspi3;

#define RX_MODE 0x01U
#define TX_MODE 0x00U

#define RADIO_PAYLOAD_SIZE 16U // must match on both ends

uint8_t NRF_ReadRegister(uint8_t reg);
void NRF_WriteRegister(uint8_t reg, uint8_t value);
void NRF_WriteRegisterBytes(uint8_t reg, uint8_t *data, uint8_t length);
void NRF_ReadPayload(uint8_t *buffer, uint8_t length);
void NRF_WritePayload(uint8_t *buffer, uint8_t length);
uint8_t NRF_Transmit(uint8_t *buffer, uint8_t length);
uint8_t NRF_WaitForTX(void);
void NRF_ConfigureReceiver(void);
void NRF_ConfigureTransmitter(void);
void Configure_Radio(uint8_t mode);
void NRF_GenerateRandomPayload(void);
void Run_Radio(uint8_t mode);
uint8_t NRF_Probe(void);

#endif /* RADIO_H */
