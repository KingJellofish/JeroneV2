#ifndef GPS_H
#define GPS_H

#include "main.h"

#define GPS_RX_BUFFER_SIZE 128
#define MAX_UBX_PAYLOAD 128

extern UART_HandleTypeDef huart6;
extern DMA_HandleTypeDef hdma_usart6_rx;

HAL_StatusTypeDef GPS_StartRx(void);
HAL_StatusTypeDef Send_UBX_Frame(const uint8_t *payload, uint16_t payload_len);
void Configure_GPS(void);
void Run_GPS(void);

#endif /* GPS_H */
