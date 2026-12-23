#ifndef SENSORS_H
#define SENSORS_H

#include "main.h"

extern I2C_HandleTypeDef hi2c1;
extern SPI_HandleTypeDef hspi1;

HAL_StatusTypeDef BMP581_ReadPressure(uint8_t *data);
HAL_StatusTypeDef BMP581_ReadChipID(uint8_t *chip_id);
HAL_StatusTypeDef BMP581_WriteRegister(uint8_t reg, uint8_t data);
void Configure_Sensors(void);
void Run_Magnetometer(void);
void Run_Gyro(void);
void Run_Accel(void);
void Run_Barometer(void);

#endif /* SENSORS_H */
