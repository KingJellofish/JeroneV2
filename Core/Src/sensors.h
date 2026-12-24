#ifndef SENSORS_H
#define SENSORS_H

#include "main.h"

extern I2C_HandleTypeDef hi2c1;
extern SPI_HandleTypeDef hspi1;

// LSM6DSL IMU on SPI1
#define IMU_CS_PORT GPIOA
#define IMU_CS_PIN GPIO_PIN_4
#define LSM6DSL_WHO_AM_I 0x6A
#define LSM6DSL_MAX_READ 12

// BMP581 barometer on I2C1. SDO is tied to GND, so the 7-bit address is 0x46.
#define BMP581_I2C_ADDR (0x46 << 1)
#define BMP581_CHIP_ID 0x50

HAL_StatusTypeDef LSM6DSL_ReadRegisters(uint8_t reg, uint8_t *data, uint8_t length);
HAL_StatusTypeDef LSM6DSL_WriteRegister(uint8_t reg, uint8_t value);
HAL_StatusTypeDef LSM6DSL_Init(void);
HAL_StatusTypeDef BMP581_Init(void);
HAL_StatusTypeDef BMP581_ReadPressure(uint8_t *data);
HAL_StatusTypeDef BMP581_ReadChipID(uint8_t *chip_id);
HAL_StatusTypeDef BMP581_WriteRegister(uint8_t reg, uint8_t data);
HAL_StatusTypeDef I2C1_Recover(void);
void Configure_Sensors(void);
void Run_Magnetometer(void);
void Run_Gyro(void);
void Run_Accel(void);
void Run_Barometer(void);

#endif /* SENSORS_H */
