#include "sensors.h"
#include "usb.h"
#include <stdio.h>

uint8_t mag[6];
uint8_t gyro[6];
uint8_t accel[6];
uint8_t bar[3];

// magnetometer config
uint8_t mag_config1 = 0x7C;
uint8_t mag_config2 = 0x00;
uint8_t mag_config3 = 0x00;
uint8_t mag_config4 = 0x0C;
uint8_t mag_config5 = 0x40;

// gyro config
uint8_t gyro_config1 = 0x40;

// accel config
uint8_t accel_config1 = 0x40;

// IMU shared config
uint8_t shared_config1 = 0x44;

HAL_StatusTypeDef mag_status;
HAL_StatusTypeDef gyro_status;
HAL_StatusTypeDef accel_status;
HAL_StatusTypeDef bar_status;
/*
HAL_StatusTypeDef BMP581_ReadPressure(uint8_t *data) {
    uint8_t tx[5] = {0x20 | 0x80, 0, 0, 0, 0};
    uint8_t rx[5] = {0};

    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_RESET);
    HAL_StatusTypeDef status = HAL_SPI_TransmitReceive(&hspi1, tx, rx, sizeof(tx), 100);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET);

    if (status == HAL_OK) {
        data[0] = rx[2];
        data[1] = rx[3];
        data[2] = rx[4];
    }

    return status;
}

HAL_StatusTypeDef BMP581_ReadChipID(uint8_t *chip_id) {
    uint8_t tx[3] = {0x01 | 0x80, 0, 0};
    uint8_t rx[3] = {0};

    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_RESET);
    HAL_StatusTypeDef status = HAL_SPI_TransmitReceive(&hspi1, tx, rx, sizeof(tx), 100);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET);

    if (status == HAL_OK) {
        *chip_id = rx[2];
    }

    return status;
}

HAL_StatusTypeDef BMP581_WriteRegister(uint8_t reg, uint8_t data) {
    uint8_t tx[2] = {reg, data};

    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_RESET);

    HAL_StatusTypeDef status = HAL_SPI_Transmit(&hspi1, tx, 2, 100);

    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET);
    
    return status;
}
*/
void Configure_Sensors() {
    // configure magnetometer
    HAL_I2C_Mem_Write(
        &hi2c1, // I2C handle
        0x3D, // I2C address
        0x20, // control register 1
        I2C_MEMADD_SIZE_8BIT, // register size
        &mag_config1, // data to write
        1, // length
        100 // timeout
    );
    HAL_I2C_Mem_Write(
        &hi2c1, // I2C handle
        0x3D, // I2C address
        0x21, // control register 2
        I2C_MEMADD_SIZE_8BIT, // register size
        &mag_config2, // data to write
        1, // length
        100 // timeout
    );
    HAL_I2C_Mem_Write(
        &hi2c1, // I2C handle
        0x3D, // I2C address
        0x22, // control register 3
        I2C_MEMADD_SIZE_8BIT, // register size
        &mag_config3, // data to write
        1, // length
        100 // timeout
    );
    HAL_I2C_Mem_Write(
        &hi2c1, // I2C handle
        0x3D, // I2C address
        0x23, // control register 4
        I2C_MEMADD_SIZE_8BIT, // register size
        &mag_config4, // data to write
        1, // length
        100 // timeout
    );
    HAL_I2C_Mem_Write(
        &hi2c1, // I2C handle
        0x3D, // I2C address
        0x24, // control register 5
        I2C_MEMADD_SIZE_8BIT, // register size
        &mag_config5, // data to write
        1, // length
        100 // timeout
    );

    // configure gyro
    HAL_I2C_Mem_Write(
        &hi2c1, // I2C handle
        0xD5, // I2C address
        0x11, // CTRL2_G
        I2C_MEMADD_SIZE_8BIT, // register size
        &gyro_config1, // data to write
        1, // length
        100 // timeout
    );

    // configure accel
    HAL_I2C_Mem_Write(
        &hi2c1, // I2C handle
        0xD5, // I2C address
        0x10, // CTRL1_XL
        I2C_MEMADD_SIZE_8BIT, // register size
        &accel_config1, // data to write
        1, // length
        100 // timeout
    );

    // IMU shared config
    HAL_I2C_Mem_Write(
        &hi2c1, // I2C handle
        0xD5, // I2C address
        0x12, // CTRL3_C
        I2C_MEMADD_SIZE_8BIT, // register size
        &shared_config1, // data to write
        1, // length
        100 // timeout
    );

    BMP581_WriteRegister(0x36, 0x40);
    BMP581_WriteRegister(0x37, 0x01);
}

void Run_Magnetometer() {
    mag_status = HAL_I2C_Mem_Read(
        &hi2c1, // I2C handle
        0x3D, // I2C address
        0x28 | 0x80, // register address
        I2C_MEMADD_SIZE_8BIT, // register size
        (uint8_t *)mag, // data pointer
        6, // length
        100 // timeout
    ) == HAL_OK ? 0 : -1;
    if (mag_status != 0) {
        debug_print("Error reading magnetometer\r\n");
    } else {
        int16_t x = (int16_t)((mag[1] << 8) | mag[0]);
        int16_t y = (int16_t)((mag[3] << 8) | mag[2]);
        int16_t z = (int16_t)((mag[5] << 8) | mag[4]);

        char buffer[128];
        snprintf(buffer, sizeof buffer,
                "Mag X: %d, "
                "Mag Y: %d, "
                "Mag Z: %d\r\n",
                x, y, z);
        debug_print(buffer);
    }
}

void Run_Gyro() {
    gyro_status = HAL_I2C_Mem_Read(
        &hi2c1,
        0xD5,
        0x22,
        I2C_MEMADD_SIZE_8BIT,
        (uint8_t *)gyro,
        6,
        100
    ) == HAL_OK ? 0 : -1;
    if (gyro_status != 0) {
        debug_print("Error reading gyro\r\n");
    } else {
        int16_t x = (int16_t)((gyro[1] << 8) | gyro[0]);
        int16_t y = (int16_t)((gyro[3] << 8) | gyro[2]);
        int16_t z = (int16_t)((gyro[5] << 8) | gyro[4]);

        int16_t x_converted = (int16_t)((float)x * 0.00875);
        int16_t y_converted = (int16_t)((float)y * 0.00875);
        int16_t z_converted = (int16_t)((float)z * 0.00875);

        char buffer[128];
        snprintf(buffer, sizeof buffer,
                "Gyro X: %d, "
                "Gyro Y: %d, "
                "Gyro Z: %d\r\n",
                x_converted, y_converted, z_converted);
        debug_print(buffer);
    }
}

void Run_Accel() {
    accel_status = HAL_I2C_Mem_Read(
        &hi2c1,
        0xD5,
        0x28,
        I2C_MEMADD_SIZE_8BIT,
        (uint8_t *)accel,
        6,
        100
    ) == HAL_OK ? 0 : -1;
    if (accel_status != 0) {
        debug_print("Error reading accel\r\n");
    } else {
        int16_t x = (int16_t)((accel[1] << 8) | accel[0]);
        int16_t y = (int16_t)((accel[3] << 8) | accel[2]);
        int16_t z = (int16_t)((accel[5] << 8) | accel[4]);

        int16_t x_converted = (int16_t)((float)x * 0.061);
        int16_t y_converted = (int16_t)((float)y * 0.061);
        int16_t z_converted = (int16_t)((float)z * 0.061);

        char buffer[128];
        snprintf(buffer, sizeof buffer,
                "Accel X: %d, "
                "Accel Y: %d, "
                "Accel Z: %d\r\n",
                x_converted, y_converted, z_converted);
        debug_print(buffer);
    }
}

void Run_Barometer() {
    bar_status = BMP581_ReadPressure(bar) == HAL_OK ? 0 : -1;
    if (bar_status != 0) {
        debug_print("Error reading pressure sensor\r\n");
    } else {
        uint32_t raw_pressure = ((uint32_t)bar[2] << 16) | ((uint32_t)bar[1] << 8) | (uint32_t)bar[0];
        uint16_t pressure_pa = (uint16_t)((raw_pressure / 64.0f) * 100); // pascals

        char buffer[16];
        snprintf(buffer, sizeof(buffer), "P: %d\r\n", pressure_pa);
        debug_print(buffer);
    }
}
#include "sensors.h"
#include "usb.h"
#include <stdio.h>

