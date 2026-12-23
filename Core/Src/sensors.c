#include "sensors.h"
#include "usb.h"
#include <stdio.h>
#include <string.h>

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
// ---------- LSM6DSL IMU: SPI1, CS on PA4 (IMU_CS) ----------

HAL_StatusTypeDef LSM6DSL_ReadRegisters(uint8_t reg, uint8_t *data, uint8_t length) {
    uint8_t tx[1 + LSM6DSL_MAX_READ] = {0};
    uint8_t rx[1 + LSM6DSL_MAX_READ] = {0};

    if (length == 0 || length > LSM6DSL_MAX_READ) {
        return HAL_ERROR;
    }
    tx[0] = reg | 0x80; // MSB set = read

    HAL_GPIO_WritePin(IMU_CS_PORT, IMU_CS_PIN, GPIO_PIN_RESET);
    HAL_StatusTypeDef status = HAL_SPI_TransmitReceive(&hspi1, tx, rx, 1 + length, 100);
    HAL_GPIO_WritePin(IMU_CS_PORT, IMU_CS_PIN, GPIO_PIN_SET);

    if (status == HAL_OK) {
        memcpy(data, &rx[1], length);
    }
    return status;
}

HAL_StatusTypeDef LSM6DSL_WriteRegister(uint8_t reg, uint8_t value) {
    uint8_t tx[2] = {reg & 0x7F, value};

    HAL_GPIO_WritePin(IMU_CS_PORT, IMU_CS_PIN, GPIO_PIN_RESET);
    HAL_StatusTypeDef status = HAL_SPI_Transmit(&hspi1, tx, sizeof(tx), 100);
    HAL_GPIO_WritePin(IMU_CS_PORT, IMU_CS_PIN, GPIO_PIN_SET);

    return status;
}

HAL_StatusTypeDef LSM6DSL_Init(void) {
    uint8_t value = 0;

    // Enable SPI1 while CS is high so SCK reaches its idle level (high, mode 3)
    // before the first transfer; otherwise that edge could count as a clock.
    HAL_GPIO_WritePin(IMU_CS_PORT, IMU_CS_PIN, GPIO_PIN_SET);
    __HAL_SPI_ENABLE(&hspi1);
    HAL_Delay(20); // IMU boot time

    if (LSM6DSL_ReadRegisters(0x0F, &value, 1) != HAL_OK || value != LSM6DSL_WHO_AM_I) {
        return HAL_ERROR;
    }

    if (LSM6DSL_WriteRegister(0x12, 0x01) != HAL_OK) { // CTRL3_C: software reset
        return HAL_ERROR;
    }
    HAL_Delay(10);

    if (LSM6DSL_WriteRegister(0x12, shared_config1) != HAL_OK || // CTRL3_C
        LSM6DSL_WriteRegister(0x13, 0x04) != HAL_OK ||           // CTRL4_C: disable I2C
        LSM6DSL_WriteRegister(0x11, gyro_config1) != HAL_OK ||   // CTRL2_G
        LSM6DSL_WriteRegister(0x10, accel_config1) != HAL_OK) {  // CTRL1_XL
        return HAL_ERROR;
    }

    // Read back a register to confirm that writes are landing
    if (LSM6DSL_ReadRegisters(0x12, &value, 1) != HAL_OK || value != shared_config1) {
        return HAL_ERROR;
    }
    return HAL_OK;
}

// ---------- BMP581 barometer: I2C1 ----------

HAL_StatusTypeDef BMP581_ReadPressure(uint8_t *data) {
    return HAL_I2C_Mem_Read(&hi2c1, BMP581_I2C_ADDR, 0x20, I2C_MEMADD_SIZE_8BIT, data, 3, 100);
}

HAL_StatusTypeDef BMP581_ReadChipID(uint8_t *chip_id) {
    return HAL_I2C_Mem_Read(&hi2c1, BMP581_I2C_ADDR, 0x01, I2C_MEMADD_SIZE_8BIT, chip_id, 1, 100);
}

HAL_StatusTypeDef BMP581_WriteRegister(uint8_t reg, uint8_t data) {
    return HAL_I2C_Mem_Write(&hi2c1, BMP581_I2C_ADDR, reg, I2C_MEMADD_SIZE_8BIT, &data, 1, 100);
}

HAL_StatusTypeDef BMP581_Init(void) {
    uint8_t chip_id = 0;

    if (BMP581_ReadChipID(&chip_id) != HAL_OK || chip_id != BMP581_CHIP_ID) {
        return HAL_ERROR;
    }
    if (BMP581_WriteRegister(0x36, 0x40) != HAL_OK) { // OSR_CONFIG: pressure enabled
        return HAL_ERROR;
    }
    return BMP581_WriteRegister(0x37, 0x01); // ODR_CONFIG: normal mode
}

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

    if (LSM6DSL_Init() != HAL_OK) {
        debug_print("IMU init failed\r\n");
    }
    if (BMP581_Init() != HAL_OK) {
        debug_print("Barometer init failed\r\n");
    }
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
    gyro_status = LSM6DSL_ReadRegisters(0x22, gyro, 6) == HAL_OK ? 0 : -1;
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
    accel_status = LSM6DSL_ReadRegisters(0x28, accel, 6) == HAL_OK ? 0 : -1;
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
        uint32_t pressure_pa = raw_pressure / 64; // sensor outputs Pa * 64

        char buffer[24];
        snprintf(buffer, sizeof(buffer), "P: %lu\r\n", (unsigned long)pressure_pa);
        debug_print(buffer);
    }
}
#include "sensors.h"
#include "usb.h"
#include <stdio.h>

