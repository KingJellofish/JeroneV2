#include "motor.h"
#include "radio.h"
#include <inttypes.h>
#include <stdio.h>
#include <string.h>

HAL_StatusTypeDef Send_DSHOT_Packet(uint16_t speed, uint8_t motor) {
    static uint16_t dshot_buffer[4][16];

    if (speed < 48 || speed > 2047 || motor < 1 || motor > 4) {
        return HAL_ERROR;
    }

    uint16_t telemetry = 1u;

    uint16_t value = (speed << 1) | telemetry;

    uint16_t crc = (value ^ (value >> 4) ^ (value >> 8)) & 0x0F;

    uint16_t packet = (value << 4) | crc;

    for (int i = 0; i < 16; i++) {
        if (packet & (1u << (15 - i))) {
            dshot_buffer[motor - 1][i] = 213;
        } else {
            dshot_buffer[motor - 1][i] = 107;
        }
    }

    TIM_HandleTypeDef *timer;
    uint32_t channel;

    switch (motor) {
        case 0x01:
            timer = &htim1;
            channel = TIM_CHANNEL_3;
            break;
        
        case 0x02:
            timer = &htim1;
            channel = TIM_CHANNEL_2;
            break;
        
        case 0x03:
            timer = &htim1;
            channel = TIM_CHANNEL_1;
            break;

        case 0x04:
            timer = &htim3;
            channel = TIM_CHANNEL_4;
            break;
    }

    return HAL_TIM_PWM_Start_DMA(
        timer,
        channel,
        (uint32_t*)dshot_buffer[motor - 1],
        16
    );

    /*
    uint16_t packet = 0x00;
    uint8_t telem = 0b10000;

    packet = speed << 5;
    packet &= telem;
    
    crc = (value ^ (value >> 4) ^ (value >> 8)) & 0x0F;

    packet &= crc;

    uint16_t dshot_buffer[16];

    for (int i = 0; i < 16; i++) {
        if (packet & (1 << (15 - i))) {
            dshot_buffer[i] = 213;
        } else {
            dshot_buffer[i] = 107;
        }
    }

    if (motor == 0x04) {
        HAL_TIM_PWM_Start_DMA(
            &tim3,
            TIM_CHANNEL_4,
            (uint32_t*)dshot_buffer,
            16
        );
    } else {
        uint32_t *channel;
        if (motor == 0x01) {
            channel = TIM_CHANNEL_3;
        } else if (motor == 0x02) {
            channel = TIM_CHANNEL_2;
        } else if (motor == 0x03) {
            channel = TIM_CHANNEL_1;
        }
        HAL_TIM_PWM_Start_DMA(
            &htim1,
            *channel,
            (uint32_t*)dshot_buffer,
            16
        );
    }
    */
}

void Run_Motors() {
    Send_DSHOT_Packet(500, 0x01);
}

#include "motor.h"
#include "radio.h"
#include <inttypes.h>
#include <stdio.h>
#include <string.h>