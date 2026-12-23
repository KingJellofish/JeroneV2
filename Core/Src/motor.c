#include "motor.h"

#define DSHOT_BITS 16
#define DSHOT_SLOTS (DSHOT_BITS + 2) // trailing zero slots hold the lines low after a frame

#define DSHOT_BIT_1 ((DSHOT_BIT_TICKS * 3U) / 4U) // 75% high
#define DSHOT_BIT_0 ((DSHOT_BIT_TICKS * 3U) / 8U) // 37.5% high

// One row per bit, in register order CCR1..CCR4. On every TIM2 update event the
// DMA burst loads one row, and the CCR preload applies it at the next update.
static uint32_t dshot_buffer[DSHOT_SLOTS][MOTOR_COUNT];

static uint32_t motors_start_tick = 0;
static uint8_t motors_ready = 0;

static uint16_t DSHOT_MakePacket(uint16_t speed) {
    uint16_t value = speed << 1; // telemetry request bit = 0
    uint16_t crc = (value ^ (value >> 4) ^ (value >> 8)) & 0x0F;

    return (value << 4) | crc;
}

HAL_StatusTypeDef Motors_Init(void) {
    static const uint32_t channels[MOTOR_COUNT] = {
        TIM_CHANNEL_1, TIM_CHANNEL_2, TIM_CHANNEL_3, TIM_CHANNEL_4
    };

    __HAL_TIM_SET_AUTORELOAD(&htim2, DSHOT_BIT_TICKS - 1U);

    // Compare values are 0 here, so the outputs stay low until a frame is sent
    for (int i = 0; i < MOTOR_COUNT; i++) {
        if (HAL_TIM_PWM_Start(&htim2, channels[i]) != HAL_OK) {
            return HAL_ERROR;
        }
    }

    motors_start_tick = HAL_GetTick();
    motors_ready = 1;
    return HAL_OK;
}

HAL_StatusTypeDef Send_DSHOT_Frame(const uint16_t throttle[MOTOR_COUNT]) {
    if (!motors_ready) {
        return HAL_ERROR;
    }

    // 1-47 are DSHOT commands, not throttle values
    for (int m = 0; m < MOTOR_COUNT; m++) {
        if (throttle[m] > 2047 || (throttle[m] > 0 && throttle[m] < 48)) {
            return HAL_ERROR;
        }
    }

    // Previous frame is still being sent
    if (HAL_DMA_GetState(htim2.hdma[TIM_DMA_ID_UPDATE]) != HAL_DMA_STATE_READY) {
        return HAL_BUSY;
    }

    for (int m = 0; m < MOTOR_COUNT; m++) {
        uint16_t packet = DSHOT_MakePacket(throttle[m]);
        int column = MOTOR_COUNT - 1 - m; // motor 1 is on CH4 ... motor 4 is on CH1

        for (int bit = 0; bit < DSHOT_BITS; bit++) {
            dshot_buffer[bit][column] = (packet & (0x8000U >> bit)) ? DSHOT_BIT_1 : DSHOT_BIT_0;
        }
    }

    return HAL_TIM_DMABurst_MultiWriteStart(
        &htim2,
        TIM_DMABASE_CCR1,
        TIM_DMA_UPDATE,
        &dshot_buffer[0][0],
        TIM_DMABURSTLENGTH_4TRANSFERS,
        DSHOT_SLOTS * MOTOR_COUNT
    );
}

// Called by the HAL when the DMA finishes a frame. Turn off the update DMA request
// so that no stale request is waiting when the next frame starts.
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
    if (htim->Instance == TIM2) {
        HAL_TIM_DMABurst_WriteStop(htim, TIM_DMA_UPDATE);
    }
}

// Call repeatedly. ESCs disarm if frames stop arriving.
void Run_Motors() {
    static uint32_t last_frame_tick = 0;
    uint16_t throttle[MOTOR_COUNT] = {0};
    uint32_t now = HAL_GetTick();

    if (now == last_frame_tick) { // at most one frame per millisecond
        return;
    }
    last_frame_tick = now;

    if (now - motors_start_tick >= MOTOR_ARM_TIME_MS) {
        throttle[0] = MOTOR_TEST_THROTTLE;
    }
    Send_DSHOT_Frame(throttle);
}
