#include "motor.h"
#include "usb.h"
#include <string.h>

#define DSHOT_BITS 16
#define DSHOT_SLOTS (DSHOT_BITS + 2) // trailing zero slots hold the lines low after a frame

#define DSHOT_BIT_1 ((DSHOT_BIT_TICKS * 3U) / 4U) // 75% high
#define DSHOT_BIT_0 ((DSHOT_BIT_TICKS * 3U) / 8U) // 37.5% high

#define ARMED_OK 1
#define LOW_VOLTAGE 3
#define ESC_INFO_REQ 6
#define SPIN_DIRECTION_1 7
#define SPIN_DIRECTION_2 8
#define SAVE_SETTINGS 12

// TODO: check for anymore important settings

// One row per bit, in register order CCR1..CCR4. On every TIM2 update event the
// DMA burst loads one row, and the CCR preload applies it at the next update.
static uint32_t dshot_buffer[DSHOT_SLOTS][MOTOR_COUNT];

typedef enum {
    MOTOR_ARMING, // zero throttle until the ESCs have had time to arm
    MOTOR_CONFIG, // sending config_steps
    MOTOR_READY   // zero throttle, or the test throttle while motors_on
} MotorState;

// AM32 acts on a command after 6 identical frames in a row, so 10 runs it exactly once.
#define CONFIG_REPEATS 10U

// One command per motor, sent in order after arming. Commands only work while the
// ESC is armed and its motor is stopped.
static const uint16_t config_steps[][MOTOR_COUNT] = {
    // Motors 1 and 4 are diagonal, as are 2 and 3. Diagonal motors spin the same way.
    {SPIN_DIRECTION_1, SPIN_DIRECTION_2, SPIN_DIRECTION_2, SPIN_DIRECTION_1},
#if MOTOR_SAVE_CONFIG
    {SAVE_SETTINGS, SAVE_SETTINGS, SAVE_SETTINGS, SAVE_SETTINGS},
#endif
};
#define CONFIG_STEPS (sizeof(config_steps) / sizeof(config_steps[0]))

static MotorState motor_state = MOTOR_ARMING;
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

// Sends one value per motor in a single frame: 0 = stop, 1-47 = command, 48-2047 = throttle.
static HAL_StatusTypeDef Send_DSHOT_Values(const uint16_t values[MOTOR_COUNT]) {
    if (!motors_ready) {
        return HAL_ERROR;
    }

    for (int m = 0; m < MOTOR_COUNT; m++) {
        if (values[m] > 2047) {
            return HAL_ERROR;
        }
    }

    // Previous frame is still being sent
    if (HAL_DMA_GetState(htim2.hdma[TIM_DMA_ID_UPDATE]) != HAL_DMA_STATE_READY) {
        return HAL_BUSY;
    }

    for (int m = 0; m < MOTOR_COUNT; m++) {
        uint16_t packet = DSHOT_MakePacket(values[m]);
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

// Rejects 1-47, so a throttle value can never be taken as a command.
HAL_StatusTypeDef Send_DSHOT_Frame(const uint16_t throttle[MOTOR_COUNT]) {
    for (int m = 0; m < MOTOR_COUNT; m++) {
        if (throttle[m] > 0 && throttle[m] < 48) {
            return HAL_ERROR;
        }
    }
    return Send_DSHOT_Values(throttle);
}

// Called by the HAL when the DMA finishes a frame. Turn off the update DMA request
// so that no stale request is waiting when the next frame starts.
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
    if (htim->Instance == TIM2) {
        HAL_TIM_DMABurst_WriteStop(htim, TIM_DMA_UPDATE);
    }
}

static bool motors_on = false;
static uint32_t motors_on_tick = 0;

bool Motors_AreOn(void) {
    return motors_on;
}

// motor 1, 4 - CW
// motor 2, 3 - CCW

typedef struct {
    const char *name;
    uint16_t throttle[MOTOR_COUNT]; // motor 1, 2, 3, 4
} MotorCommand;

#define DEC MOTOR_DEC_THROTTLE
#define MID MOTOR_TEST_THROTTLE
#define INC MOTOR_INC_THROTTLE

static const MotorCommand motor_commands[] = {
    // TODO: tune MID such that the drone actually hovers and doesn't just fall
    {"motor: hover",    {MID, MID, MID, MID}},
    {"motor: up",       {INC, INC, INC, INC}},
    {"motor: down",     {DEC, DEC, DEC, DEC}},
    // the side that should drop slows down, and the opposite side speeds up
    // (this assumes motors 1 and 3 are at the front, and 1 and 2 on the left)
    {"motor: forward",  {DEC, INC, DEC, INC}},
    {"motor: backward", {INC, DEC, INC, DEC}},
    {"motor: left",     {DEC, DEC, INC, INC}},
    {"motor: right",    {INC, INC, DEC, DEC}},
    // the body turns opposite to the props that speed up (reaction torque)
    {"motor: ccw",      {INC, DEC, DEC, INC}},
    {"motor: cw",       {DEC, INC, INC, DEC}},
};

// NULL = no command since the motors were switched on, so they stay still
static const MotorCommand *motor_command = NULL;

// Off always works. On is refused until arming and configuration are done, so a switch
// thrown too early can't start a motor later by itself.
void Motors_Set(bool on) {
    if (!on) {
        motors_on = false;
        debug_print("[MOTOR] OFF\r\n");
        return;
    }
    if (motor_state != MOTOR_READY) {
        debug_print("[MOTOR] not ready, ON ignored\r\n");
        return;
    }
    if (!motors_on) {
        motor_command = NULL; // never resume an old command
    }
    motors_on = true;
    motors_on_tick = HAL_GetTick();
    debug_print("[MOTOR] ON\r\n");
}

// Strings can't be used in a switch or compared with ==, so look the text up with strcmp.
// Returns false if it isn't a motor command, or if the motors are switched off.
bool Motors_Command(const char *text) {
    if (!motors_on) {
        return false;
    }

    for (size_t i = 0; i < sizeof(motor_commands) / sizeof(motor_commands[0]); i++) {
        if (strcmp(text, motor_commands[i].name) == 0) {
            motor_command = &motor_commands[i];
            motors_on_tick = HAL_GetTick(); // each command restarts the time limit
            return true;
        }
    }
    return false;
}

// actual control loop for motors, which will eventually
// include feedback control, radio commands, etc.
static void Motor_Loop(void) {
    uint16_t throttle[MOTOR_COUNT] = {0};

    if (motor_state == MOTOR_READY && motors_on && motor_command != NULL) {
        for (int m = 0; m < MOTOR_TEST_COUNT; m++) {
            throttle[m] = motor_command->throttle[m];
        }

        // eventually, channel feedback into control throttle
        // for now, keep it linear or other simple method
    }
    Send_DSHOT_Frame(throttle);
}

// Call repeatedly, on or off. While off this sends zero throttle, which stops the
// motors at once and keeps the ESC armed. If frames stop, AM32 cuts out after 0.5 s.
void Run_Motors(void) {
    static uint32_t last_frame_tick = 0;
    static uint32_t step = 0;
    static uint32_t sent = 0;
    uint32_t now = HAL_GetTick();

    if (now == last_frame_tick) { // at most one frame per millisecond
        return;
    }
    last_frame_tick = now;

    // Commands are only sent when something changes, so a lost link looks like silence.
    // This limit stops the motors even if the OFF packet never arrives.
    if (motors_on && now - motors_on_tick >= MOTOR_MAX_RUN_MS) {
        debug_print("[MOTOR] time limit\r\n");
        Motors_Set(false);
    }

    if (motor_state == MOTOR_ARMING && motors_ready && now - motors_start_tick >= MOTOR_ARM_TIME_MS) {
        motor_state = MOTOR_CONFIG;
    }

    if (motor_state == MOTOR_CONFIG) {
        if (Send_DSHOT_Values(config_steps[step]) == HAL_OK && ++sent >= CONFIG_REPEATS) {
            sent = 0;
            if (++step >= CONFIG_STEPS) {
                motor_state = MOTOR_READY;
                debug_print("[MOTOR] configured, ready\r\n");
            }
        }
        return;
    }

    Motor_Loop();
}
