#ifndef MOTOR_H
#define MOTOR_H

#include "main.h"
#include <stdbool.h>

/*

PWM1 - PA3 - TIM2_CH4
PWM2 - PA2 - TIM2_CH3
PWM3 - PA1 - TIM2_CH2
PWM4 - PA0 - TIM2_CH1

*/

#define DSHOT_BITRATE 300000U // 300000 = DSHOT300, 600000 = DSHOT600
#define DSHOT_TIMER_CLOCK 96000000U // TIM2 clock (APB1 timer clock)
#define DSHOT_BIT_TICKS (DSHOT_TIMER_CLOCK / DSHOT_BITRATE)

#define MOTOR_COUNT 4
#define MOTOR_ARM_TIME_MS 3000U // send zero throttle this long so the ESCs arm
#define MOTOR_DEC_THROTTLE 88U // 2%
#define MOTOR_TEST_THROTTLE 148U // 5%
#define MOTOR_INC_THROTTLE 208U // 8%
#define MOTOR_TEST_COUNT 4 // 1 = motor 1 only, 4 = all motors
#define MOTOR_SAVE_CONFIG 0 // 1 = save directions in the ESC on every boot. Set to 0 after one good run
#define MOTOR_MAX_RUN_MS 10000U // automatic stop this long after the last ON or motor command

extern TIM_HandleTypeDef htim2;

HAL_StatusTypeDef Motors_Init(void);
// throttle[0] is motor 1. Each value is 0 (stop) or 48-2047.
HAL_StatusTypeDef Send_DSHOT_Frame(const uint16_t throttle[MOTOR_COUNT]);
void Motors_Set(bool on);
bool Motors_AreOn(void);
bool Motors_Command(const char *text);
void Run_Motors(void);

#endif /* MOTOR_H */
