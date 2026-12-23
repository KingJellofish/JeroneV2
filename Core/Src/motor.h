#ifndef MOTOR_H
#define MOTOR_H

#include "main.h"

/*

PWM1 - TIM1_CH3
PWM2 - TIM1_CH2
PWM3 - TIM1_CH1
PWM4 - TIM3_CH4

*/

extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim3;

HAL_StatusTypeDef Send_DSHOT_Packet(uint16_t speed, uint8_t motor);
void Run_Motors(void);

#endif /* MOTOR_H */