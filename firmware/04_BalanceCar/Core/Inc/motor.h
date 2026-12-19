#ifndef __MOTOR_H
#define __MOTOR_H

#include "stm32f1xx_hal.h"
#include <stdint.h>

/* TIM2 ARR = 999 -> PWM range is -1000 .. +1000 (18 kHz) */
#define MOTOR_PWM_MAX 1000

void Motor_Init(TIM_HandleTypeDef *htim);
void Motor_Stop(void);

/* Set raw PWM directly (-1000 .. +1000), applying polarity invert */
void Motor_SetRawPWM(int16_t left_pwm, int16_t right_pwm);

/* Set command with optional deadzone compensation */
void Motor_SetCmd(int16_t left_cmd, int16_t right_cmd);

/* Polarity helpers (+1 normal, -1 inverted) */
void   Motor_SetInvert(int8_t left_inv, int8_t right_inv);
int8_t Motor_ToggleLeftInvert(void);
int8_t Motor_ToggleRightInvert(void);
int8_t Motor_GetLeftInvert(void);
int8_t Motor_GetRightInvert(void);

/* Deadzone configuration (0..500) */
void Motor_SetDeadzone(uint16_t dz_left, uint16_t dz_right);

/* Read back last commanded PWM (before polarity invert, for display) */
int16_t Motor_GetLeftPWM(void);
int16_t Motor_GetRightPWM(void);

#endif /* __MOTOR_H */
