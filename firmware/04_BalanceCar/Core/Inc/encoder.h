#ifndef __ENCODER_H
#define __ENCODER_H

#include "stm32f1xx_hal.h"
#include <stdint.h>

/*
 * WHEELTEC R1 MG310 Dual Hall Encoder Driver (4x Quadrature):
 *   Left  Encoder: TIM2 CH1/CH2 -> PA0 (A), PA1 (B)
 *   Right Encoder: TIM3 CH1/CH2 -> PA6 (A), PA7 (B)
 *   Encoder VCC  : 3.3V (IMPORTANT: PA0/PA1/PA6/PA7 are NOT 5V-tolerant!)
 *   MG310 Specs  : 13 PPR * 1:20 gear * 4x = 1040 counts / wheel rev
 */

void Encoder_Init(void);
void Encoder_Reset(void);

/* Read delta counts since last call (applies polarity sign) */
void Encoder_ReadDelta(int16_t *left_delta, int16_t *right_delta);

/* Last sampled 5ms deltas (for telemetry / OLED) */
int16_t Encoder_GetLastLeft(void);
int16_t Encoder_GetLastRight(void);

/* Polarity helpers (+1 normal, -1 inverted) */
void   Encoder_SetInvert(int8_t left_inv, int8_t right_inv);
int8_t Encoder_ToggleLeftInvert(void);
int8_t Encoder_ToggleRightInvert(void);
int8_t Encoder_GetLeftInvert(void);
int8_t Encoder_GetRightInvert(void);

#endif /* __ENCODER_H */
