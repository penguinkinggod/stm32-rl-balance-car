#ifndef __OLED_H
#define __OLED_H

#include "stm32f1xx_hal.h"
#include <stdint.h>

/* 0.96" SSD1306 128x64 OLED I2C address (7-bit 0x3C -> 8-bit 0x78) */
#define OLED_I2C_ADDR_PRIMARY   (0x3CU << 1)
#define OLED_I2C_ADDR_ALT       (0x3DU << 1)

/* Public APIs */
HAL_StatusTypeDef OLED_Init(I2C_HandleTypeDef *hi2c);
uint8_t OLED_IsReady(void);

void OLED_Clear(void);
void OLED_ShowChar8x16(uint8_t row, uint8_t col, char ch);
void OLED_ShowString8x16(uint8_t row, uint8_t col, const char *str);

/* Full blocking flush (use during startup) */
void OLED_RefreshFull(void);

/* Non-blocking sliced flush: sends 64 bytes (~1.4ms at 400kHz) per call.
 * 16 calls flush the entire 128x64 screen without blocking a 5ms control loop. */
void OLED_RefreshStep(void);

#endif /* __OLED_H */
