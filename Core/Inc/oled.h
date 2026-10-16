#ifndef OLED_H
#define OLED_H

#include "stm32g4xx_hal.h"

HAL_StatusTypeDef OLED_Init(void);
HAL_StatusTypeDef OLED_Clear(void);

// 在第 page 行显示文字，page 范围为 0~7
HAL_StatusTypeDef OLED_WriteLine(uint8_t page, const char *text);

// 显示距离和小车状态
HAL_StatusTypeDef OLED_ShowStatus(float distance_cm,
                                 const char *state);

#endif