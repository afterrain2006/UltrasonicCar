#ifndef ULTRASONIC_H
#define ULTRASONIC_H

#include <stdint.h>

/* Sets TIM2 to 1 MHz; requires CH2 direct/rising, CH1 indirect/falling on TI2. */
void Ultrasonic_Init(void);

void Ultrasonic_Trigger(void);

uint8_t Ultrasonic_IsReady(void);

/* Consumes one result in cm; returns -1 for an invalid/absent result. */
float Ultrasonic_GetDistance(void);

void Ultrasonic_Update(void);
#endif
