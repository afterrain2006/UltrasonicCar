#ifndef ULTRASONIC_H
#define ULTRASONIC_H

#include <stdint.h>

void Ultrasonic_Init(void);

void Ultrasonic_Trigger(void);

uint8_t Ultrasonic_IsReady(void);

float Ultrasonic_GetDistance(void);

void Ultrasonic_IC_Callback(void);

void Ultrasonic_Update(void);
#endif