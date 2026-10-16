#ifndef MOTOR_H
#define MOTOR_H

#include <stdint.h>

// 初始化电机控制
void Motor_Init(void);

// 设置左右电机控制量
// 范围：-100 ~ 100
void Motor_SetSpeed(int16_t left, int16_t right);

// 停止两个电机
void Motor_Stop(void);

#endif