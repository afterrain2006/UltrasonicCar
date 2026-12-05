#ifndef SMARTCAR_MOTOR_H
#define SMARTCAR_MOTOR_H

#include "config.h"

typedef struct {
    CarPose pose;
    int64_t left_counts, right_counts;
    float left_mm_s, right_mm_s, travel_mm;
    WheelDuty requested;
    bool encoder_ok, run_request, braking, stopped;
    uint32_t speed_sample_ms;
} MotorStatus;

bool Motor_Init(const CarConfig *config);
void Motor_Set(float left_percent, float right_percent);
/* 只在正式启动时接管 MCU_RUN。普通停车后直接用 Motor_Enable 恢复。 */
void Motor_TakeControl(void);
void Motor_Brake(void);
void Motor_Enable(void);
void Motor_Disable(void);
void Motor_Update(void);
bool Motor_IsStopped(void);
const MotorStatus *Motor_Read(void);
int32_t Motor_Delta16(uint16_t current, uint16_t previous);
void Motor_Integrate(CarPose *pose, float left_mm, float right_mm, float track_mm);
#endif
