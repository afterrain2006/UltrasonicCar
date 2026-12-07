#ifndef SMARTCAR_MOTOR_H
#define SMARTCAR_MOTOR_H

#include "config.h"

typedef enum {
    WHEEL_ACT_DRIVE_FAST_DECAY = 0,    /* 快衰减正反转（0%=双高满刹），与原 12 秒基线完全一致 */
    WHEEL_ACT_DYNAMIC_BRAKE = 1,       /* 可调动态制动：IN1=IN2=duty%（双高制动与滑行按周期混频） */
    WHEEL_ACT_DRIVE_SLOW_DECAY = 2,    /* 驱-刹混合（慢衰减正转）：IN1=100%, IN2=100-duty% */
    WHEEL_ACT_REVERSE_SLOW_DECAY = 3,  /* 慢衰减反向制动：IN1=100-duty%, IN2=100%（与双高制动无断层衔接） */
} WheelActMode;

typedef struct {
    float duty_percent;
    WheelActMode mode;
} WheelCommand;

typedef struct {
    WheelCommand left, right;
} MotorCommand;

typedef struct {
    CarPose pose;
    int64_t left_counts, right_counts;
    float left_mm_s, right_mm_s, travel_mm;
    WheelDuty requested;
    MotorCommand command;
    bool encoder_ok, run_request, braking, stopped;
    uint32_t speed_sample_ms;
} MotorStatus;

bool Motor_Init(const CarConfig *config);
void Motor_Set(float left_percent, float right_percent);
void Motor_SetCommand(MotorCommand command);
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
