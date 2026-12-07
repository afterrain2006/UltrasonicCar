#ifndef SMARTCAR_SPEED_CONTROL_H
#define SMARTCAR_SPEED_CONTROL_H

#include "motor.h"
#include "tracking.h"

typedef enum {
    SPEED_BRAKE_COAST_ONLY = 0,      /* 方案 A：仅降低正向 PWM（12 秒稳定基线对照） */
    SPEED_BRAKE_DYNAMIC_PWM = 1,     /* 方案 B1：可调动态制动（双高/滑行占空比调制） */
    SPEED_BRAKE_SLOW_DECAY_MIX = 2,  /* 方案 B2：驱-刹混合 PWM（超速减速段慢衰减混控） */
    SPEED_BRAKE_REVERSE_LIMITED = 3, /* 方案 C：动态制动优先 + 受限反向转矩制动 */
} SpeedBrakeMode;

typedef enum {
    WHEEL_BRAKE_STATE_DRIVE = 0,
    WHEEL_BRAKE_STATE_DYNAMIC = 1,
    WHEEL_BRAKE_STATE_SLOW_DECAY = 2,
    WHEEL_BRAKE_STATE_REVERSE = 3,
} WheelBrakeState;

typedef struct {
    SpeedBrakeMode mode;
    float dyn_enter_overspeed_mm_s;
    float dyn_exit_overspeed_mm_s;
    float dyn_min_speed_mm_s;
    float dyn_kp_percent_per_mm_s;
    float dyn_min_percent;
    float dyn_max_percent;
    float rev_enter_overspeed_mm_s;
    float rev_exit_overspeed_mm_s;
    float rev_min_speed_mm_s;
    float rev_kp_percent_per_mm_s;
    float rev_max_percent;
    float rev_slew_percent_per_s;
    uint16_t rev_max_duration_ms;
    uint16_t rev_cooldown_ms;
} SpeedBrakeConfig;

typedef struct {
    float ff_offset_percent, ff_slope, kp, ki;
} WheelSpeedConfig;

typedef struct {
    TrackingSpeedConfig line;
    WheelSpeedConfig left, right;
    SpeedBrakeConfig brake;
    float accel_mm_s2, filter_tau_ms, pwm_max_percent, integral_max_percent;
} SpeedProfile;

typedef struct {
    float target_mm_s, raw_measured_mm_s, measured_mm_s;
    float ff_percent, p_percent, integral_percent;
    float drive_percent, brake_percent, pwm_percent;
    float reverse_duty_percent;
    WheelCommand command;
    WheelBrakeState brake_state;
    uint16_t reverse_active_ms, reverse_cooldown_ms;
    bool has_measurement;
} WheelSpeedControl;

typedef struct {
    WheelSpeedControl left, right;
    uint32_t last_sample_ms;
} SpeedControl;

extern const SpeedProfile default_speed_profile;
bool SpeedControl_IsConfigured(const SpeedProfile *profile);
MotorCommand SpeedControl_UpdateCommand(SpeedControl *control, const SpeedProfile *profile, WheelSpeed target,
                                        const MotorStatus *motor, float duty_limit_percent);
WheelDuty SpeedControl_Update(SpeedControl *control, const SpeedProfile *profile, WheelSpeed target,
                              const MotorStatus *motor, float duty_limit_percent);

#endif
