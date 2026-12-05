#ifndef SMARTCAR_SPEED_CONTROL_H
#define SMARTCAR_SPEED_CONTROL_H

#include "motor.h"
#include "tracking.h"

typedef struct {
    float ff_offset_percent, ff_slope, kp, ki;
} WheelSpeedConfig;

typedef struct {
    TrackingSpeedConfig line;
    WheelSpeedConfig left, right;
    float accel_mm_s2, filter_tau_ms, pwm_max_percent, integral_max_percent;
} SpeedProfile;

typedef struct {
    float target_mm_s, measured_mm_s, integral_percent, pwm_percent;
    bool has_measurement;
} WheelSpeedControl;

typedef struct {
    WheelSpeedControl left, right;
    uint32_t last_sample_ms;
} SpeedControl;

extern const SpeedProfile default_speed_profile;
bool SpeedControl_IsConfigured(const SpeedProfile *profile);
WheelDuty SpeedControl_Update(SpeedControl *control, const SpeedProfile *profile, WheelSpeed target,
                              const MotorStatus *motor, float duty_limit_percent);

#endif
