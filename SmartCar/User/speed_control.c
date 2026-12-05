/* 左右轮独立运算。只在编码器发布新样本后更新 PI，停轮命令在当轮生效。 */
#include "speed_control.h"
#include <math.h>

const SpeedProfile default_speed_profile = {
    .line = {
        .cruise_mm_s = CAR_SPEED_CRUISE_MM_S, .max_mm_s = CAR_SPEED_MAX_MM_S,
        .kp = CAR_SPEED_LINE_KP, .kd = CAR_SPEED_LINE_KD, .steer_max_mm_s = CAR_SPEED_STEER_MAX_MM_S,
        .curve_error_gain = CAR_SPEED_CURVE_ERROR_GAIN, .curve_rate_gain = CAR_SPEED_CURVE_RATE_GAIN,
        .recovery_mm_s = CAR_SPEED_RECOVERY_MM_S, .recovery_steer_gain = CAR_SPEED_RECOVERY_STEER_GAIN,
        .recovery_steer_ratio = CAR_SPEED_RECOVERY_STEER_RATIO,
    },
    .left = {CAR_LEFT_SPEED_FF_OFFSET_PERCENT, CAR_LEFT_SPEED_FF_SLOPE, CAR_LEFT_SPEED_KP, CAR_LEFT_SPEED_KI},
    .right = {CAR_RIGHT_SPEED_FF_OFFSET_PERCENT, CAR_RIGHT_SPEED_FF_SLOPE, CAR_RIGHT_SPEED_KP, CAR_RIGHT_SPEED_KI},
    .accel_mm_s2 = CAR_SPEED_ACCEL_MM_S2, .filter_tau_ms = CAR_SPEED_FILTER_TAU_MS,
    .pwm_max_percent = CAR_SPEED_PWM_MAX_PERCENT, .integral_max_percent = CAR_SPEED_INTEGRAL_MAX_PERCENT,
};

bool SpeedControl_IsConfigured(const SpeedProfile *profile)
{
    if (!profile) {
        return false;
    }
    const TrackingSpeedConfig *line = &profile->line;
    return isfinite(line->max_mm_s) && line->cruise_mm_s > 0 && line->cruise_mm_s <= line->max_mm_s &&
           isfinite(line->kp) && line->kp > 0 && isfinite(line->kd) && line->kd >= 0 &&
           line->steer_max_mm_s > 0 && line->steer_max_mm_s <= line->max_mm_s &&
           isfinite(line->curve_error_gain) && line->curve_error_gain >= 0 &&
           isfinite(line->curve_rate_gain) && line->curve_rate_gain >= 0 &&
           line->recovery_mm_s > 0 && line->recovery_mm_s <= line->cruise_mm_s &&
           isfinite(line->recovery_steer_gain) && line->recovery_steer_gain >= 0 &&
           line->recovery_steer_ratio >= 0 && line->recovery_steer_ratio <= 1 &&
           isfinite(profile->accel_mm_s2) && profile->accel_mm_s2 > 0 &&
           isfinite(profile->filter_tau_ms) && profile->filter_tau_ms >= 0 &&
           profile->pwm_max_percent >= CAR_ENCODER_CHECK_DUTY && profile->pwm_max_percent <= 100 &&
           profile->integral_max_percent >= 0 && profile->integral_max_percent <= profile->pwm_max_percent &&
           isfinite(profile->left.ff_slope) && profile->left.ff_slope > 0 &&
           isfinite(profile->right.ff_slope) && profile->right.ff_slope > 0 &&
           isfinite(profile->left.ff_offset_percent) && isfinite(profile->right.ff_offset_percent) &&
           isfinite(profile->left.kp) && profile->left.kp >= 0 && isfinite(profile->left.ki) && profile->left.ki >= 0 &&
           isfinite(profile->right.kp) && profile->right.kp >= 0 && isfinite(profile->right.ki) && profile->right.ki >= 0;
}

static void UpdateWheel(WheelSpeedControl *wheel, const WheelSpeedConfig *config, const SpeedProfile *profile,
                        float target_mm_s, float measured_mm_s, float dt_ms, float limit_percent)
{
    if (target_mm_s <= 0) {
        *wheel = (WheelSpeedControl){0};
        return;
    }
    float dt_s = dt_ms * 0.001f;
    /* 只限制上升斜率，降低目标时直接跟随，避障或停轮由上层立即制动。 */
    wheel->target_mm_s = fminf(target_mm_s, wheel->target_mm_s + profile->accel_mm_s2 * dt_s);
    if (!wheel->has_measurement || profile->filter_tau_ms == 0) {
        wheel->measured_mm_s = measured_mm_s;
        wheel->has_measurement = true;
    } else {
        float weight = dt_ms / (profile->filter_tau_ms + dt_ms);
        wheel->measured_mm_s += weight * (measured_mm_s - wheel->measured_mm_s);
    }

    float error_mm_s = wheel->target_mm_s - wheel->measured_mm_s;
    float ff_percent = config->ff_offset_percent + config->ff_slope * wheel->target_mm_s;
    float proportional_percent = config->kp * error_mm_s;
    float integral_limit = profile->integral_max_percent;
    float next_integral = Car_Clamp(wheel->integral_percent + config->ki * error_mm_s * dt_s,
                                    -integral_limit, integral_limit);
    float candidate_percent = ff_percent + proportional_percent + next_integral;
    /* 到达上下限后，只允许积分向解除饱和的方向移动。 */
    if (!(candidate_percent > limit_percent && error_mm_s > 0) &&
        !(candidate_percent < 0 && error_mm_s < 0)) {
        wheel->integral_percent = next_integral;
    }
    wheel->pwm_percent = Car_Clamp(ff_percent + proportional_percent + wheel->integral_percent, 0, limit_percent);
}

WheelDuty SpeedControl_Update(SpeedControl *control, const SpeedProfile *profile, WheelSpeed target,
                              const MotorStatus *motor, float duty_limit_percent)
{
    float limit_percent = fminf(duty_limit_percent, profile->pwm_max_percent);
    uint32_t dt_ms = motor->speed_sample_ms - control->last_sample_ms;
    if (dt_ms >= SPEED_PERIOD_MS) {
        control->last_sample_ms = motor->speed_sample_ms;
        UpdateWheel(&control->left, &profile->left, profile, target.left_mm_s, motor->left_mm_s,
                    (float)dt_ms, limit_percent);
        UpdateWheel(&control->right, &profile->right, profile, target.right_mm_s, motor->right_mm_s,
                    (float)dt_ms, limit_percent);
    }
    if (target.left_mm_s <= 0) {
        control->left = (WheelSpeedControl){0};
    }
    if (target.right_mm_s <= 0) {
        control->right = (WheelSpeedControl){0};
    }
    control->left.pwm_percent = fminf(control->left.pwm_percent, limit_percent);
    control->right.pwm_percent = fminf(control->right.pwm_percent, limit_percent);
    return (WheelDuty){control->left.pwm_percent, control->right.pwm_percent};
}
