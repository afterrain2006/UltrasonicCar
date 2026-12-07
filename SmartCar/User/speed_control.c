/*
 * 左右轮独立速度内环与可控主动制动。
 * 只在编码器发布新样本后更新 PI 与制动状态，保留 12 秒基线方案 A 及 B1/B2/C 对照路径。
 */
#include "speed_control.h"
#include <math.h>

const SpeedProfile default_speed_profile = {
    .line = {
        .cruise_mm_s = CAR_SPEED_CRUISE_MM_S, .max_mm_s = CAR_SPEED_MAX_MM_S,
        .kp = CAR_SPEED_LINE_KP, .kd = CAR_SPEED_LINE_KD, .nonlinear_beta = CAR_SPEED_LINE_NONLINEAR_BETA,
        .steer_max_mm_s = CAR_SPEED_STEER_MAX_MM_S,
        .curve_error_gain = CAR_SPEED_CURVE_ERROR_GAIN, .curve_rate_gain = CAR_SPEED_CURVE_RATE_GAIN,
        .recovery_mm_s = CAR_SPEED_RECOVERY_MM_S, .recovery_steer_gain = CAR_SPEED_RECOVERY_STEER_GAIN,
        .recovery_steer_ratio = CAR_SPEED_RECOVERY_STEER_RATIO,
    },
    .left = {CAR_LEFT_SPEED_FF_OFFSET_PERCENT, CAR_LEFT_SPEED_FF_SLOPE, CAR_LEFT_SPEED_KP, CAR_LEFT_SPEED_KI},
    .right = {CAR_RIGHT_SPEED_FF_OFFSET_PERCENT, CAR_RIGHT_SPEED_FF_SLOPE, CAR_RIGHT_SPEED_KP, CAR_RIGHT_SPEED_KI},
    .brake = {
        .mode = (SpeedBrakeMode)CAR_SPEED_BRAKE_MODE_DEFAULT,
        .dyn_enter_overspeed_mm_s = CAR_BRAKE_DYN_ENTER_MM_S,
        .dyn_exit_overspeed_mm_s = CAR_BRAKE_DYN_EXIT_MM_S,
        .dyn_min_speed_mm_s = CAR_BRAKE_DYN_MIN_SPEED_MM_S,
        .dyn_kp_percent_per_mm_s = CAR_BRAKE_DYN_KP,
        .dyn_min_percent = CAR_BRAKE_DYN_MIN_PERCENT,
        .dyn_max_percent = CAR_BRAKE_DYN_MAX_PERCENT,
        .rev_enter_overspeed_mm_s = CAR_BRAKE_REV_ENTER_MM_S,
        .rev_exit_overspeed_mm_s = CAR_BRAKE_REV_EXIT_MM_S,
        .rev_min_speed_mm_s = CAR_BRAKE_REV_MIN_SPEED_MM_S,
        .rev_kp_percent_per_mm_s = CAR_BRAKE_REV_KP,
        .rev_max_percent = CAR_BRAKE_REV_MAX_PERCENT,
        .rev_slew_percent_per_s = CAR_BRAKE_REV_SLEW_PERCENT_S,
        .rev_max_duration_ms = CAR_BRAKE_REV_MAX_DURATION_MS,
        .rev_cooldown_ms = CAR_BRAKE_REV_COOLDOWN_MS,
    },
    .accel_mm_s2 = CAR_SPEED_ACCEL_MM_S2, .filter_tau_ms = CAR_SPEED_FILTER_TAU_MS,
    .pwm_max_percent = CAR_SPEED_PWM_MAX_PERCENT, .integral_max_percent = CAR_SPEED_INTEGRAL_MAX_PERCENT,
};

static bool IsBrakeConfigValid(const SpeedBrakeConfig *brake)
{
    if (brake->mode == SPEED_BRAKE_COAST_ONLY) {
        return true;
    }
    if (brake->mode > SPEED_BRAKE_REVERSE_LIMITED) {
        return false;
    }
    bool dyn_ok = isfinite(brake->dyn_enter_overspeed_mm_s) && isfinite(brake->dyn_exit_overspeed_mm_s) &&
                  brake->dyn_exit_overspeed_mm_s >= 0.0f &&
                  brake->dyn_enter_overspeed_mm_s > brake->dyn_exit_overspeed_mm_s &&
                  isfinite(brake->dyn_min_speed_mm_s) && brake->dyn_min_speed_mm_s >= 0.0f &&
                  isfinite(brake->dyn_kp_percent_per_mm_s) && brake->dyn_kp_percent_per_mm_s >= 0.0f &&
                  isfinite(brake->dyn_min_percent) && isfinite(brake->dyn_max_percent) &&
                  brake->dyn_min_percent >= CAR_BRAKE_PWM_MIN_AWAKE_PERCENT &&
                  brake->dyn_min_percent <= brake->dyn_max_percent &&
                  brake->dyn_max_percent <= 100.0f;
    if (!dyn_ok) {
        return false;
    }
    if (brake->mode != SPEED_BRAKE_REVERSE_LIMITED) {
        return true;
    }
    return isfinite(brake->rev_enter_overspeed_mm_s) && isfinite(brake->rev_exit_overspeed_mm_s) &&
           brake->rev_exit_overspeed_mm_s >= 0.0f &&
           brake->rev_enter_overspeed_mm_s > brake->rev_exit_overspeed_mm_s &&
           isfinite(brake->rev_min_speed_mm_s) && brake->rev_min_speed_mm_s > 0.0f &&
           isfinite(brake->rev_kp_percent_per_mm_s) && brake->rev_kp_percent_per_mm_s >= 0.0f &&
           isfinite(brake->rev_max_percent) && brake->rev_max_percent > 0.0f &&
           brake->rev_max_percent <= CAR_BRAKE_REV_ABS_MAX_PERCENT &&
           isfinite(brake->rev_slew_percent_per_s) && brake->rev_slew_percent_per_s > 0.0f &&
           brake->rev_max_duration_ms > 0u;
}

bool SpeedControl_IsConfigured(const SpeedProfile *profile)
{
    if (!profile) {
        return false;
    }
    const TrackingSpeedConfig *line = &profile->line;
    return isfinite(line->max_mm_s) && line->cruise_mm_s > 0.0f && line->cruise_mm_s <= line->max_mm_s &&
           isfinite(line->kp) && line->kp > 0.0f && isfinite(line->kd) && line->kd >= 0.0f &&
           isfinite(line->nonlinear_beta) && line->nonlinear_beta >= 0.0f &&
           line->steer_max_mm_s > 0.0f && line->steer_max_mm_s <= line->max_mm_s &&
           isfinite(line->curve_error_gain) && line->curve_error_gain >= 0.0f &&
           isfinite(line->curve_rate_gain) && line->curve_rate_gain >= 0.0f &&
           line->recovery_mm_s > 0.0f && line->recovery_mm_s <= line->cruise_mm_s &&
           isfinite(line->recovery_steer_gain) && line->recovery_steer_gain >= 0.0f &&
           line->recovery_steer_ratio >= 0.0f && line->recovery_steer_ratio <= 1.0f &&
           isfinite(profile->accel_mm_s2) && profile->accel_mm_s2 > 0.0f &&
           isfinite(profile->filter_tau_ms) && profile->filter_tau_ms >= 0.0f &&
           profile->pwm_max_percent >= CAR_ENCODER_CHECK_DUTY && profile->pwm_max_percent <= 100.0f &&
           profile->integral_max_percent >= 0.0f && profile->integral_max_percent <= profile->pwm_max_percent &&
           isfinite(profile->left.ff_slope) && profile->left.ff_slope > 0.0f &&
           isfinite(profile->right.ff_slope) && profile->right.ff_slope > 0.0f &&
           isfinite(profile->left.ff_offset_percent) && isfinite(profile->right.ff_offset_percent) &&
           isfinite(profile->left.kp) && profile->left.kp >= 0.0f &&
           isfinite(profile->left.ki) && profile->left.ki >= 0.0f &&
           isfinite(profile->right.kp) && profile->right.kp >= 0.0f &&
           isfinite(profile->right.ki) && profile->right.ki >= 0.0f &&
           IsBrakeConfigValid(&profile->brake);
}

static uint16_t SaturatingAddU16(uint16_t base, uint32_t delta)
{
    uint32_t sum = (uint32_t)base + delta;
    return sum > 60000u ? 60000u : (uint16_t)sum;
}

static uint16_t SaturatingSubU16(uint16_t base, uint32_t delta)
{
    return delta >= (uint32_t)base ? 0u : (uint16_t)((uint32_t)base - delta);
}

static void SetFullDynamicBrake(WheelSpeedControl *wheel, SpeedBrakeMode mode)
{
    wheel->drive_percent = 0.0f;
    wheel->brake_percent = 100.0f;
    wheel->pwm_percent = 0.0f;
    wheel->reverse_duty_percent = 0.0f;
    wheel->reverse_active_ms = 0u;
    wheel->brake_state = WHEEL_BRAKE_STATE_DYNAMIC;
    if (mode == SPEED_BRAKE_COAST_ONLY) {
        wheel->command = (WheelCommand){.duty_percent = 0.0f, .mode = WHEEL_ACT_DRIVE_FAST_DECAY};
    } else {
        wheel->command = (WheelCommand){.duty_percent = 100.0f, .mode = WHEEL_ACT_DYNAMIC_BRAKE};
    }
}

static void ApplyDynamicBrake(WheelSpeedControl *wheel, const SpeedBrakeConfig *brake,
                              float overspeed_mm_s, float exit_threshold_mm_s)
{
    /* 动态制动期间纯冻结积分（不清零已学习的接地负载偏置），避免退出制动后掉入接地死区。 */
    float excess_mm_s = fmaxf(0.0f, overspeed_mm_s - exit_threshold_mm_s);
    float brake_duty = Car_Clamp(brake->dyn_min_percent + brake->dyn_kp_percent_per_mm_s * excess_mm_s,
                                 brake->dyn_min_percent, brake->dyn_max_percent);
    wheel->drive_percent = 0.0f;
    wheel->brake_percent = brake_duty;
    wheel->pwm_percent = 0.0f;
    wheel->reverse_duty_percent = 0.0f;
    wheel->reverse_active_ms = 0u;
    wheel->brake_state = WHEEL_BRAKE_STATE_DYNAMIC;
    wheel->command = (WheelCommand){.duty_percent = brake_duty, .mode = WHEEL_ACT_DYNAMIC_BRAKE};
}

static void ApplySlowDecayMix(WheelSpeedControl *wheel, const SpeedBrakeConfig *brake,
                              float overspeed_mm_s, float limit_percent)
{
    /* 减速混控期间纯冻结积分，避免退出制动后重新爬坡。 */
    /* 慢衰减线性基准不叠加快衰减死区截距，避免减速段稳态悬停在目标上方。 */
    float slow_decay_base = wheel->target_mm_s * 0.04f;
    float mix_duty = Car_Clamp(slow_decay_base - brake->dyn_kp_percent_per_mm_s * overspeed_mm_s,
                               0.0f, limit_percent);
    wheel->drive_percent = mix_duty;
    wheel->brake_percent = 100.0f - mix_duty;
    wheel->pwm_percent = mix_duty;
    wheel->reverse_duty_percent = 0.0f;
    wheel->reverse_active_ms = 0u;
    wheel->brake_state = WHEEL_BRAKE_STATE_SLOW_DECAY;
    wheel->command = (WheelCommand){.duty_percent = mix_duty, .mode = WHEEL_ACT_DRIVE_SLOW_DECAY};
}

static void ApplyLimitedReverse(WheelSpeedControl *wheel, const SpeedBrakeConfig *brake,
                                float overspeed_mm_s, float dt_s, uint32_t dt_ms, float limit_percent)
{
    /* 反向制动期间纯冻结积分，确保无扰切回正向驱动。 */
    float rev_cap = fminf(fminf(brake->rev_max_percent, CAR_BRAKE_REV_ABS_MAX_PERCENT), limit_percent);
    float excess_mm_s = fmaxf(0.0f, overspeed_mm_s - brake->rev_exit_overspeed_mm_s);
    float rev_target = Car_Clamp(brake->rev_kp_percent_per_mm_s * excess_mm_s, 0.0f, rev_cap);
    float max_step = brake->rev_slew_percent_per_s * dt_s;
    wheel->reverse_duty_percent = Car_Clamp(rev_target,
                                            wheel->reverse_duty_percent - max_step,
                                            wheel->reverse_duty_percent + max_step);
    wheel->reverse_active_ms = SaturatingAddU16(wheel->reverse_active_ms, dt_ms);
    wheel->brake_state = WHEEL_BRAKE_STATE_REVERSE;
    if (wheel->reverse_duty_percent <= 0.0f) {
        wheel->drive_percent = 0.0f;
        wheel->brake_percent = 100.0f;
        wheel->pwm_percent = 0.0f;
        wheel->command = (WheelCommand){.duty_percent = 100.0f, .mode = WHEEL_ACT_DYNAMIC_BRAKE};
    } else {
        wheel->drive_percent = -wheel->reverse_duty_percent;
        wheel->brake_percent = -wheel->reverse_duty_percent;
        wheel->pwm_percent = -wheel->reverse_duty_percent;
        /* 采用慢衰减反向制动（IN1=100-R, IN2=100），确保任意 R>0 制动力严格高于 100% 动态制动。 */
        wheel->command = (WheelCommand){.duty_percent = wheel->reverse_duty_percent,
                                        .mode = WHEEL_ACT_REVERSE_SLOW_DECAY};
    }
}

static void ApplyDrivePi(WheelSpeedControl *wheel, const WheelSpeedConfig *config, const SpeedProfile *profile,
                         float error_mm_s, float dt_s, float limit_percent)
{
    float integral_limit = profile->integral_max_percent;
    float next_integral = Car_Clamp(wheel->integral_percent + config->ki * error_mm_s * dt_s,
                                    -integral_limit, integral_limit);
    float candidate_percent = wheel->ff_percent + wheel->p_percent + next_integral;
    /* 到达上下限后，只允许积分向解除饱和的方向移动。 */
    if (!(candidate_percent > limit_percent && error_mm_s > 0.0f) &&
        !(candidate_percent < 0.0f && error_mm_s < 0.0f)) {
        wheel->integral_percent = next_integral;
    }
    float duty = Car_Clamp(wheel->ff_percent + wheel->p_percent + wheel->integral_percent, 0.0f, limit_percent);
    wheel->drive_percent = duty;
    wheel->pwm_percent = duty;
    wheel->reverse_duty_percent = 0.0f;
    wheel->reverse_active_ms = 0u;
    wheel->command = (WheelCommand){.duty_percent = duty, .mode = WHEEL_ACT_DRIVE_FAST_DECAY};
    if (duty == 0.0f) {
        wheel->brake_state = WHEEL_BRAKE_STATE_DYNAMIC;
        wheel->brake_percent = 100.0f;
    } else {
        wheel->brake_state = WHEEL_BRAKE_STATE_DRIVE;
        wheel->brake_percent = 0.0f;
    }
}

static void UpdateWheel(WheelSpeedControl *wheel, const WheelSpeedConfig *config, const SpeedProfile *profile,
                        float target_mm_s, float measured_mm_s, uint32_t dt_ms, float limit_percent)
{
    float dt_ms_f = (float)dt_ms;
    float dt_s = dt_ms_f * 0.001f;
    wheel->raw_measured_mm_s = measured_mm_s;
    if (!wheel->has_measurement || profile->filter_tau_ms == 0.0f) {
        wheel->measured_mm_s = measured_mm_s;
        wheel->has_measurement = true;
    } else {
        float weight = dt_ms_f / (profile->filter_tau_ms + dt_ms_f);
        wheel->measured_mm_s += weight * (measured_mm_s - wheel->measured_mm_s);
    }

    const SpeedBrakeConfig *brake = &profile->brake;
    if (wheel->brake_state != WHEEL_BRAKE_STATE_REVERSE && wheel->reverse_cooldown_ms > 0u) {
        wheel->reverse_cooldown_ms = SaturatingSubU16(wheel->reverse_cooldown_ms, dt_ms);
    }

    if (target_mm_s <= 0.0f) {
        wheel->target_mm_s = 0.0f;
        wheel->ff_percent = 0.0f;
        wheel->p_percent = 0.0f;
        /* 主动制动模式下短暂停轮保留冻结积分（防出弯内轮掉死区），方案 A 基线维持清零。 */
        if (brake->mode == SPEED_BRAKE_COAST_ONLY) {
            wheel->integral_percent = 0.0f;
        }
        float overspeed_mm_s = wheel->measured_mm_s;
        if (brake->mode == SPEED_BRAKE_REVERSE_LIMITED) {
            bool in_reverse = wheel->brake_state == WHEEL_BRAKE_STATE_REVERSE;
            bool speed_ok = wheel->measured_mm_s > brake->rev_min_speed_mm_s;
            bool duration_ok = wheel->reverse_active_ms < brake->rev_max_duration_ms;
            if (in_reverse) {
                if (speed_ok && overspeed_mm_s > brake->rev_exit_overspeed_mm_s && duration_ok) {
                    ApplyLimitedReverse(wheel, brake, overspeed_mm_s, dt_s, dt_ms, limit_percent);
                    return;
                }
                if (!duration_ok) {
                    wheel->reverse_cooldown_ms = brake->rev_cooldown_ms;
                }
            } else if (speed_ok && wheel->reverse_cooldown_ms == 0u &&
                       overspeed_mm_s >= brake->rev_enter_overspeed_mm_s) {
                wheel->reverse_active_ms = 0u;
                wheel->reverse_duty_percent = 0.0f;
                ApplyLimitedReverse(wheel, brake, overspeed_mm_s, dt_s, dt_ms, limit_percent);
                return;
            }
        }
        SetFullDynamicBrake(wheel, brake->mode);
        return;
    }

    /* 只限制上升斜率，降低目标时直接跟随，便于入弯及时触发主动减速。 */
    wheel->target_mm_s = fminf(target_mm_s, wheel->target_mm_s + profile->accel_mm_s2 * dt_s);
    float error_mm_s = wheel->target_mm_s - wheel->measured_mm_s;
    float overspeed_mm_s = -error_mm_s;
    wheel->ff_percent = config->ff_offset_percent + config->ff_slope * wheel->target_mm_s;
    wheel->p_percent = config->kp * error_mm_s;

    if (brake->mode == SPEED_BRAKE_COAST_ONLY) {
        ApplyDrivePi(wheel, config, profile, error_mm_s, dt_s, limit_percent);
        return;
    }

    if (brake->mode == SPEED_BRAKE_REVERSE_LIMITED) {
        bool in_reverse = wheel->brake_state == WHEEL_BRAKE_STATE_REVERSE;
        bool speed_ok = wheel->measured_mm_s > brake->rev_min_speed_mm_s;
        bool duration_ok = wheel->reverse_active_ms < brake->rev_max_duration_ms;
        if (in_reverse) {
            if (speed_ok && overspeed_mm_s > brake->rev_exit_overspeed_mm_s && duration_ok) {
                ApplyLimitedReverse(wheel, brake, overspeed_mm_s, dt_s, dt_ms, limit_percent);
                return;
            }
            if (!duration_ok) {
                wheel->reverse_cooldown_ms = brake->rev_cooldown_ms;
            }
            wheel->reverse_duty_percent = 0.0f;
            wheel->reverse_active_ms = 0u;
        } else if (speed_ok && wheel->reverse_cooldown_ms == 0u &&
                   overspeed_mm_s >= brake->rev_enter_overspeed_mm_s) {
            wheel->reverse_active_ms = 0u;
            wheel->reverse_duty_percent = 0.0f;
            ApplyLimitedReverse(wheel, brake, overspeed_mm_s, dt_s, dt_ms, limit_percent);
            return;
        }
    }

    /* 速度自适应动态制动门槛：低目标内轮秒刹，高目标外轮抗轻载打滑与编码器跳变自刹。 */
    float dyn_enter_mm_s = brake->dyn_enter_overspeed_mm_s +
                           CAR_BRAKE_DYN_ENTER_SPEED_GAIN * wheel->target_mm_s;
    float dyn_exit_mm_s = brake->dyn_exit_overspeed_mm_s +
                          CAR_BRAKE_DYN_EXIT_SPEED_GAIN * wheel->target_mm_s;
    bool in_dynamic = wheel->brake_state == WHEEL_BRAKE_STATE_DYNAMIC ||
                      wheel->brake_state == WHEEL_BRAKE_STATE_SLOW_DECAY;
    bool dyn_active = wheel->measured_mm_s >= brake->dyn_min_speed_mm_s &&
                      (in_dynamic ? (overspeed_mm_s > dyn_exit_mm_s)
                                  : (overspeed_mm_s >= dyn_enter_mm_s));
    if (dyn_active) {
        if (brake->mode == SPEED_BRAKE_SLOW_DECAY_MIX) {
            ApplySlowDecayMix(wheel, brake, overspeed_mm_s, limit_percent);
        } else {
            ApplyDynamicBrake(wheel, brake, overspeed_mm_s, dyn_exit_mm_s);
        }
        return;
    }

    ApplyDrivePi(wheel, config, profile, error_mm_s, dt_s, limit_percent);
}

static void ClampWheelOutput(WheelSpeedControl *wheel, float limit_percent)
{
    if (wheel->command.mode == WHEEL_ACT_DYNAMIC_BRAKE) {
        return;
    }
    if (wheel->command.mode == WHEEL_ACT_DRIVE_SLOW_DECAY) {
        wheel->command.duty_percent = fminf(wheel->command.duty_percent, limit_percent);
        wheel->drive_percent = wheel->command.duty_percent;
        wheel->brake_percent = 100.0f - wheel->command.duty_percent;
        wheel->pwm_percent = wheel->command.duty_percent;
        return;
    }
    if (wheel->command.mode == WHEEL_ACT_REVERSE_SLOW_DECAY) {
        wheel->command.duty_percent = fminf(wheel->command.duty_percent, limit_percent);
        wheel->drive_percent = -wheel->command.duty_percent;
        wheel->brake_percent = -wheel->command.duty_percent;
        wheel->pwm_percent = -wheel->command.duty_percent;
        return;
    }
    wheel->command.duty_percent = Car_Clamp(wheel->command.duty_percent, -limit_percent, limit_percent);
    wheel->pwm_percent = wheel->command.duty_percent;
    wheel->drive_percent = wheel->command.duty_percent;
    if (wheel->command.duty_percent < 0.0f) {
        wheel->brake_percent = wheel->command.duty_percent;
    }
}

MotorCommand SpeedControl_UpdateCommand(SpeedControl *control, const SpeedProfile *profile, WheelSpeed target,
                                        const MotorStatus *motor, float duty_limit_percent)
{
    float limit_percent = fminf(duty_limit_percent, profile->pwm_max_percent);
    uint32_t dt_ms = motor->speed_sample_ms - control->last_sample_ms;
    if (dt_ms >= SPEED_PERIOD_MS) {
        control->last_sample_ms = motor->speed_sample_ms;
        UpdateWheel(&control->left, &profile->left, profile, target.left_mm_s, motor->left_mm_s,
                    dt_ms, limit_percent);
        UpdateWheel(&control->right, &profile->right, profile, target.right_mm_s, motor->right_mm_s,
                    dt_ms, limit_percent);
    }
    /* 非编码器更新周期收到停轮命令时立即切入双高制动；主动制动模式保留冻结积分。 */
    if (target.left_mm_s <= 0.0f && control->left.target_mm_s > 0.0f) {
        control->left.target_mm_s = 0.0f;
        control->left.ff_percent = 0.0f;
        control->left.p_percent = 0.0f;
        if (profile->brake.mode == SPEED_BRAKE_COAST_ONLY) {
            control->left.integral_percent = 0.0f;
        }
        SetFullDynamicBrake(&control->left, profile->brake.mode);
    }
    if (target.right_mm_s <= 0.0f && control->right.target_mm_s > 0.0f) {
        control->right.target_mm_s = 0.0f;
        control->right.ff_percent = 0.0f;
        control->right.p_percent = 0.0f;
        if (profile->brake.mode == SPEED_BRAKE_COAST_ONLY) {
            control->right.integral_percent = 0.0f;
        }
        SetFullDynamicBrake(&control->right, profile->brake.mode);
    }
    ClampWheelOutput(&control->left, limit_percent);
    ClampWheelOutput(&control->right, limit_percent);
    return (MotorCommand){.left = control->left.command, .right = control->right.command};
}

WheelDuty SpeedControl_Update(SpeedControl *control, const SpeedProfile *profile, WheelSpeed target,
                              const MotorStatus *motor, float duty_limit_percent)
{
    (void)SpeedControl_UpdateCommand(control, profile, target, motor, duty_limit_percent);
    return (WheelDuty){control->left.pwm_percent, control->right.pwm_percent};
}
