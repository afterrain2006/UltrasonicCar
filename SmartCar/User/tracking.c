/*
 * 共享黑线识别历史和丢线保护。闭环路径给出轮速目标，开环保留占空比对照。
 */
#include "tracking.h"
#include <math.h>

static TrackingResult UpdateLine(Tracking *tracking, IrReading reading, uint32_t now_ms, float travel_mm)
{
    if (reading.state == IR_FAULT) {
        return TRACK_STOP;
    }
    if (reading.state != IR_NORMAL) {
        if (!tracking->recovering) {
            tracking->recovering = true;
            tracking->lost_since_ms = now_ms;
            tracking->lost_since_mm = travel_mm;
        }
        if (!tracking->has_previous || now_ms - tracking->lost_since_ms >= LINE_RECOVERY_MS ||
            travel_mm - tracking->lost_since_mm >= LINE_RECOVERY_MM) {
            return TRACK_STOP;
        }
        return TRACK_RECOVERING;
    }

    /* 恢复黑线的第一帧不做差分，避免把缺失区间当作一个采样周期。 */
    float derivative = 0;
    uint32_t elapsed_ms = now_ms - tracking->last_ms;
    if (tracking->has_previous && !tracking->recovering && elapsed_ms != 0u) {
        float elapsed_s = (float)elapsed_ms * 0.001f;
        float instantaneous = (reading.error - tracking->previous_error) / elapsed_s;
        /* 一阶低通：alpha = dt/(tau+dt)，抑制数字红外跳变造成的差分尖峰。 */
        float weight = elapsed_s / (CAR_LINE_DERIVATIVE_TAU_S + elapsed_s);
        derivative = tracking->derivative + weight * (instantaneous - tracking->derivative);
    }
    tracking->recovering = false;
    tracking->has_previous = true;
    tracking->last_ms = now_ms;
    tracking->derivative = derivative;
    tracking->previous_error = reading.error;
    return TRACK_OK;
}

TrackingResult Tracking_Update(Tracking *tracking, TrackingMode mode, const CarConfig *config,
                               IrReading reading, uint32_t now_ms, float travel_mm, WheelDuty *duty)
{
    *duty = (WheelDuty){0};
    if (reading.state == IR_FAULT || (mode == ANALOG_DIRECT && !reading.turn_valid)) {
        return TRACK_STOP;
    }
    if (config->speed_percent <= 0) {
        *tracking = (Tracking){0};
        return TRACK_OK;
    }
    TrackingResult result = UpdateLine(tracking, reading, now_ms, travel_mm);
    if (result == TRACK_STOP) {
        return result;
    }
    if (result == TRACK_RECOVERING) {
        float base_percent = fminf(config->speed_percent, CAR_LINE_RECOVERY_DUTY);
        float limit_percent = base_percent * CAR_LINE_RECOVERY_STEER_RATIO;
        float steer_percent = Car_Clamp(tracking->previous_error * CAR_LINE_RECOVERY_GAIN,
                                        -limit_percent, limit_percent);
        *duty = (WheelDuty){base_percent + steer_percent, base_percent - steer_percent};
        return result;
    }
    float derivative = tracking->derivative;
    float steering_percent;
    if (mode == DIGITAL_PD) {
        /* u = Kp*e + Kd*de/dt，u 是在两轮基准占空比上加减的百分点。 */
        steering_percent = config->kp * reading.error + config->kd * derivative;
    } else {
        /* TURN_CTL 已经过外部模拟 PID，电压相对中点的偏差直接换算为占空比。 */
        float offset_mv = (float)reading.turn_mv - (float)config->analog_center_mv;
        steering_percent = offset_mv * config->analog_duty_per_mv;
    }
    steering_percent = Car_Clamp(steering_percent, -CAR_STEER_MAX_DUTY, CAR_STEER_MAX_DUTY);
    float curve_reduction_percent = CAR_LINE_CURVE_ERROR_GAIN * fabsf(reading.error) +
                      CAR_LINE_CURVE_RATE_GAIN * fabsf(derivative);
    float base_percent = fmaxf(config->speed_percent - curve_reduction_percent, config->speed_percent * CAR_LINE_CURVE_MIN_FACTOR);
    duty->left_percent = Car_Clamp(base_percent + steering_percent, 0, 100);
    duty->right_percent = Car_Clamp(base_percent - steering_percent, 0, 100);
    return TRACK_OK;
}

/* 仅当 IR_MULTIPLE 恰好由单条黑线内的单个 1 位缺口引起（如 10110000 -> 11110000）时修补，
 * 避免单路红外反光漏检在 S 弯翻折点清零微分 D；双线（如 10000001）与全黑（0xFF）绝不修补。 */
static bool RepairSingleBitGap(IrReading *reading)
{
    if (reading->state != IR_MULTIPLE) {
        return false;
    }
    uint8_t b = reading->black;
    uint8_t filled = (uint8_t)(b | ((b >> 1) & (b << 1)));
    if (filled == b || filled == 0xFFu) {
        return false;
    }
    uint8_t lowbit = (uint8_t)(filled & (uint8_t)((uint8_t)~filled + 1u));
    uint8_t shifted = (uint8_t)(filled + lowbit);
    if ((shifted & (uint8_t)(shifted - 1u)) != 0u) {
        return false;
    }
    int first = -1, last = -1;
    for (int i = 0; i < 8; ++i) {
        if ((filled & (1u << i)) != 0u) {
            if (first < 0) {
                first = i;
            }
            last = i;
        }
    }
    reading->black = filled;
    reading->error = (float)(first + last - 7);
    reading->state = IR_NORMAL;
    return true;
}

static float CurveErrorReduction(const TrackingSpeedConfig *config, float error)
{
    float abs_error = fabsf(error);
    float error_scale = CAR_SPEED_CURVE_LINEAR_RATIO +
                        (1.0f - CAR_SPEED_CURVE_LINEAR_RATIO) * (abs_error * 0.2f);
    return config->curve_error_gain * abs_error * error_scale;
}

TrackingResult Tracking_UpdateSpeed(Tracking *tracking, const TrackingSpeedConfig *config,
                                    IrReading reading, uint32_t now_ms, float travel_mm, WheelSpeed *target)
{
    *target = (WheelSpeed){0};
    (void)RepairSingleBitGap(&reading);
    /* 120 ms 内拒绝跨端瞬移（如 +7 -> -7），防止急弯边缘扫到相邻黑线导致瞬间反打冲出赛道。 */
    if (tracking->has_previous && reading.state == IR_NORMAL &&
        now_ms - tracking->last_ms <= CAR_SPEED_IR_TELEPORT_GUARD_MS &&
        fabsf(reading.error - tracking->previous_error) >= CAR_SPEED_IR_MAX_STEP_ERROR) {
        reading.state = IR_LOST;
    }
    TrackingResult result = UpdateLine(tracking, reading, now_ms, travel_mm);
    if (result == TRACK_STOP) {
        return result;
    }

    float base_mm_s, steer_mm_s;
    if (result == TRACK_RECOVERING) {
        bool brief_multiple = (reading.state == IR_MULTIPLE) &&
                              (now_ms - tracking->lost_since_ms <= CAR_SPEED_IR_MULTIPLE_HOLD_MS);
        if (brief_multiple) {
            /* IR_MULTIPLE 短暂双线（<=30ms）：沿用上帧有效偏差转向并保速不加速，避免误触发双轮急刹。 */
            float hold_error = tracking->previous_error;
            float e_norm = hold_error / 7.0f;
            float kp_eff = config->kp * (1.0f + config->nonlinear_beta * e_norm * e_norm);
            steer_mm_s = Car_Clamp(kp_eff * hold_error, -config->steer_max_mm_s, config->steer_max_mm_s);
            float hold_base = fmaxf(config->cruise_mm_s - CurveErrorReduction(config, hold_error),
                                    config->cruise_mm_s * CAR_SPEED_CURVE_MIN_FACTOR);
            base_mm_s = (tracking->last_base_mm_s > 0.0f) ? fminf(tracking->last_base_mm_s, hold_base) : hold_base;
        } else {
            /* 丢线或持续异常时沿最后一次偏差方向低速找线，使用独立的速度和转向增益。 */
            base_mm_s = config->recovery_mm_s;
            float limit_mm_s = base_mm_s * config->recovery_steer_ratio;
            steer_mm_s = Car_Clamp(config->recovery_steer_gain * tracking->previous_error, -limit_mm_s, limit_mm_s);
        }
    } else {
        float derivative = tracking->derivative;
        /* 非线性比例增益：直道小偏差柔顺，急弯大偏差自动增强转向。 */
        float e_norm = reading.error / 7.0f;
        float kp_eff = config->kp * (1.0f + config->nonlinear_beta * e_norm * e_norm);
        steer_mm_s = Car_Clamp(kp_eff * reading.error + config->kd * derivative,
                               -config->steer_max_mm_s, config->steer_max_mm_s);
        /* 误差发散（e*D>0），或全偏差区间出现急 S 弯剧烈甩尾翻折（|D|>阈值）时均触发微分减速。
         * 偏差减速采用二次混合曲线：|e|<=2 轻减速释放直道与缓弯速度，|e|=5~6 满幅减速守住弯心。 */
        float growing_rate = 0.0f;
        if (reading.error * derivative > 0.0f || fabsf(derivative) > CAR_SPEED_S_CURVE_RATE_THRESHOLD) {
            growing_rate = fabsf(derivative);
        }
        float reduction_mm_s = CurveErrorReduction(config, reading.error) +
                               config->curve_rate_gain * growing_rate;
        base_mm_s = fmaxf(config->cruise_mm_s - reduction_mm_s, config->cruise_mm_s * CAR_SPEED_CURVE_MIN_FACTOR);
    }
    tracking->last_base_mm_s = base_mm_s;
    float left_mm_s = base_mm_s + steer_mm_s;
    float right_mm_s = base_mm_s - steer_mm_s;
    /* 外侧轮触及上限时把多余差速需求转移到内侧轮，避免高速急弯损失转向半径。 */
    if (left_mm_s > config->max_mm_s) {
        right_mm_s -= (left_mm_s - config->max_mm_s);
        left_mm_s = config->max_mm_s;
    } else if (right_mm_s > config->max_mm_s) {
        left_mm_s -= (right_mm_s - config->max_mm_s);
        right_mm_s = config->max_mm_s;
    }
    target->left_mm_s = Car_Clamp(left_mm_s, 0.0f, config->max_mm_s);
    target->right_mm_s = Car_Clamp(right_mm_s, 0.0f, config->max_mm_s);
    return result;
}
