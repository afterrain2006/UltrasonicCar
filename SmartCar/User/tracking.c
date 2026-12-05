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

TrackingResult Tracking_UpdateSpeed(Tracking *tracking, const TrackingSpeedConfig *config,
                                    IrReading reading, uint32_t now_ms, float travel_mm, WheelSpeed *target)
{
    *target = (WheelSpeed){0};
    TrackingResult result = UpdateLine(tracking, reading, now_ms, travel_mm);
    if (result == TRACK_STOP) {
        return result;
    }

    float base_mm_s, steer_mm_s;
    if (result == TRACK_RECOVERING) {
        /* 丢线时沿最后一次偏差方向低速找线，使用独立的速度和转向增益。 */
        base_mm_s = config->recovery_mm_s;
        float limit_mm_s = base_mm_s * config->recovery_steer_ratio;
        steer_mm_s = Car_Clamp(config->recovery_steer_gain * tracking->previous_error, -limit_mm_s, limit_mm_s);
    } else {
        float derivative = tracking->derivative;
        /* PD 的输出是两轮速度差的一半，入弯减速作用在两轮共同的目标速度上。 */
        steer_mm_s = Car_Clamp(config->kp * reading.error + config->kd * derivative,
                               -config->steer_max_mm_s, config->steer_max_mm_s);
        float reduction_mm_s = config->curve_error_gain * fabsf(reading.error) +
                               config->curve_rate_gain * fabsf(derivative);
        base_mm_s = fmaxf(config->cruise_mm_s - reduction_mm_s, config->cruise_mm_s * CAR_LINE_CURVE_MIN_FACTOR);
    }
    target->left_mm_s = Car_Clamp(base_mm_s + steer_mm_s, 0, config->max_mm_s);
    target->right_mm_s = Car_Clamp(base_mm_s - steer_mm_s, 0, config->max_mm_s);
    return result;
}
