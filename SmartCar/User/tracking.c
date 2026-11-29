/*
 * 将数字黑线偏差或 TURN_CTL 转为差速命令。无权控制电机许可。
 * app 按固定周期调用。观察 derivative、状态及两轮请求百分比。
 */
#include "tracking.h"
#include <math.h>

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
        float base_percent = fminf(config->speed_percent, CAR_LINE_RECOVERY_DUTY);
        float steer = Car_Clamp(tracking->previous_error * CAR_LINE_RECOVERY_GAIN,
                                -base_percent * CAR_LINE_RECOVERY_STEER_RATIO, base_percent * CAR_LINE_RECOVERY_STEER_RATIO);
        duty->left_percent = base_percent + steer;
        duty->right_percent = base_percent - steer;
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
