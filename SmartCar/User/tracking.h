#ifndef SMARTCAR_TRACKING_H
#define SMARTCAR_TRACKING_H
#include "infrared.h"
typedef enum { DIGITAL_PD, ANALOG_DIRECT } TrackingMode;
typedef enum { TRACK_OK, TRACK_RECOVERING, TRACK_STOP } TrackingResult;
typedef struct {
    uint32_t last_ms, lost_since_ms;
    float previous_error, derivative, lost_since_mm, last_base_mm_s;
    bool has_previous, recovering;
} Tracking;
typedef struct {
    float cruise_mm_s, max_mm_s, kp, kd, nonlinear_beta, steer_max_mm_s;
    float curve_error_gain, curve_rate_gain;
    float recovery_mm_s, recovery_steer_gain, recovery_steer_ratio;
} TrackingSpeedConfig;

/* 原占空比开环，供调试对照和模拟备用模式使用。 */
TrackingResult Tracking_Update(Tracking *tracking, TrackingMode mode, const CarConfig *config,
                               IrReading reading, uint32_t now_ms, float travel_mm, WheelDuty *duty);
TrackingResult Tracking_UpdateSpeed(Tracking *tracking, const TrackingSpeedConfig *config,
                                    IrReading reading, uint32_t now_ms, float travel_mm, WheelSpeed *target);
#endif
