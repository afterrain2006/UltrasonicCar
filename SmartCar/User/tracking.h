#ifndef SMARTCAR_TRACKING_H
#define SMARTCAR_TRACKING_H
#include "infrared.h"
typedef enum { DIGITAL_PD, ANALOG_DIRECT } TrackingMode;
typedef enum { TRACK_OK, TRACK_RECOVERING, TRACK_STOP } TrackingResult;
typedef struct {
    uint32_t last_ms, lost_since_ms;
    float previous_error, derivative, lost_since_mm;
    bool has_previous, recovering;
} Tracking;
void Tracking_Reset(Tracking *tracking);
TrackingResult Tracking_Update(Tracking *tracking, TrackingMode mode, const CarConfig *config,
                               IrReading reading, uint32_t now_ms, float travel_mm, WheelDuty *duty);
#endif
