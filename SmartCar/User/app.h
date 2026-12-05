#ifndef SMARTCAR_APP_H
#define SMARTCAR_APP_H
#include "target.h"
#include "speed_control.h"

typedef enum { CAR_IDLE, CAR_TRACKING, CAR_STOPPING, CAR_WAIT_PROBE, CAR_PROBING,
               CAR_FINISHED, CAR_FAULT } CarState;

typedef enum { CAR_REASON_BOOT, CAR_REASON_START, CAR_REASON_OBSTACLE, CAR_REASON_STOPPED,
               CAR_REASON_PROBE_KEY, CAR_REASON_COMPLETE, CAR_REASON_RUN_EN, CAR_REASON_LINE, CAR_REASON_RANGE,
               CAR_REASON_ENCODER, CAR_REASON_STOP_TIMEOUT, CAR_REASON_TARGET,
               CAR_REASON_INTERLOCK, CAR_REASON_INIT } CarReason;

typedef struct {
    CarState state;
    CarReason reason;
    uint32_t state_entered_ms;
    int16_t servo_deg;
    bool run_en_confirmed, optical_on, buzzer_on;
} CarStatus;

typedef struct {
    uint32_t elapsed_ms;
    WheelSpeed speed;
} CalibrationSample;

typedef struct {
    float pwm_percent;
    WheelSpeed mean, min, max;
    uint32_t samples, trace_count;
    bool active, complete;
    CalibrationSample trace[CALIBRATION_TRACE_CAPACITY];
} MotorCalibration;

void App_Init(uint16_t obstacle_stop_distance_mm, TrackingDriveMode drive_mode, const SpeedProfile *profile);
void App_Update(void);
void App_EmergencyOutputs(void);
/* 供测试和诊断读取状态，不向执行器写入指令。 */
const CarStatus *App_Status(void);
const Target *App_Target(void);
const MotorCalibration *App_Calibration(void);
bool App_BeepPattern(uint32_t elapsed_ms);
#endif
