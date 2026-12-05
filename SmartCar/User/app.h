#ifndef SMARTCAR_APP_H
#define SMARTCAR_APP_H
#include "target.h"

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

void App_Init(uint16_t obstacle_stop_distance_mm);
void App_Update(void);
void App_EmergencyOutputs(void);
/* 供测试和诊断读取状态，不向执行器写入指令。 */
const CarStatus *App_Status(void);
const Target *App_Target(void);
bool App_BeepPattern(uint32_t elapsed_ms);
#endif
