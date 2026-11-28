#ifndef SMARTCAR_APP_H
#define SMARTCAR_APP_H
#include "motor.h"
#include "target.h"
#include "tracking.h"

typedef enum { CAR_IDLE, CAR_TRACKING, CAR_STOPPING, CAR_WAIT_PROBE, CAR_PROBING,
               CAR_FINISHED, CAR_FAULT, CAR_DEBUG } CarState;

typedef enum { CAR_REASON_BOOT, CAR_REASON_START, CAR_REASON_OBSTACLE, CAR_REASON_STOPPED,
               CAR_REASON_PROBE_KEY, CAR_REASON_COMPLETE, CAR_REASON_DEBUG, CAR_REASON_DEBUG_EXIT,
               CAR_REASON_USER_STOP, CAR_REASON_RUN_EN, CAR_REASON_LINE, CAR_REASON_RANGE,
               CAR_REASON_ENCODER, CAR_REASON_STOP_TIMEOUT, CAR_REASON_TARGET,
               CAR_REASON_INTERLOCK, CAR_REASON_INIT } CarReason;

typedef struct {
    CarState state;
    CarReason reason;
    TrackingMode mode;
    uint32_t state_ms, transitions;
    int16_t servo_deg;
    bool hardware_start, optical_on, buzzer_on, debug_armed;
} CarStatus;

void App_Init(void);
void App_Update(void);
void App_EmergencyOutputs(void);
/* 锁存人工停车，立刻取消声光并请求电机制动。复位前拒绝新运动。 */
void App_Stop(void);
bool App_DebugEnter(void);
bool App_DebugExit(void);
bool App_DebugArm(bool arm);
/* 输入为有符号百分比。无合法台架授权时返回 false。 */
bool App_DebugMotor(float left_percent, float right_percent);
bool App_DebugBrake(void);
bool App_DebugServo(int16_t angle_deg);
bool App_DebugScan(void);
bool App_SetMode(TrackingMode mode);
/* 修改 RAM 参数。单位由参数名决定，越界或不合当前状态时返回 false。 */
bool App_SetParameter(const char *name, float value);
const CarConfig *App_Config(void);
const CarStatus *App_Status(void);
const Target *App_Target(void);
const char *App_StateName(CarState state);
const char *App_ReasonName(CarReason reason);
bool App_BeepPattern(uint32_t elapsed_ms);
#endif
