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

typedef enum {
    STEP_TEST_ACCEL = 1,              /* 静止加速至高速后停轮制动 */
    STEP_TEST_HIGH_TO_MID = 2,        /* 高速阶跃降至中速 */
    STEP_TEST_HIGH_TO_CURVE = 3,      /* 高速阶跃降至弯道低速 */
    STEP_TEST_DIFF_SPEED = 4,         /* 左右轮差速与 S 弯反打阶跃 */
    STEP_TEST_SINGLE_WHEEL_BRAKE = 5, /* 单轮制动(目标=0)及恢复驱动 */
    STEP_TEST_DECEL_COMPARE = 6,      /* 2 秒紧凑高速->低速对照(适配高密采样) */
} StepTestCase;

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

typedef struct {
    uint32_t run_elapsed_ms;
    float travel_mm;
    uint32_t lap_count, lap_length_mm, last_lap_ms, best_lap_ms, lap_start_ms;
    uint32_t segment_ms[CAR_LAP_MAX_SEGMENTS];
    float peak_speed_l_mm_s, peak_speed_r_mm_s;
    float max_overspeed_l_mm_s, max_overspeed_r_mm_s;
    uint32_t pwm_sat_ms_l, pwm_sat_ms_r;
    uint32_t dyn_brake_ms_l, dyn_brake_ms_r;
    uint32_t rev_brake_ms_l, rev_brake_ms_r;
    uint32_t decel_start_ms, decel_settled_ms;
    float decel_start_mm, decel_distance_mm;
    uint8_t active_drive_mode, active_brake_mode, active_step_case;
    uint8_t final_state, final_reason;
} RunTelemetrySummary;

/* 锁存本轮首次停机/故障/起步拒绝瞬间的传感器快照，便于跑完后插 SWD 回溯真因。 */
typedef struct {
    uint32_t event_ms;
    uint32_t range_pulse_us;
    uint32_t range_sequence;
    uint16_t range_distance_mm;
    int16_t range_angle_deg;
    uint16_t stop_distance_mm;
    uint8_t event_type;      /* 0=无, 1=起步自检拒绝, 2=超声波遇障停车, 3=故障停机 */
    uint8_t state;
    uint8_t reason;
    uint8_t range_state;
    uint8_t ir_state;
    uint8_t ir_raw;
    uint8_t ir_black;
    uint8_t flags;           /* b0=timing b1=range_ok b2=ir_ok b3=prep_ok b4=run_en b5=servo b6=enc_ok */
} FaultSnapshot;

void App_Init(uint16_t obstacle_stop_distance_mm, TrackingDriveMode drive_mode, const SpeedProfile *profile);
void App_Update(void);
void App_EmergencyOutputs(void);
/* 供测试和诊断读取状态，不向执行器写入指令。 */
const CarStatus *App_Status(void);
const Target *App_Target(void);
const MotorCalibration *App_Calibration(void);
const RunTelemetrySummary *App_TelemetrySummary(void);
const FaultSnapshot *App_FaultSnapshot(void);
bool App_BeepPattern(uint32_t elapsed_ms);
#endif
