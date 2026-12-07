/*
 * 管理状态、定时任务和执行器许可。驱动与目标模块提供数据或请求。
 * main 只调用初始化和循环。用 SWD 观察 status.state、status.reason、telemetry_summary 和 speed_trace。
 */
#include "app.h"
#include "motor.h"
#include "tracking.h"
#include "main.h"
#include "tim.h"
#include <math.h>

typedef struct {
    bool last_raw_level;
    bool confirmed_level;
    uint32_t changed_ms;
} DebouncedInput;

static const CarConfig settings = {
    .kp=CAR_DEFAULT_KP, .kd=CAR_DEFAULT_KD, .speed_percent=CAR_DEFAULT_SPEED_PERCENT,
    .track_mm=CAR_DEFAULT_TRACK_MM, .counts_per_revolution=CAR_DEFAULT_COUNTS_PER_REV,
    .analog_duty_per_mv=CAR_ANALOG_DEFAULT_GAIN, .laser_offset_deg=CAR_DEFAULT_LASER_OFFSET_DEG,
    .analog_center_mv=CAR_ANALOG_DEFAULT_CENTER_MV,
    .ir_high_is_black=CAR_IR_BLACK_HIGH, .ir_order=CAR_IR_DEFAULT_ORDER
};
static CarStatus status = {.state=CAR_IDLE, .reason=CAR_REASON_BOOT};
static Tracking tracking;
static Target target = {.phase=TARGET_DONE};
static DebouncedInput run_en_input, probe_key_input;
static WheelDuty tracking_duty;
static TrackingDriveMode tracking_drive;
static const SpeedProfile *speed_profile;
static SpeedProfile runtime_speed_profile;
static bool has_speed_profile;
static SpeedControl speed_control;
static WheelSpeed tracking_speed_target;
static float current_body_target_mm_s;

enum {
    STRAIGHT_TEST_MS = 2000,
    SPEED_TRACE_TRACK_PERIOD_MS = 20,
    SPEED_TRACE_TEST_PERIOD_MS = 10,
    SPEED_TRACE_CAPACITY = 200
};

/* 64 字节紧凑遥测帧：支持非停机 SWD 环形读取，覆盖速度环/制动/红外/里程全部关键量。 */
typedef struct {
    uint32_t sequence, elapsed_ms, travel_mm_x10;
    int16_t req_l_mm_s, req_r_mm_s;
    int16_t tgt_l_mm_s, tgt_r_mm_s;
    int16_t raw_l_mm_s, raw_r_mm_s;
    int16_t filt_l_mm_s, filt_r_mm_s;
    int16_t ff_l_x10, ff_r_x10;
    int16_t p_l_x10, p_r_x10;
    int16_t i_l_x10, i_r_x10;
    int16_t drive_l_x10, drive_r_x10;
    int16_t brake_l_x10, brake_r_x10;
    int16_t body_target_mm_s;
    int16_t ir_error_x100, ir_deriv_x10;
    uint8_t ir_raw, ir_black;
    uint8_t brake_mode_l, brake_mode_r;
    uint8_t flags, state, reason, brake_cfg_mode;
} SpeedTraceSample;

static volatile SpeedTraceSample speed_trace[SPEED_TRACE_CAPACITY];
static volatile uint32_t speed_trace_count;
static volatile RunTelemetrySummary telemetry_summary;
static volatile FaultSnapshot fault_snapshot;

/* 运行前可通过 SWD 在 IDLE 状态修改以下 RAM 请求量，无需重新编译烧录。 */
static volatile uint32_t runtime_drive_mode_request;
static volatile uint32_t speed_brake_mode_request;
static volatile uint32_t straight_test_request_mm_s = 250;
static volatile uint32_t step_test_case_request = STEP_TEST_HIGH_TO_CURVE;
static volatile float step_test_high_mm_s = CAR_STEP_TEST_HIGH_MM_S;
static volatile float step_test_mid_mm_s = CAR_STEP_TEST_MID_MM_S;
static volatile float step_test_low_mm_s = CAR_STEP_TEST_LOW_MM_S;
static volatile uint32_t speed_trace_period_request_ms; /* 0 = 自动(测试 10 ms / 循迹 20 ms) */
static volatile uint32_t lap_length_mm_request = CAR_LAP_DEFAULT_LENGTH_MM; /* >0 时自动统计单圈与 8 段计时 */

static uint32_t straight_test_mm_s, speed_trace_started_ms, speed_trace_sample_ms, speed_trace_period_ms;
static uint32_t active_step_case, summary_last_sample_ms;
static float run_start_travel_mm, lap_start_travel_mm, step_high_mm_s, step_mid_mm_s, step_low_mm_s;
static uint8_t next_segment_index;
static bool speed_trace_active, decel_tracking_active, decel_settled;
static uint32_t decel_settle_band_ms;

static MotorCalibration calibration;
static volatile float calibration_pwm_percent = CAR_CALIBRATION_PWM_PERCENT;
static uint32_t calibration_sample_ms;
static uint32_t boot_ms, last_track_ms, last_target_ms, servo_update_ms, servo_changed_ms;
static uint32_t stopped_ms, probing_speed_sample_ms;
static float probing_int_l, probing_int_r;
static bool probing_was_moving;
static uint16_t tracking_stop_distance_mm;
static bool run_en_seen_low, stop_confirmed, probe_key_released, servo_ready;
static volatile bool optical_deadline_elapsed;
static int16_t servo_requested_deg;
static bool optical_cutoff_armed;

static int16_t ClampToI16(float value)
{
    if (!isfinite(value)) {
        return 0;
    }
    if (value > 32767.0f) {
        return 32767;
    }
    if (value < -32768.0f) {
        return -32768;
    }
    return (int16_t)lroundf(value);
}

static bool ReadRunEnable(void)
{
    return HAL_GPIO_ReadPin(RUN_EN_GPIO_Port,RUN_EN_Pin) == GPIO_PIN_SET;
}

/* 输入保持 25 ms 才更新确认电平，返回值只表示确认后的上升沿。 */
static bool UpdateDebouncedInput(DebouncedInput *input, bool raw_level, uint32_t now_ms)
{
    if (raw_level != input->last_raw_level) {
        input->last_raw_level = raw_level;
        input->changed_ms = now_ms;
    }
    if (input->confirmed_level == raw_level || now_ms - input->changed_ms < BUTTON_DEBOUNCE_MS) {
        return false;
    }
    input->confirmed_level = raw_level;
    return raw_level;
}

static void Indicate(bool optical, bool buzz)
{
    if (optical && !optical_cutoff_armed) {
        uint32_t mask = __get_PRIMASK();
        __disable_irq();
        optical_deadline_elapsed = false;
        __HAL_TIM_DISABLE_IT(&htim2,TIM_IT_CC3);
        __HAL_TIM_SET_COMPARE(&htim2,TIM_CHANNEL_3,
                              __HAL_TIM_GET_COUNTER(&htim2) + MARK_DURATION_MS * 1000u);
        __HAL_TIM_CLEAR_FLAG(&htim2,TIM_FLAG_CC3);
        HAL_GPIO_WritePin(LASER_EN_GPIO_Port,LASER_EN_Pin,GPIO_PIN_SET);
        __HAL_TIM_ENABLE_IT(&htim2,TIM_IT_CC3);
        optical_cutoff_armed = true;
        __set_PRIMASK(mask);
    } else if (!optical) {
        __HAL_TIM_DISABLE_IT(&htim2,TIM_IT_CC3);
        HAL_GPIO_WritePin(LASER_EN_GPIO_Port,LASER_EN_Pin,GPIO_PIN_RESET);
        optical_cutoff_armed = false;
    }
    status.optical_on = optical && !optical_deadline_elapsed;
    status.buzzer_on = buzz;
    HAL_GPIO_WritePin(MCU_BUZZ_GPIO_Port,MCU_BUZZ_Pin,buzz ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/* TIM2 CH3 只作内部比较，不占 GPIO。超时开环独立切断光源。 */
void HAL_TIM_OC_DelayElapsedCallback(TIM_HandleTypeDef *timer)
{
    if (timer->Instance == TIM2 && timer->Channel == HAL_TIM_ACTIVE_CHANNEL_3) {
        HAL_GPIO_WritePin(LASER_EN_GPIO_Port,LASER_EN_Pin,GPIO_PIN_RESET);
        __HAL_TIM_DISABLE_IT(timer,TIM_IT_CC3);
        optical_deadline_elapsed = true;
    }
}

/* 故障处理器可在初始化尚未完成时调用。直接复位外部许可和声光 GPIO。 */
void App_EmergencyOutputs(void)
{
    const uint32_t pwm_mode_mask = GPIO_MODER_MODE8_Msk | GPIO_MODER_MODE9_Msk |
                                   GPIO_MODER_MODE10_Msk | GPIO_MODER_MODE11_Msk;
    bool gpio_a_ready = __HAL_RCC_GPIOA_IS_CLK_ENABLED();
    if (gpio_a_ready) {
        /* 致命故障不依赖 TIM1。预置 GPIO 高电平，再让四路引脚离开定时器复用。 */
        HAL_GPIO_WritePin(GPIOA, MCU_PWM_L1_Pin | MCU_PWM_L2_Pin |
                          MCU_PWM_R1_Pin | MCU_PWM_R2_Pin, GPIO_PIN_SET);
        GPIOA->MODER = (GPIOA->MODER & ~pwm_mode_mask) |
                       GPIO_MODER_MODE8_0 | GPIO_MODER_MODE9_0 |
                       GPIO_MODER_MODE10_0 | GPIO_MODER_MODE11_0;
    }
    if (__HAL_RCC_GPIOB_IS_CLK_ENABLED()) {
        HAL_GPIO_WritePin(GPIOB,LASER_EN_Pin | MCU_RUN_Pin | MCU_BUZZ_Pin | MCU_TRIG_Pin,GPIO_PIN_RESET);
    }
    if (gpio_a_ready) {
        /* 撤销 MCU_RUN 后将四路转为高阻，让外部制动电路接管。 */
        GPIOA->MODER |= pwm_mode_mask;
    }
}

static void EnterState(CarState state, CarReason reason, uint32_t now_ms)
{
    if (state != CAR_TRACKING) {
        if (status.state == CAR_TRACKING) {
            telemetry_summary.run_elapsed_ms = now_ms - speed_trace_started_ms;
            telemetry_summary.travel_mm = Motor_Read()->travel_mm - run_start_travel_mm;
            telemetry_summary.final_state = (uint8_t)state;
            telemetry_summary.final_reason = (uint8_t)reason;
        }
        speed_control = (SpeedControl){0};
        tracking_speed_target = (WheelSpeed){0};
        current_body_target_mm_s = 0.0f;
        calibration.active = false;
    }
    status.state = state;
    status.reason = reason;
    status.state_entered_ms = now_ms;
}

static void LatchFaultSnapshot(uint8_t event_type, CarState target_state, CarReason reason,
                               uint32_t now_ms, RangeReading range, uint8_t init_flags)
{
    if (fault_snapshot.event_type != 0u) {
        return;
    }
    const IrReading *ir = Infrared_Read();
    uint8_t flags = (uint8_t)(init_flags & 0x0Fu);
    if (ReadRunEnable()) {
        flags |= (1u << 4);
    }
    if (servo_ready) {
        flags |= (1u << 5);
    }
    if (Motor_Read()->encoder_ok) {
        flags |= (1u << 6);
    }
    fault_snapshot = (FaultSnapshot){
        .event_ms = now_ms,
        .range_pulse_us = range.pulse_us,
        .range_sequence = range.sequence,
        .range_distance_mm = range.distance_mm,
        .range_angle_deg = range.angle_deg,
        .stop_distance_mm = tracking_stop_distance_mm,
        .event_type = event_type,
        .state = (uint8_t)target_state,
        .reason = (uint8_t)reason,
        .range_state = (uint8_t)range.state,
        .ir_state = (uint8_t)ir->state,
        .ir_raw = ir->raw,
        .ir_black = ir->black,
        .flags = flags,
    };
}

static void EnterFault(CarReason reason, uint32_t now_ms)
{
    LatchFaultSnapshot(3u, CAR_FAULT, reason, now_ms, Ultrasonic_Read(now_ms), 0u);
    Indicate(false,false);
    Motor_Disable();
    servo_requested_deg = 0;
    if (status.state != CAR_FAULT) {
        EnterState(CAR_FAULT,reason,now_ms);
    }
}

static void UpdateServo(uint32_t now_ms)
{
    if (!servo_ready || now_ms - servo_update_ms < SERVO_PERIOD_MS) {
        return;
    }
    servo_update_ms = now_ms;
    if (status.servo_deg == servo_requested_deg) {
        return;
    }
    int32_t offset_us = (int32_t)lroundf((float)SERVO_POLARITY * CAR_SERVO_US_PER_DEG * (float)servo_requested_deg);
    uint32_t pulse_us = (uint32_t)(SERVO_CENTER_US + offset_us);
    __HAL_TIM_SET_COMPARE(&htim15,TIM_CHANNEL_1,pulse_us);
    status.servo_deg = servo_requested_deg;
    servo_changed_ms = now_ms;
}

static bool ModeNeedsSpeedProfile(TrackingDriveMode drive_mode)
{
    return drive_mode == TRACK_DRIVE_SPEED_PI ||
           drive_mode == TRACK_DRIVE_STRAIGHT_TEST ||
           drive_mode == TRACK_DRIVE_STEP_TEST;
}

void App_Init(uint16_t obstacle_stop_distance_mm, TrackingDriveMode drive_mode, const SpeedProfile *profile)
{
    tracking_stop_distance_mm = obstacle_stop_distance_mm;
    tracking_drive = drive_mode;
    runtime_drive_mode_request = (uint32_t)drive_mode;
    has_speed_profile = profile != NULL;
    if (profile != NULL) {
        runtime_speed_profile = *profile;
        speed_profile = &runtime_speed_profile;
        speed_brake_mode_request = (uint32_t)profile->brake.mode;
    } else {
        runtime_speed_profile = default_speed_profile;
        speed_profile = NULL;
        speed_brake_mode_request = (uint32_t)default_speed_profile.brake.mode;
    }
    boot_ms = status.state_entered_ms = HAL_GetTick();
    fault_snapshot = (FaultSnapshot){0};
    probing_was_moving = false;
    servo_changed_ms = boot_ms;
    run_en_input.last_raw_level = ReadRunEnable();
    run_en_input.changed_ms = boot_ms;
    probe_key_input.last_raw_level = HAL_GPIO_ReadPin(PROBE_KEY_GPIO_Port,PROBE_KEY_Pin) == GPIO_PIN_RESET;
    probe_key_input.changed_ms = boot_ms;
    Infrared_Init(&settings);
    bool motor_ok = Motor_Init(&settings);
    bool range_ok = Ultrasonic_Init();
    __HAL_TIM_SET_COMPARE(&htim15,TIM_CHANNEL_1,SERVO_CENTER_US);
    servo_ready = HAL_TIM_PWM_Start(&htim15,TIM_CHANNEL_1) == HAL_OK;
    bool needs_speed_profile = ModeNeedsSpeedProfile(drive_mode);
    bool speed_ready = !needs_speed_profile || SpeedControl_IsConfigured(speed_profile);
    if (!motor_ok || !range_ok || !servo_ready || !speed_ready) {
        EnterFault(CAR_REASON_INIT,boot_ms);
    }
}

bool App_BeepPattern(uint32_t elapsed_ms)
{
    uint32_t pair_ms = BEEP_SHORT_MS+BEEP_GAP_MS;
    uint32_t group_ms = 2u*pair_ms+BEEP_LONG_MS+BEEP_GROUP_GAP_MS;
    if (elapsed_ms >= 3u*group_ms) {
        return false;
    }
    uint32_t phase_ms = elapsed_ms % group_ms;
    return phase_ms < BEEP_SHORT_MS ||
           (phase_ms >= pair_ms && phase_ms < pair_ms+BEEP_SHORT_MS) ||
           (phase_ms >= 2u*pair_ms && phase_ms < 2u*pair_ms+BEEP_LONG_MS);
}

static bool IsForwardRange(RangeReading range)
{
    return range.angle_deg == 0 && status.servo_deg == 0 &&
           (int32_t)(range.trigger_ms-servo_changed_ms) >= SERVO_SETTLE_MS;
}

static bool IsUsableForwardRange(RangeReading range)
{
    return IsForwardRange(range) && (range.state == RANGE_VALID || range.state == RANGE_NO_ECHO);
}

static void BeginObstacleStop(uint32_t now_ms)
{
    LatchFaultSnapshot(2u, CAR_STOPPING, CAR_REASON_OBSTACLE, now_ms, Ultrasonic_Read(now_ms), 0u);
    /* 先装四路全高再拉低 MCU_RUN：既完成双高动态制动，又让刹车板点亮 STOP_LED 停车灯。 */
    Motor_Disable();
    stop_confirmed = false;
    probe_key_released = false;
    EnterState(CAR_STOPPING,CAR_REASON_OBSTACLE,now_ms);
}

/* 台架只测固定 PWM 或阶跃响应，接受正常黑线或全黑。 */
static bool CalibrationInfraredReady(IrState state)
{
    return state == IR_NORMAL || state == IR_ALL_BLACK;
}

/* 生成标准速度阶跃/制动测试序列，返回 false 表示测试到时结束。 */
static bool EvaluateStepTestProfile(uint32_t elapsed_ms, WheelSpeed *wheel_target, float *body_target_mm_s,
                                    bool *is_decel_phase)
{
    *is_decel_phase = false;
    switch (active_step_case) {
    case STEP_TEST_ACCEL:
        if (elapsed_ms >= 2200u) {
            return false;
        }
        if (elapsed_ms < 1500u) {
            *wheel_target = (WheelSpeed){step_high_mm_s, step_high_mm_s};
            *body_target_mm_s = step_high_mm_s;
        } else {
            *wheel_target = (WheelSpeed){0.0f, 0.0f};
            *body_target_mm_s = 0.0f;
            *is_decel_phase = true;
        }
        return true;
    case STEP_TEST_HIGH_TO_MID:
        if (elapsed_ms >= 2700u) {
            return false;
        }
        if (elapsed_ms < 1000u) {
            *wheel_target = (WheelSpeed){step_high_mm_s, step_high_mm_s};
            *body_target_mm_s = step_high_mm_s;
        } else if (elapsed_ms < 2200u) {
            *wheel_target = (WheelSpeed){step_mid_mm_s, step_mid_mm_s};
            *body_target_mm_s = step_mid_mm_s;
            *is_decel_phase = true;
        } else {
            *wheel_target = (WheelSpeed){0.0f, 0.0f};
            *body_target_mm_s = 0.0f;
        }
        return true;
    case STEP_TEST_HIGH_TO_CURVE:
        if (elapsed_ms >= 2700u) {
            return false;
        }
        if (elapsed_ms < 1000u) {
            *wheel_target = (WheelSpeed){step_high_mm_s, step_high_mm_s};
            *body_target_mm_s = step_high_mm_s;
        } else if (elapsed_ms < 2200u) {
            *wheel_target = (WheelSpeed){step_low_mm_s, step_low_mm_s};
            *body_target_mm_s = step_low_mm_s;
            *is_decel_phase = true;
        } else {
            *wheel_target = (WheelSpeed){0.0f, 0.0f};
            *body_target_mm_s = 0.0f;
        }
        return true;
    case STEP_TEST_DIFF_SPEED:
        if (elapsed_ms >= 3000u) {
            return false;
        }
        if (elapsed_ms < 900u) {
            *wheel_target = (WheelSpeed){step_high_mm_s, step_high_mm_s};
            *body_target_mm_s = step_high_mm_s;
        } else if (elapsed_ms < 1700u) {
            *wheel_target = (WheelSpeed){step_high_mm_s, step_low_mm_s};
            *body_target_mm_s = 0.5f * (step_high_mm_s + step_low_mm_s);
            *is_decel_phase = true;
        } else if (elapsed_ms < 2500u) {
            *wheel_target = (WheelSpeed){step_low_mm_s, step_high_mm_s};
            *body_target_mm_s = 0.5f * (step_high_mm_s + step_low_mm_s);
        } else {
            *wheel_target = (WheelSpeed){0.0f, 0.0f};
            *body_target_mm_s = 0.0f;
        }
        return true;
    case STEP_TEST_SINGLE_WHEEL_BRAKE:
        if (elapsed_ms >= 2800u) {
            return false;
        }
        if (elapsed_ms < 900u) {
            *wheel_target = (WheelSpeed){step_high_mm_s, step_high_mm_s};
            *body_target_mm_s = step_high_mm_s;
        } else if (elapsed_ms < 1500u) {
            *wheel_target = (WheelSpeed){step_high_mm_s, 0.0f};
            *body_target_mm_s = 0.5f * step_high_mm_s;
            *is_decel_phase = true;
        } else if (elapsed_ms < 2300u) {
            *wheel_target = (WheelSpeed){step_high_mm_s, step_high_mm_s};
            *body_target_mm_s = step_high_mm_s;
        } else {
            *wheel_target = (WheelSpeed){0.0f, 0.0f};
            *body_target_mm_s = 0.0f;
        }
        return true;
    case STEP_TEST_DECEL_COMPARE:
        if (elapsed_ms >= 2000u) {
            return false;
        }
        if (elapsed_ms < 1000u) {
            *wheel_target = (WheelSpeed){step_high_mm_s, step_high_mm_s};
            *body_target_mm_s = step_high_mm_s;
        } else {
            *wheel_target = (WheelSpeed){step_low_mm_s, step_low_mm_s};
            *body_target_mm_s = step_low_mm_s;
            *is_decel_phase = true;
        }
        return true;
    default:
        return false;
    }
}

static void UpdateMotorCalibration(uint32_t now_ms, float duty_limit_percent)
{
    if (!CalibrationInfraredReady(Infrared_Read()->state)) {
        EnterFault(CAR_REASON_LINE, now_ms);
        return;
    }
    if (duty_limit_percent < calibration.pwm_percent) {
        EnterFault(CAR_REASON_RANGE, now_ms);
        return;
    }

    const MotorStatus *motor = Motor_Read();
    uint32_t sample_elapsed_ms = motor->speed_sample_ms - status.state_entered_ms;
    if (motor->speed_sample_ms != calibration_sample_ms &&
        sample_elapsed_ms < CALIBRATION_SETTLE_MS + CALIBRATION_SAMPLE_MS) {
        calibration_sample_ms = motor->speed_sample_ms;
        WheelSpeed measured = {motor->left_mm_s, motor->right_mm_s};
        if (sample_elapsed_ms < CALIBRATION_SETTLE_MS) {
            if (calibration.trace_count < CALIBRATION_TRACE_CAPACITY) {
                calibration.trace[calibration.trace_count++] = (CalibrationSample){sample_elapsed_ms, measured};
            }
        } else if (calibration.samples == 0) {
            calibration.min = calibration.max = measured;
            calibration.mean = measured;
            calibration.samples = 1;
        } else {
            calibration.min.left_mm_s = fminf(calibration.min.left_mm_s, measured.left_mm_s);
            calibration.min.right_mm_s = fminf(calibration.min.right_mm_s, measured.right_mm_s);
            calibration.max.left_mm_s = fmaxf(calibration.max.left_mm_s, measured.left_mm_s);
            calibration.max.right_mm_s = fmaxf(calibration.max.right_mm_s, measured.right_mm_s);
            ++calibration.samples;
            /* 在线均值，无需缓存稳态样本。极值用于观察 5 ms 测速噪声。 */
            calibration.mean.left_mm_s += (measured.left_mm_s - calibration.mean.left_mm_s) / (float)calibration.samples;
            calibration.mean.right_mm_s += (measured.right_mm_s - calibration.mean.right_mm_s) / (float)calibration.samples;
        }
    }
    if (now_ms - status.state_entered_ms >= CALIBRATION_SETTLE_MS + CALIBRATION_SAMPLE_MS) {
        if (calibration.samples == 0) {
            EnterFault(CAR_REASON_ENCODER, now_ms);
            return;
        }
        calibration.complete = true;
        Motor_Brake();
        EnterState(CAR_FINISHED, CAR_REASON_COMPLETE, now_ms);
        return;
    }
    Motor_Set(calibration.pwm_percent, calibration.pwm_percent);
    Motor_Enable();
}

static void UpdateTelemetrySummary(uint32_t now_ms, bool is_decel_phase)
{
    const MotorStatus *motor = Motor_Read();
    float run_travel_mm = motor->travel_mm - run_start_travel_mm;
    uint32_t elapsed_ms = now_ms - speed_trace_started_ms;
    telemetry_summary.run_elapsed_ms = elapsed_ms;
    telemetry_summary.travel_mm = run_travel_mm;

    if (telemetry_summary.lap_length_mm > 0u) {
        float lap_travel_mm = motor->travel_mm - lap_start_travel_mm;
        float lap_len_f = (float)telemetry_summary.lap_length_mm;
        while (next_segment_index < CAR_LAP_MAX_SEGMENTS) {
            float seg_dist = lap_len_f * (float)(next_segment_index + 1u) / (float)CAR_LAP_MAX_SEGMENTS;
            if (lap_travel_mm < seg_dist) {
                break;
            }
            telemetry_summary.segment_ms[next_segment_index] = now_ms - telemetry_summary.lap_start_ms;
            ++next_segment_index;
        }
        if (lap_travel_mm >= lap_len_f) {
            uint32_t lap_ms = now_ms - telemetry_summary.lap_start_ms;
            ++telemetry_summary.lap_count;
            telemetry_summary.last_lap_ms = lap_ms;
            if (telemetry_summary.best_lap_ms == 0u || lap_ms < telemetry_summary.best_lap_ms) {
                telemetry_summary.best_lap_ms = lap_ms;
            }
            telemetry_summary.lap_start_ms = now_ms;
            lap_start_travel_mm += lap_len_f;
            next_segment_index = 0u;
        }
    }

    if (motor->speed_sample_ms == summary_last_sample_ms) {
        return;
    }
    uint32_t dt_ms = motor->speed_sample_ms - summary_last_sample_ms;
    summary_last_sample_ms = motor->speed_sample_ms;

    telemetry_summary.peak_speed_l_mm_s = fmaxf(telemetry_summary.peak_speed_l_mm_s, motor->left_mm_s);
    telemetry_summary.peak_speed_r_mm_s = fmaxf(telemetry_summary.peak_speed_r_mm_s, motor->right_mm_s);

    if (ModeNeedsSpeedProfile(tracking_drive) && speed_profile != NULL) {
        float ov_l = speed_control.left.measured_mm_s - speed_control.left.target_mm_s;
        float ov_r = speed_control.right.measured_mm_s - speed_control.right.target_mm_s;
        telemetry_summary.max_overspeed_l_mm_s = fmaxf(telemetry_summary.max_overspeed_l_mm_s, ov_l);
        telemetry_summary.max_overspeed_r_mm_s = fmaxf(telemetry_summary.max_overspeed_r_mm_s, ov_r);

        float sat_thresh = speed_profile->pwm_max_percent - 0.5f;
        if (speed_control.left.drive_percent >= sat_thresh) {
            telemetry_summary.pwm_sat_ms_l += dt_ms;
        }
        if (speed_control.right.drive_percent >= sat_thresh) {
            telemetry_summary.pwm_sat_ms_r += dt_ms;
        }
        if (speed_control.left.brake_state == WHEEL_BRAKE_STATE_DYNAMIC ||
            speed_control.left.brake_state == WHEEL_BRAKE_STATE_SLOW_DECAY) {
            telemetry_summary.dyn_brake_ms_l += dt_ms;
        } else if (speed_control.left.brake_state == WHEEL_BRAKE_STATE_REVERSE) {
            telemetry_summary.rev_brake_ms_l += dt_ms;
        }
        if (speed_control.right.brake_state == WHEEL_BRAKE_STATE_DYNAMIC ||
            speed_control.right.brake_state == WHEEL_BRAKE_STATE_SLOW_DECAY) {
            telemetry_summary.dyn_brake_ms_r += dt_ms;
        } else if (speed_control.right.brake_state == WHEEL_BRAKE_STATE_REVERSE) {
            telemetry_summary.rev_brake_ms_r += dt_ms;
        }
    }

    if (tracking_drive == TRACK_DRIVE_STEP_TEST && is_decel_phase) {
        if (!decel_tracking_active) {
            decel_tracking_active = true;
            decel_settled = false;
            decel_settle_band_ms = 0u;
            telemetry_summary.decel_start_ms = elapsed_ms;
            telemetry_summary.decel_start_mm = run_travel_mm;
        } else if (!decel_settled) {
            bool settled_now = false;
            if (active_step_case == STEP_TEST_SINGLE_WHEEL_BRAKE || active_step_case == STEP_TEST_DIFF_SPEED) {
                settled_now = fabsf(motor->right_mm_s - tracking_speed_target.right_mm_s) <= 60.0f;
            } else {
                settled_now = fabsf(motor->left_mm_s - tracking_speed_target.left_mm_s) <= 60.0f &&
                              fabsf(motor->right_mm_s - tracking_speed_target.right_mm_s) <= 60.0f;
            }
            if (settled_now) {
                decel_settle_band_ms += dt_ms;
                if (decel_settle_band_ms >= 50u) {
                    decel_settled = true;
                    telemetry_summary.decel_settled_ms = elapsed_ms - telemetry_summary.decel_start_ms;
                    telemetry_summary.decel_distance_mm = run_travel_mm - telemetry_summary.decel_start_mm;
                }
            } else {
                decel_settle_band_ms = 0u;
            }
        }
    }
}

static void UpdateTracking(uint32_t now_ms, RangeReading range)
{
    float duty_limit_percent = 100.0f;
    if (tracking_stop_distance_mm != 0) {
        if (IsForwardRange(range) && range.state == RANGE_VALID && range.distance_mm <= tracking_stop_distance_mm) {
            if (tracking_drive == TRACK_DRIVE_CALIBRATION || tracking_drive == TRACK_DRIVE_STRAIGHT_TEST ||
                tracking_drive == TRACK_DRIVE_STEP_TEST) {
                EnterFault(CAR_REASON_OBSTACLE, now_ms);
            } else {
                BeginObstacleStop(now_ms);
            }
            return;
        }
        /* 侧向回波或测距失联（STALE）立即故障停机。
         * 空旷直道上 HC-SR04 偶发无反射超时（TIMEOUT/FAULT）不应中断高速循迹；
         * 一旦近距障碍进入 320 mm，2 帧有效回波（120 ms）即恢复 RANGE_VALID 并触发预减速与 150 mm 停车。 */
        if (!IsForwardRange(range) || range.state == RANGE_STALE) {
            EnterFault(CAR_REASON_RANGE,now_ms);
            return;
        }
        if (tracking_drive != TRACK_DRIVE_SPEED_PI) {
            if (range.state == RANGE_FAULT) {
                EnterFault(CAR_REASON_RANGE,now_ms);
                return;
            }
            if (!IsUsableForwardRange(range)) {
                duty_limit_percent = CAR_LINE_RECOVERY_DUTY;
            }
        }
    }
    if (tracking_drive == TRACK_DRIVE_CALIBRATION) {
        UpdateMotorCalibration(now_ms, duty_limit_percent);
        return;
    }

    bool is_decel_phase = false;
    if (tracking_drive == TRACK_DRIVE_STRAIGHT_TEST) {
        if (now_ms - status.state_entered_ms >= STRAIGHT_TEST_MS) {
            Motor_Brake();
            EnterState(CAR_FINISHED, CAR_REASON_COMPLETE, now_ms);
            return;
        }
        /* 只替换目标速度。PWM 仍由两路 PI、前馈、制动策略和限幅计算。 */
        tracking_speed_target = (WheelSpeed){(float)straight_test_mm_s, (float)straight_test_mm_s};
        current_body_target_mm_s = (float)straight_test_mm_s;
    } else if (tracking_drive == TRACK_DRIVE_STEP_TEST) {
        if (!EvaluateStepTestProfile(now_ms - status.state_entered_ms, &tracking_speed_target,
                                     &current_body_target_mm_s, &is_decel_phase)) {
            Motor_Brake();
            EnterState(CAR_FINISHED, CAR_REASON_COMPLETE, now_ms);
            return;
        }
    } else if (now_ms - last_track_ms >= TRACK_PERIOD_MS) {
        last_track_ms = now_ms;
        float travel_mm = Motor_Read()->travel_mm;
        IrReading infrared = *Infrared_Read();
        TrackingResult result;
        if (tracking_drive == TRACK_DRIVE_SPEED_PI) {
            result = Tracking_UpdateSpeed(&tracking, &speed_profile->line, infrared, now_ms, travel_mm,
                                          &tracking_speed_target);
            current_body_target_mm_s = tracking.last_base_mm_s;
        } else {
            result = Tracking_Update(&tracking, CAR_DEFAULT_TRACKING_MODE, &settings, infrared, now_ms, travel_mm,
                                     &tracking_duty);
            current_body_target_mm_s = 0.0f;
        }
        if (result == TRACK_STOP) {
            EnterFault(CAR_REASON_LINE,now_ms);
            return;
        }
    }

    if (ModeNeedsSpeedProfile(tracking_drive)) {
        WheelSpeed effective_target = tracking_speed_target;
        /* 接近障碍物（150 < d <= 320 mm）时等比例预降速，保留转弯半径且无障碍时零影响。 */
        if (tracking_drive == TRACK_DRIVE_SPEED_PI && tracking_stop_distance_mm != 0u &&
            RANGE_PREBRAKE_MM > tracking_stop_distance_mm &&
            IsForwardRange(range) && range.state == RANGE_VALID &&
            range.distance_mm > tracking_stop_distance_mm && range.distance_mm <= RANGE_PREBRAKE_MM) {
            float span_mm = (float)(RANGE_PREBRAKE_MM - tracking_stop_distance_mm);
            float ratio = (float)(range.distance_mm - tracking_stop_distance_mm) / span_mm;
            float min_mm_s = fminf(CAR_RANGE_PREBRAKE_MIN_MM_S, speed_profile->line.cruise_mm_s);
            float cap_mm_s = min_mm_s + ratio * (speed_profile->line.cruise_mm_s - min_mm_s);
            float avg_mm_s = 0.5f * (effective_target.left_mm_s + effective_target.right_mm_s);
            if (avg_mm_s > cap_mm_s) {
                float scale = cap_mm_s / avg_mm_s;
                effective_target.left_mm_s *= scale;
                effective_target.right_mm_s *= scale;
                current_body_target_mm_s = fminf(current_body_target_mm_s, cap_mm_s);
            }
        }
        MotorCommand cmd = SpeedControl_UpdateCommand(&speed_control, speed_profile, effective_target,
                                                      Motor_Read(), duty_limit_percent);
        UpdateTelemetrySummary(now_ms, is_decel_phase);
        bool both_fast_zero = cmd.left.mode == WHEEL_ACT_DRIVE_FAST_DECAY && cmd.left.duty_percent == 0.0f &&
                              cmd.right.mode == WHEEL_ACT_DRIVE_FAST_DECAY && cmd.right.duty_percent == 0.0f;
        if (both_fast_zero) {
            Motor_Brake();
        } else {
            Motor_SetCommand(cmd);
            Motor_Enable();
        }
    } else {
        UpdateTelemetrySummary(now_ms, false);
        WheelDuty duty = tracking_duty;
        if (duty.left_percent == 0.0f && duty.right_percent == 0.0f) {
            Motor_Brake();
        } else {
            Motor_Set(fminf(duty_limit_percent, duty.left_percent), fminf(duty_limit_percent, duty.right_percent));
            Motor_Enable();
        }
    }
}

/* SWD 读取 RAM 环形缓冲，不暂停主循环。序号最后发布，读取脚本据此去重。 */
static void RecordSpeedTrace(uint32_t now_ms)
{
    bool running = status.state == CAR_TRACKING;
    if (!speed_trace_active || (running && now_ms - speed_trace_sample_ms < speed_trace_period_ms)) {
        return;
    }
    speed_trace_sample_ms = now_ms;
    const MotorStatus *motor = Motor_Read();
    const IrReading *ir = Infrared_Read();
    uint32_t count = speed_trace_count;
    volatile SpeedTraceSample *sample = &speed_trace[count % SPEED_TRACE_CAPACITY];
    float run_travel_mm = fmaxf(0.0f, motor->travel_mm - run_start_travel_mm);
    uint8_t flags = (uint8_t)((motor->encoder_ok ? 1u : 0u) |
                              (tracking.recovering ? 2u : 0u) |
                              (motor->braking ? 4u : 0u) |
                              (((uint8_t)ir->state & 0x07u) << 3u));
    uint8_t brake_cfg = speed_profile != NULL ? (uint8_t)speed_profile->brake.mode : 0u;
    *sample = (SpeedTraceSample){
        .elapsed_ms = now_ms - speed_trace_started_ms,
        .travel_mm_x10 = (uint32_t)lroundf(run_travel_mm * 10.0f),
        .req_l_mm_s = ClampToI16(tracking_speed_target.left_mm_s),
        .req_r_mm_s = ClampToI16(tracking_speed_target.right_mm_s),
        .tgt_l_mm_s = ClampToI16(speed_control.left.target_mm_s),
        .tgt_r_mm_s = ClampToI16(speed_control.right.target_mm_s),
        .raw_l_mm_s = ClampToI16(motor->left_mm_s),
        .raw_r_mm_s = ClampToI16(motor->right_mm_s),
        .filt_l_mm_s = ClampToI16(speed_control.left.measured_mm_s),
        .filt_r_mm_s = ClampToI16(speed_control.right.measured_mm_s),
        .ff_l_x10 = ClampToI16(speed_control.left.ff_percent * 10.0f),
        .ff_r_x10 = ClampToI16(speed_control.right.ff_percent * 10.0f),
        .p_l_x10 = ClampToI16(speed_control.left.p_percent * 10.0f),
        .p_r_x10 = ClampToI16(speed_control.right.p_percent * 10.0f),
        .i_l_x10 = ClampToI16(speed_control.left.integral_percent * 10.0f),
        .i_r_x10 = ClampToI16(speed_control.right.integral_percent * 10.0f),
        .drive_l_x10 = ClampToI16(speed_control.left.drive_percent * 10.0f),
        .drive_r_x10 = ClampToI16(speed_control.right.drive_percent * 10.0f),
        .brake_l_x10 = ClampToI16(speed_control.left.brake_percent * 10.0f),
        .brake_r_x10 = ClampToI16(speed_control.right.brake_percent * 10.0f),
        .body_target_mm_s = ClampToI16(current_body_target_mm_s),
        .ir_error_x100 = ClampToI16(ir->error * 100.0f),
        .ir_deriv_x10 = ClampToI16(tracking.derivative * 10.0f),
        .ir_raw = ir->raw,
        .ir_black = ir->black,
        .brake_mode_l = (uint8_t)speed_control.left.brake_state,
        .brake_mode_r = (uint8_t)speed_control.right.brake_state,
        .flags = flags,
        .state = (uint8_t)status.state,
        .reason = (uint8_t)status.reason,
        .brake_cfg_mode = brake_cfg,
    };
    sample->sequence = count + 1u;
    speed_trace_count = count + 1u;
    speed_trace_active = running;
}

static void UpdateStopping(uint32_t now_ms)
{
    /* 遇障停车期间保持四路双高且 MCU_RUN=0，维持硬件停车灯 LED1 常亮直至按探测键重新接管。 */
    Motor_Disable();
    if (!Motor_IsStopped()) {
        if (stop_confirmed || now_ms - status.state_entered_ms >= STOP_TIMEOUT_MS) {
            EnterFault(CAR_REASON_STOP_TIMEOUT,now_ms);
        }
        return;
    }
    if (!stop_confirmed) {
        stopped_ms = now_ms;
        stop_confirmed = true;
    }
    if (now_ms - stopped_ms < AUTO_STOP_BUZZ_MS) {
        Indicate(false,true);
    } else {
        Indicate(false,false);
        EnterState(CAR_WAIT_PROBE,CAR_REASON_STOPPED,now_ms);
    }
}

static float ComputeSignedProbingDuty(float target_mm_s, float measured_mm_s, const WheelSpeedConfig *cfg,
                                      float *integral_percent, float dt_s, bool new_sample)
{
    if (fabsf(target_mm_s) < 1.0f) {
        *integral_percent = 0.0f;
        return 0.0f;
    }
    float sign = target_mm_s >= 0.0f ? 1.0f : -1.0f;
    float mag_target = fabsf(target_mm_s);
    float mag_meas = measured_mm_s * sign;
    float error = mag_target - mag_meas;
    float ff = CAR_TARGET_SPEED_FF_BASE_PERCENT + cfg->ff_slope * mag_target;
    float p = CAR_TARGET_SPEED_KP * error;
    if (new_sample) {
        float limit = CAR_TARGET_INTEGRAL_MAX_PERCENT;
        float next_i = Car_Clamp(*integral_percent + CAR_TARGET_SPEED_KI * error * dt_s, -limit, limit);
        float cand = ff + p + next_i;
        if (!(cand > CAR_TARGET_SPEED_PWM_MAX_PERCENT && error > 0.0f) &&
            !(cand < 0.0f && error < 0.0f)) {
            *integral_percent = next_i;
        }
    }
    float mag_duty = Car_Clamp(ff + p + *integral_percent, 0.0f, CAR_TARGET_SPEED_PWM_MAX_PERCENT);
    return sign * mag_duty;
}

static void UpdateProbing(uint32_t now_ms, RangeReading range)
{
    if (now_ms - target.started_ms >= PROBE_TIMEOUT_MS) {
        target.phase = TARGET_FAILED;
        target.failure = TARGET_TIMEOUT;
        EnterFault(CAR_REASON_TARGET,now_ms);
        return;
    }
    const MotorStatus *motor = Motor_Read();
    /* 发射激光时车必须动态制动停稳且 RUN_EN 保持有效；静止期间撤销 MCU_RUN=0 以点亮停车灯 LED1。 */
    bool stopped = Motor_IsStopped();
    if (status.optical_on && (!stopped || !motor->braking || !ReadRunEnable())) {
        EnterFault(CAR_REASON_INTERLOCK,now_ms);
        return;
    }
    if (now_ms - last_target_ms < TARGET_PERIOD_MS) {
        return;
    }
    last_target_ms = now_ms;
    bool motion_allowed = status.run_en_confirmed && ReadRunEnable() && motor->encoder_ok;
    TargetOutput request = Target_Update(&target,(TargetInput){
        .pose=motor->pose,.range=range,.now_ms=now_ms,
        .optical_offset_deg=settings.laser_offset_deg,.stopped=stopped,.motion_allowed=motion_allowed
    });
    servo_requested_deg = request.servo_deg;
    if (target.phase == TARGET_FAILED) {
        EnterFault(CAR_REASON_TARGET,now_ms);
        return;
    }
    if (target.phase == TARGET_DONE) {
        /* 任务书要求四面探测完成后停车并点亮停车灯，鸣叫三组两短一长。 */
        Motor_Disable();
        Indicate(false,false);
        EnterState(CAR_FINISHED,CAR_REASON_COMPLETE,now_ms);
        return;
    }
    /* 在实际写输出前再检查互斥和停稳，规划器只提交请求。 */
    bool requests_output = request.move || request.mark;
    bool unsafe_mark = request.mark && (request.move || !stopped);
    if ((requests_output && !motion_allowed) || unsafe_mark) {
        EnterFault(CAR_REASON_INTERLOCK,now_ms);
        return;
    }
    bool mark_buzz = request.mark && (now_ms - target.mark_ms < CAR_MARK_BUZZ_MS);
    Indicate(request.mark, mark_buzz);
    if (request.move) {
        if (!motor->run_request) {
            Motor_TakeControl();
        }
        if (!probing_was_moving) {
            probing_int_l = 0.0f;
            probing_int_r = 0.0f;
            probing_speed_sample_ms = motor->speed_sample_ms;
            probing_was_moving = true;
        }
        if (speed_profile != NULL) {
            uint32_t dt_ms = motor->speed_sample_ms - probing_speed_sample_ms;
            bool new_sample = dt_ms != 0u;
            float dt_s = new_sample ? fminf((float)dt_ms * 0.001f, 0.05f) : 0.0f;
            if (new_sample) {
                probing_speed_sample_ms = motor->speed_sample_ms;
            }
            float left_duty = ComputeSignedProbingDuty(request.duty.left_percent * CAR_TARGET_SPEED_PER_DUTY_MM_S,
                                                       motor->left_mm_s, &speed_profile->left,
                                                       &probing_int_l, dt_s, new_sample);
            float right_duty = ComputeSignedProbingDuty(request.duty.right_percent * CAR_TARGET_SPEED_PER_DUTY_MM_S,
                                                        motor->right_mm_s, &speed_profile->right,
                                                        &probing_int_r, dt_s, new_sample);
            Motor_Set(left_duty, right_duty);
        } else {
            Motor_Set(request.duty.left_percent,request.duty.right_percent);
        }
        Motor_Enable();
    } else if (request.mark) {
        /* 每面停稳打靶 10 s 期间拉低 MCU_RUN=0 点亮硬件停车指示灯 LED1。 */
        probing_int_l = 0.0f;
        probing_int_r = 0.0f;
        probing_was_moving = false;
        Motor_Disable();
    } else {
        probing_int_l = 0.0f;
        probing_int_r = 0.0f;
        probing_was_moving = false;
        Motor_Brake();
    }
}

static bool PrepareTrackingRun(uint32_t now_ms)
{
    uint32_t requested_mode = runtime_drive_mode_request;
    if (requested_mode > (uint32_t)TRACK_DRIVE_STEP_TEST) {
        return false;
    }
    tracking_drive = (TrackingDriveMode)requested_mode;

    if (ModeNeedsSpeedProfile(tracking_drive)) {
        if (!has_speed_profile) {
            return false;
        }
        uint32_t requested_brake = speed_brake_mode_request;
        if (requested_brake > (uint32_t)SPEED_BRAKE_REVERSE_LIMITED) {
            return false;
        }
        runtime_speed_profile.brake.mode = (SpeedBrakeMode)requested_brake;
        speed_profile = &runtime_speed_profile;
        if (!SpeedControl_IsConfigured(speed_profile)) {
            return false;
        }
    }

    if (tracking_drive == TRACK_DRIVE_CALIBRATION) {
        float pwm_percent = calibration_pwm_percent;
        if (!isfinite(pwm_percent) || pwm_percent <= 0.0f || pwm_percent > CAR_CALIBRATION_MAX_PWM_PERCENT ||
            pwm_percent > 100.0f) {
            return false;
        }
        calibration = (MotorCalibration){.active = true, .pwm_percent = pwm_percent};
        calibration_sample_ms = Motor_Read()->speed_sample_ms;
    }
    if (tracking_drive == TRACK_DRIVE_STRAIGHT_TEST) {
        straight_test_mm_s = straight_test_request_mm_s;
        if (straight_test_mm_s != 250u && straight_test_mm_s != 400u &&
            straight_test_mm_s != 550u && straight_test_mm_s != 650u &&
            straight_test_mm_s != 700u && straight_test_mm_s != 800u) {
            return false;
        }
    }
    if (tracking_drive == TRACK_DRIVE_STEP_TEST) {
        active_step_case = step_test_case_request;
        step_high_mm_s = step_test_high_mm_s;
        step_mid_mm_s = step_test_mid_mm_s;
        step_low_mm_s = step_test_low_mm_s;
        float max_v = speed_profile->line.max_mm_s;
        bool speeds_ok = isfinite(step_high_mm_s) && isfinite(step_mid_mm_s) && isfinite(step_low_mm_s) &&
                         step_high_mm_s >= 150.0f && step_high_mm_s <= max_v &&
                         step_mid_mm_s >= 0.0f && step_mid_mm_s <= step_high_mm_s &&
                         step_low_mm_s >= 0.0f && step_low_mm_s <= step_high_mm_s;
        if (active_step_case < STEP_TEST_ACCEL || active_step_case > STEP_TEST_DECEL_COMPARE || !speeds_ok) {
            return false;
        }
    }

    tracking = (Tracking){0};
    speed_control = (SpeedControl){.last_sample_ms = Motor_Read()->speed_sample_ms};
    run_start_travel_mm = Motor_Read()->travel_mm;
    lap_start_travel_mm = run_start_travel_mm;
    next_segment_index = 0u;
    decel_tracking_active = false;
    decel_settled = false;
    decel_settle_band_ms = 0u;
    summary_last_sample_ms = Motor_Read()->speed_sample_ms;
    fault_snapshot = (FaultSnapshot){0};
    telemetry_summary = (RunTelemetrySummary){
        .lap_length_mm = lap_length_mm_request,
        .lap_start_ms = now_ms,
        .active_drive_mode = (uint8_t)tracking_drive,
        .active_brake_mode = speed_profile != NULL ? (uint8_t)speed_profile->brake.mode : 0u,
        .active_step_case = (uint8_t)active_step_case,
    };

    if (ModeNeedsSpeedProfile(tracking_drive)) {
        uint32_t requested_period = speed_trace_period_request_ms;
        if (requested_period >= SPEED_PERIOD_MS && requested_period <= 100u) {
            speed_trace_period_ms = requested_period;
        } else {
            speed_trace_period_ms = (tracking_drive == TRACK_DRIVE_SPEED_PI)
                                    ? SPEED_TRACE_TRACK_PERIOD_MS
                                    : SPEED_TRACE_TEST_PERIOD_MS;
        }
        speed_trace_count = 0u;
        speed_trace_started_ms = now_ms;
        speed_trace_sample_ms = now_ms - speed_trace_period_ms;
        speed_trace_active = true;
    } else {
        speed_trace_active = false;
    }
    return true;
}

/* 各任务均有固定的主循环调用间隔。安全检查不等待下一轮控制调度。 */
void App_Update(void)
{
    /* 1. 采样输入。高电平经消抖后才允许起步，低电平可立即触发故障。 */
    uint32_t now_ms = HAL_GetTick();
    bool run_en_high = ReadRunEnable();
    bool run_en_rising_edge = UpdateDebouncedInput(&run_en_input,run_en_high,now_ms);
    bool probe_key_pressed = HAL_GPIO_ReadPin(PROBE_KEY_GPIO_Port,PROBE_KEY_Pin) == GPIO_PIN_RESET;
    bool probe_key_press_edge = UpdateDebouncedInput(&probe_key_input,probe_key_pressed,now_ms);
    /* 2. 上电后必须先见过低电平，再接受启动上升沿。 */
    status.run_en_confirmed = run_en_input.confirmed_level && run_en_high;
    if (!run_en_high && !run_en_input.confirmed_level && now_ms - run_en_input.changed_ms >= BUTTON_DEBOUNCE_MS) {
        run_en_seen_low = true;
    }
    /* 3. 先写入上轮申请的舵机角，触发测距时给回波记下实际命令角。 */
    UpdateServo(now_ms);
    Ultrasonic_Update(now_ms,status.servo_deg);
    RangeReading range = Ultrasonic_Read(now_ms);
    Infrared_Update(now_ms);

    /* 4. 故障抢占当前状态，状态分支不会再提交移动指令。 */
    if (!Motor_Read()->encoder_ok && status.state != CAR_FAULT) {
        EnterFault(CAR_REASON_ENCODER,now_ms);
    }
    if (!run_en_high && (Motor_Read()->run_request || status.state == CAR_STOPPING ||
                         status.state == CAR_WAIT_PROBE || status.state == CAR_PROBING)) {
        EnterFault(CAR_REASON_RUN_EN,now_ms);
    }

    /* 5. 每轮只执行当前状态的任务。进入新状态时记录原因和时刻。 */
    switch (status.state) {
    case CAR_IDLE:
        if (run_en_rising_edge && run_en_seen_low) {
            TrackingDriveMode requested_mode = runtime_drive_mode_request <= (uint32_t)TRACK_DRIVE_STEP_TEST
                                               ? (TrackingDriveMode)runtime_drive_mode_request
                                               : tracking_drive;
            bool range_ready = tracking_stop_distance_mm == 0 || IsUsableForwardRange(range) ||
                               (requested_mode == TRACK_DRIVE_SPEED_PI && IsForwardRange(range) &&
                                range.sequence != 0u && range.state != RANGE_STALE && range.state != RANGE_WAITING);
            IrState infrared = Infrared_Read()->state;
            bool infrared_ready = infrared == IR_NORMAL;
            if (requested_mode == TRACK_DRIVE_CALIBRATION ||
                requested_mode == TRACK_DRIVE_STRAIGHT_TEST ||
                requested_mode == TRACK_DRIVE_STEP_TEST) {
                infrared_ready = CalibrationInfraredReady(infrared);
            }
            bool timing_ok = now_ms - boot_ms >= READY_TIMING_MS;
            bool prep_ok = timing_ok && range_ready && infrared_ready && PrepareTrackingRun(now_ms);
            if (prep_ok) {
                Motor_TakeControl();
                EnterState(CAR_TRACKING,CAR_REASON_START,now_ms);
                UpdateTracking(now_ms,range);
            } else {
                uint8_t init_flags = (uint8_t)((timing_ok ? 1u : 0u) |
                                               (range_ready ? 2u : 0u) |
                                               (infrared_ready ? 4u : 0u) |
                                               (prep_ok ? 8u : 0u));
                LatchFaultSnapshot(1u, CAR_FAULT, CAR_REASON_INIT, now_ms, range, init_flags);
                EnterFault(CAR_REASON_INIT,now_ms);
            }
        }
        break;
    case CAR_TRACKING:
        UpdateTracking(now_ms,range);
        break;
    case CAR_STOPPING:
        UpdateStopping(now_ms);
        break;
    case CAR_WAIT_PROBE:
        if (!probe_key_pressed && !probe_key_input.confirmed_level) {
            probe_key_released = true;
        }
        if (probe_key_press_edge && probe_key_released && Motor_IsStopped() &&
            status.run_en_confirmed && Motor_Read()->encoder_ok) {
            /* 按探测键后重新拉高 MCU_RUN（等待 2 ms 放行稳定），熄灭停车灯并启动四面探测。 */
            Motor_TakeControl();
            Target_Start(&target,now_ms);
            EnterState(CAR_PROBING,CAR_REASON_PROBE_KEY,now_ms);
        }
        break;
    case CAR_PROBING:
        UpdateProbing(now_ms,range);
        break;
    case CAR_FINISHED:
        Indicate(false, tracking_drive != TRACK_DRIVE_CALIBRATION &&
                        tracking_drive != TRACK_DRIVE_STRAIGHT_TEST &&
                        tracking_drive != TRACK_DRIVE_STEP_TEST &&
                        App_BeepPattern(now_ms-status.state_entered_ms));
        break;
    case CAR_FAULT:
        Motor_Brake();
        break;
    }
    /* 6. 采集编码器，按本轮请求统一更新 PWM。 */
    Motor_Update();
    RecordSpeedTrace(now_ms);
}

const CarStatus *App_Status(void)
{
    return &status;
}

const Target *App_Target(void)
{
    return &target;
}

const MotorCalibration *App_Calibration(void)
{
    return &calibration;
}

const RunTelemetrySummary *App_TelemetrySummary(void)
{
    return (const RunTelemetrySummary *)&telemetry_summary;
}

const FaultSnapshot *App_FaultSnapshot(void)
{
    return (const FaultSnapshot *)&fault_snapshot;
}
