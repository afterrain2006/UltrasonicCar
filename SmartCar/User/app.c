/*
 * 管理状态、定时任务和执行器许可。驱动与目标模块提供数据或请求。
 * main 只调用初始化和循环。用 SWD 观察 status.state、status.reason 和目标阶段。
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
static uint32_t boot_ms, last_track_ms, last_target_ms, servo_update_ms, servo_changed_ms;
static uint32_t stopped_ms;
static uint16_t tracking_stop_distance_mm;
static bool run_en_seen_low, stop_confirmed, probe_key_released, servo_ready;
static volatile bool optical_deadline_elapsed;
static int16_t servo_requested_deg;
static bool optical_cutoff_armed;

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
    status.state = state;
    status.reason = reason;
    status.state_entered_ms = now_ms;
}

static void EnterFault(CarReason reason, uint32_t now_ms)
{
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
    uint32_t pulse_us = (uint32_t)(SERVO_CENTER_US + SERVO_POLARITY * SERVO_US_PER_DEG * servo_requested_deg);
    __HAL_TIM_SET_COMPARE(&htim15,TIM_CHANNEL_1,pulse_us);
    status.servo_deg = servo_requested_deg;
    servo_changed_ms = now_ms;
}

void App_Init(uint16_t obstacle_stop_distance_mm)
{
    tracking_stop_distance_mm = obstacle_stop_distance_mm;
    boot_ms = status.state_entered_ms = HAL_GetTick();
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
    if (!motor_ok || !range_ok || !servo_ready) {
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
    Motor_Brake();
    stop_confirmed = false;
    probe_key_released = false;
    EnterState(CAR_STOPPING,CAR_REASON_OBSTACLE,now_ms);
}

static void UpdateTracking(uint32_t now_ms, RangeReading range)
{
    float duty_limit_percent = 100.0f;
    if (tracking_stop_distance_mm != 0) {
        if (IsForwardRange(range) && range.state == RANGE_VALID && range.distance_mm <= tracking_stop_distance_mm) {
            BeginObstacleStop(now_ms);
            return;
        }
        /* 侧向回波不能用于循迹。偶发坏帧降速，失去前向或新鲜读数时停车。 */
        if (!IsForwardRange(range) || range.state == RANGE_STALE || range.state == RANGE_FAULT) {
            EnterFault(CAR_REASON_RANGE,now_ms);
            return;
        }
        if (!IsUsableForwardRange(range)) {
            duty_limit_percent = CAR_LINE_RECOVERY_DUTY;
        }
    }
    if (now_ms - last_track_ms >= TRACK_PERIOD_MS) {
        last_track_ms = now_ms;
        if (Tracking_Update(&tracking,CAR_DEFAULT_TRACKING_MODE,&settings,*Infrared_Read(),now_ms,
                            Motor_Read()->travel_mm,&tracking_duty) == TRACK_STOP) {
            EnterFault(CAR_REASON_LINE,now_ms);
            return;
        }
    }
    if (tracking_duty.left_percent == 0 && tracking_duty.right_percent == 0) {
        Motor_Brake();
    } else {
        Motor_Set(fminf(duty_limit_percent,tracking_duty.left_percent),fminf(duty_limit_percent,tracking_duty.right_percent));
        Motor_Enable();
    }
}

static void UpdateStopping(uint32_t now_ms)
{
    Motor_Brake();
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

static void UpdateProbing(uint32_t now_ms, RangeReading range)
{
    if (now_ms - target.started_ms >= PROBE_TIMEOUT_MS) {
        target.phase = TARGET_FAILED;
        target.failure = TARGET_TIMEOUT;
        EnterFault(CAR_REASON_TARGET,now_ms);
        return;
    }
    const MotorStatus *motor = Motor_Read();
    /* MCU_RUN 持续高只表示仍由 MCU 控制。光源依据双高制动和编码器停稳。 */
    bool stopped = Motor_IsStopped();
    if (status.optical_on && (!stopped || !motor->run_request || !ReadRunEnable())) {
        EnterFault(CAR_REASON_INTERLOCK,now_ms);
        return;
    }
    if (now_ms - last_target_ms < TARGET_PERIOD_MS) {
        return;
    }
    last_target_ms = now_ms;
    bool motion_allowed = status.run_en_confirmed && ReadRunEnable() && motor->encoder_ok && motor->run_request;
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
        Motor_Brake();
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
    Indicate(request.mark,request.mark);
    if (request.move) {
        Motor_Set(request.duty.left_percent,request.duty.right_percent);
        Motor_Enable();
    } else {
        Motor_Brake();
    }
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
    if (!run_en_high && Motor_Read()->run_request) {
        EnterFault(CAR_REASON_RUN_EN,now_ms);
    }

    /* 5. 每轮只执行当前状态的任务。进入新状态时记录原因和时刻。 */
    switch (status.state) {
    case CAR_IDLE:
        if (run_en_rising_edge && run_en_seen_low) {
            bool range_ready = tracking_stop_distance_mm == 0 || IsUsableForwardRange(range);
            if (now_ms - boot_ms >= READY_TIMING_MS && range_ready &&
                Infrared_Read()->state == IR_NORMAL) {
                tracking = (Tracking){0};
                Motor_TakeControl();
                EnterState(CAR_TRACKING,CAR_REASON_START,now_ms);
                UpdateTracking(now_ms,range);
            } else {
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
            status.run_en_confirmed && Motor_Read()->run_request) {
            Target_Start(&target,now_ms);
            EnterState(CAR_PROBING,CAR_REASON_PROBE_KEY,now_ms);
        }
        break;
    case CAR_PROBING:
        UpdateProbing(now_ms,range);
        break;
    case CAR_FINISHED:
        Indicate(false,App_BeepPattern(now_ms-status.state_entered_ms));
        break;
    case CAR_FAULT:
        Motor_Brake();
        break;
    }
    /* 6. 采集编码器，按本轮请求统一更新 PWM。 */
    Motor_Update();
}

const CarStatus *App_Status(void)
{
    return &status;
}

const Target *App_Target(void)
{
    return &target;
}
