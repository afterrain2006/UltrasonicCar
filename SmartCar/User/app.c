/*
 * 管理状态、定时任务和执行器许可。驱动与目标模块提供数据或请求。
 * main 调用初始化和循环，debug 请求受控操作。观察 state、reason、run_request、optical_on。
 */
#include "app.h"
#include "main.h"
#include "tim.h"
#include <math.h>
#include <string.h>

typedef struct { bool raw, stable; uint32_t changed_ms; } Button;

static CarConfig settings = {
    .kp=CAR_DEFAULT_KP, .kd=CAR_DEFAULT_KD, .speed_percent=CAR_DEFAULT_SPEED_PERCENT,
    .track_mm=CAR_DEFAULT_TRACK_MM, .counts_per_revolution=CAR_DEFAULT_COUNTS_PER_REV,
    .analog_duty_per_mv=CAR_ANALOG_DEFAULT_GAIN, .laser_offset_deg=CAR_DEFAULT_LASER_OFFSET_DEG,
    .stop_distance_mm=RANGE_DEFAULT_STOP_MM, .analog_center_mv=CAR_ANALOG_DEFAULT_CENTER_MV,
    .ir_high_is_black=CAR_IR_BLACK_HIGH, .ir_order=CAR_IR_DEFAULT_ORDER
};
static CarStatus status = {.state=CAR_IDLE, .reason=CAR_REASON_BOOT, .mode=DIGITAL_PD};
static Tracking tracking;
static Target target = {.phase=TARGET_DONE};
static Button run_button, probe_button;
static WheelDuty debug_duty, track_duty;
static uint32_t boot_ms, last_track_ms, last_target_ms, servo_update_ms, servo_changed_ms;
static uint32_t debug_command_ms, debug_arm_ms, stopped_ms;
static bool run_seen_low, stopped_confirmed, probe_released, debug_move, debug_scan, servo_ready;
static volatile bool optical_deadline_elapsed;
static int16_t servo_requested_deg;
static bool optical_cutoff_armed;

static bool RunInput(void)
{
    return HAL_GPIO_ReadPin(RUN_EN_GPIO_Port,RUN_EN_Pin) == GPIO_PIN_SET;
}

static bool Debounce(Button *button, bool value, uint32_t now)
{
    if (value != button->raw) {
        button->raw = value;
        button->changed_ms = now;
    }
    if (button->stable == value || !Car_Due(now,button->changed_ms,BUTTON_DEBOUNCE_MS)) {
        return false;
    }
    button->stable = value;
    return value;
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
    if (__HAL_RCC_GPIOA_IS_CLK_ENABLED()) {
        /* 先让引脚退出复用态，避免异常制动时旧 PWM 顶住二极管注入。 */
        GPIOA->MODER |= GPIO_MODER_MODE8_Msk | GPIO_MODER_MODE9_Msk |
                        GPIO_MODER_MODE10_Msk | GPIO_MODER_MODE11_Msk;
    }
    if (__HAL_RCC_GPIOB_IS_CLK_ENABLED()) {
        HAL_GPIO_WritePin(GPIOB,LASER_EN_Pin | MCU_RUN_Pin | MCU_BUZZ_Pin | MCU_TRIG_Pin,GPIO_PIN_RESET);
    }
}

static void State(CarState state, CarReason reason, uint32_t now)
{
    status.state = state;
    status.reason = reason;
    status.state_ms = now;
    ++status.transitions;
    if (state != CAR_DEBUG) {
        status.debug_armed = false;
        debug_move = false;
        debug_scan = false;
    }
}

static void Fault(CarReason reason, uint32_t now)
{
    Indicate(false,false);
    Motor_Disable();
    servo_requested_deg = 0;
    if (status.state != CAR_FAULT) {
        State(CAR_FAULT,reason,now);
    }
}

void App_Stop(void)
{
    uint32_t now = HAL_GetTick();
    Indicate(false,false);
    Motor_Brake();
    servo_requested_deg = 0;
    if (status.state != CAR_FAULT) {
        State(CAR_FAULT,CAR_REASON_USER_STOP,now);
    }
}

static void SetServo(uint32_t now)
{
    if (!servo_ready || !Car_Due(now,servo_update_ms,SERVO_PERIOD_MS)) {
        return;
    }
    servo_update_ms = now;
    if (status.servo_deg == servo_requested_deg) {
        return;
    }
    uint32_t pulse_us = (uint32_t)(SERVO_CENTER_US + SERVO_POLARITY * SERVO_US_PER_DEG * servo_requested_deg);
    __HAL_TIM_SET_COMPARE(&htim15,TIM_CHANNEL_1,pulse_us);
    status.servo_deg = servo_requested_deg;
    servo_changed_ms = now;
}

void App_Init(void)
{
    boot_ms = status.state_ms = HAL_GetTick();
    servo_changed_ms = boot_ms;
    run_button.raw = RunInput();
    run_button.changed_ms = boot_ms;
    probe_button.raw = HAL_GPIO_ReadPin(PROBE_KEY_GPIO_Port,PROBE_KEY_Pin) == GPIO_PIN_RESET;
    probe_button.changed_ms = boot_ms;
    Infrared_Init(&settings);
    bool motor_ok = Motor_Init(&settings);
    bool range_ok = Ultrasonic_Init();
    __HAL_TIM_SET_COMPARE(&htim15,TIM_CHANNEL_1,SERVO_CENTER_US);
    servo_ready = HAL_TIM_PWM_Start(&htim15,TIM_CHANNEL_1) == HAL_OK;
    if (!motor_ok || !range_ok || !servo_ready) {
        Fault(CAR_REASON_INIT,boot_ms);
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

static bool ForwardRange(RangeReading range)
{
    return range.angle_deg == 0 && status.servo_deg == 0 &&
           (int32_t)(range.trigger_ms-servo_changed_ms) >= SERVO_SETTLE_MS;
}

static bool RangeHealthy(RangeReading range)
{
    return ForwardRange(range) && (range.state == RANGE_VALID || range.state == RANGE_NO_ECHO);
}

static void BeginObstacleStop(uint32_t now)
{
    Motor_Brake();
    stopped_confirmed = false;
    probe_released = false;
    State(CAR_STOPPING,CAR_REASON_OBSTACLE,now);
}

static void Track(uint32_t now, RangeReading range)
{
    if (ForwardRange(range) && range.state == RANGE_VALID && range.distance_mm <= settings.stop_distance_mm) {
        BeginObstacleStop(now);
        return;
    }
    if (!ForwardRange(range) || range.state == RANGE_STALE || range.state == RANGE_FAULT) {
        Fault(CAR_REASON_RANGE,now);
        return;
    }
    if (Car_Due(now,last_track_ms,TRACK_PERIOD_MS)) {
        last_track_ms = now;
        if (Tracking_Update(&tracking,status.mode,&settings,*Infrared_Read(),now,
                            Motor_Read()->travel_mm,&track_duty) == TRACK_STOP) {
            Fault(CAR_REASON_LINE,now);
            return;
        }
    }
    float cap = RangeHealthy(range) ? 100.0f : CAR_LINE_RECOVERY_DUTY;
    if (track_duty.left_percent == 0 && track_duty.right_percent == 0) {
        Motor_Brake();
    } else {
        Motor_Set(fminf(cap,track_duty.left_percent),fminf(cap,track_duty.right_percent));
        Motor_Enable();
    }
}

static void ContinueStop(uint32_t now)
{
    Motor_Brake();
    if (!Motor_IsStopped()) {
        if (stopped_confirmed || Car_Due(now,status.state_ms,STOP_TIMEOUT_MS)) {
            Fault(CAR_REASON_STOP_TIMEOUT,now);
        }
        return;
    }
    if (!stopped_confirmed) {
        stopped_ms = now;
        stopped_confirmed = true;
    }
    if (!Car_Due(now,stopped_ms,AUTO_STOP_BUZZ_MS)) {
        Indicate(false,true);
    } else {
        Indicate(false,false);
        State(CAR_WAIT_PROBE,CAR_REASON_STOPPED,now);
    }
}

static void ContinueTarget(uint32_t now, RangeReading range)
{
    bool scan_only = status.state == CAR_DEBUG;
    if (!scan_only && Car_Due(now,target.started_ms,PROBE_TIMEOUT_MS)) {
        target.phase = TARGET_FAILED;
        target.failure = TARGET_TIMEOUT;
        Fault(CAR_REASON_TARGET,now);
        return;
    }
    if (status.optical_on && (!Motor_IsStopped() || !RunInput() || Motor_Read()->run_request)) {
        Fault(CAR_REASON_INTERLOCK,now);
        return;
    }
    if (!Car_Due(now,last_target_ms,TARGET_PERIOD_MS)) {
        return;
    }
    last_target_ms = now;
    bool permit = !scan_only && SMARTCAR_MOTOR_INTERLOCK_VERIFIED &&
                  status.hardware_start && RunInput() && Motor_Read()->encoder_ok;
    bool optical_allowed = permit && SMARTCAR_OPTICAL_MODULE_VERIFIED && Motor_IsStopped() &&
                           !Motor_Read()->run_request;
    TargetOutput request = Target_Update(&target,(TargetInput){
        .pose=Motor_Read()->pose,.range=range,.now_ms=now,
        .optical_offset_deg=settings.laser_offset_deg,.stopped=Motor_IsStopped(),
        .motion_allowed=permit,.optical_allowed=optical_allowed
    });
    servo_requested_deg = request.servo_deg;
    if (target.phase == TARGET_FAILED) {
        if (scan_only) {
            debug_scan = false;
            servo_requested_deg = 0;
        } else {
            Fault(CAR_REASON_TARGET,now);
        }
        return;
    }
    if (target.phase == TARGET_DONE) {
        Motor_Brake();
        Indicate(false,false);
        if (scan_only) {
            debug_scan = false;
        } else {
            State(CAR_FINISHED,CAR_REASON_COMPLETE,now);
        }
        return;
    }
    if (request.move && (request.mark || !permit)) {
        Fault(CAR_REASON_INTERLOCK,now);
        return;
    }
    Indicate(request.mark && optical_allowed,request.buzz && optical_allowed);
    if (request.move) {
        Motor_Set(request.duty.left_percent,request.duty.right_percent);
        Motor_Enable();
    } else {
        Motor_Brake();
    }
}

static void ContinueDebug(uint32_t now, RangeReading range)
{
    if (debug_scan) {
        ContinueTarget(now,range);
    }
    if (status.debug_armed && Car_Due(now,debug_arm_ms,MOTOR_DEBUG_ARM_MS)) {
        (void)App_DebugArm(false);
    }
    if (!status.debug_armed || !debug_move) {
        return;
    }
    if (Car_Due(now,debug_arm_ms,MOTOR_DEBUG_ARM_MS) || !RunInput() ||
        !RangeHealthy(range) || (range.state == RANGE_VALID && range.distance_mm <= settings.stop_distance_mm)) {
        (void)App_DebugArm(false);
    } else if (Car_Due(now,debug_command_ms,MOTOR_DEBUG_TIMEOUT_MS)) {
        debug_move = false;
        Motor_Brake();
    } else {
        Motor_Set(debug_duty.left_percent,debug_duty.right_percent);
        Motor_Enable();
    }
}

/* 各任务均有固定的主循环调用间隔。安全检查不等待下一轮控制调度。 */
void App_Update(void)
{
    uint32_t now = HAL_GetTick();
    bool raw_run = RunInput();
    bool run_pressed = Debounce(&run_button,raw_run,now);
    bool raw_probe = HAL_GPIO_ReadPin(PROBE_KEY_GPIO_Port,PROBE_KEY_Pin) == GPIO_PIN_RESET;
    bool probe_pressed = Debounce(&probe_button,raw_probe,now);
    status.hardware_start = run_button.stable && raw_run;
    if (!raw_run && !run_button.stable && Car_Due(now,run_button.changed_ms,BUTTON_DEBOUNCE_MS)) {
        run_seen_low = true;
    }
    SetServo(now);
    Ultrasonic_Update(now,status.servo_deg);
    RangeReading range = Ultrasonic_Read(now);
    Infrared_Update(now);
    if (!Motor_Read()->encoder_ok && status.state != CAR_FAULT) {
        Fault(CAR_REASON_ENCODER,now);
    }
    if (!raw_run && (status.state == CAR_TRACKING || status.state == CAR_PROBING ||
                     (status.state == CAR_DEBUG && Motor_Read()->run_request))) {
        Fault(CAR_REASON_RUN_EN,now);
    }

    switch (status.state) {
    case CAR_IDLE:
        if (run_pressed && run_seen_low && SMARTCAR_MOTOR_INTERLOCK_VERIFIED) {
            if (Car_Due(now,boot_ms,READY_TIMING_MS) && RangeHealthy(range) &&
                Infrared_Read()->state == IR_NORMAL) {
                Tracking_Reset(&tracking);
                State(CAR_TRACKING,CAR_REASON_START,now);
                Track(now,range);
            } else {
                Fault(CAR_REASON_INIT,now);
            }
        }
        break;
    case CAR_TRACKING:
        Track(now,range);
        break;
    case CAR_STOPPING:
        ContinueStop(now);
        break;
    case CAR_WAIT_PROBE:
        if (!raw_probe && !probe_button.stable) {
            probe_released = true;
        }
        if (probe_pressed && probe_released && Motor_IsStopped() && status.hardware_start &&
            SMARTCAR_MOTOR_INTERLOCK_VERIFIED) {
            Target_Start(&target,now,false,!SMARTCAR_OPTICAL_MODULE_VERIFIED);
            State(CAR_PROBING,CAR_REASON_PROBE_KEY,now);
        }
        break;
    case CAR_PROBING:
        ContinueTarget(now,range);
        break;
    case CAR_FINISHED:
        Indicate(false,App_BeepPattern(now-status.state_ms));
        break;
    case CAR_DEBUG:
        ContinueDebug(now,range);
        break;
    case CAR_FAULT:
        Motor_Brake();
        break;
    }
    Motor_Update();
}

bool App_DebugEnter(void)
{
    if (status.state != CAR_IDLE || !Motor_IsStopped()) {
        return false;
    }
    State(CAR_DEBUG,CAR_REASON_DEBUG,HAL_GetTick());
    return true;
}

bool App_DebugExit(void)
{
    if (status.state != CAR_DEBUG || !Motor_IsStopped()) {
        return false;
    }
    debug_scan = false;
    servo_requested_deg = 0;
    State(CAR_IDLE,CAR_REASON_DEBUG_EXIT,HAL_GetTick());
    return true;
}

bool App_DebugArm(bool arm)
{
    if (status.state != CAR_DEBUG) {
        return false;
    }
    if (arm) {
        if (!(SMARTCAR_MOTOR_INTERLOCK_VERIFIED || SMARTCAR_ENABLE_BENCH_MOTOR_TEST) ||
            !status.hardware_start || !Motor_IsStopped() || debug_scan ||
            servo_requested_deg != 0 || !RangeHealthy(Ultrasonic_Read(HAL_GetTick()))) {
            return false;
        }
        debug_arm_ms = HAL_GetTick();
        status.debug_armed = true;
    } else {
        status.debug_armed = debug_move = false;
        Motor_Brake();
    }
    return true;
}

bool App_DebugMotor(float left, float right)
{
    uint32_t now = HAL_GetTick();
    if (status.state != CAR_DEBUG || !status.debug_armed || !status.hardware_start ||
        Car_Due(now,debug_arm_ms,MOTOR_DEBUG_ARM_MS) ||
        !isfinite(left) || !isfinite(right) || fabsf(left) > CAR_DEBUG_MAX_DUTY ||
        fabsf(right) > CAR_DEBUG_MAX_DUTY) {
        return false;
    }
    debug_command_ms = now;
    debug_duty = (WheelDuty){left,right};
    debug_move = left != 0 || right != 0;
    if (!debug_move) {
        Motor_Brake();
    }
    return true;
}

bool App_DebugBrake(void) { return App_DebugArm(false); }

bool App_DebugServo(int16_t angle)
{
    if (status.state != CAR_DEBUG || status.debug_armed || debug_scan || !Motor_IsStopped() ||
        angle < -SERVO_LIMIT_DEG || angle > SERVO_LIMIT_DEG) {
        return false;
    }
    servo_requested_deg = angle;
    return true;
}

bool App_DebugScan(void)
{
    if (status.state != CAR_DEBUG || status.debug_armed || debug_scan || !Motor_IsStopped()) {
        return false;
    }
    Target_Start(&target,HAL_GetTick(),true,true);
    debug_scan = true;
    return true;
}

bool App_SetMode(TrackingMode mode)
{
    if (!Motor_IsStopped() || (status.state != CAR_IDLE && status.state != CAR_DEBUG) ||
        (mode != DIGITAL_PD && mode != ANALOG_DIRECT)) {
        return false;
    }
    status.mode = mode;
    Tracking_Reset(&tracking);
    return true;
}

bool App_SetParameter(const char *name, float value)
{
    if (!isfinite(value) || status.state == CAR_PROBING || status.state == CAR_FAULT) {
        return false;
    }
    struct { const char *name; float *field; float low, high; bool live; } floats[] = {
        {"kp",&settings.kp,0,15,true}, {"kd",&settings.kd,0,0.2f,true},
        {"speed",&settings.speed_percent,0,65,true}, {"track",&settings.track_mm,35,145,false},
        {"counts",&settings.counts_per_revolution,12,8000,false},
        {"analog_gain",&settings.analog_duty_per_mv,-0.15f,0.15f,false},
        {"laser_offset",&settings.laser_offset_deg,-15,15,false},
    };
    for (unsigned i = 0; i < sizeof floats/sizeof floats[0]; ++i) {
        if (strcmp(name,floats[i].name) == 0) {
            if (value < floats[i].low || value > floats[i].high || (!floats[i].live && !Motor_IsStopped())) {
                return false;
            }
            *floats[i].field = value;
            return true;
        }
    }
    if (strcmp(name,"stop_distance") == 0 && value >= RANGE_DEFAULT_STOP_MM && value <= 800 &&
        (Motor_IsStopped() || value >= (float)settings.stop_distance_mm)) {
        settings.stop_distance_mm = (uint16_t)value;
        return true;
    }
    if (strcmp(name,"analog_center") == 0 && Motor_IsStopped() && value >= 500 && value <= 2800) {
        settings.analog_center_mv = (uint16_t)value;
        return true;
    }
    if (strcmp(name,"ir_polarity") == 0 && Motor_IsStopped() && value >= 0 && value <= 255) {
        settings.ir_high_is_black = (uint8_t)value;
        Tracking_Reset(&tracking);
        return true;
    }
    return false;
}

const CarConfig *App_Config(void) { return &settings; }
const CarStatus *App_Status(void) { return &status; }
const Target *App_Target(void) { return &target; }

const char *App_StateName(CarState state)
{
    static const char *const names[] = {"IDLE","TRACKING","STOPPING","WAIT_PROBE","PROBING","FINISHED","FAULT","DEBUG"};
    return (unsigned)state < sizeof names / sizeof names[0] ? names[state] : "FAULT";
}

const char *App_ReasonName(CarReason reason)
{
    static const char *const names[] = {"BOOT","START","OBSTACLE","STOPPED","PROBE_KEY","COMPLETE",
        "DEBUG","DEBUG_EXIT","USER_STOP","RUN_EN","LINE","RANGE","ENCODER","STOP_TIMEOUT","TARGET","INTERLOCK","INIT"};
    return (unsigned)reason < sizeof names / sizeof names[0] ? names[reason] : "INIT";
}
