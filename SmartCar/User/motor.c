/*
 * 管理 TIM1、运行请求、两路编码器和里程。应用层决定何时允许行驶。
 * app 调用执行接口。用 SWD 观察 run_request、stopped 和两轮编码器增量。
 */
#include "motor.h"
#include "main.h"
#include "tim.h"
#include <math.h>

static const CarConfig *settings;
static uint32_t left_progress_ms, right_progress_ms;
static MotorStatus status;
static uint16_t left_previous, right_previous;
static int64_t settled_left_counts, settled_right_counts;
static uint32_t last_sample_ms, last_motion_ms, control_since_ms;

static void WritePwm(float left_in1_percent, float left_in2_percent, float right_in1_percent, float right_in2_percent)
{
    /* 暂停影子寄存器装载，避免 TIM1 在四路 CCR 尚未写完时更新半组 PWM。 */
    htim1.Instance->CR1 |= TIM_CR1_UDIS;
    const float counts_per_percent = (float)(__HAL_TIM_GET_AUTORELOAD(&htim1) + 1u) * 0.01f;
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, (uint32_t)(left_in1_percent * counts_per_percent + 0.5f));
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, (uint32_t)(left_in2_percent * counts_per_percent + 0.5f));
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, (uint32_t)(right_in1_percent * counts_per_percent + 0.5f));
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, (uint32_t)(right_in2_percent * counts_per_percent + 0.5f));
    htim1.Instance->CR1 &= ~TIM_CR1_UDIS;
}

static void SetRunRequest(bool enabled)
{
    HAL_GPIO_WritePin(MCU_RUN_GPIO_Port, MCU_RUN_Pin, enabled ? GPIO_PIN_SET : GPIO_PIN_RESET);
    status.run_request = enabled;
}

/* 初始化硬件并保持运行请求为低。返回各 HAL 启动调用均成功的结果。 */
bool Motor_Init(const CarConfig *config)
{
    settings = config;
    SetRunRequest(false);
    /* 禁止运行时保持四路高，避免主动停止后低电平与二极管注入争用。 */
    WritePwm(100, 100, 100, 100);
    htim1.Instance->EGR = TIM_EGR_UG;
    const uint32_t channels[] = {TIM_CHANNEL_1, TIM_CHANNEL_2, TIM_CHANNEL_3, TIM_CHANNEL_4};
    for (unsigned i = 0; i < sizeof channels / sizeof channels[0]; ++i) {
        if (HAL_TIM_PWM_Start(&htim1, channels[i]) != HAL_OK) {
            return false;
        }
    }
    status.requested = (WheelDuty){0};
    status.command = (MotorCommand){
        .left = {.duty_percent = 100.0f, .mode = WHEEL_ACT_DYNAMIC_BRAKE},
        .right = {.duty_percent = 100.0f, .mode = WHEEL_ACT_DYNAMIC_BRAKE},
    };
    status.braking = true;
    if (HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL) != HAL_OK ||
        HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL) != HAL_OK) {
        return false;
    }
    left_previous = (uint16_t)__HAL_TIM_GET_COUNTER(&htim3);
    right_previous = (uint16_t)__HAL_TIM_GET_COUNTER(&htim4);
    last_sample_ms = last_motion_ms = HAL_GetTick();
    status.speed_sample_ms = last_sample_ms;
    status.encoder_ok = true;
    return true;
}

static WheelCommand SanitizeWheelCommand(WheelCommand command, float *requested_percent)
{
    WheelCommand clean = {.duty_percent = 0.0f, .mode = WHEEL_ACT_DRIVE_FAST_DECAY};
    *requested_percent = 0.0f;
    if (!isfinite(command.duty_percent)) {
        return clean;
    }
    if (command.mode == WHEEL_ACT_DYNAMIC_BRAKE) {
        clean.mode = WHEEL_ACT_DYNAMIC_BRAKE;
        clean.duty_percent = Car_Clamp(command.duty_percent, CAR_BRAKE_PWM_MIN_AWAKE_PERCENT, 100.0f);
        /* 动态制动不要求正向驱动，requested 保持 0，避免误触发驱动堵转保护。 */
        *requested_percent = 0.0f;
    } else if (command.mode == WHEEL_ACT_DRIVE_SLOW_DECAY) {
        clean.mode = WHEEL_ACT_DRIVE_SLOW_DECAY;
        clean.duty_percent = Car_Clamp(command.duty_percent, 0.0f, 100.0f);
        *requested_percent = clean.duty_percent;
    } else if (command.mode == WHEEL_ACT_REVERSE_SLOW_DECAY) {
        clean.mode = WHEEL_ACT_REVERSE_SLOW_DECAY;
        clean.duty_percent = Car_Clamp(command.duty_percent, 0.0f, 100.0f);
        *requested_percent = -clean.duty_percent;
    } else {
        clean.mode = WHEEL_ACT_DRIVE_FAST_DECAY;
        clean.duty_percent = Car_Clamp(command.duty_percent, -100.0f, 100.0f);
        *requested_percent = clean.duty_percent;
    }
    return clean;
}

static void ComputeWheelPwm(WheelCommand command, int motor_sign, float *in1_percent, float *in2_percent)
{
    if (command.mode == WHEEL_ACT_DYNAMIC_BRAKE) {
        float brake_percent = Car_Clamp(command.duty_percent, CAR_BRAKE_PWM_MIN_AWAKE_PERCENT, 100.0f);
        /* 同一 TIM1 计数器同步输出双高脉冲：前 brake% 低侧制动，后 (100-brake)% 高阻滑行。 */
        *in1_percent = brake_percent;
        *in2_percent = brake_percent;
        return;
    }
    if (command.mode == WHEEL_ACT_DRIVE_SLOW_DECAY) {
        float drive_percent = Car_Clamp(command.duty_percent, 0.0f, 100.0f);
        /* 驱-刹混合（慢衰减）：周期内 (100-drive)% 双高制动，drive% 正向驱动。 */
        if (motor_sign >= 0) {
            *in1_percent = 100.0f;
            *in2_percent = 100.0f - drive_percent;
        } else {
            *in1_percent = 100.0f - drive_percent;
            *in2_percent = 100.0f;
        }
        return;
    }

    if (command.mode == WHEEL_ACT_REVERSE_SLOW_DECAY) {
        float rev_percent = Car_Clamp(command.duty_percent, 0.0f, 100.0f);
        /* 慢衰减反向制动：周期内 (100-rev)% 双高动态制动，rev% 反向转矩，消除快衰减滑行死区。 */
        if (motor_sign >= 0) {
            *in1_percent = 100.0f - rev_percent;
            *in2_percent = 100.0f;
        } else {
            *in1_percent = 100.0f;
            *in2_percent = 100.0f - rev_percent;
        }
        return;
    }

    float signed_percent = command.duty_percent * (float)motor_sign;
    /* DRV8871 双输入：正转调 IN1，反转调 IN2，零请求时双高制动。 */
    if (signed_percent > 0.0f) {
        *in1_percent = signed_percent;
        *in2_percent = 0.0f;
    } else if (signed_percent < 0.0f) {
        *in1_percent = 0.0f;
        *in2_percent = -signed_percent;
    } else {
        *in1_percent = 100.0f;
        *in2_percent = 100.0f;
    }
}

/* 两轮请求以模式与占空比表示。只保存请求，由 Motor_Update 更新硬件。 */
void Motor_SetCommand(MotorCommand command)
{
    status.command.left = SanitizeWheelCommand(command.left, &status.requested.left_percent);
    status.command.right = SanitizeWheelCommand(command.right, &status.requested.right_percent);
}

/* 两轮请求以有符号百分比表示。保留兼容接口，默认快衰减驱动模式。 */
void Motor_Set(float left_percent, float right_percent)
{
    Motor_SetCommand((MotorCommand){
        .left = {.duty_percent = left_percent, .mode = WHEEL_ACT_DRIVE_FAST_DECAY},
        .right = {.duty_percent = right_percent, .mode = WHEEL_ACT_DRIVE_FAST_DECAY},
    });
}

/* 普通停车只用 DRV8871 双高制动，保持 MCU_RUN。 */
void Motor_Brake(void)
{
    status.requested = (WheelDuty){0};
    status.command = (MotorCommand){
        .left = {.duty_percent = 100.0f, .mode = WHEEL_ACT_DYNAMIC_BRAKE},
        .right = {.duty_percent = 100.0f, .mode = WHEEL_ACT_DYNAMIC_BRAKE},
    };
    if (status.braking) {
        return;
    }

    WritePwm(100, 100, 100, 100);
    htim1.Instance->EGR = TIM_EGR_UG;
    last_motion_ms = HAL_GetTick();
    status.stopped = false;
    status.braking = true;
}

void Motor_TakeControl(void)
{
    if (!status.encoder_ok || status.run_request) {
        return;
    }

    /* 启动沿通过检查后才放行；先保持双高，再等待刹车板的放行信号稳定。 */
    Motor_Brake();
    control_since_ms = HAL_GetTick();
    SetRunRequest(true);
}

/* 普通停车后不切换 MCU_RUN，也无需再次等待刹车板切换。 */
void Motor_Enable(void)
{
    if (status.run_request && status.encoder_ok && status.braking) {
        left_progress_ms = right_progress_ms = HAL_GetTick();
        status.stopped = false;
        status.braking = false;
    }
}

/* 只用于故障。四路制动值已装载或刚由更新事件装载，才撤销 MCU_RUN。 */
void Motor_Disable(void)
{
    Motor_Brake();
    SetRunRequest(false);
}

int32_t Motor_Delta16(uint16_t current, uint16_t previous)
{
    uint16_t difference = (uint16_t)(current - previous);
    /* CNT 是 16 位。把模 65536 的增量还原为 [-32768, 32767]。 */
    if (difference >= 32768u) {
        return (int32_t)difference - 65536;
    }
    return (int32_t)difference;
}

/* x 向前、y 向左，航向逆时针为正。用转动中点积分本轮左右轮位移（mm）。 */
void Motor_Integrate(CarPose *pose, float left_mm, float right_mm, float track_mm)
{
    float turn_rad = (right_mm - left_mm) / track_mm;
    float advance_mm = (left_mm + right_mm) * 0.5f;
    /* 用这段转角的中点航向投影位移，保留原来的中点积分近似。 */
    pose->x_mm += advance_mm * cosf(pose->heading_rad + turn_rad * 0.5f);
    pose->y_mm += advance_mm * sinf(pose->heading_rad + turn_rad * 0.5f);
    pose->heading_rad = remainderf(pose->heading_rad + turn_rad, 2 * CAR_PI);
}

static void SampleEncoder(uint32_t now_ms, bool driving)
{
    uint32_t elapsed_ms = now_ms - last_sample_ms;
    if (elapsed_ms < ENCODER_PERIOD_MS) {
        return;
    }
    uint16_t left = (uint16_t)__HAL_TIM_GET_COUNTER(&htim3);
    uint16_t right = (uint16_t)__HAL_TIM_GET_COUNTER(&htim4);
    int32_t left_delta_counts = Motor_Delta16(left, left_previous) * CAR_LEFT_ENCODER_SIGN;
    int32_t right_delta_counts = Motor_Delta16(right, right_previous) * CAR_RIGHT_ENCODER_SIGN;
    left_previous = left;
    right_previous = right;
    last_sample_ms = now_ms;
    if (left_delta_counts > ENCODER_MAX_STEP_COUNTS || left_delta_counts < -ENCODER_MAX_STEP_COUNTS ||
        right_delta_counts > ENCODER_MAX_STEP_COUNTS || right_delta_counts < -ENCODER_MAX_STEP_COUNTS) {
        status.encoder_ok = false;
    }
    if (left_delta_counts != 0 || !driving || fabsf(status.requested.left_percent) < CAR_ENCODER_CHECK_DUTY) {
        left_progress_ms = now_ms;
    }
    if (right_delta_counts != 0 || !driving || fabsf(status.requested.right_percent) < CAR_ENCODER_CHECK_DUTY) {
        right_progress_ms = now_ms;
    }
    if (now_ms - left_progress_ms >= ENCODER_PROGRESS_TIMEOUT_MS ||
        now_ms - right_progress_ms >= ENCODER_PROGRESS_TIMEOUT_MS) {
        status.encoder_ok = false;
    }
    const float mm_per_count = CAR_PI * CAR_WHEEL_DIAMETER_MM / settings->counts_per_revolution;
    float left_mm = (float)left_delta_counts * mm_per_count;
    float right_mm = (float)right_delta_counts * mm_per_count;
    if (status.encoder_ok) {
        status.left_counts += left_delta_counts;
        status.right_counts += right_delta_counts;
        status.left_mm_s = left_mm * 1000.0f / (float)elapsed_ms;
        status.right_mm_s = right_mm * 1000.0f / (float)elapsed_ms;
        status.speed_sample_ms = now_ms;
        status.travel_mm += (fabsf(left_mm) + fabsf(right_mm)) * 0.5f;
        Motor_Integrate(&status.pose, left_mm, right_mm, settings->track_mm);
    }
    if (status.braking && status.stopped) {
        /* 停稳制动并撤销 MCU_RUN 点亮 LED1 时，忽略 <6 脉冲(~0.9 mm)的齿轮回差/蜂鸣器微振，
         * 防止打靶期间误触发 CAR_REASON_INTERLOCK；真实滑动 >=1 mm 仍立即打破 stopped。 */
        int64_t dl = status.left_counts - settled_left_counts;
        int64_t dr = status.right_counts - settled_right_counts;
        if (dl >= 6 || dl <= -6 || dr >= 6 || dr <= -6) {
            last_motion_ms = now_ms;
            status.stopped = false;
        } else if (!status.encoder_ok) {
            status.stopped = false;
        }
    } else {
        if (left_delta_counts != 0 || right_delta_counts != 0) {
            last_motion_ms = now_ms;
        }
        bool now_stopped = status.encoder_ok && now_ms - last_motion_ms >= ENCODER_SETTLED_MS;
        if (now_stopped) {
            settled_left_counts = status.left_counts;
            settled_right_counts = status.right_counts;
        }
        status.stopped = now_stopped;
    }
}

/* 主循环调用。不可由多个调用者同时写 PWM 或请求运行。 */
void Motor_Update(void)
{
    const uint32_t now_ms = HAL_GetTick();
    bool driving = status.run_request && !status.braking &&
                   now_ms - control_since_ms >= MOTOR_CONTROL_SETTLE_MS;
    SampleEncoder(now_ms, driving);
    if (!status.encoder_ok && status.run_request) {
        Motor_Disable();
        return;
    }
    if (driving) {
        float left_in1_percent, left_in2_percent;
        float right_in1_percent, right_in2_percent;

        ComputeWheelPwm(status.command.left, CAR_LEFT_MOTOR_SIGN, &left_in1_percent, &left_in2_percent);
        ComputeWheelPwm(status.command.right, CAR_RIGHT_MOTOR_SIGN, &right_in1_percent, &right_in2_percent);
        WritePwm(left_in1_percent, left_in2_percent, right_in1_percent, right_in2_percent);
    }
}

bool Motor_IsStopped(void)
{
    return status.braking && status.encoder_ok && status.stopped;
}

const MotorStatus *Motor_Read(void)
{
    return &status;
}
