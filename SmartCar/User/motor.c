/*
 * 管理 TIM1、运行请求、两路编码器和里程。应用层决定何时允许行驶。
 * app 调用执行接口，target/debug 读取状态。观察 run_request、stopped 和编码器增量。
 */
#include "motor.h"
#include "main.h"
#include "tim.h"
#include <math.h>

static const CarConfig *settings;
static uint32_t left_progress_ms, right_progress_ms;

#define PWM_PERMITTED (SMARTCAR_MOTOR_INTERLOCK_VERIFIED || SMARTCAR_ENABLE_BENCH_MOTOR_TEST)
static MotorStatus status;
static uint16_t left_previous, right_previous;
static uint32_t last_sample_ms, last_motion_ms, transition_ms;
static enum { DISABLED, STARTING, ENABLED, BRAKING } phase;

static void WritePwm(float left1, float left2, float right1, float right2)
{
    if (!PWM_PERMITTED) {
        return;
    }
    htim1.Instance->CR1 |= TIM_CR1_UDIS;
    const float steps = (float)(__HAL_TIM_GET_AUTORELOAD(&htim1) + 1u) * 0.01f;
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, (uint32_t)(left1 * steps + 0.5f));
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, (uint32_t)(left2 * steps + 0.5f));
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, (uint32_t)(right1 * steps + 0.5f));
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, (uint32_t)(right2 * steps + 0.5f));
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
    const uint32_t channels[] = {TIM_CHANNEL_1, TIM_CHANNEL_2, TIM_CHANNEL_3, TIM_CHANNEL_4};
    for (unsigned i = 0; i < sizeof channels / sizeof channels[0]; ++i) {
        if (PWM_PERMITTED && HAL_TIM_PWM_Start(&htim1, channels[i]) != HAL_OK) {
            return false;
        }
    }
    if (HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL) != HAL_OK ||
        HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL) != HAL_OK) {
        return false;
    }
    left_previous = (uint16_t)__HAL_TIM_GET_COUNTER(&htim3);
    right_previous = (uint16_t)__HAL_TIM_GET_COUNTER(&htim4);
    last_sample_ms = last_motion_ms = HAL_GetTick();
    status.encoder_ok = true;
    return true;
}

/* 两轮请求以有符号百分比表示。只保存请求，由 Motor_Update 更新硬件。 */
void Motor_Set(float left_duty, float right_duty)
{
    status.requested.left_percent = isfinite(left_duty) ? Car_Clamp(left_duty, -100, 100) : 0;
    status.requested.right_percent = isfinite(right_duty) ? Car_Clamp(right_duty, -100, 100) : 0;
}

/* PWM 先置动态制动，等预装载生效后才撤销请求。重复调用不会延迟制动。 */
void Motor_Brake(void)
{
    Motor_Set(0, 0);
    if (phase == ENABLED || phase == STARTING) {
        WritePwm(100, 100, 100, 100);
        transition_ms = last_motion_ms = HAL_GetTick();
        status.stopped = false;
        phase = BRAKING;
    }
}

/* 先在动态制动电平下放行，再等待硬件传播，最后输出目标占空比。 */
void Motor_Enable(void)
{
    if (PWM_PERMITTED && phase == DISABLED && status.encoder_ok) {
        WritePwm(100, 100, 100, 100);
        SetRunRequest(true);
        transition_ms = left_progress_ms = right_progress_ms = HAL_GetTick();
        phase = STARTING;
    }
}

/* 立即撤销运行请求，用于联锁失效等条件。在正常路径中调用 Motor_Brake。 */
void Motor_Disable(void)
{
    Motor_Set(0, 0);
    WritePwm(100, 100, 100, 100);
    if (PWM_PERMITTED && htim1.Instance == TIM1) {
        htim1.Instance->EGR = TIM_EGR_UG;
    }
    SetRunRequest(false);
    phase = DISABLED;
}

int32_t Motor_Delta16(uint16_t current, uint16_t previous)
{
    uint16_t difference = (uint16_t)(current - previous);
    return difference < 32768u ? (int32_t)difference : (int32_t)difference - 65536;
}

/* x 向前、y 向左，航向逆时针为正。用转动中点积分本轮左右轮位移（mm）。 */
void Motor_Integrate(CarPose *pose, float left_mm, float right_mm, float track_mm)
{
    float turn = (right_mm - left_mm) / track_mm;
    float advance = (left_mm + right_mm) * 0.5f;
    pose->x_mm += advance * cosf(pose->heading_rad + turn * 0.5f);
    pose->y_mm += advance * sinf(pose->heading_rad + turn * 0.5f);
    pose->heading_rad = remainderf(pose->heading_rad + turn, 2 * CAR_PI);
}

static void SampleEncoder(uint32_t now)
{
    uint32_t elapsed = now - last_sample_ms;
    if (elapsed < ENCODER_PERIOD_MS) {
        return;
    }
    uint16_t left = (uint16_t)__HAL_TIM_GET_COUNTER(&htim3);
    uint16_t right = (uint16_t)__HAL_TIM_GET_COUNTER(&htim4);
    int32_t left_steps = Motor_Delta16(left, left_previous) * CAR_LEFT_ENCODER_SIGN;
    int32_t right_steps = Motor_Delta16(right, right_previous) * CAR_RIGHT_ENCODER_SIGN;
    left_previous = left;
    right_previous = right;
    last_sample_ms = now;
    if (left_steps > ENCODER_MAX_STEP_COUNTS || left_steps < -ENCODER_MAX_STEP_COUNTS ||
        right_steps > ENCODER_MAX_STEP_COUNTS || right_steps < -ENCODER_MAX_STEP_COUNTS) {
        status.encoder_ok = false;
    }
    if (left_steps != 0 || phase != ENABLED || fabsf(status.requested.left_percent) < CAR_ENCODER_CHECK_DUTY) {
        left_progress_ms = now;
    }
    if (right_steps != 0 || phase != ENABLED || fabsf(status.requested.right_percent) < CAR_ENCODER_CHECK_DUTY) {
        right_progress_ms = now;
    }
    if (Car_Due(now,left_progress_ms,ENCODER_PROGRESS_TIMEOUT_MS) ||
        Car_Due(now,right_progress_ms,ENCODER_PROGRESS_TIMEOUT_MS)) {
        status.encoder_ok = false;
    }
    if (left_steps != 0 || right_steps != 0) {
        last_motion_ms = now;
    }
    const float mm_per_count = CAR_PI * CAR_WHEEL_DIAMETER_MM / settings->counts_per_revolution;
    float left_mm = (float)left_steps * mm_per_count;
    float right_mm = (float)right_steps * mm_per_count;
    if (status.encoder_ok) {
        status.left_counts += left_steps;
        status.right_counts += right_steps;
        status.left_mm_s = left_mm * 1000.0f / (float)elapsed;
        status.right_mm_s = right_mm * 1000.0f / (float)elapsed;
        status.travel_mm += (fabsf(left_mm) + fabsf(right_mm)) * 0.5f;
        Motor_Integrate(&status.pose, left_mm, right_mm, settings->track_mm);
    }
    status.stopped = status.encoder_ok && Car_Due(now, last_motion_ms, ENCODER_SETTLED_MS);
}

/* 主循环调用。不可由多个调用者同时写 PWM 或请求运行。 */
void Motor_Update(void)
{
    const uint32_t now = HAL_GetTick();
    SampleEncoder(now);
    if (phase == BRAKING && Car_Due(now, transition_ms, BRAKE_PWM_SETTLE_MS)) {
        SetRunRequest(false);
        phase = DISABLED;
    }
    if (phase == STARTING && Car_Due(now, transition_ms, BRAKE_PWM_SETTLE_MS)) {
        phase = ENABLED;
    }
    if (phase == ENABLED) {
        float left = status.requested.left_percent * CAR_LEFT_MOTOR_SIGN;
        float right = status.requested.right_percent * CAR_RIGHT_MOTOR_SIGN;
        /* 每轮零请求使用制动，不让一侧在急转弯时无意滑行。 */
        WritePwm(left == 0 ? 100 : fmaxf(left, 0), left == 0 ? 100 : fmaxf(-left, 0),
                 right == 0 ? 100 : fmaxf(right, 0), right == 0 ? 100 : fmaxf(-right, 0));
    }
}

bool Motor_IsStopped(void)
{
    return phase == DISABLED && status.stopped;
}

const MotorStatus *Motor_Read(void)
{
    return &status;
}
