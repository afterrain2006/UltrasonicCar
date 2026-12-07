/*
 * 触发 HC-SR04、接收 TIM2 捕获边沿、维护帧状态。不在这里判断能否行驶。
 * app 每次循环推进，目标探测按帧取样。用 SWD 观察 pulse_us、sequence 和坏帧计数。
 */
#include "ultrasonic.h"
#include "main.h"
#include "tim.h"

typedef enum { CAP_IDLE, CAP_WAIT_RISE, CAP_WAIT_FALL, CAP_DONE, CAP_BAD } CapturePhase;

static volatile CapturePhase capture;
static volatile uint32_t rise_capture_us, fall_capture_us;
static RangeReading latest = {.state = RANGE_WAITING};
static uint32_t last_trigger_ms, trigger_counter_us;
static int16_t active_angle_deg;
static unsigned bad_frames, clean_frames;
static bool active, ready, sensor_fault;
static volatile UltrasonicDiag ultrasonic_diag;

bool Ultrasonic_Init(void)
{
    ultrasonic_diag = (UltrasonicDiag){0};
    ready = HAL_TIM_IC_Start_IT(&htim2, TIM_CHANNEL_1) == HAL_OK &&
            HAL_TIM_IC_Start_IT(&htim2, TIM_CHANNEL_2) == HAL_OK;
    if (!ready) {
        latest.state = RANGE_FAULT;
    }
    return ready;
}

/* 仅保存捕获计数和顺序。两寄存器都来自 PA0，同一计数器自然处理回绕。 */
void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *timer)
{
    if (timer->Instance != TIM2 || capture == CAP_IDLE) {
        return;
    }
    if ((timer->Instance->SR & (TIM_FLAG_CC1OF | TIM_FLAG_CC2OF)) != 0u) {
        __HAL_TIM_CLEAR_FLAG(timer, TIM_FLAG_CC1OF | TIM_FLAG_CC2OF);
        capture = CAP_BAD;
    } else if (timer->Channel == HAL_TIM_ACTIVE_CHANNEL_1 && capture == CAP_WAIT_RISE) {
        rise_capture_us = HAL_TIM_ReadCapturedValue(timer, TIM_CHANNEL_1);
        capture = CAP_WAIT_FALL;
    } else if (timer->Channel == HAL_TIM_ACTIVE_CHANNEL_2 && capture == CAP_WAIT_FALL) {
        fall_capture_us = HAL_TIM_ReadCapturedValue(timer, TIM_CHANNEL_2);
        capture = CAP_DONE;
    } else {
        capture = CAP_BAD;
    }
}

/* 输入为 1 MHz 定时器捕获值。距离为 20 ℃近似值，单位 mm。 */
RangeReading Ultrasonic_Decode(uint32_t rise_us, uint32_t fall_us)
{
    const uint32_t width_us = fall_us - rise_us;
    RangeReading reading = {.pulse_us=width_us, .state=RANGE_BAD_PULSE};
    if (width_us >= RANGE_MIN_ECHO_US && width_us <= RANGE_MAX_VALID_ECHO_US) {
        reading.state = RANGE_VALID;
        /* 343 m/s = 0.343 mm/us，回波走往返距离，因此再除以 2。 */
        reading.distance_mm = (uint16_t)((width_us * 343u + 1000u) / 2000u);
    } else if (width_us >= RANGE_NO_ECHO_MIN_US && width_us <= RANGE_NO_ECHO_MAX_US) {
        reading.state = RANGE_NO_ECHO;
    }
    return reading;
}

static void Publish(RangeReading result, uint32_t now_ms)
{
    if (result.state == RANGE_VALID) {
        ++ultrasonic_diag.valid_cnt;
    } else if (result.state == RANGE_NO_ECHO) {
        ++ultrasonic_diag.no_echo_cnt;
    }
    if (result.state == RANGE_VALID || result.state == RANGE_NO_ECHO) {
        bad_frames = 0;
        if (clean_frames < RANGE_CLEAN_FRAMES) {
            ++clean_frames;
        }
        if (clean_frames >= RANGE_CLEAN_FRAMES) {
            sensor_fault = false;
        }
    } else {
        clean_frames = 0;
        if (bad_frames < RANGE_BAD_FRAMES) {
            ++bad_frames;
        }
        if (bad_frames >= RANGE_BAD_FRAMES) {
            sensor_fault = true;
        }
    }
    if (sensor_fault) {
        result.state = RANGE_FAULT;
        result.distance_mm = 0;
    }
    result.trigger_ms = last_trigger_ms;
    result.updated_ms = now_ms;
    result.sequence = latest.sequence + 1u;
    result.angle_deg = active_angle_deg;
    latest = result;
    active = false;
}

static void StartFrame(uint32_t now_ms, int16_t angle_deg)
{
    last_trigger_ms = now_ms;
    active_angle_deg = angle_deg;
    if (HAL_GPIO_ReadPin(MCU_ECHO_GPIO_Port, MCU_ECHO_Pin) == GPIO_PIN_SET) {
        ++ultrasonic_diag.stuck_high_cnt;
        Publish((RangeReading){.state=RANGE_BAD_PULSE}, now_ms);
        return;
    }
    uint32_t irq_mask = __get_PRIMASK();
    __disable_irq();
    __HAL_TIM_CLEAR_FLAG(&htim2, TIM_FLAG_CC1 | TIM_FLAG_CC2 | TIM_FLAG_CC1OF | TIM_FLAG_CC2OF);
    capture = CAP_WAIT_RISE;
    trigger_counter_us = __HAL_TIM_GET_COUNTER(&htim2);
    HAL_GPIO_WritePin(MCU_TRIG_GPIO_Port, MCU_TRIG_Pin, GPIO_PIN_SET);
    __set_PRIMASK(irq_mask);

    /* 约 20 us，且保留中断。迭代上限确保计数器异常时也会关掉 TRIG。 */
    unsigned spins = 20000;
    while ((__HAL_TIM_GET_COUNTER(&htim2) - trigger_counter_us) < RANGE_TRIGGER_US && spins != 0u) {
        --spins;
    }
    HAL_GPIO_WritePin(MCU_TRIG_GPIO_Port, MCU_TRIG_Pin, GPIO_PIN_RESET);
    active = true;
    if (spins == 0u) {
        capture = CAP_IDLE;
        Publish((RangeReading){.state=RANGE_FAULT}, now_ms);
    }
}

void Ultrasonic_Update(uint32_t now_ms, int16_t angle_deg)
{
    if (!ready) {
        return;
    }
    if (active) {
        uint32_t irq_mask = __get_PRIMASK();
        __disable_irq();
        CapturePhase phase = capture;
        /* 快照与状态更新放在同一临界区，避免把两个时刻的捕获值拼成一帧。 */
        uint32_t rise_us = rise_capture_us;
        uint32_t fall_us = fall_capture_us;
        bool expired = now_ms - last_trigger_ms >= RANGE_FRAME_TIMEOUT_MS;
        if (phase == CAP_DONE || phase == CAP_BAD || expired) {
            capture = CAP_IDLE;
        }
        __set_PRIMASK(irq_mask);
        if (phase == CAP_DONE) {
            uint32_t rise_delay_us = rise_us - trigger_counter_us;
            if (rise_delay_us <= RANGE_FRAME_TIMEOUT_MS * 1000u) {
                RangeReading decoded = Ultrasonic_Decode(rise_us, fall_us);
                if (decoded.state == RANGE_BAD_PULSE) {
                    ++ultrasonic_diag.bad_width_cnt;
                    ultrasonic_diag.last_bad_pulse_us = decoded.pulse_us;
                }
                Publish(decoded, now_ms);
            } else {
                ++ultrasonic_diag.bad_width_cnt;
                ultrasonic_diag.last_bad_pulse_us = rise_delay_us;
                Publish((RangeReading){.state=RANGE_BAD_PULSE}, now_ms);
            }
        } else if (phase == CAP_BAD) {
            ++ultrasonic_diag.cap_bad_cnt;
            Publish((RangeReading){.state=RANGE_BAD_PULSE}, now_ms);
        } else if (expired) {
            ++ultrasonic_diag.timeout_cnt;
            Publish((RangeReading){.state=RANGE_TIMEOUT}, now_ms);
        }
    }
    if (!active && now_ms - last_trigger_ms >= RANGE_PERIOD_MS) {
        StartFrame(now_ms, angle_deg);
    }
}

RangeReading Ultrasonic_Read(uint32_t now_ms)
{
    RangeReading reading = latest;
    if (reading.sequence != 0u && now_ms - reading.updated_ms >= RANGE_STALE_MS) {
        reading.state = RANGE_STALE;
        reading.distance_mm = 0;
    }
    return reading;
}

const UltrasonicDiag *Ultrasonic_Diag(void)
{
    return (const UltrasonicDiag *)&ultrasonic_diag;
}
