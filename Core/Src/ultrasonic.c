#include "ultrasonic.h"
#include "tim.h"
#include "main.h"

/* TIM2 runs continuously at 1 MHz (one count per microsecond). */
#define ULTRASONIC_COUNTER_HZ          1000000U
#define ULTRASONIC_TRIGGER_INTERVAL_MS 60U
#define ULTRASONIC_TIMEOUT_MS          40U
#define ULTRASONIC_MIN_PULSE_US        100U
#define ULTRASONIC_MAX_PULSE_US        25000U
#define ULTRASONIC_US_PER_CM           58.3f
#define ULTRASONIC_CAPTURE_FLAGS \
    (TIM_FLAG_CC1 | TIM_FLAG_CC2 | TIM_FLAG_CC1OF | TIM_FLAG_CC2OF)

typedef enum
{
    MEASUREMENT_IDLE,
    MEASUREMENT_WAITING,
    MEASUREMENT_READY
} MeasurementState;

static volatile MeasurementState measurement_state = MEASUREMENT_IDLE;
static volatile uint32_t pulse_width = 0;
static volatile uint8_t measurement_valid = 0;
static uint32_t trigger_time = 0;

static void Ultrasonic_PauseCapture(void)
{
    __HAL_TIM_DISABLE_IT(&htim2, TIM_IT_CC1 | TIM_IT_CC2);
    /* Gate the captures, keeping TIM2 running for the TRIG delays. */
    CLEAR_BIT(htim2.Instance->CCER, TIM_CCER_CC1E | TIM_CCER_CC2E);
}

static void Ultrasonic_ArmCapture(void)
{
    __HAL_TIM_CLEAR_FLAG(&htim2, ULTRASONIC_CAPTURE_FLAGS);
    SET_BIT(htim2.Instance->CCER, TIM_CCER_CC1E | TIM_CCER_CC2E);
    /* CCR2 retains the rising edge. Only the falling edge needs an IRQ. */
    __HAL_TIM_ENABLE_IT(&htim2, TIM_IT_CC1);
}

static void Ultrasonic_Finish(uint32_t width, uint8_t valid)
{
    Ultrasonic_PauseCapture();
    __HAL_TIM_CLEAR_FLAG(&htim2, ULTRASONIC_CAPTURE_FLAGS);
    pulse_width = width;
    measurement_valid = valid;
    /* Publish last; the foreground must never read a partial result. */
    measurement_state = MEASUREMENT_READY;
}

static void Ultrasonic_DelayUs(uint32_t duration)
{
    uint32_t start = __HAL_TIM_GET_COUNTER(&htim2);
    while ((uint32_t)(__HAL_TIM_GET_COUNTER(&htim2) - start) < duration)
    {
    }
}

void Ultrasonic_Init(void)
{
    RCC_ClkInitTypeDef clocks = {0};
    uint32_t flash_latency;
    HAL_RCC_GetClockConfig(&clocks, &flash_latency);
    uint32_t timer_clock = HAL_RCC_GetPCLK1Freq();
    if (clocks.APB1CLKDivider != RCC_HCLK_DIV1)
    {
        timer_clock *= 2U;
    }

    /* Own the time base here so CubeMX regeneration cannot change its units. */
    if (timer_clock < ULTRASONIC_COUNTER_HZ ||
        timer_clock % ULTRASONIC_COUNTER_HZ != 0U ||
        timer_clock / ULTRASONIC_COUNTER_HZ > 65536U)
    {
        Error_Handler();
    }
    htim2.Init.Prescaler = timer_clock / ULTRASONIC_COUNTER_HZ - 1U;
    if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
    {
        Error_Handler();
    }

    /* CH2: TI2 direct/rising. CH1: TI2 indirect/falling. */
    if (HAL_TIM_IC_Start(&htim2, TIM_CHANNEL_2) != HAL_OK ||
        HAL_TIM_IC_Start(&htim2, TIM_CHANNEL_1) != HAL_OK)
    {
        Error_Handler();
    }

    Ultrasonic_PauseCapture();
    __HAL_TIM_CLEAR_FLAG(&htim2, ULTRASONIC_CAPTURE_FLAGS);
    HAL_GPIO_WritePin(TRIG_GPIO_Port, TRIG_Pin, GPIO_PIN_RESET);
    pulse_width = 0;
    measurement_valid = 0;
    measurement_state = MEASUREMENT_IDLE;
    trigger_time = HAL_GetTick() - ULTRASONIC_TRIGGER_INTERVAL_MS;
}

void Ultrasonic_Trigger(void)
{
    uint32_t now = HAL_GetTick();
    if (measurement_state != MEASUREMENT_IDLE ||
        (uint32_t)(now - trigger_time) < ULTRASONIC_TRIGGER_INTERVAL_MS)
    {
        return;
    }

    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    Ultrasonic_PauseCapture();
    pulse_width = 0;
    measurement_valid = 0;
    trigger_time = now;
    measurement_state = MEASUREMENT_WAITING;
    Ultrasonic_ArmCapture();
    __set_PRIMASK(primask);

    HAL_GPIO_WritePin(TRIG_GPIO_Port, TRIG_Pin, GPIO_PIN_RESET);
    Ultrasonic_DelayUs(2U);
    HAL_GPIO_WritePin(TRIG_GPIO_Port, TRIG_Pin, GPIO_PIN_SET);
    Ultrasonic_DelayUs(10U);
    HAL_GPIO_WritePin(TRIG_GPIO_Port, TRIG_Pin, GPIO_PIN_RESET);
}

void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance != TIM2 ||
        htim->Channel != HAL_TIM_ACTIVE_CHANNEL_1 ||
        measurement_state != MEASUREMENT_WAITING)
    {
        return;
    }

    /* Freeze both CCRs before checking for lost/overwritten edges. */
    Ultrasonic_PauseCapture();
    uint32_t flags = htim->Instance->SR;
    if ((flags & (TIM_FLAG_CC1OF | TIM_FLAG_CC2OF)) != 0U)
    {
        Ultrasonic_Finish(0U, 0U);
        return;
    }

    if ((flags & TIM_FLAG_CC2) == 0U)
    {
        /* A stray falling edge is not a complete echo; keep waiting. */
        Ultrasonic_ArmCapture();
        return;
    }

    uint32_t rise = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_2);
    uint32_t fall = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_1);
    /* Unsigned subtraction also handles the 32-bit counter wrapping. */
    uint32_t width = fall - rise;
    uint8_t valid = (width >= ULTRASONIC_MIN_PULSE_US &&
                     width <= ULTRASONIC_MAX_PULSE_US);
    Ultrasonic_Finish(width, valid);
}

uint8_t Ultrasonic_IsReady(void)
{
    return measurement_state == MEASUREMENT_READY;
}

float Ultrasonic_GetDistance(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (measurement_state != MEASUREMENT_READY)
    {
        __set_PRIMASK(primask);
        return -1.0f;
    }

    uint32_t width = pulse_width;
    uint8_t valid = measurement_valid;
    measurement_valid = 0;
    measurement_state = MEASUREMENT_IDLE;
    __set_PRIMASK(primask);

    return valid ? width / ULTRASONIC_US_PER_CM : -1.0f;
}

void Ultrasonic_Update(void)
{
    if (measurement_state != MEASUREMENT_WAITING ||
        (uint32_t)(HAL_GetTick() - trigger_time) < ULTRASONIC_TIMEOUT_MS)
    {
        return;
    }

    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    /* A capture IRQ may have completed between the first check and masking. */
    if (measurement_state == MEASUREMENT_WAITING &&
        (uint32_t)(HAL_GetTick() - trigger_time) >= ULTRASONIC_TIMEOUT_MS)
    {
        Ultrasonic_Finish(0U, 0U);
    }
    __set_PRIMASK(primask);
}
