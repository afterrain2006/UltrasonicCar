#include "main.h"
#include "tim.h"
#include "ultrasonic.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>

TIM_TypeDef test_tim2;
TIM_HandleTypeDef htim2;
static uint32_t tick, primask, high_at, low_at, triggers, starts;
static uint32_t pclk1 = 170000000U, apb1_divider = RCC_HCLK_DIV1;
static void (*before_mask)(void);

uint32_t HAL_GetTick(void) { return tick; }
uint32_t HAL_RCC_GetPCLK1Freq(void) { return pclk1; }
void HAL_RCC_GetClockConfig(RCC_ClkInitTypeDef *clocks, uint32_t *latency)
{
    clocks->APB1CLKDivider = apb1_divider;
    *latency = 0U;
}
HAL_StatusTypeDef HAL_TIM_Base_Init(TIM_HandleTypeDef *htim)
{
    assert(pclk1 * (apb1_divider == RCC_HCLK_DIV1 ? 1U : 2U) /
           (htim->Init.Prescaler + 1U) == 1000000U);
    htim->Instance->CNT = 0U;
    return HAL_OK;
}
uint32_t __get_PRIMASK(void) { return primask; }
void __set_PRIMASK(uint32_t value) { primask = value; }
void __disable_irq(void)
{
    if (before_mask != NULL)
    {
        void (*hook)(void) = before_mask;
        before_mask = NULL;
        hook();
    }
    primask = 1U;
}
void Error_Handler(void) { abort(); }

uint32_t Test_GetCounter(TIM_HandleTypeDef *htim)
{
    assert(htim->Instance->CR1 & 1U);
    return htim->Instance->CNT++;
}

HAL_StatusTypeDef HAL_TIM_IC_Start(TIM_HandleTypeDef *htim, uint32_t channel)
{
    assert(channel == TIM_CHANNEL_1 || channel == TIM_CHANNEL_2);
    htim->Instance->CCER |= channel == TIM_CHANNEL_1 ? TIM_CCER_CC1E : TIM_CCER_CC2E;
    htim->Instance->CR1 |= 1U;
    ++starts;
    return HAL_OK;
}

uint32_t HAL_TIM_ReadCapturedValue(TIM_HandleTypeDef *htim, uint32_t channel)
{
    if (channel == TIM_CHANNEL_2)
    {
        htim->Instance->SR &= ~TIM_FLAG_CC2;
        return htim->Instance->CCR2;
    }
    assert(channel == TIM_CHANNEL_1);
    htim->Instance->SR &= ~TIM_FLAG_CC1;
    return htim->Instance->CCR1;
}

void HAL_GPIO_WritePin(void *port, uint16_t pin, GPIO_PinState state)
{
    (void)port;
    assert(pin == TRIG_Pin);
    if (state == GPIO_PIN_SET)
    {
        high_at = test_tim2.CNT;
        ++triggers;
    }
    else
    {
        low_at = test_tim2.CNT;
    }
}

static void init_at(uint32_t time)
{
    test_tim2 = (TIM_TypeDef){0};
    htim2 = (TIM_HandleTypeDef){.Instance = TIM2};
    tick = time;
    primask = triggers = starts = 0U;
    before_mask = NULL;
    Ultrasonic_Init();
    assert(starts == 2U);
    assert(test_tim2.CCER == 0U && test_tim2.DIER == 0U);
    assert(!Ultrasonic_IsReady());
}

static void rise(uint32_t time)
{
    if (!(test_tim2.CCER & TIM_CCER_CC2E)) return;
    if (test_tim2.SR & TIM_FLAG_CC2) test_tim2.SR |= TIM_FLAG_CC2OF;
    test_tim2.CCR2 = time;
    test_tim2.SR |= TIM_FLAG_CC2;
}

static void fall(uint32_t time)
{
    if (!(test_tim2.CCER & TIM_CCER_CC1E)) return;
    if (test_tim2.SR & TIM_FLAG_CC1) test_tim2.SR |= TIM_FLAG_CC1OF;
    test_tim2.CCR1 = time;
    test_tim2.SR |= TIM_FLAG_CC1;
}

static void service_irq(void)
{
    /* Match HAL: CC1 is processed first and its flag is cleared before callback. */
    if ((test_tim2.SR & TIM_FLAG_CC1) && (test_tim2.DIER & TIM_IT_CC1))
    {
        test_tim2.SR &= ~TIM_FLAG_CC1;
        htim2.Channel = HAL_TIM_ACTIVE_CHANNEL_1;
        HAL_TIM_IC_CaptureCallback(&htim2);
        htim2.Channel = 0U;
    }
}

static void echo(uint32_t start, uint32_t width)
{
    rise(start);
    fall(start + width);
    service_irq();
}

static void expect_distance(float expected)
{
    assert(Ultrasonic_IsReady());
    float actual = Ultrasonic_GetDistance();
    assert(actual > expected - 0.01f && actual < expected + 0.01f);
    assert(!Ultrasonic_IsReady());
    assert(Ultrasonic_GetDistance() == -1.0f);
    assert(test_tim2.CCER == 0U && test_tim2.DIER == 0U);
}

static void complete_before_mask(void) { echo(1000U, 1166U); }

int main(void)
{
    init_at(0U);
    assert(htim2.Init.Prescaler == 169U);
    pclk1 = 85000000U;
    apb1_divider = 2U;
    init_at(0U);
    assert(htim2.Init.Prescaler == 169U);
    pclk1 = 16000000U;
    apb1_divider = RCC_HCLK_DIV1;
    init_at(0U);
    assert(htim2.Init.Prescaler == 15U);
    pclk1 = 170000000U;
    puts("PASS: derive 1 MHz time base at 16/170 MHz and doubled APB timer clock");

    init_at(0U);
    assert(Ultrasonic_GetDistance() == -1.0f);
    Ultrasonic_Trigger();
    assert(triggers == 1U && low_at - high_at >= 10U);
    assert(test_tim2.DIER == TIM_IT_CC1); /* Rising capture is hardware-only. */
    echo(1000U, 1166U);
    tick = 40U;
    Ultrasonic_Update(); /* A complete result must survive a later timeout check. */
    expect_distance(20.0f);
    puts("PASS: dual capture with both flags pending, conversion, result consumption");

    init_at(0U);
    Ultrasonic_Trigger();
    tick = 60U;
    Ultrasonic_Trigger();
    assert(triggers == 1U); /* Do not trigger while busy. */
    echo(1000U, 2915U);
    Ultrasonic_Trigger();
    assert(triggers == 1U); /* Do not overwrite an unread result. */
    expect_distance(50.0f);
    Ultrasonic_Trigger();
    assert(triggers == 2U);
    puts("PASS: busy and unread-result guards");

    init_at(0U);
    Ultrasonic_Trigger();
    echo(1000U, 1166U);
    expect_distance(20.0f);
    tick = 59U;
    Ultrasonic_Trigger();
    assert(triggers == 1U);
    tick = 60U;
    test_tim2.SR = TIM_FLAG_CC1 | TIM_FLAG_CC2 | TIM_FLAG_CC1OF | TIM_FLAG_CC2OF;
    Ultrasonic_Trigger();
    assert(triggers == 2U && test_tim2.SR == 0U);
    echo(2000U, 583U);
    expect_distance(10.0f);
    puts("PASS: trigger spacing and stale-flag cleanup before retrigger");

    init_at(0U);
    Ultrasonic_Trigger();
    tick = 39U;
    Ultrasonic_Update();
    assert(!Ultrasonic_IsReady());
    tick = 40U;
    Ultrasonic_Update();
    expect_distance(-1.0f);
    echo(1000U, 1166U); /* Captures are disabled after timeout. */
    assert(!Ultrasonic_IsReady());
    puts("PASS: no-echo timeout and late-edge isolation");

    init_at(0U);
    Ultrasonic_Trigger();
    rise(1000U);
    tick = 40U;
    Ultrasonic_Update();
    expect_distance(-1.0f);
    puts("PASS: rising edge without a falling edge times out");

    init_at(0U);
    Ultrasonic_Trigger();
    fall(500U);
    service_irq();
    assert(!Ultrasonic_IsReady());
    echo(1000U, 1166U);
    expect_distance(20.0f);
    puts("PASS: stray falling edge does not consume a measurement");

    init_at(0U);
    Ultrasonic_Trigger();
    echo(UINT32_MAX - 500U, 1166U);
    expect_distance(20.0f);
    puts("PASS: 32-bit capture-counter wraparound");

    const uint32_t invalid_widths[] = {0U, 99U, 25001U, 38000U};
    for (unsigned i = 0; i < sizeof(invalid_widths) / sizeof(invalid_widths[0]); ++i)
    {
        init_at(0U);
        Ultrasonic_Trigger();
        echo(1000U, invalid_widths[i]);
        expect_distance(-1.0f);
    }
    puts("PASS: glitches and out-of-range echo pulses are rejected");

    init_at(0U);
    Ultrasonic_Trigger();
    rise(1000U);
    rise(2000U);
    fall(3166U);
    service_irq();
    expect_distance(-1.0f);
    init_at(0U);
    Ultrasonic_Trigger();
    rise(1000U);
    fall(2166U);
    fall(2200U);
    service_irq();
    expect_distance(-1.0f);
    puts("PASS: rising and falling overcapture are rejected");

    init_at(UINT32_MAX - 20U);
    Ultrasonic_Trigger();
    tick = 19U; /* 40 ms elapsed across HAL tick wraparound. */
    Ultrasonic_Update();
    expect_distance(-1.0f);
    tick = 39U;
    Ultrasonic_Trigger();
    assert(triggers == 2U);
    puts("PASS: HAL tick wraparound for timeout and trigger spacing");

    init_at(0U);
    Ultrasonic_Trigger();
    tick = 40U;
    before_mask = complete_before_mask;
    Ultrasonic_Update();
    expect_distance(20.0f);
    puts("PASS: capture finishing immediately before timeout critical section");

    init_at(0U);
    Ultrasonic_Trigger();
    echo(1000U, 1166U);
    primask = 1U;
    expect_distance(20.0f);
    assert(primask == 1U);
    assert(Ultrasonic_GetDistance() == -1.0f && primask == 1U);
    puts("PASS: preserve caller interrupt-mask state");

    return 0;
}
