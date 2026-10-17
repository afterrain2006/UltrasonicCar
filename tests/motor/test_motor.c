#include "main.h"
#include "tim.h"
#include "motor.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>

static TIM_TypeDef timer;
TIM_HandleTypeDef htim1 = {.Instance = &timer};

void Error_Handler(void) { abort(); }
HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *htim, uint32_t channel)
{
    assert(channel <= TIM_CHANNEL_4 && channel % 4U == 0U);
    assert(htim->Instance->CCR[channel / 4U] == 0U);
    htim->Instance->started |= 1U << (channel / 4U);
    return HAL_OK;
}

static void expect(uint32_t c1, uint32_t c2, uint32_t c3, uint32_t c4)
{
    assert(timer.CCR[0] == c1 && timer.CCR[1] == c2);
    assert(timer.CCR[2] == c3 && timer.CCR[3] == c4);
}

int main(void)
{
    const uint32_t periods[] = {1000U, 1600U, 17000U};
    for (unsigned i = 0; i < sizeof(periods) / sizeof(periods[0]); ++i)
    {
        uint32_t period = periods[i];
        timer = (TIM_TypeDef){.ARR = period - 1U, .CCR = {10U, 20U, 30U, 40U}};
        Motor_Init();
        expect(0U, 0U, 0U, 0U);
        assert(timer.started == 15U);

        Motor_SetSpeed(50, 50);
        expect(0U, period / 2U, 0U, period / 2U);
        Motor_SetSpeed(-50, -50);
        expect(period / 2U, 0U, period / 2U, 0U);
        Motor_SetSpeed(50, -50);
        expect(0U, period / 2U, period / 2U, 0U);
        Motor_SetSpeed(75, 75);
        expect(0U, period * 3U / 4U, 0U, period * 3U / 4U);
        Motor_SetSpeed(-75, -75);
        expect(period * 3U / 4U, 0U, period * 3U / 4U, 0U);
        Motor_SetSpeed(75, -75);
        expect(0U, period * 3U / 4U, period * 3U / 4U, 0U);
        Motor_SetSpeed(25, -25);
        expect(0U, period / 4U, period / 4U, 0U);
        Motor_SetSpeed(-100, 100);
        expect(period, 0U, 0U, period);
        Motor_SetSpeed(1, 0);
        expect(0U, period / 100U, 0U, 0U);
        Motor_SetSpeed(INT16_MAX, INT16_MIN);
        expect(0U, period, period, 0U);
        Motor_Stop();
        expect(0U, 0U, 0U, 0U);
        printf("PASS: ARR=%lu, init, duty, directions, clamping and stop\n",
               (unsigned long)timer.ARR);
    }
    return 0;
}
