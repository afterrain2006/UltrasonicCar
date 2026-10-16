#include "ultrasonic.h"
#include "tim.h"
#include "main.h"
static volatile uint32_t rise_time = 0;
static volatile uint32_t pulse_width = 0;
static volatile uint8_t waiting_fall = 0;
static volatile uint8_t measurement_ready = 0;
static uint32_t trigger_time = 0;
static volatile uint8_t measuring = 0;
static volatile uint8_t measurement_valid = 0;
void Ultrasonic_Init(void)
{
    if (HAL_TIM_IC_Start_IT(&htim2, TIM_CHANNEL_2) != HAL_OK)
    {
        Error_Handler();
    }
    trigger_time = HAL_GetTick() - 60U;
}
void Ultrasonic_Trigger(void)
{
    if (measuring || measurement_ready)
    {
        return;
    }

    if ((uint32_t)(HAL_GetTick() - trigger_time) < 60U)
    {
        return;
    }
    waiting_fall = 0;
    measurement_valid = 0;

    __HAL_TIM_SET_CAPTUREPOLARITY(
        &htim2,
        TIM_CHANNEL_2,
        TIM_INPUTCHANNELPOLARITY_RISING
    );

    __HAL_TIM_CLEAR_FLAG(&htim2, TIM_FLAG_CC2);

    trigger_time = HAL_GetTick();
    measuring = 1;
    // 1. TRIG 输出低电平
    HAL_GPIO_WritePin(TRIG_GPIO_Port, TRIG_Pin, GPIO_PIN_RESET);
    // 2. 等待至少 2μs
    uint32_t start = __HAL_TIM_GET_COUNTER(&htim2);
    while ((__HAL_TIM_GET_COUNTER(&htim2) - start) < 2)
    {
        // 等待至少 2μs
    }
    // 3. TRIG 输出高电平
    HAL_GPIO_WritePin(TRIG_GPIO_Port, TRIG_Pin, GPIO_PIN_SET);

    // 4. 使用 TIM2 计数器等待至少 10μs
    start = __HAL_TIM_GET_COUNTER(&htim2);
    while ((__HAL_TIM_GET_COUNTER(&htim2) - start) < 10)
    {
        // 等待至少 10μs
    }

    // 5. TRIG 恢复低电平
    HAL_GPIO_WritePin(TRIG_GPIO_Port, TRIG_Pin, GPIO_PIN_RESET);
}
void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance != TIM2)
        return;

    if (htim->Channel != HAL_TIM_ACTIVE_CHANNEL_2)
        return;
    if (measuring == 0)
    {
        return;
    }
    uint32_t capture = HAL_TIM_ReadCapturedValue(
        htim,
        TIM_CHANNEL_2
    );

    if (waiting_fall == 0)
    {
        // TODO: 保存上升沿时间
        rise_time = capture;
        // TODO: 标记下一次等待下降沿
        waiting_fall = 1;
        // TODO: 切换为下降沿捕获
        __HAL_TIM_SET_CAPTUREPOLARITY(htim, TIM_CHANNEL_2, TIM_INPUTCHANNELPOLARITY_FALLING);
    }
    else
    {
        // TODO: 计算脉冲宽度
        pulse_width = capture - rise_time;
        measuring = 0;
        measurement_valid = 1;
        // TODO: 标记测量完成
        measurement_ready = 1;
        // TODO: 重新切换为上升沿捕获
        __HAL_TIM_SET_CAPTUREPOLARITY(htim, TIM_CHANNEL_2, TIM_INPUTCHANNELPOLARITY_RISING);
        waiting_fall = 0;
    }
}
uint8_t Ultrasonic_IsReady(void)
{
    return measurement_ready;
}
float Ultrasonic_GetDistance(void)
{
    if (measurement_ready == 0)
    {
        return -1.0f;
    }

    // 读取本轮测量结果
    uint32_t width = pulse_width;
    uint8_t valid = measurement_valid;

    // 标记结果已经被读取
    measurement_ready = 0;
    measurement_valid = 0;

    // 本轮测距失败
    if (valid == 0)
    {
        return -1.0f;
    }

    // 测距成功，转换为厘米
    return width / 58.3f;
}
void Ultrasonic_Update(void)
{
    if (measuring &&
        (uint32_t)(HAL_GetTick() - trigger_time) >= 40U)
    {
        // 保存原来的中断屏蔽状态
        uint32_t primask = __get_PRIMASK();

        // 进入临界区
        __disable_irq();

        // 重新检查，防止刚才已被中断处理
        if (measuring &&
            (uint32_t)(HAL_GetTick() - trigger_time) >= 40U)
        {
            measuring = 0;
            waiting_fall = 0;

            __HAL_TIM_SET_CAPTUREPOLARITY(
                &htim2,
                TIM_CHANNEL_2,
                TIM_INPUTCHANNELPOLARITY_RISING
            );

            __HAL_TIM_CLEAR_FLAG(
                &htim2,
                TIM_FLAG_CC2 | TIM_FLAG_CC2OF
            );

            measurement_valid = 0;

            // 最后发布超时结果
            measurement_ready = 1;
        }

        // 恢复进入前的中断状态
        __set_PRIMASK(primask);
    }
}