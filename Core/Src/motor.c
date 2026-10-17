#include "motor.h"
#include "tim.h"
#include "main.h"
void Motor_Init(void)
{
    // TODO:
    // 1. 确保四个通道的 CCR 初始值为 0
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, 0);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, 0);
    // 2. 启动 TIM1 的四路 PWM
    if (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1) != HAL_OK)
        Error_Handler();

    if (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2) != HAL_OK)
        Error_Handler();

    if (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3) != HAL_OK)
        Error_Handler();

    if (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4) != HAL_OK)
        Error_Handler();
    // 3. 检查 HAL 启动函数的返回值
}
void Motor_SetSpeed(int16_t left, int16_t right)
{
    // 1. 对 left、right 限幅
    if (left > 100)
        left = 100;

    if (left < -100)
        left = -100;
    if (right > 100)
        right = 100;
    if (right < -100)
        right = -100;

    // 左轮安装方向与右轮相反。
    left = -left;

    // 2. 按 TIM1 实际周期计算占空比，避免修改时钟/ARR 后比例失效
    uint32_t pwm_period = __HAL_TIM_GET_AUTORELOAD(&htim1) + 1U;
    int16_t left_abs = (left >= 0) ? left : -left;
    uint32_t left_ccr = (uint32_t)left_abs * pwm_period / 100U;
    int16_t right_abs = (right >= 0) ? right : -right;
    uint32_t right_ccr = (uint32_t)right_abs * pwm_period / 100U;
    // 3. 根据 left 的正负控制 CH1、CH2
    if (left > 0)
    {
    
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);

    
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, left_ccr);
    }
    else if (left < 0)
    {
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, left_ccr);

    
        
    }
    else
    {
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);

    
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0);
    }
    // 4. 根据 right 的正负控制 CH3、CH4
    if (right > 0)
    {
    
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, 0);

    
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, right_ccr);
    }
    else if (right < 0)
    {
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, 0);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, right_ccr);

    
        
    }
    else
    {
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, 0);

    
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, 0);
    }
}
void Motor_Stop(void)
{
    Motor_SetSpeed(0, 0);
}
