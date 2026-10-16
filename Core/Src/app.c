#include "app.h"
#include "motor.h"
#include "ultrasonic.h"
#include "oled.h"
#include "main.h"
static CarState current_state = CAR_SEARCH;
static uint32_t last_oled_tick = 0;
static float current_distance = -1.0f;
static const char *App_StateToString(CarState state);
void App_Init(void)
{
    Motor_Init();

    Ultrasonic_Init();

    /*if (OLED_Init() != HAL_OK)
    {
        Error_Handler();
    }*/

    Motor_Stop();
}
static void App_Control(float distance)
{
    // 根据距离决定小车运动状态
    if (distance < 0.0f || distance > 50.0f)
    {
        current_state = CAR_SEARCH;
        Motor_SetSpeed(25, -25);
    }
    else if(distance>25.0f)
    {
        current_state = CAR_APPROACH;
        Motor_SetSpeed(25, 25);
    }
    else if(distance>=15.0f)
    {
        current_state = CAR_HOLD;
        Motor_SetSpeed(0, 0);
    }
    else
    {
        current_state = CAR_RETREAT;
        Motor_SetSpeed(-25, -25);
    }
}

void App_Update(void)
{
    // 1. 检查本轮测量是否超时
    Ultrasonic_Update();

    // 2. 判断有没有新测量结果
    if (Ultrasonic_IsReady())
    {
        // 3. 读取本轮距离
        current_distance = Ultrasonic_GetDistance();

        // 4. 根据距离控制小车
        App_Control(current_distance);
    }

    // 5. 尝试启动下一次测量
    Ultrasonic_Trigger();
    uint32_t now = HAL_GetTick();

    if ((uint32_t)(now - last_oled_tick) >= 200U)
    {
        last_oled_tick = now;

        OLED_ShowStatus(
            current_distance,
            App_StateToString(current_state)
        );
    }
    
}
static const char *App_StateToString(CarState state)
{
    switch (state)
    {
        case CAR_SEARCH:
            return "SEARCH";

        case CAR_APPROACH:
            return "APPROACH";

        case CAR_HOLD:
            return "HOLD";

        case CAR_RETREAT:
            return "RETREAT";

        default:
            return "UNKNOWN";
    }
}