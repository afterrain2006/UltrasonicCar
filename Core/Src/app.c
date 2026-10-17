#include "app.h"
#include "motor.h"
#include "ultrasonic.h"
#include "oled.h"
#include "main.h"
#include "boot_diagnostics.h"
#include "car_control_config.h"

volatile UltrasonicDebug g_ultrasonic_debug = {.distance_cm = -1.0f};
volatile uint8_t g_oled_ready = 0U;
volatile CarControlDebug g_car_control_debug = {.state = CAR_HOLD,
                                               .filtered_distance_cm = -1.0f};

static CarState current_state = CAR_HOLD;
static uint32_t last_oled_tick = 0;
static float current_distance = -1.0f;
static const char *App_StateToString(CarState state);
static void App_RecordMeasurement(float distance);
static void App_SetMotion(CarState state, int16_t left, int16_t right);
void App_Init(void)
{
    current_state = CAR_HOLD;
    current_distance = -1.0f;
    g_ultrasonic_debug = (UltrasonicDebug){.distance_cm = -1.0f};
    g_boot_diagnostics.motor_command_ms = 0U;
    g_car_control_debug = (CarControlDebug){.state = CAR_HOLD,
                                            .filtered_distance_cm = -1.0f};
    g_boot_diagnostics.stage = BOOT_MOTOR_INIT;
    Motor_Init();

    g_boot_diagnostics.stage = BOOT_ULTRASONIC_INIT;
    Ultrasonic_Init();

    g_boot_diagnostics.stage = BOOT_OLED_INIT;
    g_oled_ready = (OLED_Init() == HAL_OK);
    last_oled_tick = HAL_GetTick();

    Motor_Stop();
    g_boot_diagnostics.stage = BOOT_APP_READY;
}
static void App_Control(float distance)
{
    if (distance < 0.0f || distance > CAR_SEARCH_DISTANCE_CM)
    {
        App_SetMotion(CAR_SEARCH, 70, -70);
    }
    else if (distance > 25.0f)
    {
        App_SetMotion(CAR_APPROACH, 70, 70);
    }
    else if (distance >= 15.0f)
    {
        App_SetMotion(CAR_HOLD, 0, 0);
    }
    else
    {
        App_SetMotion(CAR_RETREAT, -70, -70);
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
        App_RecordMeasurement(current_distance);

        // 4. 根据距离控制小车
        App_Control(current_distance);
    }

    // 5. 尝试启动下一次测量
    Ultrasonic_Trigger();
    uint32_t now = HAL_GetTick();

    if (g_ultrasonic_debug.measurement_count > 0U &&
        (uint32_t)(now - g_ultrasonic_debug.last_result_ms) > CAR_CONTROL_STALE_MS)
    {
        if (current_state != CAR_HOLD || g_car_control_debug.left_pwm != 0 ||
            g_car_control_debug.right_pwm != 0)
            App_SetMotion(CAR_HOLD, 0, 0);
    }

    if (g_oled_ready && (uint32_t)(now - last_oled_tick) >= 200U)
    {
        last_oled_tick = now;

        if (OLED_ShowStatus(
            current_distance,
            App_StateToString(current_state)
        ) != HAL_OK)
        {
            /* Avoid repeated I2C timeouts interfering with ranging/control. */
            g_oled_ready = 0U;
        }
    }
    
}
static void App_SetMotion(CarState state, int16_t left, int16_t right)
{
    current_state = state;
    Motor_SetSpeed(left, right);
    if (g_boot_diagnostics.motor_command_ms == 0U)
        g_boot_diagnostics.motor_command_ms = HAL_GetTick();
    g_car_control_debug.state = state;
    g_car_control_debug.left_pwm = left;
    g_car_control_debug.right_pwm = right;
}

static void App_RecordMeasurement(float distance)
{
    g_ultrasonic_debug.distance_cm = distance;
    g_ultrasonic_debug.measurement_count++;
    if (distance >= 0.0f)
    {
        g_ultrasonic_debug.valid_count++;
        g_ultrasonic_debug.consecutive_failed = 0U;
    }
    else
    {
        g_ultrasonic_debug.failed_count++;
        g_ultrasonic_debug.consecutive_failed++;
        if (g_ultrasonic_debug.consecutive_failed >
            g_ultrasonic_debug.max_consecutive_failed)
        {
            g_ultrasonic_debug.max_consecutive_failed =
                g_ultrasonic_debug.consecutive_failed;
        }
    }
    g_ultrasonic_debug.failure_percent =
        100.0f * (float)g_ultrasonic_debug.failed_count /
        (float)g_ultrasonic_debug.measurement_count;
    g_ultrasonic_debug.last_result_ms = HAL_GetTick();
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
