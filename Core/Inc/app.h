#ifndef APP_H
#define APP_H

#include <stdint.h>

// 小车的四种运行状态
typedef enum
{
    CAR_SEARCH,
    CAR_APPROACH,
    CAR_HOLD,
    CAR_RETREAT
} CarState;

typedef struct
{
    float distance_cm;
    float failure_percent;
    uint32_t measurement_count;
    uint32_t valid_count;
    uint32_t failed_count;
    uint32_t consecutive_failed;
    uint32_t max_consecutive_failed;
    uint32_t last_result_ms;
} UltrasonicDebug;

typedef struct
{
    CarState state;
    float filtered_distance_cm;
    float error_cm;
    float p_term;
    float i_term;
    float d_term;
    float output_percent;
    int16_t left_pwm;
    int16_t right_pwm;
} CarControlDebug;

/* Watch these symbols during whole-car integration. */
extern volatile UltrasonicDebug g_ultrasonic_debug;
extern volatile uint8_t g_oled_ready;
extern volatile CarControlDebug g_car_control_debug;

void App_Init(void);

void App_Update(void);

#endif
