#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "car_control_config.h"
#include "app.h"
#include "boot_diagnostics.h"
#include "motor.h"
#include "ultrasonic.h"
#include "oled.h"

volatile BootDiagnostics g_boot_diagnostics;
static uint32_t tick;
static unsigned motor_inits, motor_stops, motor_commands, ultrasonic_inits;
static unsigned result_reads, updates, triggers, displays;
static int16_t left_speed, right_speed;
static uint8_t ready;
static float next_distance, displayed_distance;
static char displayed_state[16];
static HAL_StatusTypeDef init_status, display_status;

uint32_t HAL_GetTick(void) { return tick; }
void Motor_Init(void) { motor_inits++; }
void Motor_Stop(void) { motor_stops++; left_speed = right_speed = 0; }
void Motor_SetSpeed(int16_t left, int16_t right)
{
    motor_commands++;
    left_speed = left;
    right_speed = right;
}
void Ultrasonic_Init(void) { ultrasonic_inits++; }
void Ultrasonic_Update(void) { updates++; }
void Ultrasonic_Trigger(void) { triggers++; }
uint8_t Ultrasonic_IsReady(void) { return ready; }
float Ultrasonic_GetDistance(void)
{
    assert(ready);
    result_reads++;
    ready = 0;
    return next_distance;
}
HAL_StatusTypeDef OLED_Init(void) { return init_status; }
HAL_StatusTypeDef OLED_ShowStatus(float distance, const char *state)
{
    displays++;
    displayed_distance = distance;
    snprintf(displayed_state, sizeof(displayed_state), "%s", state);
    return display_status;
}

static void reset_app(HAL_StatusTypeDef oled_status)
{
    tick = 100;
    motor_inits = motor_stops = motor_commands = ultrasonic_inits = 0;
    result_reads = updates = triggers = displays = 0;
    ready = 0;
    init_status = oled_status;
    display_status = HAL_OK;
    App_Init();
    assert(motor_inits == 1 && ultrasonic_inits == 1 && motor_stops == 1);
    assert(motor_commands == 0 && left_speed == 0 && right_speed == 0);
    assert(g_boot_diagnostics.stage == BOOT_APP_READY);
    assert(g_ultrasonic_debug.measurement_count == 0);
}

static void measure(float distance, uint32_t elapsed_ms)
{
    tick += elapsed_ms;
    next_distance = distance;
    ready = 1;
    unsigned reads_before = result_reads;
    App_Update();
    assert(result_reads == reads_before + 1 && !ready);
    assert(g_ultrasonic_debug.distance_cm == distance);
    assert(g_ultrasonic_debug.last_result_ms == tick);
}

int main(void)
{
    reset_app(HAL_OK);
    assert(g_oled_ready);
    App_Update();
    assert(result_reads == 0 && motor_commands == 0);
    assert(updates == 1 && triggers == 1 && displays == 0);

    measure(50.0f, 60);
    uint32_t first_command_tick = tick;
    assert(g_boot_diagnostics.motor_command_ms == first_command_tick);
    assert(left_speed == 6 && right_speed == 6);
    assert(g_car_control_debug.state == CAR_APPROACH);
    for (int expected = 12; expected <= 24; expected += 6)
    {
        measure(50.0f, 60);
        assert(left_speed == expected && right_speed == expected);
    }
    measure(50.0f, 60);
    assert(left_speed == 30 && right_speed == 30);
    for (unsigned sample = 0; sample < 100; ++sample)
    {
        measure(50.0f, 60);
        assert(left_speed <= 75 && right_speed <= 75);
    }
    /* At 50 cm, P=45 and the integral limit adds at most 8 PWM points. */
    assert(left_speed == 53 && right_speed == 53);
    assert(displays > 0 && displayed_distance == 50.0f);
    assert(strcmp(displayed_state, "APPROACH") == 0);
    unsigned commands_before = motor_commands;
    unsigned reads_before = result_reads;
    App_Update();
    assert(result_reads == reads_before && motor_commands == commands_before);

    measure(20.0f, 60);
    assert(left_speed == 0 && right_speed == 0 && g_car_control_debug.state == CAR_HOLD);
    measure(10.0f, 60);
    assert(left_speed == -6 && right_speed == -6);
    measure(40.0f, 60);
    assert(left_speed == 0 && right_speed == 0); /* Cross direction through stop. */
    measure(40.0f, 60);
    assert(left_speed == 6 && right_speed == 6);

    measure(-1.0f, 60);
    assert(left_speed == 6 && right_speed == 6);
    assert(g_car_control_debug.i_term == 0.0f);
    measure(-1.0f, 60);
    assert(left_speed == 6 && right_speed == 6);
    measure(-1.0f, 60);
    assert(left_speed == 75 && right_speed == -75);
    assert(g_car_control_debug.state == CAR_SEARCH);
    measure(30.0f, 60);
    assert(left_speed == 6 && right_speed == 6);
    assert(g_boot_diagnostics.motor_command_ms == first_command_tick);
    assert(g_ultrasonic_debug.measurement_count == result_reads);
    assert(g_ultrasonic_debug.valid_count == result_reads - 3);
    assert(g_ultrasonic_debug.failed_count == 3);
    assert(g_ultrasonic_debug.consecutive_failed == 0);
    assert(g_ultrasonic_debug.max_consecutive_failed == 3);
    assert(fabsf(g_ultrasonic_debug.failure_percent - 300.0f / result_reads) < 0.001f);

    tick += CAR_CONTROL_STALE_MS + 1U;
    App_Update();
    assert(left_speed == 0 && right_speed == 0 && g_car_control_debug.state == CAR_HOLD);
    commands_before = motor_commands;
    App_Update();
    assert(motor_commands == commands_before);
    measure(30.0f, 60);
    assert(left_speed == 6 && right_speed == 6);
    measure(50.01f, 60);
    assert(left_speed == 75 && right_speed == -75);
    measure(50.0f, 60);
    assert(left_speed == 6 && right_speed == 6);

    reset_app(HAL_ERROR);
    assert(!g_oled_ready);
    tick += 200;
    next_distance = 30;
    ready = 1;
    App_Update();
    assert(displays == 0 && result_reads == 1 && left_speed == 6 && right_speed == 6);

    reset_app(HAL_OK);
    measure(-1.0f, 60);
    assert(left_speed == 0 && right_speed == 0 && motor_commands == 0);
    assert(g_boot_diagnostics.motor_command_ms == 0U);

    reset_app(HAL_OK);
    tick += 199;
    App_Update();
    assert(displays == 0);
    tick++;
    display_status = HAL_ERROR;
    App_Update();
    assert(displays == 1 && !g_oled_ready);
    tick += 200;
    App_Update();
    assert(displays == 1);

    tick = UINT32_MAX - 100U;
    init_status = HAL_OK;
    App_Init();
    tick = 98;
    App_Update();
    assert(displays == 1);
    tick = 99;
    display_status = HAL_OK;
    App_Update();
    assert(displays == 2);
    puts("App tests passed: PID ramp, direction crossing, dropout tolerance, stale stop, recovery, statistics, OLED faults and tick wraparound.");
    return 0;
}
