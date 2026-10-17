#ifndef BOOT_DIAGNOSTICS_H
#define BOOT_DIAGNOSTICS_H

#include <stdint.h>

typedef enum
{
    BOOT_STARTING = 1,
    BOOT_CLOCK_INIT = 2,
    BOOT_PERIPHERALS_INIT = 3,
    BOOT_MOTOR_INIT = 4,
    BOOT_ULTRASONIC_INIT = 5,
    BOOT_APP_READY = 6,
    BOOT_START_DELAY = 7,
    BOOT_MOTOR_RUNNING = 8,
    BOOT_ERROR = 9,
    BOOT_ULTRASONIC_RUNNING = 10,
    BOOT_APP_RUNNING = 11,
    BOOT_OLED_INIT = 12
} BootStage;

typedef struct
{
    BootStage stage;
    BootStage error_stage;
    uint32_t reset_flags;
    uint32_t delay_started_ms;
    uint32_t motor_command_ms;
    uint32_t uptime_ms;
} BootDiagnostics;

/* Inspect this symbol while the motor is still waiting to start. */
extern volatile BootDiagnostics g_boot_diagnostics;

#endif
