#ifndef SMARTCAR_ULTRASONIC_H
#define SMARTCAR_ULTRASONIC_H
#include "config.h"

typedef enum {
    RANGE_WAITING, RANGE_VALID, RANGE_NO_ECHO, RANGE_BAD_PULSE, RANGE_TIMEOUT, RANGE_FAULT, RANGE_STALE
} RangeState;

typedef struct {
    uint32_t sequence, updated_ms, trigger_ms, pulse_us;
    uint16_t distance_mm;
    int16_t angle_deg;
    RangeState state;
} RangeReading;

typedef struct {
    uint32_t valid_cnt, no_echo_cnt, timeout_cnt, stuck_high_cnt, cap_bad_cnt, bad_width_cnt;
    uint32_t last_bad_pulse_us;
} UltrasonicDiag;

bool Ultrasonic_Init(void);
void Ultrasonic_Update(uint32_t now_ms, int16_t angle_deg);
/* 返回最近发布的一帧。超过配置的最大帧龄时改报 RANGE_STALE。 */
RangeReading Ultrasonic_Read(uint32_t now_ms);
RangeReading Ultrasonic_Decode(uint32_t rise_us, uint32_t fall_us);
const UltrasonicDiag *Ultrasonic_Diag(void);
#endif
