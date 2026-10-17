#ifndef DISTANCE_PID_H
#define DISTANCE_PID_H

#include <stdint.h>

typedef struct
{
    float filtered_distance_cm;
    float error_cm;
    float p_term;
    float i_term;
    float d_term;
    float output_percent;
    uint32_t last_sample_ms;
    uint8_t initialized;
} DistancePid;

void DistancePid_Reset(DistancePid *pid);
/* Call once per valid distance result, not once per foreground iteration. */
float DistancePid_Update(DistancePid *pid, float distance_cm, uint32_t now_ms);

#endif
