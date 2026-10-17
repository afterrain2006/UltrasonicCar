#include "distance_pid.h"
#include "car_control_config.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static void near(float actual, float expected)
{
    assert(fabsf(actual - expected) < 0.001f);
}

int main(void)
{
    DistancePid pid;
    DistancePid_Reset(&pid);
    near(DistancePid_Update(&pid, 80.0f, 100), 6.0f);
    near(DistancePid_Update(&pid, 80.0f, 160), 12.0f);
    near(DistancePid_Update(&pid, 80.0f, 220), 18.0f);
    near(DistancePid_Update(&pid, 80.0f, 280), 24.0f);
    for (uint32_t now = 340; now <= 820; now += 60)
        near(DistancePid_Update(&pid, 80.0f, now),
             fminf((now - 40U) * 0.1f, CAR_MAX_PWM_PERCENT));
    for (uint32_t now = 880; now < 10000; now += 60)
        near(DistancePid_Update(&pid, 80.0f, now), CAR_MAX_PWM_PERCENT);
    near(pid.i_term, 0.0f); /* Saturation must not wind up the integrator. */

    near(DistancePid_Update(&pid, 20.0f, 10000), 0.0f);
    near(pid.i_term, 0.0f);
    near(DistancePid_Update(&pid, 22.0f, 10060), 0.0f);
    near(DistancePid_Update(&pid, 18.0f, 10120), 0.0f);

    DistancePid_Reset(&pid);
    near(DistancePid_Update(&pid, 10.0f, 100), -6.0f);
    near(DistancePid_Update(&pid, 10.0f, 160), -12.0f);
    /* A target crossing must not leave a command driving toward it. */
    near(DistancePid_Update(&pid, 40.0f, 220), 0.0f);
    assert(pid.i_term == 0.0f);
    assert(DistancePid_Update(&pid, 40.0f, 280) > 0.0f);

    DistancePid_Reset(&pid);
    DistancePid_Update(&pid, 23.0f, 100);
    for (uint32_t now = 160; now < 60000; now += 60)
    {
        float output = DistancePid_Update(&pid, 23.0f, now);
        assert(output >= 0.0f && output <= CAR_MAX_PWM_PERCENT);
        assert(fabsf(pid.i_term) <= CAR_INTEGRAL_LIMIT_PERCENT);
    }
    near(pid.i_term, CAR_INTEGRAL_LIMIT_PERCENT);

    DistancePid_Reset(&pid);
    DistancePid_Update(&pid, 31.0f, 100);
    DistancePid_Update(&pid, 30.0f, 160);
    assert(pid.filtered_distance_cm > 30.0f && pid.filtered_distance_cm < 31.0f);
    assert(pid.d_term < 0.0f);
    float previous = pid.output_percent;
    near(DistancePid_Update(&pid, 45.0f, 160), previous); /* No zero-dt derivative. */
    near(DistancePid_Update(&pid, 40.0f, 500), 6.0f); /* Stale history discarded. */
    near(pid.d_term, 0.0f);

    DistancePid_Reset(&pid);
    near(DistancePid_Update(&pid, 40.0f, UINT32_MAX - 29U), 6.0f);
    near(DistancePid_Update(&pid, 40.0f, 30U), 12.0f);
    near(DistancePid_Update(&pid, -1.0f, 90U), 0.0f);
    assert(!pid.initialized);
    near(DistancePid_Update(&pid, NAN, 150U), 0.0f);
    near(DistancePid_Update(&pid, INFINITY, 210U), 0.0f);
    puts("PID tests passed: sign, slew, limits, deadband, anti-windup, filtering, derivative, stale data and tick wraparound.");
    return 0;
}
