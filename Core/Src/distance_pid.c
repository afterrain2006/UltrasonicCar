#include "distance_pid.h"
#include "car_control_config.h"
#include <math.h>

static float Clamp(float value, float low, float high)
{
    return value < low ? low : (value > high ? high : value);
}

void DistancePid_Reset(DistancePid *pid)
{
    *pid = (DistancePid){.filtered_distance_cm = -1.0f};
}

float DistancePid_Update(DistancePid *pid, float distance_cm, uint32_t now_ms)
{
    if (!isfinite(distance_cm) || distance_cm < 0.0f)
    {
        DistancePid_Reset(pid);
        return 0.0f;
    }

    uint32_t elapsed_ms = now_ms - pid->last_sample_ms;
    if (pid->initialized && elapsed_ms > CAR_CONTROL_STALE_MS)
        DistancePid_Reset(pid);
    if (pid->initialized && elapsed_ms == 0U)
        return pid->output_percent;

    float dt = pid->initialized ? elapsed_ms * 0.001f : CAR_NOMINAL_SAMPLE_S;
    float previous_distance = pid->filtered_distance_cm;
    float derivative = 0.0f;
    if (pid->initialized)
    {
        float alpha = dt / (CAR_DISTANCE_FILTER_TAU_S + dt);
        pid->filtered_distance_cm += alpha * (distance_cm - previous_distance);
        /* Error is measurement - target; decreasing distance must reduce PWM. */
        derivative = (pid->filtered_distance_cm - previous_distance) / dt;
    }
    else
    {
        pid->filtered_distance_cm = distance_cm;
        pid->initialized = 1U;
    }
    pid->last_sample_ms = now_ms;

    float raw_error = distance_cm - CAR_TARGET_DISTANCE_CM;
    pid->error_cm = pid->filtered_distance_cm - CAR_TARGET_DISTANCE_CM;
    /* Do not let filter lag command motion in the old direction after crossing. */
    if (raw_error * pid->error_cm <= 0.0f)
    {
        pid->filtered_distance_cm = distance_cm;
        pid->error_cm = raw_error;
        pid->i_term = 0.0f;
        derivative = 0.0f;
    }

    if (fabsf(raw_error) <= CAR_DISTANCE_DEADBAND_CM ||
        fabsf(pid->error_cm) <= CAR_DISTANCE_DEADBAND_CM)
    {
        pid->p_term = pid->i_term = pid->d_term = 0.0f;
        pid->output_percent = 0.0f;
        return 0.0f;
    }

    pid->p_term = CAR_PID_KP * pid->error_cm;
    pid->d_term = CAR_PID_KD * derivative;
    float max_change = CAR_PWM_SLEW_PERCENT_PER_S * dt;
    float low = fmaxf(-CAR_MAX_PWM_PERCENT, pid->output_percent - max_change);
    float high = fminf(CAR_MAX_PWM_PERCENT, pid->output_percent + max_change);
    float candidate_i = Clamp(pid->i_term + CAR_PID_KI * pid->error_cm * dt,
                              -CAR_INTEGRAL_LIMIT_PERCENT, CAR_INTEGRAL_LIMIT_PERCENT);
    float candidate = pid->p_term + candidate_i + pid->d_term;
    /* Freeze integration when it would drive further into either output limit. */
    if (!((candidate > high && pid->error_cm > 0.0f) ||
          (candidate < low && pid->error_cm < 0.0f)))
        pid->i_term = candidate_i;

    float output = Clamp(pid->p_term + pid->i_term + pid->d_term, low, high);
    /* Cross direction through zero; never keep approaching a too-close target. */
    if (output * raw_error < 0.0f)
    {
        output = 0.0f;
        pid->i_term = 0.0f;
    }
    pid->output_percent = output;
    return output;
}
