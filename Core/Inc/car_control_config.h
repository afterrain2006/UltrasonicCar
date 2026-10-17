#ifndef CAR_CONTROL_CONFIG_H
#define CAR_CONTROL_CONFIG_H

/* Distance in cm, output in signed PWM percentage, time in seconds. */
#define CAR_TARGET_DISTANCE_CM       20.0f
#define CAR_DISTANCE_DEADBAND_CM     2.0f
#define CAR_PID_KP                   1.5f
#define CAR_PID_KI                   0.2f
#define CAR_PID_KD                   0.1f
#define CAR_MAX_PWM_PERCENT          75.0f
#define CAR_INTEGRAL_LIMIT_PERCENT   8.0f
#define CAR_DISTANCE_FILTER_TAU_S    0.12f
#define CAR_PWM_SLEW_PERCENT_PER_S   100.0f
#define CAR_NOMINAL_SAMPLE_S         0.06f
#define CAR_CONTROL_STALE_MS         250U

/* A single forward sensor cannot steer toward a target outside its beam. */
#define CAR_SEARCH_DISTANCE_CM       50.0f
#define CAR_SEARCH_PWM_PERCENT       70
#define CAR_MISSING_BEFORE_SEARCH    3U

#endif
