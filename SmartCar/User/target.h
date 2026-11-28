#ifndef SMARTCAR_TARGET_H
#define SMARTCAR_TARGET_H
#include "ultrasonic.h"

typedef struct { float x_mm, y_mm; } Point;
typedef struct { Point origin, direction, hit; float distance_mm; } TargetObservation;
typedef struct { Point center; float yaw_rad, error_mm; uint8_t inliers; } TargetModel;
typedef struct { Point waypoint[TARGET_MAX_ROUTE_POINTS]; uint8_t count; } TargetRoute;
typedef enum { TARGET_SCAN, TARGET_IDENTIFY, TARGET_PLAN, TARGET_MOVE, TARGET_ALIGN,
               TARGET_FIRE, TARGET_NEXT, TARGET_DONE, TARGET_FAILED } TargetPhase;
typedef enum { TARGET_NO_ERROR, TARGET_TIMEOUT, TARGET_WEAK_SCAN, TARGET_BLOCKED,
               TARGET_MOTION_ERROR, TARGET_INTERLOCK } TargetFailure;

typedef struct {
    TargetObservation observations[SCAN_CAPACITY];
    RangeReading sample;
    TargetModel model, best;
    TargetRoute route;
    Point blocked_position;
    unsigned fit_candidate;
    uint32_t started_ms, phase_ms, servo_since_ms, last_sequence, sample_number, motion_ms, mark_ms;
    uint32_t samples_mm[SCAN_REPEATS];
    unsigned samples, valid_samples, count, face, route_index, scan_failures, replans;
    uint8_t visited_mask, emitted_mask;
    int16_t servo_deg, scan_end_deg, scan_step_deg;
    float last_remaining_mm;
    TargetPhase phase;
    TargetFailure failure;
    bool scan_only, dry_run, refine, sweep_started, orient_done, verifying, mark_started;
    bool fit_valid, model_valid, blockage_seen;
} Target;

typedef struct {
    CarPose pose;
    RangeReading range;
    uint32_t now_ms;
    float optical_offset_deg;
    bool stopped, motion_allowed, optical_allowed;
} TargetInput;

typedef struct { WheelDuty duty; int16_t servo_deg; bool move, mark, buzz; } TargetOutput;

/* now_ms 是系统时基。scan_only 只采样，dry_run 执行四面路线但不申请光源。 */
void Target_Start(Target *target, uint32_t now_ms, bool scan_only, bool dry_run);
/* 输入含当前位置、回波与安全状态；返回本轮执行器请求，不直接操作硬件。 */
TargetOutput Target_Update(Target *target, TargetInput input);
/* 将车体位姿、舵机相对角度（度）和距离（mm）转换为世界坐标观测。 */
TargetObservation Target_Observe(CarPose pose, int16_t angle_deg, float distance_mm);
void Target_FitBegin(Target *target);
bool Target_FitStep(Target *target, unsigned budget);
/* 用毫米坐标检查并生成路线。没有路线时返回 false，route->count 为 0。 */
bool Target_FindRoute(TargetModel model, Point start, Point goal, float margin_mm, TargetRoute *route);
bool Target_SegmentClear(TargetModel model, Point start, Point end, float margin_mm);
Point Target_FaceCenter(TargetModel model, unsigned face);
Point Target_StopPoint(TargetModel model, unsigned face);
const char *Target_PhaseName(TargetPhase phase);
const char *Target_FailureName(TargetFailure failure);
#endif
