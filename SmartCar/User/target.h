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
    TargetModel model, best;
    TargetRoute route;
    Point blocked_position;
    unsigned fit_candidate;
    uint32_t started_ms, phase_ms, servo_since_ms, last_sequence, motion_ms, mark_ms;
    uint32_t samples_mm[SCAN_REPEATS];
    unsigned samples, valid_samples, count, face, route_index, scan_failures, replans;
    uint8_t emitted_mask;
    int16_t servo_deg, scan_end_deg, scan_step_deg;
    float last_remaining_mm;
    TargetPhase phase;
    TargetFailure failure;
    bool refine, sweep_started, orient_done, verifying, mark_started;
    bool fit_valid, blockage_seen;
} Target;

typedef struct {
    CarPose pose;
    RangeReading range;
    uint32_t now_ms;
    float optical_offset_deg;
    /* stopped 依据动态制动和编码器停稳。MCU_RUN 可在正常停车时保持高。 */
    bool stopped, motion_allowed;
} TargetInput;

typedef struct { WheelDuty duty; int16_t servo_deg; bool move, mark; } TargetOutput;

/* 从停车状态进入任务。now_ms 是整段探测超时的起始时刻。 */
void Target_Start(Target *target, uint32_t now_ms);
/* 输入含当前位置、回波与安全状态；返回本轮执行器请求，不直接操作硬件。 */
TargetOutput Target_Update(Target *target, TargetInput input);
/* 将车体位姿、舵机相对角度（度）和距离（mm）转换为世界坐标观测。 */
TargetObservation Target_Observe(CarPose pose, int16_t angle_deg, float distance_mm);
void Target_FitBegin(Target *target);
bool Target_FitStep(Target *target, unsigned budget);
/* 用毫米坐标检查并生成路线。没有路线时返回 false，route->count 为 0。 */
bool Target_FindRoute(TargetModel model, Point start, Point goal, float margin_mm,
                      const Point *blockage, TargetRoute *route);
bool Target_SegmentClear(TargetModel model, Point start, Point end, float margin_mm);
Point Target_FaceCenter(TargetModel model, unsigned face);
Point Target_StopPoint(TargetModel model, unsigned face);
#endif
