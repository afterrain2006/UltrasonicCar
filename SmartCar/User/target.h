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
typedef enum {
    SIDE_NONE = 0,
    SIDE_ADJUST_STANDOFF,
    SIDE_TURN_PARALLEL,
    SIDE_WAIT_SERVO,
    SIDE_SEEK_ENTER,
    SIDE_SWEEP_FWD_EXIT,
    SIDE_SWEEP_REV_ENTER,
    SIDE_SWEEP_REV_EXIT,
    SIDE_CORRECT_YAW,
    SIDE_MOVE_TO_FIRE,
    SIDE_FINAL_YAW,
    SIDE_CORNER_ADVANCE,
    SIDE_CORNER_TURN1,
    SIDE_CORNER_APPROACH,
    SIDE_CORNER_FACE
} SidePassPhase;

typedef struct {
    TargetObservation observations[SCAN_CAPACITY];
    TargetModel model, best, refine_anchor;
    TargetRoute route;
    Point blocked_position;
    Point side_origin, side_face_center;
    unsigned fit_candidate;
    uint32_t started_ms, phase_ms, servo_since_ms, last_sequence, motion_ms, mark_ms;
    uint32_t samples_mm[SCAN_REPEATS];
    unsigned samples, valid_samples, count, face, route_index, scan_failures, replans;
    uint8_t emitted_mask;
    uint8_t side_on_streak, side_off_streak, side_wait_reads, side_wait_hits;
    int16_t servo_deg, servo_prev_deg, scan_end_deg, scan_step_deg;
    float last_remaining_mm;
    float side_heading_rad, side_standoff_target_mm, side_corner_target_mm;
    float side_exp_t_mid, side_exp_n_mid;
    float side_t_left, side_t_right, side_t_right_fwd, side_d_min;
    float side_cand_t, side_cand_d, side_last_on_t, side_last_on_d;
    TargetObservation side_cand_obs;
    TargetPhase phase;
    TargetFailure failure;
    SidePassPhase side_phase;
    bool refine, sweep_started, orient_done, verifying, face_verified, mark_started;
    bool fit_valid, blockage_seen, side_started_on_face, side_has_right_fwd;
    bool side_need_rescan, side_yaw_rescan_done;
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
