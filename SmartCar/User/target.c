/*
 * 处理舵机扫描、矩形拟合、绕行和四面标记流程。上层负责执行器及安全联锁。
 * app 每 10 ms 调用。用 SWD 观察命中的观测点、拟合内点、路径、已完成面和失败原因。
 */
#include "target.h"
#include <math.h>
#include <float.h>
#include <stddef.h>

static Point AddPoints(Point a, Point b)
{
    return (Point){a.x_mm + b.x_mm, a.y_mm + b.y_mm};
}

static Point SubtractPoints(Point a, Point b)
{
    return (Point){a.x_mm - b.x_mm, a.y_mm - b.y_mm};
}

static Point ScaleVector(Point p, float scale)
{
    return (Point){p.x_mm * scale, p.y_mm * scale};
}

static float DotProduct(Point a, Point b)
{
    return a.x_mm * b.x_mm + a.y_mm * b.y_mm;
}

static float VectorLengthMm(Point p)
{
    return hypotf(p.x_mm, p.y_mm);
}

static float DegreesToRadians(float degrees)
{
    return degrees * (CAR_PI / 180.0f);
}

static float HeadingErrorRad(float target, float current)
{
    return remainderf(target - current, 2 * CAR_PI);
}

static Point UnitVectorAtAngle(float yaw)
{
    return (Point){cosf(yaw), sinf(yaw)};
}

static Point RotateLeft90(Point p)
{
    return (Point){-p.y_mm, p.x_mm};
}

static Point ToTargetAxes(Point p, Point x_axis)
{
    return (Point){DotProduct(p, x_axis), DotProduct(p, RotateLeft90(x_axis))};
}

static Point FromTargetAxes(Point p, Point x_axis)
{
    return AddPoints(ScaleVector(x_axis,p.x_mm), ScaleVector(RotateLeft90(x_axis),p.y_mm));
}


static Point FaceNormal(unsigned face)
{
    static const Point normals[4] = {{1,0},{0,1},{-1,0},{0,-1}};
    return normals[face % 4u];
}

static float FaceHalfDepthMm(unsigned face)
{
    return (face % 2u == 0u ? TARGET_LENGTH_MM : TARGET_WIDTH_MM) * 0.5f;
}

Point Target_FaceCenter(TargetModel model, unsigned face)
{
    return AddPoints(model.center, ScaleVector(FromTargetAxes(FaceNormal(face),UnitVectorAtAngle(model.yaw_rad)),FaceHalfDepthMm(face)));
}

Point Target_StopPoint(TargetModel model, unsigned face)
{
    return AddPoints(model.center, ScaleVector(FromTargetAxes(FaceNormal(face),UnitVectorAtAngle(model.yaw_rad)),
                                   FaceHalfDepthMm(face) + TARGET_STANDOFF_MM));
}

/* 回波沿当前舵机角投影。传感器安装点跟随车体朝向，舵机角为正时朝左。 */
TargetObservation Target_Observe(CarPose pose, int16_t angle_deg, float distance_mm)
{
    /* 探头原点 = 车体位置 + 安装偏移。求回波点时沿车体航向与舵机角之和投影。 */
    Point car_position = {pose.x_mm, pose.y_mm};
    Point sensor_offset = ScaleVector(UnitVectorAtAngle(pose.heading_rad), CAR_SENSOR_FORWARD_MM);
    Point origin = AddPoints(car_position, sensor_offset);
    float bearing_rad = pose.heading_rad + DegreesToRadians((float)angle_deg);
    Point ray = UnitVectorAtAngle(bearing_rad);
    Point hit = AddPoints(origin, ScaleVector(ray,distance_mm));
    return (TargetObservation){origin, ray, hit, distance_mm};
}

/* 单轴落在矩形范围内的参数区间。两轴区间的交集就是穿过矩形的部分。 */
static bool Slab(float start, float delta, float half, float *enter, float *leave)
{
    if (fabsf(delta) < 0.00001f) {
        return fabsf(start) <= half;
    }
    float first_crossing = (-half - start) / delta;
    float second_crossing = (half - start) / delta;
    *enter = fmaxf(*enter, fminf(first_crossing, second_crossing));
    *leave = fminf(*leave, fmaxf(first_crossing, second_crossing));
    return *enter <= *leave;
}

static bool Intersects(Point origin, Point ray, float hx, float hy, float *enter, float limit)
{
    float leave = limit;
    return Slab(origin.x_mm,ray.x_mm,hx,enter,&leave) &&
           Slab(origin.y_mm,ray.y_mm,hy,enter,&leave);
}

static bool ModelRange(TargetModel model, TargetObservation sample, float *range_mm)
{
    Point axis = UnitVectorAtAngle(model.yaw_rad);
    Point origin = ToTargetAxes(SubtractPoints(sample.origin, model.center), axis);
    Point direction = ToTargetAxes(sample.direction, axis);
    *range_mm = 0;
    return Intersects(origin, direction, TARGET_LENGTH_MM * 0.5f, TARGET_WIDTH_MM * 0.5f,
                      range_mm, TARGET_MAX_SCAN_MM + TARGET_INLIER_MM);
}

static void ScoreCandidate(TargetModel *model, const TargetObservation *points, unsigned count,
                  unsigned minimum_inliers, float minimum_span)
{
    Point axis = UnitVectorAtAngle(model->yaw_rad);
    Point low = {FLT_MAX, FLT_MAX}, high = {-FLT_MAX, -FLT_MAX};
    float sum = 0;
    unsigned good = 0;
    for (unsigned i = 0; i < count; ++i) {
        Point origin = ToTargetAxes(SubtractPoints(points[i].origin, model->center), axis);
        Point ray = ToTargetAxes(points[i].direction, axis);
        float expected_range_mm = 0;
        /* 给射束留出边缘余量。估计依据是可见的近面以及回波距离。 */
        if (!Intersects(origin, ray, TARGET_LENGTH_MM * 0.5f + 6,
                        TARGET_WIDTH_MM * 0.5f + 6, &expected_range_mm, TARGET_MAX_SCAN_MM)) {
            continue;
        }
        float error = fabsf(expected_range_mm + 5.0f - points[i].distance_mm);
        if (error > TARGET_INLIER_MM) {
            continue;
        }
        Point hit = ToTargetAxes(points[i].hit, axis);
        low.x_mm = fminf(low.x_mm, hit.x_mm);
        high.x_mm = fmaxf(high.x_mm, hit.x_mm);
        low.y_mm = fminf(low.y_mm, hit.y_mm);
        high.y_mm = fmaxf(high.y_mm, hit.y_mm);
        sum += error;
        ++good;
    }
    model->inliers = (uint8_t)good;
    model->error_mm = good != 0 ? sum / (float)good : FLT_MAX;
    if (good < minimum_inliers || good * 5u < count * 3u ||
        fmaxf(high.x_mm-low.x_mm, high.y_mm-low.y_mm) < minimum_span) {
        model->inliers = 0;
    }
}

static TargetModel BuildCandidate(const Target *target, unsigned anchor, unsigned face, float yaw_rad)
{
    Point axis = UnitVectorAtAngle(yaw_rad);
    Point normal = FaceNormal(face), tangent = RotateLeft90(normal);
    Point point = ToTargetAxes(target->observations[anchor].hit, axis);
    Point origin = ToTargetAxes(target->observations[anchor].origin, axis);
    TargetModel model = {.yaw_rad=yaw_rad};
    if (DotProduct(SubtractPoints(origin,point),normal) <= 0) {
        return model;
    }
    /* 沿法线的投影决定近面位置，沿切线的观测范围决定面的横向中心。 */
    float face_offset_mm = DotProduct(point,normal);
    float tangent_min_mm = DotProduct(point,tangent);
    float tangent_max_mm = tangent_min_mm;
    for (unsigned i = 0; i < target->count; ++i) {
        Point other = ToTargetAxes(target->observations[i].hit,axis);
        if (fabsf(DotProduct(other,normal)-face_offset_mm) <= TARGET_INLIER_MM * 0.5f &&
            fabsf(DotProduct(SubtractPoints(other,point),tangent)) <= 2 * FaceHalfDepthMm(face+1u) + TARGET_INLIER_MM) {
            tangent_min_mm = fminf(tangent_min_mm, DotProduct(other,tangent));
            tangent_max_mm = fmaxf(tangent_max_mm, DotProduct(other,tangent));
        }
    }
    /* 从近面向内退半个边长，就得到目标中心在法线方向上的位置。 */
    float center_normal_mm = face_offset_mm - FaceHalfDepthMm(face);
    float center_tangent_mm = (tangent_min_mm + tangent_max_mm) * 0.5f;
    Point center = AddPoints(ScaleVector(normal,center_normal_mm), ScaleVector(tangent,center_tangent_mm));
    model.center = FromTargetAxes(center,axis);
    ScoreCandidate(&model,target->observations,target->count,TARGET_MIN_INLIERS,TARGET_MIN_SPAN_MM);
    return model;
}

void Target_FitBegin(Target *target)
{
    target->fit_candidate = 0;
    target->fit_valid = false;
    target->best = (TargetModel){.error_mm = FLT_MAX};
}

/* 每次仅检查有限候选，拟合分多轮完成，主循环可以持续检查停车和故障。 */
bool Target_FitStep(Target *target, unsigned budget)
{
    enum { YAW_STEP_DEG = 5, ANGLES = 180 / YAW_STEP_DEG, FACES = 4, LOCAL_CASES = 125 };
    unsigned candidate_count = target->count * ANGLES * FACES;
    unsigned minimum_returns = TARGET_MIN_INLIERS;
    if (target->refine) {
        candidate_count = LOCAL_CASES;
        minimum_returns = TARGET_MIN_ALIGN_RETURNS;
    }
    if (target->count < minimum_returns) {
        return true;
    }
    for (; budget != 0u && target->fit_candidate < candidate_count; --budget, ++target->fit_candidate) {
        unsigned index = target->fit_candidate;
        TargetModel candidate;
        if (target->refine) {
            /* 125 = 5×5×5。沿 x、y 各取 5 个平移，再取 5 个偏航角。 */
            int x_step = (int)(index % 5u) - 2;
            int y_step = (int)((index / 5u) % 5u) - 2;
            int yaw_step = (int)(index / 25u) - 2;
            candidate = target->model;
            candidate.center.x_mm += 10.0f * (float)x_step;
            candidate.center.y_mm += 10.0f * (float)y_step;
            candidate.yaw_rad += DegreesToRadians(3.0f * (float)yaw_step);
            ScoreCandidate(&candidate,target->observations,target->count,TARGET_MIN_ALIGN_RETURNS,24);
            candidate.error_mm += 0.09f * VectorLengthMm(SubtractPoints(candidate.center, target->model.center));
        } else {
            unsigned anchor = index / (ANGLES * FACES);
            unsigned face = index % FACES;
            float yaw = DegreesToRadians((float)(((index / FACES) % ANGLES) * YAW_STEP_DEG));
            candidate = BuildCandidate(target, anchor, face, yaw);
        }
        if (candidate.inliers != 0u && (candidate.inliers > target->best.inliers ||
            (candidate.inliers == target->best.inliers && candidate.error_mm < target->best.error_mm))) {
            target->best = candidate;
            target->fit_valid = true;
        }
    }
    return target->fit_candidate >= candidate_count;
}

/* 将车体最大转动半径和净空加入矩形。线段碰到边界也视为需要重新规划。 */
bool Target_SegmentClear(TargetModel model, Point start, Point end, float margin_mm)
{
    Point x_axis = UnitVectorAtAngle(model.yaw_rad);
    Point origin = ToTargetAxes(SubtractPoints(start,model.center),x_axis);
    Point delta = ToTargetAxes(SubtractPoints(end,start),x_axis);
    float enter = 0;
    return !Intersects(origin,delta,TARGET_LENGTH_MM*0.5f+margin_mm,
                       TARGET_WIDTH_MM*0.5f+margin_mm,&enter,1);
}

static bool RouteLegClear(TargetModel model, Point start, Point end, float margin_mm,
                          const Point *blockage)
{
    if (!Target_SegmentClear(model,start,end,margin_mm)) {
        return false;
    }
    if (blockage == NULL) {
        return true;
    }
    Point leg = SubtractPoints(end,start);
    float squared_length = DotProduct(leg,leg);
    /* 把阻挡点投影到路段上。t 限在 [0,1]，最近点才会落在线段上。 */
    float along = 0;
    if (squared_length > 0) {
        along = Car_Clamp(DotProduct(SubtractPoints(*blockage,start),leg)/squared_length,0,1);
    }
    Point nearest = AddPoints(start,ScaleVector(leg,along));
    return VectorLengthMm(SubtractPoints(nearest,*blockage)) > margin_mm + TARGET_BLOCKAGE_ALLOWANCE_MM;
}

bool Target_FindRoute(TargetModel model, Point start, Point goal, float margin_mm,
                      const Point *blockage, TargetRoute *route)
{
    enum { NODE_START=0, NODE_GOAL=1, RECT_NODES=6, MAX_NODES=10 };
    unsigned node_count = blockage == NULL ? RECT_NODES : MAX_NODES;
    Point nodes[MAX_NODES] = {start, goal};
    float distance_mm[MAX_NODES] = {0};
    int parent[MAX_NODES];
    bool closed[MAX_NODES] = {false};
    for (unsigned i = 0; i < node_count; ++i) {
        if (i != NODE_START) {
            distance_mm[i] = FLT_MAX;
        }
        parent[i] = -1;
    }
    Point axis = UnitVectorAtAngle(model.yaw_rad);
    float half_x = TARGET_LENGTH_MM * 0.5f + margin_mm + TARGET_CORNER_BUFFER_MM;
    float half_y = TARGET_WIDTH_MM * 0.5f + margin_mm + TARGET_CORNER_BUFFER_MM;
    for (unsigned i = 0; i < 4; ++i) {
        Point corner = {(i & 1u) != 0u ? half_x : -half_x, (i & 2u) != 0u ? half_y : -half_y};
        nodes[2u+i] = AddPoints(model.center,FromTargetAxes(corner,axis));
        if (blockage != NULL) {
            float extent = margin_mm + TARGET_BLOCKAGE_ALLOWANCE_MM + TARGET_CORNER_BUFFER_MM;
            Point offset = {(i & 1u) != 0u ? extent : -extent, (i & 2u) != 0u ? extent : -extent};
            nodes[RECT_NODES+i] = AddPoints(*blockage,FromTargetAxes(offset,axis));
        }
    }
    /* 节点只有起终点与膨胀边界的少量角点。每轮确定一个累计路程最短的节点。 */
    for (unsigned iteration = 0; iteration < node_count; ++iteration) {
        int current = -1;
        for (unsigned i = 0; i < node_count; ++i) {
            if (!closed[i] && distance_mm[i] < FLT_MAX && (current < 0 || distance_mm[i] < distance_mm[current])) {
                current = (int)i;
            }
        }
        if (current < 0 || current == NODE_GOAL) {
            break;
        }
        closed[current] = true;
        for (unsigned i = 1; i < node_count; ++i) {
            if (!closed[i] && RouteLegClear(model,nodes[current],nodes[i],margin_mm,blockage)) {
                float via = distance_mm[current] + VectorLengthMm(SubtractPoints(nodes[i],nodes[current]));
                if (via < distance_mm[i]) {
                    distance_mm[i] = via;
                    parent[i] = current;
                }
            }
        }
    }
    route->count = 0;
    Point reverse[TARGET_MAX_ROUTE_POINTS];
    for (int i = NODE_GOAL; i != NODE_START; i = parent[i]) {
        if (parent[i] < 0 || route->count >= TARGET_MAX_ROUTE_POINTS) {
            route->count = 0;
            return false;
        }
        reverse[route->count++] = nodes[i];
    }
    for (unsigned i = 0; i < route->count; ++i) {
        route->waypoint[i] = reverse[route->count-1u-i];
    }
    return true;
}

static float BodyClearanceMm(void)
{
    return hypotf(CAR_BODY_HALF_LENGTH_MM,CAR_BODY_HALF_WIDTH_MM) + TARGET_CLEARANCE_MM;
}

static void BeginSweep(Target *target, uint32_t now_ms, bool refine, bool fine)
{
    target->count = target->samples = target->valid_samples = 0;
    target->refine = refine;
    target->sweep_started = false;
    target->servo_deg = refine ? -32 : SCAN_MIN_DEG;
    target->scan_end_deg = refine ? 32 : SCAN_MAX_DEG;
    target->scan_step_deg = fine ? SCAN_FINE_STEP_DEG : SCAN_COARSE_STEP_DEG;
    target->servo_since_ms = now_ms;
    target->phase = TARGET_SCAN;
}

void Target_Start(Target *target, uint32_t now_ms)
{
    *target = (Target){.started_ms=now_ms};
    BeginSweep(target, now_ms, false, false);
}

static void Fail(Target *target, TargetFailure failure)
{
    target->failure = failure;
    target->phase = TARGET_FAILED;
}

static bool TimelyFrame(const Target *target, TargetInput input)
{
    return input.range.sequence != 0u && input.range.sequence != target->last_sequence &&
           input.range.angle_deg == target->servo_deg &&
           (int32_t)(input.range.trigger_ms - target->servo_since_ms) >= SERVO_SETTLE_MS + SERVO_PERIOD_MS;
}

static uint32_t Median(uint32_t *values, unsigned count)
{
    for (unsigned i = 1; i < count; ++i) {
        uint32_t value = values[i];
        unsigned slot = i;
        while (slot != 0u && values[slot-1u] > value) {
            values[slot] = values[slot-1u];
            --slot;
        }
        values[slot] = value;
    }
    return count == 2u ? (values[0]+values[1])/2u : values[count/2u];
}

static void Sweep(Target *target, TargetInput input)
{
    if (!target->sweep_started) {
        target->servo_since_ms = input.now_ms;
        target->sweep_started = true;
        return;
    }
    if (!input.stopped || !TimelyFrame(target,input)) {
        return;
    }
    target->last_sequence = input.range.sequence;
    if (input.range.state == RANGE_VALID && input.range.distance_mm >= TARGET_MIN_SCAN_MM &&
        input.range.distance_mm <= TARGET_MAX_SCAN_MM) {
        target->samples_mm[target->valid_samples++] = input.range.distance_mm;
    }
    if (++target->samples < SCAN_REPEATS) {
        return;
    }
    if (target->valid_samples >= 2u && target->count < SCAN_CAPACITY) {
        float distance_mm = (float)Median(target->samples_mm,target->valid_samples);
        target->observations[target->count++] = Target_Observe(input.pose,target->servo_deg,distance_mm);
    }
    target->samples = target->valid_samples = 0;
    if (target->servo_deg < target->scan_end_deg) {
        int16_t next = (int16_t)(target->servo_deg+target->scan_step_deg);
        target->servo_deg = next > target->scan_end_deg ? target->scan_end_deg : next;
        target->servo_since_ms = input.now_ms;
    } else {
        Target_FitBegin(target);
        target->servo_deg = 0;
        target->servo_since_ms = input.now_ms;
        target->phase = TARGET_IDENTIFY;
    }
}

static void Identify(Target *target, TargetInput input)
{
    if (!Target_FitStep(target,TARGET_FIT_BUDGET)) {
        return;
    }
    if (!target->fit_valid) {
        if (target->scan_failures++ < SCAN_MAX_RETRIES) {
            BeginSweep(target,input.now_ms,target->refine,true);
        } else {
            Fail(target,TARGET_WEAK_SCAN);
        }
        return;
    }
    target->scan_failures = 0;
    target->model = target->best;
    if (target->refine) {
        target->orient_done = false;
        target->verifying = true;
        target->phase = TARGET_ALIGN;
        target->phase_ms = input.now_ms;
        return;
    }
    float shortest_mm = FLT_MAX;
    for (unsigned face = 0; face < 4; ++face) {
        float distance_mm = VectorLengthMm(SubtractPoints(Target_StopPoint(target->model,face),(Point){input.pose.x_mm, input.pose.y_mm}));
        if (distance_mm < shortest_mm) {
            shortest_mm = distance_mm;
            target->face = face;
        }
    }
    target->phase = TARGET_PLAN;
}

static bool ForwardFrame(Target *target, TargetInput input)
{
    return input.range.angle_deg == 0 &&
           (int32_t)(input.range.trigger_ms - target->servo_since_ms) >= SERVO_SETTLE_MS &&
           (input.range.state == RANGE_VALID || input.range.state == RANGE_NO_ECHO);
}

static void RequestTurn(TargetOutput *output, float heading_error_rad)
{
    float turn_percent = Car_Clamp(fabsf(heading_error_rad)*22.0f, 9.0f, CAR_TARGET_TURN_DUTY);
    turn_percent = copysignf(turn_percent,heading_error_rad);
    output->duty = (WheelDuty){-turn_percent,turn_percent};
    output->move = true;
}

static void ResetMovementTimers(Target *target, uint32_t now_ms)
{
    target->orient_done = false;
    target->phase_ms = target->motion_ms = now_ms;
    target->last_remaining_mm = FLT_MAX;
}

static void UpdateMovement(Target *target, TargetInput input, TargetOutput *output)
{
    Point here = (Point){input.pose.x_mm, input.pose.y_mm}, goal = target->route.waypoint[target->route_index];
    Point delta = SubtractPoints(goal,here);
    float remaining_mm = VectorLengthMm(delta);
    const Point *blockage = target->blockage_seen ? &target->blocked_position : NULL;
    if (!RouteLegClear(target->model,here,goal,BodyClearanceMm(),blockage)) {
        Fail(target,TARGET_BLOCKED);
        return;
    }
    if (remaining_mm <= TARGET_POSITION_TOL_MM) {
        if (input.stopped) {
            ResetMovementTimers(target,input.now_ms);
            if (++target->route_index >= target->route.count) {
                target->phase = TARGET_ALIGN;
                target->verifying = false;
            }
        }
        return;
    }
    if (input.now_ms - target->phase_ms >= TARGET_MOVE_TIMEOUT_MS) {
        Fail(target,TARGET_MOTION_ERROR);
        return;
    }
    if (!ForwardFrame(target,input)) {
        return;
    }
    float heading_error_rad = HeadingErrorRad(atan2f(delta.y_mm,delta.x_mm),input.pose.heading_rad);
    if (fabsf(heading_error_rad) > CAR_MOVE_HEADING_LIMIT_RAD) {
        RequestTurn(output,heading_error_rad);
        return;
    }
    if (input.range.state == RANGE_VALID && input.range.distance_mm <= TARGET_MOVE_STOP_MM) {
        /* 先停车。只有把新观测的阻挡点纳入净空检查后才重走。 */
        Point hit = Target_Observe(input.pose,0,input.range.distance_mm).hit;
        if (target->replans++ >= TARGET_MAX_REPLANS ||
            (target->blockage_seen && VectorLengthMm(SubtractPoints(hit,target->blocked_position)) > TARGET_INLIER_MM)) {
            Fail(target,TARGET_BLOCKED);
        } else {
            target->blocked_position = hit;
            target->blockage_seen = true;
            target->phase = TARGET_PLAN;
        }
        return;
    }
    if (remaining_mm < target->last_remaining_mm - 2.0f) {
        target->last_remaining_mm = remaining_mm;
        target->motion_ms = input.now_ms;
    }
    if (input.now_ms - target->motion_ms >= 1100u) {
        Fail(target,TARGET_MOTION_ERROR);
        return;
    }
    float base_percent = Car_Clamp(remaining_mm*0.35f,10.0f,CAR_TARGET_DRIVE_DUTY);
    float steering_percent = Car_Clamp(-heading_error_rad*22.0f,-6.0f,6.0f);
    output->duty = (WheelDuty){base_percent+steering_percent,base_percent-steering_percent};
    output->move = true;
}

static float MarkHeadingRad(const Target *target, TargetInput input)
{
    Point delta = SubtractPoints(Target_FaceCenter(target->model,target->face), (Point){input.pose.x_mm, input.pose.y_mm});
    float range_to_face_mm = VectorLengthMm(delta);
    /* 横向安装偏移与目标距离构成直角三角形，再叠加光轴固定偏角。 */
    float lateral_angle_rad = asinf(Car_Clamp(CAR_LASER_LEFT_MM/fmaxf(range_to_face_mm,1.0f),-0.8f,0.8f));
    return atan2f(delta.y_mm,delta.x_mm) - DegreesToRadians(input.optical_offset_deg) - lateral_angle_rad;
}

static void UpdateAlignment(Target *target, TargetInput input, TargetOutput *output)
{
    if (!Target_SegmentClear(target->model,(Point){input.pose.x_mm, input.pose.y_mm},(Point){input.pose.x_mm, input.pose.y_mm},BodyClearanceMm())) {
        Fail(target,TARGET_BLOCKED);
        return;
    }
    if (input.now_ms - target->phase_ms >= TARGET_MOVE_TIMEOUT_MS) {
        Fail(target,TARGET_MOTION_ERROR);
        return;
    }
    float heading_error_rad = HeadingErrorRad(MarkHeadingRad(target,input),input.pose.heading_rad);
    if (fabsf(heading_error_rad) > CAR_HEADING_TOL_RAD) {
        RequestTurn(output,heading_error_rad);
        target->orient_done = false;
        return;
    }
    if (!input.stopped) {
        return;
    }
    if (!target->verifying) {
        BeginSweep(target,input.now_ms,true,true);
        return;
    }
    if (!target->orient_done) {
        target->servo_since_ms = input.now_ms;
        target->orient_done = true;
        return;
    }
    if (!ForwardFrame(target,input)) {
        return;
    }
    float expected_range_mm;
    Point normal = FromTargetAxes(FaceNormal(target->face),UnitVectorAtAngle(target->model.yaw_rad));
    Point from_face = SubtractPoints((Point){input.pose.x_mm, input.pose.y_mm},Target_FaceCenter(target->model,target->face));
    bool facing_selected_side = DotProduct(from_face,normal) > TARGET_STANDOFF_MM * 0.65f &&
        fabsf(DotProduct(from_face,RotateLeft90(normal))) < FaceHalfDepthMm(target->face+1u);
    TargetObservation forward = Target_Observe(input.pose,0,input.range.distance_mm);
    if (!facing_selected_side || input.range.state != RANGE_VALID || !ModelRange(target->model,forward,&expected_range_mm) ||
        fabsf(expected_range_mm-(float)input.range.distance_mm) > TARGET_INLIER_MM * 1.5f) {
        if (target->scan_failures++ >= SCAN_MAX_RETRIES) {
            Fail(target,TARGET_WEAK_SCAN);
        } else {
            BeginSweep(target,input.now_ms,true,true);
        }
        return;
    }
    target->mark_started = false;
    target->phase = TARGET_FIRE;
}

static void UpdateMarking(Target *target, TargetInput input, TargetOutput *output)
{
    uint8_t face = (uint8_t)(1u << target->face);
    if (!input.stopped || (target->emitted_mask & face) != 0u) {
        Fail(target,TARGET_INTERLOCK);
        return;
    }
    if (!target->mark_started) {
        target->mark_ms = input.now_ms;
        target->mark_started = true;
    }
    if (input.now_ms - target->mark_ms < MARK_DURATION_MS) {
        output->mark = true;
        return;
    }
    target->emitted_mask |= face;
    target->phase = TARGET_NEXT;
}

/* 不直接访问 GPIO。所有移动、蜂鸣和光源请求都在 app 中再次核对。 */
TargetOutput Target_Update(Target *target, TargetInput input)
{
    TargetOutput output = {0};
    if (target->phase == TARGET_DONE || target->phase == TARGET_FAILED) {
        return output;
    }
    if (input.now_ms - target->started_ms >= PROBE_TIMEOUT_MS) {
        Fail(target,TARGET_TIMEOUT);
        return output;
    }
    if (!input.motion_allowed) {
        Fail(target,TARGET_INTERLOCK);
        return output;
    }
    switch (target->phase) {
    case TARGET_SCAN:
        Sweep(target,input);
        break;
    case TARGET_IDENTIFY:
        Identify(target,input);
        break;
    case TARGET_PLAN:
        if (input.stopped) {
            const Point *blockage = target->blockage_seen ? &target->blocked_position : NULL;
            if (!Target_FindRoute(target->model,(Point){input.pose.x_mm, input.pose.y_mm},Target_StopPoint(target->model,target->face),
                           BodyClearanceMm(),blockage,&target->route)) {
                Fail(target,TARGET_BLOCKED);
            } else {
                target->route_index = 0;
                target->servo_deg = 0;
                target->servo_since_ms = input.now_ms;
                ResetMovementTimers(target,input.now_ms);
                target->phase = TARGET_MOVE;
            }
        }
        break;
    case TARGET_MOVE:
        UpdateMovement(target,input,&output);
        break;
    case TARGET_ALIGN:
        UpdateAlignment(target,input,&output);
        break;
    case TARGET_FIRE:
        UpdateMarking(target,input,&output);
        break;
    case TARGET_NEXT:
        if (target->emitted_mask == 0x0fu) {
            target->phase = TARGET_DONE;
        } else {
            target->face = (target->face+1u)%4u;
            target->replans = 0;
            target->phase = TARGET_PLAN;
        }
        break;
    case TARGET_DONE:
    case TARGET_FAILED:
        break;
    }
    output.servo_deg = target->servo_deg;
    return output;
}
