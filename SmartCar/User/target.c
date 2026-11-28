/*
 * 处理舵机扫描、矩形拟合、绕行和四面标记流程。上层负责执行器及安全联锁。
 * app 每 10 ms 调用，debug 透传模型与原始样本。观察拟合内点、路线、面位图与失败原因。
 */
#include "target.h"
#include <math.h>
#include <float.h>
#include <stddef.h>

static Point Add(Point a, Point b) { return (Point){a.x_mm + b.x_mm, a.y_mm + b.y_mm}; }
static Point Sub(Point a, Point b) { return (Point){a.x_mm - b.x_mm, a.y_mm - b.y_mm}; }
static Point Scale(Point p, float scale) { return (Point){p.x_mm * scale, p.y_mm * scale}; }
static float Dot(Point a, Point b) { return a.x_mm * b.x_mm + a.y_mm * b.y_mm; }
static float Norm(Point p) { return hypotf(p.x_mm, p.y_mm); }
static float Radians(float degrees) { return degrees * (CAR_PI / 180.0f); }
static float AngleError(float target, float current) { return remainderf(target - current, 2 * CAR_PI); }
static Point Direction(float yaw) { return (Point){cosf(yaw), sinf(yaw)}; }
static Point Left(Point p) { return (Point){-p.y_mm, p.x_mm}; }
static Point At(CarPose pose) { return (Point){pose.x_mm, pose.y_mm}; }
static Point Local(Point p, Point x_axis) { return (Point){Dot(p, x_axis), Dot(p, Left(x_axis))}; }
static Point World(Point p, Point x_axis) { return Add(Scale(x_axis,p.x_mm), Scale(Left(x_axis),p.y_mm)); }

static Point Normal(unsigned face)
{
    static const Point normals[4] = {{1,0},{0,1},{-1,0},{0,-1}};
    return normals[face % 4u];
}

static float FaceDepth(unsigned face)
{
    return (face % 2u == 0u ? TARGET_LENGTH_MM : TARGET_WIDTH_MM) * 0.5f;
}

Point Target_FaceCenter(TargetModel model, unsigned face)
{
    return Add(model.center, Scale(World(Normal(face),Direction(model.yaw_rad)),FaceDepth(face)));
}

Point Target_StopPoint(TargetModel model, unsigned face)
{
    return Add(model.center, Scale(World(Normal(face),Direction(model.yaw_rad)),
                                   FaceDepth(face) + TARGET_STANDOFF_MM));
}

/* 回波沿当前舵机角投影。传感器安装点跟随车体朝向，舵机角为正时朝左。 */
TargetObservation Target_Observe(CarPose pose, int16_t angle_deg, float distance_mm)
{
    Point origin = Add(At(pose), Scale(Direction(pose.heading_rad), CAR_SENSOR_FORWARD_MM));
    Point ray = Direction(pose.heading_rad + Radians((float)angle_deg));
    return (TargetObservation){origin, ray, Add(origin, Scale(ray,distance_mm)), distance_mm};
}

static bool Slab(float start, float delta, float half, float *enter, float *leave)
{
    if (fabsf(delta) < 0.00001f) {
        return fabsf(start) <= half;
    }
    float a = (-half - start) / delta;
    float b = (half - start) / delta;
    *enter = fmaxf(*enter, fminf(a,b));
    *leave = fminf(*leave, fmaxf(a,b));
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
    Point axis = Direction(model.yaw_rad);
    Point origin = Local(Sub(sample.origin, model.center), axis);
    Point direction = Local(sample.direction, axis);
    *range_mm = 0;
    return Intersects(origin, direction, TARGET_LENGTH_MM * 0.5f, TARGET_WIDTH_MM * 0.5f,
                      range_mm, TARGET_MAX_SCAN_MM + TARGET_INLIER_MM);
}

static void Score(TargetModel *model, const TargetObservation *points, unsigned count,
                  unsigned minimum_inliers, float minimum_span)
{
    Point axis = Direction(model->yaw_rad);
    Point low = {FLT_MAX, FLT_MAX}, high = {-FLT_MAX, -FLT_MAX};
    float sum = 0;
    unsigned good = 0;
    for (unsigned i = 0; i < count; ++i) {
        Point origin = Local(Sub(points[i].origin, model->center), axis);
        Point ray = Local(points[i].direction, axis);
        float expected = 0;
        /* 给射束留出边缘余量。估计依据是可见的近面以及回波距离。 */
        if (!Intersects(origin, ray, TARGET_LENGTH_MM * 0.5f + 6,
                        TARGET_WIDTH_MM * 0.5f + 6, &expected, TARGET_MAX_SCAN_MM)) {
            continue;
        }
        float error = fabsf(expected + 5.0f - points[i].distance_mm);
        if (error > TARGET_INLIER_MM) {
            continue;
        }
        Point hit = Local(points[i].hit, axis);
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

static TargetModel Candidate(const Target *target, unsigned anchor, unsigned face, float yaw)
{
    Point axis = Direction(yaw);
    Point normal = Normal(face), tangent = Left(normal);
    Point point = Local(target->observations[anchor].hit, axis);
    Point origin = Local(target->observations[anchor].origin, axis);
    TargetModel model = {.yaw_rad=yaw};
    if (Dot(Sub(origin,point),normal) <= 0) {
        return model;
    }
    float plane = Dot(point,normal);
    float left = Dot(point,tangent), right = left;
    for (unsigned i = 0; i < target->count; ++i) {
        Point other = Local(target->observations[i].hit,axis);
        if (fabsf(Dot(other,normal)-plane) <= TARGET_INLIER_MM * 0.5f &&
            fabsf(Dot(Sub(other,point),tangent)) <= 2 * FaceDepth(face+1u) + TARGET_INLIER_MM) {
            left = fminf(left, Dot(other,tangent));
            right = fmaxf(right, Dot(other,tangent));
        }
    }
    Point center = Add(Scale(normal,plane-FaceDepth(face)), Scale(tangent,(left+right)*0.5f));
    model.center = World(center,axis);
    Score(&model,target->observations,target->count,TARGET_MIN_INLIERS,TARGET_MIN_SPAN_MM);
    return model;
}

void Target_FitBegin(Target *target)
{
    target->fit_candidate = 0;
    target->fit_valid = false;
    target->best = (TargetModel){.error_mm = FLT_MAX};
}

/* 每次仅检查有限候选，保证拟合期间主循环仍然处理停车和串口。 */
bool Target_FitStep(Target *target, unsigned budget)
{
    enum { YAW_STEP_DEG = 5, ANGLES = 180 / YAW_STEP_DEG, FACES = 4, LOCAL_CASES = 125 };
    unsigned total = target->refine ? LOCAL_CASES : target->count * ANGLES * FACES;
    if (target->count < (target->refine ? TARGET_MIN_ALIGN_RETURNS : TARGET_MIN_INLIERS)) {
        return true;
    }
    for (; budget != 0u && target->fit_candidate < total; --budget, ++target->fit_candidate) {
        unsigned index = target->fit_candidate;
        TargetModel candidate;
        if (target->refine) {
            candidate = target->model;
            candidate.center.x_mm += 10.0f * (float)((int)(index % 5u) - 2);
            candidate.center.y_mm += 10.0f * (float)((int)((index / 5u) % 5u) - 2);
            candidate.yaw_rad += Radians(3.0f * (float)((int)(index / 25u) - 2));
            Score(&candidate,target->observations,target->count,TARGET_MIN_ALIGN_RETURNS,24);
            candidate.error_mm += 0.09f * Norm(Sub(candidate.center, target->model.center));
        } else {
            unsigned anchor = index / (ANGLES * FACES);
            unsigned face = index % FACES;
            float yaw = Radians((float)(((index / FACES) % ANGLES) * YAW_STEP_DEG));
            candidate = Candidate(target, anchor, face, yaw);
        }
        if (candidate.inliers != 0u && (candidate.inliers > target->best.inliers ||
            (candidate.inliers == target->best.inliers && candidate.error_mm < target->best.error_mm))) {
            target->best = candidate;
            target->fit_valid = true;
        }
    }
    return target->fit_candidate >= total;
}

/* 将车体最大转动半径和净空加入矩形。线段碰到边界也视为需要重新规划。 */
bool Target_SegmentClear(TargetModel model, Point start, Point end, float margin_mm)
{
    Point x_axis = Direction(model.yaw_rad);
    Point origin = Local(Sub(start,model.center),x_axis);
    Point delta = Local(Sub(end,start),x_axis);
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
    Point leg = Sub(end,start);
    float squared_length = Dot(leg,leg);
    float along = squared_length > 0
        ? Car_Clamp(Dot(Sub(*blockage,start),leg)/squared_length,0,1) : 0;
    Point nearest = Add(start,Scale(leg,along));
    return Norm(Sub(nearest,*blockage)) > margin_mm + TARGET_BLOCKAGE_ALLOWANCE_MM;
}

static bool FindRoute(TargetModel model, Point start, Point goal, float margin_mm,
                      const Point *blockage, TargetRoute *route)
{
    enum { NODE_START=0, NODE_GOAL=1, RECT_NODES=6, MAX_NODES=10 };
    unsigned node_count = blockage == NULL ? RECT_NODES : MAX_NODES;
    Point nodes[MAX_NODES] = {start, goal};
    float distance[MAX_NODES] = {0};
    int parent[MAX_NODES];
    bool closed[MAX_NODES] = {false};
    for (unsigned i = 0; i < node_count; ++i) {
        if (i != NODE_START) {
            distance[i] = FLT_MAX;
        }
        parent[i] = -1;
    }
    Point axis = Direction(model.yaw_rad);
    float half_x = TARGET_LENGTH_MM * 0.5f + margin_mm + TARGET_CORNER_BUFFER_MM;
    float half_y = TARGET_WIDTH_MM * 0.5f + margin_mm + TARGET_CORNER_BUFFER_MM;
    for (unsigned i = 0; i < 4; ++i) {
        Point corner = {(i & 1u) != 0u ? half_x : -half_x, (i & 2u) != 0u ? half_y : -half_y};
        nodes[2u+i] = Add(model.center,World(corner,axis));
        if (blockage != NULL) {
            float extent = margin_mm + TARGET_BLOCKAGE_ALLOWANCE_MM + TARGET_CORNER_BUFFER_MM;
            Point offset = {(i & 1u) != 0u ? extent : -extent, (i & 2u) != 0u ? extent : -extent};
            nodes[RECT_NODES+i] = Add(*blockage,World(offset,axis));
        }
    }
    for (unsigned iteration = 0; iteration < node_count; ++iteration) {
        int current = -1;
        for (unsigned i = 0; i < node_count; ++i) {
            if (!closed[i] && distance[i] < FLT_MAX && (current < 0 || distance[i] < distance[current])) {
                current = (int)i;
            }
        }
        if (current < 0 || current == NODE_GOAL) {
            break;
        }
        closed[current] = true;
        for (unsigned i = 1; i < node_count; ++i) {
            if (!closed[i] && RouteLegClear(model,nodes[current],nodes[i],margin_mm,blockage)) {
                float via = distance[current] + Norm(Sub(nodes[i],nodes[current]));
                if (via < distance[i]) {
                    distance[i] = via;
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

bool Target_FindRoute(TargetModel model, Point start, Point goal, float margin_mm, TargetRoute *route)
{
    return FindRoute(model,start,goal,margin_mm,NULL,route);
}

static float Margin(void)
{
    return hypotf(CAR_BODY_HALF_LENGTH_MM,CAR_BODY_HALF_WIDTH_MM) + TARGET_CLEARANCE_MM;
}

static void BeginSweep(Target *target, uint32_t now, bool refine, bool fine)
{
    target->count = target->samples = target->valid_samples = 0;
    target->refine = refine;
    target->sweep_started = false;
    target->servo_deg = refine ? -32 : SCAN_MIN_DEG;
    target->scan_end_deg = refine ? 32 : SCAN_MAX_DEG;
    target->scan_step_deg = fine ? SCAN_FINE_STEP_DEG : SCAN_COARSE_STEP_DEG;
    target->servo_since_ms = now;
    target->phase = TARGET_SCAN;
}

void Target_Start(Target *target, uint32_t now_ms, bool scan_only, bool dry_run)
{
    *target = (Target){.started_ms=now_ms, .scan_only=scan_only, .dry_run=dry_run};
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
    target->sample = input.range;
    target->last_sequence = input.range.sequence;
    ++target->sample_number;
    if (input.range.state == RANGE_VALID && input.range.distance_mm >= TARGET_MIN_SCAN_MM &&
        input.range.distance_mm <= TARGET_MAX_SCAN_MM) {
        target->samples_mm[target->valid_samples++] = input.range.distance_mm;
    }
    if (++target->samples < SCAN_REPEATS) {
        return;
    }
    if (target->valid_samples >= 2u && target->count < SCAN_CAPACITY) {
        float distance = (float)Median(target->samples_mm,target->valid_samples);
        target->observations[target->count++] = Target_Observe(input.pose,target->servo_deg,distance);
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
    target->model_valid = true;
    if (target->scan_only) {
        target->phase = TARGET_DONE;
        return;
    }
    if (target->refine) {
        target->orient_done = false;
        target->verifying = true;
        target->phase = TARGET_ALIGN;
        target->phase_ms = input.now_ms;
        return;
    }
    float shortest = FLT_MAX;
    for (unsigned face = 0; face < 4; ++face) {
        float distance = Norm(Sub(Target_StopPoint(target->model,face),At(input.pose)));
        if (distance < shortest) {
            shortest = distance;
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

static void Turn(TargetOutput *output, float error)
{
    float duty = Car_Clamp(fabsf(error)*22.0f, 9.0f, CAR_TARGET_TURN_DUTY);
    duty = copysignf(duty,error);
    output->duty = (WheelDuty){-duty,duty};
    output->move = true;
}

static void StartMotionPhase(Target *target, uint32_t now)
{
    target->orient_done = false;
    target->phase_ms = target->motion_ms = now;
    target->last_remaining_mm = FLT_MAX;
}

static void Move(Target *target, TargetInput input, TargetOutput *output)
{
    Point here = At(input.pose), goal = target->route.waypoint[target->route_index];
    Point delta = Sub(goal,here);
    float remaining = Norm(delta);
    const Point *blockage = target->blockage_seen ? &target->blocked_position : NULL;
    if (!RouteLegClear(target->model,here,goal,Margin(),blockage)) {
        Fail(target,TARGET_BLOCKED);
        return;
    }
    if (remaining <= TARGET_POSITION_TOL_MM) {
        if (input.stopped) {
            StartMotionPhase(target,input.now_ms);
            if (++target->route_index >= target->route.count) {
                target->phase = TARGET_ALIGN;
                target->verifying = false;
            }
        }
        return;
    }
    if (Car_Due(input.now_ms,target->phase_ms,TARGET_MOVE_TIMEOUT_MS)) {
        Fail(target,TARGET_MOTION_ERROR);
        return;
    }
    if (!ForwardFrame(target,input)) {
        return;
    }
    float error = AngleError(atan2f(delta.y_mm,delta.x_mm),input.pose.heading_rad);
    if (fabsf(error) > CAR_MOVE_HEADING_LIMIT_RAD) {
        Turn(output,error);
        return;
    }
    if (input.range.state == RANGE_VALID && input.range.distance_mm <= TARGET_MOVE_STOP_MM) {
        /* 先停车。只有把新观测的阻挡点纳入净空检查后才重走。 */
        Point hit = Target_Observe(input.pose,0,input.range.distance_mm).hit;
        if (target->replans++ >= TARGET_MAX_REPLANS ||
            (target->blockage_seen && Norm(Sub(hit,target->blocked_position)) > TARGET_INLIER_MM)) {
            Fail(target,TARGET_BLOCKED);
        } else {
            target->blocked_position = hit;
            target->blockage_seen = true;
            target->phase = TARGET_PLAN;
        }
        return;
    }
    if (remaining < target->last_remaining_mm - 2.0f) {
        target->last_remaining_mm = remaining;
        target->motion_ms = input.now_ms;
    }
    if (Car_Due(input.now_ms,target->motion_ms,1100u)) {
        Fail(target,TARGET_MOTION_ERROR);
        return;
    }
    float base = Car_Clamp(remaining*0.35f,10.0f,CAR_TARGET_DRIVE_DUTY);
    float steer = Car_Clamp(-error*22.0f,-6.0f,6.0f);
    output->duty = (WheelDuty){base+steer,base-steer};
    output->move = true;
}

static float MarkHeading(const Target *target, TargetInput input)
{
    Point delta = Sub(Target_FaceCenter(target->model,target->face), At(input.pose));
    float radius = Norm(delta);
    float lateral = asinf(Car_Clamp(CAR_LASER_LEFT_MM/fmaxf(radius,1.0f),-0.8f,0.8f));
    return atan2f(delta.y_mm,delta.x_mm) - Radians(input.optical_offset_deg) - lateral;
}

static void Align(Target *target, TargetInput input, TargetOutput *output)
{
    if (!Target_SegmentClear(target->model,At(input.pose),At(input.pose),Margin())) {
        Fail(target,TARGET_BLOCKED);
        return;
    }
    if (Car_Due(input.now_ms,target->phase_ms,TARGET_MOVE_TIMEOUT_MS)) {
        Fail(target,TARGET_MOTION_ERROR);
        return;
    }
    float error = AngleError(MarkHeading(target,input),input.pose.heading_rad);
    if (fabsf(error) > CAR_HEADING_TOL_RAD) {
        Turn(output,error);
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
    float expected;
    Point normal = World(Normal(target->face),Direction(target->model.yaw_rad));
    Point from_face = Sub(At(input.pose),Target_FaceCenter(target->model,target->face));
    bool facing_selected_side = Dot(from_face,normal) > TARGET_STANDOFF_MM * 0.65f &&
        fabsf(Dot(from_face,Left(normal))) < FaceDepth(target->face+1u);
    TargetObservation forward = Target_Observe(input.pose,0,input.range.distance_mm);
    if (!facing_selected_side || input.range.state != RANGE_VALID || !ModelRange(target->model,forward,&expected) ||
        fabsf(expected-(float)input.range.distance_mm) > TARGET_INLIER_MM * 1.5f) {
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

static void Mark(Target *target, TargetInput input, TargetOutput *output)
{
    uint8_t face = (uint8_t)(1u << target->face);
    if (!input.stopped || (!target->dry_run && !input.optical_allowed) ||
        (target->visited_mask & face) != 0u) {
        Fail(target,TARGET_INTERLOCK);
        return;
    }
    if (!target->mark_started) {
        target->mark_ms = input.now_ms;
        target->mark_started = true;
    }
    if (!Car_Due(input.now_ms,target->mark_ms,MARK_DURATION_MS)) {
        output->mark = !target->dry_run;
        output->buzz = !target->dry_run;
        return;
    }
    target->visited_mask |= face;
    if (!target->dry_run) {
        target->emitted_mask |= face;
    }
    target->phase = TARGET_NEXT;
}

/* 不直接访问 GPIO。所有移动、蜂鸣和光源请求都在 app 中再次核对。 */
TargetOutput Target_Update(Target *target, TargetInput input)
{
    TargetOutput output = {0};
    if (target->phase == TARGET_DONE || target->phase == TARGET_FAILED) {
        return output;
    }
    if (Car_Due(input.now_ms,target->started_ms,PROBE_TIMEOUT_MS)) {
        Fail(target,TARGET_TIMEOUT);
        return output;
    }
    if (!target->scan_only && !input.motion_allowed) {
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
            if (!FindRoute(target->model,At(input.pose),Target_StopPoint(target->model,target->face),
                           Margin(),blockage,&target->route)) {
                Fail(target,TARGET_BLOCKED);
            } else {
                target->route_index = 0;
                target->servo_deg = 0;
                target->servo_since_ms = input.now_ms;
                StartMotionPhase(target,input.now_ms);
                target->phase = TARGET_MOVE;
            }
        }
        break;
    case TARGET_MOVE:
        Move(target,input,&output);
        break;
    case TARGET_ALIGN:
        Align(target,input,&output);
        break;
    case TARGET_FIRE:
        Mark(target,input,&output);
        break;
    case TARGET_NEXT:
        if (target->visited_mask == 0x0fu) {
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

const char *Target_PhaseName(TargetPhase phase)
{
    static const char *const names[] = {"SCAN","IDENTIFY","PLAN","MOVE","ALIGN","FIRE","NEXT","DONE","FAILED"};
    return (unsigned)phase < sizeof names / sizeof names[0] ? names[phase] : "FAILED";
}

const char *Target_FailureName(TargetFailure failure)
{
    static const char *const names[] = {"NONE","TIMEOUT","WEAK_SCAN","BLOCKED","MOTION_ERROR","INTERLOCK"};
    return (unsigned)failure < sizeof names / sizeof names[0] ? names[failure] : "INTERLOCK";
}
