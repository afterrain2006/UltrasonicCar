/*
 * 处理舵机扫描、矩形拟合、绕行和四面标记流程。上层负责执行器及安全联锁。
 * app 每 10 ms 调用。用 SWD 观察命中的观测点、拟合内点、路径、已完成面和失败原因。
 */
#include "target.h"
#include <math.h>
#include <float.h>
#include <stddef.h>

typedef struct {
    uint8_t valid, face, passes, obs_count;
    float exp_t_mid, t_left, t_right, t_mid;
    float n_floor, n_mid, raw_slope_deg, corr_deg, rms;
    float side_heading_deg, fire_heading_deg, fire_shift_mm;
} TargetFaceLog;

static volatile TargetFaceLog target_face_log[4];
static uint8_t target_face_log_count;
static uint8_t target_current_passes;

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

static float FaceWidthMm(unsigned face)
{
    return (float)(face % 2u == 0u ? TARGET_WIDTH_MM : TARGET_LENGTH_MM);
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

static void ScoreCandidate(TargetModel *model, const TargetObservation *points, unsigned count,
                  unsigned minimum_inliers, float minimum_span, float hx_margin_mm, float hy_margin_mm, unsigned ratio_den)
{
    Point axis = UnitVectorAtAngle(model->yaw_rad);
    Point low = {FLT_MAX, FLT_MAX}, high = {-FLT_MAX, -FLT_MAX};
    float sum = 0;
    unsigned good = 0;
    for (unsigned i = 0; i < count; ++i) {
        Point origin = ToTargetAxes(SubtractPoints(points[i].origin, model->center), axis);
        Point ray = ToTargetAxes(points[i].direction, axis);
        float expected_range_mm = 0;
        /* 给射束留出边缘余量：局部复扫只沿当前面切向放宽波束角展宽，不改变法向深度基准。 */
        if (!Intersects(origin, ray, TARGET_LENGTH_MM * 0.5f + hx_margin_mm,
                        TARGET_WIDTH_MM * 0.5f + hy_margin_mm, &expected_range_mm, TARGET_MAX_SCAN_MM)) {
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
    if (good < minimum_inliers || good * ratio_den < count ||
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
    /* 沿法线的投影决定近面位置；收集整个同平面回波带的左右极值取对称中点，
     * 避免 HC-SR04 ±15° 波束展宽时把 150 mm 盒体滑偏到回波带一侧（实车曾造成 5.5 cm 偏心与 10° 偏倾）。 */
    float face_offset_mm = DotProduct(point,normal);
    float tangent_min_mm = DotProduct(point,tangent);
    float tangent_max_mm = tangent_min_mm;
    for (unsigned i = 0; i < target->count; ++i) {
        Point other = ToTargetAxes(target->observations[i].hit,axis);
        if (fabsf(DotProduct(other,normal)-face_offset_mm) <= TARGET_INLIER_MM * 1.2f) {
            tangent_min_mm = fminf(tangent_min_mm, DotProduct(other,tangent));
            tangent_max_mm = fmaxf(tangent_max_mm, DotProduct(other,tangent));
        }
    }
    /* 从近面向内退半个边长，就得到目标中心在法线方向上的位置。 */
    float center_normal_mm = face_offset_mm - FaceHalfDepthMm(face);
    float center_tangent_mm = (tangent_min_mm + tangent_max_mm) * 0.5f;
    /* 任务书约束障碍物与引导线夹角 70°~110°（偏法向 ±20°）；放宽至 ±35°(cos>=0.82) 拒绝离谱斜框伪拟合。 */
    Point face_pt = AddPoints(ScaleVector(normal,face_offset_mm), ScaleVector(tangent,center_tangent_mm));
    Point to_origin = SubtractPoints(origin, face_pt);
    float to_origin_len = VectorLengthMm(to_origin);
    if (to_origin_len < 1.0f || DotProduct(to_origin, normal) < 0.82f * to_origin_len) {
        return model;
    }
    Point center = AddPoints(ScaleVector(normal,center_normal_mm), ScaleVector(tangent,center_tangent_mm));
    model.center = FromTargetAxes(center,axis);
    /* 全局拟合同样仅沿当前候选面切向放宽波束角展宽，法向深度保持基准 6 mm，不混淆长面/窄面；
     * 实测 HC-SR04 ±12° 波束在箱角会产生弧形边缘回波，采用 1/3 内点率且维持 >=6 内点与 >=66 mm 跨度。 */
    float hx_m = (face % 2u == 0u) ? 6.0f : 22.0f;
    float hy_m = (face % 2u == 0u) ? 22.0f : 6.0f;
    ScoreCandidate(&model,target->observations,target->count,TARGET_MIN_INLIERS,TARGET_MIN_SPAN_MM,hx_m,hy_m,3u);
    return model;
}

static float MedianFloat(float *values, unsigned count)
{
    for (unsigned i = 1u; i < count; ++i) {
        float value = values[i];
        unsigned slot = i;
        while (slot != 0u && values[slot - 1u] > value) {
            values[slot] = values[slot - 1u];
            --slot;
        }
        values[slot] = value;
    }
    return count == 0u ? 0.0f : values[count / 2u];
}

void Target_FitBegin(Target *target)
{
    /* 剔除纸盒后方的远距背景杂波；局部复扫收紧至 d3 + 60 mm，防止把后退的相邻下一面也卷进当前面。 */
    if (target->count >= 5u) {
        float d1 = FLT_MAX, d2 = FLT_MAX, d3 = FLT_MAX;
        for (unsigned i = 0; i < target->count; ++i) {
            float d = target->observations[i].distance_mm;
            if (d < d1) {
                d3 = d2; d2 = d1; d1 = d;
            } else if (d < d2) {
                d3 = d2; d2 = d;
            } else if (d < d3) {
                d3 = d;
            }
        }
        float max_near_mm = d3 + (target->refine ? 60.0f : 95.0f);
        unsigned kept = 0u;
        for (unsigned i = 0; i < target->count; ++i) {
            if (target->observations[i].distance_mm <= max_near_mm) {
                target->observations[kept++] = target->observations[i];
            }
        }
        if (kept >= TARGET_MIN_ALIGN_RETURNS) {
            target->count = kept;
        }
    }
    target->refine_anchor = target->model;
    /* 局部复扫只取最靠近车头的前表面（法向投影第 80% 分位以内 28 mm），彻底剔除后退的相邻侧面回波，
     * 防止相邻下一面把当前面靶心往右拽偏（消除 2->3->4 面滚雪球式右偏）。 */
    if (target->refine && target->count >= TARGET_MIN_ALIGN_RETURNS) {
        Point axis = UnitVectorAtAngle(target->model.yaw_rad);
        Point normal = FromTargetAxes(FaceNormal(target->face), axis);
        Point tangent = RotateLeft90(normal);
        Point prev_fc = Target_FaceCenter(target->model, target->face);
        float prev_t = DotProduct(prev_fc, tangent);
        float normal_proj[SCAN_CAPACITY];
        unsigned n = target->count <= SCAN_CAPACITY ? target->count : SCAN_CAPACITY;
        for (unsigned i = 0u; i < n; ++i) {
            normal_proj[i] = DotProduct(target->observations[i].hit, normal);
        }
        for (unsigned i = 1u; i < n; ++i) {
            float val = normal_proj[i];
            unsigned slot = i;
            while (slot != 0u && normal_proj[slot - 1u] > val) {
                normal_proj[slot] = normal_proj[slot - 1u];
                --slot;
            }
            normal_proj[slot] = val;
        }
        /* normal 指向车头外侧，数值最大的是最靠前的待扫面，取 80% 分位抗单帧近距噪声。 */
        float n_front = normal_proj[(n * 4u) / 5u];
        float front_ns[SCAN_CAPACITY];
        unsigned fm = 0u;
        float t_min = FLT_MAX, t_max = -FLT_MAX;
        for (unsigned i = 0u; i < n; ++i) {
            Point hit = target->observations[i].hit;
            float nv = DotProduct(hit, normal);
            if (nv >= n_front - 28.0f) {
                front_ns[fm++] = nv;
                float t_val = DotProduct(hit, tangent);
                t_min = fminf(t_min, t_val);
                t_max = fmaxf(t_max, t_val);
            }
        }
        if (fm >= 2u && t_min <= t_max) {
            float face_n = MedianFloat(front_ns, fm);
            float face_t = Car_Clamp((t_min + t_max) * 0.5f, prev_t - 75.0f, prev_t + 75.0f);
            Point face_center = AddPoints(ScaleVector(normal, face_n), ScaleVector(tangent, face_t));
            target->refine_anchor.center = SubtractPoints(face_center, ScaleVector(normal, FaceHalfDepthMm(target->face)));
        }
    }
    target->fit_candidate = 0;
    target->fit_valid = false;
    target->best = (TargetModel){.error_mm = FLT_MAX};
}

/* 每次仅检查有限候选，拟合分多轮完成，主循环可以持续检查停车和故障。 */
bool Target_FitStep(Target *target, unsigned budget)
{
    enum { YAW_STEP_DEG = 5, ANGLES = 180 / YAW_STEP_DEG, FACES = 4,
           LOCAL_NARROW_CASES = 75, LOCAL_LONG_CASES = 325 };
    bool narrow_refine = target->refine && (target->face % 2u == 0u);
    unsigned candidate_count = target->count * ANGLES * FACES;
    unsigned minimum_returns = TARGET_MIN_INLIERS;
    if (target->refine) {
        /* 50 mm 窄面复扫：编码器转向已准，将偏航收紧到 ±8°(5×3×5) 防止 5 cm 噪声把车拧斜；
         * 150 mm 长面复扫：法向 ±18 mm、切向 ±12 mm、偏航 ±24°(5×5×13) 彻底清零累积偏角。 */
        candidate_count = narrow_refine ? LOCAL_NARROW_CASES : LOCAL_LONG_CASES;
        minimum_returns = TARGET_MIN_ALIGN_RETURNS;
    }
    if (target->count < minimum_returns) {
        return true;
    }
    Point refine_axis = UnitVectorAtAngle(target->refine_anchor.yaw_rad);
    Point refine_normal = FromTargetAxes(FaceNormal(target->face), refine_axis);
    Point refine_tangent = RotateLeft90(refine_normal);
    for (; budget != 0u && target->fit_candidate < candidate_count; --budget, ++target->fit_candidate) {
        unsigned index = target->fit_candidate;
        TargetModel candidate;
        if (target->refine) {
            float dn_mm, dt_mm, dyaw_deg;
            if (narrow_refine) {
                dn_mm = 6.0f * (float)((int)(index % 5u) - 2);
                dt_mm = 8.0f * (float)((int)((index / 5u) % 3u) - 1);
                dyaw_deg = 4.0f * (float)((int)(index / 15u) - 2);
            } else {
                dn_mm = 9.0f * (float)((int)(index % 5u) - 2);
                dt_mm = 6.0f * (float)((int)((index / 5u) % 5u) - 2);
                dyaw_deg = 4.0f * (float)((int)(index / 25u) - 6);
            }
            candidate = target->refine_anchor;
            candidate.center = AddPoints(candidate.center,
                                         AddPoints(ScaleVector(refine_normal, dn_mm),
                                                   ScaleVector(refine_tangent, dt_mm)));
            candidate.yaw_rad += DegreesToRadians(dyaw_deg);
            float hx_m = narrow_refine ? 6.0f : 22.0f;
            float hy_m = narrow_refine ? 22.0f : 6.0f;
            ScoreCandidate(&candidate,target->observations,target->count,TARGET_MIN_ALIGN_RETURNS,20.0f,hx_m,hy_m,3u);
            if (candidate.inliers != 0u) {
                /* 局部复扫采用 MSAC 截断总代价：既能靠多内点拉正 20° L 形歪角，又绝不被窄面波束边缘的单个伪内点带偏 28°。 */
                float msac = ((float)candidate.inliers * candidate.error_mm +
                              (float)(target->count - candidate.inliers) * (float)TARGET_INLIER_MM) /
                             (float)target->count;
                candidate.error_mm = msac + 0.08f * fabsf(dt_mm) + 0.04f * fabsf(dn_mm) +
                                     (narrow_refine ? 0.22f * fabsf(dyaw_deg) : 0.03f * fabsf(dyaw_deg));
            }
        } else {
            unsigned anchor = index / (ANGLES * FACES);
            unsigned face = index % FACES;
            float yaw = DegreesToRadians((float)(((index / FACES) % ANGLES) * YAW_STEP_DEG));
            candidate = BuildCandidate(target, anchor, face, yaw);
        }
        bool better = false;
        if (candidate.inliers != 0u) {
            if (target->refine) {
                better = !target->fit_valid || candidate.error_mm < target->best.error_mm;
            } else {
                better = candidate.inliers > target->best.inliers ||
                         (candidate.inliers == target->best.inliers && candidate.error_mm < target->best.error_mm);
            }
        }
        if (better) {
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

static float AlignClearanceMm(void)
{
    /* 驱动轴心距车头约 65 mm、车尾约 85 mm、半宽 80 mm，留至 112 mm 兼顾安全与近距复扫容错。 */
    return 112.0f;
}

static void SetServoTarget(Target *target, int16_t angle_deg, uint32_t now_ms)
{
    if (target->servo_deg != angle_deg) {
        target->servo_prev_deg = target->servo_deg;
        target->servo_deg = angle_deg;
        target->servo_since_ms = now_ms;
    }
}

static void BeginSweep(Target *target, uint32_t now_ms, bool refine, bool fine)
{
    target->count = target->samples = target->valid_samples = 0;
    target->refine = refine;
    target->sweep_started = false;
    target->servo_prev_deg = target->servo_deg;
    /* 后 3 面局部复扫覆盖 ±48°（25 点约 3.5 s），足以捕获偏斜时的 L 形相邻侧面来拉正姿态。 */
    target->servo_deg = refine ? -48 : SCAN_MIN_DEG;
    target->scan_end_deg = refine ? 48 : SCAN_MAX_DEG;
    target->scan_step_deg = fine ? SCAN_FINE_STEP_DEG : SCAN_COARSE_STEP_DEG;
    target->servo_since_ms = now_ms;
    target->phase = TARGET_SCAN;
}

void Target_Start(Target *target, uint32_t now_ms)
{
    *target = (Target){.started_ms=now_ms};
    for (unsigned i = 0u; i < 4u; ++i) {
        target_face_log[i] = (TargetFaceLog){0};
    }
    target_face_log_count = 0u;
    target_current_passes = 0u;
    BeginSweep(target, now_ms, false, false);
}

static void Fail(Target *target, TargetFailure failure)
{
    target->failure = failure;
    target->phase = TARGET_FAILED;
}

static bool TimelyFrame(const Target *target, TargetInput input)
{
    int16_t delta_deg = (int16_t)(target->servo_deg - target->servo_prev_deg);
    if (delta_deg < 0) {
        delta_deg = (int16_t)(-delta_deg);
    }
    int32_t settle_ms = delta_deg <= 12 ? 65 : (SERVO_SETTLE_MS + SERVO_PERIOD_MS);
    return input.range.sequence != 0u && input.range.sequence != target->last_sequence &&
           input.range.angle_deg == target->servo_deg &&
           (int32_t)(input.range.trigger_ms - target->servo_since_ms) >= settle_ms;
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
    ++target->samples;
    /* 连续 2 帧一致有效或均无回波时提前结束本角度采样，缩短首面姿态扫描耗时同时保持抗单帧毛刺。 */
    if (target->samples == 2u) {
        if (target->valid_samples == 0u) {
            target->samples = SCAN_REPEATS;
        } else if (target->valid_samples == 2u) {
            uint32_t diff = target->samples_mm[0] > target->samples_mm[1]
                            ? target->samples_mm[0] - target->samples_mm[1]
                            : target->samples_mm[1] - target->samples_mm[0];
            if (diff <= 35u) {
                target->samples = SCAN_REPEATS;
            }
        }
    }
    if (target->samples < SCAN_REPEATS) {
        return;
    }
    if (target->valid_samples >= 2u && target->count < SCAN_CAPACITY) {
        float distance_mm = (float)Median(target->samples_mm,target->valid_samples);
        target->observations[target->count++] = Target_Observe(input.pose,target->servo_deg,distance_mm);
    }
    target->samples = target->valid_samples = 0;
    if (target->servo_deg < target->scan_end_deg) {
        int16_t next = (int16_t)(target->servo_deg+target->scan_step_deg);
        SetServoTarget(target, next > target->scan_end_deg ? target->scan_end_deg : next, input.now_ms);
    } else {
        Target_FitBegin(target);
        SetServoTarget(target, 0, input.now_ms);
        target->phase = TARGET_IDENTIFY;
    }
}

/* 去除首面两端受波束角展宽污染的边角点，用中间平坦段直线拟合精修首面平行角（消除 5° 离散网格量化）。 */
static void PolishFrontFaceYaw(Target *target)
{
    Point axis = UnitVectorAtAngle(target->model.yaw_rad);
    Point normal = FromTargetAxes(FaceNormal(target->face), axis);
    Point tangent = RotateLeft90(normal);
    Point face_center = Target_FaceCenter(target->model, target->face);
    float face_n = DotProduct(face_center, normal);
    float face_t = DotProduct(face_center, tangent);
    float half_w = FaceWidthMm(target->face) * 0.5f + 24.0f;

    float ts[SCAN_CAPACITY], ns[SCAN_CAPACITY];
    unsigned m = 0u;
    for (unsigned i = 0u; i < target->count && m < SCAN_CAPACITY; ++i) {
        Point hit = target->observations[i].hit;
        float n_val = DotProduct(hit, normal) - face_n;
        float t_val = DotProduct(hit, tangent) - face_t;
        if (fabsf(n_val) <= 22.0f && fabsf(t_val) <= half_w) {
            ts[m] = t_val;
            ns[m] = n_val;
            ++m;
        }
    }
    if (m < 7u) {
        return;
    }
    for (unsigned i = 1u; i < m; ++i) {
        float tk = ts[i], nk = ns[i];
        unsigned slot = i;
        while (slot != 0u && ts[slot - 1u] > tk) {
            ts[slot] = ts[slot - 1u];
            ns[slot] = ns[slot - 1u];
            --slot;
        }
        ts[slot] = tk;
        ns[slot] = nk;
    }
    unsigned lo = 2u, hi = m - 2u;
    if (hi <= lo + 3u || ts[hi - 1u] - ts[lo] < 50.0f) {
        return;
    }
    float t_sum = 0.0f, n_sum = 0.0f;
    unsigned k = hi - lo;
    for (unsigned i = lo; i < hi; ++i) {
        t_sum += ts[i];
        n_sum += ns[i];
    }
    float t_bar = t_sum / (float)k;
    float n_bar = n_sum / (float)k;
    float s_tt = 0.0f, s_tn = 0.0f;
    for (unsigned i = lo; i < hi; ++i) {
        float dt = ts[i] - t_bar;
        float dn = ns[i] - n_bar;
        s_tt += dt * dt;
        s_tn += dt * dn;
    }
    if (s_tt < 100.0f) {
        return;
    }
    float slope = s_tn / s_tt;
    float err_sq = 0.0f;
    for (unsigned i = lo; i < hi; ++i) {
        float r = (ns[i] - n_bar) - slope * (ts[i] - t_bar);
        err_sq += r * r;
    }
    float rms = sqrtf(err_sq / (float)k);
    if (rms > 8.0f) {
        return;
    }
    /* tangent = RotateLeft90(normal)，n 随 t 增大表示法线向 -tangent 偏转（顺时针），因此角度修正为 -atan(slope)。 */
    float dyaw = Car_Clamp(-atanf(slope), -0.18f, 0.18f);
    target->model.yaw_rad = remainderf(target->model.yaw_rad + dyaw, 2.0f * CAR_PI);
    Point new_normal = FromTargetAxes(FaceNormal(target->face), UnitVectorAtAngle(target->model.yaw_rad));
    target->model.center = SubtractPoints(face_center, ScaleVector(new_normal, FaceHalfDepthMm(target->face)));
}

static void EnterSidePhase(Target *target, SidePassPhase next, uint32_t now_ms)
{
    target->side_phase = next;
    target->phase_ms = now_ms;
    target->motion_ms = now_ms;
    target->last_remaining_mm = FLT_MAX;
}

static void BeginFaceSidePass(Target *target, TargetInput input)
{
    Point here = {input.pose.x_mm, input.pose.y_mm};
    Point normal = FromTargetAxes(FaceNormal(target->face), UnitVectorAtAngle(target->model.yaw_rad));
    Point face_center = Target_FaceCenter(target->model, target->face);
    float normal_dist = DotProduct(SubtractPoints(here, face_center), normal);
    /* 平行方向始终令左侧 (+90°) 朝向靶面（逆时针绕行矩形），舵机 +90° 与左侧激光同向。 */
    target->side_heading_rad = remainderf(atan2f(-normal.y_mm, -normal.x_mm) - CAR_PI * 0.5f, 2.0f * CAR_PI);
    target->side_face_center = face_center;
    target->side_wait_reads = 0u;
    target->side_wait_hits = 0u;
    target->side_need_rescan = false;
    target->side_yaw_rescan_done = false;
    target_current_passes = 0u;
    target->phase = TARGET_ALIGN;
    if (normal_dist < 165.0f || normal_dist > 240.0f) {
        target->side_standoff_target_mm = 200.0f;
        SetServoTarget(target, 0, input.now_ms);
        EnterSidePhase(target, SIDE_ADJUST_STANDOFF, input.now_ms);
    } else {
        SetServoTarget(target, 90, input.now_ms);
        EnterSidePhase(target, SIDE_TURN_PARALLEL, input.now_ms);
    }
}

static void Identify(Target *target, TargetInput input)
{
    if (!Target_FitStep(target,TARGET_FIT_BUDGET)) {
        return;
    }
    if (!target->fit_valid) {
        if (target->refine) {
            if (target->scan_failures++ < 1u) {
                BeginSweep(target, input.now_ms, true, true);
            } else {
                /* 后 3 面复扫重试仍弱时采用重锚定几何继续侧向扫中点，绝不中途放弃整趟任务。 */
                target->scan_failures = 0u;
                target->model = target->refine_anchor;
                BeginFaceSidePass(target, input);
            }
            return;
        }
        if (target->scan_failures++ < SCAN_MAX_RETRIES) {
            BeginSweep(target,input.now_ms,target->refine,true);
        } else {
            Fail(target,TARGET_WEAK_SCAN);
        }
        return;
    }
    target->model = target->best;
    target->scan_failures = 0;
    if (!target->refine) {
        float shortest_mm = FLT_MAX;
        for (unsigned face = 0; face < 4; ++face) {
            float distance_mm = VectorLengthMm(SubtractPoints(Target_StopPoint(target->model,face),(Point){input.pose.x_mm, input.pose.y_mm}));
            if (distance_mm < shortest_mm) {
                shortest_mm = distance_mm;
                target->face = face;
            }
        }
    }
    if (FaceWidthMm(target->face) > 100.0f) {
        PolishFrontFaceYaw(target);
    }
    BeginFaceSidePass(target, input);
}

static bool ForwardFrame(Target *target, TargetInput input)
{
    /* 空旷方向上 HC-SR04 可能返回 TIMEOUT/FAULT，移动阶段允许通过；打靶复验仍显式校验 RANGE_VALID。 */
    return input.range.angle_deg == 0 &&
           (int32_t)(input.range.trigger_ms - target->servo_since_ms) >= SERVO_SETTLE_MS &&
           input.range.state != RANGE_WAITING && input.range.state != RANGE_STALE;
}

static void RequestTurn(TargetOutput *output, float heading_error_rad)
{
    float turn_percent = Car_Clamp(fabsf(heading_error_rad)*20.0f, 8.0f, CAR_TARGET_TURN_DUTY);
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
    float clearance_mm = Target_SegmentClear(target->model,here,here,BodyClearanceMm()) ? BodyClearanceMm() : AlignClearanceMm();
    if (!RouteLegClear(target->model,here,goal,clearance_mm,blockage)) {
        Fail(target,TARGET_BLOCKED);
        return;
    }
    if (remaining_mm <= TARGET_POSITION_TOL_MM) {
        if (input.stopped) {
            ResetMovementTimers(target,input.now_ms);
            if (++target->route_index >= target->route.count) {
                target->phase = TARGET_ALIGN;
                target->verifying = false;
                target->face_verified = false;
                target->scan_failures = 0;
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
        target->motion_ms = input.now_ms;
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
    /* 通用光轴偏移：激光原点 (CAR_LASER_FORWARD_MM, CAR_LASER_LEFT_MM)，光轴相对车体偏角 phi。
     * 光线相对驱动轴心的有符号垂距 p_perp = -x_L*sin(phi) + y_L*cos(phi)。 */
    float offset_rad = DegreesToRadians(input.optical_offset_deg);
    float perp_offset_mm = -CAR_LASER_FORWARD_MM * sinf(offset_rad) + CAR_LASER_LEFT_MM * cosf(offset_rad);
    float lateral_angle_rad = asinf(Car_Clamp(perp_offset_mm / fmaxf(range_to_face_mm, 1.0f), -0.8f, 0.8f));
    return atan2f(delta.y_mm,delta.x_mm) - offset_rad - lateral_angle_rad;
}

static void DriveStraightHold(TargetOutput *output, float base_percent, float heading_error_rad)
{
    float steer_percent = Car_Clamp(-heading_error_rad * 22.0f, -4.0f, 4.0f);
    output->duty = (WheelDuty){base_percent + steer_percent, base_percent - steer_percent};
    output->move = true;
}

static void AppendSideObservation(Target *target, TargetObservation obs)
{
    if (target->count >= SCAN_CAPACITY) {
        /* 满容时原地 2 倍抽稀，确保宽波束长扫永不截断右边界样本。 */
        unsigned dst = 0u;
        for (unsigned i = 0u; i < target->count; i += 2u) {
            target->observations[dst++] = target->observations[i];
        }
        target->count = dst;
    }
    target->observations[target->count++] = obs;
}

static bool FreshSideFrame(const Target *target, TargetInput input)
{
    int32_t settle_ms = target->servo_prev_deg == 90 ? 60 : (SERVO_SETTLE_MS + 80);
    return input.range.sequence != 0u && input.range.sequence != target->last_sequence &&
           input.range.angle_deg == 90 &&
           (int32_t)(input.range.trigger_ms - target->servo_since_ms) >= settle_ms &&
           input.range.state != RANGE_WAITING && input.range.state != RANGE_STALE;
}

/* 当侧向超声波因窄面镜面反射/杂波未能锁定有效回波时，按已知盒体尺寸推算的编码器预期靶心兜底，
 * 避免小车无限制跑飞或整趟中断，同时确保后续绕角仍保持准确几何基准。 */
static void FallbackToExpectedFace(Target *target, TargetInput input)
{
    Point u_x = UnitVectorAtAngle(target->side_heading_rad);
    Point u_y = RotateLeft90(u_x);
    target->side_face_center = AddPoints(target->side_origin,
                                         AddPoints(ScaleVector(u_x, target->side_exp_t_mid),
                                                   ScaleVector(u_y, target->side_exp_n_mid)));
    Point new_normal = ScaleVector(u_y, -1.0f);
    target->model.yaw_rad = remainderf(atan2f(new_normal.y_mm, new_normal.x_mm) -
                                       (float)(target->face % 4u) * (CAR_PI * 0.5f), 2.0f * CAR_PI);
    target->model.center = SubtractPoints(target->side_face_center,
                                          ScaleVector(new_normal, FaceHalfDepthMm(target->face)));
    EnterSidePhase(target, SIDE_CORRECT_YAW, input.now_ms);
}

/* 由侧向 +90° 扫描得到的全幅 (t,n) 回波：先用对称阈值滤除邻面侧墙回波，拟合内区斜率微调平行角，
 * 再以相对拟合直线的对称法向余量 (dn <= 24 mm) 精算左右跳变边与靶心中点，消除进/出阈值不对称误差。 */
static void FinalizeSideScan(Target *target, TargetInput input)
{
    if (target->count < 3u) {
        FallbackToExpectedFace(target, input);
        return;
    }
    Point u_x = UnitVectorAtAngle(target->side_heading_rad);
    Point u_y = RotateLeft90(u_x);
    unsigned n_pts = target->count <= SCAN_CAPACITY ? target->count : SCAN_CAPACITY;
    float ts[SCAN_CAPACITY], ns[SCAN_CAPACITY], n_sort[SCAN_CAPACITY];
    for (unsigned i = 0u; i < n_pts; ++i) {
        Point rel = SubtractPoints(target->observations[i].hit, target->side_origin);
        ts[i] = DotProduct(rel, u_x);
        ns[i] = DotProduct(rel, u_y);
        n_sort[i] = ns[i];
    }
    /* 取第 2 小的法向深度作为最近靶面基准：既抗单帧负向毛刺，又彻底不受前后远墙杂波数量抬高影响。 */
    for (unsigned i = 1u; i < n_pts; ++i) {
        float val = n_sort[i];
        unsigned slot = i;
        while (slot != 0u && n_sort[slot - 1u] > val) {
            n_sort[slot] = n_sort[slot - 1u];
            --slot;
        }
        n_sort[slot] = val;
    }
    float n_floor = n_sort[n_pts >= 4u ? 1u : 0u];
    bool is_long = FaceWidthMm(target->face) > 100.0f;

    /* 第一步：用对称法向阈值剔除远背景杂波，找出粗略左右跨度。 */
    float coarse_margin = is_long ? 55.0f : 35.0f;
    float t_lo = FLT_MAX, t_hi = -FLT_MAX;
    for (unsigned i = 0u; i < n_pts; ++i) {
        if (ns[i] <= n_floor + coarse_margin) {
            t_lo = fminf(t_lo, ts[i]);
            t_hi = fmaxf(t_hi, ts[i]);
        }
    }
    float span_mm = t_hi - t_lo;
    if (t_lo > t_hi || span_mm < 18.0f) {
        FallbackToExpectedFace(target, input);
        return;
    }
    float t_mid = 0.5f * (t_lo + t_hi);
    float half_win = is_long ? fminf(45.0f, span_mm * 0.32f) : fminf(18.0f, span_mm * 0.30f);

    float t_in[SCAN_CAPACITY], n_in[SCAN_CAPACITY], n_med_buf[SCAN_CAPACITY];
    unsigned m = 0u;
    for (unsigned i = 0u; i < n_pts; ++i) {
        if (ns[i] <= n_floor + coarse_margin && fabsf(ts[i] - t_mid) <= half_win) {
            t_in[m] = ts[i];
            n_in[m] = ns[i];
            n_med_buf[m] = ns[i];
            ++m;
        }
    }
    if (m == 0u) {
        for (unsigned i = 0u; i < n_pts; ++i) {
            if (ns[i] <= n_floor + coarse_margin) {
                t_in[m] = ts[i];
                n_in[m] = ns[i];
                n_med_buf[m] = ns[i];
                ++m;
            }
        }
    }
    float n_mid = MedianFloat(n_med_buf, m);

    /* 第二步：仅在 150 mm 长面内区拟合直线微调平行角；50 mm 窄面宽度小于超声波束锥，
     * 侧扫斜率易被边角展宽扭曲（实测伪斜率高达 +21°），姿态由前向扫描+编码器转角保证，不做侧扫拧角。 */
    float t_sum = 0.0f, n_sum = 0.0f, t_min = FLT_MAX, t_max = -FLT_MAX;
    unsigned valid_m = 0u;
    for (unsigned i = 0u; i < m; ++i) {
        if (fabsf(n_in[i] - n_mid) <= 28.0f) {
            t_sum += t_in[i];
            n_sum += n_in[i];
            t_min = fminf(t_min, t_in[i]);
            t_max = fmaxf(t_max, t_in[i]);
            ++valid_m;
        }
    }
    float corr_rad = 0.0f;
    float fit_slope = 0.0f;
    float fit_t_bar = t_mid;
    float fit_n_bar = is_long ? n_mid : n_floor;
    float raw_slope_deg = 0.0f;
    float fit_rms = 0.0f;
    if (is_long && valid_m >= 5u && (t_max - t_min) >= 45.0f) {
        float t_bar = t_sum / (float)valid_m;
        float n_bar = n_sum / (float)valid_m;
        float s_tt = 0.0f, s_tn = 0.0f;
        for (unsigned i = 0u; i < m; ++i) {
            if (fabsf(n_in[i] - n_mid) <= 28.0f) {
                float dt = t_in[i] - t_bar;
                float dn = n_in[i] - n_bar;
                s_tt += dt * dt;
                s_tn += dt * dn;
            }
        }
        if (s_tt > 10.0f) {
            float slope = s_tn / s_tt;
            raw_slope_deg = atanf(slope) * (180.0f / CAR_PI);
            float err_sq = 0.0f;
            for (unsigned i = 0u; i < m; ++i) {
                if (fabsf(n_in[i] - n_mid) <= 28.0f) {
                    float r = (n_in[i] - n_bar) - slope * (t_in[i] - t_bar);
                    err_sq += r * r;
                }
            }
            fit_rms = sqrtf(err_sq / (float)valid_m);
            if (fit_rms <= 12.0f) {
                float max_corr = target->side_yaw_rescan_done ? 0.10f : 0.35f;
                corr_rad = Car_Clamp(atanf(slope), -max_corr, max_corr);
                /* 始终与限幅后的 corr_rad 保持一致，严禁第 3 步按超限伪斜率外推吞入邻面侧墙。 */
                fit_slope = tanf(corr_rad);
                fit_t_bar = t_bar;
                fit_n_bar = n_bar;
            }
        }
    }

    /* 第三步：按相对拟合面的对称法向余量重算左右边界；窄面直接相对最近靶面基准 (n_floor + 22 mm) 截断，
     * 彻底隔绝两侧 150 mm 后退邻壁回波。 */
    float sym_lo = FLT_MAX, sym_hi = -FLT_MAX;
    float sym_ns[SCAN_CAPACITY];
    unsigned sym_count = 0u;
    for (unsigned i = 0u; i < n_pts; ++i) {
        bool keep;
        if (is_long) {
            float line_n = fit_n_bar + fit_slope * (ts[i] - fit_t_bar);
            keep = ns[i] <= line_n + 22.0f && ns[i] >= line_n - 22.0f;
        } else {
            keep = ns[i] <= n_floor + 22.0f;
        }
        if (keep) {
            sym_lo = fminf(sym_lo, ts[i]);
            sym_hi = fmaxf(sym_hi, ts[i]);
            sym_ns[sym_count++] = ns[i];
        }
    }
    if (sym_lo < sym_hi && (sym_hi - sym_lo) >= 18.0f) {
        t_lo = sym_lo;
        t_hi = sym_hi;
        t_mid = 0.5f * (t_lo + t_hi);
    }
    /* 用已知盒体尺寸的编码器预期位置核验：若测得中点偏离预期 > 105 mm（误锁背景杂波），切回编码器预期中点。 */
    if (fabsf(t_mid - target->side_exp_t_mid) > 105.0f) {
        FallbackToExpectedFace(target, input);
        return;
    }
    target->side_t_left = t_lo;
    target->side_t_right = t_hi;
    float final_n_mid = is_long
                        ? (fit_n_bar + fit_slope * (t_mid - fit_t_bar))
                        : (sym_count != 0u ? MedianFloat(sym_ns, sym_count) : n_mid);

    target->side_face_center = AddPoints(target->side_origin,
                                         AddPoints(ScaleVector(u_x, t_mid),
                                                   ScaleVector(u_y, final_n_mid)));
    target->side_heading_rad = remainderf(target->side_heading_rad + corr_rad, 2.0f * CAR_PI);
    Point u_x_new = UnitVectorAtAngle(target->side_heading_rad);
    Point new_normal = ScaleVector(RotateLeft90(u_x_new), -1.0f);
    target->model.yaw_rad = remainderf(atan2f(new_normal.y_mm, new_normal.x_mm) -
                                       (float)(target->face % 4u) * (CAR_PI * 0.5f), 2.0f * CAR_PI);
    target->model.center = SubtractPoints(target->side_face_center,
                                          ScaleVector(new_normal, FaceHalfDepthMm(target->face)));
    ++target_current_passes;
    if (target_face_log_count < 4u) {
        target_face_log[target_face_log_count] = (TargetFaceLog){
            .valid = 1u,
            .face = (uint8_t)target->face,
            .passes = target_current_passes,
            .obs_count = (uint8_t)n_pts,
            .exp_t_mid = target->side_exp_t_mid,
            .t_left = t_lo,
            .t_right = t_hi,
            .t_mid = t_mid,
            .n_floor = n_floor,
            .n_mid = final_n_mid,
            .raw_slope_deg = raw_slope_deg,
            .corr_deg = corr_rad * (180.0f / CAR_PI),
            .rms = fit_rms,
            .side_heading_deg = target->side_heading_rad * (180.0f / CAR_PI),
        };
    }
    /* 若本次侧扫触发了 > 4.3° 的平行姿态修正，说明刚才是在斜姿下扫的中点：
     * 转平后必须退回左外侧并在严格平行状态下重扫一遍左右跳变边再开火（每面限 1 次）。 */
    if (fabsf(corr_rad) > 0.075f && !target->side_yaw_rescan_done) {
        target->side_yaw_rescan_done = true;
        target->side_need_rescan = true;
    } else {
        target->side_need_rescan = false;
    }
    EnterSidePhase(target, SIDE_CORRECT_YAW, input.now_ms);
}

static void UpdateAlignment(Target *target, TargetInput input, TargetOutput *output)
{
    Point here = {input.pose.x_mm, input.pose.y_mm};
    if (input.now_ms - target->phase_ms >= TARGET_MOVE_TIMEOUT_MS) {
        Fail(target, TARGET_MOTION_ERROR);
        return;
    }
    Point u_x = UnitVectorAtAngle(target->side_heading_rad);
    Point u_y = RotateLeft90(u_x);
    float heading_err = HeadingErrorRad(target->side_heading_rad, input.pose.heading_rad);

    switch (target->side_phase) {
    case SIDE_ADJUST_STANDOFF: {
        Point normal = ScaleVector(u_y, -1.0f);
        float face_hdg = remainderf(target->side_heading_rad + CAR_PI * 0.5f, 2.0f * CAR_PI);
        float face_err = HeadingErrorRad(face_hdg, input.pose.heading_rad);
        float normal_dist = DotProduct(SubtractPoints(here, target->side_face_center), normal);
        float diff = target->side_standoff_target_mm - normal_dist;
        if (fabsf(diff) <= 8.0f) {
            if (input.stopped) {
                SetServoTarget(target, 90, input.now_ms);
                EnterSidePhase(target, SIDE_TURN_PARALLEL, input.now_ms);
            }
            return;
        }
        /* 车头大致面向靶面：normal_dist 偏小(diff>0)需要倒退，偏大(diff<0)需要前进。 */
        float base = copysignf(Car_Clamp(fabsf(diff) * 0.30f, 9.0f, 13.0f), -diff);
        DriveStraightHold(output, base, face_err);
        return;
    }

    case SIDE_TURN_PARALLEL:
        SetServoTarget(target, 90, input.now_ms);
        if (fabsf(heading_err) > CAR_HEADING_TOL_RAD) {
            RequestTurn(output, heading_err);
            return;
        }
        if (!input.stopped) {
            return;
        }
        target->side_origin = here;
        {
            Point exp_fc = Target_FaceCenter(target->model, target->face);
            Point exp_rel = SubtractPoints(exp_fc, target->side_origin);
            target->side_exp_t_mid = DotProduct(exp_rel, u_x);
            target->side_exp_n_mid = Car_Clamp(DotProduct(exp_rel, u_y), 140.0f, 300.0f);
        }
        target->count = 0u;
        target->side_wait_reads = 0u;
        target->side_wait_hits = 0u;
        target->side_d_min = 9999.0f;
        target->side_on_streak = 0u;
        target->side_off_streak = 0u;
        target->side_has_right_fwd = false;
        EnterSidePhase(target, SIDE_WAIT_SERVO, input.now_ms);
        return;

    case SIDE_WAIT_SERVO: {
        /* 无论转平行时车停在靶前、正中还是已偏右越过靶面，一律先倒退至预期左边缘外侧 75 mm 的空旷区，
         * 再统一由左向右做单趟完整前移扫面，彻底解决“偏前不回退、只扫半个面”的问题。 */
        float s = DotProduct(SubtractPoints(here, target->side_origin), u_x);
        float half_w = FaceWidthMm(target->face) * 0.5f;
        float s_pre = target->side_exp_t_mid - half_w - CAR_SENSOR_FORWARD_MM - 75.0f;
        if (s > s_pre + 4.0f) {
            float back_mm = s - s_pre;
            float base = -Car_Clamp(back_mm * 0.30f, 9.5f, 13.5f);
            DriveStraightHold(output, base, heading_err);
            return;
        }
        if (!input.stopped || !FreshSideFrame(target, input)) {
            return;
        }
        target->last_sequence = input.range.sequence;
        target->servo_prev_deg = 90;
        target->side_started_on_face = false;
        target->count = 0u;
        target->side_on_streak = 0u;
        target->side_off_streak = 0u;
        target->side_d_min = 9999.0f;
        EnterSidePhase(target, SIDE_SEEK_ENTER, input.now_ms);
        return;
    }

    case SIDE_SEEK_ENTER: {
        float s = DotProduct(SubtractPoints(here, target->side_origin), u_x);
        float half_w = FaceWidthMm(target->face) * 0.5f;
        float s_exp_left = target->side_exp_t_mid - half_w - CAR_SENSOR_FORWARD_MM;
        float s_exp_right = target->side_exp_t_mid + half_w - CAR_SENSOR_FORWARD_MM;
        /* 按已知盒体尺寸锁死最大前搜边界，严防跑飞；超界未锁定时按编码器预期靶心兜底。 */
        if (s > s_exp_right + 75.0f) {
            FallbackToExpectedFace(target, input);
            return;
        }
        if (FreshSideFrame(target, input)) {
            target->last_sequence = input.range.sequence;
            bool in_window = s >= s_exp_left - 135.0f;
            bool on = in_window && input.range.state == RANGE_VALID &&
                      input.range.distance_mm >= 90u && input.range.distance_mm <= 360u;
            if (on) {
                float d = (float)input.range.distance_mm;
                TargetObservation obs = Target_Observe(input.pose, 90, d);
                float t_hit = DotProduct(SubtractPoints(obs.hit, target->side_origin), u_x);
                if (target->side_on_streak == 0u) {
                    target->side_cand_t = t_hit;
                    target->side_cand_d = d;
                    target->side_cand_obs = obs;
                    target->side_on_streak = 1u;
                } else if (fabsf(d - target->side_cand_d) <= 35.0f) {
                    target->side_t_left = target->side_cand_t;
                    target->side_d_min = fminf(target->side_cand_d, d);
                    target->observations[0] = target->side_cand_obs;
                    target->observations[1] = obs;
                    target->count = 2u;
                    target->side_last_on_t = t_hit;
                    target->side_last_on_d = d;
                    target->side_off_streak = 0u;
                    EnterSidePhase(target, SIDE_SWEEP_FWD_EXIT, input.now_ms);
                } else {
                    target->side_cand_t = t_hit;
                    target->side_cand_d = d;
                    target->side_cand_obs = obs;
                    target->side_on_streak = 1u;
                }
            } else {
                target->side_on_streak = 0u;
            }
        }
        float speed = s < s_exp_left - 140.0f ? 13.5f : 10.5f;
        DriveStraightHold(output, speed, heading_err);
        return;
    }

    case SIDE_SWEEP_FWD_EXIT: {
        float s = DotProduct(SubtractPoints(here, target->side_origin), u_x);
        float half_w = FaceWidthMm(target->face) * 0.5f;
        float s_exp_right = target->side_exp_t_mid + half_w - CAR_SENSOR_FORWARD_MM;
        float max_s = s_exp_right + 135.0f;
        if (s > max_s) {
            if (target->side_started_on_face) {
                target->side_t_right_fwd = target->side_last_on_t;
                target->side_has_right_fwd = true;
                target->count = 0u;
                target->side_on_streak = 0u;
                target->side_off_streak = 0u;
                target->side_d_min = 9999.0f;
                EnterSidePhase(target, SIDE_SWEEP_REV_ENTER, input.now_ms);
            } else {
                target->side_t_right = target->side_last_on_t;
                FinalizeSideScan(target, input);
            }
            return;
        }
        if (FreshSideFrame(target, input)) {
            target->last_sequence = input.range.sequence;
            float max_d = target->side_d_min < 1000.0f ? fminf(375.0f, target->side_d_min + 70.0f) : 365.0f;
            bool on = input.range.state == RANGE_VALID &&
                      input.range.distance_mm >= 85u && (float)input.range.distance_mm <= max_d;
            if (on) {
                float d = (float)input.range.distance_mm;
                TargetObservation obs = Target_Observe(input.pose, 90, d);
                float t_hit = DotProduct(SubtractPoints(obs.hit, target->side_origin), u_x);
                target->side_off_streak = 0u;
                target->side_d_min = fminf(target->side_d_min, d);
                target->side_last_on_t = t_hit;
                target->side_last_on_d = d;
                if (!target->side_started_on_face) {
                    AppendSideObservation(target, obs);
                }
            } else if (++target->side_off_streak >= 2u) {
                if (target->side_started_on_face) {
                    target->side_t_right_fwd = target->side_last_on_t;
                    target->side_has_right_fwd = true;
                    target->count = 0u;
                    target->side_on_streak = 0u;
                    target->side_off_streak = 0u;
                    target->side_d_min = 9999.0f;
                    EnterSidePhase(target, SIDE_SWEEP_REV_ENTER, input.now_ms);
                    return;
                } else if (target->side_off_streak >= 3u && s >= s_exp_right - 35.0f) {
                    /* 后 3 面必须至少走过编码器预期的远边附近且连续 3 帧离靶才允许出靶，防窄面中途丢波提前误停。 */
                    target->side_t_right = target->side_last_on_t;
                    FinalizeSideScan(target, input);
                    return;
                }
            }
        }
        DriveStraightHold(output, 10.5f, heading_err);
        return;
    }

    case SIDE_SWEEP_REV_ENTER: {
        float s = DotProduct(SubtractPoints(here, target->side_origin), u_x);
        float half_w = FaceWidthMm(target->face) * 0.5f;
        float s_exp_left = target->side_exp_t_mid - half_w - CAR_SENSOR_FORWARD_MM;
        if (s < s_exp_left - 135.0f) {
            FallbackToExpectedFace(target, input);
            return;
        }
        if (FreshSideFrame(target, input)) {
            target->last_sequence = input.range.sequence;
            bool on = input.range.state == RANGE_VALID &&
                      input.range.distance_mm >= 85u && input.range.distance_mm <= 365u;
            if (on) {
                float d = (float)input.range.distance_mm;
                TargetObservation obs = Target_Observe(input.pose, 90, d);
                float t_hit = DotProduct(SubtractPoints(obs.hit, target->side_origin), u_x);
                if (target->side_on_streak == 0u) {
                    target->side_cand_t = t_hit;
                    target->side_cand_d = d;
                    target->side_cand_obs = obs;
                    target->side_on_streak = 1u;
                } else if (fabsf(d - target->side_cand_d) <= 35.0f) {
                    target->side_t_right = target->side_has_right_fwd
                                           ? 0.5f * (target->side_t_right_fwd + target->side_cand_t)
                                           : target->side_cand_t;
                    target->side_d_min = fminf(target->side_cand_d, d);
                    target->observations[0] = target->side_cand_obs;
                    target->observations[1] = obs;
                    target->count = 2u;
                    target->side_last_on_t = t_hit;
                    target->side_last_on_d = d;
                    target->side_off_streak = 0u;
                    EnterSidePhase(target, SIDE_SWEEP_REV_EXIT, input.now_ms);
                } else {
                    target->side_cand_t = t_hit;
                    target->side_cand_d = d;
                    target->side_cand_obs = obs;
                    target->side_on_streak = 1u;
                }
            } else {
                target->side_on_streak = 0u;
            }
        }
        DriveStraightHold(output, -10.5f, heading_err);
        return;
    }

    case SIDE_SWEEP_REV_EXIT: {
        float s = DotProduct(SubtractPoints(here, target->side_origin), u_x);
        float half_w = FaceWidthMm(target->face) * 0.5f;
        float s_exp_left = target->side_exp_t_mid - half_w - CAR_SENSOR_FORWARD_MM;
        if (s < s_exp_left - 135.0f) {
            target->side_t_left = target->side_last_on_t;
            FinalizeSideScan(target, input);
            return;
        }
        if (FreshSideFrame(target, input)) {
            target->last_sequence = input.range.sequence;
            float max_d = fminf(375.0f, target->side_d_min + 70.0f);
            bool on = input.range.state == RANGE_VALID &&
                      input.range.distance_mm >= 85u && (float)input.range.distance_mm <= max_d;
            if (on) {
                float d = (float)input.range.distance_mm;
                TargetObservation obs = Target_Observe(input.pose, 90, d);
                float t_hit = DotProduct(SubtractPoints(obs.hit, target->side_origin), u_x);
                target->side_off_streak = 0u;
                target->side_d_min = fminf(target->side_d_min, d);
                target->side_last_on_t = t_hit;
                target->side_last_on_d = d;
                AppendSideObservation(target, obs);
            } else if (++target->side_off_streak >= 3u && s <= s_exp_left + 35.0f) {
                /* 倒退穿靶同样需至少退至预期左边缘附近且连续 3 帧离靶，防窄面抖波提前中断。 */
                target->side_t_left = target->side_last_on_t;
                FinalizeSideScan(target, input);
                return;
            }
        }
        DriveStraightHold(output, -10.5f, heading_err);
        return;
    }

    case SIDE_CORRECT_YAW:
        if (fabsf(heading_err) > CAR_HEADING_TOL_RAD) {
            RequestTurn(output, heading_err);
            return;
        }
        if (!input.stopped) {
            return;
        }
        if (target->side_need_rescan) {
            target->side_need_rescan = false;
            target->side_origin = here;
            {
                Point exp_fc = Target_FaceCenter(target->model, target->face);
                Point exp_rel = SubtractPoints(exp_fc, target->side_origin);
                target->side_exp_t_mid = DotProduct(exp_rel, u_x);
                target->side_exp_n_mid = Car_Clamp(DotProduct(exp_rel, u_y), 140.0f, 300.0f);
            }
            target->count = 0u;
            target->side_on_streak = 0u;
            target->side_off_streak = 0u;
            target->side_d_min = 9999.0f;
            EnterSidePhase(target, SIDE_WAIT_SERVO, input.now_ms);
            return;
        }
        EnterSidePhase(target, SIDE_MOVE_TO_FIRE, input.now_ms);
        return;

    case SIDE_MOVE_TO_FIRE: {
        float offset_rad = DegreesToRadians(input.optical_offset_deg);
        float shift_mm;
        if (fabsf(sinf(offset_rad)) > 0.7f) {
            Point laser_pos = AddPoints(here, AddPoints(ScaleVector(u_x, CAR_LASER_FORWARD_MM),
                                                        ScaleVector(u_y, CAR_LASER_LEFT_MM)));
            shift_mm = DotProduct(SubtractPoints(target->side_face_center, laser_pos), u_x);
        } else {
            shift_mm = DotProduct(SubtractPoints(target->side_face_center, here), u_x);
        }
        if (fabsf(shift_mm) > 3.5f) {
            if (fabsf(heading_err) > 0.14f) {
                RequestTurn(output, heading_err);
                return;
            }
            float base = copysignf(Car_Clamp(fabsf(shift_mm) * 0.25f, 8.5f, 13.0f), shift_mm);
            DriveStraightHold(output, base, heading_err);
            return;
        }
        if (!input.stopped) {
            return;
        }
        EnterSidePhase(target, SIDE_FINAL_YAW, input.now_ms);
        return;
    }

    case SIDE_FINAL_YAW: {
        float offset_rad = DegreesToRadians(input.optical_offset_deg);
        float fire_err = fabsf(sinf(offset_rad)) > 0.7f
                         ? heading_err
                         : HeadingErrorRad(MarkHeadingRad(target, input), input.pose.heading_rad);
        if (fabsf(fire_err) > CAR_HEADING_TOL_RAD) {
            RequestTurn(output, fire_err);
            return;
        }
        if (!input.stopped) {
            return;
        }
        if (target_face_log_count < 4u) {
            Point u_x_f = UnitVectorAtAngle(target->side_heading_rad);
            Point u_y_f = RotateLeft90(u_x_f);
            Point laser_pos = AddPoints(here, AddPoints(ScaleVector(u_x_f, CAR_LASER_FORWARD_MM),
                                                        ScaleVector(u_y_f, CAR_LASER_LEFT_MM)));
            target_face_log[target_face_log_count].fire_heading_deg = input.pose.heading_rad * (180.0f / CAR_PI);
            target_face_log[target_face_log_count].fire_shift_mm =
                DotProduct(SubtractPoints(target->side_face_center, laser_pos), u_x_f);
            ++target_face_log_count;
        }
        target->mark_started = false;
        target->phase = TARGET_FIRE;
        return;
    }

    case SIDE_CORNER_ADVANCE: {
        if (fabsf(heading_err) > 0.16f) {
            RequestTurn(output, heading_err);
            return;
        }
        float along = DotProduct(SubtractPoints(here, target->side_face_center), u_x);
        float remaining = target->side_corner_target_mm - along;
        if (remaining > 5.0f) {
            float base = Car_Clamp(remaining * 0.35f, 9.5f, 15.0f);
            DriveStraightHold(output, base, heading_err);
            return;
        }
        if (!input.stopped) {
            return;
        }
        target->side_heading_rad = remainderf(target->side_heading_rad + CAR_PI * 0.5f, 2.0f * CAR_PI);
        SetServoTarget(target, 0, input.now_ms);
        EnterSidePhase(target, SIDE_CORNER_TURN1, input.now_ms);
        return;
    }

    case SIDE_CORNER_TURN1:
        if (fabsf(heading_err) > CAR_HEADING_TOL_RAD) {
            RequestTurn(output, heading_err);
            return;
        }
        if (!input.stopped) {
            return;
        }
        target->side_origin = here;
        {
            Point next_fc = Target_FaceCenter(target->model, target->face);
            /* 已标定 800 CPR 与 6.76 us/° 舵机：扣 10 mm 刹停惯性并按目标面宽设上限，防第 3 面冲到右侧直角。 */
            float max_approach = 240.0f + FaceWidthMm(target->face) * 0.5f;
            float raw_approach = DotProduct(SubtractPoints(next_fc, here), u_x) - 10.0f;
            target->side_corner_target_mm = Car_Clamp(raw_approach, 135.0f, max_approach);
        }
        EnterSidePhase(target, SIDE_CORNER_APPROACH, input.now_ms);
        return;

    case SIDE_CORNER_APPROACH: {
        if (fabsf(heading_err) > 0.16f) {
            RequestTurn(output, heading_err);
            return;
        }
        float along = DotProduct(SubtractPoints(here, target->side_origin), u_x);
        float remaining = target->side_corner_target_mm - along;
        if (remaining > 5.0f) {
            float base = Car_Clamp(remaining * 0.35f, 9.5f, 15.0f);
            DriveStraightHold(output, base, heading_err);
            return;
        }
        if (!input.stopped) {
            return;
        }
        /* 左转 90° 使车头正对下一面，进入与首面一致的前向舵机姿态扫描与轨迹校正。 */
        target->side_heading_rad = remainderf(target->side_heading_rad + CAR_PI * 0.5f, 2.0f * CAR_PI);
        SetServoTarget(target, -48, input.now_ms);
        EnterSidePhase(target, SIDE_CORNER_FACE, input.now_ms);
        return;
    }

    case SIDE_CORNER_FACE:
        if (fabsf(heading_err) > CAR_HEADING_TOL_RAD) {
            RequestTurn(output, heading_err);
            return;
        }
        if (!input.stopped) {
            return;
        }
        target->scan_failures = 0u;
        BeginSweep(target, input.now_ms, true, false);
        return;

    case SIDE_NONE:
    default:
        Fail(target, TARGET_MOTION_ERROR);
        return;
    }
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
            Point here = {input.pose.x_mm, input.pose.y_mm};
            const Point *blockage = target->blockage_seen ? &target->blocked_position : NULL;
            float clearance_mm = Target_SegmentClear(target->model,here,here,BodyClearanceMm()) ? BodyClearanceMm() : AlignClearanceMm();
            if (!Target_FindRoute(target->model,here,Target_StopPoint(target->model,target->face),
                           clearance_mm,blockage,&target->route)) {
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
            /* 打完当前面后沿当前平行方向直行越过盒角（已标定 800 CPR，直接设标准 200 mm 侧距）。 */
            target->side_corner_target_mm = FaceWidthMm(target->face) * 0.5f + 200.0f;
            target->face = (target->face + 1u) % 4u;
            target->replans = 0;
            target->phase = TARGET_ALIGN;
            EnterSidePhase(target, SIDE_CORNER_ADVANCE, input.now_ms);
        }
        break;
    case TARGET_DONE:
    case TARGET_FAILED:
        break;
    }
    output.servo_deg = target->servo_deg;
    return output;
}
