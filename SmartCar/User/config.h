#ifndef SMARTCAR_CONFIG_H
#define SMARTCAR_CONFIG_H

#include <stdbool.h>
#include <stdint.h>

enum {
    IR_PERIOD_MS = 1, TRACK_PERIOD_MS = 2, ENCODER_PERIOD_MS = 5,
    SPEED_PERIOD_MS = 5, CALIBRATION_SETTLE_MS = 1000, CALIBRATION_SAMPLE_MS = 1000,
    CALIBRATION_TRACE_CAPACITY = CALIBRATION_SETTLE_MS / ENCODER_PERIOD_MS + 1,
    TARGET_PERIOD_MS = 10, SERVO_PERIOD_MS = 20, RANGE_PERIOD_MS = 60,
    BUTTON_DEBOUNCE_MS = 25, MOTOR_CONTROL_SETTLE_MS = 2, ENCODER_SETTLED_MS = 200,
    ENCODER_MAX_STEP_COUNTS = 1000, ENCODER_PROGRESS_TIMEOUT_MS = 850, STOP_TIMEOUT_MS = 2000,
    RANGE_TRIGGER_US = 20, RANGE_MIN_ECHO_US = 115, RANGE_MAX_VALID_ECHO_US = 23200,
    RANGE_NO_ECHO_MIN_US = 25000, RANGE_NO_ECHO_MAX_US = 39000, RANGE_FRAME_TIMEOUT_MS = 45,
    RANGE_STALE_MS = 220, RANGE_BAD_FRAMES = 3, RANGE_CLEAN_FRAMES = 2,
    LINE_RECOVERY_MS = 600, LINE_RECOVERY_MM = 150,
    /* 超声波位于车尾距车头约 130 mm：290 mm 停距 + 500 mm 预减速，令车头稳停在障碍前约 13~15 cm。 */
    RANGE_DEFAULT_STOP_MM = 290, RANGE_PREBRAKE_MM = 500, READY_TIMING_MS = 300,
    AUTO_STOP_BUZZ_MS = 1000, MARK_DURATION_MS = 10000, PROBE_TIMEOUT_MS = 180000,
    BEEP_SHORT_MS = 120, BEEP_LONG_MS = 360, BEEP_GAP_MS = 160, BEEP_GROUP_GAP_MS = 350,
    SERVO_CENTER_US = 1500, SERVO_US_PER_DEG = 7, SERVO_POLARITY = 1,
    SERVO_SETTLE_MS = 180, SCAN_MIN_DEG = -56, SCAN_MAX_DEG = 56,
    SCAN_COARSE_STEP_DEG = 4, SCAN_FINE_STEP_DEG = 3,
    SCAN_REPEATS = 3, SCAN_CAPACITY = 64, SCAN_MAX_RETRIES = 3,
    TARGET_LENGTH_MM = 150, TARGET_WIDTH_MM = 50,
    TARGET_CLEARANCE_MM = 25, TARGET_STANDOFF_MM = 220,
    TARGET_INLIER_MM = 23, TARGET_MIN_INLIERS = 6, TARGET_MIN_SPAN_MM = 66,
    TARGET_MIN_SCAN_MM = 45, TARGET_MAX_SCAN_MM = 600,
    TARGET_MAX_ROUTE_POINTS = 8, TARGET_FIT_BUDGET = 20, TARGET_MAX_REPLANS = 3,
    TARGET_MOVE_TIMEOUT_MS = 10000, TARGET_POSITION_TOL_MM = 12,
    TARGET_MOVE_STOP_MM = 145, TARGET_MIN_ALIGN_RETURNS = 3,
    TARGET_CORNER_BUFFER_MM = 15, TARGET_BLOCKAGE_ALLOWANCE_MM = 12
};

#define CAR_PI 3.14159265358979323846f
#define CAR_WHEEL_DIAMETER_MM 43.0f
#define CAR_DEFAULT_TRACK_MM 134.0f         /* 满电新电池+800 CPR 实测：141 mm 右转略过 ~4.5° -> 收至 134 mm 精准 90° */
#define CAR_DEFAULT_COUNTS_PER_REV 800.0f   /* SWD 实测标定：手推 200 mm 得 L=1174 / R=1196（均 1185 脉冲 -> 800.4 counts/rev） */
/* 实车两轮向前时 TIM3 减计数、TIM4 加计数，统一车体前进为正。 */
#define CAR_LEFT_ENCODER_SIGN (-1)
#define CAR_RIGHT_ENCODER_SIGN 1
#define CAR_LEFT_MOTOR_SIGN 1
#define CAR_RIGHT_MOTOR_SIGN 1
#define CAR_BODY_HALF_LENGTH_MM 95.0f
#define CAR_BODY_HALF_WIDTH_MM 80.0f        /* 137 mm 轮距 + 轮宽约 18 mm -> 半宽 80 mm 保证绕行不擦角 */
/* 超声波转轴在两前驱动轮轴心后方 ~65 mm；舵机标准 6.76 us/° 后激光管回到像素实测物理位置 -76 mm 消除左偏。 */
#define CAR_SENSOR_FORWARD_MM (-65.0f)
#define CAR_LASER_FORWARD_MM (-76.0f)
#define CAR_LASER_LEFT_MM 40.0f
#define CAR_DEFAULT_LASER_OFFSET_DEG 90.0f
/* SWD 实时目测标定：0°=1500 us 居中，+90°=2108 us 严格正左垂直 -> 6.76 us/°（原 7.8 us/° 仍偏后 14°）。 */
#define CAR_SERVO_US_PER_DEG 6.76f
/* 打靶蜂鸣持续时间（ms）：与激光照射（10 s）全程同步鸣叫。 */
#ifndef CAR_MARK_BUZZ_MS
#define CAR_MARK_BUZZ_MS MARK_DURATION_MS
#endif
#define CAR_ENCODER_CHECK_DUTY 9.0f
#define CAR_TARGET_DRIVE_DUTY 17.0f
#define CAR_TARGET_TURN_DUTY 12.0f
#define CAR_TARGET_SPEED_PER_DUTY_MM_S 7.5f  /* 真实物理速度：17%->128 mm/s 巡航, 14%->105 mm/s 原地转向, 9%->68 mm/s 精调 */
#define CAR_TARGET_SPEED_PWM_MAX_PERCENT 62.0f /* 限制探测最大占空比，避免满电新电池猛蹿打滑或压降复位 */
#define CAR_TARGET_SPEED_FF_BASE_PERCENT 22.0f /* 左右对称低前馈：新电池起步柔和不打滑，低电靠 PI 积分自动补足 */
#define CAR_TARGET_SPEED_KP 0.16f
#define CAR_TARGET_SPEED_KI 1.50f
#define CAR_TARGET_INTEGRAL_MAX_PERCENT 45.0f
#define CAR_HEADING_TOL_RAD 0.045f           /* ~2.6°，确保 220 mm 处光斑稳落 5 cm 窄面 4 分/15 cm 长面 6 分靶心 */
#define CAR_MOVE_HEADING_LIMIT_RAD 0.23f
#define CAR_STEER_MAX_DUTY 32.0f
#define CAR_LINE_RECOVERY_DUTY 70.0f
#define CAR_LINE_RECOVERY_GAIN 2.0f
#define CAR_LINE_RECOVERY_STEER_RATIO 0.6f
#define CAR_LINE_DERIVATIVE_TAU_S 0.032f
#define CAR_LINE_CURVE_ERROR_GAIN 2.5f
#define CAR_LINE_CURVE_RATE_GAIN 0.035f
#define CAR_LINE_CURVE_MIN_FACTOR 0.33f
/* 默认使用数字循迹。需要模拟备用模式时改为 ANALOG_DIRECT 并重新编译。 */
#define CAR_DEFAULT_TRACKING_MODE DIGITAL_PD
#define CAR_DEFAULT_KP 3.6f
#define CAR_DEFAULT_KD 0.025f
#define CAR_DEFAULT_SPEED_PERCENT 63.0f
#define CAR_IR_DEFAULT_ORDER {0,1,2,3,4,5,6,7}
#define CAR_IR_BLACK_HIGH 0xffu
#define CAR_ADC_REFERENCE_MV 3300u
#define CAR_ANALOG_DEFAULT_CENTER_MV 1650
#define CAR_ANALOG_DEFAULT_GAIN 0.038f

typedef enum {
    TRACK_DRIVE_OPEN_LOOP,
    TRACK_DRIVE_SPEED_PI,
    TRACK_DRIVE_CALIBRATION,
    TRACK_DRIVE_STRAIGHT_TEST,
    TRACK_DRIVE_STEP_TEST
} TrackingDriveMode;
#define CAR_TRACKING_DRIVE_MODE TRACK_DRIVE_SPEED_PI
#define CAR_CALIBRATION_PWM_PERCENT CAR_DEFAULT_SPEED_PERCENT
#define CAR_CALIBRATION_MAX_PWM_PERCENT CAR_DEFAULT_SPEED_PERCENT

/* 稳健高速循迹闭环参数（基于 Run 7 零出线基准微升，按 900/480 = 1.875x 折算；回退 Run 9 激进进弯过冲）。 */
#define CAR_SPEED_CRUISE_MM_S 495.0f        /* 对应原标尺 ~930 mm/s（Run 7 零出线为 900，Run 9 1040 进 S 弯过快） */
#define CAR_SPEED_MAX_MM_S 695.0f
#define CAR_SPEED_LINE_KP 40.5f             /* 基础比例增益：兼顾响应与尾置重心防甩尾 */
#define CAR_SPEED_LINE_KD 0.92f             /* 强化微分阻尼，抑制尾置刹车板高转动惯量摆尾 */
#define CAR_SPEED_LINE_NONLINEAR_BETA 0.55f /* 非线性增益系数：Kp_eff = Kp*(1 + beta*(e/7)^2) */
#define CAR_SPEED_STEER_MAX_MM_S 288.0f     /* 急弯外轮控在 ~405 mm/s，内轮 0 抱死时不甩尾画圈 */
#define CAR_SPEED_CURVE_ERROR_GAIN 72.0f
#define CAR_SPEED_CURVE_LINEAR_RATIO 0.75f  /* 提前在 |e|=2~3 减速进 S 弯，避免 Run 9 以 548 mm/s 冲进急弯 */
#define CAR_SPEED_CURVE_RATE_GAIN 1.80f
#define CAR_SPEED_CURVE_MIN_FACTOR 0.22f    /* 闭环急弯弯心最低车体基准比例 */
#define CAR_SPEED_S_CURVE_RATE_THRESHOLD 30.0f /* 恢复 Run 7 零出线甩尾全区间减速阈值 */
#define CAR_SPEED_IR_MULTIPLE_HOLD_MS 30u   /* IR_MULTIPLE 短暂双线保持时间，不削弱 600ms/150mm 丢线保护 */
#define CAR_SPEED_IR_MAX_STEP_ERROR 10.0f   /* 防瞬移阈值：120 ms 内拒绝 >=10 格跨端跳变（如 +7 -> -7） */
#define CAR_SPEED_IR_TELEPORT_GUARD_MS 120u
#define CAR_RANGE_PREBRAKE_MIN_MM_S 128.0f  /* 障碍距离 500->290 mm 预减速底限，触发停车后 ~15 mm 即可稳停 */
#define CAR_SPEED_RECOVERY_MM_S 160.0f
#define CAR_SPEED_RECOVERY_STEER_GAIN 24.0f
#define CAR_SPEED_RECOVERY_STEER_RATIO 0.85f
#define CAR_SPEED_ACCEL_MM_S2 6400.0f       /* 按 1.875x 比例折算（原 12000 mm/s^2） */
#define CAR_SPEED_FILTER_TAU_MS 8.0f        /* 轻度速度低通，滤除 5 ms 编码器单格量化毛刺 */
#define CAR_SPEED_PWM_MAX_PERCENT 84.0f     /* 84% 动力上限，充分释放直道与缓弯加速能力 */
#define CAR_SPEED_INTEGRAL_MAX_PERCENT 10.0f /* 收紧积分限幅，防长弯积分弹射导致外轮超调自刹 */
#define CAR_LEFT_SPEED_FF_OFFSET_PERCENT 48.5f
#define CAR_LEFT_SPEED_FF_SLOPE 0.041f      /* Run 5 实测配平并按 1.875x 折算 */
#define CAR_LEFT_SPEED_KP 0.056f
#define CAR_LEFT_SPEED_KI 0.206f            /* 占空比百分点 / mm */
#define CAR_RIGHT_SPEED_FF_OFFSET_PERCENT 54.0f
#define CAR_RIGHT_SPEED_FF_SLOPE 0.041f
#define CAR_RIGHT_SPEED_KP 0.060f
#define CAR_RIGHT_SPEED_KI 0.197f

/* 主动制动与减速响应对照参数：当前测试版默认启用方案 B1（速度自适应动态制动），12 秒基线保留在 baseline-12s 标签。 */
#define CAR_SPEED_BRAKE_MODE_DEFAULT 1       /* 0=A滑行基线, 1=B1可调动态制动, 2=B2慢衰减混控, 3=C受限慢衰减反转 */
#define CAR_BRAKE_PWM_MIN_AWAKE_PERCENT 5.0f /* 20 kHz 下 >=2.5 us 双高脉冲，避免 DRV8871 进入 1 ms 睡眠 */
#define CAR_BRAKE_DYN_ENTER_MM_S 75.0f       /* 按 1.875x 折算基础进入门槛，叠加 0.10*target 防高速外轮轻载抖动自刹 */
#define CAR_BRAKE_DYN_EXIT_MM_S 29.0f        /* 按 1.875x 折算基础退出门槛，叠加 0.05*target */
#define CAR_BRAKE_DYN_ENTER_SPEED_GAIN 0.10f /* 目标速度比例增益：内轮保持秒刹，外轮避免误刹 */
#define CAR_BRAKE_DYN_EXIT_SPEED_GAIN 0.05f
#define CAR_BRAKE_DYN_MIN_SPEED_MM_S 21.0f   /* 低速下不主动切入动态制动 */
#define CAR_BRAKE_DYN_KP 0.47f               /* 动态制动比例增益：百分点 / (mm/s) */
#define CAR_BRAKE_DYN_MIN_PERCENT 15.0f      /* 动态制动最小占空比 */
#define CAR_BRAKE_DYN_MAX_PERCENT 100.0f     /* 动态制动最大占空比（双高短路，安全受反电动势限制） */

/* 受限反向转矩制动（方案 C）：保守初值，未经台架电流与 VM 尖峰测量前严禁拉高上限。 */
#define CAR_BRAKE_REV_ENTER_MM_S 117.0f      /* 显著超速时才允许切入反向转矩辅助 */
#define CAR_BRAKE_REV_EXIT_MM_S 48.0f        /* 接近目标前提前退出至动态制动 */
#define CAR_BRAKE_REV_MIN_SPEED_MM_S 96.0f   /* 车轮正转速度底限，防止反向制动导致车轮实际反转 */
#define CAR_BRAKE_REV_KP 0.112f              /* 反向转矩比例增益：百分点 / (mm/s) */
#define CAR_BRAKE_REV_MAX_PERCENT 15.0f      /* 默认台架初始幅值上限 */
#define CAR_BRAKE_REV_ABS_MAX_PERCENT 30.0f  /* 编译期硬安全上限（SpeedControl_IsConfigured 强制校验） */
#define CAR_BRAKE_REV_SLEW_PERCENT_S 300.0f  /* 反向占空比变化率上限（每 5 ms 最多 1.5%） */
#define CAR_BRAKE_REV_MAX_DURATION_MS 120u   /* 单次连续反向制动最长持续时间 */
#define CAR_BRAKE_REV_COOLDOWN_MS 200u       /* 触发最长持续时间后强制回落动态制动的冷却期 */

/* 阶跃与制动响应测试默认速度档位（mm/s）及圈速分段上限。 */
#define CAR_STEP_TEST_HIGH_MM_S 375.0f
#define CAR_STEP_TEST_MID_MM_S 240.0f
#define CAR_STEP_TEST_LOW_MM_S 118.0f
#define CAR_LAP_MAX_SEGMENTS 8u
#define CAR_LAP_DEFAULT_LENGTH_MM 2185u     /* 按 900 脉冲/圈标尺折算的调试跑道单圈周长 */

typedef struct {
    float kp;
    float kd;
    float speed_percent;
    float track_mm;
    float counts_per_revolution;
    float analog_duty_per_mv;
    float laser_offset_deg;
    uint16_t analog_center_mv;
    uint8_t ir_high_is_black;
    uint8_t ir_order[8];
} CarConfig;

typedef struct { float x_mm, y_mm, heading_rad; } CarPose;
typedef struct { float left_percent, right_percent; } WheelDuty;
typedef struct { float left_mm_s, right_mm_s; } WheelSpeed;

static inline float Car_Clamp(float value, float low, float high)
{
    if (value < low) {
        return low;
    }
    if (value > high) {
        return high;
    }
    return value;
}


#endif
