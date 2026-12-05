/* 可重复的逻辑和运动仿真。mock 不提供电气、延迟、真实反射或实车命中证据。 */
#include "app.h"
#include "motor.h"
#include "tracking.h"
#include "main.h"
#include "tim.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static const CarConfig defaults = {
    .kp=4.5f,.kd=0.01f,.speed_percent=40,.track_mm=78,.counts_per_revolution=480,
    .analog_duty_per_mv=0.04f,.analog_center_mv=1650,.ir_high_is_black=255,
    .ir_order={0,1,2,3,4,5,6,7}
};

/* 仅用于 mock 的数值，实车参数留待标定。 */
static const SpeedProfile test_speed = {
    .line = { .cruise_mm_s=120, .max_mm_s=300, .kp=35, .kd=0, .steer_max_mm_s=220,
              .curve_error_gain=4, .recovery_mm_s=60, .recovery_steer_gain=3, .recovery_steer_ratio=0.5f },
    .left = {20, 0.10f, 0.10f, 0.20f}, .right = {25, 0.15f, 0.10f, 0.20f},
    .accel_mm_s2=2000, .pwm_max_percent=70, .integral_max_percent=5,
};

static void TestInfrared(void)
{
    assert(Infrared_Decode(0,&defaults).state == IR_LOST);
    assert(Infrared_Decode(255,&defaults).state == IR_ALL_BLACK);
    assert(Infrared_Decode(0x81,&defaults).state == IR_MULTIPLE);
    assert(Infrared_Decode(0x18,&defaults).error == 0);
    assert(Infrared_Decode(0x03,&defaults).error == -6);
    assert(Infrared_Decode(0xc0,&defaults).error == 6);
    unsigned states[5] = {0};
    for (unsigned i = 0; i < 256; ++i) {
        IrReading reading = Infrared_Decode((uint8_t)i,&defaults);
        assert(reading.black == i && fabsf(reading.error) <= 7);
        ++states[reading.state];
    }
    assert(states[IR_NORMAL] == 35 && states[IR_MULTIPLE] == 219);
    CarConfig changed = defaults;
    changed.ir_high_is_black = 0;
    changed.ir_order[0] = 7;
    changed.ir_order[7] = 0;
    assert(Infrared_Decode(0x7f,&changed).error == -7);
    changed.ir_order[7] = 7;
    assert(Infrared_Decode(0x7f,&changed).state == IR_FAULT);
}

static void TestTracking(void)
{
    Tracking tracking = {0};
    WheelDuty duty;
    IrReading straight = Infrared_Decode(0x18,&defaults);
    IrReading curve = Infrared_Decode(0x01,&defaults);
    assert(Tracking_Update(&tracking,DIGITAL_PD,&defaults,straight,UINT32_MAX-1,0,&duty) == TRACK_OK);
    assert(duty.left_percent == 40 && duty.right_percent == 40);
    assert(Tracking_Update(&tracking,DIGITAL_PD,&defaults,curve,1,0,&duty) == TRACK_OK);
    assert(duty.left_percent >= 0 && duty.right_percent <= 100);
    assert(duty.left_percent < duty.right_percent && (duty.left_percent+duty.right_percent)*0.5f < 40);
    IrReading lost = Infrared_Decode(0,&defaults);
    assert(Tracking_Update(&tracking,DIGITAL_PD,&defaults,lost,8,1,&duty) == TRACK_RECOVERING);
    assert(Tracking_Update(&tracking,DIGITAL_PD,&defaults,lost,18,1+LINE_RECOVERY_MM,&duty) == TRACK_STOP);
    assert(Tracking_Update(&tracking,DIGITAL_PD,&defaults,lost,8+LINE_RECOVERY_MS,0,&duty) == TRACK_STOP);
    straight.turn_valid = true;
    straight.turn_mv = 1850;
    assert(Tracking_Update(&tracking,ANALOG_DIRECT,&defaults,straight,600,0,&duty) == TRACK_OK);
    assert(fabsf(duty.left_percent-duty.right_percent-16) < 0.01f);
}

static void TestEncoder(void)
{
    assert(Motor_Delta16(2,65535) == 3);
    assert(Motor_Delta16(65535,2) == -3);
    assert(Motor_Delta16(0,32768) == -32768);
    CarPose pose = {0};
    Motor_Integrate(&pose,50,50,78);
    assert(fabsf(pose.x_mm-50) < 0.001f);
    Motor_Integrate(&pose,-39,39,78);
    assert(fabsf(pose.heading_rad-1) < 0.001f && fabsf(pose.y_mm) < 0.001f);
}

static void TestSpeedTracking(void)
{
    const IrReading center = Infrared_Decode(0x18,&defaults);
    const IrReading right = Infrared_Decode(0x80,&defaults);
    const IrReading lost = Infrared_Decode(0,&defaults);
    Tracking tracking = {0};
    WheelSpeed target;
    assert(Tracking_UpdateSpeed(&tracking,&test_speed.line,center,10,0,&target) == TRACK_OK);
    assert(target.left_mm_s == 120 && target.right_mm_s == 120);
    assert(Tracking_UpdateSpeed(&tracking,&test_speed.line,right,12,0,&target) == TRACK_OK);
    assert(target.left_mm_s == 300 && target.right_mm_s == 0);
    assert(Tracking_UpdateSpeed(&tracking,&test_speed.line,lost,14,1,&target) == TRACK_RECOVERING);
    assert(target.left_mm_s == 81 && target.right_mm_s == 39);
    assert(Tracking_UpdateSpeed(&tracking,&test_speed.line,lost,16,1+LINE_RECOVERY_MM,&target) == TRACK_STOP);
    assert(target.left_mm_s == 0 && target.right_mm_s == 0);
    assert(Tracking_UpdateSpeed(&tracking,&test_speed.line,center,18,1+LINE_RECOVERY_MM,&target) == TRACK_OK);
    assert(tracking.derivative == 0);
}

static void TestSpeedControl(void)
{
    SpeedProfile unconfigured = test_speed;
    unconfigured.left.ff_slope = 0;
    assert(!SpeedControl_IsConfigured(&unconfigured));
    assert(SpeedControl_IsConfigured(&test_speed));
    SpeedControl control = {.last_sample_ms=UINT32_MAX-2u};
    MotorStatus motor = {.speed_sample_ms=2};
    WheelSpeed target = {100,100};
    WheelDuty duty = SpeedControl_Update(&control,&test_speed,target,&motor,100);
    assert(fabsf(control.left.target_mm_s - 10) < 0.00001f);
    assert(fabsf(control.right.target_mm_s - 10) < 0.00001f);
    assert(duty.left_percent < duty.right_percent && control.right.integral_percent > 0);
    float old_integral = control.left.integral_percent;
    target.right_mm_s = 0;
    duty = SpeedControl_Update(&control,&test_speed,target,&motor,100);
    assert(duty.right_percent == 0 && control.right.integral_percent == 0);
    assert(control.left.integral_percent == old_integral); /* 同一编码器样本不会二次积分 */

    motor.speed_sample_ms += SPEED_PERIOD_MS;
    target.left_mm_s = 4;
    duty = SpeedControl_Update(&control,&test_speed,target,&motor,100);
    assert(control.left.target_mm_s == 4);
    old_integral = control.left.integral_percent;
    motor.speed_sample_ms += SPEED_PERIOD_MS;
    duty = SpeedControl_Update(&control,&test_speed,target,&motor,10);
    assert(duty.left_percent == 10 && control.left.integral_percent == old_integral);
    motor.left_mm_s = 500;
    motor.speed_sample_ms += SPEED_PERIOD_MS;
    duty = SpeedControl_Update(&control,&test_speed,target,&motor,100);
    assert(duty.left_percent == 0 && control.left.integral_percent == old_integral);

    SpeedProfile filtered = test_speed;
    filtered.filter_tau_ms = 15;
    control = (SpeedControl){.last_sample_ms=100};
    motor.speed_sample_ms = 105;
    motor.left_mm_s = 0;
    (void)SpeedControl_Update(&control,&filtered,(WheelSpeed){70,70},&motor,100);
    motor.left_mm_s = 100;
    motor.speed_sample_ms = 110;
    (void)SpeedControl_Update(&control,&filtered,(WheelSpeed){70,70},&motor,100);
    assert(control.left.measured_mm_s == 25);
    control.left.integral_percent = 4.999f;
    motor.left_mm_s = 0;
    motor.speed_sample_ms = 115;
    (void)SpeedControl_Update(&control,&filtered,(WheelSpeed){70,70},&motor,100);
    assert(control.left.integral_percent == filtered.integral_max_percent);
}

static void TestMotorPwm(void)
{
    /* 前进、反转和零请求验证四路实际 CCR 值，并让放行计时跨过 tick 回绕。 */
    mock_tick = UINT32_MAX - 1u;
    assert(Motor_Init(&defaults));
    assert(!Motor_Read()->run_request && Motor_Read()->braking);
    Motor_Enable();
    assert(!Motor_Read()->run_request && Motor_Read()->braking);
    Motor_TakeControl();
    Motor_Set(25,-50);
    Motor_Enable();
    Motor_Update();
    for (unsigned i = 0; i < 4; ++i) {
        assert(htim1.Instance->CCR[i] == 8500);
    }
    mock_tick = 0;
    Motor_Update();
    assert(htim1.Instance->CCR[0] == 2125 && htim1.Instance->CCR[1] == 0);
    assert(htim1.Instance->CCR[2] == 0 && htim1.Instance->CCR[3] == 4250);

    Motor_Set(-50,25);
    Motor_Update();
    assert(htim1.Instance->CCR[0] == 0 && htim1.Instance->CCR[1] == 4250);
    assert(htim1.Instance->CCR[2] == 2125 && htim1.Instance->CCR[3] == 0);

    Motor_Brake();
    assert(Motor_Read()->run_request);
    for (unsigned i = 0; i < 4; ++i) {
        assert(htim1.Instance->CCR[i] == 8500);
    }
    mock_tick = ENCODER_PERIOD_MS;
    --htim3.Instance->CNT;
    Motor_Update();
    assert(Motor_Read()->run_request && !Motor_IsStopped());
    assert(Motor_Read()->left_counts == 1 && Motor_Read()->left_mm_s > 0);
    mock_tick = ENCODER_SETTLED_MS;
    Motor_Update();
    assert(Motor_Read()->run_request && !Motor_IsStopped());
    mock_tick = ENCODER_PERIOD_MS + ENCODER_SETTLED_MS;
    Motor_Update();
    assert(Motor_IsStopped() && Motor_Read()->braking && mock_run_drops == 0);

    /* 保持 MCU_RUN，原地恢复运动不进入初次接管延时。 */
    Motor_Set(30,0);
    Motor_Enable();
    Motor_Update();
    assert(Motor_Read()->run_request && !Motor_IsStopped() && mock_run_drops == 0);
    assert(htim1.Instance->CCR[0] == 2550 && htim1.Instance->CCR[1] == 0);
    assert(htim1.Instance->CCR[2] == 8500 && htim1.Instance->CCR[3] == 8500);

    htim1.Instance->EGR = 0;
    Motor_Disable();
    assert(!Motor_Read()->run_request && Motor_Read()->braking);
    assert(mock_run_drops == 1 && mock_unbraked_run_drops == 0);
}

static void TestRange(void)
{
    RangeReading result = Ultrasonic_Decode(UINT32_MAX-300u,573u);
    assert(result.state == RANGE_VALID && result.pulse_us == 874 && result.distance_mm == 150);
    assert(Ultrasonic_Decode(0,40).state == RANGE_BAD_PULSE);
    assert(Ultrasonic_Decode(0,38000).state == RANGE_NO_ECHO);
    assert(Ultrasonic_Decode(0,40000).state == RANGE_BAD_PULSE);
    assert(Ultrasonic_Init());
    Ultrasonic_Update(60,0);
    Mock_EchoPulse(2000);
    Ultrasonic_Update(61,0);
    assert(Ultrasonic_Read(61).distance_mm == 343);
    assert(Ultrasonic_Read(61+RANGE_STALE_MS).state == RANGE_STALE);
    Ultrasonic_Update(120,0);
    Ultrasonic_Update(165,0);
    assert(Ultrasonic_Read(165).state == RANGE_TIMEOUT);
    Ultrasonic_Update(180,0);
    Ultrasonic_Update(225,0);
    Ultrasonic_Update(240,0);
    Ultrasonic_Update(285,0);
    assert(Ultrasonic_Read(285).state == RANGE_FAULT);
    Ultrasonic_Update(300,0);
    Mock_EchoPulse(38000);
    Ultrasonic_Update(301,0);
    assert(Ultrasonic_Read(301).state == RANGE_FAULT);
    Ultrasonic_Update(360,0);
    Mock_EchoPulse(38000);
    Ultrasonic_Update(361,0);
    assert(Ultrasonic_Read(361).state == RANGE_NO_ECHO);
}

static void StepApp(uint32_t through, uint32_t width_us, bool rolling)
{
    while (mock_tick < through) {
        ++mock_tick;
        unsigned last_trigger = mock_triggers;
        if (rolling && Motor_Read()->run_request && mock_tick%ENCODER_PERIOD_MS == 0u) {
            htim3.Instance->CNT += 2 * CAR_LEFT_ENCODER_SIGN;
            htim4.Instance->CNT += 2 * CAR_RIGHT_ENCODER_SIGN;
        }
        App_Update();
        if (mock_triggers != last_trigger && width_us != 0u) {
            Mock_EchoPulse(width_us);
        }
    }
}

static void StartApp(void)
{
    GPIOB->levels |= PROBE_KEY_Pin | L4_Pin | R4_Pin;
    App_Init(150, TRACK_DRIVE_OPEN_LOOP, NULL);
    StepApp(400,2200,false);
    assert(Motor_IsStopped());
}

static void TestStartup(void)
{
    /* 上电时已有高电平不能跨过启动联锁。四路 PWM 可以初始化为制动。 */
    GPIOB->levels |= RUN_EN_Pin;
    StartApp();
    assert(App_Status()->state == CAR_IDLE && !Motor_Read()->run_request && mock_pwm_starts == 4);
    assert((GPIOB->levels & (MCU_RUN_Pin | LASER_EN_Pin)) == 0);
    for (unsigned i = 0; i < 4; ++i) {
        assert(htim1.Instance->CCR[i] == htim1.Instance->ARR + 1u);
    }
    GPIOB->levels &= ~RUN_EN_Pin;
    StepApp(440,2200,false);
    GPIOB->levels |= RUN_EN_Pin;
    StepApp(490,2200,true);
    assert(App_Status()->state == CAR_TRACKING && Motor_Read()->run_request);
    GPIOB->levels &= ~RUN_EN_Pin;
    App_Update();
    assert(App_Status()->state == CAR_FAULT && App_Status()->reason == CAR_REASON_RUN_EN);
    assert((GPIOB->levels & (MCU_RUN_Pin | LASER_EN_Pin)) == 0);
    assert(mock_run_drops == 1 && mock_unbraked_run_drops == 0);
    GPIOB->levels |= RUN_EN_Pin;
    StepApp(550,2200,false);
    assert(App_Status()->state == CAR_FAULT && !Motor_Read()->run_request);
}

static void TestParking(void)
{
    StartApp();
    GPIOB->levels |= RUN_EN_Pin;
    StepApp(410,2200,false);
    GPIOB->levels &= ~RUN_EN_Pin;
    StepApp(440,2200,false);
    assert(App_Status()->state == CAR_IDLE);
    GPIOB->levels |= RUN_EN_Pin;
    StepApp(490,2200,true);
    assert(App_Status()->state == CAR_TRACKING && Motor_Read()->run_request);
    StepApp(541,700,true);
    assert(App_Status()->state == CAR_STOPPING && App_Status()->reason == CAR_REASON_OBSTACLE);
    assert(htim1.Instance->CCR[0] == 8500 && htim1.Instance->CCR[3] == 8500);
    StepApp(550,700,false);
    assert(Motor_Read()->run_request && Motor_Read()->braking && !Motor_IsStopped());
    StepApp(800,2200,false);
    assert(App_Status()->buzzer_on && Motor_IsStopped() && Motor_Read()->run_request);
    StepApp(1750,2200,false);
    assert(App_Status()->state == CAR_WAIT_PROBE && !App_Status()->buzzer_on);
    StepApp(1800,2200,false);
    assert(App_Status()->state == CAR_WAIT_PROBE);
    GPIOB->levels &= ~PROBE_KEY_Pin;
    StepApp(1810,2200,false);
    GPIOB->levels |= PROBE_KEY_Pin;
    StepApp(1850,2200,false);
    assert(App_Status()->state == CAR_WAIT_PROBE);
    GPIOB->levels &= ~PROBE_KEY_Pin;
    StepApp(1880,2200,false);
    assert(App_Status()->state == CAR_PROBING && !App_Status()->optical_on);
    assert(App_Target()->phase == TARGET_SCAN && Motor_Read()->run_request && mock_run_drops == 0);
    GPIOB->levels &= ~RUN_EN_Pin;
    StepApp(1900,2200,false);
    assert(App_Status()->state == CAR_FAULT && App_Status()->reason == CAR_REASON_RUN_EN);
    assert(!Motor_Read()->run_request && !App_Status()->optical_on);
}

static void TestTrackingWithoutUltrasonicStop(void)
{
    GPIOB->levels |= PROBE_KEY_Pin | L4_Pin | R4_Pin;
    App_Init(0, TRACK_DRIVE_OPEN_LOOP, NULL);
    StepApp(400,0,false);
    assert(App_Status()->state == CAR_IDLE && !Motor_Read()->run_request);
    assert(Ultrasonic_Read(mock_tick).state == RANGE_FAULT);

    /* 测距无回波时也要等到原有的启动上升沿。 */
    GPIOB->levels |= RUN_EN_Pin;
    StepApp(490,0,true);
    assert(App_Status()->state == CAR_TRACKING && Motor_Read()->run_request);
    assert(Motor_Read()->requested.left_percent == CAR_DEFAULT_SPEED_PERCENT);

    StepApp(690,700,true);
    RangeReading range = Ultrasonic_Read(mock_tick);
    assert(range.state == RANGE_VALID && range.distance_mm <= 150);
    assert(App_Status()->state == CAR_TRACKING && !Motor_Read()->braking);
    assert(Motor_Read()->requested.right_percent == CAR_DEFAULT_SPEED_PERCENT);
    assert((GPIOB->levels & LASER_EN_Pin) == 0);

    GPIOB->levels &= ~RUN_EN_Pin;
    App_Update();
    assert(App_Status()->state == CAR_FAULT && App_Status()->reason == CAR_REASON_RUN_EN);
    assert(Motor_Read()->braking && !Motor_Read()->run_request);
    assert(mock_run_drops == 1 && mock_unbraked_run_drops == 0);
}

static void TestEncoderProgressTimeout(void)
{
    GPIOB->levels |= PROBE_KEY_Pin | L4_Pin | R4_Pin;
    App_Init(0, TRACK_DRIVE_OPEN_LOOP, NULL);
    StepApp(400,0,false);
    GPIOB->levels |= RUN_EN_Pin;
    StepApp(400 + BUTTON_DEBOUNCE_MS + 1,0,false);
    assert(App_Status()->state == CAR_TRACKING && Motor_Read()->run_request);
    uint32_t started_ms = App_Status()->state_entered_ms;

    /* 两轮完全无反馈，确认超时前仍可量 PWM，到限后立即撤销驱动请求。 */
    StepApp(started_ms + ENCODER_PROGRESS_TIMEOUT_MS - 1,0,false);
    assert(App_Status()->state == CAR_TRACKING && Motor_Read()->run_request);
    assert(htim1.Instance->CCR[0] > 0 && htim1.Instance->CCR[1] == 0);
    assert(htim1.Instance->CCR[2] > 0 && htim1.Instance->CCR[3] == 0);

    StepApp(started_ms + ENCODER_PROGRESS_TIMEOUT_MS + MOTOR_CONTROL_SETTLE_MS + ENCODER_PERIOD_MS + 1,0,false);
    assert(App_Status()->state == CAR_FAULT && App_Status()->reason == CAR_REASON_ENCODER);
    assert(Motor_Read()->braking && !Motor_Read()->run_request);
    assert(mock_run_drops == 1 && mock_unbraked_run_drops == 0);
    for (unsigned i = 0; i < 4; ++i) {
        assert(htim1.Instance->CCR[i] == htim1.Instance->ARR + 1u);
    }
}

static void TestSpeedApplication(void)
{
    GPIOB->levels |= PROBE_KEY_Pin | L4_Pin | R4_Pin;
    App_Init(150, TRACK_DRIVE_SPEED_PI, &test_speed);
    StepApp(400,2200,false);
    GPIOB->levels |= RUN_EN_Pin;
    StepApp(490,2200,true);
    assert(App_Status()->state == CAR_TRACKING && Motor_Read()->run_request);
    assert(Motor_Read()->requested.left_percent > 0 && Motor_Read()->requested.right_percent > 0);

    GPIOB->levels &= ~(L4_Pin | R4_Pin);
    R1_GPIO_Port->levels |= R1_Pin;
    StepApp(510,2200,true);
    assert(Motor_Read()->requested.left_percent > 0 && Motor_Read()->requested.right_percent == 0);
    assert(htim1.Instance->CCR[2] == 8500 && htim1.Instance->CCR[3] == 8500);
    uint32_t through_ms = mock_tick + ENCODER_PROGRESS_TIMEOUT_MS + 50;
    while (mock_tick < through_ms) {
        if ((mock_tick + 1) % ENCODER_PERIOD_MS == 0u) {
            htim3.Instance->CNT += 2 * CAR_LEFT_ENCODER_SIGN;
        }
        StepApp(mock_tick + 1,2200,false);
    }
    assert(App_Status()->state == CAR_TRACKING && Motor_Read()->encoder_ok);
    StepApp(mock_tick + 150,700,true);
    assert(App_Status()->state == CAR_STOPPING && Motor_Read()->braking);
}

static void TestTrackingRejectsAllBlack(void)
{
    GPIOA->levels |= L1_Pin | R1_Pin;
    GPIOB->levels |= PROBE_KEY_Pin | L2_Pin | L3_Pin | L4_Pin | R4_Pin | R3_Pin | R2_Pin;
    App_Init(150, TRACK_DRIVE_SPEED_PI, &test_speed);
    StepApp(400,2200,false);
    GPIOB->levels |= RUN_EN_Pin;
    StepApp(450,2200,true);
    assert(App_Status()->state == CAR_FAULT && App_Status()->reason == CAR_REASON_INIT);
    assert(!Motor_Read()->run_request && !App_Calibration()->active);
}

static void TestStraightSpeedApplication(void)
{
    GPIOA->levels |= L1_Pin | R1_Pin;
    GPIOB->levels |= PROBE_KEY_Pin | L2_Pin | L3_Pin | L4_Pin | R4_Pin | R3_Pin | R2_Pin;
    App_Init(150, TRACK_DRIVE_STRAIGHT_TEST, &default_speed_profile);
    StepApp(400,2200,false);
    assert(App_Status()->state == CAR_IDLE && !Motor_Read()->run_request);
    GPIOB->levels |= RUN_EN_Pin;
    StepApp(490,2200,true);
    assert(App_Status()->state == CAR_TRACKING && Motor_Read()->run_request);
    assert(Motor_Read()->requested.left_percent > 0 && Motor_Read()->requested.right_percent > 0);
    uint32_t stop_ms = App_Status()->state_entered_ms + 2000u;
    StepApp(stop_ms - 1,2200,true);
    assert(App_Status()->state == CAR_TRACKING);
    StepApp(stop_ms,2200,true);
    assert(App_Status()->state == CAR_FINISHED && App_Status()->reason == CAR_REASON_COMPLETE);
    assert(Motor_Read()->braking && Motor_Read()->run_request && !App_Status()->optical_on);
    assert(Motor_Read()->requested.left_percent == 0 && Motor_Read()->requested.right_percent == 0);
}

static void TestDefaultSpeedApplication(void)
{
    GPIOB->levels |= PROBE_KEY_Pin | L4_Pin | R4_Pin;
    App_Init(150, TRACK_DRIVE_SPEED_PI, &default_speed_profile);
    StepApp(400,2200,false);
    GPIOB->levels |= RUN_EN_Pin;
    StepApp(680,2200,true);
    assert(App_Status()->state == CAR_TRACKING && Motor_Read()->run_request);
    WheelDuty centered = Motor_Read()->requested;
    assert(centered.left_percent > 0 && centered.right_percent > 0);
    assert(centered.left_percent <= CAR_SPEED_PWM_MAX_PERCENT);
    assert(centered.right_percent <= CAR_SPEED_PWM_MAX_PERCENT);

    GPIOB->levels &= ~(L4_Pin | R4_Pin);
    R1_GPIO_Port->levels |= R1_Pin;
    StepApp(710,2200,true);
    assert(Motor_Read()->requested.right_percent < centered.right_percent);

    R1_GPIO_Port->levels &= ~R1_Pin;
    GPIOB->levels |= L4_Pin | R4_Pin;
    uint32_t through_ms = mock_tick + ENCODER_PROGRESS_TIMEOUT_MS + 100;
    while (mock_tick < through_ms && App_Status()->state == CAR_TRACKING) {
        if ((mock_tick + 1) % ENCODER_PERIOD_MS == 0u) {
            htim4.Instance->CNT += 2 * CAR_RIGHT_ENCODER_SIGN;
        }
        StepApp(mock_tick + 1,2200,false);
    }
    assert(App_Status()->state == CAR_FAULT && App_Status()->reason == CAR_REASON_ENCODER);
    assert(Motor_Read()->braking && !Motor_Read()->run_request && !App_Status()->optical_on);
}

static void TestCalibration(void)
{
    GPIOA->levels |= L1_Pin | R1_Pin;
    GPIOB->levels |= PROBE_KEY_Pin | L2_Pin | L3_Pin | L4_Pin | R4_Pin | R3_Pin | R2_Pin;
    App_Init(150, TRACK_DRIVE_CALIBRATION, NULL);
    StepApp(400,2200,false);
    assert(!App_Calibration()->active && !Motor_Read()->run_request);
    GPIOB->levels |= RUN_EN_Pin;
    StepApp(450,2200,true);
    assert(App_Calibration()->active && App_Calibration()->samples == 0);
    assert(Motor_Read()->requested.left_percent == CAR_CALIBRATION_PWM_PERCENT);
    uint32_t through_ms = mock_tick + CALIBRATION_SETTLE_MS + CALIBRATION_SAMPLE_MS;
    while (mock_tick < through_ms) {
        if ((mock_tick + 1) % ENCODER_PERIOD_MS == 0u) {
            htim3.Instance->CNT += 2 * CAR_LEFT_ENCODER_SIGN;
            htim4.Instance->CNT += 3 * CAR_RIGHT_ENCODER_SIGN;
        }
        StepApp(mock_tick + 1,2200,false);
    }
    const MotorCalibration *result = App_Calibration();
    float mm_per_count = CAR_PI * CAR_WHEEL_DIAMETER_MM / CAR_DEFAULT_COUNTS_PER_REV;
    assert(result->complete && !result->active);
    assert(result->samples == CALIBRATION_SAMPLE_MS / ENCODER_PERIOD_MS);
    assert(result->trace_count >= CALIBRATION_SETTLE_MS / ENCODER_PERIOD_MS - 1);
    assert(result->trace[result->trace_count - 1].elapsed_ms < CALIBRATION_SETTLE_MS);
    assert(fabsf(result->mean.left_mm_s - 400 * mm_per_count) < 0.01f);
    assert(fabsf(result->mean.right_mm_s - 600 * mm_per_count) < 0.01f);
    assert(App_Status()->state == CAR_FINISHED && Motor_Read()->braking && Motor_Read()->run_request);
    assert(!App_Status()->optical_on);
}

static void TestCalibrationAbort(void)
{
    GPIOB->levels |= PROBE_KEY_Pin | L4_Pin | R4_Pin;
    App_Init(150, TRACK_DRIVE_CALIBRATION, NULL);
    StepApp(400,2200,false);
    GPIOB->levels |= RUN_EN_Pin;
    StepApp(490,2200,true);
    assert(App_Calibration()->active);
    StepApp(620,700,true);
    assert(App_Status()->state == CAR_FAULT && App_Status()->reason == CAR_REASON_OBSTACLE);
    assert(!App_Calibration()->active && !App_Calibration()->complete);
    assert(Motor_Read()->braking && !Motor_Read()->run_request && !App_Status()->optical_on);
}

/* 独立模拟器通过四条边求第一处交点，不借用待测拟合器。 */
static float SyntheticRange(CarPose pose, int16_t servo, TargetModel model)
{
    float origin_x = pose.x_mm + CAR_SENSOR_FORWARD_MM*cosf(pose.heading_rad) - model.center.x_mm;
    float origin_y = pose.y_mm + CAR_SENSOR_FORWARD_MM*sinf(pose.heading_rad) - model.center.y_mm;
    float local_x = origin_x*cosf(model.yaw_rad)+origin_y*sinf(model.yaw_rad);
    float local_y = -origin_x*sinf(model.yaw_rad)+origin_y*cosf(model.yaw_rad);
    float bearing = pose.heading_rad + (float)servo*(CAR_PI/180.0f)-model.yaw_rad;
    float dx = cosf(bearing), dy = sinf(bearing);
    float result = 10000;
    for (int sign = -1; sign <= 1; sign += 2) {
        float x = (float)sign*TARGET_LENGTH_MM*0.5f;
        float y = (float)sign*TARGET_WIDTH_MM*0.5f;
        if (fabsf(dx) > 0.0001f) {
            float d = (x-local_x)/dx;
            if (d > 0 && fabsf(local_y+d*dy) <= TARGET_WIDTH_MM*0.5f) {
                result = fminf(result,d);
            }
        }
        if (fabsf(dy) > 0.0001f) {
            float d = (y-local_y)/dy;
            if (d > 0 && fabsf(local_x+d*dx) <= TARGET_LENGTH_MM*0.5f) {
                result = fminf(result,d);
            }
        }
    }
    return result;
}

static void TestTargetGeometry(void)
{
    TargetModel actual = {.center={280,6},.yaw_rad=1.54f};
    Target target = {0};
    for (int16_t angle = -36; angle <= 36; angle += 3) {
        float distance = SyntheticRange((CarPose){0},angle,actual);
        if (distance < TARGET_MAX_SCAN_MM && angle != 6 && angle != -9) {
            float noise = (float)((angle+36)%5 - 2);
            target.observations[target.count++] = Target_Observe((CarPose){0},angle,distance+noise);
        }
    }
    target.observations[target.count++] = Target_Observe((CarPose){0},31,95);
    target.observations[target.count++] = Target_Observe((CarPose){0},-36,360);
    Target_FitBegin(&target);
    while (!Target_FitStep(&target,20)) { }
    printf("model=(%.1f,%.1f,%.2f) inliers=%u\n",(double)target.best.center.x_mm,
           (double)target.best.center.y_mm,(double)target.best.yaw_rad,target.best.inliers);
    assert(target.fit_valid && hypotf(target.best.center.x_mm-actual.center.x_mm,
                                      target.best.center.y_mm-actual.center.y_mm) < 30);
    assert(fabsf(sinf(target.best.yaw_rad-actual.yaw_rad)) < 0.3f);
    const float margin = 150;
    for (unsigned face = 0; face < 4; ++face) {
        Point start = Target_StopPoint(actual,face);
        Point destination = Target_StopPoint(actual,(face+2u)%4u);
        Point center = Target_FaceCenter(actual,face);
        assert(fabsf(hypotf(start.x_mm-center.x_mm,start.y_mm-center.y_mm)-TARGET_STANDOFF_MM) < 0.01f);
        TargetRoute route;
        assert(!Target_SegmentClear(actual,start,destination,margin));
        assert(Target_FindRoute(actual,start,destination,margin,NULL,&route) && route.count >= 3);
        for (unsigned i = 0; i < route.count; ++i) {
            assert(Target_SegmentClear(actual,start,route.waypoint[i],margin));
            start = route.waypoint[i];
        }
    }
    TargetRoute route;
    assert(!Target_FindRoute(actual,actual.center,(Point){0,0},margin,NULL,&route));
}

static void TestTargetFailures(void)
{
    Target target;
    Target_Start(&target,UINT32_MAX-200);
    TargetInput input = {.now_ms=PROBE_TIMEOUT_MS-201,.stopped=true,.motion_allowed=true};
    (void)Target_Update(&target,input);
    assert(target.phase == TARGET_FAILED && target.failure == TARGET_TIMEOUT);
    Target_Start(&target,0);
    target.phase = TARGET_IDENTIFY;
    Target_FitBegin(&target);
    input.now_ms = 10;
    (void)Target_Update(&target,input);
    assert(target.phase == TARGET_SCAN && target.scan_failures == 1 && target.scan_step_deg == SCAN_FINE_STEP_DEG);
    target.scan_failures = SCAN_MAX_RETRIES;
    target.phase = TARGET_IDENTIFY;
    (void)Target_Update(&target,input);
    assert(target.phase == TARGET_FAILED && target.failure == TARGET_WEAK_SCAN);
    Target_Start(&target,0);
    target.phase=TARGET_FIRE;
    input.motion_allowed=true;
    input.stopped=false;
    assert(!Target_Update(&target,input).mark && target.failure == TARGET_INTERLOCK);
    Target_Start(&target,0);
    target.phase=TARGET_FIRE;
    input.stopped=true;
    input.motion_allowed=false;
    assert(!Target_Update(&target,input).mark && target.failure == TARGET_INTERLOCK);
    input.motion_allowed=true;
    Target_Start(&target,0);
    target.phase=TARGET_MOVE;
    target.model=(TargetModel){.center={0,0},.yaw_rad=0};
    target.route.waypoint[0]=(Point){300,0};
    assert(!Target_Update(&target,input).move && target.failure == TARGET_BLOCKED);

    Target_Start(&target,0);
    target.phase=TARGET_MOVE;
    target.model=(TargetModel){.center={300,600},.yaw_rad=0};
    target.face=3;
    target.route.waypoint[0]=(Point){300,0};
    input.now_ms=300;
    input.range=(RangeReading){.state=RANGE_VALID,.distance_mm=100,.trigger_ms=300,.angle_deg=0};
    input.stopped=false;
    assert(!Target_Update(&target,input).move && target.phase==TARGET_PLAN && target.blockage_seen);
    input.stopped=true;
    assert(!Target_Update(&target,input).move && target.failure==TARGET_BLOCKED);
}

static void TestTargetMission(void)
{
    TargetModel actual = {.center={280,6},.yaw_rad=1.54f};
    Target target;
    Target_Start(&target,0);
    TargetInput input = {.stopped=true,.motion_allowed=true};
    TargetOutput output = {.servo_deg=SCAN_MIN_DEG};
    unsigned emitted_ticks[4] = {0};
    uint32_t last_motion_ms = 0;
    for (uint32_t now = TARGET_PERIOD_MS; now < PROBE_TIMEOUT_MS; now += TARGET_PERIOD_MS) {
        input.now_ms = now;
        input.stopped = now - last_motion_ms >= ENCODER_SETTLED_MS;
        if (now % RANGE_PERIOD_MS == 0u) {
            uint32_t seq = input.range.sequence+1;
            float distance = SyntheticRange(input.pose,output.servo_deg,actual);
            RangeState state = distance < TARGET_MAX_SCAN_MM && seq % 31u != 0 ? RANGE_VALID : RANGE_NO_ECHO;
            int noise_mm = (int)(seq % 5u)-2;
            input.range = (RangeReading){.sequence=seq,.trigger_ms=now,.updated_ms=now,
                .angle_deg=output.servo_deg,.state=state,
                .distance_mm=state == RANGE_VALID ? (uint16_t)(distance+(float)noise_mm) : 0};
        }
        output = Target_Update(&target,input);
        assert(!(output.move && output.mark));
        if (output.mark) {
            assert(input.stopped);
            ++emitted_ticks[target.face];
        }
        if (output.move) {
            last_motion_ms=now;
            Motor_Integrate(&input.pose,output.duty.left_percent*0.07f,output.duty.right_percent*0.07f,78);
            assert(Target_SegmentClear(actual,(Point){input.pose.x_mm,input.pose.y_mm},
                                      (Point){input.pose.x_mm,input.pose.y_mm},128.0f));
        }
        if (target.phase == TARGET_DONE || target.phase == TARGET_FAILED) {
            printf("mission t=%lu phase=%d reason=%d emitted=%u\n",(unsigned long)now,
                   target.phase,target.failure,target.emitted_mask);
            break;
        }
    }
    assert(target.phase == TARGET_DONE && target.emitted_mask == 15);
    for (unsigned face = 0; face < 4; ++face) {
        assert(emitted_ticks[face] == MARK_DURATION_MS/TARGET_PERIOD_MS);
    }
}

static void SimulateProbe(bool interrupt_marking)
{
    StartApp();
    GPIOB->levels |= RUN_EN_Pin;
    StepApp(490,2200,true);
    StepApp(541,700,true);
    StepApp(1770,2200,false);
    assert(App_Status()->state == CAR_WAIT_PROBE);
    GPIOB->levels &= ~PROBE_KEY_Pin;
    StepApp(1800,2200,false);
    assert(App_Status()->state == CAR_PROBING);

    const CarPose start = Motor_Read()->pose;
    TargetModel model = {.center={start.x_mm+280,start.y_mm+6},.yaw_rad=1.54f};
    const float counts_per_mm = CAR_DEFAULT_COUNTS_PER_REV/(CAR_PI*CAR_WHEEL_DIAMETER_MM);
    /* 按 16 位计数器解释初值，避免回绕后的无符号大数吞掉每步小增量。 */
    float left_counts = (float)(int16_t)(uint16_t)htim3.Instance->CNT;
    float right_counts = (float)(int16_t)(uint16_t)htim4.Instance->CNT;
    bool motion_after_mark = false;
    while (mock_tick < 1800u + PROBE_TIMEOUT_MS && App_Status()->state == CAR_PROBING) {
        ++mock_tick;
        const MotorStatus *motor = Motor_Read();
        if (motor->run_request && !motor->braking) {
            motion_after_mark |= App_Target()->emitted_mask != 0u;
            left_counts += motor->requested.left_percent * 0.007f * counts_per_mm * CAR_LEFT_ENCODER_SIGN;
            right_counts += motor->requested.right_percent * 0.007f * counts_per_mm * CAR_RIGHT_ENCODER_SIGN;
            htim3.Instance->CNT = (uint16_t)lroundf(left_counts);
            htim4.Instance->CNT = (uint16_t)lroundf(right_counts);
        }
        unsigned previous_triggers = mock_triggers;
        App_Update();
        assert(Motor_Read()->run_request && mock_run_drops == 0);
        assert((GPIOB->levels & MCU_RUN_Pin) != 0u);
        if (App_Status()->optical_on) {
            assert(Motor_IsStopped() && App_Status()->buzzer_on);
            assert((GPIOB->levels & (LASER_EN_Pin | MCU_BUZZ_Pin)) == (LASER_EN_Pin | MCU_BUZZ_Pin));
            for (unsigned i = 0; i < 4; ++i) {
                assert(htim1.Instance->CCR[i] == 8500);
            }
            if (interrupt_marking) {
                break;
            }
        }
        if (mock_triggers != previous_triggers) {
            float distance = SyntheticRange(Motor_Read()->pose,App_Status()->servo_deg,model);
            uint32_t width = distance <= TARGET_MAX_SCAN_MM ? (uint32_t)lroundf(distance*2000/343) : 38000u;
            Mock_EchoPulse(width);
        }
    }
    if (!interrupt_marking) {
        assert(App_Status()->state == CAR_FINISHED && App_Target()->emitted_mask == 15);
        assert(motion_after_mark && Motor_IsStopped() && Motor_Read()->run_request);
        StepApp(mock_tick + 4000u,2200,false);
        assert(App_Status()->state == CAR_FINISHED && Motor_Read()->braking && mock_run_drops == 0);
        assert((GPIOB->levels & (MCU_RUN_Pin | LASER_EN_Pin | MCU_BUZZ_Pin)) == MCU_RUN_Pin);
        return;
    }

    assert(App_Status()->state == CAR_PROBING && App_Target()->phase == TARGET_FIRE);
    assert(Motor_IsStopped() && Motor_Read()->run_request);
    assert((GPIOB->levels & (LASER_EN_Pin | MCU_BUZZ_Pin)) == (LASER_EN_Pin | MCU_BUZZ_Pin));
    GPIOB->levels &= ~RUN_EN_Pin;
    App_Update();
    assert(App_Status()->state == CAR_FAULT && App_Status()->reason == CAR_REASON_RUN_EN);
    assert((GPIOB->levels & (LASER_EN_Pin | MCU_BUZZ_Pin | MCU_RUN_Pin)) == 0);
    assert(mock_run_drops == 1 && mock_unbraked_run_drops == 0);
}

static void TestOpticalInterlock(void)
{
    SimulateProbe(true);
}

static void TestFullProbe(void)
{
    SimulateProbe(false);
}

static void TestSignals(void)
{
    unsigned starts = 0, total = 0;
    bool previous = false;
    for (unsigned tick = 0; tick < 4000; ++tick) {
        bool signal = App_BeepPattern(tick);
        starts += signal && !previous;
        total += signal;
        previous = signal;
    }
    assert(starts == 9 && total == 3u*(2u*BEEP_SHORT_MS+BEEP_LONG_MS));
    GPIOB->levels |= LASER_EN_Pin;
    htim2.Channel = HAL_TIM_ACTIVE_CHANNEL_3;
    HAL_TIM_OC_DelayElapsedCallback(&htim2);
    assert((GPIOB->levels & LASER_EN_Pin) == 0);
    GPIOB->levels |= LASER_EN_Pin | MCU_RUN_Pin | MCU_BUZZ_Pin;
    App_EmergencyOutputs();
    assert((GPIOB->levels & (LASER_EN_Pin | MCU_RUN_Pin | MCU_BUZZ_Pin)) == 0);
    assert(mock_run_drops == 1 && mock_unbraked_run_drops == 0);
    assert((GPIOA->MODER & (GPIO_MODER_MODE8_Msk | GPIO_MODER_MODE11_Msk)) ==
           (GPIO_MODER_MODE8_Msk | GPIO_MODER_MODE11_Msk));
}

int main(int argc, char **argv)
{
    static const struct { const char *name; void (*run)(void); } tests[] = {
        {"startup",TestStartup},{"infrared",TestInfrared},{"tracking",TestTracking},{"encoder",TestEncoder},
        {"motor_pwm",TestMotorPwm},{"ranging",TestRange},{"parking",TestParking},
        {"tracking_without_ultrasonic_stop",TestTrackingWithoutUltrasonicStop},
        {"encoder_progress_timeout",TestEncoderProgressTimeout},
        {"speed_tracking",TestSpeedTracking},{"speed_control",TestSpeedControl},{"speed_application",TestSpeedApplication},
        {"tracking_rejects_all_black",TestTrackingRejectsAllBlack},
        {"straight_speed_application",TestStraightSpeedApplication},
        {"default_speed_application",TestDefaultSpeedApplication},
        {"calibration",TestCalibration},{"calibration_abort",TestCalibrationAbort},
        {"target_geometry",TestTargetGeometry},{"target_failures",TestTargetFailures},
        {"target_mission",TestTargetMission},{"optical_interlock",TestOpticalInterlock},{"full_probe",TestFullProbe},{"signal_timing",TestSignals}
    };
    assert(argc == 2);
    for (unsigned i = 0; i < sizeof tests/sizeof tests[0]; ++i) {
        if (strcmp(argv[1],tests[i].name) == 0) {
            tests[i].run();
            puts(tests[i].name);
            return 0;
        }
    }
    return 1;
}
