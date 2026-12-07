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

    /* 验证急 S 弯高速过零触发微分减速，而直道小幅回中不误减速。 */
    Tracking s_track = {0};
    TrackingSpeedConfig s_cfg = default_speed_profile.line;
    IrReading right_mid = Infrared_Decode(0x60,&defaults); /* error = +4 */
    IrReading right_one = Infrared_Decode(0x10,&defaults); /* error = +1 */
    assert(Tracking_UpdateSpeed(&s_track,&s_cfg,right_mid,100,0,&target) == TRACK_OK);
    assert(Tracking_UpdateSpeed(&s_track,&s_cfg,center,120,0,&target) == TRACK_OK);
    assert(fabsf(s_track.derivative) > CAR_SPEED_S_CURVE_RATE_THRESHOLD);
    assert(s_track.last_base_mm_s < s_cfg.cruise_mm_s - 50.0f);

    s_track = (Tracking){0};
    assert(Tracking_UpdateSpeed(&s_track,&s_cfg,right_one,100,0,&target) == TRACK_OK);
    assert(Tracking_UpdateSpeed(&s_track,&s_cfg,center,120,0,&target) == TRACK_OK);
    assert(fabsf(s_track.derivative) <= CAR_SPEED_S_CURVE_RATE_THRESHOLD);
    assert(s_track.last_base_mm_s == s_cfg.cruise_mm_s);

    /* 验证单格缺口 0xb0 (10110000) 在闭环内直接修补为单线 0xf0 (e=+4.0) 且保留连续微分 D。 */
    IrReading gap_glitch = Infrared_Decode(0xb0,&defaults);
    assert(gap_glitch.state == IR_MULTIPLE);
    s_track = (Tracking){0};
    assert(Tracking_UpdateSpeed(&s_track,&s_cfg,Infrared_Decode(0x30,&defaults),200,0,&target) == TRACK_OK);
    assert(Tracking_UpdateSpeed(&s_track,&s_cfg,gap_glitch,220,10,&target) == TRACK_OK);
    assert(s_track.previous_error == 4.0f && s_track.derivative > 0.0f && !s_track.recovering);

    /* 验证真正双线 0x81 (10000001) 不被误修补：<=30ms 平滑保速，超时后退回低速找线与丢线停机。 */
    IrReading dual_line = Infrared_Decode(0x81,&defaults);
    assert(dual_line.state == IR_MULTIPLE);
    s_track = (Tracking){0};
    assert(Tracking_UpdateSpeed(&s_track,&s_cfg,Infrared_Decode(0x30,&defaults),200,0,&target) == TRACK_OK);
    float prev_base = s_track.last_base_mm_s;
    assert(Tracking_UpdateSpeed(&s_track,&s_cfg,dual_line,220,10,&target) == TRACK_RECOVERING);
    assert(s_track.last_base_mm_s == prev_base && s_track.last_base_mm_s > s_cfg.recovery_mm_s);
    assert(target.left_mm_s > target.right_mm_s);
    assert(Tracking_UpdateSpeed(&s_track,&s_cfg,dual_line,220u + CAR_SPEED_IR_MULTIPLE_HOLD_MS + 2u,20,&target) == TRACK_RECOVERING);
    assert(s_track.last_base_mm_s == s_cfg.recovery_mm_s);
    assert(Tracking_UpdateSpeed(&s_track,&s_cfg,dual_line,220u + LINE_RECOVERY_MS,30,&target) == TRACK_STOP);

    /* 验证防跨端瞬移保护：+7 -> -7 在 120 ms 内必须拒收并维持原方向找线，超过 120 ms 允许重新捕获。 */
    s_track = (Tracking){0};
    IrReading far_right = Infrared_Decode(0x80,&defaults); /* +7 */
    IrReading far_left = Infrared_Decode(0x01,&defaults);  /* -7 */
    assert(Tracking_UpdateSpeed(&s_track,&s_cfg,far_right,300,0,&target) == TRACK_OK);
    assert(Tracking_UpdateSpeed(&s_track,&s_cfg,far_left,340,10,&target) == TRACK_RECOVERING);
    assert(s_track.previous_error == 7.0f && target.left_mm_s > target.right_mm_s);
    assert(Tracking_UpdateSpeed(&s_track,&s_cfg,far_left,450,20,&target) == TRACK_OK);
    assert(s_track.previous_error == -7.0f && target.right_mm_s > target.left_mm_s);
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

    /* 停稳制动后允许 <6 脉冲(~0.9 mm)回差/蜂鸣器微振不破停稳；真实滑动 >=6 脉冲立即判未停稳。 */
    mock_tick += ENCODER_PERIOD_MS;
    htim3.Instance->CNT -= 2;
    Motor_Update();
    assert(Motor_IsStopped());
    mock_tick += ENCODER_PERIOD_MS;
    htim3.Instance->CNT -= 4;
    Motor_Update();
    assert(!Motor_IsStopped());
    mock_tick += ENCODER_SETTLED_MS;
    Motor_Update();
    assert(Motor_IsStopped());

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
    /* 遇障停车先装四路全高再撤销 MCU_RUN 以点亮硬件刹车灯 LED1，且无争用丢权。 */
    assert(!Motor_Read()->run_request && mock_unbraked_run_drops == 0);
    StepApp(550,700,false);
    assert(!Motor_Read()->run_request && Motor_Read()->braking && !Motor_IsStopped());
    StepApp(800,2200,false);
    assert(App_Status()->buzzer_on && Motor_IsStopped() && !Motor_Read()->run_request);
    StepApp(1750,2200,false);
    assert(App_Status()->state == CAR_WAIT_PROBE && !App_Status()->buzzer_on && !Motor_Read()->run_request);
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
    assert(App_Target()->phase == TARGET_SCAN && Motor_Read()->run_request && mock_unbraked_run_drops == 0);
    GPIOB->levels &= ~RUN_EN_Pin;
    StepApp(1900,2200,false);
    assert(App_Status()->state == CAR_FAULT && App_Status()->reason == CAR_REASON_RUN_EN);
    assert(!Motor_Read()->run_request && !App_Status()->optical_on);
    /* 锁存首次遇障停车快照，不应被后续关停 RUN_EN 覆盖。 */
    assert(App_FaultSnapshot()->event_type == 2u && App_FaultSnapshot()->reason == CAR_REASON_OBSTACLE);
    assert(App_FaultSnapshot()->range_state == RANGE_VALID && App_FaultSnapshot()->range_distance_mm <= 150u);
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
    assert(App_FaultSnapshot()->event_type == 1u && App_FaultSnapshot()->ir_state == IR_ALL_BLACK);
    assert((App_FaultSnapshot()->flags & 0x07u) == 0x03u); /* timing=1, range_ok=1, ir_ok=0 */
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

    /* 验证 500->290 mm 障碍预减速带（单测 stop=150，500->150 区间）：240 mm (1400 us) 高速接近触发 B1 预制动。 */
    uint32_t prebrake_end = mock_tick + 120u;
    while (mock_tick < prebrake_end) {
        if ((mock_tick + 1) % ENCODER_PERIOD_MS == 0u) {
            htim3.Instance->CNT += 18 * CAR_LEFT_ENCODER_SIGN;
            htim4.Instance->CNT += 18 * CAR_RIGHT_ENCODER_SIGN;
        }
        StepApp(mock_tick + 1, 1400, false);
    }
    assert(App_Status()->state == CAR_TRACKING && Motor_Read()->run_request);
    assert(Motor_Read()->command.left.mode == WHEEL_ACT_DYNAMIC_BRAKE);
    assert(Motor_Read()->command.right.mode == WHEEL_ACT_DYNAMIC_BRAKE);
    /* 障碍移除（549 mm = 3200 us > 500 mm）后恢复正向驱动。 */
    StepApp(mock_tick + 90u, 3200, true);
    assert(App_Status()->state == CAR_TRACKING);
    assert(Motor_Read()->command.left.mode == WHEEL_ACT_DRIVE_FAST_DECAY);
    centered = Motor_Read()->requested;

    GPIOB->levels &= ~(L4_Pin | R4_Pin);
    R1_GPIO_Port->levels |= R1_Pin;
    StepApp(mock_tick + 30u,3200,true);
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

    /* 实车 26 点 HC-SR04 扫描回归验证：15 点纸盒近景(279~307 mm) + 11 点背景杂波(559~575 mm)必须稳定拟合成功。 */
    static const struct { float ang_deg; float dist_mm; } real_scan[] = {
        {-71.1f,307},{-68.1f,293},{-65.1f,284},{-62.1f,301},{-59.1f,296},
        {-56.1f,279},{-53.1f,279},{-50.1f,279},{-47.1f,279},{-44.1f,279},
        {-41.1f,279},{-38.1f,287},{-35.1f,302},{-32.1f,301},{-29.1f,301},
        {-26.1f,575},{-23.1f,575},{-17.1f,574},{-14.1f,574},{-11.1f,564},
        {-8.1f,564},{-5.1f,564},{-2.1f,559},{0.9f,559},{3.9f,564},{4.9f,559}
    };
    Target real_t = {0};
    CarPose real_pose = {.x_mm = 525.6f - CAR_SENSOR_FORWARD_MM * cosf(-51.1f * (CAR_PI / 180.0f)),
                         .y_mm = -414.2f - CAR_SENSOR_FORWARD_MM * sinf(-51.1f * (CAR_PI / 180.0f)),
                         .heading_rad = -51.1f * (CAR_PI / 180.0f)};
    for (unsigned i = 0; i < sizeof real_scan / sizeof real_scan[0]; ++i) {
        int16_t servo = (int16_t)lroundf(real_scan[i].ang_deg - (-51.1f));
        real_t.observations[real_t.count++] = Target_Observe(real_pose, servo, real_scan[i].dist_mm);
    }
    Target_FitBegin(&real_t);
    assert(real_t.count == 15u);
    while (!Target_FitStep(&real_t, 20)) { }
    printf("real_scan model=(%.1f,%.1f,%.2f) inliers=%u err=%.1f\n",
           (double)real_t.best.center.x_mm, (double)real_t.best.center.y_mm,
           (double)real_t.best.yaw_rad, real_t.best.inliers, (double)real_t.best.error_mm);
    assert(real_t.fit_valid && real_t.best.inliers >= 10u && real_t.best.error_mm < 15.0f);

    /* 实车第二面（50 mm 窄面）13 点 HC-SR04 复扫回归验证：绕行后漂移 ~64 mm 且窄面被波束展宽至 ~133 mm，仍须重锚定成功。 */
    static const struct { int16_t servo_deg; float dist_mm; } real_face2[] = {
        {-12,200},{-9,213},{-6,238},{-3,190},{0,203},{3,229},{6,241},
        {9,219},{12,219},{15,219},{18,249},{21,229},{24,229}
    };
    Target face2_t = {.model = {.center = {606.8f, -61.9f}, .yaw_rad = 85.0f * (CAR_PI / 180.0f)},
                      .face = 2u, .refine = true};
    CarPose face2_pose = {.x_mm = 576.3f, .y_mm = -347.8f, .heading_rad = 85.5f * (CAR_PI / 180.0f)};
    for (unsigned i = 0; i < sizeof real_face2 / sizeof real_face2[0]; ++i) {
        face2_t.observations[face2_t.count++] = Target_Observe(face2_pose, real_face2[i].servo_deg, real_face2[i].dist_mm);
    }
    Target_FitBegin(&face2_t);
    while (!Target_FitStep(&face2_t, 20)) { }
    printf("real_face2 refine=(%.1f,%.1f,%.2f) inliers=%u err=%.1f\n",
           (double)face2_t.best.center.x_mm, (double)face2_t.best.center.y_mm,
           (double)face2_t.best.yaw_rad, face2_t.best.inliers, (double)face2_t.best.error_mm);
    assert(face2_t.fit_valid && face2_t.best.inliers >= 6u);
    assert(fabsf(face2_t.best.center.x_mm - 563.0f) < 25.0f && fabsf(face2_t.best.center.y_mm - (-128.0f)) < 25.0f);

    /* 实车第四轮 A 面（150 mm 长面）13 点回波回归验证：±15° 波束展宽至 246 mm 时不得滑偏至一侧或偏倾 10°。 */
    static const struct { float ang_deg; float dist_mm; } real_faceA[] = {
        {-26.3f,299},{-22.3f,273},{-18.3f,285},{-14.3f,267},{-10.3f,258},{-6.3f,267},
        {-2.3f,287},{1.7f,287},{5.7f,288},{9.7f,267},{13.7f,267},{17.7f,276},{21.7f,307}
    };
    Target faceA_t = {0};
    CarPose faceA_pose = {.x_mm = 269.8f - CAR_SENSOR_FORWARD_MM * cosf(-2.3f * (CAR_PI / 180.0f)),
                          .y_mm = -24.3f - CAR_SENSOR_FORWARD_MM * sinf(-2.3f * (CAR_PI / 180.0f)),
                          .heading_rad = -2.3f * (CAR_PI / 180.0f)};
    for (unsigned i = 0; i < sizeof real_faceA / sizeof real_faceA[0]; ++i) {
        int16_t servo = (int16_t)lroundf(real_faceA[i].ang_deg - (-2.3f));
        faceA_t.observations[faceA_t.count++] = Target_Observe(faceA_pose, servo, real_faceA[i].dist_mm);
    }
    Target_FitBegin(&faceA_t);
    while (!Target_FitStep(&faceA_t, 20)) { }
    printf("real_faceA fit=(%.1f,%.1f,%.1fdeg) inliers=%u err=%.1f\n",
           (double)faceA_t.best.center.x_mm, (double)faceA_t.best.center.y_mm,
           (double)(faceA_t.best.yaw_rad * 180.0f / CAR_PI), faceA_t.best.inliers, (double)faceA_t.best.error_mm);
    assert(faceA_t.fit_valid && faceA_t.best.inliers >= 10u);
    assert(fabsf(faceA_t.best.center.y_mm - (-34.0f)) < 15.0f);
    assert(fabsf(faceA_t.best.yaw_rad - CAR_PI * 0.5f) < 0.12f);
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
    assert(mock_unbraked_run_drops == 0u);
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
        assert(mock_unbraked_run_drops == 0u);
        if (App_Status()->optical_on) {
            /* 打靶发射激光期间必须停稳、四路全高、同步鸣叫，且撤销 MCU_RUN=0 点亮刹车灯 LED1。 */
            assert(Motor_IsStopped() && App_Status()->buzzer_on && !Motor_Read()->run_request);
            assert((GPIOB->levels & (LASER_EN_Pin | MCU_BUZZ_Pin | MCU_RUN_Pin)) == (LASER_EN_Pin | MCU_BUZZ_Pin));
            for (unsigned i = 0; i < 4; ++i) {
                assert(htim1.Instance->CCR[i] == 8500);
            }
            /* 验证车尾左侧激光光束真正射向当前目标面中心（误差 < 25 mm）。 */
            CarPose pose = Motor_Read()->pose;
            float c = cosf(pose.heading_rad), s = sinf(pose.heading_rad);
            Point laser_origin = {
                pose.x_mm + CAR_LASER_FORWARD_MM * c - CAR_LASER_LEFT_MM * s,
                pose.y_mm + CAR_LASER_FORWARD_MM * s + CAR_LASER_LEFT_MM * c
            };
            float beam_angle = pose.heading_rad + CAR_DEFAULT_LASER_OFFSET_DEG * (CAR_PI / 180.0f);
            Point beam_dir = {cosf(beam_angle), sinf(beam_angle)};
            Point fc = Target_FaceCenter(App_Target()->model, App_Target()->face);
            float dx = fc.x_mm - laser_origin.x_mm, dy = fc.y_mm - laser_origin.y_mm;
            float along = dx * beam_dir.x_mm + dy * beam_dir.y_mm;
            float cross = fabsf(dx * beam_dir.y_mm - dy * beam_dir.x_mm);
            assert(along > 50.0f && cross < 25.0f);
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
        assert(motion_after_mark && Motor_IsStopped() && !Motor_Read()->run_request);
        StepApp(mock_tick + 4000u,2200,false);
        assert(App_Status()->state == CAR_FINISHED && Motor_Read()->braking && mock_unbraked_run_drops == 0u);
        assert((GPIOB->levels & (MCU_RUN_Pin | LASER_EN_Pin | MCU_BUZZ_Pin)) == 0u);
        return;
    }

    assert(App_Status()->state == CAR_PROBING && App_Target()->phase == TARGET_FIRE);
    assert(Motor_IsStopped() && !Motor_Read()->run_request);
    assert((GPIOB->levels & (LASER_EN_Pin | MCU_BUZZ_Pin | MCU_RUN_Pin)) == (LASER_EN_Pin | MCU_BUZZ_Pin));
    GPIOB->levels &= ~RUN_EN_Pin;
    App_Update();
    assert(App_Status()->state == CAR_FAULT && App_Status()->reason == CAR_REASON_RUN_EN);
    assert((GPIOB->levels & (LASER_EN_Pin | MCU_BUZZ_Pin | MCU_RUN_Pin)) == 0);
    assert(mock_unbraked_run_drops == 0u);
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

static void TestMotorBrakeModes(void)
{
    mock_tick = 100u;
    assert(Motor_Init(&defaults));
    Motor_TakeControl();
    Motor_Enable();
    mock_tick += MOTOR_CONTROL_SETTLE_MS;

    /* 方案 B1：可调动态制动应同步写入双高占空比，并守住最小唤醒占空比。 */
    Motor_SetCommand((MotorCommand){
        .left = {.duty_percent = 40.0f, .mode = WHEEL_ACT_DYNAMIC_BRAKE},
        .right = {.duty_percent = 1.0f, .mode = WHEEL_ACT_DYNAMIC_BRAKE},
    });
    Motor_Update();
    assert(htim1.Instance->CCR[0] == 3400 && htim1.Instance->CCR[1] == 3400);
    assert(htim1.Instance->CCR[2] == 425 && htim1.Instance->CCR[3] == 425);
    assert(Motor_Read()->requested.left_percent == 0.0f && Motor_Read()->requested.right_percent == 0.0f);

    /* 持续动态制动期间轮子停稳不应误触发驱动堵转保护。 */
    for (unsigned step = 0; step < (ENCODER_PROGRESS_TIMEOUT_MS / ENCODER_PERIOD_MS) + 10u; ++step) {
        mock_tick += ENCODER_PERIOD_MS;
        Motor_Update();
    }
    assert(Motor_Read()->encoder_ok && Motor_Read()->run_request);

    /* 方案 B2：驱-刹混合（慢衰减正转）IN1=100%, IN2=100-duty%，0% 等价双高满刹。 */
    Motor_SetCommand((MotorCommand){
        .left = {.duty_percent = 25.0f, .mode = WHEEL_ACT_DRIVE_SLOW_DECAY},
        .right = {.duty_percent = 0.0f, .mode = WHEEL_ACT_DRIVE_SLOW_DECAY},
    });
    Motor_Update();
    assert(htim1.Instance->CCR[0] == 8500 && htim1.Instance->CCR[1] == 6375);
    assert(htim1.Instance->CCR[2] == 8500 && htim1.Instance->CCR[3] == 8500);

    /* 方案 C：慢衰减反向制动 IN1=100-duty%, IN2=100%，与双高制动无缝衔接。 */
    Motor_SetCommand((MotorCommand){
        .left = {.duty_percent = 15.0f, .mode = WHEEL_ACT_REVERSE_SLOW_DECAY},
        .right = {.duty_percent = 0.0f, .mode = WHEEL_ACT_REVERSE_SLOW_DECAY},
    });
    Motor_Update();
    assert(htim1.Instance->CCR[0] == 7225 && htim1.Instance->CCR[1] == 8500);
    assert(htim1.Instance->CCR[2] == 8500 && htim1.Instance->CCR[3] == 8500);

    /* 慢衰减正向驱动若无编码器脉冲，仍必须保留 850 ms 堵转保护。 */
    Motor_SetCommand((MotorCommand){
        .left = {.duty_percent = 25.0f, .mode = WHEEL_ACT_DRIVE_SLOW_DECAY},
        .right = {.duty_percent = 25.0f, .mode = WHEEL_ACT_DRIVE_SLOW_DECAY},
    });
    Motor_Update();
    for (unsigned step = 0; step < (ENCODER_PROGRESS_TIMEOUT_MS / ENCODER_PERIOD_MS) + 5u; ++step) {
        mock_tick += ENCODER_PERIOD_MS;
        Motor_Update();
    }
    assert(!Motor_Read()->encoder_ok && !Motor_Read()->run_request && Motor_Read()->braking);
}

static void TestSpeedBrakeDynamic(void)
{
    /* 验证方案 B1（可调动态制动）迟滞进入/退出、纯积分冻结与无扰恢复。 */
    SpeedProfile b1 = default_speed_profile;
    b1.brake.mode = SPEED_BRAKE_DYNAMIC_PWM;
    b1.filter_tau_ms = 0.0f;
    assert(SpeedControl_IsConfigured(&b1));

    SpeedControl ctrl = {.last_sample_ms = 0u};
    MotorStatus motor = {.speed_sample_ms = SPEED_PERIOD_MS, .left_mm_s = 375.0f, .right_mm_s = 375.0f};
    ctrl.left.target_mm_s = 375.0f;
    ctrl.right.target_mm_s = 375.0f;
    ctrl.left.integral_percent = 8.0f;

    /* 高目标外轮轻载抖动(450 -> 545 mm/s, 超速 95 < 自适应进入门槛 120 mm/s) 不误触发动态制动。 */
    SpeedControl outer_ctrl = {.last_sample_ms = 0u};
    outer_ctrl.left.target_mm_s = 450.0f;
    outer_ctrl.right.target_mm_s = 450.0f;
    MotorStatus outer_motor = {.speed_sample_ms = SPEED_PERIOD_MS, .left_mm_s = 545.0f, .right_mm_s = 450.0f};
    MotorCommand cmd = SpeedControl_UpdateCommand(&outer_ctrl, &b1, (WheelSpeed){450.0f, 450.0f}, &outer_motor, 100.0f);
    assert(outer_ctrl.left.brake_state == WHEEL_BRAKE_STATE_DRIVE);
    assert(cmd.left.mode == WHEEL_ACT_DRIVE_FAST_DECAY && cmd.left.duty_percent > 0.0f);

    /* 小幅超速(55 mm/s < 自适应进入门槛 107 mm/s) 不进入动态制动。 */
    cmd = SpeedControl_UpdateCommand(&ctrl, &b1, (WheelSpeed){320.0f, 320.0f}, &motor, 100.0f);
    assert(ctrl.left.brake_state == WHEEL_BRAKE_STATE_DRIVE);
    assert(cmd.left.mode == WHEEL_ACT_DRIVE_FAST_DECAY && cmd.left.duty_percent > 0.0f);

    /* 急弯大幅减速(375 -> 118 mm/s, 超速 257 >= 86.8 mm/s)：切入可调动态制动，纯冻结积分防止死区失速。 */
    float frozen_integral = ctrl.left.integral_percent;
    motor.speed_sample_ms += SPEED_PERIOD_MS;
    cmd = SpeedControl_UpdateCommand(&ctrl, &b1, (WheelSpeed){118.0f, 118.0f}, &motor, 100.0f);
    assert(ctrl.left.brake_state == WHEEL_BRAKE_STATE_DYNAMIC);
    assert(cmd.left.mode == WHEEL_ACT_DYNAMIC_BRAKE && cmd.left.duty_percent == 100.0f);
    assert(ctrl.left.integral_percent == frozen_integral);

    /* 减速过程中仍超速 48 mm/s（在退出阈值 34.9 与进入阈值 86.8 之间）：保持动态制动且比例衰减，积分继续冻结。 */
    motor.left_mm_s = 166.0f;
    motor.right_mm_s = 166.0f;
    motor.speed_sample_ms += SPEED_PERIOD_MS;
    cmd = SpeedControl_UpdateCommand(&ctrl, &b1, (WheelSpeed){118.0f, 118.0f}, &motor, 100.0f);
    assert(ctrl.left.brake_state == WHEEL_BRAKE_STATE_DYNAMIC);
    assert(cmd.left.mode == WHEEL_ACT_DYNAMIC_BRAKE);
    assert(cmd.left.duty_percent >= b1.brake.dyn_min_percent && cmd.left.duty_percent < 100.0f);
    assert(ctrl.left.integral_percent == frozen_integral);

    /* 轮速降至 148 mm/s（超速 30 <= 34.9 mm/s）：退出动态制动，无扰恢复正向驱动。 */
    motor.left_mm_s = 148.0f;
    motor.right_mm_s = 148.0f;
    motor.speed_sample_ms += SPEED_PERIOD_MS;
    cmd = SpeedControl_UpdateCommand(&ctrl, &b1, (WheelSpeed){118.0f, 118.0f}, &motor, 100.0f);
    assert(ctrl.left.brake_state == WHEEL_BRAKE_STATE_DRIVE);
    assert(cmd.left.mode == WHEEL_ACT_DRIVE_FAST_DECAY && cmd.left.duty_percent > 0.0f);

    /* 验证默认 8 ms 滤波 + 自适应门槛可抑制直道 480 -> 540 mm/s 量化毛刺，不误刹。 */
    SpeedControl filt_ctrl = {.last_sample_ms = 0u};
    filt_ctrl.left.target_mm_s = 480.0f;
    filt_ctrl.right.target_mm_s = 480.0f;
    filt_ctrl.left.measured_mm_s = 480.0f;
    filt_ctrl.right.measured_mm_s = 480.0f;
    MotorStatus glitch = {.speed_sample_ms = SPEED_PERIOD_MS, .left_mm_s = 540.0f, .right_mm_s = 540.0f};
    cmd = SpeedControl_UpdateCommand(&filt_ctrl, &default_speed_profile, (WheelSpeed){480.0f, 480.0f}, &glitch, 100.0f);
    assert(filt_ctrl.left.brake_state == WHEEL_BRAKE_STATE_DRIVE);
    assert(cmd.left.mode == WHEEL_ACT_DRIVE_FAST_DECAY);

    /* 验证方案 B2（驱-刹混合慢衰减）：高目标轻超速保留少量驱-刹混合，严重超速直接降到 0% 满刹。 */
    SpeedProfile b2 = default_speed_profile;
    b2.brake.mode = SPEED_BRAKE_SLOW_DECAY_MIX;
    b2.filter_tau_ms = 0.0f;
    assert(SpeedControl_IsConfigured(&b2));
    ctrl = (SpeedControl){.last_sample_ms = 0u};
    ctrl.left.target_mm_s = 375.0f;
    ctrl.right.target_mm_s = 375.0f;
    motor = (MotorStatus){.speed_sample_ms = SPEED_PERIOD_MS, .left_mm_s = 375.0f, .right_mm_s = 375.0f};
    cmd = SpeedControl_UpdateCommand(&ctrl, &b2, (WheelSpeed){240.0f, 118.0f}, &motor, 100.0f);
    assert(ctrl.left.brake_state == WHEEL_BRAKE_STATE_SLOW_DECAY);
    assert(cmd.left.mode == WHEEL_ACT_DRIVE_SLOW_DECAY && cmd.left.duty_percent >= 0.0f && cmd.left.duty_percent < 10.0f);
    assert(ctrl.right.brake_state == WHEEL_BRAKE_STATE_SLOW_DECAY);
    assert(cmd.right.mode == WHEEL_ACT_DRIVE_SLOW_DECAY && cmd.right.duty_percent == 0.0f);
}

static void TestSpeedBrakeReverse(void)
{
    SpeedProfile bad_rev = default_speed_profile;
    bad_rev.brake.mode = SPEED_BRAKE_REVERSE_LIMITED;
    bad_rev.brake.rev_max_percent = CAR_BRAKE_REV_ABS_MAX_PERCENT + 1.0f;
    assert(!SpeedControl_IsConfigured(&bad_rev));

    SpeedProfile rev = default_speed_profile;
    rev.brake.mode = SPEED_BRAKE_REVERSE_LIMITED;
    rev.filter_tau_ms = 0.0f;
    assert(SpeedControl_IsConfigured(&rev));

    SpeedControl ctrl = {.last_sample_ms = 0u};
    ctrl.left.target_mm_s = 800.0f;
    ctrl.left.integral_percent = 6.0f;
    MotorStatus motor = {.speed_sample_ms = 0u, .left_mm_s = 800.0f, .right_mm_s = 800.0f};

    /* 严重超速（800 -> 200 mm/s, 超速 600 >= 220 且车速 > 180）：按斜率受限渐增反向转矩，不超上限。 */
    float prev_rev = 0.0f;
    for (unsigned step = 0; step < 24u; ++step) {
        motor.speed_sample_ms += SPEED_PERIOD_MS;
        MotorCommand cmd = SpeedControl_UpdateCommand(&ctrl, &rev, (WheelSpeed){200.0f, 800.0f}, &motor, 100.0f);
        assert(ctrl.left.brake_state == WHEEL_BRAKE_STATE_REVERSE);
        assert(cmd.left.mode == WHEEL_ACT_REVERSE_SLOW_DECAY && cmd.left.duty_percent > 0.0f);
        float mag = cmd.left.duty_percent;
        assert(ctrl.left.pwm_percent == -mag);
        assert(mag <= rev.brake.rev_max_percent + 0.001f);
        assert(mag - prev_rev <= rev.brake.rev_slew_percent_per_s * 0.005f + 0.01f);
        assert(ctrl.left.integral_percent == 6.0f);
        prev_rev = mag;
    }

    /* 超过 rev_max_duration_ms (120 ms = 24*5 ms) 后必须自动退出反向制动，回落到动态制动并进入冷却。 */
    motor.speed_sample_ms += SPEED_PERIOD_MS;
    MotorCommand cooled = SpeedControl_UpdateCommand(&ctrl, &rev, (WheelSpeed){200.0f, 800.0f}, &motor, 100.0f);
    assert(ctrl.left.brake_state == WHEEL_BRAKE_STATE_DYNAMIC);
    assert(cooled.left.mode == WHEEL_ACT_DYNAMIC_BRAKE);
    assert(ctrl.left.reverse_cooldown_ms == rev.brake.rev_cooldown_ms);

    /* 低速保护：即便冷却完毕且目标为 0，若轮速 <= rev_min_speed_mm_s，绝不允许输出反向占空比。 */
    ctrl.left.reverse_cooldown_ms = 0u;
    motor.left_mm_s = rev.brake.rev_min_speed_mm_s;
    motor.speed_sample_ms += SPEED_PERIOD_MS;
    MotorCommand low_spd = SpeedControl_UpdateCommand(&ctrl, &rev, (WheelSpeed){0.0f, 800.0f}, &motor, 100.0f);
    assert(ctrl.left.brake_state == WHEEL_BRAKE_STATE_DYNAMIC);
    assert(low_spd.left.mode == WHEEL_ACT_DYNAMIC_BRAKE && low_spd.left.duty_percent == 100.0f);
}

static void TestStepTestApplication(void)
{
    SpeedProfile dyn_profile = default_speed_profile;
    dyn_profile.brake.mode = SPEED_BRAKE_DYNAMIC_PWM;
    GPIOA->levels |= L1_Pin | R1_Pin;
    GPIOB->levels |= PROBE_KEY_Pin | L2_Pin | L3_Pin | L4_Pin | R4_Pin | R3_Pin | R2_Pin;
    App_Init(0, TRACK_DRIVE_STEP_TEST, &dyn_profile);
    StepApp(400, 0, false);
    assert(App_Status()->state == CAR_IDLE && !Motor_Read()->run_request);

    GPIOB->levels |= RUN_EN_Pin;
    StepApp(450, 0, true);
    assert(App_Status()->state == CAR_TRACKING && Motor_Read()->run_request);
    uint32_t started = App_Status()->state_entered_ms;

    /* 模拟高速运行到 1050 ms（进入 STEP_TEST_HIGH_TO_CURVE 减速段），给编码器高速脉冲触发动态制动。 */
    while (mock_tick < started + 1150u) {
        ++mock_tick;
        if (mock_tick % ENCODER_PERIOD_MS == 0u) {
            /* 每 5 ms 13 counts ≈ 732 mm/s > 220 mm/s 目标，应触发动态制动。 */
            htim3.Instance->CNT += 13 * CAR_LEFT_ENCODER_SIGN;
            htim4.Instance->CNT += 13 * CAR_RIGHT_ENCODER_SIGN;
        }
        App_Update();
    }
    assert(App_Status()->state == CAR_TRACKING);
    assert(Motor_Read()->command.left.mode == WHEEL_ACT_DYNAMIC_BRAKE);
    assert(Motor_Read()->command.right.mode == WHEEL_ACT_DYNAMIC_BRAKE);
    assert(App_TelemetrySummary()->dyn_brake_ms_l > 0u && App_TelemetrySummary()->dyn_brake_ms_r > 0u);
    assert(App_TelemetrySummary()->active_brake_mode == SPEED_BRAKE_DYNAMIC_PWM);

    /* 跑完 2700 ms 自动双高制动并进入 CAR_FINISHED。 */
    StepApp(started + 2710u, 0, true);
    assert(App_Status()->state == CAR_FINISHED && App_Status()->reason == CAR_REASON_COMPLETE);
    assert(Motor_Read()->braking && Motor_Read()->run_request && !App_Status()->optical_on);
}

int main(int argc, char **argv)
{
    static const struct { const char *name; void (*run)(void); } tests[] = {
        {"startup",TestStartup},{"infrared",TestInfrared},{"tracking",TestTracking},{"encoder",TestEncoder},
        {"motor_pwm",TestMotorPwm},{"motor_brake_modes",TestMotorBrakeModes},{"ranging",TestRange},{"parking",TestParking},
        {"tracking_without_ultrasonic_stop",TestTrackingWithoutUltrasonicStop},
        {"encoder_progress_timeout",TestEncoderProgressTimeout},
        {"speed_tracking",TestSpeedTracking},{"speed_control",TestSpeedControl},
        {"speed_brake_dynamic",TestSpeedBrakeDynamic},{"speed_brake_reverse",TestSpeedBrakeReverse},
        {"speed_application",TestSpeedApplication},
        {"tracking_rejects_all_black",TestTrackingRejectsAllBlack},
        {"straight_speed_application",TestStraightSpeedApplication},
        {"step_test_application",TestStepTestApplication},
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
