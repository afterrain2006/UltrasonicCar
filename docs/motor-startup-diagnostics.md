# 电机延迟启动诊断

## 当前完整小车版本

2026-10-16：已撤掉主循环中的固定 Motor_SetSpeed(50,50) 测试，恢复 App_Update()。
初始化后等待 2 秒，再按距离控制电机并刷新 OLED。正常运行阶段为 11，
motor_command_ms 记录首次测距控制命令时间，uptime_ms 持续更新。

TIM1 的时钟为 170 MHz，按用户最终设定采用 PSC=169、ARR=1000-1=999，
PWM 频率为 1 kHz；Core/Src/tim.c 与 UltrasonicCar.ioc 已同步。
例如 50% 正向命令应为 CCR1=0、CCR2=500、CCR3=0、CCR4=500；
完整小车应用现使用距离 PID，运动控制量在 ±75% 内变化；75% 时对应 CCR=750。
CEN、MOE、CC1E/CC2E/CC3E/CC4E 都应使能。电机引脚保持开漏，无内部上下拉。

输出映射：PE9/CH1=LIB，PE11/CH2=LIA，PA10/CH3=RIB，PA11/CH4=RIA。
Motor_SetSpeed 按 ARR+1 计算占空比，无须改回硬编码的 1600。
仅靠主机测试无法证明驱动输入电平、电源和飞线正常；本次未烧录或启动实物电机。

用户当前反馈的分压为 VBAT—240kΩ—信号—560kΩ—GND。
理想高电平是 0.7×VBAT，输出等效电阻为 168kΩ；按此前截图中 VIH≥0.7×VCC
的芯片规格，这个比例没有高电平余量，且高阻抗容易受输入电流和寄生电容影响。
修正 PWM 频率不能替代对分压网络的整改和实测。

## 启动与应用流程

当前项目已恢复完整小车程序：初始化 GPIO、I2C1、TIM1、TIM2，调用 App_Init()，
四路 PWM 先以零占空比启动，完成初始化后延时 2 秒再进入 App_Update()。
运行时 `g_boot_diagnostics.stage` 为 11；启动期间 OLED 初始化阶段为 12。
OLED 初始化或显示失败会跳过后续刷屏，不中断测距和控制。

整车已改为距离 PID，目标 20cm、停止区 18～22cm，前后输出最多 ±75%，搜索转向为 ±75%。
距离大于 50cm 或连续三次漏测时搜索；短暂漏测保留上一指令，250ms 无新结果则停止。
参数和测试说明见 docs/distance-pid.md。
motor_command_ms 保存首次根据测距下发控制命令的时间，包含停止命令。
它比 delay_started_ms 晚至少 2 秒，另包含首轮测量耗时。

本次仅编译，未烧录。此前已验证的独立测距固件已保存到
output/firmware/ultrasonic-debug/，其运行阶段仍为 10。
查看 docs/ultrasonic-debug.md 中的统计变量与接线说明。

## 历史全速测试

以下 stage=8 和全速命令检查说明针对此前的电机延迟启动测试版本；
当前版本不会执行该全速命令，也不会进入 stage=8。

烧录最新 Debug ELF 后，让程序持续运行。在电机尚未启动的异常等待阶段，
使用调试器暂停一次，查看 `g_boot_diagnostics` 和当前调用栈。

| stage | 含义 | 检查方向 |
| --- | --- | --- |
| 1 / BOOT_STARTING | 刚进入 main，正在初始化 HAL | HAL 初始化、SysTick |
| 2 / BOOT_CLOCK_INIT | 正在初始化外部晶振和 PLL | 当前调用栈、晶振配置 |
| 3 / BOOT_PERIPHERALS_INIT | 正在初始化 GPIO、I2C、TIM1、TIM2 | 当前调用栈定位具体外设 |
| 4 / BOOT_MOTOR_INIT | 正在启动四路 PWM | HAL 返回值、TIM1 状态 |
| 5 / BOOT_ULTRASONIC_INIT | 正在初始化超声测距 | TIM2 初始化、捕获启动 |
| 6 / BOOT_APP_READY | 应用初始化刚结束 | 此阶段应很快进入 7 |
| 7 / BOOT_START_DELAY | 正在等待 2 秒 | HAL_GetTick() 与 delay_started_ms 的差值 |
| 8 / BOOT_MOTOR_RUNNING | 已执行完第一次全速命令 | 检查 TIM1 和 GPIO，随后检查驱动输入输出 |
| 9 / BOOT_ERROR | 已进入 Error_Handler | error_stage 保存出错前阶段，调用栈定位原因 |
| 10 / BOOT_ULTRASONIC_RUNNING | 超声波调试循环运行中，未启动电机 PWM | 查看 g_ultrasonic_debug |
| 11 / BOOT_APP_RUNNING | 完整小车循环运行中 | 测距统计、状态和电机 PWM |
| 12 / BOOT_OLED_INIT | 正在初始化 OLED | 检查 I2C 接线；失败后继续进入阶段 6 |

如果电机尚未转，但 stage 已为 8，说明软件已经发出了速度命令。
此时 `uptime_ms` 应在恢复运行后增长；`motor_command_ms` 保留第一次命令时间。
`motor_command_ms - delay_started_ms` 应约为 2001 ms（HAL_Delay 保证至少 2 秒）。
暂停调试器期间 SysTick 不会按正常运行状态累加，比较时间时应排除暂停时间。

stage=8 不能独立证明 GPIO 引脚已有正确电平。当前 ARR=1599 时，还应检查：

- TIM1->CCR1=0，CCR2=1600，CCR3=0，CCR4=1600。
- TIM1->CR1.CEN=1，BDTR.MOE=1，CCER.CC1E/CC2E/CC3E/CC4E=1。
- GPIOE 的 PE9/PE11、GPIOA 的 PA10/PA11 仍为配置的 TIM1 复用功能。

reset_flags 保存本次 main 入口时的 RCC->CSR 原始值，随后清除硬件复位标志，
避免后续复位混入历史标志。BORRSTF、PINRSTF 等需结合启动方式解释：
首次上电出现 BOR 标志或按 Reset 出现 PIN 标志，本身不证明发生了异常复位。

本诊断需要实际烧录及读取结果后才能确定原因，编译成功不代表已完成实物验证。
