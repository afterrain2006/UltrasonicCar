# STM32G431 智能小车

工程面向 STM32G431CBT6 主板和独立刹车板。固件提供八路红外循迹、数字 PD 与模拟备用循迹、HC-SR04 自动停车、舵机扫描、矩形目标识别和四面绕行。调试使用 SWD，应用入口是 `App_Update()`。

默认循迹使用数字 PD 外环与左右轮独立速度 PI 内环。初始参数集中在 `User/config.h`，开环对照和台架标定也从这里切换。

固件上电把四路电机 PWM 初始化为制动电平，运行请求为低，光源关闭。循迹需要有效的硬件 `RUN_EN` 启动沿。接管后正常停车用四路 PWM 双高制动，`MCU_RUN` 保持高。板载停车灯跟随硬件驱动许可，普通停车可能不亮。首次上电先断开电机与光源，再核对制动路径。[实物联调指南](Docs/07_实物联调指南.md)

当前 `RANGE_DEFAULT_STOP_MM = 0`，用于超声波受遮挡时的循迹联调。循迹不依据回波启动、限速或停车，因此也不会由近距自动停车进入目标探测。恢复探头视野后，在 `User/config.h` 把该值改回 `150` 并重新烧录。

## CubeMX 与编译

打开本目录的 `SmartCar.ioc`。使用 STM32CubeMX 6.18.1、STM32Cube FW_G4 V1.6.3 和 CMake。业务源码位于 `User/`，生成时保留 USER CODE。PA13、PA14 用于 SWD，PA2、PA3 在当前固件中留空。

从本目录执行，要求 CMake 3.22+、Ninja、GNU Arm Embedded Toolchain。将 `arm-none-eabi-gcc` 与 `ninja` 所在目录加入 PATH。

~~~sh
cmake --preset Debug
cmake --build --preset Debug
cmake --preset Release
cmake --build --preset Release
~~~

固件位于 `build/Debug/SmartCar.elf` 或 `build/Release/SmartCar.elf`。用 ST-LINK 连接 SWDIO、SWCLK、GND 和目标电压参考，在 STM32CubeProgrammer 中通过 SWD 加载 ELF 并执行烧录校验。在线观察优先使用 Debug 构建。

## 调试与修改

先用 Watch 或 Live Expressions 看 `app.c` 的 `status.state`、`status.reason`、`infrared.c` 的 `reading` 和 `ultrasonic.c` 的 `latest`。修改默认参数或选择循迹模式时编辑 `User/config.h`，重新编译后生效。台架运行仍需满足硬件启动和电机保护条件。

- [从 App_Update 阅读整车程序](Docs/02_程序结构说明.md)
- [硬件与引脚](Docs/01_硬件与引脚说明.md)
- [循迹调参](Docs/03_循迹算法与调参指南.md)
- [电机速度标定与串级调参](Docs/11_电机速度标定与串级调参.md)
- [超声波与自动停车](Docs/04_超声波与自动停车说明.md)
- [目标识别与四面打靶](Docs/05_目标识别与四面打靶说明.md)
- [实物联调](Docs/07_实物联调指南.md)
- [故障排查](Docs/08_故障排查手册.md)
- [测试与任务书验收清单](Docs/09_测试报告与验收清单.md)
- [可读性重构报告](Docs/10_可读性重构报告.md)

## 许可证

本工程的原创应用代码、测试和文档采用 [MIT + NO CLAUDE（MITNC-1.0）](../LICENSE)。厂商组件和生成模板保留原有许可，详见[授权范围](../README.md#许可证)。
