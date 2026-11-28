# STM32G431 智能小车

本工程面向已投板的 STM32G431CBT6 主板和独立刹车板。固件提供八路红外循迹、数字 PD 与模拟备用循迹、HC-SR04 避障停车、舵机扫描、矩形目标识别、四面绕行及串口调试。桌面端能显示遥测并导出 CSV。

固件上电初始化四路电机 PWM 为动态制动电平，保持运行请求为低、光源关闭。循迹需要有效的硬件 `RUN_EN` 启动信号。第一次上电时断开电机与光源，按 [实物联调指南](Docs/07_实物联调指南.md) 核对主板制动路径。

## 打开和生成工程

在 STM32CubeMX 6.18.1 中打开本目录的 `SmartCar.ioc`。芯片是 STM32G431CBT6，固件包是 STM32Cube FW_G4 V1.6.3，项目工具链是 CMake。需要重新生成时先检查引脚和时钟，把生成目标设为本目录并保留 USER CODE。业务实现在 `User/`，生成文件中的用户代码块接入应用并处理故障输出。

## 编译和烧录

从本目录执行，要求 CMake 3.22+、Ninja、GNU Arm Embedded Toolchain，且 `arm-none-eabi-gcc` 和 `ninja` 在 PATH 中。STM32Cube 工具包已安装时，可以把其 GNU 和 Ninja 的 `bin` 目录加入当前终端的 PATH。

~~~sh
cmake --preset Debug
cmake --build --preset Debug
cmake --preset Release
cmake --build --preset Release
~~~

固件在 `build/Debug/SmartCar.elf` 或 `build/Release/SmartCar.elf`。用 ST-LINK 连接 SWDIO、SWCLK、GND 和目标电压参考，在 STM32CubeProgrammer 选择 SWD，加载 ELF、烧录并启用校验。板卡接线和供电需要遵循实际核心板定义。

## 串口与第一次联调

主板 H10 串口为 3.3 V UART，转接器 TX 接主板 RX，RX 接主板 TX，并共地。串口设置 115200、8 数据位、无校验、1 停止位。

~~~sh
python -m pip install -r Tools/requirements.txt
python Tools/serial_console.py
~~~

先断开电机和激光器，连接串口后发送 `status`、`ir`、`range` 和 `enc`。用黑白卡检查红外顺序和极性，用不同距离的纸盒检查回波。执行 `debug enter` 后，可以用 `servo 90` 回正，或者在开启遥测后用 `scan` 做静态扫描。

涉及电机、速度和真实光路的项目在实物上验收。低速循迹的起点是完成制动与编码器测试，然后检查八路传感器，使用低速等候硬件 RUN_EN，再按循迹键。详细条件和判定见联调指南。

## 文档与测试

- [硬件与引脚](Docs/01_硬件与引脚说明.md)
- [程序结构](Docs/02_程序结构说明.md)
- [循迹与调参](Docs/03_循迹算法与调参指南.md)
- [超声波与自动停车](Docs/04_超声波与自动停车说明.md)
- [目标识别与四面打靶](Docs/05_目标识别与四面打靶说明.md)
- [串口命令](Docs/06_串口调试手册.md)
- [实物联调](Docs/07_实物联调指南.md)
- [故障排查](Docs/08_故障排查手册.md)
- [测试结果和任务书对照](Docs/09_测试报告与验收清单.md)
