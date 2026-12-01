# Dm_02_Bsp_V2

基于 STM32H723 的嵌入式 BSP 工程，使用 STM32CubeMX 生成外设初始化代码，并以 C/C++ 实现电机、传感器和常用控制组件。工程通过 CMake 和 Ninja 构建。

## 仓库定位与提交范围

本仓库是项目的**代码基线**，用于维护可复用的基础能力。仅应向本仓库提交公共支持库、电机支持库和传感器支持库，以及这些公共组件所必需的配置与维护内容。具体机器人、赛季或任务专用的业务逻辑和应用代码应在各自的项目中维护；现有应用代码用于示例与调试。
## 功能概览

- 电机：达妙电机及大疆 M3508 驱动，基于 FDCAN 收发。
- 传感器与输入：BMI088 IMU、FlySky SBUS 接收器。
- 其他硬件：W25Q Flash、WS2812 LED、PWM 蜂鸣器，以及 UART、FDCAN 基础接口。
- 控制与调试：PID、滑模控制组件、VOFA 数据发送，以及 Fusion 姿态融合库。

具体接口和总线配置见 [硬件接口说明](Hardware/README.md)，分层设计见 [设计思路](设计思路.md)。各模块的实际启用情况请以应用代码和 CubeMX 配置为准。

## 板上外设与配置状态

以下为当前 CubeMX 配置和仓库代码所体现的状态，不代表所有外设均已在当前应用中启用或完成实机验证：

| 外设或接口 | 当前配置与支持情况 |
| --- | --- |
| 主控 | STM32H723VGT6，Cortex-M7；CubeMX 配置系统时钟为 550 MHz。 |
| FDCAN1 / FDCAN3 | 配置为经典 CAN，1 Mbps；应用示例启动两条总线。 |
| FDCAN2 | 配置为 CAN FD + BRS，仲裁段 1 Mbps、数据段 5 Mbps；应用示例使用该总线控制达妙电机。 |
| BMI088 | 提供驱动；SPI2 配置为主机并使用收发 DMA，配置了加速度计和陀螺仪片选及中断引脚。 |
| W25Q Flash | 提供驱动；OCTOSPI2 配置为四线模式。 |
| 遥控器 | 提供 FlySky SBUS 接收支持；UART5 配置为 100000 baud、偶校验、2 位停止位，并配置接收 DMA。 |
| 串口调试 | UART9 配置为 921600 baud，收发均配置 DMA；当前示例用于 VOFA。UART7、USART1、USART3、USART10 也已配置。 |
| LED 与蜂鸣器 | 提供 WS2812 和 PWM 蜂鸣器组件；SPI6 配置为仅发送主机，TIM3 CH4 与 TIM12 CH2 配置为 PWM 输出。 |
| USB | CubeMX 配置了 USB Device CDC 和全速设备接口。 |

具体引脚、参数及启动方式以 [CubeMX 配置](Dm_02_Bsp_V2.ioc)、生成代码和各模块文档为准；电机总线细节见 [硬件接口说明](Hardware/README.md)。
## 环境准备

- Git（包含子模块支持）
- CMake 3.22 或更新版本
- Ninja
- Arm GNU Toolchain（`arm-none-eabi-gcc`、`arm-none-eabi-g++` 等命令需在 PATH 中）
- 修改外设配置时需要 STM32CubeMX；下载固件还需与硬件匹配的调试器和烧录工具

工程使用 C11 和 C++20；请使用支持 C++20 的 Arm 工具链。

## 获取与构建

克隆时初始化 Fusion 子模块：

```bash
git clone --recurse-submodules <仓库地址>
cd Dm_02_Bsp_V2
```

已有工作区可执行：

```bash
git submodule update --init --recursive
```

在项目根目录使用预设构建：

```bash
cmake --preset Debug
cmake --build --preset Debug
```

发布构建可将上述两处 `Debug` 替换为 `Release`。生成的 ELF 和 map 文件位于对应的 `build/Debug/` 或 `build/Release/` 目录，可使用调试器加载 ELF 或按烧录工具的要求转换格式。构建预设及工具链配置分别位于 `CMakePresets.json` 和 `cmake/gcc-arm-none-eabi.cmake`。

## 工程结构

```text
Application/     应用初始化、主循环与定时回调
Hardware/        电机、传感器和其他硬件接口
Service/         服务组件（如 VOFA）
Tools/           控制算法及第三方 Fusion 库
Core/            CubeMX 生成的核心代码
Drivers/         STM32 HAL 等驱动
Middlewares/     中间件
USB_DEVICE/      USB 设备代码
cmake/           工具链与 CubeMX 构建配置
Dm_02_Bsp_V2.ioc CubeMX 工程配置
```

## 使用与调试

### 云台 Yaw 速度环阶跃

构建时启用 `Gimbal_Pid_Debug`。遥控第 9 通道（下标 8）的高、中、低位分别给 Yaw 速度环下发 $+0.4$、$0$、$-0.4\,\mathrm{rad/s}$，Pitch 轴保持 Idle。遥控失联或开启上位机控制拨杆时退出阶跃。VOFA+ 连接 USART1（921600、8N1、JustFloat），通道顺序为 Yaw 电机单圈角度（rad）、限幅后的指令力矩（N·m）、映射后的 IMU Z 轴角速度（rad/s）、采样时刻 `HAL_GetTick()`（ms）、角度参考（rad，仅正弦/角度模式有意义，其余为 NaN）。

### 云台正弦位置跟踪（位置+速度+加速度前馈）

`GimbalDebug.hpp` 的 `Mode` 提供 `Yaw_Sine` / `Pitch_Sine`，当前 `GimbalApp.cpp` 配置为 **`Yaw_Sine`**。拨杆到高位后，以**触发瞬间的当前角度**为中心做 $A\sin(2\pi f t)$，并**同时**下发期望角度、角速度、角加速度三个量：

| 下发的量 | 去向 |
| --- | --- |
| `.angle_rad` | 角度环目标 |
| `.ff_speed_rad_s` | 叠加到角度环输出的速度目标上 |
| `.ff_accel_rad_s2` | `AccelerationTorque(gimbal_inertia, ·)`，即 $J\cdot\ddot\theta$ 力矩前馈 |

| 参数（`SineConfig`） | 默认值 |
| --- | --- |
| `amplitude_rad` | 0.10 |
| `freq_hz` | 1.0 |
| `fade_s` | 0.5（起振包络，位置/速度/加速度前馈都按同一条曲线的解析导数下发，起步无跳变） |

$f=1\,\mathrm{Hz}$、$A=0.1\,\mathrm{rad}$ 时速度峰值 $0.63\,\mathrm{rad/s}$、加速度峰值 $3.9\,\mathrm{rad/s^2}$，乘 $J=0.074$ 得约 $0.29\,\mathrm{N\cdot m}$ 的加速度前馈——正好用来验证刚辨识出的转动惯量。松杆后轴保持在上一次参考角（不回零）；遥控失联则整帧复位为 Idle。Pitch 用法一致，把模式换成 `Pitch_Sine` 即可（日志目前只接了 Yaw 的通道）。

> 下面的扫频模式不是当前默认模式，`yaw_sweep` 保留在 `GimbalApp.cpp` 里，切模式时用它构造。

### 云台正弦力矩扫频（转动惯量辨识）

`GimbalDebug.hpp` 的 `Mode` 另外提供 `Yaw_Sweep` / `Pitch_Sweep`；切到扫频时把 `GimbalApp.cpp` 的模式改成对应项，并用 `yaw_sweep` 构造。拨杆到高位启动**一次**开环正弦力矩扫频，回中/低位立即取消，再次到高位重新开始。

扫频直接在电机上开环下发力矩（`Gimbal::Mode::Torque`），旁路速度/角度环与摩擦、加速度前馈——只有输入是已知正弦，辨识才成立。信号为定幅正弦、频率线性上升，首尾各有半余弦包络：

| 参数（`SweepConfig`） | 头文件默认值 | 含义 |
| --- | --- | --- |
| `f_start_hz` / `f_stop_hz` | 5 / 40 | 起止频率 |
| `duration_s` | 20 | 单次扫频时长 |
| `torque_nm` | 2.0（`GimbalApp.cpp` 里取 **6.0**） | 力矩幅值 |
| `fade_s` | 0.5 | 首尾淡入淡出 |

幅值不是越大越好：6 N·m 时低频段模型残差约 5%，提到 8 N·m 后 20–30 Hz 的结构振铃被激起来、残差升到 44%，辨识结果反而变差。

行程估算 $\theta \approx A/((2\pi f_{\text{start}})^2 J)$：$A=2\,\mathrm{N\cdot m}$、$f=5\,\mathrm{Hz}$ 时 $J=0.05$ 约 $0.041\,\mathrm{rad}$，$J=0.01$ 约 $0.20\,\mathrm{rad}$。开环没有重力补偿，Pitch 必须在配平位附近、随时准备松杆；把 `Gimbal.hpp` 里的 `pitch_encoder_lower_rad_` / `pitch_encoder_upper_rad_` 填上实测值，可以给扫频加一道软件限位。

辨识需要的是**当前轴**的三个量加一个时间戳，固件当前按此顺序输出（Yaw）：

| 通道 | 内容 |
| --- | --- |
| I0 | 该轴电机角度（rad） |
| I1 | 该轴限幅后的指令力矩（N·m）——力矩模式下它就是扫频正弦本身，不需要另开参考通道 |
| I2 | 该轴角速度（rad/s） |
| I3 | 采样时刻 `HAL_GetTick()`（ms） |
| I4 | 角度参考（rad）——正弦/角度模式下的期望角度，其余模式为 NaN |

时间戳是 float：连续开机超过约 4.6 h（2^24 ms）后毫秒分辨率会退化成 2 ms，台架测这一项前重启一次板卡即可。没有时间戳时脚本退回按 `--dt` 等间隔积分。

导出 CSV 后离线求该轴转动惯量（一次一个轴，脚本自带合成数据自测）：

```bash
python Tools/gimbal_id/j_identify.py sweep.csv --axis yaw --time-col 3
python Tools/gimbal_id/j_identify.py sweep.csv --axis yaw --time-col 3 --f-max 12
python Tools/gimbal_id/j_identify.py --selftest
```

### 云台板 IMU 零漂标定

在 VS Code 的 CMake Tools 中选择 `ImuCalibration` 配置和构建预设，烧录生成的固件。启动配置必须将板卡选为云台。标定模式运行 BMI088 采样和状态灯，停用云台、底盘和 TIM7 控制。将整板固定在稳定台面上，连续静置 10 分钟。蓝灯闪烁表示等待静止样本，蓝灯常亮表示采集中，绿灯常亮表示已写入并回读校验，红灯常亮表示启动条件、IMU 初始化或写入失败。检测到运动或采样中断后会重新计时。

标定保存 BMI088 传感器坐标系下三轴陀螺仪的静止平均偏置（rad/s）。外置 W25Q64 的扇区 2、3（`0x002000`、`0x003000`）轮流写入，启动选择使用扇区 0、1。标定完成后切回 `Debug` 或 `Release`，烧录正常固件。云台板每次上电会读取最新有效记录，在发布 IMU 数据前扣除偏置。没有有效记录时按零偏置运行。加速度计参与静止判断并保留重力分量。

应用入口位于 [Application.cpp](Application/Application.cpp)。当前示例初始化 FDCAN1、FDCAN2、FDCAN3，启用一台达妙电机，并初始化一台 M3508；TIM7 回调中以 1 kHz 更新控制目标、发送电机命令和 VOFA 数据。实际接线、电机 ID、总线参数和控制逻辑应按设备调整。

**上电前请检查应用中的电机使能和控制代码、接线及供电。** 电机接口、帧格式、初始化顺序和实机验收要点见 [硬件接口说明](Hardware/README.md)。

外设配置可通过根目录的 `.ioc` 文件在 STM32CubeMX 中查看或修改。重新生成代码后，请检查生成结果和用户代码区，并重新构建验证。

## 许可证

本项目许可证见 [LICENSE](LICENSE)。第三方组件遵循各自的许可证，例如 [Fusion 许可证](Tools/ThirdParty/Fusion/LICENSE.md)。
