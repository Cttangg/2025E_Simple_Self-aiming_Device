# Repository Guidelines

## 工程与版本边界

本目录为 **2025E 简易自行瞄准装置** 独立 Git 仓库（远程 `origin`：`Cttangg/2025E_Simple_Self-aiming_Device`），由 2024H 归档版本（`v1.0.0-2024H`）复用底层驱动与基础循迹/航向控制模块迁移而来；2024H 上层业务、历史测试数据与旧脚本均已清理。目标 MCU 为 STM32F103C8T6，C11、STM32Cube HAL、CMake；默认分支 `main`。操作前执行 `git rev-parse --show-toplevel` 确认仓库根目录。

CMake 与 CubeMX 工程名称为 `2025E_Simple_Self-aiming_Device`（对应 `2025E_Simple_Self-aiming_Device.ioc`）。硬件为 64 KiB Flash、20 KiB RAM、72 MHz；不得套用其他工程的内存布局、Bootloader 地址或历史路径。配置以本工程 `.ioc`、链接脚本及实际硬件为准。

## 模块与接口

- `Core/Src`、`Core/Inc`：CubeMX 初始化与中断入口。
- `Core/Lib`：底层驱动（`uart`、`motor`、`grayscale`、`key`、`indicator`、`oled`、`imu`、`can_bus`）、基础运动控制（`chassis`、`line_track`、`heading_hold`）与通用串口调试（`debug`）。`*_port` 封装硬件，`*_config` 管理参数。
- `Drivers` 及 `imu/vendor`：保留厂商代码；新源码和包含路径注册在根 `CMakeLists.txt`。
- `docs` 记录 2025E 赛题资料、外设绑定、接口手册与开发计划；`tests` 为 7 套主机桩测试；`build` 忽略提交。

基础外设驱动与速度内环已在原底盘上验证；CAN 暂停且启动不调用 `MX_CAN_Init`。TIM1 每 0.5 ms 采样、每 1 ms 推进 PI 和换向；主循环推进姿态、循迹/航向外环、串口调试、UART 和 OLED。禁止重新添加 `Motor_Task` 或第二套编码器消费状态。里程使用原始计数，速度使用 2 ms 滑动平均，显示使用 20 ms 分段均值。

完整绑定见[外设列表](docs/外设列表与绑定关系.md)，单位与命令见[接口手册](docs/驱动接口与调试命令.md)。不要推定车辆左右对应、正方向或机械尺寸；开发前核对最新初始化、MSP 和中断代码。

## 构建与验证

工具需 CMake 3.22+、Ninja、`arm-none-eabi-*`；本机可在 `%LOCALAPPDATA%\stm32cube\bundles` 查找。

```powershell
cmake --preset Debug
cmake --build --preset Debug
cmake --preset Release
cmake --build --preset Release
powershell -File tests/motor/run_tests.ps1
powershell -File tests/imu/run_tests.ps1
powershell -File tests/attitude/run_tests.ps1
powershell -File tests/oled/run_tests.ps1
powershell -File tests/uart/run_tests.ps1
powershell -File tests/line_track/run_tests.ps1
powershell -File tests/heading_hold/run_tests.ps1
```

Debug 默认 `-O2 -g3`，Release 为 `-Os -g0`，使用同名预设构建；产物位于 `build/<Preset>`。改动后执行适当检查，区分编译、主机模拟与板上验证，未设置覆盖率门槛。不要把静态 RAM 报告当作栈峰值。

## 编码与维护

使用两个空格缩进、独立行花括号，私有函数 `static`，宏大写下划线；注释、文档和提交说明使用中文。无独立格式化或 lint 配置，关注编译警告。

生成文件自定义逻辑放 `USER CODE` 区，外设设置通过 `.ioc` 维护；不手改生成的 `cmake/stm32cubemx/CMakeLists.txt`。保留必要边界、异步缓冲所有权及换向保护；避免重复轮询、阻塞任务和动态内存。

## 提交与后续开发

提交使用 `feat:`、`fix:`、`refactor:`、`docs:`、`chore:` 加中文说明，排除构建产物，每个阶段独立提交以便回退。评审说明目的、影响及验证结果。

后续开发：明确 2025E 新项目硬件组成、底盘/瞄准分控方案与需求后，按[开发计划](docs/开发计划与验证记录.md)开展正方形寻迹与瞄准云台开发。不得把未完成阶段或参数初值写为已完成结果。

## 实机调试连接约束

COM19 为蓝牙串口，115200、8N1。烧录前通知用户接好 SWD 并等待确认；只烧录和静态校验。每次烧录后的首次运动前，必须等待用户确认已断开 SWD；连接状态不变时，本轮串口试验不需逐条重复询问。禁止把烧录与运动命令连在同一脚本内自动执行。调试数据通过蓝牙提取，使用板上时标，不能把电脑接收时间当作采样时间。

单轮模式下另一轮 PWM 保持零。当前默认速度内环参数以 `motor_config.h` 为准（1 ms 位置式 PI，基础 Kp=100、Ki=1000/s，分段前馈、比例制动增强与 6000 mm/s² 缓启动，闭环上电默认关闭）；临时 RAM 调参不等同于已固化或完成带载整定。
