# Repository Guidelines

## 工程与版本边界

本目录为 **2025E 简易自行瞄准装置** 独立 Git 仓库（远程 `origin`：`Cttangg/2025E_Simple_Self-aiming_Device`），由 2024H 归档版本（`v1.0.0-2024H`）迁移而来。目标 MCU 为 STM32F103C8T6，C11、STM32Cube HAL、CMake；默认分支 `main`。操作前执行 `git rev-parse --show-toplevel` 确认仓库根目录。

CMake 与 CubeMX 工程名称为 `2025E_Simple_Self-aiming_Device`（对应 `2025E_Simple_Self-aiming_Device.ioc`）。硬件为 64 KiB Flash、20 KiB RAM、72 MHz；不得套用其他工程的内存布局、Bootloader 地址或历史路径。配置以本工程 `.ioc`、链接脚本及实际硬件为准。

## 模块与接口

- `Core/Src`、`Core/Inc`：CubeMX 初始化与中断入口。
- `Core/Lib`：uart、debug、motor、grayscale、key、indicator、oled、imu、can_bus、chassis、line_track、heading_hold、ac_test、task_app、display。`*_port` 封装硬件，`*_config` 管理参数。
- `Drivers` 及 `imu/vendor`：保留厂商代码；新源码和包含路径注册在根 `CMakeLists.txt`。
- `docs` 记录接口、外设、调试记录和开发计划；`tests` 为主机桩测试；`build` 忽略提交。

基础外设功能与速度内环已在原底盘上验证；CAN 暂停且启动不调用 `MX_CAN_Init`。TIM1 每 0.5 ms 采样、每 1 ms 推进 PI 和换向；主循环推进姿态、任务、外环、串口和显示。禁止重新添加 `Motor_Task` 或第二套编码器消费状态。里程使用原始计数，速度使用 2 ms 滑动平均，显示使用 20 ms 分段均值。

完整绑定见[外设列表](docs/外设列表与绑定关系.md)，单位与命令见[接口手册](docs/驱动接口与调试命令.md)。不要推定车辆左右对应、正方向或机械尺寸；开发前核对最新初始化、MSP 和中断代码。

## 构建与验证

工具需 CMake 3.22+、Ninja、`arm-none-eabi-*`；本机可在 `%LOCALAPPDATA%\stm32cube\bundles` 查找。

```powershell
cmake --preset Debug
cmake --build --preset Debug
cmake --preset Release
cmake --build --preset Release
powershell -File tests/imu/run_tests.ps1
powershell -File tests/oled/run_tests.ps1
powershell -File tests/uart/run_tests.ps1
```

Debug 默认 `-O2 -g3`，Release 为 `-Os -g0`，使用同名预设构建；产物位于 `build/<Preset>`。改动后执行适当检查，区分编译、主机模拟与板上验证，未设置覆盖率门槛。不要把静态 RAM 报告当作栈峰值。

## 编码与维护

使用两个空格缩进、独立行花括号，私有函数 `static`，宏大写下划线；注释、文档和提交说明使用中文。无独立格式化或 lint 配置，关注编译警告。

生成文件自定义逻辑放 `USER CODE` 区，外设设置通过 `.ioc` 维护；不手改生成的 `cmake/stm32cubemx/CMakeLists.txt`。保留必要边界、异步缓冲所有权及换向保护；避免重复轮询、阻塞任务和动态内存。

## 提交与后续开发

提交使用 `feat:`、`fix:`、`refactor:`、`docs:`、`chore:` 加中文说明，排除构建产物，每个阶段独立提交以便回退。评审说明目的、影响及验证结果。

后续迁移顺序：
1. 第三阶段：按模块职责剥离 2024H 业务代码（移除 `ac_test`、清空 `task_app` 旧题目逻辑、重构 `display`、清理 `debug_serial` 旧题目专用命令与黑匣子旧路线逻辑）。
2. 第四阶段：建立通用底盘基线，统计 Flash/RAM 变化并完成主机回归测试，打标签 `baseline-chassis-v1.0`。
3. 第五阶段：整理文档与测试，清理旧赛题专用文档与样例压缩包，保留底层驱动与标定记录。
4. 第六阶段：明确 2025E 新项目硬件组成与需求后开展新功能开发。

不得把待剥离模块、未完成阶段或参数初值写为已完成结果。

## 实机调试连接约束

COM19 为蓝牙串口，115200、8N1。烧录前通知用户接好 SWD 并等待确认；只烧录和静态校验。每次烧录后的首次运动前，必须等待用户确认已断开 SWD；连接状态不变时，本轮串口试验不需逐条重复询问。禁止把烧录与运动命令连在同一脚本内自动执行。调试数据通过蓝牙提取，使用板上时标，不能把电脑接收时间当作采样时间。

单轮模式下另一轮 PWM 保持零。测试版保留板上限时停机，支持最长 5 秒试验。当前默认参数以 `motor_config.h` 为准；临时 RAM 调参不等同于已固化或完成带载整定。

早期实机响应与原始记录见[悬空速度内环调试记录](docs/调试记录/2026-12-09_悬空速度内环.md)。当时 100/5000 是历史悬空基准，不能当作当前默认值，闭环上电仍关闭。

内环固定 1 ms，采用位置式 PI、分段前馈及比例制动增强。当前基础默认 100/1000 已固化；现场正向中速 11 条有效变速记录平均稳定 13.09 ms，存在减速下冲，不作全工况保证。见[固化记录](docs/调试记录/2026-12-10_正向中速响应与参数固化.md)。
