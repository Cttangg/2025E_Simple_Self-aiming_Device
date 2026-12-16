# Repository Guidelines

## 工程与版本边界

本目录为 **2025E 简易自行瞄准装置** 独立 Git 仓库（远程 `origin`：`Cttangg/2025E_Simple_Self-aiming_Device`），由 2024H 归档版本（`v1.0.0-2024H`）复用底层驱动与基础循迹/航向控制模块迁移而来；2024H 上层业务、历史测试数据与旧脚本均已清理。目标 MCU 为 STM32F103C8T6，C11、STM32Cube HAL、CMake；默认分支 `main`。操作前执行 `git rev-parse --show-toplevel` 确认仓库根目录，并执行 `git status -sb` 和 `git remote -v` 核对工作区及远程。未经明确要求，不修改父仓库、子模块指针或原 2024H 工程。旧项目的现场授权不延续到本项目。

CMake 与 CubeMX 工程名称为 `2025E_Simple_Self-aiming_Device`（对应 `2025E_Simple_Self-aiming_Device.ioc`）。硬件为 64 KiB Flash、20 KiB RAM、72 MHz；不得套用其他工程的内存布局、Bootloader 地址或历史路径。配置以本工程 `.ioc`、链接脚本及实际硬件为准。

## 协作与迭代

- 使用中文交流，注释、文档和 Git 提交说明也使用中文。用户负责现场观察，助手负责源码检查、实现、自动采集和分析。
- 用户说“分析”“评估”时仅分析。先查现有实现和硬件约束，说明关键假设、影响和最简方案。用户明确要求实现后直接推进，已确认且未变化的事项不重复询问。
- 每轮聚焦当前问题，优先复用现有接口。独立判断用户猜想，指出支持证据、反例和仍需测量的部分。发现判断有误时说明原因并更正。
- 依次完成最小改动、编译、相关主机测试和获授权的实机验证。汇报改动、结果、未验证项和下一步。迭代中保留原始数据，阶段完成后统一整理文档和固化参数。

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

Debug 默认 `-O2 -g3`，Release 为 `-Os -g0`，使用同名预设构建；产物位于 `build/<Preset>`。改动后执行适当检查，区分编译、主机模拟与板上验证，未设置覆盖率门槛。记录 Flash 和静态 RAM 用量，栈峰值需另测。

## 编码与维护

使用两个空格缩进、独立行花括号，私有函数 `static`，宏大写下划线；注释、文档和提交说明使用中文。无独立格式化或 lint 配置，关注编译警告。

生成文件自定义逻辑放 `USER CODE` 区，外设设置通过 `.ioc` 维护；不手改生成的 `cmake/stm32cubemx/CMakeLists.txt`。保留必要边界、异步缓冲所有权及换向保护；避免重复轮询、阻塞任务和动态内存。

## 实机调试与授权

旧车使用 ST-LINK、SWD、COM19 蓝牙串口、115200 8N1 和 VOFA+ FireWater。新设备首次使用前核实连接和协议。

1. 完成构建后通知用户接好 SWD，等待确认，再执行烧录和静态校验。
2. 每次烧录后的首次运动前，通知用户断开 SWD 并等待确认。禁止将烧录和运动命令串在同一个自动脚本中。
3. 串口测试前确认 VOFA+ 已释放端口。按用户授权的项目、次数和范围执行。需要恢复摆放时等待现场确认。连接状态未变且仍在本轮授权内，无需逐条重复确认。
4. 保留板上限时停机。单轮测试时另一轮 PWM 保持零。测试结束确认设备停止。失联时暂停后续试验，核实现场状态。

## 自动采集与故障定位

旧采集脚本已清理。需恢复自动采集时，优先复用经核对的 Python 脚本，支持串口连接、参数设置、分组采集、现场标注、统计及绘图。示例目录为 `build/capture/<时间戳>/run_001/`，每轮保存 `raw.csv` 和 `metadata.json`，整组保存 `runs.csv` 和报告。归档前保留原始包和失败样本。

- 使用 MCU 板上时标计算响应时间，电脑接收时间仅用于诊断通信。记录固件版本、参数、测试条件、丢帧和异常终止原因。
- 分开记录软件终态和现场观察。蓝牙断联、采样缺失、设备复位和控制失效分别判断。程序报告完成仍需现场核对。
- 偶发故障先列出可能原因和可区分的观测特征，再增加必要的遥测或黑匣子记录。复现后根据记录排除猜想，最小修改并重复验证。不要凭单次异常调整参数或认定供电、传感器故障。

## 通用底盘调试

先核对原始传感器数据和执行方向，再测开环响应与硬件上限。建立初值后进行阶跃和重复对照试验。记录纯延迟、上升时间、调节时间、超调、稳态误差、标准差和成功率，明确统计窗口、容差带及样本数。单独标注刹车后的滑动和漂移。

每次尽量只改一个变量，保留对照组。区分机械变化、控制参数和传感器误差。优先在线调整 RAM 参数，实测确认后再写入固件默认配置。

当前默认速度内环参数以 `motor_config.h` 为准（1 ms 位置式 PI，基础 Kp=100、Ki=1000/s，分段前馈、比例制动增强与 6000 mm/s² 缓启动，闭环上电默认关闭）；临时 RAM 调参不等同于已固化或完成带载整定。

## 版本与文档

重大实验或更换机械结构前保存稳定基线。分开管理实验版和正式版。按用户要求提交或推送，排除构建产物。提交使用 `feat:`、`fix:`、`refactor:`、`docs:`、`chore:` 加中文说明，每个阶段独立提交以便回退。评审说明目的、影响及验证结果。

在 `docs/` 维护外设绑定、接口与命令、开发计划、版本差异、调试记录和固件基线。重要整定记录硬件版本、提交号、实际参数、条件、原始数据位置、结果、已知问题和最终选值理由。

后续开发：明确 2025E 新项目硬件组成、底盘/瞄准分控方案与需求后，按[开发计划](docs/开发计划与验证记录.md)开展正方形寻迹与瞄准云台开发。不得把未完成阶段或参数初值写为已完成结果。
