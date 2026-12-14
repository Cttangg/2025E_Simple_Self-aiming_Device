# Repository Guidelines

## 工程与版本边界

本目录为独立Git子仓库，目标STM32F103C8T6，C11、STM32Cube HAL、CMake；默认分支main，远程origin已配置。操作前执行`git rev-parse --show-toplevel`，不要在父仓库暂存本工程或更新子模块指针，除非用户明确要求。

硬件为64 KiB Flash、20 KiB RAM、72 MHz；不得套用父工程F407内存布局、Bootloader地址或历史路径。配置以本工程`.ioc`、链接脚本及实际硬件为准。

## 模块与接口

- `Core/Src`、`Core/Inc`：CubeMX初始化与中断入口。
- `Core/Lib`：uart、debug、motor、grayscale、key、indicator、oled、imu、can_bus、chassis、line_track、heading_hold、ac_test、task_app、display。`*_port`封装硬件，`*_config`管理参数。
- `Drivers`及`imu/vendor`：保留厂商代码；新源码和包含路径注册在根CMakeLists.txt。
- `docs`记录接口、外设和开发计划；`tests`为主机桩测试；`build`忽略提交。

基础外设功能已由用户确认正常，PI已实现并完成悬空初调，带载待复测；CAN暂停且启动不调用MX_CAN_Init。TIM1每0.5 ms采样、每1 ms推进PI和换向；主循环推进姿态、题目任务、分段调试、循迹与航向外环、接管记录、串口和显示。禁止重新添加Motor_Task或第二套编码器消费状态。里程使用原始计数，速度使用2 ms滑动平均，显示使用20 ms分段均值。

完整绑定见[外设列表](docs/外设列表与绑定关系.md)，单位与命令见[接口手册](docs/驱动接口与调试命令.md)。不要推定车辆左右对应、正方向或机械尺寸；开发前核对最新初始化、MSP和中断代码。

## 构建与验证

工具需CMake 3.22+、Ninja、arm-none-eabi-*；本机可在`%LOCALAPPDATA%\stm32cube\bundles`查找。

```powershell
cmake --preset Debug
cmake --build --preset Debug
powershell -File tests/imu/run_tests.ps1
powershell -File tests/oled/run_tests.ps1
powershell -File tests/uart/run_tests.ps1
```

Debug默认-O2 -g3，Release为-Os -g0，使用同名预设构建；产物位于build/<Preset>。改动后执行适当检查，区分编译、主机模拟与板上验证，未设置覆盖率门槛。不要把静态RAM报告当作栈峰值。

## 编码与维护

使用两个空格缩进、独立行花括号，私有函数static，宏大写下划线；注释、文档和提交说明使用中文。无独立格式化或lint配置，关注编译警告。

生成文件自定义逻辑放USER CODE区，外设设置通过.ioc维护；不手改生成的cmake/stm32cubemx/CMakeLists.txt。保留必要边界、异步缓冲所有权及换向保护；避免重复轮询、阻塞任务和动态内存。

## 提交与后续开发

提交使用feat:、fix:、refactor:、docs:、chore:加中文说明，排除构建产物。评审说明目的、影响及验证结果。下一阶段依照[开发计划](docs/开发计划与验证记录.md)分前轮版本复测带载转向与四圈稳定性，参数见[版本对照](docs/版本对照与路线诊断.md)；不得把待开发目录或参数初值写为已完成结果。

## 实机调试连接约束

COM19为蓝牙串口，115200、8N1。烧录前通知用户接好SWD并等待确认；只烧录和静态校验。每次烧录后的首次运动前，必须等待用户确认已断开SWD；连接状态不变时，本轮串口试验不需逐条重复询问。禁止把烧录与运动命令连在同一脚本内自动执行。调试数据通过蓝牙提取，使用板上时标，不能把电脑接收时间当作采样时间。

用户已确认场地安全并允许单轮测试，由用户监测状态；单轮模式下另一轮PWM保持零。测试版保留板上限时停机，支持最长5秒试验。当前默认参数以`motor_config.h`为准；临时RAM调参不等同于已固化或完成带载整定。


早期实机响应与原始记录见[悬空速度内环调试记录](docs/调试记录/2026-12-09_悬空速度内环.md)。当时100/5000是历史悬空基准，不能当作当前默认值，闭环上电仍关闭。


内环固定1 ms，采用位置式PI、分段前馈及比例制动增强。当前基础默认100/1000已固化并烧录正式固件；现场正向中速11条有效变速记录平均稳定13.09 ms，存在减速下冲，不作全工况保证。见[固化记录](docs/调试记录/2026-12-10_正向中速响应与参数固化.md)。
