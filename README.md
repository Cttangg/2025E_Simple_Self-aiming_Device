# STM32 循迹小车固件工程

基于 **STM32F103C8T6**（Cortex-M3 @ 72 MHz，64 KB Flash / 20 KB RAM）、STM32Cube HAL 与 C11 构建的双电机循迹小车固件工程。

**2024 H 题已归档**，万向轮四圈版本见 [v1.0.0-2024H 归档说明](docs/固件基线/2024H项目归档.md)。复现时按标签检出，避免后续分支改动影响结果。

## 选择固件版本

| 分支 | 用途 | C / D 修正目标 | 接管门槛 | 航向阶跃 |
|---|---|---|---|---|
| `ball-caster` | 牛眼轮基线 `d830a4c` | +20° / +160° | 20° | 无 |
| `main` | 万向轮四圈基线 `baseline-caster-20261215` | +45° / +135° | 30° | 支持 |

运行 `git branch --show-current` 核对版本。工作区干净时用 `git switch ball-caster` 或 `git switch main` 切换，然后重新构建。两个分支共用本地构建路径，切换分支不会更新板上固件。推荐读取[版本对照与路线诊断](docs/版本对照与路线诊断.md)。

四题路线与声光提示均已接入。静置至 IMU READY，在 A 点朝 B 摆正，灰度全白。KEY1～4 首次选题，释放后再按同键，停车等待 1 秒后起跑。运行中按键取消。KEY4 默认连续四圈。正式任务与分段调试入口见[按键说明](docs/按键入口与任务接口.md)和[串口手册](docs/驱动接口与调试命令.md)。

上电关闭速度闭环，CAN 暂停。万向轮版已由用户确认可稳定完成四圈，未统计成功率或逐点投影覆盖。STM32 工程用于复现控制方法，原题指定 MSPM0，详见[任务说明](docs/2024年H题_自动行驶小车任务说明.md)。

---

## 万向轮调试入口

想了解外环参数的由来，可先读[从循迹小车学信号与系统](docs/从循迹小车学信号与系统.md)，再用实测曲线核对转向模型。

先阅读[航向阶跃自动采集](docs/航向阶跃自动采集.md)。用 `python tools/hstep_capture.py --groups ABC --dry-run` 预览参数，不连接车辆。分段试跑参考 [AC 自动采集](docs/AC自动采集脚本.md)。串口默认 `acfix 600 -37 35`，接管门槛 30°。复测按键任务首段请用 `acfix 600 -37 45`。见[四圈基线记录](docs/调试记录/2026-12-15_万向轮AC入弧候选参数.md)。

## 目录与模块架构

各驱动模块统一采用分层设计：`*.c/.h` 实现设备逻辑与状态机，`*_port.c/.h` 封装寄存器/HAL 访问，`*_config.h` 管理极性、周期与地址等编译期参数。

| 路径 | 状态 | 职责与运行机制 |
| --- | --- | --- |
| `Core/Lib/motor/` | 已接入 | **双电机、编码器与速度 PI**：TIM4 20 kHz PWM + 2 ms 换向保护；TIM2/TIM3 四倍频计数；TIM1 每 0.5 ms采样，累计64位里程、2 ms滑动测速及20 ms显示窗口；1 kHz定点位置式PI，正向前馈在50～100 mm/s渐入，反向仅PI；已悬空初测，带载待复测 |
| `Core/Lib/debug/` | 已接入 | **串口调试与遥测**：支持 `stop`、`motor`、`speed`、`pi`、`scope`、`led`、`buzzer` 指令；20 Hz 综合遥测或 200 Hz 单电机 5 ms 示波模式（VOFA+ `FireWater` 格式） |
| `Core/Lib/uart.c/.h` | 已接入 | **USART1 调试串口**：RX DMA 循环接收 + 块拷贝入环，TX 512 B 环形连续段零拷贝 DMA 直发，主循环 `UART_Task()` 统一推进 |
| `Core/Lib/can_bus/` | 已实现 | **通用 CAN1 驱动**：500 kbps，标准数据帧收发软队列、14 组掩码过滤器、3 邮箱超时中止与孤儿槽位防死锁回收（当前不初始化；以后需依次完成硬件初始化、软件Init/过滤器配置、Start及前台Task接入） |
| `Core/Lib/imu/` | 已接入 | **ICM45686 六轴 IMU 与姿态解算**：SPI2 寄存器级高速读写，SysTick 每2 ms（500 Hz，器件ODR 800 Hz）采样；`imu_attitude` 静止500样本校准 锁定排母铅垂轴与零偏，航向采用三轴点乘铅垂轴 + 编码器联锁静止死区 + 二阶梯形积分，降低转弯时的姿态误差 |
| `Core/Lib/oled/` | 已接入 | **0.96 寸 OLED 显示**：I2C1 400 kHz 中断异步分页状态机，带 BUSY 自动有限重试，仅占 129 B 页帧与 64 B 文本缓冲，主循环运行 `OLED_Task()` |
| `Core/Lib/key/` | 已接入 | **四路按键输入**：KEY1～KEY3 双边沿 EXTI 唤醒 + KEY4 轮询，SysTick 1 ms 倒计时消抖（空闲零关中断快速路径）与事件队列 |
| `Core/Lib/grayscale/` | 已接入 | **八路灰度传感器**：基于 Cortex-M3 `RBIT` 单周期硬件位反转指令无分支提取 8 路探头位图，支持通道极性翻转掩码与全黑/全白内联判别 |
| `Core/Lib/chassis/` | 已接入 | **底盘公共差速执行层**：默认 600 mm/s 巡航，统一负责大偏差降速、差速幅值/斜率限幅、单轮最低 100 mm/s 限速（C/D 小半径修正时为 50 mm/s）与去重下发 |
| `Core/Lib/line_track/` | 已接入 | **纯灰度循迹外环**：SysTick 1 ms 始终采样 + 3 拍多数表决，主循环 5 ms 定点 PD 差速，一键 `go` 无限时运行，经 `chassis` 驱动 1 ms 内环（AC交接候选已初步实测，仍需覆盖不同工况） |
| `Core/Lib/heading_hold/` | 已接入 | **独立陀螺仪航向闭环**：复用500 Hz `ImuAttitude`，5 ms 前台定点角度 P + 角速度 D、±180° 环绕折叠，一键 `head` 锁航（AC交接候选已初步实测，仍需覆盖不同工况） |
| `Core/Lib/task_app/`、`display/` | 已接入 | 任务分发、路线切换、圈时、声光与 OLED 状态页 |
| `Core/Lib/ac_test/` | 已接入 | AC、BD 及 Q2 分段测试 |
| `Core/Lib/indicator/` | 已接入 | **声光指示器**：板载 LED 与有源蜂鸣器寄存器级非阻塞开关控制 |
| `Core/Src/`、`Core/Inc/` | 已生成 | CubeMX 系统时钟（72 MHz）、外设初始化及中断入口（自定义代码严格位于 `USER CODE` 区） |
| `tests/`、`docs/` | 已配套 | 基于原生 GCC 的主机端 HAL 桩单元测试（IMU / OLED / UART）、硬件绑定与驱动迁移说明 |

---

## 外设与中断优先级速查

| 外设模块 | MCU 资源与引脚绑定 | 中断优先级 / 调度配置 |
| --- | --- | --- |
| 双电机与编码器 | 电机 1：PB9 (`TIM4_CH4`)、PA8 (`DIR1`)、PA0/PA1 (`TIM2`)<br>电机 2：PB8 (`TIM4_CH3`)、PB5 (`DIR2`)、PA6/PA7 (`TIM3`) | `TIM1_UP_IRQn`（**优先级 0**，2 kHz 采样 / 1 kHz 速度 PI），20 kHz PWM |
| 调试串口 | `USART1`：PA9 (TX)、PA10 (RX) | `DMA1_Ch4/5` + `USART1_IRQn`（**优先级 1**），`UART_Task()` / `DebugSerial_Task()` |
| OLED 屏幕 | `I2C1`：PB6 (SCL)、PB7 (SDA)，默认地址 `0x3C` | `I2C1_EV/ER_IRQn`（**优先级 2**），`OLED_Task()` |
| 四路按键 | KEY1～3：PC13、PC14、PC15；KEY4：PA15 | `EXTI15_10_IRQn`（**优先级 3**）+ `SysTick` 1 ms 消抖 |
| CAN 总线 | `CAN1`：PA11 (RX)、PA12 (TX)，500 kbps | `CAN1_TX/RX0/SCE_IRQn`（**优先级 4**），`CanBus_Task()` |
| ICM45686 | `SPI2`：PB12 (CS)、PB13 (SCK)、PB14 (MISO)、PB15 (MOSI) | `SysTick`（**优先级 15**）每2 ms采样，DWT 微秒超时保护 |
| 八路灰度 | PIN0～7（左→右）：PB11、PB10、PB1、PB0、PA5、PA4、PA3、PA2 | GPIO 输入直读（bit0 对应车头最左侧 PIN0） |
| 声光指示 | `BUZZER`：PB3，`LED`：PB4 | GPIO 推挽输出，上电默认关闭 |

---

## 构建与资源占用

### 1. 编译构建

确保 `cmake`（3.22+）、`ninja` 与 `arm-none-eabi-gcc` 已加入 `PATH`（STM32Cube 工具链通常位于 `%LOCALAPPDATA%\stm32cube\bundles\`），在工程根目录执行：

```powershell
# Debug 构建（-O2 -g3，生成 compile_commands.json 供 clangd 索引）
cmake --preset Debug
cmake --build --preset Debug

# Release 构建（-Os -g0 体积与效率优化）
cmake --preset Release
cmake --build --preset Release
```

构建产物位于 `build/<Preset>/stm32_Integrated_Track_Tracking_Car.elf`（Flash 起始地址 `0x08000000`）。

### 2. 当前静态资源占用

| 版本 | Debug Flash / 静态 RAM | Release Flash / 静态 RAM |
|---|---:|---:|
| 牛眼轮 d830a4c | 55,452 / 15,400 B | 47,228 / 15,392 B |
| 万向轮 98053bd | 57,064 / 15,432 B | 48,268 / 15,424 B |

数值来自链接报告，栈峰值需另外测量。

--- | ---: | ---: |
| `Debug` (`-O2 -g3`) | 31,576 B (48.18%) | 4,328 B (21.13%) |
| `Release` (`-Os -g0`) | 28,296 B (43.18%) | 4,320 B (21.09%) |

---

## 主机端单元测试

使用原生 `gcc` 编译运行模块状态机与边界条件测试（不会触发烧录或硬件动作）：

```powershell
powershell -ExecutionPolicy Bypass -File tests/task_app/run_tests.ps1
powershell -ExecutionPolicy Bypass -File tests/ac_test/run_tests.ps1
powershell -ExecutionPolicy Bypass -File tests/imu/run_tests.ps1
powershell -ExecutionPolicy Bypass -File tests/oled/run_tests.ps1
powershell -ExecutionPolicy Bypass -File tests/uart/run_tests.ps1
```

> 主机测试通过模拟寄存器与 HAL 回调验证异步状态机、数值换算、超时恢复和DMA/毫秒计数回绕，上板后仍需结合真实总线波形与硬件时序验证。

---

## 开发阶段与调试入口

速度 PI 周期 1 ms，基础 Kp=100、Ki=1000/s，启动加速度 6000 mm/s²。航向与灰度外环周期均为 5 ms，路线基准速度 600 mm/s。参见[开发计划与验证记录](docs/开发计划与验证记录.md)及[速度内环固化记录](docs/调试记录/2026-12-10_正向中速响应与参数固化.md)。

常用命令：`go` 一键 600 mm/s 灰度循迹、`head` 锁当前航向直行、`stop` 立即停止；`motor 2 200` 手动 20%，`speed 2 1000` 设闭环速度目标；`scope 3`/`scope 4` 切换灰度/航向 10 ms 遥测，`scope 2` 切换电机 2 的 5 ms 响应遥测，`scope 0` 恢复综合遥测。速度目标 1000 表示 1.000 原始脉冲/0.5 ms，不是 1000 RPM；完整单位、通道顺序和接口所有权见[接口手册](docs/驱动接口与调试命令.md)。

---

## 开发维护与文档索引

- **CubeMX 维护边界**：引脚与外设参数通过 `stm32_Integrated_Track_Tracking_Car.ioc` 修改，手写代码仅放置在 `/* USER CODE BEGIN/END */` 区域内，不直接修改 `Drivers/`、`Core/Lib/imu/vendor/` 或 `cmake/stm32cubemx/`。
- **新增源码注册**：新增模块源码与头文件路径在根目录 `CMakeLists.txt` 中显式声明。
- **详细设计文档**：
  - [开发计划与验证记录](docs/开发计划与验证记录.md)
  - [驱动接口与调试命令](docs/驱动接口与调试命令.md)
  - [外设列表与绑定关系](docs/外设列表与绑定关系.md)
  - [ICM45686 驱动迁移说明](docs/ICM45686驱动迁移.md)
  - [ICM45686 SPI 配置对比](docs/ICM45686_SPI配置对比.md)
  - [OLED I2C 中断驱动迁移说明](docs/OLED_I2C中断迁移.md)
  - [仓库协作与编码指南](AGENTS.md)

### 子模块同步说明

本工程可作为独立 Git 仓库维护，也可由父级集合仓库以 Git Submodule 方式引用。同步时先在本仓库内完成提交与推送，再在父仓库更新子模块指针：

```powershell
# 首次完整克隆父级集合仓库
git clone --recurse-submodules https://github.com/Cttangg/stm32project.git

# 在已有集合仓库中初始化并拉取子模块
git submodule update --init --recursive
```


## 历史调试记录

- [双轮与单轮 SpinTest](docs/双轮原地旋转串口测试.md)使用专用构建预设。
- [早期 AC 入线基线](docs/固件基线/2026-12-13_AC入线候选/README.md)保留当时参数及测试条件。
- [Q2 分段串口测试](docs/Q2_AB_BC串口测试.md)仅覆盖 AB 和 BC，完整路线由 KEY2 启动。
