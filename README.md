# STM32 循迹小车固件工程

基于 **STM32F103C8T6**（Cortex-M3 @ 72 MHz，64 KB Flash / 20 KB RAM）、STM32Cube HAL 与 C11 构建的双电机循迹小车固件工程。

当前已完成基础驱动、双路1 ms速度PI、姿态、底盘差速、航向与灰度外环，并取得600 mm/s基准下四条有效AC入线正常记录。闭环上电关闭，CAN暂停使用。当前先完成题1的A→B及题2的A→B→C→D→A，任务节点、声光提示和整题验收仍待完成。

当前记录：[2026-12-13固件基线、默认参数与经验](docs/固件基线/2026-12-13_AC入线候选/README.md)。初次归档基于当时未提交工作区，不能只靠当时HEAD复现；当前源码另含后续Q1和Q2单段试验，历史固件留存位置与SHA-256见基线记录，后续安排见[开发计划与验证记录](docs/开发计划与验证记录.md)。

默认AC参数已对齐实测：`acfix`即`acfix 600 -37 20`；接管门槛20°、中间四路PIN2～PIN5。Q1/Q2另按[路线与节点需求分析](docs/Q1_Q2需求与实现分析.md)开发，不沿用Q3斜入线修正作为通用切换条件。

[按键任务入口](docs/按键入口与任务接口.md)已实现：首次KEY1～4选题，再按同键停车等待1秒后启动，完成先停机再同步亮响1秒。[Q1](docs/Q1单段测试.md)已实现600mm/s相对航向直行、原始灰度见黑即停、2.5秒运行超时；实车B点覆盖待验证。Q2～4仍为空实现，后续在`Core/Lib/task_app/questions.c`填入路线。

[Q2单段串口试验](docs/Q2_AB_BC串口测试.md)：`scope 8`后发送`q2test 600`，AB捕线直接接BC循迹，全白停车，记录出弧角度误差；不进行Q3修正，不等于KEY2完整路线已实现。

---

## 目录与模块架构

各驱动模块统一采用分层设计：`*.c/.h` 实现设备逻辑与状态机，`*_port.c/.h` 封装寄存器/HAL 访问，`*_config.h` 管理极性、周期与地址等编译期参数。

| 路径 | 状态 | 职责与运行机制 |
| --- | --- | --- |
| `Core/Lib/motor/` | 已接入 | **双电机、编码器与速度 PI**：TIM4 20 kHz PWM + 2 ms 换向保护；TIM2/TIM3 四倍频计数；TIM1 每 0.5 ms采样，累计64位里程、2 ms滑动测速及20 ms显示窗口；1 kHz定点位置式PI，正向前馈在50～100 mm/s渐入，反向仅PI；已悬空初测，带载待复测 |
| `Core/Lib/debug/` | 已接入 | **串口调试与遥测**：支持 `stop`、`motor`、`speed`、`pi`、`scope`、`led`、`buzzer` 指令；20 Hz 综合遥测或 200 Hz 单电机 5 ms 示波模式（VOFA+ `FireWater` 格式） |
| `Core/Lib/uart.c/.h` | 已接入 | **USART1 调试串口**：RX DMA 循环接收 + 块拷贝入环，TX 512 B 环形连续段零拷贝 DMA 直发，主循环 `UART_Task()` 统一推进 |
| `Core/Lib/can_bus/` | 已实现 | **通用 CAN1 驱动**：500 kbps，标准数据帧收发软队列、14 组掩码过滤器、3 邮箱超时中止与孤儿槽位防死锁回收（当前不初始化；以后需依次完成硬件初始化、软件Init/过滤器配置、Start及前台Task接入） |
| `Core/Lib/imu/` | 已接入 | **ICM45686 六轴 IMU 与姿态解算**：SPI2 寄存器级高速读写，SysTick 每2 ms（500 Hz，器件ODR 800 Hz）采样；`imu_attitude` 静止500样本校准 锁定排母铅垂轴与零偏，航向采用三轴点乘铅垂轴 + 编码器联锁静止死区 + 二阶梯形积分，彻底隔绝转圈向心加速度 |
| `Core/Lib/oled/` | 已接入 | **0.96 寸 OLED 显示**：I2C1 400 kHz 中断异步分页状态机，带 BUSY 自动有限重试，仅占 129 B 页帧与 64 B 文本缓冲，主循环运行 `OLED_Task()` |
| `Core/Lib/key/` | 已接入 | **四路按键输入**：KEY1～KEY3 双边沿 EXTI 唤醒 + KEY4 轮询，SysTick 1 ms 倒计时消抖（空闲零关中断快速路径）与事件队列 |
| `Core/Lib/grayscale/` | 已接入 | **八路灰度传感器**：基于 Cortex-M3 `RBIT` 单周期硬件位反转指令无分支提取 8 路探头位图，支持通道极性翻转掩码与全黑/全白内联判别 |
| `Core/Lib/chassis/` | 已接入 | **底盘公共差速执行层**：默认 600 mm/s 巡航，统一负责大偏差降速、差速幅值/斜率限幅、单轮最低 100 mm/s 限速与去重下发 |
| `Core/Lib/line_track/` | 已接入 | **纯灰度循迹外环**：SysTick 1 ms 始终采样 + 3 拍多数表决，主循环 5 ms 定点 PD 差速，一键 `go` 无限时运行，经 `chassis` 驱动 1 ms 内环（AC交接候选已初步实测，仍需覆盖不同工况） |
| `Core/Lib/heading_hold/` | 已接入 | **独立陀螺仪航向闭环**：复用500 Hz `ImuAttitude`，5 ms 前台定点角度 P + 角速度 D、±180° 环绕折叠，一键 `head` 锁航（AC交接候选已初步实测，仍需覆盖不同工况） |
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

| 构建预设 | Flash 占用 (64 KB) | RAM 占用 (20 KB) |
| --- | ---: | ---: |
| `Debug` (`-O2 -g3`) | 31,576 B (48.18%) | 4,328 B (21.13%) |
| `Release` (`-Os -g0`) | 28,296 B (43.18%) | 4,320 B (21.09%) |

---

## 主机端单元测试

使用原生 `gcc` 编译运行模块状态机与边界条件测试（不会触发烧录或硬件动作）：

```powershell
powershell -ExecutionPolicy Bypass -File tests/imu/run_tests.ps1
powershell -ExecutionPolicy Bypass -File tests/oled/run_tests.ps1
powershell -ExecutionPolicy Bypass -File tests/uart/run_tests.ps1
```

> 主机测试通过模拟寄存器与 HAL 回调验证异步状态机、数值换算、超时恢复和DMA/毫秒计数回绕，上板后仍需结合真实总线波形与硬件时序验证。

---

## 开发阶段与调试入口

当前已完成基础驱动验证与悬空PI初调，进入落地带载复测；悬空结果不代表全负载整定完成。完整验收表、后续模块与前置标定条件见[开发计划](docs/开发计划与验证记录.md)。

| 阶段 | 状态 |
|---|---|
| 基础驱动封装、任务精简与用户逐项板上确认 | 完成；CAN暂停 |
| 文档汇总及Debug/Release、IMU/OLED/UART主机回归 | 本次完成 |
| 开环阶跃响应测量、双路PI整定 | 悬空初调完成，带载待复测 |
| 机械标定、底盘运动与循迹外环 | 待开发 |
| IMU姿态与可选定位融合、应用状态机、带载回归 | 待开发 |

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


本次实机响应、参数及原始记录见[悬空速度内环调试记录](docs/调试记录/2026-12-09_悬空速度内环.md)。默认Kp=100、Ki=5000/s；这组参数仅作为悬空基准，闭环上电仍关闭。


第二轮已评估更快候选80/3200，中速悬空稳定时间约30～45 ms，运行中速度阶跃约10 ms；低速及左轮反向仍有越界，尚未固化为默认。详见[快速响应可达范围评估](docs/调试记录/2026-12-09_快速响应可达范围评估.md)。


最新调整：内环明确固定1 ms，固件默认100/5000，已烧录；中速启动观测约5～10 ms，低速和减速未统一达到<20 ms，不能作全工况保证。见[1 ms激进内环记录](docs/调试记录/2026-12-09_1ms激进内环.md)。


高速实测：右轮目标44000时平均约40709、PWM约97%；满输出空载约41394，当前条件不支持确认满载44000。详见[右后轮高速测试](docs/调试记录/2026-12-09_右后轮高速测试.md)。


平均600 mm/s工作点评估完成：悬空双轮约49%/53%PWM，±100 mm/s的t90约10～25 ms；确认前轮随动、后轮差速，外环建议先5 ms PD，几何尺寸暂不可信。详见[600 mm/s内外环评估](docs/调试记录/2026-12-09_600mmps内外环评估.md)。

当前为位置式PI、分段正向前馈和超速时的分段比例制动，基础默认100/100已烧录。500～700 mm/s区间100 mm/s阶跃的24次悬空测试，进入目标±5%的平均时间7.83 ms、最慢13 ms；静止启动到600 mm/s仍约30 ms，低速、反向和带载待另行整定。见[接口说明](docs/驱动接口与调试命令.md)、[前馈标定](docs/调试记录/2026-12-09_死区细测与前馈v1.md)及[平均响应优化记录](docs/调试记录/2026-12-10_变速平均响应优化.md)。主机回归、Debug/Release构建通过；正式固件无临时记录缓冲，Debug占用Flash 31,976 B、静态RAM 4,328 B，Release为28,536 B、4,320 B。上文参数与响应均为历史记录。

独立`SpinTest`预设支持双轮等幅反向，以及用户授权的限时单轮试验；另一轮PWM保持零。1 ms记录起始256点，蓝牙状态覆盖后续最长5秒，自动停车后限速回放，不通过SWD提取数据。运动前必须确认已断开SWD；烧录时另行通知用户准备。测试版已完成单轮正反向、3秒起转和变速实测。构建及采集见[串口测试说明](docs/双轮原地旋转串口测试.md)，曲线与结果见[蓝牙单轮闭环实测](docs/调试记录/2026-12-10_蓝牙单轮闭环实测.md)。

最新固化：基础默认已更新为**Kp=100、Ki=1000/s**并写入正式Debug固件。现场正向500↔700 mm/s的11条有效变速记录平均稳定13.09 ms，最大减速下冲9.57%，尚非全工况最优；详见[正向中速响应与参数固化](docs/调试记录/2026-12-10_正向中速响应与参数固化.md)。停止测试后只做了烧录和零速静态校验。当前Debug占用Flash 31,920 B、静态RAM 4,328 B，Release为28,604 B、4,320 B；上面的100/100及相关结果为历史阶段。
