# 2025E 简易自行瞄准装置固件工程

基于 **STM32F103C8T6**（Cortex-M3 @ 72 MHz，64 KB Flash / 20 KB RAM）、STM32Cube HAL 与 C11 构建的固件工程。

本仓库（`Cttangg/2025E_Simple_Self-aiming_Device`）以 2024 年 H 题归档版本（`v1.0.0-2024H`）为起点建立，目标是在复用已验证底层驱动与速度内环的基础上，逐步剥离旧赛题业务、建立通用底盘基线并开展 2025E 新项目开发。CMake 与 CubeMX 工程名称已统一为 `2025E_Simple_Self-aiming_Device`（对应 `2025E_Simple_Self-aiming_Device.ioc`）。

---

## 项目迁移阶段

- **第一阶段：仓库建立** — 已完成（2024H 已归档为 `v1.0.0-2024H`，完整 Git 历史、分支及标签已迁移至本仓库）。
- **第二阶段：本地工程建立** — 已完成（CMake 与 `.ioc` 工程已更名为 `2025E_Simple_Self-aiming_Device`，完成本地独立编译验证及文档入口更新）。
- **第三阶段：剥离旧项目业务代码** — 已完成（已移除 `ac_test` 与旧路线黑匣子、清空 `task_app` 旧赛题逻辑并保留注册框架、重构 `display` 通用四行接口、清理 `debug_serial` 旧题目命令）。
- **第四阶段：建立通用底盘基线** — 已完成（保留速度内环、缓启动、换向保护与通用串口调试，完成全预设编译、10 项主机回归测试及资源统计，基线标签 `baseline-chassis-v1.0`，详见 [通用底盘基线说明](docs/固件基线/通用底盘基线_v1.0.md)）。
- **第五阶段：文档及测试整理** — 已完成（已清理旧赛题专用文档、旧路线数据与样例压缩包，归档 [2025E 赛题 PDF](docs/赛题资料/2025E/E题_简易自行瞄准装置.pdf) 与任务说明，更新外设绑定表、通用串口命令手册及 2025E 开发计划）。
- **第六阶段：新项目需求分析** — 待明确 2025E 硬件组成、资源需求与软件功能后展开。

---

## 当前代码基线与目录架构

当前代码已处于通用底盘基线 `baseline-chassis-v1.0`（2024H 旧赛题业务已剥离），上电默认关闭速度闭环，CAN 默认不初始化。各驱动模块采用分层设计：`*.c/.h` 实现设备逻辑与状态机，`*_port.c/.h` 封装寄存器/HAL 访问，`*_config.h` 管理编译期参数。

| 路径 | 当前状态 | 职责与说明 |
| --- | --- | --- |
| `Core/Lib/motor/` | 保留 | **双电机、编码器与速度 PI**：TIM4 20 kHz PWM + 2 ms 换向保护；TIM2/TIM3 四倍频计数；TIM1 每 0.5 ms 采样、1 kHz 定点位置式 PI + 分段前馈 + 缓启动 |
| `Core/Lib/uart.c/.h` | 保留 | **USART1 调试串口**：RX DMA 循环接收 + 块拷贝入环，TX 512 B 环形连续段零拷贝 DMA 直发，主循环 `UART_Task()` 推进 |
| `Core/Lib/imu/` | 保留 | **ICM45686 六轴 IMU 与姿态解算**：SPI2 寄存器级读写，SysTick 每 2 ms（500 Hz）采样；静止 500 样本校准铅垂轴与零偏，二阶梯形积分 |
| `Core/Lib/oled/` | 保留 | **0.96 寸 OLED 显示**：I2C1 400 kHz 中断异步分页状态机，带 BUSY 有限重试，主循环运行 `OLED_Task()` |
| `Core/Lib/key/` | 保留 | **四路按键输入**：KEY1～3 双边沿 EXTI + KEY4 轮询，SysTick 1 ms 消抖与事件队列 |
| `Core/Lib/indicator/` | 保留 | **声光指示器**：板载 LED 与有源蜂鸣器寄存器级非阻塞控制 |
| `Core/Lib/grayscale/` | 保留 | **八路灰度传感器**：Cortex-M3 `RBIT` 位图提取，支持通道极性掩码与全黑/全白判别 |
| `Core/Lib/chassis/` | 保留 | **底盘公共差速执行层**：差速幅值/斜率限幅、单轮最低限速与去重下发 |
| `Core/Lib/can_bus/` | 保留（默认禁用） | **通用 CAN1 驱动**：500 kbps，软队列、14 组过滤器与邮箱超时回收，当前启动不调用 `MX_CAN_Init` |
| `Core/Lib/heading_hold/`、`line_track/` | 暂时保留 | 独立航向闭环与灰度循迹外环（5 ms 周期，已移除旧路线出弧黑匣子） |
| `Core/Lib/debug/` | 已清理 | 通用串口调试与遥测（保留 `stop`/`motor`/`speed`/`pi`/`accel`/`led`/`buzzer`/`scope`/`go`/`head`/`imu`/`tpd`/`hpd`/`hstep*` 与 `SpinTest`） |
| `Core/Lib/display/` | 已重构 | 通用四行 OLED 状态显示（`Display_SetState`/`Display_SetInfo`/`Display_SetTask`） |
| `Core/Lib/task_app/` | 已重构 | 通用任务调度与按键启停框架（通过 `TaskApp_Register` 接入新任务） |
| `Core/Src/`、`Core/Inc/` | CubeMX 维护 | 系统时钟（72 MHz）、外设初始化及中断入口（自定义代码位于 `USER CODE` 区） |
| `tests/`、`docs/` | 已配套 | 原生 GCC 主机端 HAL 桩单元测试（10 套）与驱动/调试文档 |

---

## 外设与中断优先级速查

| 外设模块 | MCU 资源与引脚绑定 | 中断优先级 / 调度配置 |
| --- | --- | --- |
| 双电机与编码器 | 电机 1：PB9 (`TIM4_CH4`)、PA8 (`DIR1`)、PA0/PA1 (`TIM2`)<br>电机 2：PB8 (`TIM4_CH3`)、PB5 (`DIR2`)、PA6/PA7 (`TIM3`) | `TIM1_UP_IRQn`（**优先级 0**，2 kHz 采样 / 1 kHz 速度 PI），20 kHz PWM |
| 调试串口 | `USART1`：PA9 (TX)、PA10 (RX) | `DMA1_Ch4/5` + `USART1_IRQn`（**优先级 1**），`UART_Task()` / `DebugSerial_Task()` |
| OLED 屏幕 | `I2C1`：PB6 (SCL)、PB7 (SDA)，默认地址 `0x3C` | `I2C1_EV/ER_IRQn`（**优先级 2**），`OLED_Task()` |
| 四路按键 | KEY1～3：PC13、PC14、PC15；KEY4：PA15 | `EXTI15_10_IRQn`（**优先级 3**）+ `SysTick` 1 ms 消抖 |
| CAN 总线 | `CAN1`：PA11 (RX)、PA12 (TX)，500 kbps | `CAN1_TX/RX0/SCE_IRQn`（**优先级 4**），当前未启用 |
| ICM45686 | `SPI2`：PB12 (CS)、PB13 (SCK)、PB14 (MISO)、PB15 (MOSI) | `SysTick`（**优先级 15**）每 2 ms 采样，DWT 微秒超时保护 |
| 八路灰度 | PIN0～7（左→右）：PB11、PB10、PB1、PB0、PA5、PA4、PA3、PA2 | GPIO 输入直读（bit0 对应最左侧 PIN0） |
| 声光指示 | `BUZZER`：PB3，`LED`：PB4 | GPIO 推挽输出，上电默认关闭 |

---

## 构建与资源占用

### 1. 编译构建

确保 `cmake`（3.22+）、`ninja` 与 `arm-none-eabi-gcc` 可用（STM32Cube 工具链通常位于 `%LOCALAPPDATA%\stm32cube\bundles\gnu-tools-for-stm32\`），在工程根目录执行：

```powershell
# Debug 构建（-O2 -g3，生成 compile_commands.json 供 clangd 索引）
cmake --preset Debug
cmake --build --preset Debug

# Release 构建（-Os -g0，体积优化）
cmake --preset Release
cmake --build --preset Release
```

构建产物位于 `build/<Preset>/2025E_Simple_Self-aiming_Device.elf`（Flash 起始地址 `0x08000000`）。

### 2. 当前静态资源占用（`baseline-chassis-v1.0`）

基于 `arm-none-eabi-gcc 14.3.1` 链接报告（静态 RAM 不等同于运行期栈峰值）：

| 预设 | 优化与调试选项 | Flash 占用（相对 2024H） | 静态 RAM 占用（相对 2024H） |
| --- | --- | ---: | ---: |
| `Debug` | `-O2 -g3` | 47,624 B / 72.67%（-9,708 B） | 5,392 B / 26.33%（-10,040 B） |
| `Release` | `-Os -g0` | 41,956 B / 64.02%（-6,584 B） | 5,392 B / 26.33%（-10,032 B） |
| `SpinTest` | `-O2 -g3`, `MOTOR_SPIN_TEST=1` | 50,368 B / 76.86% | 9,040 B / 44.14% |

---

## 主机端单元测试

使用原生 `gcc` 编译运行模块状态机与边界条件测试（不会触发烧录或硬件动作）：

```powershell
powershell -ExecutionPolicy Bypass -File tests/imu/run_tests.ps1
powershell -ExecutionPolicy Bypass -File tests/oled/run_tests.ps1
powershell -ExecutionPolicy Bypass -File tests/uart/run_tests.ps1
powershell -ExecutionPolicy Bypass -File tests/motor/run_tests.ps1
powershell -ExecutionPolicy Bypass -File tests/attitude/run_tests.ps1
```

> 主机测试通过模拟寄存器与 HAL 回调验证异步状态机、数值换算、超时恢复和 DMA/毫秒计数回绕，上板后仍需结合真实总线波形与硬件时序验证。

---

## 开发维护与文档索引

- **CubeMX 维护边界**：引脚与外设参数通过 `2025E_Simple_Self-aiming_Device.ioc` 维护，手写代码仅放置在 `/* USER CODE BEGIN/END */` 区域内，不直接修改 `Drivers/`、`Core/Lib/imu/vendor/` 或 `cmake/stm32cubemx/`。
- **新增源码注册**：新增模块源码与头文件路径在根目录 `CMakeLists.txt` 中显式声明。
- **常用文档**：
  - [2025年E题_简易自行瞄准装置任务说明](docs/2025年E题_简易自行瞄准装置任务说明.md)（官方 PDF：[E题_简易自行瞄准装置.pdf](docs/赛题资料/2025E/E题_简易自行瞄准装置.pdf)）
  - [2025E 开发计划与验证记录](docs/开发计划与验证记录.md)
  - [通用底盘基线_v1.0](docs/固件基线/通用底盘基线_v1.0.md)
  - [仓库协作与编码指南](AGENTS.md)
  - [外设列表与绑定关系](docs/外设列表与绑定关系.md)
  - [驱动接口与调试命令](docs/驱动接口与调试命令.md)
  - [ICM45686 驱动迁移说明](docs/ICM45686驱动迁移.md)
  - [ICM45686 SPI 配置对比](docs/ICM45686_SPI配置对比.md)
  - [OLED I2C 中断驱动迁移说明](docs/OLED_I2C中断迁移.md)
  - [速度内环固化记录](docs/调试记录/2026-12-10_正向中速响应与参数固化.md)
  - [2024H 归档基线说明](docs/固件基线/2024H项目归档.md)
