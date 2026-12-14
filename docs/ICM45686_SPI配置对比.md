# ICM45686 厂家驱动与 SPI2 配置对比

原始对比日期：2026-12-02；当前状态复核：2026-12-09（c24cab7）。用户已确认本工程SPI2所接设备为ICM45686，并已确认六轴采集基本功能正常。厂家示例内容保留作历史对比；当前调度与接口以[外设列表](外设列表与绑定关系.md)和[驱动迁移](ICM45686驱动迁移.md)为准。

## 源码来源与保存范围

来源：`C:\Users\39347\workspace_ccstheia\ttc_integrated_ver\ICM45686_SPI(1).zip`。

原始压缩包 SHA256：`977F7EA1F4CD4F0D9BA5D4B3C5BA450E2E0791FB34A0B598B0E9686B5F5F9043`。

已原样复制 16 个文件至 `Core/Lib/imu/vendor/ICM45686_SPI/`，逐文件与 ZIP 内容进行 SHA256 校验：

- `ICM45686/`：8 个 InvenSense 核心驱动文件，版本字符串 `2.1.0`，保留原版权和许可。
- `transport/`：3 个 TI 平台传输及初始化示例文件。
- `filter/`：2 个姿态滤波示例文件。
- `empty.c`、`empty.syscfg`、`README.md`：示例入口、配置与原始说明。

未复制 IDE 工程配置、缓存、二进制和构建产物。ZIP 中的 `Debug/ti_msp_dl_config.c/.h` 仅用于交叉核对原 SPI 配置，不加入本工程。

已在 vendor 目录外完成 STM32 适配，CMake 只编译原始核心 `inv_imu_driver.c`、`inv_imu_transport.c` 及新增封装。原始 `transport/`、`filter/` 和入口含 TI 依赖，不编译到 STM32 固件；16 个原始文件保持不变，便于追溯。当前接入方式见 `ICM45686驱动迁移.md`。

## SPI 配置差异

对比依据：厂家包 `empty.syscfg`、生成的 `gSPI_config`、`transport/bsp_spi.h`、`transport/basic_read_reg.c`，以及当前 STM32 的 `MX_SPI2_Init()` 与 `HAL_SPI_MspInit()`。

| 项目 | 厂家包 TI 示例 | 当前 STM32 工程 | 处理建议 |
|---|---|---|---|
| 控制器 | TI SPI1，主机 | STM32 SPI2，主机 | 实例不同，均为主机 |
| 数据线路 | 独立 SCK、MOSI、MISO，GPIO CS | 全双工双线数据模式，独立 SCK/MOSI/MISO | 均按四线 SPI 使用 |
| 时钟极性 CPOL | 1，空闲高 | HIGH，空闲高 | 已与示例一致 |
| 时钟相位 CPHA | 1 | 2EDGE，即 CPHA=1 | 已与示例一致 |
| SPI 模式 | 模式 3 | 模式 3 | 已与示例一致 |
| 时钟频率 | 2 MHz | APB1 36 MHz ÷32＝1.125 MHz | 低于示例用于初次联调；÷16＝2.25 MHz，不等于示例的 2 MHz |
| 数据宽度 | 8 bit | 8 bit | 一致 |
| 位序 | MSB first | MSB first | 一致 |
| 片选 | PB6，普通 GPIO 输出，软件控制，低有效 | PB12，软件 NSS，IMU_CS 普通推挽输出，默认高 | 已适配低有效片选 |
| SCK | TI PB9 | STM32 PB13 | 按本板连接适配 |
| MOSI | TI PB8 | STM32 PB15 | 按本板连接适配 |
| MISO | TI PB7 | STM32 PB14 | 按本板连接适配 |
| SPI DMA / 中断 | 定时中断内等待 SPI 标志并逐字节传输 | SysTick 每 5 ms 直接等待 SPI 标志并传输 | 不使用 SPI IRQ/DMA；DWT 为事务提供有界超时 |

这里的频率建议用于复现和联调，不代表已经验证的 ICM45686 最大 SPI 频率；最高频率应另行依据器件手册与实测确认。

## 片选与传输约定

示例读取时发送 `reg | 0x80`，写入时发送 `reg & 0x7F`。地址与全部数据必须放在同一个 CS 低电平帧内，传输结束后拉高 CS；读取数据阶段发送 `0x00` 产生时钟。

原始 TI GPIO 初始化默认将 CS 拉低，传输函数结束时才拉高。STM32 移植建议将 PB12 的初始输出设置为高，避免空闲期间持续选中设备；进入事务后拉低，成功或失败退出时都恢复为高。

已在 `.ioc` 中调整为模式 3、软件 NSS、32 分频（1.125 MHz），PB12 改为 `IMU_CS` GPIO 输出、初始高电平。用户重新生成后，C 初始化与 MSP 已核对同步。

## 初始化及移植边界

示例 `setup_imu()` 设置四线 SPI、读写回调和微秒延时回调，上电等待 3 ms，读取 WHO_AM_I、执行软复位；设置加速度 ±4 g、陀螺仪 ±1000 dps、ODR 200 Hz 和 ODR/4 低通带宽，并按入参选择低噪声/低功耗模式。

示例还配置 IMU INT1 为高有效、脉冲、推挽数据就绪输出；当前 STM32 未确认该引脚的接线或 EXTI。器件内启用中断并不代表 MCU 已接通中断，后续需选择轮询或确认硬件中断引脚。

`inv_imu_transport_t` 需要适配 `read_reg`、`write_reg`、`sleep_us`；TI 的 `DL_SPI_*`、`SPI_CS()`、`delay_cycles()` 需由 STM32 HAL 与可靠微秒延时替换。原逐字节等待无超时且传输回调固定返回成功，移植时应返回实际传输错误，避免主循环卡住。示例中的 `printf`、滤波及浮点换算按实际需要选择，结合 F103 的 64 KB Flash 逐步评估占用。

已完成原文件复制、哈希校验、配置更新、生成代码核对和 STM32 驱动接入。Debug 编译及主机行为测试通过，基础六轴读取已获板上确认。厂家示例为 20 ms 定时器中断采集。本工程当前使用 2 ms 中断采样、800 Hz ODR、±2000 dps 量程，见[驱动配置](ICM45686驱动迁移.md)。
