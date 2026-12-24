# Wheeltec C63A (HW_1_1) 硬件规格与资源映射参考

## 1. MCU 与时钟树
- **MCU**：`STM32F407VET6`（Cortex-M4F，硬件单精度 FPU，512 KB Flash，128 KB 主 SRAM1+SRAM2，64 KB CCMRAM）
- **主时钟**：`HSE = 8.000 MHz` → `PLL (M=4, N=168, P=2, Q=7)` → `SYSCLK = 168 MHz`、`APB1 = 42 MHz`、`APB2 = 84 MHz`、`USB OTG FS = 48.000 MHz`
- **系统时基**：`SysTick` (1 kHz 毫秒时基) + `TIM5` (32-bit 自由运行 `1 µs` 时基) + `DWT->CYCCNT` (168 MHz 周期计数器) + `IWDG` (1000 ms 运行态 / 4500 ms 扇区擦除态)

## 2. 双 Type-C 串口物理定义
| 物理位置 | MCU 外设 | 引脚 | 芯片特性 | OpenWheelTechC63A 用途 |
|---|---|---|---|---|
| **上方 Type-C** | `UART4` | `PC10` (TX), `PC11` (RX) | CH9102，**无复位电路** | ROS2 主机专用通信口（`115200 8N1`，默认纯 24B V1 + Opt-in V2） |
| **下方 Type-C** | `USART1` | `PA9` (TX), `PA10` (RX) | CH9102，**带 DTR/RTS 一键 ISP** | 运行期 DMA CLI 控制台（115200 / 460800 / 921600）+ 一键刷机口 |

## 3. 全量引脚映射（HW_1_1）
| 子系统 | 引脚 | 电气配置 | 说明 |
|---|---|---|---|
| 硬件版本位 | `PC12`, `PD6`, `PD7` | Input Pull-Up | `{PD7, PD6, PC12} == 0b000` 为 HW_1_1 |
| 硬件急停 | `PE0` | Input Pull-Up + `EXTI0` 双边沿 | 默认 NC 蘑菇头接 GND：`PE0=0` 使能，`PE0=1` 急停（可经 `estop cal` 校准反转） |
| 按键 / 蜂鸣 / LED | `PD3` / `PD4` / `PD5` | Input PU / Output PP / Output PP | `PD4` 蜂鸣器需插上板载 `BP-PD4` 跳线帽才发声 |
| CAN2 伺服主线 | `PB12` (RX), `PB13` (TX) | `AF9_CAN2` Very High | 500 kbps，CiA-301 `85.7%` 采样点（`PSC=6, BS1=11, BS2=2`），Filter Bank 14 → FIFO1 |
| CAN1 扩展总线 | `PD0` (RX), `PD1` (TX) | `AF9_CAN1` Very High | 500 kbps，Filter Bank 0 → FIFO0，供外部设备扩展 |
| IMU ICM20948 | `PB6` (SCL), `PB7` (SDA) | `AF4_I2C1` **Open-Drain** 400 kHz | 地址 `0x68` (`WHO_AM_I=0xEA`)，含 9-SCL 死锁恢复；体坐标系绕 Z 轴 `-90°` 映射 |
| OLED SSD1306 | `PE4` (DC), `PC13` (RES), `PC14` (SDA), `PC15` (SCL) | Output PP **LOW Speed** | 4 线软件 SPI；`PC13..15` 属备份供电域，严禁高于 LOW Speed |
| ADC1 电源采样 | `PC2` (`IN12`), `PC3` (`IN13`) | Analog (`DMA2_S0` Circular) | `PC2` 为 11:1 分压（`V = ADC / 4095 * 36.3`）；`PC3` 电位器仅作只读诊断 |
| 24V RGB 灯带 | `PE5` (B), `PE6` (R), `PB9` (G) | `TIM9_CH1/2`, `TIM11_CH1` | 100 Hz PWM 稳态语义颜色指示 |
| USB Host FS | `PA11` (DM), `PA12` (DP) | `AF10_OTG_FS` | 通用 Xbox (XInput/X360/GIP) & HID 手柄直插口 |
| 安全扩展 IO | `PD12..PD15` | Input Pull-Up | 预留 4 路低有效数字输入（碰撞条/悬崖/回充到位） |
| SWD 调试口 | `PA13` (SWDIO), `PA14` (SWCLK) | 保留不复用 | 随时可接 ST-Link 硬件调试/救砖 |

## 4. 11 路零冲突 RM0090 DMA 分配表
| DMA 控制器 | Stream | Channel | 绑定外设 | 状态 |
|---|---|---|---|---|
| DMA1 | Stream 0 | Ch 1 | `I2C1_RX` | 预留扩展 |
| DMA1 | Stream 1 | Ch 4 | `USART3_RX` (RS485) | 预留扩展 |
| **DMA1** | **Stream 2** | **Ch 4** | **`UART4_RX` (ROS2)** | **已启用 (Circular + IDLE)** |
| DMA1 | Stream 3 | Ch 4 | `USART3_TX` (RS485) | 预留扩展 |
| **DMA1** | **Stream 4** | **Ch 4** | **`UART4_TX` (ROS2)** | **已启用 (Normal, SRAM1)** |
| DMA1 | Stream 5 | Ch 4 | `USART2_RX` (蓝牙) | 预留扩展 |
| DMA1 | Stream 6 | Ch 4 | `USART2_TX` (蓝牙) | 预留扩展 |
| DMA1 | Stream 7 | Ch 1 | `I2C1_TX` | 预留扩展 |
| **DMA2** | **Stream 0** | **Ch 0** | **`ADC1` (PC2/PC3)** | **已启用 (Circular HalfWord)** |
| **DMA2** | **Stream 5** | **Ch 4** | **`USART1_RX` (CLI)** | **已启用 (Circular + IDLE)** |
| **DMA2** | **Stream 7** | **Ch 4** | **`USART1_TX` (CLI)** | **已启用 (Normal, 4KB Ring)** |

## 5. Flash 512 KB 分区规划
| 扇区 | 起始地址 | 容量 | 用途 |
|---|---|---|---|
| Sector 0–5 | `0x0800_0000 – 0x0803_FFFF` | **256 KB** | OpenWheelTechC63A 应用程序（当前仅占用 ~109 KB / 42.7%） |
| **Sector 6** | **`0x0804_0000 – 0x0805_FFFF`** | **128 KB** | **参数存储 Bank A**（追加写 + `seq` + IEEE CRC32） |
| **Sector 7** | **`0x0806_0000 – 0x0807_FFFF`** | **128 KB** | **参数存储 Bank B**（Ping-Pong 掉电安全热备） |

## 6. ZLAC8015D (Node 1) CANopen 核心对象字典
- `0x2031:00`：固件版本
- `0x200F:00 = 1`：同步控制模式（**必须使用 `0x60FF:03` 32-bit 打包双轮转速** `((uint32_t)(uint16_t)R_rpm << 16) | (uint16_t)L_rpm`）
- `0x6060:00 = 3`：速度模式
- `0x6040:00`：CiA-402 控制字（`0x06 → 0x07 → 0x0F` 使能；`0x00` 失能；`0x00 → 0x80` 清错）
- `0x6041:00` / `0x603F:00`：状态字（核查 bit3 Fault & bit7 Warning）与故障码
- `0x2035:00`：母线电压（`0.01 V`）
- `TPDO0 (COB-ID 0x190)`：左右轮实时转速（`int32 × 2`，`0.1 RPM`）
- **B 类自动探测降级对象**（SDO Abort 自动安全跳过）：`RPDO0 (0x1600 ← 0x60FF0320)`、`0x6077` 相电流、`0x6064` 编码器位置、`0x2032` 驱动器温度、`0x1016` 驱动端心跳看门狗
- `0x2010:00 = 1`：仅通过 CLI `zlac save_eeprom` 显式触发，绝不开机盲写保护 EEPROM 寿命
