<div align="center">
  <img src="assets/logo-banner.png" alt="OpenWheelTechC63A Banner" width="760" />

  <h3>为 Wheeltec C63A (STM32F407VET6) 从零重写的新一代开源机器人底盘固件</h3>
  <p><strong>零 RTOS 历史包袱 · 工业级硬件安全内核 · 1ms CANopen RPDO · 全系 Xbox USB 主机 · 巨型数字驾驶舱 OLED · AI Agent 一键适配</strong></p>

  <p>
    <img src="https://img.shields.io/badge/MCU-STM32F407VET6%20%40%20168MHz-0ea5e9?style=flat-square" alt="MCU" />
    <img src="https://img.shields.io/badge/Core-Pure%20C11%20%2B%20Host%20CTest-10b981?style=flat-square" alt="C11" />
    <img src="https://img.shields.io/badge/Flash-109KB%20%2F%20256KB%20(42%25)-6366f1?style=flat-square" alt="Flash" />
    <img src="https://img.shields.io/badge/RAM-25KB%20%2F%20128KB%20(19%25)-f59e0b?style=flat-square" alt="RAM" />
    <img src="https://img.shields.io/badge/Build-CMake%20%2B%20Arm%20GCC-334155?style=flat-square" alt="Build" />
    <img src="https://img.shields.io/badge/License-MIT-22c55e?style=flat-square" alt="License" />
  </p>
</div>

---

## 为什么重写它？

Wheeltec C63A 硬件本身是一块接口非常扎实的 `STM32F407VET6`（168 MHz Cortex-M4F + 双 CAN + 双 Type-C + ICM20948 + USB OTG FS + 24V RGB + OLED）工业底盘主控板，但原厂固件长期叠加了大量历史遗留代码，在实车审计中暴露出 **33 项严重工程缺陷**（无硬件看门狗、CAN 发送持锁死循环、将栈内存直接传给 UART DMA、单字节串口中断溢出、`LOG3` 每 50 ms 仅吐 2 字节、开机无条件擦写伺服 EEPROM、仅硬编码自家单款手柄接收器、`led_toggle` 误翻转蜂鸣器、单扇区 Flash 擦写掉电易丢参等）。

**OpenWheelTechC63A** 在**不改一颗电阻、不飞一根线**的前提下，将这块主控板的算力与外设价值 **100% 榨干**，彻底重构为一套干净、确定性、可宿主机单元测试、且对二次开发与 AI Agent 极其友好的开源底盘平台。

---

## 核心碾压对比（实测数据 vs 原厂固件）

| 能力维度 | 原厂 WHEELTEC 固件 | **OpenWheelTechC63A** | 工程代差 |
|---|---|---|---|
| **构建与可测试性** | 闭源 Keil MDK 工程，0 单元测试，只能盲烧试错 | **CMake + Ninja + Arm GCC**，`core/` 100% 纯 C11 宿主机 **8/8 CTest 0.17s 秒过** | 现代 CI/CD 工程体系 |
| **调度与确定性** | 8+ FreeRTOS 任务 + 每次 RGB 变色动态建/删任务造成堆碎片 | **时间触发超级循环 + 0 动态堆分配 (`malloc=0`)** + `DWT->CYCCNT` 微秒级 WCET 实时剖析 | 确定性零抖动 |
| **串口 / CLI 诊断** | `USART1` 阻塞 `fputc` + `LOG3` 每 50 ms 仅发 2 字节（40 B/s） | **全双工 Circular DMA + IDLE 中断 + 4 KB 非阻塞 TX 环**，支持切换 **`921600 bps`** 与 `--json` | **288× ~ 2300× 提速** |
| **ZLAC8015D 伺服控制** | 每次速度下发用 5 ms 阻塞 SDO 轮询，开机狂写 `0x2010` 烧毁 EEPROM，断电卡死邮箱 | **异步 CANopen RPDO0（`< 1 ms`）自动探测 + SDO 降级** + CiA-301 `85.7%` 采样点 + 50 ms 邮箱超时自动中止 + 保护 EEPROM | **5×+ 响应速度 + 零死锁** |
| **功能安全与急停** | 无 IWDG 看门狗、无黑匣子、`PE0` 轮询且与常见 NC 蘑菇头极性相反 | **7 状态安全内核 + `EXTI0` `<1 ms` 硬件急停** + **IWDG** + **32 条事件黑匣子** + **HardFault 现场捕获** + 翻车/撞击/堵转/过流保护 | 工业级功能安全 |
| **USB 手柄兼容性** | 仅硬编码匹配原厂单一 2.4G 接收器（限制 2 接口 / 256B 描述符） | **全系通用 Xbox USB 主机**：XInput 有线、Xbox 360 2.4G、**Xbox One / Series X\|S (GIP)**、通用 HID 手柄 + **震动反馈** + 4 档限速 + 死人开关 | 真正即插即用 |
| **OLED 128×64 界面** | 密密麻麻小字堆砌，2 米外看不清，全屏阻塞刷屏卡顿控制环 | **巨型 24px 工业数码管 Hero 主屏**（驻车显电压/电量，行驶自动切速度 `m/s`，故障全宽反白直显根因）+ 5 页每 10 ms 仅刷 1 页（`140 µs`） | 一眼看清 + 零卡顿 |
| **电池管理** | 简单 ADC 电压显示，无电量/功率估算 | **默认 8S 磷酸铁锂 (LiFePO4)**（可选 7S 三元 / 6S LiPo）内阻补偿 OCV + 实时瓦特 (`W`) + 单次耗电 (`Wh/mAh`) | 完整能源仪表 |
| **参数存储** | Sector 7 单扇区擦写，仅存 2 个 `uint32`，掉电丢配置 | **Sector 6/7 A/B Ping-Pong 追加日志 + IEEE CRC32**，40+ 参数在线热调，擦写前自动拉长 IWDG 并锁止运动 | 掉电永不丢参 |
| **ROS2 协议** | `UART4` 混发超声/回充杂帧，易导致上位机坏帧计数飙升 | **默认纯 24B V1 零噪声模式**（100% 兼容现有 ROS2 驱动，0 坏帧）+ **Opt-in V2 (`0xA5 0x5A` + CRC16)** 扩展编码器/相电流/温度/状态字 | 无缝平替 + 面向未来 |
| **硬件扩展性** | 驱动逻辑与电机、协议硬耦合在全局结构体中 | **可插拔 `owt_motor_ops_t` 驱动抽象** + `AGENTS.md` + `EXTENDING.md`，轻松接入 ODrive / VESC / RS485 / 超声波 / 自动回充 | 面向未来的底座 |

---

## OLED 驾驶舱页面一览（短按 `User` 键或手柄十字键左右切换）

| 页码 | 页面 | 核心内容 |
|---|---|---|
| **1/5** | **HERO 主屏（默认）** | 顶栏稳态状态徽章（`READY` / `ROS` / `XBOX` / `BENCH` / 反白 `E-STOP`）+ **居中巨型 24px 工业大数字**（Auto 模式下驻车显示 `26.4V`、行驶自动切换 `0.45 m/s`；支持 `oled hero <auto\|vol\|soc\|vel\|watt>` 锁定）+ 底部电量进度条 + 实时轮速/功率/Wh |
| **2/5** | **DRIVE 伺服** | ZLAC8015D 在线状态 / 版本 / `RPDO` vs `SDO`、左右轮目标/实测 RPM、相电流 (`A`)、母线电压、驱动器温度、`0x6041`/`0x603F` |
| **3/5** | **SAFETY 黑匣子** | 安全状态机、`V1 Flag_Stop`、`PE0` 原始电平与触发极性、急停计数、故障/警告掩码、上次复位原因（`POR`/`SW`/`IWDG`）与 HardFault `PC` |
| **4/5** | **IMU / ODOM** | 200 Hz Mahony AHRS 姿态（Roll / Pitch / Yaw / 倾角）、合加速度与峰值冲击 (`g`)、编码器里程计 (`X, Y, Trip m`) |
| **5/5** | **SYSTEM 系统** | 固件版本与 Git SHA、Xbox 手柄协议与档位、`DWT` 控制环 WCET (`µs`)、CAN2 `TEC/REC`、ROS2 收发统计、上位机 IP |

> **板载 `User` 键 (`PD3`) 快捷操作**：短按切页 · 双击清除锁存故障 · 长按 1.2s 执行 200 采样静态陀螺仪零偏标定。

---

## 快速上手（Build · Test · Flash · CLI）

### 1. 环境准备
- `CMake >= 3.22`、`Ninja`
- **宿主机测试**：任意 `gcc` / MinGW-W64
- **交叉编译**：[Arm GNU Toolchain (`arm-none-eabi-gcc`)](https://developer.arm.com/downloads/-/arm-gnu-toolchain-downloads)（已内置 Windows/Linux/macOS 自动路径探测）
- **串口工具**：`Python 3.10+` + `pyserial` (`pip install pyserial`)

### 2. 一键运行宿主机单元测试 + 交叉编译 STM32 固件
```bash
# 运行全部 8 组纯 C11 宿主机单元测试（0 硬件依赖）
cmake --preset host-tests
cmake --build --preset host-tests
ctest --preset host-tests --output-on-failure

# 交叉编译 STM32F407VET6 固件（生成 .elf / .bin / .hex）
cmake --preset stm32-release
cmake --build --preset stm32-release
```

### 3. 通过下方 Type-C 口 (`USART1`) 备份原固件并一键烧录
> C63A **下方 Type-C 口**（靠近板边，CH9102）自带 DTR/RTS 一键 ISP 电路，无需拆壳跳线 `BOOT0`！

```bash
# 1) 探测 STM32F407 ROM Bootloader（校验 Chip ID 0x0413）
python tools/owt_flash.py probe --port COM4

# 2) 双遍读取 + SHA-256 校验备份原厂 512 KB Flash（可选，若原厂开启 RDP1 会自动提示）
python tools/owt_flash.py backup --port COM4 --out backup_stock_c63a.bin

# 3) 擦除、烧录并 100% 回读校验（若原厂固件开启了 RDP1 保护，追加 --unlock-if-rdp1）
python tools/owt_flash.py flash --port COM4 --bin build/stm32-release/openwheeltech_c63a.bin
```

### 4. 连接非阻塞 DMA CLI 控制台
```bash
# 一键硬件全量自检
python tools/owt_cli.py --port COM4 "selftest"

# 机器可读 JSON 全量状态（适合脚本/上位机/AI Agent）
python tools/owt_cli.py --port COM4 "status --json"

# 进入交互式控制台（常用命令：status, zlac, estop cal, imu cal_gyro, oled hero, param, can_mon on, faults blackbox, perf, bench, bootloader）
python tools/owt_cli.py --port COM4
```

---

## 仓库架构

```text
OpenWheelTechC63A/
├── core/          # 100% 平台无关纯 C11 核心（安全内核/运动学/Mahony AHRS/电池/CANopen/V1&V2/Xbox解析/CLI/A-B存储）
├── bsp/           # STM32F407VET6 硅片级 BSP（168MHz时钟/IWDG&黑匣子/零冲突DMA串口/CAN1&2/硬件I2C1/ADC/低速OLED SPI/A-B Flash）
├── drivers/       # 板载外设驱动（ICM20948 / SSD1306 24px 驾驶舱 / 稳态RGB&蜂鸣器 / ZLAC8015D owt_motor_ops_t 实现）
├── usb_host/      # 零堆内存全系 Xbox (XInput/X360/GIP) + 通用 HID USB Host 协议栈
├── app/           # 确定性时间触发超级循环、5 页 OLED 驾驶舱 UI、16 指令 DMA CLI
├── tests/         # 8 组宿主机 CTest 单元测试
├── tools/         # 零外部依赖 Python USART1 ISP 烧录备份工具 & 非阻塞 CLI 客户端
├── docs/          # 硬件约束手册 (HARDWARE_C63A.md) & 功能扩展指南 (EXTENDING.md)
└── AGENTS.md      # 专供 AI Coding Agent 的架构铁律与二次开发手册
```

---

## 给 AI Coding Agent 的开箱适配提示词

如果你希望让 Claude Code、Cursor、Antigravity、Codex 或其他 AI Agent 帮你把本固件快速适配到**你自己的电机驱动器（如 ODrive / VESC / Modbus-RTU / 四驱）**、**自定义串口/CAN 协议**或**外设扩展（自动回充 / 超声波 / 防撞条）**，直接复制下方提示词发给它即可：

```markdown
请先完整阅读本仓库根目录的 `AGENTS.md` 以及 `docs/HARDWARE_C63A.md`、`docs/EXTENDING.md`。
严格遵守 STM32F407VET6 的 6 条硬件铁律（特别是 `HSE_VALUE=8000000U`、DMA 缓冲区必须放 `.dma_buf` 严禁进 CCMRAM、IWDG 擦写保护、以及安全内核不可绕过原则）。

请基于现有的 `core/` 与 `owt_motor_ops_t` 接口，帮我完成以下定制适配：
1. 电机驱动器适配：<填写你的驱动器型号与通信方式，例如：ODrive CAN / VESC CAN / RS485 Modbus / 双 ZLAC 四驱，给出关键帧格式或寄存器表>
2. 通信协议定制：<填写是否保留默认 V1 24B 帧，或新增/修改的串口/CAN 命令字符与帧格式>
3. 硬件/参数差异：<填写轮径、轮距、急停常开/常闭极性、电池串数与化学体系>

实施要求：
- 所有纯逻辑（协议编解码、状态机、运动学）必须放在 `core/` 并补充宿主机 CTest 单元测试；
- 修改完成后必须跑通 `ctest --preset host-tests --output-on-failure` 且 `cmake --build --preset stm32-release` 零警告通过，并验证 `.map` 中无 DMA 缓冲区落入 CCMRAM。
```

---

## 延伸文档
- **[AGENTS.md](AGENTS.md)** — AI Coding Agent 架构手册与硅片红线
- **[docs/EXTENDING.md](docs/EXTENDING.md)** — 自动回充直控、6 路超声波 (`TIM2/TIM3`)、自定义电机驱动与安全 IO 扩展指南
- **[docs/HARDWARE_C63A.md](docs/HARDWARE_C63A.md)** — C63A HW_1_1 全量引脚、11 路零冲突 DMA 表、Flash 分区与 ZLAC8015D 字典参考

## License
本项目业务代码采用 **MIT License** 开源；`third_party/st/` 下的 STMicroelectronics CMSIS / HAL / USB Host 组件沿用其原始 BSD-3-Clause 许可。
