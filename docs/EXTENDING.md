# 功能扩展指南（EXTENDING.md）

本固件默认裁剪了原厂冗余且易引发串口/定时器冲突的旧版自动回充与超声波代码，但在 **引脚、定时器、DMA 流、安全内核接口与驱动抽象层** 上已为其预留了 **100% 零冲突** 的扩展路径。

---

## 1. 如何扩展自动回充（红外对准 + 充电直控）

### 1.1 硬件接口选择（零冲突预留）
C63A HW_1_1 上已有三路完全空闲的物理通道可用于对接自动回充座：
- **CAN1 扩展总线**（`PD0` RX / `PD1` TX，已在 `bsp_can.c` 中初始化并开放 `bsp_can1_send()` / `bsp_can1_pop_rx()`，适合接智能回充座或红外信标 CAN 模块）；
- **USART3 RS485**（`PB10` TX / `PB11` RX，硬件自动换向无 DE 脚，预留 `DMA1_Stream1/Stream3 Ch4`）；
- **外扩数字 IO `PD12..PD15`**（已在 `bsp_gpio_io.c` 初始化为上拉输入，通过 `bsp_read_ext_safety_io_mask()` 直接读取 4 路低有效触点，例如回充触点到位检测、4 路红外接收器状态）。

### 1.2 软件接入步骤
1. **新建纯逻辑模块** `core/docking_ctrl.h/.c`：
   - 定义回充状态机：`DOCK_IDLE` → `DOCK_SEARCH_IR` → `DOCK_ALIGN` → `DOCK_APPROACH` → `DOCK_CHARGING` → `DOCK_UNDOCK`。
   - 对接速度计算输出 `(dock_vx, dock_wz)`，且限制最大对接速度（建议 `<= 0.12 m/s`）。
2. **安全内核联动（极其重要）**：
   - 切勿绕过 `owt_safety_step()` 直接给电机发 RPM！
   - 在 `owt_safety_in_t` 中加入 `bool charging_contact_active`：一旦检测到充电电流上升或充电触点吸合（`DOCK_CHARGING`），安全内核可自动进入驻车锁止状态，除非上位机/CLI 显式下发 `undock` 脱桩命令，防止充电时误发 `/cmd_vel` 拉断充电线。
   - 如需兼容原厂 ROS2 上行回充状态帧，不要在 `OWT_PROTO_V1_PURE` 模式下向 `UART4` 混发 8B `0x7C..0x7F` 杂帧；请改为新增 V2 消息 ID（如 `0x15` `OWT_V2_MSG_DOCK_STATE`）和下行命令（如 `0x24` `OWT_V2_CMD_DOCK_CTRL`）。
3. **CLI 调试命令**：在 `app/app_cli_console.c` 注册 `dock [status|start|stop|undock]` 即可用 `owt_cli.py` 现场单步调试。

---

## 2. 如何扩展 6 路超声波传感器（零定时器冲突）

原厂 C63A 板载 6 路超声波接口使用的是 **`TIM2` 与 `TIM3`**。新固件刻意避开了这两个定时器（`1 µs` 系统微秒时基改用 **`TIM5`**，RGB PWM 使用 **`TIM9`/`TIM11`**），因此恢复超声波 **0 冲突**！

### 2.1 C63A HW_1_1 超声波物理引脚表
| 通道 | Trig (Output PP) | Echo (Input Capture) | 定时器通道 |
|---|---|---|---|
| A | `PE8` | `PB1` | `TIM3_CH4` (`AF2_TIM3`) |
| B | `PE7` | `PB0` | `TIM3_CH3` (`AF2_TIM3`) |
| C | `PC4` | `PA6` | `TIM3_CH1` (`AF2_TIM3`) |
| D | `PA4` | `PA0` | `TIM2_CH1` (`AF1_TIM2`) |
| E | `PA5` | `PA1` | `TIM2_CH2` (`AF1_TIM2`) |
| F | `PC5` | `PA7` | `TIM3_CH2` (`AF2_TIM3`) |

### 2.2 推荐非阻塞实现架构（杜绝原厂阻塞延时）
1. 在 `bsp/bsp_ultrasonic.h/.c` 中将 `TIM2`、`TIM3` 配置为 `PSC = 83`（`84 MHz / 84 = 1 MHz`，精确 `1 µs/tick`），`ARR = 0xFFFF`，双边沿输入捕获中断（优先级设为 `OWT_PRIO_DMA_AUX = 4`）。
2. 在 `main.c` 的 100 Hz 循环中**轮流分时触发**（每次仅触发 1 路，每路间隔 `20 ms`，彻底避免相邻探头声波串扰！）：
   - 发 `10 µs` Trig 高电平脉冲（利用 `bsp_delay_us(10)`，仅占 10 µs），并在回调中记录上升沿与下降沿差值 `dt_us`；
   - 距离换算：`dist_mm = (dt_us * 1715UL) / 10000UL`（声速 `343 m/s`），超量程（`> 30000 µs`）标记为无效。
3. **接入安全与上报**：
   - 在 `core/safety_kernel.c` 中加入可选的硬件近场防撞门限（例如前向距离 `< 150 mm` 时将正向 `target_vx` 钳位为 `0`，但允许后退脱困）；
   - 通过 V2 协议新增 `OWT_V2_MSG_ULTRASONIC (0x16)` 上报 6 路 `uint16_t dist_mm`（绝不向纯 V1 流里插发 19B `0xFA` 杂帧！）。

---

## 3. 如何适配其他电机控制器（ODrive / VESC / Modbus-RTU / 四驱）

所有电机控制器统一实现 `core/motor_driver.h` 中的 `owt_motor_ops_t` 接口：

| 目标控制器 | 推荐物理总线 | 实现要点 |
|---|---|---|
| **ODrive (CANSimple)** | `CAN2` (`PB12/PB13`, 500 kbps) | 实现 `0x00D` Set Input Vel、`0x009` Get Encoder Estimates、`0x017` Get Bus Voltage/Current；`emergency_stop` 发 `0x002` E-Stop 帧 |
| **VESC (CAN)** | `CAN2` (扩展帧 29-bit) | 在 `bsp_can.c` 增加 `IDE = CAN_ID_EXT` 发送/接收支持；下发 `CAN_PACKET_SET_RPM (3)`，解析 `STATUS_1 (9)` / `STATUS_4 (16)` |
| **双 ZLAC8015D 四驱** | `CAN2` (Node 1 前轴 + Node 2 后轴) | 在驱动上下文中实例化两个 `owt_zlac_t`（`node_id=1` 和 `2`），在 `on_can_rx` 中按 COB-ID 分发，四轮运动学在 `core/kinematics.c` 扩展 |
| **RS485 Modbus 伺服** | `USART3` (`PB10/PB11`, `DMA1_S1/S3`) | 复用 `core/crc.c` 增加 Modbus CRC16，状态机轮询写转速寄存器与读反馈寄存器 |

详细步骤与安全红线参见 [AGENTS.md](../AGENTS.md#3-recipe-adapt-a-different-motor-controller-odrive--vesc--modbus--dual-zlac)。

---

## 4. 如何启用外扩安全数字输入（碰撞条 / 悬崖传感器 `PD12..PD15`）

`bsp_gpio_io.c` 已默认将原厂航模通道 `PD12..PD15` 初始化为内部上拉输入，并提供 `bsp_read_ext_safety_io_mask()`（低电平导通即置位对应 bit0..bit3）。
只需在 `app/main.c` 的 `task_100hz_control()` 中将：
```c
sin.ext_safety_trip = false;
```
改为：
```c
sin.ext_safety_trip = (bsp_read_ext_safety_io_mask() != 0U);
```
即可在任意碰撞条/防跌落开关触发时，于 10 ms 内锁存 `OWT_FAULT_EXT_SAFETY_IO` 并立即停转、亮红灯、记录进 32 条安全黑匣子！
