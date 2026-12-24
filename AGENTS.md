# AGENTS.md — AI Coding Agent Engineering Guide for OpenWheelTechC63A

> **Read this file FIRST before editing any code in this repository.**
> It encodes the exact software boundaries, STM32F407VET6 silicon invariants, verification gates, and step-by-step recipes for adapting **OpenWheelTechC63A** to custom motor controllers, serial/CAN protocols, and sensor extensions.

---

## 1. Architecture & Strict Layering

```text
core/       Pure C11, ZERO STM32 HAL / CMSIS includes. MUST build & pass on host (x86/ARM64)!
            ├── safety_kernel.*   7-state safety supervisor, fault latching, 32-event blackbox
            ├── motor_driver.h    Pluggable motor controller vtable (`owt_motor_ops_t`)
            ├── zlac_canopen.*    Non-blocking CiA-402 CANopen state machine (RPDO0 + SDO fallback)
            ├── kinematics.*      Differential IK/FK, accel/decel ramp, curvature limiting, 64-bit odom
            ├── proto_v1_c63a.*   Legacy-compatible 11B RX / 24B TX 0x7B..0x7D zero-noise codec
            ├── proto_v2_link.*   Opt-in 0xA5 0x5A + CRC16-CCITT binary protocol
            ├── ahrs_mahony.*     200 Hz Mahony quaternion AHRS + tilt/impact detector
            ├── battery_soc.*     8S LiFePO4 / 7S Li-ion / 6S LiPo OCV + IR comp + Wh/mAh meter
            ├── gamepad_parser.*  Universal Xbox (XInput / X360 / GIP) + Generic HID parser
            ├── param_store.*     A/B Ping-Pong append-only Flash store + IEEE CRC32 + KV reflection
            └── cli_engine.*      Reusable zero-allocation CLI tokenizer & dispatcher

bsp/        STM32F407VET6 silicon-level Board Support Package (clock, IWDG/crash, GPIO, DMA UART, CAN, I2C1, ADC, OLED SPI, Flash A/B)
drivers/    Hardware device drivers (ICM20948, SSD1306 + 24px big digits, solid-state RGB/buzzer, ZLAC8015D adapter)
usb_host/   Zero-heap static-pool ST USB Host OTG_FS stack (Class 0xFF Xbox Universal + Class 0x03 Generic HID)
app/        Time-triggered superloop (`main.c`), 5-page Cockpit OLED UI (`app_oled_ui.c`), DMA CLI (`app_cli_console.c`)
tests/      Host CTest unit tests (8 suites) — run in <0.2s without hardware
tools/      Cross-platform Python USART1 ISP flasher (`owt_flash.py`) & CLI client (`owt_cli.py`)
```

**Golden Rule**: Never put protocol parsing, motor state machines, kinematics, or safety rules inside `bsp/` or `app/main.c`. Put all pure logic in `core/` and write a host unit test in `tests/`.

---

## 2. Six Non-Negotiable STM32F407VET6 Silicon Invariants

Violating any of these will brick real-time timing, corrupt DMA, or break safety:

1. **8 MHz External Crystal (`HSE_VALUE=8000000U`)**:
   - `bsp/system_stm32f4xx.c` defaults to 25 MHz if `HSE_VALUE` is omitted. Always keep `-DHSE_VALUE=8000000U` in `CMakeLists.txt`.
   - Clocks: `SYSCLK = 168 MHz`, `PCLK1 = 42 MHz`, `PCLK2 = 84 MHz`, `USB = 48.000 MHz`. Do NOT overclock silicon past 168 MHz.
2. **CCMRAM DMA Prohibition (`0x10000000`)**:
   - STM32F407 DMA1/DMA2 **cannot** access CCMRAM!
   - Every DMA buffer (UART TX/RX, ADC, future I2C/SPI DMA) MUST be static/global and annotated with `OWT_DMA_BUF` (places into `.dma_buf` in SRAM1 `0x2000xxxx`). NEVER pass stack buffers to `HAL_UART_Transmit_DMA()`.
3. **Zero-Conflict 11-Stream RM0090 DMA Allocation**:
   - Currently active: `DMA1_S2/Ch4` (`UART4_RX`), `DMA1_S4/Ch4` (`UART4_TX`), `DMA2_S5/Ch4` (`USART1_RX`), `DMA2_S7/Ch4` (`USART1_TX`), `DMA2_S0/Ch0` (`ADC1`).
   - Reserved & conflict-free for extensions: `DMA1_S0/Ch1` (`I2C1_RX`), `DMA1_S7/Ch1` (`I2C1_TX`), `DMA1_S1/S3 Ch4` (`USART3 RS485`), `DMA1_S5/S6 Ch4` (`USART2 BT`). Do NOT move streams onto occupied channels!
4. **bxCAN2 Master-Slave & Offline Mailbox Trap**:
   - `CAN1` clock MUST be enabled BEFORE `CAN2`, and CAN2 filters (bank `>= 14`) MUST be programmed through `CAN1` (`SlaveStartFilterBank = 14`).
   - With `AutoRetransmission = ENABLE`, unacknowledged TX frames when drive 26V is OFF fill all 3 mailboxes in Error Passive. Keep `bsp_can2_housekeep()` aborting stuck TX mailboxes after `50 ms`.
5. **Single-Bank Flash Erase & IWDG 47 kHz Margin**:
   - Erasing 128 KB Sector 6/7 stalls Flash instruction fetch for up to `2.0 s`, and LSI can run up to `47 kHz` (DS8626).
   - NEVER erase Flash while wheels are spinning! `bsp_flash_ab.c` raises IWDG to `4500 ms` (polling `PVU/RVU == 0`) before erasing and restores `1000 ms` afterward.
6. **Backup-Domain OLED Pins & Zero Dynamic Heap**:
   - `PC13 / PC14 / PC15` (OLED RES/SDA/SCL) MUST remain `GPIO_SPEED_FREQ_LOW` (≤2 MHz, ≤3 mA).
   - Keep runtime heap allocation at **zero** (USB Host uses `owt_usbh_static_alloc()`). No pulsing/breathing LED or OLED animations; use solid semantic state indicators.

---

## 3. Recipe: Adapt a Different Motor Controller (ODrive / VESC / Modbus / Dual-ZLAC)

The safety kernel, kinematics, ROS2 bridge, Xbox gamepad, OLED cockpit, and CLI are 100% decoupled from ZLAC8015D via `core/motor_driver.h`:

```c
typedef struct owt_motor_ops {
    const char *name;
    void (*init)(void *ctx, const owt_params_t *params);
    void (*tick)(void *ctx, const owt_params_t *params, uint32_t now_ms,
                 bool allow_enable, int16_t target_l_rpm, int16_t target_r_rpm);
    void (*emergency_stop)(void *ctx);
    void (*request_clear_fault)(void *ctx);
    void (*request_reinit)(void *ctx);
    void (*get_telemetry)(const void *ctx, owt_motor_telemetry_t *out);
} owt_motor_ops_t;
```

**Steps to add a new motor driver (e.g. `odrive_can` or `vesc_can` or `modbus_servo`)**:
1. Put pure frame encoding/decoding & state machine in `core/<driver>_proto.h/.c` (no HAL includes) and add `tests/test_<driver>.c`.
2. Implement the thin hardware binding in `drivers/<driver>_drv.h/.c` using `bsp_can2_send()`/`bsp_can2_pop_rx()` (or `USART3` RS485 for Modbus) and export `const owt_motor_ops_t *<driver>_get_ops(void);`.
3. Add the new `.c` files to `OWT_CORE_SOURCES` and `OWT_DRIVER_SOURCES` in `CMakeLists.txt`.
4. Swap `g_app.motor_ops = <driver>_get_ops();` in `app/main.c` (or make it selectable via `owt_params_t`).
5. **Safety Contract**:
   - When `allow_enable == false`, your driver MUST immediately command `0 RPM` and disable the drive power stage.
   - `emergency_stop()` is called immediately on `EXTI0` active edge — send your controller's fastest stop/disable frame directly.
   - Populate `owt_motor_telemetry_t` (`online`, `ready`, `enabled`, `fault_active`, `act_vel_{l,r}_01rpm`, `enc_pos_{l,r}`, `phase_cur_{l,r}_a`, `bus_voltage_mv`) so OLED, ROS2 V1/V2, battery Watt/Wh meter, and safety guards all work automatically!

---

## 4. Recipe: Customize Host Control Protocol / Serial Characters

- **Adding custom commands to `USART1` CLI (`app/app_cli_console.c`)**:
  - Implement `static int cmd_foo(int argc, char **argv, owt_cli_write_fn w, void *wc, void *uc)` and add one row to `g_cli_cmds[]`.
  - Keep CLI commands non-blocking (or bounded `< 100 ms` with `bsp_watchdog_feed()`).
- **Adding custom parameters persisted in A/B Flash (`core/param_store.h/.c`)**:
  - Append new fields to `owt_params_t`, set safe defaults in `owt_params_set_defaults()`, add bounds checks in `owt_params_validate()`, and register key/value reflection in `owt_param_set_by_name()` / `owt_param_format_by_name()`.
  - Bump `OWT_PARAM_SCHEMA_VER` in `core/owt_config.h` if existing struct layout changes incompatibly.
- **Customizing `UART4` Host Binary/ASCII Protocol**:
  - Default `OWT_PROTO_V1_PURE` guarantees byte-exact compatibility with 24B `0x7B..0x7D` ROS2 drivers (`flag_stop: 1 = enabled/clear, 0 = E-stop/fault`).
  - To add new binary messages without breaking V1, register a new `msg_id` in `core/proto_v2_link.h` and handle it in `process_uart4_rx()` / `send_uart4_telemetry()` in `app/main.c`.
  - **NEVER** bypass `owt_safety_step()`! Every velocity command source MUST feed into `owt_safety_in_t` so hardware E-stop, drive faults, battery cutoff, tilt guard, and host timeout always win.

---

## 5. Mandatory Verification Checklist Before Finishing Any Edit

Every modification MUST pass ALL four checks:

```bash
# 1. Pure C11 host unit tests (strict -Wall -Wextra -Werror -Wshadow -Wconversion)
cmake --preset host-tests
cmake --build --preset host-tests
ctest --preset host-tests --output-on-failure

# 2. ARM Cortex-M4F cross-compile (zero warnings, zero errors)
cmake --preset stm32-release
cmake --build --preset stm32-release
```

3. **Memory Map Check** (`build/stm32-release/openwheeltech_c63a.map`):
   - Confirm `.dma_buf` address starts with `0x2000xxxx` (SRAM1/2), NEVER `0x1000xxxx` (CCMRAM).
   - Confirm `FLASH < 256 KB` (leaves Sector 6 & Sector 7 untouched for A/B params).
4. **Hardware Bench Safety** (when testing on a real robot):
   - Always lift drive wheels off the ground before `bench unlock` or motor spin tests.
   - Verify `estop info` (`PE0` flips and `V1_Flag_Stop` goes `1 -> 0`) before enabling motion.
