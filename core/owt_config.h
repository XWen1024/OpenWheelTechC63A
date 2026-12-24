#ifndef OWT_CONFIG_H
#define OWT_CONFIG_H

#include <stdint.h>
#include <stdbool.h>

/* Firmware Metadata */
#ifndef OWT_FW_VERSION_STR
#define OWT_FW_VERSION_STR "1.0.0"
#endif

#ifndef OWT_GIT_SHA_STR
#define OWT_GIT_SHA_STR "dev"
#endif

#define OWT_FW_MAGIC_BOOTLOADER 0xB00710ADUL
#define OWT_PARAM_MAGIC         0x4F575450UL /* "OWTP" */
#define OWT_PARAM_SCHEMA_VER    1U

/* Compile-time feature toggles (all cleanly modular) */
#ifndef OWT_ENABLE_USB_GAMEPAD
#define OWT_ENABLE_USB_GAMEPAD  1
#endif

#ifndef OWT_ENABLE_RGB_STRIP
#define OWT_ENABLE_RGB_STRIP    1
#endif

#ifndef OWT_ENABLE_CAN1_EXT
#define OWT_ENABLE_CAN1_EXT     1
#endif

#ifndef OWT_ENABLE_BT_READONLY
#define OWT_ENABLE_BT_READONLY  0
#endif

/* Physical Defaults for C63A HW_1_1 + 1x ZLAC8015D + 2x ZLLG65ASM250-YS (6.5") */
#define OWT_DEFAULT_WHEEL_DIAMETER_M   0.170f   /* 170 mm OD */
#define OWT_DEFAULT_WHEEL_TRACK_M      0.4408f  /* 440.8 mm tire-center track */
#define OWT_DEFAULT_ENCODER_CPR        4096U    /* 1024-line x4 quadrature */
#define OWT_DEFAULT_MOTOR_POLES        15U
#define OWT_DEFAULT_MOTOR_ENCODER_LPR  1024U
#define OWT_DEFAULT_MAX_RPM            560U     /* ZLLG65ASM250-YS peak */
#define OWT_DEFAULT_RATED_CUR_DA       100U     /* 10.0 A (0.1A units) */
#define OWT_DEFAULT_MAX_CUR_DA         300U     /* 30.0 A (0.1A units) */

/* Safety & Control Limits */
#define OWT_DEFAULT_MAX_VX_MPS         2.00f    /* ~225 RPM (<45% rated 500 RPM) — crisp safe Turbo ceiling */
#define OWT_DEFAULT_MAX_WZ_RADPS       2.80f
#define OWT_DEFAULT_ACCEL_VX_MPS2      1.25f
#define OWT_DEFAULT_DECEL_VX_MPS2      2.80f
#define OWT_DEFAULT_ACCEL_WZ_RADPS2    3.20f
#define OWT_DEFAULT_HOST_TIMEOUT_MS    250U
#define OWT_DEFAULT_ESTOP_ACTIVE_LVL   1U       /* NC mushroom button to GND: PE0=0 enabled, PE0=1 E-stop */
#define OWT_DEFAULT_ESTOP_DEBOUNCE_MS  5U

/* Battery Chemistry: Default 8S LiFePO4 (24V 20-30Ah pack, nominal 25.6V, plateau 25.6-26.6V) */
typedef enum {
    OWT_BATT_LIFEPO4_8S = 0,
    OWT_BATT_LIION_7S   = 1,
    OWT_BATT_LIPO_6S    = 2
} owt_battery_chem_t;

#define OWT_DEFAULT_BATT_CHEM          OWT_BATT_LIFEPO4_8S
#define OWT_DEFAULT_BATT_WARN_MV       24400U   /* 3.05 V/cell (8S LiFePO4) */
#define OWT_DEFAULT_BATT_CUTOFF_MV     22400U   /* 2.80 V/cell (8S LiFePO4) */
#define OWT_DEFAULT_BATT_CAPACITY_MAH  20000U   /* 20 Ah */
#define OWT_DEFAULT_BATT_IR_MOHM       45U      /* Pack + wiring internal resistance estimate */

/* OLED Hero Display Modes */
typedef enum {
    OWT_OLED_HERO_AUTO  = 0, /* Voltage/SoC when idle, Speed m/s when driving, E-STOP/FAULT on fault */
    OWT_OLED_HERO_VOLT  = 1, /* Always giant Voltage */
    OWT_OLED_HERO_SOC   = 2, /* Always giant Battery % */
    OWT_OLED_HERO_SPEED = 3, /* Always giant Speed m/s */
    OWT_OLED_HERO_POWER = 4  /* Always giant Power W */
} owt_oled_hero_mode_t;

/* UART4 Protocol Modes */
typedef enum {
    OWT_PROTO_V1_PURE    = 0, /* Pure 24B 0x7B..0x7D only (zero bad frames on LINKv2 Phase 1) */
    OWT_PROTO_V1_PLUS_V2 = 1, /* 24B V1 + 0xA5 0x5A V2 extended telemetry */
    OWT_PROTO_V2_ONLY    = 2  /* Native V2 binary only */
} owt_proto_mode_t;

/* Control loop timing */
#define OWT_CONTROL_HZ         100U
#define OWT_CONTROL_DT_S       0.01f
#define OWT_IMU_HZ             200U
#define OWT_IMU_DT_S           0.005f

#endif /* OWT_CONFIG_H */
