#ifndef OWT_SAFETY_KERNEL_H
#define OWT_SAFETY_KERNEL_H

#include <stdint.h>
#include <stdbool.h>
#include "param_store.h"

typedef enum {
    OWT_STATE_BOOT_SELFTEST = 0,
    OWT_STATE_WAIT_DRIVE    = 1,
    OWT_STATE_SAFE_DISARMED = 2,
    OWT_STATE_ACTIVE_ROS    = 3,
    OWT_STATE_ACTIVE_GAMEPAD= 4,
    OWT_STATE_ACTIVE_BENCH  = 5,
    OWT_STATE_FAULT_LATCHED = 6
} owt_safety_state_t;

/* Bitmask of active / latched safety fault reasons */
#define OWT_FAULT_NONE              0x00000000UL
#define OWT_FAULT_ESTOP             (1UL << 0)
#define OWT_FAULT_DRIVE_OFFLINE     (1UL << 1)
#define OWT_FAULT_DRIVE_ERROR       (1UL << 2)
#define OWT_FAULT_BATT_CUTOFF       (1UL << 3)
#define OWT_FAULT_IMU_TILT          (1UL << 4)
#define OWT_FAULT_IMU_IMPACT        (1UL << 5)
#define OWT_FAULT_MOTOR_STALL       (1UL << 6)
#define OWT_FAULT_OVERCURRENT       (1UL << 7)
#define OWT_FAULT_SLIP_YAW          (1UL << 8)
#define OWT_FAULT_HW_MISMATCH       (1UL << 9)
#define OWT_FAULT_EXT_SAFETY_IO     (1UL << 10)
#define OWT_FAULT_CAN_BUSOFF        (1UL << 11)

/* Non-latching operational warning flags */
#define OWT_WARN_HOST_TIMEOUT       (1UL << 0)
#define OWT_WARN_BATT_LOW           (1UL << 1)
#define OWT_WARN_SLIP_YAW           (1UL << 2)
#define OWT_WARN_IMU_OFFLINE        (1UL << 3)
#define OWT_WARN_ZERO_LOCK          (1UL << 4)
#define OWT_WARN_ZLAC_SDO_FALLBACK  (1UL << 5)

#define OWT_BLACKBOX_CAP 32U

typedef struct {
    uint32_t ts_ms;
    uint32_t fault_mask;
    uint8_t  state_before;
    uint8_t  state_after;
    uint16_t aux_code; /* e.g., ZLAC 0x603F or voltage mV */
} owt_blackbox_event_t;

typedef struct {
    uint32_t now_ms;

    /* Physical & drive inputs */
    bool     hw_mismatch;
    bool     estop_raw_active;     /* Debounced physical E-stop active */
    bool     ext_safety_trip;      /* Optional PD12-15 bumper/cliff */
    bool     drive_online;
    bool     drive_ready;          /* Initialized & able to accept commands */
    bool     drive_fault;          /* ZLAC 0x6041 bit3 or 0x603F != 0 */
    uint16_t drive_err_code;
    bool     can_busoff;
    bool     batt_low_warn;
    bool     batt_low_cutoff;

    /* IMU & physical motion guards */
    bool     imu_ok;
    float    imu_tilt_deg;
    float    imu_accel_g;
    float    imu_gyro_z_rads;
    float    odom_wz_rads;
    int16_t  cmd_rpm_l;
    int16_t  cmd_rpm_r;
    int32_t  act_01rpm_l;
    int32_t  act_01rpm_r;
    float    phase_cur_l_a;
    float    phase_cur_r_a;

    /* Control sources */
    bool     ros_cmd_fresh;
    bool     ros_cmd_is_zero;
    float    ros_vx;
    float    ros_wz;

    bool     gamepad_connected;
    bool     gamepad_drive_active; /* Deadman held (or direct stick if deadman_req=0) */
    float    gamepad_vx;
    float    gamepad_wz;

    bool     bench_unlocked;
    bool     bench_active;
    float    bench_vx;
    float    bench_wz;
} owt_safety_in_t;

typedef struct {
    owt_safety_state_t state;
    uint32_t active_faults;
    uint32_t latched_faults;
    uint32_t warnings;
    bool     allow_motor_enable;   /* Drive 0x6040=0x0F allowed */
    bool     immediate_stop;       /* Bypass ramp, force 0 RPM now */
    uint8_t  v1_flag_stop;         /* 1 = enabled/clear, 0 = E-stop/fault/wait (LINKv2 contract!) */
    float    target_vx;
    float    target_wz;
} owt_safety_out_t;

typedef struct {
    owt_safety_state_t state;
    uint32_t latched_faults;
    uint32_t active_faults;
    uint32_t warnings;

    bool     boot_done;
    bool     zero_lock_cleared;    /* Prevents jump on boot if non-zero frames already streaming */
    uint32_t estop_trip_count;
    bool     prev_estop_active;

    uint32_t stall_hold_ms;
    uint32_t overcur_hold_ms;
    uint32_t slip_hold_ms;
    uint32_t last_tick_ms;

    owt_blackbox_event_t bb[OWT_BLACKBOX_CAP];
    uint32_t bb_head;
    uint32_t bb_count;
} owt_safety_kernel_t;

void owt_safety_init(owt_safety_kernel_t *sk);
void owt_safety_finish_boot(owt_safety_kernel_t *sk);
owt_safety_out_t owt_safety_step(owt_safety_kernel_t *sk, const owt_params_t *p, const owt_safety_in_t *in);
bool owt_safety_clear_faults(owt_safety_kernel_t *sk, uint32_t now_ms);
const char *owt_safety_state_name(owt_safety_state_t st);
void owt_safety_primary_fault_label(uint32_t mask, char *out, size_t out_sz);

#endif /* OWT_SAFETY_KERNEL_H */
