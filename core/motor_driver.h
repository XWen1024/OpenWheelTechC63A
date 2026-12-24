#ifndef OWT_MOTOR_DRIVER_H
#define OWT_MOTOR_DRIVER_H

#include <stdint.h>
#include <stdbool.h>
#include "param_store.h"

/* Pluggable Motor Controller Abstraction (HAL-free)
 * Implement this interface to adapt OpenWheelTechC63A to any motor controller:
 *   - Default: ZLTECH ZLAC8015D over CANopen (drivers/zlac8015d_drv.c + core/zlac_canopen.c)
 *   - Future / Agent-extended: ODrive CAN, VESC CAN, Modbus-RTU RS485, 4WD dual-ZLAC, Step/Dir
 */
typedef struct {
    bool     online;
    bool     ready;             /* Initialized & configured */
    bool     enabled;           /* Power stage energized */
    bool     fault_active;      /* Drive-reported fault */
    bool     warning_active;
    uint16_t fw_version;
    uint32_t statusword_raw;
    uint32_t error_code_raw;
    int32_t  act_vel_l_01rpm;   /* 0.1 RPM signed */
    int32_t  act_vel_r_01rpm;   /* 0.1 RPM signed */
    bool     enc_pos_valid;
    int32_t  enc_pos_l;         /* 32-bit raw encoder ticks */
    int32_t  enc_pos_r;
    bool     cur_valid;
    float    phase_cur_l_a;     /* Amps */
    float    phase_cur_r_a;
    uint16_t bus_voltage_mv;    /* mV */
    bool     temp_valid;
    int16_t  driver_temp_01c;   /* 0.1 degC */
    bool     rpdo_active;       /* true = RPDO fast path, false = async SDO fallback */
    bool     wd_active;         /* true = drive-side heartbeat consumer 0x1016 active */
    uint32_t tx_count;
    uint32_t rx_count;
    uint32_t sdo_abort_count;
} owt_motor_telemetry_t;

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

#endif /* OWT_MOTOR_DRIVER_H */
