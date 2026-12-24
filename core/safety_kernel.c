#include "safety_kernel.h"
#include <string.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

void owt_safety_init(owt_safety_kernel_t *sk) {
    memset(sk, 0, sizeof(*sk));
    sk->state = OWT_STATE_BOOT_SELFTEST;
}

void owt_safety_finish_boot(owt_safety_kernel_t *sk) {
    if (!sk) return;
    sk->boot_done = true;
    if (sk->state == OWT_STATE_BOOT_SELFTEST) {
        sk->state = OWT_STATE_WAIT_DRIVE;
    }
}

static void record_bb(owt_safety_kernel_t *sk, uint32_t ts_ms, uint32_t fmask,
                      owt_safety_state_t before, owt_safety_state_t after, uint16_t aux) {
    owt_blackbox_event_t *e = &sk->bb[sk->bb_head % OWT_BLACKBOX_CAP];
    e->ts_ms        = ts_ms;
    e->fault_mask   = fmask;
    e->state_before = (uint8_t)before;
    e->state_after  = (uint8_t)after;
    e->aux_code     = aux;
    sk->bb_head++;
    if (sk->bb_count < OWT_BLACKBOX_CAP) sk->bb_count++;
}

owt_safety_out_t owt_safety_step(owt_safety_kernel_t *sk, const owt_params_t *p, const owt_safety_in_t *in) {
    owt_safety_out_t out = {0};
    if (!sk || !p || !in) return out;

    uint32_t dt_ms = (sk->last_tick_ms == 0U || in->now_ms < sk->last_tick_ms)
                     ? 10U : (in->now_ms - sk->last_tick_ms);
    if (dt_ms > 500U) dt_ms = 500U;
    sk->last_tick_ms = in->now_ms;

    owt_safety_state_t prev_state = sk->state;
    uint32_t active = OWT_FAULT_NONE;
    uint32_t warn   = 0UL;

    /* 1. Hardware & Critical Faults */
    if (in->hw_mismatch)      active |= OWT_FAULT_HW_MISMATCH;
    if (in->estop_raw_active) active |= OWT_FAULT_ESTOP;
    if (in->ext_safety_trip)  active |= OWT_FAULT_EXT_SAFETY_IO;
    if (in->drive_fault)      active |= OWT_FAULT_DRIVE_ERROR;
    if (in->batt_low_cutoff)  active |= OWT_FAULT_BATT_CUTOFF;
    if (in->can_busoff)       active |= OWT_FAULT_CAN_BUSOFF;

    if (in->estop_raw_active && !sk->prev_estop_active) {
        sk->estop_trip_count++;
    }
    sk->prev_estop_active = in->estop_raw_active;

    /* 2. IMU Tilt & Sudden Impact Guard */
    if (!in->imu_ok) {
        warn |= OWT_WARN_IMU_OFFLINE;
    } else {
        if (p->tilt_guard_enable && in->imu_tilt_deg > p->tilt_limit_deg) {
            active |= OWT_FAULT_IMU_TILT;
        }
        if (in->imu_accel_g > p->impact_g_limit) {
            active |= OWT_FAULT_IMU_IMPACT;
        }
    }

    /* 3. Channel 1: Stall / Overcurrent Guard (always active when driving) */
    float peak_cur = fmaxf(fabsf(in->phase_cur_l_a), fabsf(in->phase_cur_r_a));
    float max_cur_a = (float)p->max_cur_da * 0.1f;
    if (peak_cur > (max_cur_a * 0.92f)) {
        sk->overcur_hold_ms += dt_ms;
        if (sk->overcur_hold_ms >= 500U) {
            active |= OWT_FAULT_OVERCURRENT;
        }
    } else {
        sk->overcur_hold_ms = 0U;
    }

    bool cmd_high = (abs((int)in->cmd_rpm_l) >= 25 || abs((int)in->cmd_rpm_r) >= 25);
    bool act_zero = (abs((int)in->act_01rpm_l) < 15 && abs((int)in->act_01rpm_r) < 15);
    if (in->drive_ready && cmd_high && act_zero && peak_cur > ((float)p->rated_cur_da * 0.08f)) {
        sk->stall_hold_ms += dt_ms;
        if (sk->stall_hold_ms >= 1500U) {
            active |= OWT_FAULT_MOTOR_STALL;
        }
    } else {
        sk->stall_hold_ms = 0U;
    }

    /* 4. Channel 2: Yaw-Slip Guard (auto-inhibited in BENCH; warn-only by default in ROS/GAMEPAD) */
    bool in_bench = (sk->state == OWT_STATE_ACTIVE_BENCH) || in->bench_active;
    if (!in_bench && in->imu_ok && in->drive_ready &&
        (sk->state == OWT_STATE_ACTIVE_ROS || sk->state == OWT_STATE_ACTIVE_GAMEPAD)) {
        float wz_err = fabsf(in->odom_wz_rads - in->imu_gyro_z_rads);
        if (fabsf(in->odom_wz_rads) > 0.35f && wz_err > 0.60f) {
            sk->slip_hold_ms += dt_ms;
            if (sk->slip_hold_ms >= 600U) {
                warn |= OWT_WARN_SLIP_YAW;
                if (p->slip_fault_latch) {
                    active |= OWT_FAULT_SLIP_YAW;
                }
            }
        } else {
            sk->slip_hold_ms = 0U;
        }
    } else {
        sk->slip_hold_ms = 0U;
    }

    if (in->batt_low_warn) warn |= OWT_WARN_BATT_LOW;
    if (!in->ros_cmd_fresh && !in->gamepad_drive_active && !in->bench_active) {
        warn |= OWT_WARN_HOST_TIMEOUT;
    }

    /* Drive offline while previously active -> fault latch; during boot/standby -> WAIT_DRIVE */
    if (!in->drive_online || !in->drive_ready) {
        if (sk->state == OWT_STATE_ACTIVE_ROS ||
            sk->state == OWT_STATE_ACTIVE_GAMEPAD ||
            sk->state == OWT_STATE_ACTIVE_BENCH) {
            active |= OWT_FAULT_DRIVE_OFFLINE;
        }
    }

    sk->active_faults = active;

    /* 5. State Machine Transitions */
    if (active != OWT_FAULT_NONE) {
        uint32_t new_bits = active & ~sk->latched_faults;
        sk->latched_faults |= active;
        sk->state = OWT_STATE_FAULT_LATCHED;
        sk->zero_lock_cleared = false;
        if (prev_state != OWT_STATE_FAULT_LATCHED || new_bits != 0UL) {
            record_bb(sk, in->now_ms, active, prev_state, sk->state, in->drive_err_code);
        }
    } else {
        switch (sk->state) {
            case OWT_STATE_BOOT_SELFTEST:
                if (sk->boot_done) {
                    sk->state = OWT_STATE_WAIT_DRIVE;
                }
                break;

            case OWT_STATE_WAIT_DRIVE:
                if (in->drive_online && in->drive_ready) {
                    sk->state = OWT_STATE_SAFE_DISARMED;
                    sk->zero_lock_cleared = false;
                }
                break;

            case OWT_STATE_FAULT_LATCHED:
                /* Auto-recover ONLY if fault was purely E-stop/offline AND caller receives explicit clear,
                 * OR if fault was purely physical E-stop released while zero-speed -> keep latched until
                 * explicit clear OR cleanly transition?
                 * Wait: LINKv2 contract! When physical E-stop is released on C63A, LINKv2 final_safety_gate_node
                 * expects C63A `flag_stop` to return from 0 -> 1 so LINKv2's own `reset_eligible` becomes true!
                 * Therefore: if the ONLY latched fault was OWT_FAULT_ESTOP (or DRIVE_OFFLINE after drive came back),
                 * once active==0 and commands are zero, return to SAFE_DISARMED (zero-locked) so LINKv2 sees
                 * flag_stop=1 while LINKv2's own safety_state_machine stays FAULT_LATCHED until operator clears! */
                if (sk->latched_faults == OWT_FAULT_ESTOP &&
                    !in->bench_active && !in->gamepad_drive_active &&
                    (!in->ros_cmd_fresh || in->ros_cmd_is_zero)) {
                    sk->latched_faults = OWT_FAULT_NONE;
                    sk->state = (in->drive_online && in->drive_ready)
                                ? OWT_STATE_SAFE_DISARMED : OWT_STATE_WAIT_DRIVE;
                    sk->zero_lock_cleared = false;
                } else if (sk->latched_faults == OWT_FAULT_DRIVE_OFFLINE &&
                           in->drive_online && in->drive_ready &&
                           !in->bench_active && !in->gamepad_drive_active &&
                           (!in->ros_cmd_fresh || in->ros_cmd_is_zero)) {
                    sk->latched_faults = OWT_FAULT_NONE;
                    sk->state = OWT_STATE_SAFE_DISARMED;
                    sk->zero_lock_cleared = false;
                }
                break;

            case OWT_STATE_SAFE_DISARMED:
                if (!in->drive_online || !in->drive_ready) {
                    sk->state = OWT_STATE_WAIT_DRIVE;
                    break;
                }
                /* Zero-motion boot lock: require idle or zero command before entering ACTIVE */
                if (!sk->zero_lock_cleared) {
                    if ((!in->ros_cmd_fresh || in->ros_cmd_is_zero) &&
                        !in->gamepad_drive_active && !in->bench_active) {
                        sk->zero_lock_cleared = true;
                    } else {
                        warn |= OWT_WARN_ZERO_LOCK;
                        break;
                    }
                }
                /* Source Arbitration (Mutually Exclusive): BENCH > GAMEPAD > ROS */
                if (in->bench_unlocked && in->bench_active) {
                    sk->state = OWT_STATE_ACTIVE_BENCH;
                } else if (in->gamepad_connected && in->gamepad_drive_active) {
                    sk->state = OWT_STATE_ACTIVE_GAMEPAD;
                } else if (in->ros_cmd_fresh && !in->ros_cmd_is_zero) {
                    sk->state = OWT_STATE_ACTIVE_ROS;
                }
                break;

            case OWT_STATE_ACTIVE_BENCH:
                if (!in->bench_unlocked || !in->bench_active) {
                    sk->state = OWT_STATE_SAFE_DISARMED;
                }
                break;

            case OWT_STATE_ACTIVE_GAMEPAD:
                if (in->bench_unlocked && in->bench_active) {
                    sk->state = OWT_STATE_ACTIVE_BENCH;
                } else if (!in->gamepad_connected || !in->gamepad_drive_active) {
                    sk->state = OWT_STATE_SAFE_DISARMED;
                }
                break;

            case OWT_STATE_ACTIVE_ROS:
                if (in->bench_unlocked && in->bench_active) {
                    sk->state = OWT_STATE_ACTIVE_BENCH;
                } else if (in->gamepad_connected && in->gamepad_drive_active) {
                    sk->state = OWT_STATE_ACTIVE_GAMEPAD;
                } else if (!in->ros_cmd_fresh) {
                    sk->state = OWT_STATE_SAFE_DISARMED;
                }
                break;
        }
    }

    sk->warnings = warn;

    /* 6. Outputs */
    out.state          = sk->state;
    out.active_faults  = sk->active_faults;
    out.latched_faults = sk->latched_faults;
    out.warnings       = sk->warnings;

    bool healthy_enabled = (sk->state == OWT_STATE_SAFE_DISARMED ||
                            sk->state == OWT_STATE_ACTIVE_ROS ||
                            sk->state == OWT_STATE_ACTIVE_GAMEPAD ||
                            sk->state == OWT_STATE_ACTIVE_BENCH);

    out.allow_motor_enable = healthy_enabled && in->drive_online && in->drive_ready;
    out.v1_flag_stop       = healthy_enabled ? 1U : 0U; /* 1=enabled/clear, 0=E-stop/fault/wait */
    out.immediate_stop     = !healthy_enabled;

    switch (sk->state) {
        case OWT_STATE_ACTIVE_BENCH:
            out.target_vx = in->bench_vx;
            out.target_wz = in->bench_wz;
            break;
        case OWT_STATE_ACTIVE_GAMEPAD:
            out.target_vx = in->gamepad_vx;
            out.target_wz = in->gamepad_wz;
            break;
        case OWT_STATE_ACTIVE_ROS:
            out.target_vx = in->ros_vx;
            out.target_wz = in->ros_wz;
            break;
        default:
            out.target_vx = 0.0f;
            out.target_wz = 0.0f;
            break;
    }

    return out;
}

bool owt_safety_clear_faults(owt_safety_kernel_t *sk, uint32_t now_ms) {
    if (!sk) return false;
    if (sk->active_faults != OWT_FAULT_NONE) {
        return false; /* Cannot clear while fault cause is still active */
    }
    owt_safety_state_t prev = sk->state;
    sk->latched_faults = OWT_FAULT_NONE;
    sk->zero_lock_cleared = false;
    sk->stall_hold_ms = 0U;
    sk->overcur_hold_ms = 0U;
    sk->slip_hold_ms = 0U;
    if (sk->state == OWT_STATE_FAULT_LATCHED) {
        sk->state = OWT_STATE_SAFE_DISARMED;
        record_bb(sk, now_ms, OWT_FAULT_NONE, prev, sk->state, 0U);
    }
    return true;
}

const char *owt_safety_state_name(owt_safety_state_t st) {
    switch (st) {
        case OWT_STATE_BOOT_SELFTEST:  return "BOOT";
        case OWT_STATE_WAIT_DRIVE:     return "WAIT_26V";
        case OWT_STATE_SAFE_DISARMED:  return "READY";
        case OWT_STATE_ACTIVE_ROS:     return "ROS";
        case OWT_STATE_ACTIVE_GAMEPAD: return "GAMEPAD";
        case OWT_STATE_ACTIVE_BENCH:   return "BENCH";
        case OWT_STATE_FAULT_LATCHED:  return "FAULT";
        default:                       return "UNKNOWN";
    }
}

void owt_safety_primary_fault_label(uint32_t mask, char *out, size_t out_sz) {
    if (!out || out_sz == 0U) return;
    if (mask & OWT_FAULT_ESTOP)         snprintf(out, out_sz, "E-STOP");
    else if (mask & OWT_FAULT_HW_MISMATCH) snprintf(out, out_sz, "HW VER ERR");
    else if (mask & OWT_FAULT_DRIVE_ERROR) snprintf(out, out_sz, "DRV FAULT");
    else if (mask & OWT_FAULT_DRIVE_OFFLINE) snprintf(out, out_sz, "DRV OFFLINE");
    else if (mask & OWT_FAULT_CAN_BUSOFF) snprintf(out, out_sz, "CAN BUSOFF");
    else if (mask & OWT_FAULT_BATT_CUTOFF) snprintf(out, out_sz, "LOW BATT");
    else if (mask & OWT_FAULT_OVERCURRENT) snprintf(out, out_sz, "OVERCUR");
    else if (mask & OWT_FAULT_MOTOR_STALL) snprintf(out, out_sz, "STALL");
    else if (mask & OWT_FAULT_IMU_TILT) snprintf(out, out_sz, "TILT LIMIT");
    else if (mask & OWT_FAULT_IMU_IMPACT) snprintf(out, out_sz, "IMPACT");
    else if (mask & OWT_FAULT_SLIP_YAW) snprintf(out, out_sz, "YAW SLIP");
    else if (mask & OWT_FAULT_EXT_SAFETY_IO) snprintf(out, out_sz, "EXT STOP");
    else snprintf(out, out_sz, "OK");
}
