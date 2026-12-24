#include "param_store.h"
#include "crc.h"
#include <string.h>
#include <stdlib.h>
#include <stdio.h>
#include <math.h>

static uint32_t align4(uint32_t n) {
    return (n + 3U) & ~3U;
}

static uint32_t record_stride(void) {
    return align4((uint32_t)sizeof(owt_param_record_t));
}

static uint32_t compute_record_crc(const owt_param_record_t *rec) {
    return owt_crc32_ieee((const uint8_t *)rec, offsetof(owt_param_record_t, crc32));
}

void owt_params_set_defaults(owt_params_t *p) {
    memset(p, 0, sizeof(*p));
    p->wheel_diameter_m = OWT_DEFAULT_WHEEL_DIAMETER_M;
    p->wheel_track_m    = OWT_DEFAULT_WHEEL_TRACK_M;
    /* S300 / C63A 6.5" standard physical wheel polarity: forward = +L, -R */
    p->left_dir         = 1;
    p->right_dir        = -1;
    p->swap_lr          = 0U;
    p->left_trim        = 1.0f;
    p->right_trim       = 1.0f;
    p->encoder_cpr      = OWT_DEFAULT_ENCODER_CPR;

    p->max_vx_mps       = OWT_DEFAULT_MAX_VX_MPS;
    p->max_wz_radps     = OWT_DEFAULT_MAX_WZ_RADPS;
    p->accel_vx_mps2    = OWT_DEFAULT_ACCEL_VX_MPS2;
    p->decel_vx_mps2    = OWT_DEFAULT_DECEL_VX_MPS2;
    p->accel_wz_radps2  = OWT_DEFAULT_ACCEL_WZ_RADPS2;
    p->host_timeout_ms  = OWT_DEFAULT_HOST_TIMEOUT_MS;
    p->max_rpm          = OWT_DEFAULT_MAX_RPM;
    p->rated_cur_da     = OWT_DEFAULT_RATED_CUR_DA;
    p->max_cur_da       = OWT_DEFAULT_MAX_CUR_DA;
    p->estop_active_level  = OWT_DEFAULT_ESTOP_ACTIVE_LVL;
    p->parking_mode_enable = 0U;
    p->tilt_guard_enable   = 1U;
    p->slip_fault_latch    = 0U;
    p->tilt_limit_deg      = 35.0f;
    p->impact_g_limit      = 3.5f;

    p->battery_chem      = (uint8_t)OWT_DEFAULT_BATT_CHEM;
    p->batt_warn_mv      = OWT_DEFAULT_BATT_WARN_MV;
    p->batt_cutoff_mv    = OWT_DEFAULT_BATT_CUTOFF_MV;
    p->batt_capacity_mah = OWT_DEFAULT_BATT_CAPACITY_MAH;
    p->batt_ir_mohm      = OWT_DEFAULT_BATT_IR_MOHM;
    p->adc_volt_scale    = 1.0f;

    p->gyro_bias_x = 0;
    p->gyro_bias_y = 0;
    p->gyro_bias_z = 0;
    p->imu_gyro_bias_valid = 0U;
    p->imu_zero_gz_when_disarmed = 0U;

    p->proto_mode          = (uint8_t)OWT_PROTO_V1_PURE;
    p->telemetry_hz        = 20U;
    p->oled_hero_mode      = (uint8_t)OWT_OLED_HERO_AUTO;
    p->rgb_brightness      = 180U;
    p->buzzer_mute         = 0U;
    p->gamepad_deadman_req = 0U; /* Direct stick drive; hardware USB disconnect always E-stops! */
    p->gamepad_max_vx_mps  = 0.80f;
    p->gamepad_max_wz_radps = 1.50f;
    p->gamepad_deadzone    = 0.10f;
    p->can2_use_rpdo       = 1U;
    p->can2_timing_std     = 1U;
}

static bool finite_in_range(float v, float lo, float hi) {
    return isfinite(v) && (v >= lo) && (v <= hi);
}

bool owt_params_validate(const owt_params_t *p) {
    if (!p) return false;
    if (!finite_in_range(p->wheel_diameter_m, 0.05f, 0.60f)) return false;
    if (!finite_in_range(p->wheel_track_m, 0.10f, 1.50f)) return false;
    if (p->left_dir != 1 && p->left_dir != -1) return false;
    if (p->right_dir != 1 && p->right_dir != -1) return false;
    if (p->swap_lr > 1U) return false;
    if (!finite_in_range(p->left_trim, 0.80f, 1.20f)) return false;
    if (!finite_in_range(p->right_trim, 0.80f, 1.20f)) return false;
    if (p->encoder_cpr < 100U || p->encoder_cpr > 65536U) return false;

    if (!finite_in_range(p->max_vx_mps, 0.05f, 4.0f)) return false;
    if (!finite_in_range(p->max_wz_radps, 0.10f, 8.0f)) return false;
    if (!finite_in_range(p->accel_vx_mps2, 0.10f, 10.0f)) return false;
    if (!finite_in_range(p->decel_vx_mps2, 0.20f, 15.0f)) return false;
    if (!finite_in_range(p->accel_wz_radps2, 0.20f, 20.0f)) return false;
    if (p->host_timeout_ms < 80U || p->host_timeout_ms > 2000U) return false;
    if (p->max_rpm < 30U || p->max_rpm > 1200U) return false;
    if (p->rated_cur_da < 10U || p->rated_cur_da > 250U) return false;
    if (p->max_cur_da < p->rated_cur_da || p->max_cur_da > 350U) return false;
    if (p->estop_active_level > 1U) return false;
    if (p->parking_mode_enable > 1U) return false;
    if (p->tilt_guard_enable > 1U) return false;
    if (p->slip_fault_latch > 1U) return false;
    if (!finite_in_range(p->tilt_limit_deg, 10.0f, 75.0f)) return false;
    if (!finite_in_range(p->impact_g_limit, 1.5f, 12.0f)) return false;

    if (p->battery_chem > (uint8_t)OWT_BATT_LIPO_6S) return false;
    if (p->batt_cutoff_mv < 16000U || p->batt_cutoff_mv > 26000U) return false;
    if (p->batt_warn_mv < p->batt_cutoff_mv || p->batt_warn_mv > 28000U) return false;
    if (p->batt_capacity_mah < 1000U || p->batt_capacity_mah > 60000U) return false;
    if (p->batt_ir_mohm > 500U) return false;
    if (!finite_in_range(p->adc_volt_scale, 0.80f, 1.20f)) return false;

    if (p->proto_mode > (uint8_t)OWT_PROTO_V2_ONLY) return false;
    if (p->telemetry_hz != 20U && p->telemetry_hz != 50U && p->telemetry_hz != 100U) return false;
    if (p->oled_hero_mode > (uint8_t)OWT_OLED_HERO_POWER) return false;
    if (p->buzzer_mute > 1U) return false;
    if (p->gamepad_deadman_req > 1U) return false;
    if (!finite_in_range(p->gamepad_max_vx_mps, 0.05f, 3.0f)) return false;
    if (!finite_in_range(p->gamepad_max_wz_radps, 0.10f, 6.0f)) return false;
    if (!finite_in_range(p->gamepad_deadzone, 0.02f, 0.35f)) return false;
    if (p->can2_use_rpdo > 1U || p->can2_timing_std > 1U) return false;
    return true;
}

void owt_params_clamp_or_default(owt_params_t *p) {
    if (!owt_params_validate(p)) {
        owt_params_set_defaults(p);
    }
}

static bool is_erased_u32(const uint8_t *buf, size_t len) {
    for (size_t i = 0; i < len; i++) {
        if (buf[i] != 0xFFU) return false;
    }
    return true;
}

static void scan_bank(const owt_flash_io_t *io, uint8_t bank,
                      bool *found, owt_param_record_t *best, uint32_t *next_off, uint32_t *valid_cnt) {
    uint32_t stride = record_stride();
    uint32_t off = 0U;
    *found = false;
    *next_off = 0U;
    *valid_cnt = 0U;

    while (off + stride <= io->bank_size) {
        owt_param_record_t rec;
        if (!io->read(io->bank_addr[bank] + off, (uint8_t *)&rec, sizeof(rec), io->ctx)) {
            break;
        }
        if (is_erased_u32((const uint8_t *)&rec, sizeof(rec))) {
            *next_off = off;
            return;
        }
        if (rec.magic == OWT_PARAM_MAGIC &&
            rec.schema_ver == OWT_PARAM_SCHEMA_VER &&
            rec.payload_size == sizeof(owt_params_t) &&
            rec.crc32 == compute_record_crc(&rec) &&
            owt_params_validate(&rec.params)) {
            if (!(*found) || rec.seq > best->seq) {
                *best = rec;
                *found = true;
            }
            (*valid_cnt)++;
        }
        off += stride;
    }
    *next_off = off;
}

void owt_param_store_init(owt_param_store_t *st, const owt_flash_io_t *io) {
    memset(st, 0, sizeof(*st));
    owt_params_set_defaults(&st->current);
    st->active_bank = 0U;
    st->active_seq = 0U;
    st->next_write_offset = 0U;
    st->loaded_from_flash = false;

    if (!io || !io->read || io->bank_size < record_stride()) {
        return;
    }

    bool f0 = false, f1 = false;
    owt_param_record_t r0, r1;
    uint32_t n0 = 0, n1 = 0, c0 = 0, c1 = 0;
    scan_bank(io, 0U, &f0, &r0, &n0, &c0);
    scan_bank(io, 1U, &f1, &r1, &n1, &c1);

    if (f0 && (!f1 || r0.seq >= r1.seq)) {
        st->current = r0.params;
        st->active_seq = r0.seq;
        st->active_bank = 0U;
        st->next_write_offset = n0;
        st->record_count_in_bank = c0;
        st->loaded_from_flash = true;
    } else if (f1) {
        st->current = r1.params;
        st->active_seq = r1.seq;
        st->active_bank = 1U;
        st->next_write_offset = n1;
        st->record_count_in_bank = c1;
        st->loaded_from_flash = true;
    } else {
        /* Neither bank has valid records; pick first erased bank or 0 */
        st->active_bank = 0U;
        st->next_write_offset = n0;
    }
}

bool owt_param_store_save(owt_param_store_t *st, const owt_flash_io_t *io) {
    if (!st || !io || !io->write || !io->erase_sector || !owt_params_validate(&st->current)) {
        return false;
    }
    uint32_t stride = record_stride();
    uint8_t target_bank = st->active_bank;
    uint32_t write_off = st->next_write_offset;

    /* If active bank is full (or uninitialized with garbage at offset 0), rotate to other bank */
    if (write_off + stride > io->bank_size) {
        target_bank = (uint8_t)(st->active_bank ^ 1U);
        if (!io->erase_sector(target_bank, io->ctx)) {
            return false;
        }
        write_off = 0U;
    }

    owt_param_record_t rec;
    memset(&rec, 0xFF, sizeof(rec));
    rec.magic        = OWT_PARAM_MAGIC;
    rec.schema_ver   = OWT_PARAM_SCHEMA_VER;
    rec.payload_size = (uint16_t)sizeof(owt_params_t);
    rec.seq          = st->active_seq + 1U;
    rec.params       = st->current;
    rec.crc32        = compute_record_crc(&rec);

    if (!io->write(io->bank_addr[target_bank] + write_off, (const uint8_t *)&rec, sizeof(rec), io->ctx)) {
        return false;
    }

    /* Read-back verify */
    if (io->read) {
        owt_param_record_t verify;
        if (!io->read(io->bank_addr[target_bank] + write_off, (uint8_t *)&verify, sizeof(verify), io->ctx)) {
            return false;
        }
        if (memcmp(&rec, &verify, sizeof(rec)) != 0) {
            return false;
        }
    }

    /* If we rotated banks, safely erase old bank AFTER new bank verified */
    if (target_bank != st->active_bank) {
        (void)io->erase_sector(st->active_bank, io->ctx);
        st->record_count_in_bank = 1U;
    } else {
        st->record_count_in_bank++;
    }

    st->active_bank = target_bank;
    st->active_seq  = rec.seq;
    st->next_write_offset = write_off + stride;
    st->loaded_from_flash = true;
    return true;
}

bool owt_param_store_reset_defaults(owt_param_store_t *st, const owt_flash_io_t *io) {
    owt_params_set_defaults(&st->current);
    if (io && io->write && io->erase_sector) {
        return owt_param_store_save(st, io);
    }
    return true;
}

/* ---- Named key/value table for CLI & AI Agents ---- */
typedef enum { PT_F32, PT_U8, PT_I8, PT_U16, PT_U32 } ptype_t;
typedef struct {
    const char *name;
    ptype_t type;
    size_t offset;
} pdesc_t;

static const pdesc_t k_param_table[] = {
    {"wheel_diameter_m",     PT_F32, offsetof(owt_params_t, wheel_diameter_m)},
    {"wheel_track_m",        PT_F32, offsetof(owt_params_t, wheel_track_m)},
    {"left_dir",             PT_I8,  offsetof(owt_params_t, left_dir)},
    {"right_dir",            PT_I8,  offsetof(owt_params_t, right_dir)},
    {"swap_lr",              PT_U8,  offsetof(owt_params_t, swap_lr)},
    {"left_trim",            PT_F32, offsetof(owt_params_t, left_trim)},
    {"right_trim",           PT_F32, offsetof(owt_params_t, right_trim)},
    {"encoder_cpr",          PT_U32, offsetof(owt_params_t, encoder_cpr)},
    {"max_vx_mps",           PT_F32, offsetof(owt_params_t, max_vx_mps)},
    {"max_wz_radps",         PT_F32, offsetof(owt_params_t, max_wz_radps)},
    {"accel_vx_mps2",        PT_F32, offsetof(owt_params_t, accel_vx_mps2)},
    {"decel_vx_mps2",        PT_F32, offsetof(owt_params_t, decel_vx_mps2)},
    {"accel_wz_radps2",      PT_F32, offsetof(owt_params_t, accel_wz_radps2)},
    {"host_timeout_ms",      PT_U16, offsetof(owt_params_t, host_timeout_ms)},
    {"max_rpm",              PT_U16, offsetof(owt_params_t, max_rpm)},
    {"rated_cur_da",         PT_U16, offsetof(owt_params_t, rated_cur_da)},
    {"max_cur_da",           PT_U16, offsetof(owt_params_t, max_cur_da)},
    {"estop_active_level",   PT_U8,  offsetof(owt_params_t, estop_active_level)},
    {"parking_mode_enable",  PT_U8,  offsetof(owt_params_t, parking_mode_enable)},
    {"tilt_guard_enable",    PT_U8,  offsetof(owt_params_t, tilt_guard_enable)},
    {"slip_fault_latch",     PT_U8,  offsetof(owt_params_t, slip_fault_latch)},
    {"tilt_limit_deg",       PT_F32, offsetof(owt_params_t, tilt_limit_deg)},
    {"impact_g_limit",       PT_F32, offsetof(owt_params_t, impact_g_limit)},
    {"battery_chem",         PT_U8,  offsetof(owt_params_t, battery_chem)},
    {"batt_warn_mv",         PT_U16, offsetof(owt_params_t, batt_warn_mv)},
    {"batt_cutoff_mv",       PT_U16, offsetof(owt_params_t, batt_cutoff_mv)},
    {"batt_capacity_mah",    PT_U16, offsetof(owt_params_t, batt_capacity_mah)},
    {"batt_ir_mohm",         PT_U16, offsetof(owt_params_t, batt_ir_mohm)},
    {"adc_volt_scale",       PT_F32, offsetof(owt_params_t, adc_volt_scale)},
    {"proto_mode",           PT_U8,  offsetof(owt_params_t, proto_mode)},
    {"telemetry_hz",         PT_U8,  offsetof(owt_params_t, telemetry_hz)},
    {"oled_hero_mode",       PT_U8,  offsetof(owt_params_t, oled_hero_mode)},
    {"rgb_brightness",       PT_U8,  offsetof(owt_params_t, rgb_brightness)},
    {"buzzer_mute",          PT_U8,  offsetof(owt_params_t, buzzer_mute)},
    {"gamepad_deadman_req",  PT_U8,  offsetof(owt_params_t, gamepad_deadman_req)},
    {"gamepad_max_vx_mps",   PT_F32, offsetof(owt_params_t, gamepad_max_vx_mps)},
    {"gamepad_max_wz_radps", PT_F32, offsetof(owt_params_t, gamepad_max_wz_radps)},
    {"gamepad_deadzone",     PT_F32, offsetof(owt_params_t, gamepad_deadzone)},
    {"can2_use_rpdo",        PT_U8,  offsetof(owt_params_t, can2_use_rpdo)},
    {"can2_timing_std",      PT_U8,  offsetof(owt_params_t, can2_timing_std)},
};

size_t owt_param_count(void) {
    return sizeof(k_param_table) / sizeof(k_param_table[0]);
}

const char *owt_param_name_at(size_t idx) {
    if (idx >= owt_param_count()) return NULL;
    return k_param_table[idx].name;
}

bool owt_param_set_by_name(owt_params_t *p, const char *name, const char *val_str) {
    if (!p || !name || !val_str || val_str[0] == '\0') return false;
    for (size_t i = 0; i < owt_param_count(); i++) {
        if (strcmp(k_param_table[i].name, name) == 0) {
            owt_params_t trial = *p;
            uint8_t *field = (uint8_t *)&trial + k_param_table[i].offset;
            char *endp = NULL;
            switch (k_param_table[i].type) {
                case PT_F32: {
                    float v = strtof(val_str, &endp);
                    if (endp == val_str || *endp != '\0') return false;
                    memcpy(field, &v, sizeof(v));
                    break;
                }
                case PT_U8: {
                    long v = strtol(val_str, &endp, 10);
                    if (endp == val_str || *endp != '\0' || v < 0 || v > 255) return false;
                    uint8_t u = (uint8_t)v;
                    memcpy(field, &u, sizeof(u));
                    break;
                }
                case PT_I8: {
                    long v = strtol(val_str, &endp, 10);
                    if (endp == val_str || *endp != '\0' || v < -128 || v > 127) return false;
                    int8_t s = (int8_t)v;
                    memcpy(field, &s, sizeof(s));
                    break;
                }
                case PT_U16: {
                    long v = strtol(val_str, &endp, 10);
                    if (endp == val_str || *endp != '\0' || v < 0 || v > 65535) return false;
                    uint16_t u = (uint16_t)v;
                    memcpy(field, &u, sizeof(u));
                    break;
                }
                case PT_U32: {
                    unsigned long v = strtoul(val_str, &endp, 10);
                    if (endp == val_str || *endp != '\0') return false;
                    uint32_t u = (uint32_t)v;
                    memcpy(field, &u, sizeof(u));
                    break;
                }
            }
            if (!owt_params_validate(&trial)) return false;
            *p = trial;
            return true;
        }
    }
    return false;
}

int owt_param_format_by_name(const owt_params_t *p, const char *name, char *out, size_t out_sz) {
    if (!p || !name || !out || out_sz == 0U) return -1;
    for (size_t i = 0; i < owt_param_count(); i++) {
        if (strcmp(k_param_table[i].name, name) == 0) {
            const uint8_t *field = (const uint8_t *)p + k_param_table[i].offset;
            switch (k_param_table[i].type) {
                case PT_F32: {
                    float v; memcpy(&v, field, sizeof(v));
                    return snprintf(out, out_sz, "%.4f", (double)v);
                }
                case PT_U8: {
                    uint8_t v; memcpy(&v, field, sizeof(v));
                    return snprintf(out, out_sz, "%u", (unsigned)v);
                }
                case PT_I8: {
                    int8_t v; memcpy(&v, field, sizeof(v));
                    return snprintf(out, out_sz, "%d", (int)v);
                }
                case PT_U16: {
                    uint16_t v; memcpy(&v, field, sizeof(v));
                    return snprintf(out, out_sz, "%u", (unsigned)v);
                }
                case PT_U32: {
                    uint32_t v; memcpy(&v, field, sizeof(v));
                    return snprintf(out, out_sz, "%lu", (unsigned long)v);
                }
            }
        }
    }
    return -1;
}
