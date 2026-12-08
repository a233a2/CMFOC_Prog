#include "foc_stepcap.h"

#include <math.h>
#include <string.h>

#include "bsp_board.h"
#include "foc_math.h"

foc_stepcap_t g_stepcap;

static inline int16_t clip_s16(int32_t v)
{
    if (v >  32767) { return  32767; }
    if (v < -32768) { return -32768; }
    return (int16_t)v;
}

void foc_stepcap_reset(void)
{
    memset(&g_stepcap, 0, sizeof(g_stepcap));
}

bool foc_stepcap_arm(uint8_t axis_idx,
                     step_kind_t kind,
                     float base_val,
                     float step_val,
                     uint16_t total_samples)
{
    if ((axis_idx >= 2U) || (kind == STEP_KIND_NONE)) { return false; }
    if (total_samples < 80U) { total_samples = 80U; }
    if (total_samples > FOC_STEP_MAX_SAMPLES) { total_samples = FOC_STEP_MAX_SAMPLES; }

    g_stepcap.active        = 1U;
    g_stepcap.valid         = 0U;
    g_stepcap.axis_idx      = axis_idx;
    g_stepcap.kind          = (uint8_t)kind;
    g_stepcap.write_idx     = 0U;
    g_stepcap.decim_tog     = 0U;
    g_stepcap.base_val      = base_val;
    g_stepcap.step_val      = step_val;
    g_stepcap.total_samples = total_samples;

    if (kind == STEP_KIND_SPD) {
        g_stepcap.rate_hz      = BSP_OUTER_HZ / 2U; /* 1000 Hz -> up to 512 ms window */
        g_stepcap.pre_samples  = 50U;               /* 50 ms pre-trigger */
        g_stepcap.settle_ticks = (fabsf(base_val) > 1.0f) ? (uint16_t)(BSP_OUTER_HZ / 2U) : 100U;
    } else {
        g_stepcap.rate_hz      = BSP_PWM_HZ;        /* 20000 Hz -> 50 us/sample */
        g_stepcap.pre_samples  = 32U;               /* 1.6 ms pre-trigger */
        g_stepcap.settle_ticks = BSP_MS_TO_PWM_TICKS(10U);
    }
    return true;
}

bool foc_stepcap_get_cur_ref_20k(uint8_t axis_idx,
                                 float *id_ref_out,
                                 float *iq_ref_out)
{
    if (!g_stepcap.active || (g_stepcap.axis_idx != axis_idx) ||
        ((g_stepcap.kind != (uint8_t)STEP_KIND_CUR_D) && (g_stepcap.kind != (uint8_t)STEP_KIND_CUR_Q))) {
        return false;
    }

    const float cmd = (g_stepcap.settle_ticks > 0U || g_stepcap.write_idx < g_stepcap.pre_samples)
        ? g_stepcap.base_val
        : g_stepcap.step_val;

    if (g_stepcap.kind == (uint8_t)STEP_KIND_CUR_D) {
        *id_ref_out = cmd;
        *iq_ref_out = 0.0f;
    } else {
        *id_ref_out = 0.0f;
        *iq_ref_out = cmd;
    }
    return true;
}

bool foc_stepcap_record_20k(uint8_t axis_idx,
                            float id_ref,
                            float iq_ref,
                            float id_meas,
                            float iq_meas,
                            float vd_v,
                            float vq_v)
{
    if (!g_stepcap.active || (g_stepcap.axis_idx != axis_idx) ||
        ((g_stepcap.kind != (uint8_t)STEP_KIND_CUR_D) && (g_stepcap.kind != (uint8_t)STEP_KIND_CUR_Q))) {
        return false;
    }

    if (g_stepcap.settle_ticks > 0U) {
        --g_stepcap.settle_ticks;
        return false;
    }

    const uint16_t idx = g_stepcap.write_idx;
    if (idx < g_stepcap.total_samples) {
        step_sample_t *dst = &g_stepcap.buf[idx];
        if (g_stepcap.kind == (uint8_t)STEP_KIND_CUR_D) {
            dst->ref  = clip_s16(foc_round_i32(id_ref * 1000.0f));
            dst->meas = clip_s16(foc_round_i32(id_meas * 1000.0f));
            dst->aux1 = clip_s16(foc_round_i32(vd_v * 1000.0f));
            dst->aux2 = clip_s16(foc_round_i32(iq_meas * 1000.0f));
        } else {
            dst->ref  = clip_s16(foc_round_i32(iq_ref * 1000.0f));
            dst->meas = clip_s16(foc_round_i32(iq_meas * 1000.0f));
            dst->aux1 = clip_s16(foc_round_i32(vq_v * 1000.0f));
            dst->aux2 = clip_s16(foc_round_i32(id_meas * 1000.0f));
        }
        ++g_stepcap.write_idx;
    }

    if (g_stepcap.write_idx >= g_stepcap.total_samples) {
        g_stepcap.active = 0U;
        g_stepcap.valid  = 1U;
        return true;
    }
    return false;
}

bool foc_stepcap_step_2k(uint8_t axis_idx,
                         float rpm_meas,
                         float iq_meas,
                         float vq_v,
                         float *rpm_ref_out)
{
    if (!g_stepcap.active || (g_stepcap.axis_idx != axis_idx) ||
        (g_stepcap.kind != (uint8_t)STEP_KIND_SPD)) {
        return false;
    }

    if (g_stepcap.settle_ticks > 0U) {
        --g_stepcap.settle_ticks;
        *rpm_ref_out = g_stepcap.base_val;
        return false;
    }

    const uint16_t idx = g_stepcap.write_idx;
    const float cmd = (idx >= g_stepcap.pre_samples) ? g_stepcap.step_val : g_stepcap.base_val;
    *rpm_ref_out = cmd;

    /* Decimate 2 kHz -> 1 kHz for 500 ms capture span */
    g_stepcap.decim_tog ^= 1U;
    if (g_stepcap.decim_tog != 0U) {
        return false;
    }

    if (idx < g_stepcap.total_samples) {
        step_sample_t *dst = &g_stepcap.buf[idx];
        dst->ref  = clip_s16(foc_round_i32(cmd * 10.0f));
        dst->meas = clip_s16(foc_round_i32(rpm_meas * 10.0f));
        dst->aux1 = clip_s16(foc_round_i32(iq_meas * 1000.0f));
        dst->aux2 = clip_s16(foc_round_i32(vq_v * 1000.0f));
        ++g_stepcap.write_idx;
    }

    if (g_stepcap.write_idx >= g_stepcap.total_samples) {
        g_stepcap.active = 0U;
        g_stepcap.valid  = 1U;
        *rpm_ref_out     = 0.0f;
        return true;
    }
    return false;
}

const char *foc_stepcap_kind_name(uint8_t kind)
{
    switch ((step_kind_t)kind) {
    case STEP_KIND_CUR_D: return "CUR_D";
    case STEP_KIND_CUR_Q: return "CUR_Q";
    case STEP_KIND_SPD:   return "SPD";
    default:              return "NONE";
    }
}
