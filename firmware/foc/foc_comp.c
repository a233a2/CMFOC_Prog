#include "foc_comp.h"

#include <math.h>
#include <string.h>

#include "bsp_board.h"
#include "foc_math.h"
#include "foc_observer.h"

/* ==========================================================================
 * 1. Anti-Cogging (256-bin Bidirectional Trajectory Sweep + ILC Refinement)
 * ========================================================================== */

static void fill_missing_bins(float *arr, const uint16_t *cnt)
{
    for (unsigned i = 0U; i < FOC_COG_BINS; ++i) {
        if (cnt[i] > 0U) {
            arr[i] /= (float)cnt[i];
        }
    }
    for (unsigned i = 0U; i < FOC_COG_BINS; ++i) {
        if (cnt[i] > 0U) { continue; }
        unsigned l = 1U, r = 1U;
        while ((l < FOC_COG_BINS) && (cnt[(i + FOC_COG_BINS - l) & (FOC_COG_BINS - 1U)] == 0U)) { ++l; }
        while ((r < FOC_COG_BINS) && (cnt[(i + r) & (FOC_COG_BINS - 1U)] == 0U)) { ++r; }
        if ((l < FOC_COG_BINS) && (r < FOC_COG_BINS)) {
            const float vl = arr[(i + FOC_COG_BINS - l) & (FOC_COG_BINS - 1U)];
            const float vr = arr[(i + r) & (FOC_COG_BINS - 1U)];
            arr[i] = vl + (vr - vl) * ((float)l / (float)(l + r));
        } else {
            arr[i] = 0.0f;
        }
    }
}

void foc_cog_sync_telem(const foc_axis_t *ax, volatile axis_telem_t *t)
{
    const foc_cog_t *cg = &ax->cog;
    t->cog_valid    = cg->valid;
    t->cog_rms_c10  = foc_round_i32(cg->rms_ma * 10.0f);
    t->cog_peak_c10 = foc_round_i32(cg->peak_ma * 10.0f);
    t->cog_fric_c10 = foc_round_i32(cg->fric_ma * 10.0f);
}

void foc_cog_clear(foc_axis_t *ax, volatile axis_telem_t *t)
{
    memset(&ax->cog, 0, sizeof(ax->cog));
    foc_cog_sync_telem(ax, t);
}

void foc_cog_prepare(foc_axis_t *ax)
{
    foc_cog_t *cg = &ax->cog;
    memset(cg->fwd_sum, 0, sizeof(cg->fwd_sum));
    memset(cg->rev_sum, 0, sizeof(cg->rev_sum));
    memset(cg->fwd_cnt, 0, sizeof(cg->fwd_cnt));
    memset(cg->rev_cnt, 0, sizeof(cg->rev_cnt));
}

void foc_cog_start(foc_axis_t *ax)
{
    foc_axis_reset_controllers(ax);
    foc_cog_t *cg = &ax->cog;
    const double cur_pos = (double)ax->obs.dir * foc_observer_mech_rad_unwrapped(&ax->obs);
    cg->stage           = 0U;
    cg->ref_pos_rad     = cur_pos;
    cg->stage_start_rad = cur_pos;
    cg->pos_int         = 0.0f;
}

static void finalize_cog_lut(foc_axis_t *ax, volatile axis_telem_t *t)
{
    foc_cog_t *cg = &ax->cog;
    fill_missing_bins(cg->fwd_sum, cg->fwd_cnt);
    fill_missing_bins(cg->rev_sum, cg->rev_cnt);

    /* Reuse fwd_sum / rev_sum as zero-stack scratch buffers */
    float *tmp = cg->fwd_sum;
    float *sm  = cg->rev_sum;
    float mean_cog  = 0.0f;
    float mean_fric = 0.0f;
    for (unsigned i = 0U; i < FOC_COG_BINS; ++i) {
        const float f = cg->fwd_sum[i];
        const float r = cg->rev_sum[i];
        tmp[i]     = 0.5f * (f + r); /* Pure cogging (friction cancels!) */
        mean_cog  += tmp[i];
        mean_fric += 0.5f * (f - r); /* Estimated Coulomb+viscous friction at 12 RPM */
    }
    mean_cog  /= (float)FOC_COG_BINS;
    mean_fric /= (float)FOC_COG_BINS;
    for (unsigned i = 0U; i < FOC_COG_BINS; ++i) {
        tmp[i] -= mean_cog;
    }

    /* Gentle zero-phase circular [0.15, 0.70, 0.15] filter preserves 36x harmonics */
    for (unsigned i = 0U; i < FOC_COG_BINS; ++i) {
        const float prev = tmp[(i + FOC_COG_BINS - 1U) & (FOC_COG_BINS - 1U)];
        const float cur  = tmp[i];
        const float next = tmp[(i + 1U) & (FOC_COG_BINS - 1U)];
        sm[i] = 0.15f * prev + 0.70f * cur + 0.15f * next;
    }

    /* Additive ILC refinement if LUT was already valid (lr = 0.85) */
    const float lr = cg->valid ? 0.85f : 1.0f;
    float lut_mean = 0.0f;
    for (unsigned i = 0U; i < FOC_COG_BINS; ++i) {
        const float updated = (cg->valid ? cg->lut[i] : 0.0f) + lr * sm[i];
        cg->lut[i] = foc_clipf(updated, -FOC_COG_MAX_AMP_A, FOC_COG_MAX_AMP_A);
        lut_mean  += cg->lut[i];
    }
    lut_mean /= (float)FOC_COG_BINS;

    float sum_sq = 0.0f, pk = 0.0f;
    for (unsigned i = 0U; i < FOC_COG_BINS; ++i) {
        const float v = foc_clipf(cg->lut[i] - lut_mean, -FOC_COG_MAX_AMP_A, FOC_COG_MAX_AMP_A);
        cg->lut[i] = v;
        sum_sq += v * v;
        if (fabsf(v) > pk) { pk = fabsf(v); }
    }
    cg->rms_ma  = sqrtf(sum_sq / (float)FOC_COG_BINS) * 1000.0f;
    cg->peak_ma = pk * 1000.0f;
    cg->fric_ma = fabsf(mean_fric) * 1000.0f;
    cg->valid   = 1U;
    if (cg->ilc_passes < 255U) { ++cg->ilc_passes; }

    foc_cog_sync_telem(ax, t);
}

void foc_cog_step_2k(foc_axis_t *ax, volatile axis_telem_t *t, bool *done)
{
    *done = false;
    foc_cog_t *cg = &ax->cog;
    const foc_observer_t *e = &ax->obs;
    const float iq_lim = fminf(foc_clipf(ax->cfg.iq_limit_a, 0.10f, BSP_HARD_IQ_LIM_A), 0.35f);

    const float w_cal   = 12.0f * FOC_RPM_TO_RADS; /* 12 RPM = 5 s/rev */
    const float dir_sgn = (cg->stage < 2U) ? 1.0f : -1.0f;
    const float w_ref   = dir_sgn * w_cal;
    cg->ref_pos_rad    += (double)(w_ref * BSP_OUTER_DT_S);

    const double pos_signed = (double)e->dir * foc_observer_mech_rad_unwrapped(e);
    const float  pos_err    = (float)(cg->ref_pos_rad - pos_signed);
    const float  vel_err    = w_ref - e->omega_filt;
    cg->pos_int             = foc_clipf(cg->pos_int + 1.5f * pos_err * BSP_OUTER_DT_S, -0.25f, 0.25f);
    ax->iq_cmd              = foc_clipf(1.20f * pos_err + 0.010f * vel_err + cg->pos_int, -iq_lim, iq_lim);
    t->rpm_ref_c10          = foc_round_i32(dir_sgn * 120.0f);

    const uint32_t bin = ((uint32_t)(foc_wrap_2pi(e->frac_rad) * ((float)FOC_COG_BINS / FOC_TWO_PI))) &
                         (FOC_COG_BINS - 1U);
    const double traveled = fabs(cg->ref_pos_rad - cg->stage_start_rad);

    if (cg->stage == 0U) {
        if (traveled >= 0.20 * (double)FOC_TWO_PI) {
            cg->stage           = 1U;
            cg->stage_start_rad = cg->ref_pos_rad;
        }
    } else if (cg->stage == 1U) {
        cg->fwd_sum[bin] += ax->iq_cmd;
        ++cg->fwd_cnt[bin];
        if (traveled >= (double)FOC_TWO_PI) {
            cg->stage           = 2U;
            cg->stage_start_rad = cg->ref_pos_rad;
        }
    } else if (cg->stage == 2U) {
        if (traveled >= 0.20 * (double)FOC_TWO_PI) {
            cg->stage           = 3U;
            cg->stage_start_rad = cg->ref_pos_rad;
        }
    } else {
        cg->rev_sum[bin] += ax->iq_cmd;
        ++cg->rev_cnt[bin];
        if (traveled >= (double)FOC_TWO_PI) {
            ax->iq_cmd = 0.0f;
            finalize_cog_lut(ax, t);
            *done = true;
        }
    }
}

float foc_cog_lookup_20k(const foc_cog_t *cg, float mech_rad, float gain)
{
    if (!cg->valid || (gain <= 0.001f)) { return 0.0f; }
    const float u    = foc_wrap_2pi(mech_rad) * ((float)FOC_COG_BINS / FOC_TWO_PI);
    const uint32_t i0 = ((uint32_t)u) & (FOC_COG_BINS - 1U);
    const uint32_t i1 = (i0 + 1U) & (FOC_COG_BINS - 1U);
    const float frac  = u - floorf(u);
    return gain * (cg->lut[i0] + frac * (cg->lut[i1] - cg->lut[i0]));
}

/* ==========================================================================
 * 2. Friction Identification (10-point Bidirectional OLS) & Feedforward
 * ========================================================================== */

static const float g_fric_speeds_rpm[FOC_FRIC_PTS] = {
    20.0f, 40.0f, 80.0f, 140.0f, 220.0f
};

float foc_fric_speed_pt(unsigned idx)
{
    return (idx < FOC_FRIC_PTS) ? g_fric_speeds_rpm[idx] : 0.0f;
}

static unsigned fric_speed_idx(uint8_t pt)
{
    const unsigned half = (pt >= FOC_FRIC_PTS) ? (unsigned)(pt - FOC_FRIC_PTS) : (unsigned)pt;
    return (FOC_FRIC_PTS - 1U) - half; /* Run descending: 220 -> 140 -> 80 -> 40 -> 20 RPM */
}

static float fric_target_rpm(uint8_t pt)
{
    const float mag = g_fric_speeds_rpm[fric_speed_idx(pt)];
    return (pt >= FOC_FRIC_PTS) ? -mag : mag;
}

static uint32_t fric_collect_ticks_2k(float target_rpm)
{
    /* Collect over an exact integer number of revolutions (>= 1.2 s) so cogging averages to 0 */
    const float mag = fabsf(target_rpm);
    const float rev_ms = (mag > 1.0f) ? (60000.0f / mag) : 3000.0f;
    uint32_t revs = (uint32_t)ceilf(1200.0f / rev_ms);
    if (revs < 1U) { revs = 1U; }
    float dur_ms = (float)revs * rev_ms;
    if (dur_ms > 3600.0f) { dur_ms = 3600.0f; }
    return (uint32_t)(dur_ms * ((float)BSP_OUTER_HZ / 1000.0f) + 0.5f);
}

void foc_fric_start(foc_axis_t *ax)
{
    foc_axis_reset_controllers(ax);
    foc_fric_cal_t *fc = &ax->fric_cal;
    memset(fc, 0, sizeof(*fc));
    fc->active_pt    = 0U;
    fc->phase        = 0U; /* ramp */
    fc->target_rpm   = fric_target_rpm(0U);
    fc->ramped_rpm   = 0.0f;
    fc->collect_need = fric_collect_ticks_2k(fc->target_rpm);
}

static bool fric_fit_ols(foc_axis_t *ax)
{
    foc_fric_cal_t *fc = &ax->fric_cal;
    float sum_x = 0.0f, sum_y = 0.0f, sum_xx = 0.0f, sum_xy = 0.0f;
    float y_arr[FOC_FRIC_PTS];
    float x_arr[FOC_FRIC_PTS];
    float max_bias = 0.0f;

    for (unsigned i = 0U; i < FOC_FRIC_PTS; ++i) {
        const float p_iq = fc->pos_iq[i];
        const float n_iq = fc->neg_iq[i];
        const float p_sp = fc->pos_rpm[i];
        const float n_sp = fc->neg_rpm[i];
        if (!isfinite(p_iq) || !isfinite(n_iq) || !isfinite(p_sp) || !isfinite(n_sp) ||
            (p_sp <= 0.0f) || (n_sp >= 0.0f)) {
            return false;
        }
        float fiq = 0.5f * (p_iq - n_iq);
        if (fiq < -0.01f || fiq > FOC_FRIC_MAX_IC_A + 0.15f) { return false; }
        if (fiq < 0.0f) { fiq = 0.0f; }
        const float bias = fabsf(0.5f * (p_iq + n_iq));
        if (bias > max_bias) { max_bias = bias; }
        const float spd = 0.5f * (fabsf(p_sp) + fabsf(n_sp));

        x_arr[i] = spd;
        y_arr[i] = fiq;
        sum_x   += spd;
        sum_y   += fiq;
        sum_xx  += spd * spd;
        sum_xy  += spd * fiq;
    }

    const float n = (float)FOC_FRIC_PTS;
    const float det = n * sum_xx - sum_x * sum_x;
    if (det <= 1e-6f) { return false; }

    float bv = (n * sum_xy - sum_x * sum_y) / det;
    float ic = (sum_y - bv * sum_x) / n;
    if (bv < 0.0f) {
        /* Fallback to pure Coulomb if low-speed Stribeck creates tiny negative slope */
        bv = 0.0f;
        ic = sum_y / n;
    }
    if (ic < 0.0f) { ic = 0.0f; }
    ic = foc_clipf(ic, 0.0f, FOC_FRIC_MAX_IC_A);
    bv = foc_clipf(bv, 0.0f, 0.005f);

    float res_sq = 0.0f;
    for (unsigned i = 0U; i < FOC_FRIC_PTS; ++i) {
        const float pred = ic + bv * x_arr[i];
        const float r = y_arr[i] - pred;
        res_sq += r * r;
    }
    const float rms = sqrtf(res_sq / n);

    ax->cfg.fric_ic_a         = ic;
    ax->cfg.fric_bv_a_per_rpm = bv;
    ax->cfg.fric_rms_a        = rms;
    ax->cfg.fric_bias_a       = max_bias;
    if (ax->cfg.fric_vtrans_rpm < 1.0f) {
        ax->cfg.fric_vtrans_rpm = FOC_DEF_FRIC_VTRANS_RPM;
    }
    ax->cfg.fric_en = 1U;
    return true;
}

void foc_fric_step_2k(foc_axis_t *ax, volatile axis_telem_t *t, bool *done, bool *failed)
{
    *done   = false;
    *failed = false;

    foc_fric_cal_t *fc = &ax->fric_cal;
    const foc_config_t *cfg = &ax->cfg;
    const foc_observer_t *e = &ax->obs;
    const float rpm_now = e->omega_filt * FOC_RADS_TO_RPM;
    const float iq_meas = (float)t->iq_ma * 0.001f;
    const float iq_lim  = foc_clipf(cfg->iq_limit_a, 0.10f, BSP_HARD_IQ_LIM_A);

    ++fc->phase_ticks;

    if (fc->phase == 0U) {
        /* Smooth ramp to target speed (450 RPM/s) */
        const float step = 450.0f * BSP_OUTER_DT_S;
        const float diff = fc->target_rpm - fc->ramped_rpm;
        if (fabsf(diff) <= step) {
            fc->ramped_rpm  = fc->target_rpm;
            fc->phase       = 1U;
            fc->phase_ticks = 0U;
            fc->settle_good = 0U;
            fc->filt_rpm    = rpm_now;
        } else {
            fc->ramped_rpm += (diff > 0.0f) ? step : -step;
        }
    } else if (fc->phase == 1U) {
        /* Settle at constant speed for >= 500 ms */
        fc->filt_rpm += 0.010f * (rpm_now - fc->filt_rpm);
        const float tol = fmaxf(6.0f, 0.22f * fabsf(fc->target_rpm));
        if (fabsf(fc->filt_rpm - fc->target_rpm) <= tol) {
            ++fc->settle_good;
        } else if (fc->settle_good > 0U) {
            --fc->settle_good;
        }
        if ((fc->phase_ticks >= (BSP_OUTER_HZ / 2U)) && (fc->settle_good >= (BSP_OUTER_HZ / 4U))) {
            fc->phase       = 2U;
            fc->phase_ticks = 0U;
            fc->collect_cnt = 0U;
            fc->iq_sum      = 0.0;
            fc->spd_sum     = 0.0;
        } else if (fc->phase_ticks >= (6U * BSP_OUTER_HZ)) {
            fc->err_code = 1U; /* settle timeout */
            *failed = true;
            return;
        }
    } else {
        /* Collect steady-state Iq & RPM over integer revolutions */
        fc->iq_sum  += (double)iq_meas;
        fc->spd_sum += (double)rpm_now;
        ++fc->collect_cnt;
        if (fc->collect_cnt >= fc->collect_need) {
            const float mean_iq  = (float)(fc->iq_sum  / (double)fc->collect_cnt);
            const float mean_rpm = (float)(fc->spd_sum / (double)fc->collect_cnt);
            const float tol = fmaxf(8.0f, 0.30f * fabsf(fc->target_rpm));
            if ((fabsf(mean_rpm - fc->target_rpm) > tol) ||
                ((fc->target_rpm > 0.0f) && (mean_rpm <= 0.0f)) ||
                ((fc->target_rpm < 0.0f) && (mean_rpm >= 0.0f))) {
                fc->err_code = 2U; /* speed tracking error */
                *failed = true;
                return;
            }
            const unsigned sidx = fric_speed_idx(fc->active_pt);
            if (fc->active_pt < FOC_FRIC_PTS) {
                fc->pos_iq[sidx]  = mean_iq;
                fc->pos_rpm[sidx] = mean_rpm;
            } else {
                fc->neg_iq[sidx]  = mean_iq;
                fc->neg_rpm[sidx] = mean_rpm;
            }
            ++fc->active_pt;
            if (fc->active_pt >= (2U * FOC_FRIC_PTS)) {
                ax->iq_cmd = 0.0f;
                if (fric_fit_ols(ax)) {
                    fc->ok = 1U;
                    *done  = true;
                } else {
                    fc->err_code = 3U; /* OLS fit invalid */
                    *failed = true;
                }
                return;
            }
            fc->target_rpm   = fric_target_rpm(fc->active_pt);
            fc->collect_need = fric_collect_ticks_2k(fc->target_rpm);
            fc->phase        = 0U;
            fc->phase_ticks  = 0U;
        }
    }

    /* Drive axis speed PI toward ramped_rpm */
    ax->spd_ref_rads   = fc->ramped_rpm * FOC_RPM_TO_RADS;
    const float err    = ax->spd_ref_rads - e->omega_filt;
    const float p_term = cfg->spd_kp * err;
    const float ti     = ax->spd_int + (cfg->spd_ki * BSP_OUTER_DT_S) * err;
    const float raw    = p_term + ti;
    const float sat    = foc_clipf(raw, -iq_lim, iq_lim);
    if ((raw == sat) || (err * sat < 0.0f)) {
        ax->spd_int = foc_clipf(ti, -iq_lim, iq_lim);
    }
    ax->iq_cmd     = sat;
    t->rpm_ref_c10 = foc_round_i32(fc->ramped_rpm * 10.0f);
}

float foc_fric_feedforward_a(const foc_config_t *cfg, float ref_rpm)
{
    if (!cfg->fric_en || (cfg->fric_vtrans_rpm < 0.5f)) { return 0.0f; }
    const float dir_smooth = foc_clipf(ref_rpm / cfg->fric_vtrans_rpm, -1.0f, 1.0f);
    return cfg->fric_ic_a * dir_smooth + cfg->fric_bv_a_per_rpm * ref_rpm;
}

/* ==========================================================================
 * 3. Deadtime (+ Rs) Identification & 20 kHz Voltage Compensation
 * ========================================================================== */

static inline void calc_deadtime_basis_ab(float iu, float iv, float blend_a,
                                          float *ba_out, float *bb_out)
{
    const float inv_b = 1.0f / fmaxf(blend_a, 0.005f);
    const float iw    = -(iu + iv);
    float su = foc_clipf(iu * inv_b, -1.0f, 1.0f);
    float sv = foc_clipf(iv * inv_b, -1.0f, 1.0f);
    const float sw = foc_clipf(iw * inv_b, -1.0f, 1.0f);
    const float cm = (su + sv + sw) * (1.0f / 3.0f);
    su -= cm;
    sv -= cm;
    *ba_out = su;
    *bb_out = (su + 2.0f * sv) * FOC_INV_SQRT3;
}

static const float g_dt_id_pts[FOC_DT_PTS] = {
    0.32f, 0.21f, 0.10f, -0.10f, -0.21f, -0.32f
};

void foc_dt_start(foc_axis_t *ax)
{
    foc_axis_reset_controllers(ax);
    memset(&ax->dt_cal, 0, sizeof(ax->dt_cal));
}

static bool dt_fit_ols(foc_axis_t *ax)
{
    foc_dt_cal_t *dc = &ax->dt_cal;
    /* Solve 2x2 OLS in single-precision FPU for Vd = Rs * Id + V_dt_phase * basis_d */
    float sii = 0.0f, sib = 0.0f, sbb = 0.0f, siv = 0.0f, sbv = 0.0f;
    for (unsigned i = 0U; i < FOC_DT_PTS; ++i) {
        const float id = dc->meas_id[i];
        const float vd = dc->meas_vd[i];
        const float bd = dc->meas_bd[i];
        sii += id * id;
        sib += id * bd;
        sbb += bd * bd;
        siv += id * vd;
        sbv += bd * vd;
    }
    const float det = sii * sbb - sib * sib;
    if ((det <= 1e-7f) || (dc->vbus_avg < 6.0f)) { return false; }

    const float rs_meas = (sbb * siv - sib * sbv) / det;
    const float v_dt    = (sii * sbv - sib * siv) / det;
    if (!isfinite(rs_meas) || !isfinite(v_dt) || (rs_meas < 0.05f) || (rs_meas > 100.0f)) {
        return false;
    }
    const float dt_ns = foc_clipf(
        (v_dt / (dc->vbus_avg * (float)BSP_PWM_HZ)) * 1.0e9f,
        0.0f, FOC_DT_MAX_NS);

    ax->cfg.dt_comp_ns     = dt_ns;
    ax->cfg.dt_rs_meas_ohm = rs_meas;
    if (ax->cfg.dt_blend_a < 0.005f) {
        ax->cfg.dt_blend_a = FOC_DEF_DT_BLEND_A;
    }
    ax->cfg.dt_en = (dt_ns >= 20.0f) ? 1U : 0U;
    return true;
}

float foc_dt_get_id_ref_20k(const foc_axis_t *ax)
{
    const foc_dt_cal_t *dc = &ax->dt_cal;
    if (dc->pt_idx >= FOC_DT_PTS) { return 0.0f; }
    const float max_i = fminf(foc_clipf(ax->cfg.iq_limit_a, 0.15f, BSP_HARD_IQ_LIM_A) * 0.90f, 0.35f);
    const float scale = (max_i < 0.32f) ? (max_i / 0.32f) : 1.0f;
    return g_dt_id_pts[dc->pt_idx] * scale;
}

void foc_dt_record_20k(foc_axis_t *ax,
                       float iu,
                       float iv,
                       float id,
                       float vd,
                       float sin_e,
                       float cos_e,
                       float vbus,
                       bool *done,
                       bool *failed)
{
    *done   = false;
    *failed = false;

    foc_dt_cal_t *dc = &ax->dt_cal;
    if (dc->pt_idx >= FOC_DT_PTS) { return; }

    /* 120 ms settle (2400 ticks) + 180 ms average (3600 ticks) per current point */
    const uint32_t settle_ticks = BSP_MS_TO_PWM_TICKS(120U);
    const uint32_t total_ticks  = BSP_MS_TO_PWM_TICKS(300U);
    ++dc->ticks;

    if (dc->ticks > settle_ticks) {
        float ba = 0.0f, bb = 0.0f;
        const float blend = (ax->cfg.dt_blend_a >= 0.005f) ? ax->cfg.dt_blend_a : FOC_DEF_DT_BLEND_A;
        calc_deadtime_basis_ab(iu, iv, blend, &ba, &bb);
        const float bd = ba * cos_e + bb * sin_e;
        dc->id_sum   += id;
        dc->vd_sum   += vd;
        dc->bd_sum   += bd;
        dc->vbus_sum += vbus;
        ++dc->cnt;
    }

    if (dc->ticks >= total_ticks) {
        const float inv = (dc->cnt > 0U) ? (1.0f / (float)dc->cnt) : 0.0f;
        dc->meas_id[dc->pt_idx] = dc->id_sum * inv;
        dc->meas_vd[dc->pt_idx] = dc->vd_sum * inv;
        dc->meas_bd[dc->pt_idx] = dc->bd_sum * inv;
        dc->vbus_avg            = dc->vbus_sum * inv;

        dc->ticks    = 0U;
        dc->id_sum   = 0.0f;
        dc->vd_sum   = 0.0f;
        dc->bd_sum   = 0.0f;
        dc->vbus_sum = 0.0f;
        dc->cnt      = 0U;

        ++dc->pt_idx;
        if (dc->pt_idx >= FOC_DT_PTS) {
            if (dt_fit_ols(ax)) {
                dc->ok = 1U;
                *done  = true;
            } else {
                dc->err_code = 1U;
                *failed      = true;
            }
        }
    }
}

void foc_dt_compensate_ab(const foc_config_t *cfg,
                          float iu,
                          float iv,
                          float vbus,
                          float *va,
                          float *vb)
{
    if (!cfg->dt_en || (cfg->dt_comp_ns <= 1.0f) || (vbus <= 6.0f)) { return; }
    float ba = 0.0f, bb = 0.0f;
    const float blend = (cfg->dt_blend_a >= 0.005f) ? cfg->dt_blend_a : FOC_DEF_DT_BLEND_A;
    calc_deadtime_basis_ab(iu, iv, blend, &ba, &bb);
    const float v_phase = vbus * (float)BSP_PWM_HZ * (cfg->dt_comp_ns * 1.0e-9f);
    *va += v_phase * ba;
    *vb += v_phase * bb;
}
