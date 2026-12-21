#include "fb_template_sensorless.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "bsp_board.h"
#include "cmfoc_version.h"
#include "foc_math.h"

/* ==========================================================================
 * CMFOC Reference Template: Custom 20 kHz Sensorless Observer / Estimator
 *
 * Demonstrates EVERY callback & real-time rule for a custom sensorless
 * feedback source:
 *   - Static per-axis state array [CMFOC_AXIS_COUNT] (zero malloc, dual-axis safe)
 *   - Uses cfg->fb_param[0..7] with human-readable param_names & validation
 *   - Precomputes expensive model constants in sync_model() (NOT in 20 kHz ISR!)
 *   - Pure single-precision float32 arithmetic in step_20k() (NO double!)
 *   - Dynamic PWM frequency awareness via BSP_PWM_DT_S / BSP_PWM_HZ
 *   - Exact int32 multi-turn electrical counter (no float32 angle drift)
 *   - Optional carrier injection hook (out->vd_inj / out->vq_inj) for HFI
 *   - Shadow angle error vs physical encoder automatically computed by foc_axis.c
 *
 * NOTE: Replace the placeholder active-flux/Luenberger equations in step_20k()
 *       with your own algorithm!
 * ========================================================================== */

/* Map cfg->fb_param[] indices cleanly */
enum {
    TPL_P_GAIN        = 0U, /* Observer correction gain */
    TPL_P_ISTART_A    = 1U, /* Align & I/f startup current [A] */
    TPL_P_HANDOFF_RPM = 2U, /* I/f -> closed-loop handoff speed [RPM] */
    TPL_P_PLL_BW_HZ   = 3U  /* Angle-tracking PLL bandwidth [Hz] */
};

typedef struct {
    /* Precomputed coefficients (updated in sync_model / reset) */
    float   rs;
    float   ls;
    float   lambda;
    float   gain;
    float   pll_kp;
    float   pll_ki;
    float   handoff_omega_e;

    /* Estimator states (20 kHz ISR domain, pure float32) */
    float   psi_a;
    float   psi_b;
    float   v_prev_a;
    float   v_prev_b;
    float   pll_theta;
    float   pll_omega;
    float   theta_est;
    float   omega_m_filt;
    int32_t elec_turns;
    float   prev_theta_est;

    /* Startup state machine */
    uint8_t  stage;
    int8_t   dir;
    uint32_t age;
    float    open_theta;
    float    open_omega;
} tpl_sl_state_t;

static tpl_sl_state_t g_tpl_sl[CMFOC_AXIS_COUNT];

static void tpl_set_defaults(float p[FOC_FB_USER_PARAM_COUNT])
{
    p[TPL_P_GAIN]        = 1.00f;
    p[TPL_P_ISTART_A]    = 0.28f;
    p[TPL_P_HANDOFF_RPM] = 150.0f;
    p[TPL_P_PLL_BW_HZ]   = 35.0f;
}

static bool tpl_validate(float p[FOC_FB_USER_PARAM_COUNT])
{
    if ((p[TPL_P_GAIN]        < 0.05f) || (p[TPL_P_GAIN]        > 20.0f))          { return false; }
    if ((p[TPL_P_ISTART_A]    < 0.10f) || (p[TPL_P_ISTART_A]    > BSP_HP_HARD_CAL_A)) { return false; }
    if ((p[TPL_P_HANDOFF_RPM] < 30.0f) || (p[TPL_P_HANDOFF_RPM] > 1500.0f))        { return false; }
    if ((p[TPL_P_PLL_BW_HZ]   < 5.0f)  || (p[TPL_P_PLL_BW_HZ]   > 300.0f))         { return false; }
    return true;
}

static void tpl_sync_model(uint8_t axis_idx, const foc_config_t *cfg)
{
    if (axis_idx >= CMFOC_AXIS_COUNT) { return; }
    tpl_sl_state_t *st = &g_tpl_sl[axis_idx];
    const float pp = (float)((cfg->pole_pairs > 0U) ? cfg->pole_pairs : 1U);
    st->rs     = fmaxf(cfg->rs_ohm, 0.01f);
    st->ls     = fmaxf(cfg->ls_h, 1.0e-6f);
    st->lambda = fmaxf(cfg->flux_wb, 1.0e-4f);
    st->gain   = foc_clipf(cfg->fb_param[TPL_P_GAIN], 0.05f, 20.0f);

    const float wn = FOC_TWO_PI * foc_clipf(cfg->fb_param[TPL_P_PLL_BW_HZ], 5.0f, 300.0f);
    st->pll_kp = 1.41421356f * wn; /* Critically/Butterworth damped zeta = 0.707 */
    st->pll_ki = wn * wn;
    st->handoff_omega_e = foc_clipf(cfg->fb_param[TPL_P_HANDOFF_RPM], 30.0f, 1500.0f) *
                          FOC_RPM_TO_RADS * pp;
}

static void tpl_reset(uint8_t axis_idx, const foc_config_t *cfg, float initial_target_rpm)
{
    if (axis_idx >= CMFOC_AXIS_COUNT) { return; }
    tpl_sl_state_t *st = &g_tpl_sl[axis_idx];
    memset(st, 0, sizeof(*st));
    tpl_sync_model(axis_idx, cfg);
    st->dir   = (initial_target_rpm < -1.0f) ? -1 : 1;
    st->stage = (uint8_t)FOC_FB_STAGE_ALIGN;
    st->psi_a = st->lambda;
    st->psi_b = 0.0f;
}

static void tpl_record_voltage_20k(uint8_t axis_idx, float va_actual, float vb_actual)
{
    if (axis_idx >= CMFOC_AXIS_COUNT) { return; }
    g_tpl_sl[axis_idx].v_prev_a = va_actual;
    g_tpl_sl[axis_idx].v_prev_b = vb_actual;
}

static axis_fault_t tpl_step_20k(uint8_t axis_idx,
                                 const foc_fb_step_in_t *in,
                                 foc_fb_step_out_t *out)
{
    tpl_sl_state_t *st = &g_tpl_sl[axis_idx];
    const foc_config_t *cfg = in->cfg;
    const float dt = BSP_PWM_DT_S;
    const float pp = (float)((cfg->pole_pairs > 0U) ? cfg->pole_pairs : 1U);
    const float i_start = foc_clipf(cfg->fb_param[TPL_P_ISTART_A], 0.10f, in->iq_lim);

    /* 1. Observer update (simple leaky flux-linkage integrator placeholder —
     *    replace this block with your own EKF / HFI / MRAS / ESO equations!) */
    const float emf_a = st->v_prev_a - st->rs * in->ia;
    const float emf_b = st->v_prev_b - st->rs * in->ib;
    const float eta_a = st->psi_a - st->ls * in->ia;
    const float eta_b = st->psi_b - st->ls * in->ib;
    const float inv_lam2 = 1.0f / (st->lambda * st->lambda);
    const float err_r = fminf(0.0f, 1.0f - (eta_a * eta_a + eta_b * eta_b) * inv_lam2);
    const float corr = fminf(500.0f * st->gain * (-err_r), 0.35f / dt);
    st->psi_a += dt * (emf_a - corr * eta_a);
    st->psi_b += dt * (emf_b - corr * eta_b);

    const float th_raw = atan2f(eta_b, eta_a);
    const float th_err = foc_wrap_pi(th_raw - st->pll_theta);
    st->pll_omega = foc_clipf(st->pll_omega + (st->pll_ki * dt) * th_err, -30000.0f, 30000.0f);
    st->pll_theta = foc_wrap_pi(st->pll_theta + (st->pll_omega + st->pll_kp * th_err) * dt);
    st->theta_est = st->pll_theta;

    /* Track exact multi-turn electrical wraps (zero double in ISR!) */
    const float dth = foc_wrap_pi(st->theta_est - st->prev_theta_est);
    if ((st->prev_theta_est > 1.5f) && (st->theta_est < -1.5f))      { ++st->elec_turns; }
    else if ((st->prev_theta_est < -1.5f) && (st->theta_est > 1.5f)) { --st->elec_turns; }
    (void)dth;
    st->prev_theta_est = st->theta_est;

    /* Filtered mechanical speed for 2 kHz outer loop */
    const float omega_m = st->pll_omega / pp;
    st->omega_m_filt += (dt * 120.0f) * (omega_m - st->omega_m_filt);

    /* 2. Minimal Align -> I/f Ramp -> Closed-Loop state machine */
    ++st->age;
    if (st->stage == (uint8_t)FOC_FB_STAGE_ALIGN) {
        const uint32_t align_ticks = BSP_MS_TO_PWM_TICKS(300U);
        out->theta_e = 0.0f;
        out->omega_e = 0.0f;
        out->id_ref  = i_start * fminf((float)st->age / (float)(align_ticks / 2U + 1U), 1.0f);
        out->iq_ref  = 0.0f;
        if (st->age >= align_ticks) {
            st->stage      = (uint8_t)FOC_FB_STAGE_RAMP;
            st->age        = 0U;
            st->open_theta = 0.0f;
            st->open_omega = 0.0f;
        }
    } else if (st->stage == (uint8_t)FOC_FB_STAGE_RAMP) {
        const uint32_t ramp_ticks = BSP_MS_TO_PWM_TICKS(700U);
        const float frac = fminf((float)st->age / (float)ramp_ticks, 1.0f);
        st->open_omega = (float)st->dir * st->handoff_omega_e * frac;
        st->open_theta = foc_wrap_pi(st->open_theta + st->open_omega * dt);
        out->theta_e   = st->open_theta;
        out->omega_e   = st->open_omega;
        out->id_ref    = i_start;
        out->iq_ref    = 0.0f;
        if (st->age >= ramp_ticks) {
            st->stage = (uint8_t)FOC_FB_STAGE_CLOSED;
            st->age   = 0U;
        }
    } else {
        out->theta_e = st->theta_est;
        out->omega_e = st->pll_omega;
        out->id_ref  = 0.0f;
        out->iq_ref  = foc_clipf(in->iq_outer_cmd, -in->iq_lim, in->iq_lim);
    }

    out->theta_est = st->theta_est;
    out->vd_inj    = 0.0f; /* Set non-zero here for pulsating HFI voltage injection! */
    out->vq_inj    = 0.0f;
    out->stage     = st->stage;
    return FAULT_NONE;
}

static void tpl_snapshot_2k(uint8_t axis_idx, const foc_config_t *cfg, foc_fb_outer_snap_t *snap)
{
    const tpl_sl_state_t *st = &g_tpl_sl[axis_idx];
    snap->omega_m_filt  = st->omega_m_filt;
    snap->theta_est     = st->theta_est;
    snap->elec_turns    = st->elec_turns;
    snap->stage         = st->stage;
    snap->dir           = st->dir;
    snap->handoff_rpm   = cfg->fb_param[TPL_P_HANDOFF_RPM];
    snap->i_start_a     = cfg->fb_param[TPL_P_ISTART_A];
    snap->min_rpm       = fmaxf(0.45f * cfg->fb_param[TPL_P_HANDOFF_RPM], 25.0f);
    snap->spd_kp_scale  = 0.60f;
    snap->spd_ki_scale  = 0.25f;
    snap->diag_emf_mv   = 0;
    snap->diag_flux_uwb = 0;
}

static void tpl_request_reversal(uint8_t axis_idx, const foc_config_t *cfg, int8_t new_dir)
{
    tpl_reset(axis_idx, cfg, (new_dir < 0) ? -100.0f : 100.0f);
}

static int tpl_format_status(uint8_t axis_idx, const axis_telem_t *t, char *buf, size_t sz)
{
    (void)axis_idx;
    return snprintf(buf, sz, " tpl(st=%s,err=%ldmrad)",
                    foc_fb_stage_name(t->smo_stage), (long)t->smo_err_mrad);
}

const foc_fb_ops_t g_fb_template_sensorless_ops = {
    .id                 = FOC_FB_ID_AUTO,
    .name               = "TPL_SL",
    .aliases            = { "TEMPLATE_SL", NULL, NULL },
    .kind               = FOC_FB_KIND_SENSORLESS,
    .caps               = FOC_FB_CAP_LOW_R_IF_DAMP | FOC_FB_CAP_REGEN_BRAKE,
    .param_names        = { "GAIN", "ISTART", "HANDOFF", "PLL_HZ", NULL, NULL, NULL, NULL },
    .is_hw_supported    = NULL,
    .init               = NULL,
    .set_default_params = tpl_set_defaults,
    .validate_params    = tpl_validate,
    .sync_model         = tpl_sync_model,
    .reset              = tpl_reset,
    .read_enc_2k        = NULL,
    .step_20k           = tpl_step_20k,
    .record_voltage_20k = tpl_record_voltage_20k,
    .snapshot_2k        = tpl_snapshot_2k,
    .request_reversal   = tpl_request_reversal,
    .format_status      = tpl_format_status
};
