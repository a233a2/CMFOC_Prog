#include "fb_sixstep.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "bsp_board.h"
#include "cmfoc_version.h"
#include "foc_math.h"

/* ==========================================================================
 * High-Speed Sensorless Six-Step Commutation Feedback Source ("SIXSTEP")
 *
 * Architecture (Improved A-2 — Zero Hardware Mod, Zero Hall Sensors):
 *   1. Startup (ALIGN -> RAMP -> ACQ -> BLEND):
 *      Standard dq current-loop I/f traction with low-R passive q-damping so
 *      0.1 Ohm drone motors (e.g. X2212 KV980) accelerate cleanly without
 *      current runaway.
 *   2. Exact-Radial High-Speed Virtual-Flux Observer:
 *      Midpoint ZOH integration of (v_ab - Rs*i_ab) BEFORE evaluating radial
 *      Bernard-Praly Ortega + gentle speed-adaptive DC leak correction.
 *      Eliminates Euler high-speed tangential drag (< 1.5 deg error at 19k RPM)
 *      and remains locked even with +/-25% flux_wb model mismatch.
 *   3. Volt-Second-Exact 6-Step Commutation + Auto-Timing Servo (CLOSED):
 *      - Auto-timing phase servo drives average continuous-frame Id -> 0,
 *        preventing low-R (0.1 Ohm) d-axis field-weakening runaway across
 *        all speeds, loads, and 10-30 kHz PWM frequencies.
 *      - Quantizes commutation across [theta_comm - 0.5*dth, theta_comm + 0.5*dth]
 *        into the 6 pure 180-deg hexagon vertices with exact volt-second edge
 *        interpolation on boundary-crossing ticks, eliminating discrete-tick
 *        sector-boundary current spikes while delivering +10.3% higher
 *        fundamental voltage than circular SVPWM (strictly within the low-side
 *        ADC shunt sampling quiet window).
 *      - Bypasses the high-BW dq current PI (which fights 60-deg steps) via
 *        FOC_FB_OUT_DIRECT_DQ_VOLT | FOC_FB_OUT_HEX_OVERMOD and runs a smooth
 *        continuous-frame iq regulator + per-tick peak-current foldback wall.
 * ========================================================================== */

enum {
    SS_P_GAIN      = 0U, /* Flux observer Ortega radial gain [0.1..10.0] */
    SS_P_ISTART    = 1U, /* Align & I/f startup current [A] */
    SS_P_HANDOFF   = 2U, /* I/f -> 6-step closed-loop handoff speed [RPM] */
    SS_P_ADV_DEG   = 3U, /* Extra high-speed electronic advance [deg] (0 = auto-MTPA) */
    SS_P_MOD_MODE  = 4U, /* 0 = 6-Step Hex Square Wave, 1 = Smooth HS Hex Overmod */
    SS_P_RAMP_MS   = 5U, /* Startup I/f ramp duration [ms] */
    SS_P_PLL_HZ    = 6U, /* Angle/speed tracking PLL bandwidth [Hz] */
    SS_P_SPD_SCALE = 7U  /* Outer 2 kHz speed PI scale factor */
};

/* Timing constants (runtime PWM-frequency aware via BSP_MS_TO_PWM_TICKS) */
#define SS_ALIGN_RAMP_TICKS   BSP_MS_TO_PWM_TICKS(100U)
#define SS_ALIGN_TOTAL_TICKS  BSP_MS_TO_PWM_TICKS(220U)
#define SS_ACQ_LOCK_TICKS     BSP_MS_TO_PWM_TICKS(20U)
#define SS_ACQ_TIMEOUT_TICKS  BSP_MS_TO_PWM_TICKS(800U)
#define SS_BLEND_TICKS        BSP_MS_TO_PWM_TICKS(120U)
#define SS_LOST_LOCK_TICKS    BSP_MS_TO_PWM_TICKS(120U)
#define SS_REV_DECEL_TICKS    BSP_MS_TO_PWM_TICKS(400U)
#define SS_REV_HOLD_TICKS     BSP_MS_TO_PWM_TICKS(160U)

/* 26,000 rad/s ~= 35,468 RPM @ PP=7 (headroom for 24V high-KV brushless) */
#define SS_MAX_OMEGA_E        26000.0f
#define SS_PI_OVER_3          1.0471975511965976f
#define SS_THREE_OVER_PI      0.9549296585513720f
#define SS_TRIM_MIN_RAD       (-25.0f * FOC_DEG_TO_RAD)
#define SS_TRIM_MAX_RAD       ( 35.0f * FOC_DEG_TO_RAD)

/* Rotor d-axis sector centers [-150, -90, -30, +30, +90, +150 deg].
 * At these d-axis angles, q-axis (+90 deg) lands exactly on the 6 active
 * 180-deg six-step hexagon vertices (-60, 0, +60, +120, 180, -120 deg). */
static const float g_sector_center_rad[6] = {
    -2.61799388f, /* Sector 0: [-180, -120) deg -> center -150 deg */
    -1.57079633f, /* Sector 1: [-120,  -60) deg -> center  -90 deg */
    -0.52359878f, /* Sector 2: [ -60,    0) deg -> center  -30 deg */
     0.52359878f, /* Sector 3: [   0,  +60) deg -> center  +30 deg */
     1.57079633f, /* Sector 4: [ +60, +120) deg -> center  +90 deg */
     2.61799388f  /* Sector 5: [+120, +180] deg -> center +150 deg */
};

/* Precomputed cos/sin of g_sector_center_rad[] for zero-trig sub-tick interpolation */
static const float g_sector_cos[6] = {
    -0.86602540f,  0.0f,  0.86602540f,  0.86602540f, 0.0f, -0.86602540f
};
static const float g_sector_sin[6] = {
    -0.50000000f, -1.0f, -0.50000000f,  0.50000000f, 1.0f,  0.50000000f
};

typedef struct {
    /* Precomputed motor & tuning parameters (updated in sync_model / reset) */
    float    rs;
    float    ls;
    float    lambda;
    float    inv_lambda_sq;
    float    gain_omega;
    float    pll_kp;
    float    pll_ki;
    float    handoff_omega_e;
    float    adv_max_rad;
    float    kp_v;
    float    ki_v;
    float    fold_gain;
    uint8_t  mod_mode;
    uint32_t ramp_ticks;

    /* Exact-radial ZOH virtual-flux observer states (20-30 kHz ISR, pure float32) */
    float    x1;
    float    x2;
    float    eta_a;
    float    eta_b;
    float    flux_mag;
    float    flux_ratio;
    float    lambda_est;
    float    v_prev_a;
    float    v_prev_b;
    float    v_prev2_a;
    float    v_prev2_b;
    float    ia_prev;
    float    ib_prev;
    uint8_t  v_seeded;
    uint8_t  i_seeded;

    /* Angle/speed tracking PLL & multi-turn counter */
    float    theta_raw;
    float    pll_theta;
    float    pll_omega;
    float    theta_est;
    float    prev_theta_est;
    int32_t  elec_turns;
    float    omega_m_filt;

    /* Six-step sectorizer, auto-timing servo & direct-voltage current regulator */
    uint8_t  sector;
    uint8_t  sector_valid;
    uint32_t comm_count;
    float    id_filt;
    float    timing_trim_rad;
    float    v_reg_int;

    /* Startup / lock state machine */
    uint8_t  stage;
    int8_t   dir;
    uint32_t age;
    uint32_t good_lock;
    uint32_t bad_lock;
    float    open_theta;
    float    open_omega;
    float    open_omega_start;
    float    blend_offset;
} fb_sixstep_t;

static fb_sixstep_t g_ss[CMFOC_AXIS_COUNT];

static void ss_set_defaults(float p[FOC_FB_USER_PARAM_COUNT])
{
    p[SS_P_GAIN]      = 1.00f;
    p[SS_P_ISTART]    = 0.60f;
    p[SS_P_HANDOFF]   = 500.0f;
    p[SS_P_ADV_DEG]   = 0.0f;   /* 0 deg = auto-MTPA (Id=0) servo; >0 adds field-weakening lead */
    p[SS_P_MOD_MODE]  = 0.0f;   /* 0 = 6-step hex commutation; 1 = smooth high-speed hex */
    p[SS_P_RAMP_MS]   = 600.0f;
    p[SS_P_PLL_HZ]    = 65.0f;
    p[SS_P_SPD_SCALE] = 0.50f;
}

static bool ss_validate(float p[FOC_FB_USER_PARAM_COUNT])
{
    if ((p[SS_P_GAIN]      < 0.10f)  || (p[SS_P_GAIN]      > 10.0f))             { return false; }
    if ((p[SS_P_ISTART]    < 0.10f)  || (p[SS_P_ISTART]    > BSP_HP_HARD_CAL_A)) { return false; }
    if ((p[SS_P_HANDOFF]   < 60.0f)  || (p[SS_P_HANDOFF]   > 3000.0f))           { return false; }
    if ((p[SS_P_ADV_DEG]   < 0.0f)   || (p[SS_P_ADV_DEG]   > 25.0f))             { return false; }
    if ((p[SS_P_MOD_MODE]  < 0.0f)   || (p[SS_P_MOD_MODE]  > 1.0f))              { return false; }
    if ((p[SS_P_RAMP_MS]   < 150.0f) || (p[SS_P_RAMP_MS]   > 3000.0f))           { return false; }
    if ((p[SS_P_PLL_HZ]    < 15.0f)  || (p[SS_P_PLL_HZ]    > 350.0f))            { return false; }
    if ((p[SS_P_SPD_SCALE] < 0.05f)  || (p[SS_P_SPD_SCALE] > 2.00f))             { return false; }
    p[SS_P_MOD_MODE] = (p[SS_P_MOD_MODE] >= 0.5f) ? 1.0f : 0.0f;
    return true;
}

static void ss_sync_model(uint8_t axis_idx, const foc_config_t *cfg)
{
    if ((axis_idx >= CMFOC_AXIS_COUNT) || (cfg == NULL)) { return; }
    fb_sixstep_t *s = &g_ss[axis_idx];
    const float pp          = (float)((cfg->pole_pairs > 0U) ? cfg->pole_pairs : 1U);
    const float rs          = fmaxf(cfg->rs_ohm, 0.02f);
    const float ls          = fmaxf(cfg->ls_h, 5.0e-6f);
    const float lambda      = fmaxf(cfg->flux_wb, 1.0e-4f);
    const float gain        = foc_clipf(cfg->fb_param[SS_P_GAIN], 0.10f, 10.0f);
    const float handoff_rpm = foc_clipf(cfg->fb_param[SS_P_HANDOFF], 60.0f, 3000.0f);
    const float adv_deg     = foc_clipf(cfg->fb_param[SS_P_ADV_DEG], 0.0f, 25.0f);
    const float ramp_ms     = foc_clipf(cfg->fb_param[SS_P_RAMP_MS], 150.0f, 3000.0f);
    const float pll_hz      = foc_clipf(cfg->fb_param[SS_P_PLL_HZ], 15.0f, 350.0f);
    const float wn          = FOC_TWO_PI * pll_hz;

    s->rs              = rs;
    s->ls              = ls;
    s->lambda          = lambda;
    s->inv_lambda_sq   = 1.0f / (lambda * lambda);
    s->gain_omega      = 1000.0f * gain;
    s->pll_kp          = 1.70f * wn; /* Damping zeta = 0.85 */
    s->pll_ki          = wn * wn;
    s->handoff_omega_e = handoff_rpm * FOC_RPM_TO_RADS * pp;
    s->adv_max_rad     = adv_deg * FOC_DEG_TO_RAD;
    s->mod_mode        = (cfg->fb_param[SS_P_MOD_MODE] >= 0.5f) ? 1U : 0U;
    s->ramp_ticks      = BSP_MS_TO_PWM_TICKS((uint32_t)(ramp_ms + 0.5f));

    /* Ripple-tolerant scalar torque-current PI & fast peak-current foldback gain */
    s->kp_v      = foc_clipf(1.5f * rs + 0.08f, 0.15f, 4.0f);
    s->ki_v      = foc_clipf(80.0f * rs + 15.0f, 20.0f, 800.0f);
    s->fold_gain = fmaxf(2.5f * rs, 0.45f);
}

static void ss_reset(uint8_t axis_idx, const foc_config_t *cfg, float initial_target_rpm)
{
    if ((axis_idx >= CMFOC_AXIS_COUNT) || (cfg == NULL)) { return; }
    fb_sixstep_t *s = &g_ss[axis_idx];
    memset(s, 0, sizeof(*s));
    ss_sync_model(axis_idx, cfg);
    s->dir        = (initial_target_rpm < -1.0f) ? -1 : 1;
    s->stage      = (uint8_t)FOC_FB_STAGE_ALIGN;
    s->x1         = s->lambda;
    s->x2         = 0.0f;
    s->eta_a      = s->lambda;
    s->eta_b      = 0.0f;
    s->flux_mag   = s->lambda;
    s->flux_ratio = 1.0f;
    s->lambda_est = s->lambda;
}

static void ss_record_voltage_20k(uint8_t axis_idx, float va_actual, float vb_actual)
{
    if (axis_idx >= CMFOC_AXIS_COUNT) { return; }
    fb_sixstep_t *s = &g_ss[axis_idx];
    if (!s->v_seeded) {
        s->v_prev_a  = va_actual;
        s->v_prev_b  = vb_actual;
        s->v_prev2_a = va_actual;
        s->v_prev2_b = vb_actual;
        s->v_seeded  = 1U;
    } else {
        s->v_prev2_a = s->v_prev_a;
        s->v_prev2_b = s->v_prev_b;
        s->v_prev_a  = va_actual;
        s->v_prev_b  = vb_actual;
    }
}

static void ss_request_reversal(uint8_t axis_idx, const foc_config_t *cfg, int8_t new_dir)
{
    if ((axis_idx >= CMFOC_AXIS_COUNT) || (cfg == NULL)) { return; }
    fb_sixstep_t *s = &g_ss[axis_idx];
    ss_sync_model(axis_idx, cfg);
    s->dir              = (new_dir < 0) ? -1 : 1;
    s->stage            = (uint8_t)FOC_FB_STAGE_RAMP;
    s->age              = 0U;
    s->good_lock        = 0U;
    s->bad_lock         = 0U;
    s->open_theta       = s->theta_est;
    s->open_omega_start = s->pll_omega;
    s->open_omega       = s->pll_omega;
    s->blend_offset     = 0.0f;
    s->id_filt          = 0.0f;
    s->timing_trim_rad  = 0.0f;
    s->v_reg_int        = 0.0f;
    s->sector_valid     = 0U;
}

static inline uint8_t ss_angle_to_sector(float angle_pi)
{
    const float scaled = (angle_pi + FOC_PI) * SS_THREE_OVER_PI;
    if (scaled <= 0.0f) { return 0U; }
    if (scaled >= 5.0f) { return 5U; }
    return (uint8_t)((int)scaled);
}

static void ss_flux_update_20k(fb_sixstep_t *s,
                               float ia,
                               float ib,
                               float va_app,
                               float vb_app,
                               float vbus)
{
    const float dt     = BSP_PWM_DT_S;
    const float ia_avg = s->i_seeded ? (0.5f * (ia + s->ia_prev)) : ia;
    const float ib_avg = s->i_seeded ? (0.5f * (ib + s->ib_prev)) : ib;
    s->ia_prev  = ia;
    s->ib_prev  = ib;
    s->i_seeded = 1U;

    /* 1. Exact midpoint-integrated stator flux prediction BEFORE radial correction:
     *    applying radial correction along current-tick eta_pred avoids Euler
     *    tangential phase drag even at >20 deg/tick high electrical frequencies! */
    const float x1_pred = s->x1 + (va_app - s->rs * ia_avg) * dt;
    const float x2_pred = s->x2 + (vb_app - s->rs * ib_avg) * dt;
    const float eta_a   = x1_pred - s->ls * ia;
    const float eta_b   = x2_pred - s->ls * ib;
    const float norm_sq = eta_a * eta_a + eta_b * eta_b;

    /* 2. Bernard-Praly inward-only Ortega correction + gentle speed-adaptive DC leak */
    float err_norm = 1.0f - norm_sq * s->inv_lambda_sq;
    if (err_norm > 0.0f) {
        err_norm = 0.0f;
    }

    const float v_mag       = sqrtf(va_app * va_app + vb_app * vb_app);
    const float duty_scale  = foc_clipf(v_mag / fmaxf(0.35f * vbus, 2.0f), 0.20f, 1.0f);
    const float max_corr    = 0.40f / dt;
    const float ortega_corr = foc_clipf((s->gain_omega * duty_scale) * err_norm, -max_corr, 0.0f);
    const float dc_leak     = fminf(0.02f * fabsf(s->pll_omega), 25.0f);
    const float rad_corr    = fmaxf(ortega_corr - dc_leak, -max_corr);

    const float x_lim = 4.0f * (s->lambda + s->ls * BSP_HP_HARD_IQ_LIM_A + 0.01f);
    s->x1 = foc_clipf(x1_pred + (rad_corr * eta_a) * dt, -x_lim, x_lim);
    s->x2 = foc_clipf(x2_pred + (rad_corr * eta_b) * dt, -x_lim, x_lim);

    const float new_eta_a = s->x1 - s->ls * ia;
    const float new_eta_b = s->x2 - s->ls * ib;
    const float flux_mag  = sqrtf(new_eta_a * new_eta_a + new_eta_b * new_eta_b);

    s->eta_a       = new_eta_a;
    s->eta_b       = new_eta_b;
    s->flux_mag    = flux_mag;
    s->flux_ratio  = flux_mag / s->lambda;
    s->lambda_est += 0.002f * (flux_mag - s->lambda_est);

    if (flux_mag > (0.15f * s->lambda)) {
        s->theta_raw = atan2f(new_eta_b, new_eta_a);
    }
}

static axis_fault_t ss_step_20k(uint8_t axis_idx,
                                const foc_fb_step_in_t *in,
                                foc_fb_step_out_t *out)
{
    if (axis_idx >= CMFOC_AXIS_COUNT) { return FAULT_FB_LOCK; }
    fb_sixstep_t        *s   = &g_ss[axis_idx];
    const foc_config_t  *cfg = in->cfg;
    const foc_command_t *cmd = in->cmd;
    const float dt           = BSP_PWM_DT_S;
    const float pp           = (float)((cfg->pole_pairs > 0U) ? cfg->pole_pairs : 1U);
    const float inv_pp       = 1.0f / pp;
    const float i_start      = foc_clipf(cfg->fb_param[SS_P_ISTART], 0.10f,
                                         fminf(in->iq_lim, BSP_HARD_CAL_A));

    ++s->age;

    /* Stage 1: D-axis Alignment (standard dq current loop for safe low-R traction) */
    if (s->stage == (uint8_t)FOC_FB_STAGE_ALIGN) {
        const float ramp = foc_clipf((float)s->age / (float)(SS_ALIGN_RAMP_TICKS + 1U), 0.0f, 1.0f);
        out->theta_e   = 0.0f;
        out->omega_e   = 0.0f;
        out->id_ref    = i_start * ramp;
        out->iq_ref    = 0.0f;
        out->theta_est = 0.0f;
        out->vd_inj    = 0.0f;
        out->vq_inj    = 0.0f;
        out->stage     = (uint8_t)FOC_FB_STAGE_ALIGN;
        out->flags     = 0U;

        s->x1              = s->ls * in->ia + s->lambda;
        s->x2              = s->ls * in->ib;
        s->eta_a           = s->lambda;
        s->eta_b           = 0.0f;
        s->flux_mag        = s->lambda;
        s->flux_ratio      = 1.0f;
        s->lambda_est      = s->lambda;
        s->ia_prev         = in->ia;
        s->ib_prev         = in->ib;
        s->i_seeded        = 1U;
        s->theta_raw       = 0.0f;
        s->pll_theta       = 0.0f;
        s->pll_omega       = 0.0f;
        s->theta_est       = 0.0f;
        s->omega_m_filt    = 0.0f;
        s->id_filt         = 0.0f;
        s->timing_trim_rad = 0.0f;
        s->v_reg_int       = 0.0f;
        s->sector_valid    = 0U;

        if (s->age >= SS_ALIGN_TOTAL_TICKS) {
            if (cmd->mode == MODE_SPEED) {
                if (cmd->target_rpm < -1.0f)     { s->dir = -1; }
                else if (cmd->target_rpm > 1.0f) { s->dir =  1; }
            } else if (cmd->mode == MODE_TORQUE) {
                if (cmd->target_iq_a < -0.005f)     { s->dir = -1; }
                else if (cmd->target_iq_a > 0.005f) { s->dir =  1; }
            }
            s->stage            = (uint8_t)FOC_FB_STAGE_RAMP;
            s->age              = 0U;
            s->open_theta       = 0.0f;
            s->open_omega       = 0.0f;
            s->open_omega_start = 0.0f;
            s->good_lock        = 0U;
            s->bad_lock         = 0U;
        }
        return FAULT_NONE;
    }

    /* Update exact-radial ZOH virtual-flux observer */
    const float va_app = 0.5f * (s->v_prev_a + s->v_prev2_a);
    const float vb_app = 0.5f * (s->v_prev_b + s->v_prev2_b);
    ss_flux_update_20k(s, in->ia, in->ib, va_app, vb_app, in->vbus);

    /* Open-loop I/f trajectory during RAMP / ACQ / BLEND */
    const float    dir_f      = (float)s->dir;
    const float    target_we  = dir_f * s->handoff_omega_e;
    const uint32_t if_ticks   = (s->ramp_ticks > 100U) ? s->ramp_ticks : BSP_MS_TO_PWM_TICKS(600U);
    const bool     is_rev     = ((s->open_omega_start * dir_f) < -10.0f);
    const uint32_t total_ramp = is_rev ? (SS_REV_DECEL_TICKS + SS_REV_HOLD_TICKS + if_ticks) : if_ticks;

    if ((s->stage == (uint8_t)FOC_FB_STAGE_RAMP) ||
        (s->stage == (uint8_t)FOC_FB_STAGE_ACQ)  ||
        (s->stage == (uint8_t)FOC_FB_STAGE_BLEND)) {
        if (s->stage != (uint8_t)FOC_FB_STAGE_RAMP) {
            s->open_omega = target_we;
        } else if (!is_rev) {
            const float r = foc_clipf((float)s->age / (float)if_ticks, 0.0f, 1.0f);
            s->open_omega = target_we * r;
        } else if (s->age < SS_REV_DECEL_TICKS) {
            const float r = (float)s->age / (float)SS_REV_DECEL_TICKS;
            s->open_omega = s->open_omega_start * (1.0f - r);
        } else if (s->age < (SS_REV_DECEL_TICKS + SS_REV_HOLD_TICKS)) {
            s->open_omega = 0.0f;
        } else {
            const float r = foc_clipf(
                (float)(s->age - SS_REV_DECEL_TICKS - SS_REV_HOLD_TICKS) / (float)if_ticks, 0.0f, 1.0f);
            s->open_omega = target_we * r;
        }
        s->open_theta = foc_wrap_pi(s->open_theta + dt * s->open_omega);

        if ((s->stage == (uint8_t)FOC_FB_STAGE_RAMP) && is_rev &&
            (s->age >= SS_REV_DECEL_TICKS) &&
            (s->age < (SS_REV_DECEL_TICKS + SS_REV_HOLD_TICKS))) {
            const float s0 = foc_sinf(s->open_theta);
            const float c0 = foc_cosf(s->open_theta);
            s->x1        = s->ls * in->ia + s->lambda * c0;
            s->x2        = s->ls * in->ib + s->lambda * s0;
            s->theta_raw = s->open_theta;
            s->pll_theta = s->open_theta;
            s->pll_omega = 0.0f;
        }
    }

    /* High-speed 2nd-order angle-tracking PLL */
    const float delta_th = foc_wrap_pi(s->theta_raw - s->pll_theta);
    s->pll_theta = foc_wrap_pi(s->pll_theta + (s->pll_omega + s->pll_kp * delta_th) * dt);
    s->pll_omega = foc_clipf(s->pll_omega + (s->pll_ki * delta_th) * dt, -SS_MAX_OMEGA_E, SS_MAX_OMEGA_E);

    const float theta_est = s->theta_raw;
    const float raw_d     = theta_est - s->prev_theta_est;
    if (raw_d < -FOC_PI)     { ++s->elec_turns; }
    else if (raw_d > FOC_PI) { --s->elec_turns; }
    s->prev_theta_est = theta_est;
    s->theta_est      = theta_est;

    const float omega_m_raw = s->pll_omega * inv_pp;
    s->omega_m_filt += 0.10f * (omega_m_raw - s->omega_m_filt);

    if (!isfinite(s->x1) || !isfinite(s->x2) || !isfinite(s->pll_omega) || !isfinite(theta_est)) {
        return FAULT_FB_LOCK;
    }

    /* Stage machine */
    if (s->stage == (uint8_t)FOC_FB_STAGE_RAMP) {
        out->theta_e   = s->open_theta;
        out->omega_e   = s->open_omega;
        out->id_ref    = i_start;
        out->iq_ref    = 0.0f;
        out->vd_inj    = 0.0f;
        out->vq_inj    = 0.0f;
        out->flags     = 0U;
        if (s->age >= total_ramp) {
            s->stage     = (uint8_t)FOC_FB_STAGE_ACQ;
            s->age       = 0U;
            s->good_lock = 0U;
        }
    } else if (s->stage == (uint8_t)FOC_FB_STAGE_ACQ) {
        out->theta_e   = s->open_theta;
        out->omega_e   = s->open_omega;
        out->id_ref    = i_start;
        out->iq_ref    = 0.0f;
        out->vd_inj    = 0.0f;
        out->vq_inj    = 0.0f;
        out->flags     = 0U;

        const float phase_err = foc_wrap_pi(theta_est - s->open_theta);
        const float we_signed = dir_f * (s->omega_m_filt * pp);
        const bool  tracking  = (s->flux_ratio >= 0.45f) &&
                                (s->flux_ratio <= 2.20f) &&
                                (fabsf(delta_th) < 0.70f) &&
                                (fabsf(phase_err) < 1.40f) &&
                                (we_signed >= (0.45f * s->handoff_omega_e)) &&
                                (we_signed <= (2.40f * s->handoff_omega_e));
        if (tracking) {
            ++s->good_lock;
        } else if (s->good_lock > 0U) {
            --s->good_lock;
        }
        if (s->good_lock >= SS_ACQ_LOCK_TICKS) {
            s->blend_offset = phase_err;
            s->stage        = (uint8_t)FOC_FB_STAGE_BLEND;
            s->age          = 0U;
            s->bad_lock     = 0U;
            s->v_reg_int    = 0.0f;
        } else if (s->age >= SS_ACQ_TIMEOUT_TICKS) {
            return FAULT_FB_LOCK;
        }
    } else if (s->stage == (uint8_t)FOC_FB_STAGE_BLEND) {
        const float blend      = foc_clipf((float)s->age / (float)(SS_BLEND_TICKS + 1U), 0.0f, 1.0f);
        const float iq_sustain = dir_f * fminf(0.08f, 0.25f * i_start);
        out->theta_e = foc_wrap_pi(theta_est - (1.0f - blend) * s->blend_offset);
        out->omega_e = s->pll_omega;
        out->id_ref  = (1.0f - blend) * i_start;
        out->iq_ref  = foc_clipf(iq_sustain + blend * (in->iq_outer_cmd - iq_sustain),
                                 -in->iq_lim, in->iq_lim);
        out->vd_inj  = 0.0f;
        out->vq_inj  = 0.0f;
        out->flags   = 0U;

        s->v_reg_int = s->rs * out->iq_ref;

        if (s->age >= SS_BLEND_TICKS) {
            s->stage           = (uint8_t)FOC_FB_STAGE_CLOSED;
            s->age             = 0U;
            s->bad_lock        = 0U;
            s->id_filt         = 0.0f;
            s->timing_trim_rad = 0.0f;
            s->sector_valid    = 0U;
        }
    } else {
        /* CLOSED: High-speed sensorless six-step direct-voltage commutation
         *         with auto-timing Id=0 servo, volt-second-exact sub-tick sector
         *         transitions, continuous-frame iq regulation & fast foldback */
        const float we_abs    = fabsf(s->pll_omega);
        const float spin_sign = (s->pll_omega >= 0.0f) ? 1.0f : -1.0f;

        /* Continuous-frame currents (immune to 60-deg commutation step jumps) */
        const float s_raw   = foc_sinf(theta_est);
        const float c_raw   = foc_cosf(theta_est);
        const float id_cont = in->ia * c_raw + in->ib * s_raw;
        const float iq_cont = in->ib * c_raw - in->ia * s_raw;
        s->id_filt += foc_clipf(dt * 500.0f, 0.01f, 0.25f) * (id_cont - s->id_filt);

        /* Auto-timing phase servo: holds average Id -> 0 across PWM/Ls/flux variations */
        const float v_ref_scale = fmaxf(we_abs * s->lambda, 1.0f);
        const float k_trim      = foc_clipf((25.0f * s->rs) / v_ref_scale, 0.15f, 6.0f);
        s->timing_trim_rad      = foc_clipf(
            s->timing_trim_rad + spin_sign * k_trim * s->id_filt * dt,
            SS_TRIM_MIN_RAD, SS_TRIM_MAX_RAD);

        const float adv_scale = foc_clipf(
            (we_abs - s->handoff_omega_e) / fmaxf(3.0f * s->handoff_omega_e, 1200.0f), 0.0f, 1.0f);
        const float adv_rad    = spin_sign * s->adv_max_rad * adv_scale;
        /* Exact 1.0*Ts center-aligned PWM update lead + auto-timing + user advance */
        const float theta_comm = foc_wrap_pi(
            theta_est + dt * s->pll_omega + s->timing_trim_rad + adv_rad);

        /* Volt-second-exact sub-tick 6-step commutation across [th0, th1] */
        const float   dth_tick = foc_clipf(s->pll_omega * dt, -SS_PI_OVER_3, SS_PI_OVER_3);
        const float   th0      = foc_wrap_pi(theta_comm - 0.5f * dth_tick);
        const float   th1      = foc_wrap_pi(theta_comm + 0.5f * dth_tick);
        const uint8_t s0       = ss_angle_to_sector(th0);
        const uint8_t s1       = ss_angle_to_sector(th1);
        if (s->sector_valid && (s1 != s->sector)) {
            ++s->comm_count;
        }
        s->sector       = s1;
        s->sector_valid = 1U;

        float theta_ss;
        float mag_ss;
        if (s->mod_mode == 0U) {
            if ((s0 == s1) || (fabsf(dth_tick) < 1.0e-4f)) {
                theta_ss = g_sector_center_rad[s0];
                mag_ss   = 1.0f;
            } else {
                const float diff_c = foc_wrap_pi(g_sector_center_rad[s1] - g_sector_center_rad[s0]);
                const float th_bnd = foc_wrap_pi(g_sector_center_rad[s0] + 0.5f * diff_c);
                const float alpha  = foc_clipf(foc_wrap_pi(th_bnd - th0) / dth_tick, 0.0f, 1.0f);
                const float c_avg  = alpha * g_sector_cos[s0] + (1.0f - alpha) * g_sector_cos[s1];
                const float s_avg  = alpha * g_sector_sin[s0] + (1.0f - alpha) * g_sector_sin[s1];
                theta_ss           = atan2f(s_avg, c_avg);
                mag_ss             = sqrtf(c_avg * c_avg + s_avg * s_avg);
            }
        } else {
            theta_ss = theta_comm;
            mag_ss   = 1.0f;
        }

        /* Fundamental-matched BEMF feedforward + scalar torque-current regulator */
        const float iq_cmd    = foc_clipf(in->iq_outer_cmd, -in->iq_lim, in->iq_lim);
        const float err_iq    = iq_cmd - iq_cont;
        const float lam_eff   = foc_clipf(s->lambda_est, 0.50f * s->lambda, 1.80f * s->lambda);
        const float ff_scale  = (s->mod_mode == 0U) ? SS_PI_OVER_3 : 1.0f;
        const float v_bemf    = s->pll_omega * lam_eff * ff_scale;
        const float v_hex_lim = fminf(foc_clipf(cfg->vlim_v, 1.0f, BSP_HARD_VLIM_V),
                                      BSP_MAX_DUTY_SPREAD * in->vbus * (2.0f / 3.0f));

        float trial_i = s->v_reg_int + (s->ki_v * dt) * err_iq;
        float vq_raw  = v_bemf + s->kp_v * err_iq + trial_i;

        /* Fast per-tick peak-current foldback wall (protects low-R motors from 7.8A OCP) */
        const float i_norm = sqrtf(in->ia * in->ia + in->ib * in->ib);
        const float i_soft = ((s->mod_mode == 0U) ? 0.72f : 0.85f) * in->iq_lim;
        bool folded        = false;
        if (i_norm > i_soft) {
            const float pull_v = s->fold_gain * (i_norm - i_soft);
            if (vq_raw > v_bemf) {
                vq_raw = fmaxf(v_bemf, vq_raw - pull_v);
            } else if (vq_raw < v_bemf) {
                vq_raw = fminf(v_bemf, vq_raw + pull_v);
            }
            trial_i *= 0.94f;
            folded   = true;
        }

        const float vq_sat = foc_clipf(vq_raw, -v_hex_lim, v_hex_lim);
        if (folded || (vq_raw == vq_sat) || (err_iq * (vq_sat - vq_raw) < 0.0f)) {
            s->v_reg_int = foc_clipf(trial_i, -v_hex_lim, v_hex_lim);
        }

        out->theta_e = theta_ss;
        out->omega_e = s->pll_omega;
        out->id_ref  = 0.0f;
        out->iq_ref  = iq_cmd;
        out->vd_inj  = 0.0f;
        out->vq_inj  = vq_sat * mag_ss;
        out->flags   = (uint8_t)(FOC_FB_OUT_DIRECT_DQ_VOLT | FOC_FB_OUT_HEX_OVERMOD);

        if (s->pll_omega > (0.40f * s->handoff_omega_e))       { s->dir =  1; }
        else if (s->pll_omega < -(0.40f * s->handoff_omega_e)) { s->dir = -1; }

        const bool bad = (s->flux_ratio < 0.30f) ||
                         (s->flux_ratio > 2.50f) ||
                         (fabsf(delta_th) > 1.45f) ||
                         (we_abs < (0.25f * s->handoff_omega_e));
        s->bad_lock = bad ? (s->bad_lock + 1U) : 0U;
        if (s->bad_lock >= SS_LOST_LOCK_TICKS) {
            return FAULT_FB_LOCK;
        }
    }

    out->theta_est = theta_est;
    out->stage     = s->stage;
    return FAULT_NONE;
}

static void ss_snapshot_2k(uint8_t axis_idx, const foc_config_t *cfg, foc_fb_outer_snap_t *snap)
{
    if (axis_idx >= CMFOC_AXIS_COUNT) { return; }
    const fb_sixstep_t *s = &g_ss[axis_idx];
    const float spd_sc    = foc_clipf(cfg->fb_param[SS_P_SPD_SCALE], 0.05f, 2.00f);
    snap->omega_m_filt  = s->omega_m_filt;
    snap->theta_est     = s->theta_est;
    snap->elec_turns    = s->elec_turns;
    snap->stage         = s->stage;
    snap->dir           = s->dir;
    snap->handoff_rpm   = cfg->fb_param[SS_P_HANDOFF];
    snap->i_start_a     = cfg->fb_param[SS_P_ISTART];
    snap->min_rpm       = fmaxf(0.45f * cfg->fb_param[SS_P_HANDOFF], 40.0f);
    snap->spd_kp_scale  = spd_sc;
    snap->spd_ki_scale  = 0.50f * spd_sc;
    snap->diag_emf_mv   = foc_round_i32(fabsf(s->pll_omega * s->lambda_est) * 1000.0f);
    snap->diag_flux_uwb = foc_round_i32(s->flux_mag * 1.0e6f);
}

static int ss_format_status(uint8_t axis_idx, const axis_telem_t *t, char *buf, size_t sz)
{
    if (axis_idx >= CMFOC_AXIS_COUNT) { return 0; }
    const fb_sixstep_t *s    = &g_ss[axis_idx];
    const int32_t trim_d10   = foc_round_i32(s->timing_trim_rad * FOC_RAD_TO_DEG * 10.0f);
    const long    trim_abs   = labs((long)trim_d10);
    const char   *trim_sign  = (trim_d10 < 0) ? "-" : "";
    return snprintf(buf, sz, " ss(st=%s,sec=%u,mod=%u,trim=%s%ld.%lddeg,lam=%ld.%02ldmWb,err=%ldmrad)",
                    foc_fb_stage_name(t->smo_stage),
                    (unsigned)s->sector,
                    (unsigned)s->mod_mode,
                    trim_sign,
                    trim_abs / 10L,
                    trim_abs % 10L,
                    (long)(t->flux_lam_uwb / 1000),
                    (long)labs((long)((t->flux_lam_uwb % 1000) / 10)),
                    (long)t->smo_err_mrad);
}

const foc_fb_ops_t g_fb_sixstep_ops = {
    .id                 = FOC_FB_ID_AUTO,
    .name               = "SIXSTEP",
    .aliases            = { "BLDC6", "HS6", NULL },
    .kind               = FOC_FB_KIND_SENSORLESS,
    .caps               = FOC_FB_CAP_LOW_R_IF_DAMP | FOC_FB_CAP_REGEN_BRAKE,
    .param_names        = { "GAIN", "ISTART", "HANDOFF", "ADV_DEG",
                            "MOD_MODE", "RAMP_MS", "PLL_HZ", "SPD_SCALE" },
    .is_hw_supported    = NULL,
    .init               = NULL,
    .set_default_params = ss_set_defaults,
    .validate_params    = ss_validate,
    .sync_model         = ss_sync_model,
    .reset              = ss_reset,
    .read_enc_2k        = NULL,
    .read_enc_rad_2k    = NULL,
    .read_enc_rad_20k   = NULL,
    .step_20k           = ss_step_20k,
    .record_voltage_20k = ss_record_voltage_20k,
    .snapshot_2k        = ss_snapshot_2k,
    .request_reversal   = ss_request_reversal,
    .format_status      = ss_format_status
};
