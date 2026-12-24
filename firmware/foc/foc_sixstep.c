#include "foc_sixstep.h"

#include <math.h>
#include <string.h>

#include "bsp_board.h"
#include "foc_feedback.h"
#include "foc_math.h"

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

void foc_sixstep_sync_model(foc_sixstep_t *s, const foc_config_t *cfg)
{
    if ((s == NULL) || (cfg == NULL)) { return; }
    const float pp          = (float)((cfg->pole_pairs > 0U) ? cfg->pole_pairs : 1U);
    const float rs          = fmaxf(cfg->rs_ohm, 0.02f);
    const float ls          = fmaxf(cfg->ls_h, 2.0e-6f);
    const float lambda      = fmaxf(cfg->flux_wb, 1.0e-4f);
    const float gain        = foc_clipf(cfg->ss_gain, 0.10f, 10.0f);
    const float handoff_rpm = foc_clipf(cfg->ss_handoff_rpm, 60.0f, 3000.0f);
    const float adv_deg     = foc_clipf(cfg->ss_adv_deg, 0.0f, 25.0f);
    const uint32_t ramp_ms  = (cfg->ss_ramp_ms < 150U) ? 150U
                            : ((cfg->ss_ramp_ms > 3000U) ? 3000U : (uint32_t)cfg->ss_ramp_ms);
    const float pll_hz      = foc_clipf(cfg->ss_pll_bw_hz, 15.0f, 350.0f);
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
    s->mod_mode        = (cfg->ss_mod_mode != 0U) ? 1U : 0U;
    s->ramp_ticks      = BSP_MS_TO_PWM_TICKS(ramp_ms);

    /* Discrete-time stability-capped torque-current PI & peak-current foldback gain.
     * Capping kp_v <= 0.22 * Ls / dt guarantees >60 deg phase margin even on ultra-low-L
     * high-KV drone motors (e.g. 8 uH @ 25 kHz -> kp_v <= 0.044 ohm). */
    const float dt       = BSP_PWM_DT_S;
    const float wc_ss    = FOC_TWO_PI * 220.0f;
    const float kp_safe  = 0.22f * ls / dt;
    s->kp_v              = foc_clipf(fminf(wc_ss * ls + 0.25f * rs, kp_safe), 0.015f, 4.0f);
    s->ki_v              = foc_clipf(fminf(wc_ss * rs, 0.25f * rs / dt), 15.0f, 800.0f);
    s->fold_gain         = foc_clipf(fminf(fmaxf(2.0f * rs, 0.08f), 0.35f * ls / dt), 0.03f, 2.0f);
}

void foc_sixstep_reset(foc_sixstep_t *s, const foc_config_t *cfg, float initial_target_rpm)
{
    if ((s == NULL) || (cfg == NULL)) { return; }
    memset(s, 0, sizeof(*s));
    foc_sixstep_sync_model(s, cfg);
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

void foc_sixstep_record_voltage_20k(foc_sixstep_t *s, float va_actual, float vb_actual)
{
    if (s == NULL) { return; }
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

void foc_sixstep_request_reversal(foc_sixstep_t *s, const foc_config_t *cfg, int8_t new_dir)
{
    if ((s == NULL) || (cfg == NULL)) { return; }
    foc_sixstep_sync_model(s, cfg);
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

static void ss_flux_update_20k(foc_sixstep_t *s,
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

    /* Exact midpoint-integrated stator flux prediction BEFORE radial correction */
    const float x1_pred = s->x1 + (va_app - s->rs * ia_avg) * dt;
    const float x2_pred = s->x2 + (vb_app - s->rs * ib_avg) * dt;
    const float eta_a   = x1_pred - s->ls * ia;
    const float eta_b   = x2_pred - s->ls * ib;
    const float norm_sq = eta_a * eta_a + eta_b * eta_b;

    /* Bernard-Praly inward-only Ortega correction + gentle speed-adaptive DC leak */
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
        s->theta_raw = foc_atan2f(new_eta_b, new_eta_a);
    }
}

axis_fault_t foc_sixstep_step_20k(foc_sixstep_t *s,
                                  const foc_config_t *cfg,
                                  const foc_command_t *cmd,
                                  float ia,
                                  float ib,
                                  float vbus,
                                  float iq_outer_cmd,
                                  float iq_lim,
                                  float *theta_e_out,
                                  float *omega_e_out,
                                  float *id_ref_out,
                                  float *iq_ref_out,
                                  float *vd_inj_out,
                                  float *vq_inj_out,
                                  uint8_t *flags_out)
{
    const float dt      = BSP_PWM_DT_S;
    const float pp      = (float)((cfg->pole_pairs > 0U) ? cfg->pole_pairs : 1U);
    const float inv_pp  = 1.0f / pp;
    const float i_start = foc_clipf(cfg->ss_i_start_a, 0.10f, fminf(iq_lim, BSP_HARD_CAL_A));

    ++s->age;

    /* Stage 1: D-axis Alignment (standard dq current loop for safe low-R traction) */
    if (s->stage == (uint8_t)FOC_FB_STAGE_ALIGN) {
        const float ramp = foc_clipf((float)s->age / (float)(SS_ALIGN_RAMP_TICKS + 1U), 0.0f, 1.0f);
        *theta_e_out = 0.0f;
        *omega_e_out = 0.0f;
        *id_ref_out  = i_start * ramp;
        *iq_ref_out  = 0.0f;
        *vd_inj_out  = 0.0f;
        *vq_inj_out  = 0.0f;
        *flags_out   = 0U;

        s->x1              = s->ls * ia + s->lambda;
        s->x2              = s->ls * ib;
        s->eta_a           = s->lambda;
        s->eta_b           = 0.0f;
        s->flux_mag        = s->lambda;
        s->flux_ratio      = 1.0f;
        s->lambda_est      = s->lambda;
        s->ia_prev         = ia;
        s->ib_prev         = ib;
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
    ss_flux_update_20k(s, ia, ib, va_app, vb_app, vbus);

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
            s->x1        = s->ls * ia + s->lambda * c0;
            s->x2        = s->ls * ib + s->lambda * s0;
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

    if (s->stage == (uint8_t)FOC_FB_STAGE_RAMP) {
        *theta_e_out = s->open_theta;
        *omega_e_out = s->open_omega;
        *id_ref_out  = i_start;
        *iq_ref_out  = 0.0f;
        *vd_inj_out  = 0.0f;
        *vq_inj_out  = 0.0f;
        *flags_out   = 0U;
        if (s->age >= total_ramp) {
            s->stage     = (uint8_t)FOC_FB_STAGE_ACQ;
            s->age       = 0U;
            s->good_lock = 0U;
        }
    } else if (s->stage == (uint8_t)FOC_FB_STAGE_ACQ) {
        *theta_e_out = s->open_theta;
        *omega_e_out = s->open_omega;
        *id_ref_out  = i_start;
        *iq_ref_out  = 0.0f;
        *vd_inj_out  = 0.0f;
        *vq_inj_out  = 0.0f;
        *flags_out   = 0U;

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
        *theta_e_out = foc_wrap_pi(theta_est - (1.0f - blend) * s->blend_offset);
        *omega_e_out = s->pll_omega;
        *id_ref_out  = (1.0f - blend) * i_start;
        *iq_ref_out  = foc_clipf(iq_sustain + blend * (iq_outer_cmd - iq_sustain), -iq_lim, iq_lim);
        *vd_inj_out  = 0.0f;
        *vq_inj_out  = 0.0f;
        *flags_out   = 0U;

        /* Bumpless handoff: capture actual realized q-axis voltage (including deadtime +
         * resistive drop) right before switching from dq current PI to direct-voltage 6-step. */
        if (s->age >= SS_BLEND_TICKS) {
            const float s_b      = foc_sinf(theta_est);
            const float c_b      = foc_cosf(theta_est);
            const float vq_prev  = s->v_prev_b * c_b - s->v_prev_a * s_b;
            const float lam_eff  = foc_clipf(s->lambda_est, 0.50f * s->lambda, 1.80f * s->lambda);
            const float ff_scale = (s->mod_mode == 0U) ? SS_PI_OVER_3 : 1.0f;
            const float v_bemf0  = s->pll_omega * lam_eff * ff_scale;
            s->v_reg_int         = foc_clipf(vq_prev - v_bemf0, -3.0f, 3.0f);
            s->stage             = (uint8_t)FOC_FB_STAGE_CLOSED;
            s->age               = 0U;
            s->bad_lock          = 0U;
            s->id_filt           = 0.0f;
            s->timing_trim_rad   = 0.0f;
            s->sector_valid      = 0U;
        }
    } else {
        /* CLOSED: High-speed sensorless six-step direct-voltage commutation */
        const float we_abs    = fabsf(s->pll_omega);
        const float spin_sign = (s->pll_omega >= 0.0f) ? 1.0f : -1.0f;

        const float s_raw   = foc_sinf(theta_est);
        const float c_raw   = foc_cosf(theta_est);
        const float id_cont = ia * c_raw + ib * s_raw;
        const float iq_cont = ib * c_raw - ia * s_raw;
        s->id_filt += foc_clipf(dt * 500.0f, 0.01f, 0.25f) * (id_cont - s->id_filt);

        /* Auto-timing phase servo: holds average Id -> 0 across PWM/Ls/flux variations (~12 Hz BW).
         * When user explicitly enables field-weakening phase advance (adv_deg > 0), hold the
         * calibrated zero-Id trim once adv_rad engages so advance genuinely boosts top speed. */
        const float iq_cmd      = foc_clipf(iq_outer_cmd, -iq_lim, iq_lim);
        const float lam_eff     = foc_clipf(s->lambda_est, 0.50f * s->lambda, 1.80f * s->lambda);
        const float v_ref_scale = fmaxf(we_abs * lam_eff, 0.8f);
        const float adv_scale   = foc_clipf(
            (we_abs - s->handoff_omega_e) / fmaxf(3.0f * s->handoff_omega_e, 1200.0f), 0.0f, 1.0f);
        const float adv_rad     = spin_sign * s->adv_max_rad * adv_scale;

        if ((s->adv_max_rad < 0.005f) || (adv_scale < 0.05f)) {
            const float k_trim = foc_clipf((75.0f * s->rs) / v_ref_scale, 0.35f, 12.0f);
            s->timing_trim_rad = foc_clipf(
                s->timing_trim_rad + spin_sign * k_trim * s->id_filt * dt,
                SS_TRIM_MIN_RAD, SS_TRIM_MAX_RAD);
        }

        /* In pure 6-step (vd=0), fold analytical -we*Ls*iq decoupling directly into commutation phase */
        const float dec_rad    = (s->mod_mode == 0U)
                               ? (spin_sign * foc_clipf((s->pll_omega * s->ls * iq_cmd) / v_ref_scale,
                                                        -0.30f, 0.30f))
                               : 0.0f;
        const float theta_comm = foc_wrap_pi(
            theta_est + dt * s->pll_omega + s->timing_trim_rad + adv_rad + dec_rad);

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
                /* Zero-atan2f / zero-sqrtf chord interpolation along hexagon edge */
                const float diff_c = foc_wrap_pi(g_sector_center_rad[s1] - g_sector_center_rad[s0]);
                const float th_bnd = foc_wrap_pi(g_sector_center_rad[s0] + 0.5f * diff_c);
                const float alpha  = foc_clipf(foc_wrap_pi(th_bnd - th0) / dth_tick, 0.0f, 1.0f);
                theta_ss           = foc_wrap_pi(g_sector_center_rad[s0] + (1.0f - alpha) * diff_c);
                mag_ss             = 1.0f - 0.5359f * alpha * (1.0f - alpha);
            }
        } else {
            theta_ss = theta_comm;
            mag_ss   = 1.0f;
        }

        const float err_iq    = iq_cmd - iq_cont;
        const float ff_scale  = (s->mod_mode == 0U) ? SS_PI_OVER_3 : 1.0f;
        const float v_bemf    = s->pll_omega * lam_eff * ff_scale;
        const float v_hex_lim = fminf(foc_clipf(cfg->vlim_v, 1.0f, BSP_HARD_VLIM_V),
                                      BSP_MAX_DUTY_SPREAD * vbus * (2.0f / 3.0f));

        float trial_i = s->v_reg_int + (s->ki_v * dt) * err_iq;
        float vq_raw  = v_bemf + s->kp_v * err_iq + trial_i;

        /* Fast per-tick peak-current foldback wall (sits above iq_lim so normal
         * full-iq_lim acceleration never fights the regulator, while real overcurrent
         * spikes are clamped smoothly well before hardware OCP). */
        const float ocp_cap   = 0.85f * ((float)BSP_HARD_OCP_MA * 0.001f);
        const float i_soft    = fminf(fmaxf(1.15f * iq_lim, iq_lim + 0.50f), ocp_cap);
        const float i_norm_sq = ia * ia + ib * ib;
        bool folded           = false;
        if (i_norm_sq > (i_soft * i_soft)) {
            const float pull_v = s->fold_gain * (sqrtf(i_norm_sq) - i_soft);
            if (vq_raw > v_bemf) {
                vq_raw = fmaxf(v_bemf, vq_raw - pull_v);
            } else if (vq_raw < v_bemf) {
                vq_raw = fminf(v_bemf, vq_raw + pull_v);
            }
            folded = true;
        }

        const float v_int_lim = fminf(v_hex_lim, fmaxf(2.0f * s->rs * iq_lim + 1.5f, 2.5f));
        const float vq_sat    = foc_clipf(vq_raw, -v_hex_lim, v_hex_lim);
        if (!folded && ((vq_raw == vq_sat) || (err_iq * (vq_sat - vq_raw) > 0.0f))) {
            s->v_reg_int = foc_clipf(trial_i, -v_int_lim, v_int_lim);
        }

        /* Active IMC-safe d-axis damping + cross-coupling decoupling in mod=1 (smooth-to-hex).
         * Keeps Id tightly damped on ultra-low-L motors (e.g. 8 uH) during fast ramps while
         * hexagonal voltage clipping naturally enters 180-deg 6-step overmodulation at top speed. */
        float vd_cmd = 0.0f;
        if (s->mod_mode != 0U) {
            vd_cmd = foc_clipf(-s->kp_v * id_cont - s->pll_omega * s->ls * iq_cmd,
                               -0.45f * v_hex_lim, 0.45f * v_hex_lim);
        }

        *theta_e_out = theta_ss;
        *omega_e_out = s->pll_omega;
        *id_ref_out  = 0.0f;
        *iq_ref_out  = iq_cmd;
        *vd_inj_out  = vd_cmd;
        *vq_inj_out  = vq_sat * mag_ss;
        *flags_out   = (uint8_t)(FOC_FB_OUT_DIRECT_DQ_VOLT | FOC_FB_OUT_HEX_OVERMOD);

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

    return FAULT_NONE;
}
