#include "foc_flux_obs.h"

#include <math.h>
#include <string.h>

#include "bsp_board.h"
#include "foc_math.h"

/* Startup & lock timing constants (runtime PWM-frequency aware) */
#define FLUX_ALIGN_RAMP_TICKS   BSP_MS_TO_PWM_TICKS(150U)
#define FLUX_ALIGN_TOTAL_TICKS  BSP_MS_TO_PWM_TICKS(300U)
#define FLUX_ACQ_LOCK_TICKS     BSP_MS_TO_PWM_TICKS(25U)
#define FLUX_ACQ_TIMEOUT_TICKS  BSP_MS_TO_PWM_TICKS(800U)
#define FLUX_BLEND_TICKS        BSP_MS_TO_PWM_TICKS(180U)
#define FLUX_LOST_LOCK_TICKS    BSP_MS_TO_PWM_TICKS(120U)

#define FLUX_MAX_OMEGA_E        15000.0f /* ~20460 RPM @ PP=7 (20 kHz PWM electrical ceiling) */

const char *foc_flux_obs_stage_name(uint32_t stage)
{
    static const char *const names[] = {
        "IDLE", "ALIGN", "RAMP", "ACQ", "BLEND", "CLOSED"
    };
    return (stage < (sizeof(names) / sizeof(names[0]))) ? names[stage] : "?";
}

void foc_flux_obs_sync_model(foc_flux_obs_t *f, const foc_config_t *cfg)
{
    const float rs          = fmaxf(cfg->rs_ohm, 0.02f);
    const float ls          = fmaxf(cfg->ls_h, 1.0e-5f);
    const float pp          = (float)((cfg->pole_pairs > 0U) ? cfg->pole_pairs : 1U);
    const float lambda      = fmaxf(cfg->flux_wb, 1.0e-4f);
    const float gain        = foc_clipf(cfg->flux_gain, 0.10f, 10.0f);
    const float gain_slow   = foc_clipf(cfg->flux_gain_slow, 0.05f, 1.0f);
    const float handoff_rpm = foc_clipf(cfg->flux_handoff_rpm, 30.0f, 1500.0f);

    f->rs              = rs;
    f->ls              = ls;
    f->lambda          = lambda;
    f->inv_lambda_sq   = 1.0f / (lambda * lambda);
    /* VESC Ortega normalization: gamma_full = 2000 * gain / lambda^2
     * => gamma_half * lambda^2 = 1000 * gain [rad/s] (O(1) dimensionless arithmetic!) */
    f->gain_omega      = 1000.0f * gain;
    f->gain_slow       = gain_slow;
    f->handoff_omega_e = handoff_rpm * FOC_RPM_TO_RADS * pp;
}

void foc_flux_obs_reset(foc_flux_obs_t *f, const foc_config_t *cfg, float initial_target_rpm)
{
    memset(f, 0, sizeof(*f));
    foc_flux_obs_sync_model(f, cfg);
    f->dir        = (initial_target_rpm < -1.0f) ? -1 : 1;
    f->stage      = (uint8_t)FLUX_ALIGN;
    f->x1         = f->lambda;
    f->x2         = 0.0f;
    f->eta_a      = f->lambda;
    f->eta_b      = 0.0f;
    f->flux_mag   = f->lambda;
    f->flux_ratio = 1.0f;
    f->lambda_est = f->lambda;
}

void foc_flux_obs_request_reversal(foc_flux_obs_t *f, const foc_config_t *cfg, int8_t new_dir)
{
    foc_flux_obs_sync_model(f, cfg);
    f->dir                = (new_dir < 0) ? -1 : 1;
    /* Bumpless I/f trajectory through zero speed from current angle & velocity */
    f->stage              = (uint8_t)FLUX_RAMP;
    f->age                = 0U;
    f->good_lock          = 0U;
    f->bad_lock           = 0U;
    f->open_theta         = f->theta_est;
    f->open_omega_start   = f->pll_omega;
    f->open_omega         = f->pll_omega;
    f->blend_offset       = 0.0f;
    f->blend_seeded_outer = 0U;
}

void foc_flux_obs_record_voltage_20k(foc_flux_obs_t *f, float va_actual, float vb_actual)
{
    if (!f->v_seeded) {
        f->v_prev_a  = va_actual;
        f->v_prev_b  = vb_actual;
        f->v_prev2_a = va_actual;
        f->v_prev2_b = vb_actual;
        f->v_seeded  = 1U;
    } else {
        f->v_prev2_a = f->v_prev_a;
        f->v_prev2_b = f->v_prev_b;
        f->v_prev_a  = va_actual;
        f->v_prev_b  = vb_actual;
    }
}

static void flux_observe_update_20k(foc_flux_obs_t *f,
                                    float ia,
                                    float ib,
                                    float va_app,
                                    float vb_app,
                                    float vbus)
{
    const float dt      = BSP_PWM_DT_S;
    const float l_ia    = f->ls * ia;
    const float l_ib    = f->ls * ib;
    const float eta_a   = f->x1 - l_ia;
    const float eta_b   = f->x2 - l_ib;
    const float norm_sq = eta_a * eta_a + eta_b * eta_b;

    /* VESC Ortega (FOC_OBSERVER_ORTEGA_ORIGINAL) with Bernard & Praly (2019)
     * global-convergence clamp: keep err_norm <= 0 so radial correction only pulls
     * inward onto the lambda circle, eliminating spurious opposite-sign equilibria. */
    float err_norm = 1.0f - norm_sq * f->inv_lambda_sq;
    if (err_norm > 0.0f) {
        err_norm = 0.0f;
    }

    /* VESC duty/voltage adaptive gain scaling: lower gain at low duty to suppress
     * ADC/deadtime noise, full gain at speed for crisp transient tracking. */
    const float v_mag      = sqrtf(va_app * va_app + vb_app * vb_app);
    const float duty_scale = foc_clipf(v_mag / fmaxf(0.35f * vbus, 2.0f), f->gain_slow, 1.0f);
    const float max_corr   = 0.45f / dt; /* Unconditional discrete Euler stability cap */
    const float corr       = foc_clipf((f->gain_omega * duty_scale) * err_norm, -max_corr, 0.0f);

    const float x1_dot = va_app - f->rs * ia + corr * eta_a;
    const float x2_dot = vb_app - f->rs * ib + corr * eta_b;

    const float x_lim = 4.0f * (f->lambda + f->ls * BSP_HP_HARD_IQ_LIM_A + 0.01f);
    f->x1 = foc_clipf(f->x1 + x1_dot * dt, -x_lim, x_lim);
    f->x2 = foc_clipf(f->x2 + x2_dot * dt, -x_lim, x_lim);

    const float new_eta_a = f->x1 - l_ia;
    const float new_eta_b = f->x2 - l_ib;
    const float flux_mag  = sqrtf(new_eta_a * new_eta_a + new_eta_b * new_eta_b);

    f->eta_a      = new_eta_a;
    f->eta_b      = new_eta_b;
    f->flux_mag   = flux_mag;
    f->flux_ratio = flux_mag / f->lambda;
    f->lambda_est += 0.002f * (flux_mag - f->lambda_est);

    if (flux_mag > (0.15f * f->lambda)) {
        f->theta_raw = atan2f(new_eta_b, new_eta_a);
    }
}

axis_fault_t foc_flux_obs_step_20k(foc_flux_obs_t *f,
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
                                   float *iq_ref_out)
{
    const float dt      = BSP_PWM_DT_S;
    const float pp      = (float)((cfg->pole_pairs > 0U) ? cfg->pole_pairs : 1U);
    const float inv_pp  = 1.0f / pp;
    const float i_start = foc_clipf(cfg->flux_i_start_a, 0.10f, fminf(iq_lim, BSP_HARD_CAL_A));
    const float pll_wn  = FOC_TWO_PI * foc_clipf(cfg->flux_pll_bw_hz, 10.0f, 300.0f);
    const float pll_kp  = 1.70f * pll_wn; /* zeta = 0.85 */
    const float pll_ki  = pll_wn * pll_wn;

    ++f->age;

    /* Stage 1: D-axis Alignment (hold rotor cleanly at theta=0 and seed exact PM flux vector) */
    if (f->stage == (uint8_t)FLUX_ALIGN) {
        const float ramp = foc_clipf((float)f->age / (float)FLUX_ALIGN_RAMP_TICKS, 0.0f, 1.0f);
        *id_ref_out  = i_start * ramp;
        *iq_ref_out  = 0.0f;
        *theta_e_out = 0.0f;
        *omega_e_out = 0.0f;

        /* Pre-seed stator flux x = Ls * i + lambda * [cos(0), sin(0)] so observer starts locked */
        f->x1           = f->ls * ia + f->lambda;
        f->x2           = f->ls * ib;
        f->eta_a        = f->lambda;
        f->eta_b        = 0.0f;
        f->flux_mag     = f->lambda;
        f->flux_ratio   = 1.0f;
        f->lambda_est   = f->lambda;
        f->theta_raw    = 0.0f;
        f->pll_theta    = 0.0f;
        f->pll_omega    = 0.0f;
        f->theta_est    = 0.0f;
        f->omega_m_filt = 0.0f;

        if (f->age >= FLUX_ALIGN_TOTAL_TICKS) {
            if (cmd->mode == MODE_SPEED) {
                if (cmd->target_rpm < -1.0f)     { f->dir = -1; }
                else if (cmd->target_rpm > 1.0f) { f->dir =  1; }
            } else if (cmd->mode == MODE_TORQUE) {
                if (cmd->target_iq_a < -0.005f)     { f->dir = -1; }
                else if (cmd->target_iq_a > 0.005f) { f->dir =  1; }
            }
            f->stage            = (uint8_t)FLUX_RAMP;
            f->age              = 0U;
            f->open_theta       = 0.0f;
            f->open_omega       = 0.0f;
            f->open_omega_start = 0.0f;
            f->good_lock        = 0U;
            f->bad_lock         = 0U;
        }
        return FAULT_NONE;
    }

    /* Update stationary-frame VESC Ortega nonlinear flux observer using ZOH-averaged voltages */
    const float va_app = 0.5f * (f->v_prev_a + f->v_prev2_a);
    const float vb_app = 0.5f * (f->v_prev_b + f->v_prev2_b);
    flux_observe_update_20k(f, ia, ib, va_app, vb_app, vbus);

    /* Open-loop rotating I/f trajectory during RAMP / ACQ / BLEND */
    const float    dir_f      = (float)f->dir;
    const float    target_we  = dir_f * f->handoff_omega_e;
    const float    dyn_ms     = foc_clipf((f->handoff_omega_e / (45.0f * FOC_TWO_PI)) * 1000.0f, 500.0f, 3000.0f);
    const uint32_t if_ticks   = (uint32_t)(dyn_ms * (float)(BSP_PWM_HZ / 1000U));
    const bool     is_rev     = ((f->open_omega_start * dir_f) < -10.0f);
    const uint32_t rev_dec    = BSP_MS_TO_PWM_TICKS(400U);
    const uint32_t rev_hld    = BSP_MS_TO_PWM_TICKS(180U);
    const uint32_t ramp_ticks = is_rev ? (rev_dec + rev_hld + if_ticks) : if_ticks;

    if ((f->stage == (uint8_t)FLUX_RAMP) || (f->stage == (uint8_t)FLUX_ACQ) ||
        (f->stage == (uint8_t)FLUX_BLEND)) {
        if (f->stage != (uint8_t)FLUX_RAMP) {
            f->open_omega = target_we;
        } else if (!is_rev) {
            const float ramp = foc_clipf((float)f->age / (float)if_ticks, 0.0f, 1.0f);
            f->open_omega = target_we * ramp;
        } else if (f->age < rev_dec) {
            const float r = (float)f->age / (float)rev_dec;
            f->open_omega = f->open_omega_start * (1.0f - r);
        } else if (f->age < (rev_dec + rev_hld)) {
            f->open_omega = 0.0f;
        } else {
            const float r = foc_clipf((float)(f->age - rev_dec - rev_hld) / (float)if_ticks, 0.0f, 1.0f);
            f->open_omega = target_we * r;
        }
        f->open_theta = foc_wrap_pi(f->open_theta + dt * f->open_omega);

        /* Re-seed flux & PLL only during zero-speed hold of a reversal so rotor flux stays aligned */
        if ((f->stage == (uint8_t)FLUX_RAMP) && is_rev &&
            (f->age >= rev_dec) && (f->age < (rev_dec + rev_hld))) {
            const float s0 = foc_sinf(f->open_theta);
            const float c0 = foc_cosf(f->open_theta);
            f->x1        = f->ls * ia + f->lambda * c0;
            f->x2        = f->ls * ib + f->lambda * s0;
            f->theta_raw = f->open_theta;
            f->pll_theta = f->open_theta;
            f->pll_omega = 0.0f;
        }
    }

    /* VESC bidirectional 2nd-order angle-tracking PLL on atan2(eta_b, eta_a) */
    const float delta_th = foc_wrap_pi(f->theta_raw - f->pll_theta);
    f->pll_theta = foc_wrap_pi(f->pll_theta + (f->pll_omega + pll_kp * delta_th) * dt);
    f->pll_omega = foc_clipf(f->pll_omega + (pll_ki * delta_th) * dt, -FLUX_MAX_OMEGA_E, FLUX_MAX_OMEGA_E);

    /* Instantaneous zero-lag rotor flux angle (VESC convention) */
    const float theta_est = f->theta_raw;

    /* Exact multi-turn electrical wrap counter (pure float/int32 in PWM ISR) */
    const float raw_d = theta_est - f->prev_theta_est;
    if (raw_d < -FOC_PI)     { ++f->elec_turns; }
    else if (raw_d > FOC_PI) { --f->elec_turns; }
    f->prev_theta_est = theta_est;
    f->theta_est      = theta_est;

    const float omega_m_raw = f->pll_omega * inv_pp;
    /* ~250 Hz light smoothing on PLL mechanical speed (low lag for 2 kHz speed PI) */
    f->omega_m_filt += 0.08f * (omega_m_raw - f->omega_m_filt);

    /* Stage transitions & dq current references */
    if (f->stage == (uint8_t)FLUX_RAMP) {
        const float omega_m0 = f->open_omega * inv_pp;
        const float iq_damp  = ((cfg->rs_ohm >= 1.0f) && ((dir_f * f->open_omega) >= (0.35f * f->handoff_omega_e)))
            ? foc_clipf(0.004f * (omega_m0 - f->omega_m_filt), -0.35f * i_start, 0.35f * i_start)
            : 0.0f;
        *id_ref_out  = i_start;
        *iq_ref_out  = iq_damp;
        *theta_e_out = f->open_theta;
        *omega_e_out = f->open_omega;

        if (f->age >= ramp_ticks) {
            f->stage     = (uint8_t)FLUX_ACQ;
            f->age       = 0U;
            f->good_lock = 0U;
        }
    } else if (f->stage == (uint8_t)FLUX_ACQ) {
        const float omega_m0 = f->open_omega * inv_pp;
        const float iq_damp  = foc_clipf(
            0.004f * (omega_m0 - f->omega_m_filt), -0.35f * i_start, 0.35f * i_start);
        *id_ref_out  = i_start;
        *iq_ref_out  = iq_damp;
        *theta_e_out = f->open_theta;
        *omega_e_out = f->open_omega;

        const float phase_err = foc_wrap_pi(theta_est - f->open_theta);
        const float we_signed = dir_f * (f->omega_m_filt * pp);
        const bool  tracking  = (f->flux_ratio >= 0.55f) &&
                                (f->flux_ratio <= 1.65f) &&
                                (fabsf(delta_th) < 0.65f) &&
                                (fabsf(phase_err) < 1.35f) &&
                                (we_signed >= (0.50f * f->handoff_omega_e)) &&
                                (we_signed <= (2.30f * f->handoff_omega_e));
        if (tracking) {
            ++f->good_lock;
        } else if (f->good_lock > 0U) {
            --f->good_lock;
        }
        if (f->good_lock >= FLUX_ACQ_LOCK_TICKS) {
            f->blend_offset       = phase_err;
            f->stage              = (uint8_t)FLUX_BLEND;
            f->age                = 0U;
            f->bad_lock           = 0U;
            f->blend_seeded_outer = 0U;
        } else if (f->age >= FLUX_ACQ_TIMEOUT_TICKS) {
            return FAULT_FLUX_LOCK;
        }
    } else if (f->stage == (uint8_t)FLUX_BLEND) {
        const float blend = foc_clipf((float)f->age / (float)FLUX_BLEND_TICKS, 0.0f, 1.0f);
        *theta_e_out = foc_wrap_pi(theta_est - (1.0f - blend) * f->blend_offset);
        *omega_e_out = f->pll_omega;
        *id_ref_out  = (1.0f - blend) * i_start;
        const float iq_sustain = dir_f * fminf(0.06f, 0.25f * i_start);
        *iq_ref_out  = foc_clipf(iq_sustain + blend * (iq_outer_cmd - iq_sustain), -iq_lim, iq_lim);

        if (f->age >= FLUX_BLEND_TICKS) {
            f->stage    = (uint8_t)FLUX_CLOSED;
            f->age      = 0U;
            f->bad_lock = 0U;
        }
    } else {
        /* FLUX_CLOSED: Pure closed-loop VESC Ortega nonlinear flux FOC */
        *theta_e_out = theta_est;
        *omega_e_out = f->pll_omega;
        *id_ref_out  = 0.0f;
        *iq_ref_out  = foc_clipf(iq_outer_cmd, -iq_lim, iq_lim);

        /* Keep active spin sign updated for diagnostics/reversal */
        if (f->pll_omega > (0.40f * f->handoff_omega_e))       { f->dir =  1; }
        else if (f->pll_omega < -(0.40f * f->handoff_omega_e)) { f->dir = -1; }

        const bool bad = (f->flux_ratio < 0.35f) ||
                         (f->flux_ratio > 2.20f) ||
                         (fabsf(delta_th) > 1.40f) ||
                         (fabsf(f->pll_omega) < (0.25f * f->handoff_omega_e));
        f->bad_lock = bad ? (f->bad_lock + 1U) : 0U;
        if (f->bad_lock >= FLUX_LOST_LOCK_TICKS) {
            return FAULT_FLUX_LOCK;
        }
    }

    return FAULT_NONE;
}
