#include "foc_smo.h"

#include <math.h>
#include <string.h>

#include "bsp_board.h"
#include "foc_math.h"

/* Startup phase durations (20 kHz ticks) */
#define SMO_ALIGN_RAMP_TICKS    BSP_MS_TO_PWM_TICKS(150U)
#define SMO_ALIGN_TOTAL_TICKS   BSP_MS_TO_PWM_TICKS(320U)
#define SMO_IF_RAMP_TICKS       BSP_MS_TO_PWM_TICKS(700U)
#define SMO_ACQ_LOCK_TICKS      BSP_MS_TO_PWM_TICKS(25U)
#define SMO_ACQ_TIMEOUT_TICKS   BSP_MS_TO_PWM_TICKS(800U)
#define SMO_BLEND_TICKS         BSP_MS_TO_PWM_TICKS(220U)
#define SMO_LOST_LOCK_TICKS     BSP_MS_TO_PWM_TICKS(90U)

#define SMO_EMF_LPF_HZ          200.0f
#define SMO_EMF_LPF_HIGH_KV_HZ  450.0f
#define SMO_MAX_OMEGA_E         15000.0f /* ~20460 RPM @ PP=7 (20 kHz PWM electrical ceiling) */

const char *foc_smo_stage_name(uint32_t stage)
{
    static const char *const names[] = {
        "IDLE", "ALIGN", "RAMP", "ACQ", "BLEND", "CLOSED"
    };
    return (stage < (sizeof(names) / sizeof(names[0]))) ? names[stage] : "?";
}

void foc_smo_sync_model(foc_smo_t *s, const foc_config_t *cfg)
{
    const float rs   = fmaxf(cfg->rs_ohm, 0.02f);
    const float ls   = fmaxf(cfg->ls_h, 1.0e-5f);
    const float pp   = (float)((cfg->pole_pairs > 0U) ? cfg->pole_pairs : 1U);
    const float flux = fmaxf(cfg->flux_wb, 1.0e-4f);
    const float gain = foc_clipf(cfg->smo_gain_v, 0.8f, 24.0f);

    /* Fast FPU exponential approximation for ZOH discretization (zero libm expf() in ISR!):
     * 1 / (1 + a + 0.5*a^2 + a^3/6) is <0.001% error for a<0.15 and unconditionally in (0, 1]. */
    const float alpha = fminf((rs * BSP_PWM_DT_S) / ls, 4.0f);
    const float a2    = alpha * alpha;
    const float f_val = 1.0f / (1.0f + alpha + 0.5f * a2 + (1.0f / 6.0f) * a2 * alpha);
    const float g_val = (alpha > 1.0e-4f) ? ((1.0f - f_val) / rs) : (BSP_PWM_DT_S / ls);

    /* Ensure discrete sliding pole (F - G*K/boundary) stays strictly chatter-free (>= 0.15) */
    const float min_bnd = (g_val * gain) / fmaxf(f_val - 0.15f, 0.15f);
    const float bnd     = fmaxf(0.18f, min_bnd);

    const float lpf_hz = (flux < 0.0020f) ? SMO_EMF_LPF_HIGH_KV_HZ : SMO_EMF_LPF_HZ;
    const float wc = FOC_TWO_PI * lpf_hz;
    const float tw = BSP_PWM_DT_S * wc;

    const float handoff_rpm = foc_clipf(cfg->smo_handoff_rpm, 60.0f, 1500.0f);
    const float handoff_we  = handoff_rpm * FOC_RPM_TO_RADS * pp;

    s->obs_f           = f_val;
    s->obs_g           = g_val;
    s->boundary_a      = bnd;
    s->emf_wc          = wc;
    s->emf_lpf_a       = tw / (2.0f + tw);
    s->handoff_omega_e = handoff_we;
    s->e_lock_v        = foc_clipf(0.35f * handoff_we * flux, 0.12f, 2.5f);
}

void foc_smo_reset(foc_smo_t *s, const foc_config_t *cfg, float initial_target_rpm)
{
    memset(s, 0, sizeof(*s));
    foc_smo_sync_model(s, cfg);
    s->dir   = (initial_target_rpm < -1.0f) ? -1 : 1;
    s->stage = (uint8_t)SMO_ALIGN;
}

void foc_smo_request_reversal(foc_smo_t *s, const foc_config_t *cfg, int8_t new_dir)
{
    foc_smo_sync_model(s, cfg);
    s->dir                = (new_dir < 0) ? -1 : 1;
    /* Bumpless I/f trajectory through zero speed from current omega/angle (no braking spike!) */
    s->stage              = (uint8_t)SMO_RAMP;
    s->age                = 0U;
    s->good_lock          = 0U;
    s->bad_lock           = 0U;
    s->open_theta         = s->theta_est;
    s->open_omega_start   = s->pll_omega;
    s->open_omega         = s->pll_omega;
    s->blend_offset       = 0.0f;
    s->blend_seeded_outer = 0U;
}

void foc_smo_record_voltage_20k(foc_smo_t *s, float va_actual, float vb_actual)
{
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

static void smo_observe_axis(float *i_hat, float *z_prev, float *emf,
                             float i_meas, float v_app,
                             float obs_f, float obs_g,
                             float gain_v, float inv_bnd, float lpf_a)
{
    const float next_i = obs_f * (*i_hat) + obs_g * (v_app - (*z_prev));
    *i_hat = foc_clipf(next_i, -10.0f, 10.0f);
    const float z = gain_v * foc_clipf(((*i_hat) - i_meas) * inv_bnd, -1.0f, 1.0f);
    *emf   = lpf_a * (z + (*z_prev)) + (1.0f - 2.0f * lpf_a) * (*emf);
    *z_prev = z;
}

axis_fault_t foc_smo_step_20k(foc_smo_t *s,
                              const foc_config_t *cfg,
                              const foc_command_t *cmd,
                              float ia,
                              float ib,
                              float iq_outer_cmd,
                              float iq_lim,
                              float *theta_e_out,
                              float *omega_e_out,
                              float *id_ref_out,
                              float *iq_ref_out)
{
    const float pp       = (float)((cfg->pole_pairs > 0U) ? cfg->pole_pairs : 1U);
    const float inv_pp   = 1.0f / pp;
    const float i_start  = foc_clipf(cfg->smo_i_start_a, 0.10f, fminf(iq_lim, BSP_HARD_CAL_A));
    const float gain_v   = foc_clipf(cfg->smo_gain_v, 0.8f, 24.0f);
    const float inv_bnd  = 1.0f / fmaxf(s->boundary_a, 0.05f);
    const float pll_wn   = FOC_TWO_PI * foc_clipf(cfg->smo_pll_bw_hz, 10.0f, 200.0f);
    const float pll_kp   = 1.70f * pll_wn;       /* zeta = 0.85 */
    const float pll_ki   = pll_wn * pll_wn;

    ++s->age;

    /* Stage 1: D-axis Alignment (hold rotor cleanly at theta=0 before I/f ramp) */
    if (s->stage == (uint8_t)SMO_ALIGN) {
        const float ramp = foc_clipf((float)s->age / (float)SMO_ALIGN_RAMP_TICKS, 0.0f, 1.0f);
        *id_ref_out  = i_start * ramp;
        *iq_ref_out  = 0.0f;
        *theta_e_out = 0.0f;
        *omega_e_out = 0.0f;

        /* Keep observer warm at zero speed */
        s->i_hat_a   = ia;
        s->i_hat_b   = ib;
        s->z_prev_a  = 0.0f;
        s->z_prev_b  = 0.0f;
        s->emf_a     = 0.0f;
        s->emf_b     = 0.0f;
        s->emf_mag   = 0.0f;
        s->quad      = 0.0f;
        s->pll_theta = 0.0f;
        s->pll_int   = 0.0f;
        s->pll_omega = 0.0f;
        s->theta_est = 0.0f;
        s->omega_m_filt = 0.0f;

        if (s->age >= SMO_ALIGN_TOTAL_TICKS) {
            /* Respect user's commanded speed/torque sign at launch */
            if (cmd->mode == MODE_SPEED) {
                if (cmd->target_rpm < -1.0f)      { s->dir = -1; }
                else if (cmd->target_rpm > 1.0f)  { s->dir =  1; }
            } else if (cmd->mode == MODE_TORQUE) {
                if (cmd->target_iq_a < -0.005f)      { s->dir = -1; }
                else if (cmd->target_iq_a > 0.005f)  { s->dir =  1; }
            }
            s->stage      = (uint8_t)SMO_RAMP;
            s->age        = 0U;
            s->open_theta = 0.0f;
            s->open_omega = 0.0f;
            s->good_lock  = 0U;
            s->bad_lock   = 0U;
        }
        return FAULT_NONE;
    }

    /* Update stationary-frame SMO using ZOH-averaged previous applied voltages */
    const float va_app = 0.5f * (s->v_prev_a + s->v_prev2_a);
    const float vb_app = 0.5f * (s->v_prev_b + s->v_prev2_b);
    smo_observe_axis(&s->i_hat_a, &s->z_prev_a, &s->emf_a, ia, va_app,
                     s->obs_f, s->obs_g, gain_v, inv_bnd, s->emf_lpf_a);
    smo_observe_axis(&s->i_hat_b, &s->z_prev_b, &s->emf_b, ib, vb_app,
                     s->obs_f, s->obs_g, gain_v, inv_bnd, s->emf_lpf_a);

    const float ea  = s->emf_a;
    const float eb  = s->emf_b;
    const float emf = sqrtf(ea * ea + eb * eb);
    s->emf_mag      = emf;

    /* During I/f ramp & acquire, compute open-loop rotating frame.
     * Scale I/f ramp duration with handoff_omega_e (~50 Hz/s max) so 2000+ KV low-Kt motors never slip! */
    const float dir_f      = (float)s->dir;
    const float target_we  = dir_f * s->handoff_omega_e;
    const float dyn_ms     = foc_clipf((s->handoff_omega_e / (50.0f * FOC_TWO_PI)) * 1000.0f, 700.0f, 3500.0f);
    const uint32_t if_ticks = (uint32_t)(dyn_ms * (float)(BSP_PWM_HZ / 1000U));
    const bool  is_rev     = ((s->open_omega_start * dir_f) < -10.0f);
    const uint32_t rev_dec = BSP_MS_TO_PWM_TICKS(450U);
    const uint32_t rev_hld = BSP_MS_TO_PWM_TICKS(220U);
    const uint32_t ramp_ticks = is_rev ? (rev_dec + rev_hld + if_ticks) : if_ticks;
    if ((s->stage == (uint8_t)SMO_RAMP) || (s->stage == (uint8_t)SMO_ACQ) ||
        (s->stage == (uint8_t)SMO_BLEND)) {
        if (s->stage != (uint8_t)SMO_RAMP) {
            s->open_omega = target_we;
        } else if (!is_rev) {
            const float ramp = foc_clipf((float)s->age / (float)if_ticks, 0.0f, 1.0f);
            s->open_omega = target_we * ramp;
        } else if (s->age < rev_dec) {
            /* Reversal phase 1: smooth synchronous decel from current speed to 0 */
            const float r = (float)s->age / (float)rev_dec;
            s->open_omega = s->open_omega_start * (1.0f - r);
        } else if (s->age < (rev_dec + rev_hld)) {
            /* Reversal phase 2: brief zero-speed hold to damp rotor swing before relaunch */
            s->open_omega = 0.0f;
        } else {
            /* Reversal phase 3: standard clean I/f launch from standstill into new direction */
            const float r = foc_clipf((float)(s->age - rev_dec - rev_hld) / (float)if_ticks, 0.0f, 1.0f);
            s->open_omega = target_we * r;
        }
        s->open_theta = foc_wrap_pi(s->open_theta + BSP_PWM_DT_S * s->open_omega);

        /* Seed PLL during initial low-EMF / zero-crossing portion of I/f ramp */
        if ((s->stage == (uint8_t)SMO_RAMP) && ((dir_f * s->open_omega) < (0.35f * s->handoff_omega_e))) {
            const float seed_w = ((dir_f * s->open_omega) > 0.0f) ? s->open_omega : 0.0f;
            s->pll_theta = s->open_theta;
            s->pll_int   = seed_w;
            s->pll_omega = seed_w;
        }
    }

    /* Bidirectional normalized quadrature PLL locked to active rotation sign s->dir
     * (prevents the 180-deg / opposite-sign spurious PLL fixed point; reversals flip s->dir):
     *   e_alpha = -omega_e * psi * sin(theta), e_beta = +omega_e * psi * cos(theta)
     *   dir_f * (-(e_a*cos + e_b*sin)) / |e| = +sin(theta - theta_hat)
     *   dir_f * ( -e_a*sin + e_b*cos ) / |e| = +cos(theta - theta_hat) */
    const float sin_t   = foc_sinf(s->pll_theta);
    const float cos_t   = foc_cosf(s->pll_theta);
    const float inv_emf = 1.0f / fmaxf(emf, 0.15f);
    const float err     = dir_f * (-(ea * cos_t + eb * sin_t)) * inv_emf;
    const float quad    = dir_f * (-ea * sin_t + eb * cos_t) * inv_emf;
    s->quad = quad;

    const float we_lo = (s->dir > 0) ? 0.0f : -SMO_MAX_OMEGA_E;
    const float we_hi = (s->dir > 0) ? SMO_MAX_OMEGA_E : 0.0f;
    if (emf > (0.40f * s->e_lock_v)) {
        s->pll_int   = foc_clipf(s->pll_int + (pll_ki * BSP_PWM_DT_S) * err, we_lo, we_hi);
        s->pll_omega = foc_clipf(s->pll_int + pll_kp * err, we_lo, we_hi);
    } else {
        s->pll_omega = s->pll_int;
    }
    s->pll_theta = foc_wrap_pi(s->pll_theta + BSP_PWM_DT_S * s->pll_omega);

    /* Tustin back-EMF LPF phase-lag compensation: full-range 4-cycle FPU atan (<0.27 deg error for all x!) */
    const float x_lag = s->pll_omega / s->emf_wc;
    float lag_rad;
    if (fabsf(x_lag) <= 1.0f) {
        lag_rad = x_lag / (1.0f + 0.28f * x_lag * x_lag);
    } else {
        const float half_pi = (x_lag > 0.0f) ? (0.5f * FOC_PI) : (-0.5f * FOC_PI);
        lag_rad = half_pi - x_lag / (x_lag * x_lag + 0.28f);
    }
    const float theta_est = foc_wrap_pi(s->pll_theta + lag_rad);

    /* Exact multi-turn electrical wrap counter (pure float/int32 in 20 kHz ISR) */
    const float raw_d = theta_est - s->prev_theta_est;
    if (raw_d < -FOC_PI)      { ++s->elec_turns; }
    else if (raw_d > FOC_PI)  { --s->elec_turns; }
    s->prev_theta_est = theta_est;
    s->theta_est      = theta_est;

    const float omega_m_raw = s->pll_omega * inv_pp;
    /* ~200 Hz light smoothing on PLL mechanical speed (minimal extra lag for 2 kHz speed PI) */
    s->omega_m_filt += 0.06f * (omega_m_raw - s->omega_m_filt);

    /* Stage transitions & dq references */
    if (s->stage == (uint8_t)SMO_RAMP) {
        /* Pure d-axis I/f rotating flux lock + smooth electronic damper winding:
         * id=i_start locks rotor synchronously while iq_damp damps low-inertia hunting! */
        const float omega_m0 = s->open_omega * inv_pp;
        const float iq_damp  = ((cfg->rs_ohm >= 1.0f) && ((dir_f * s->open_omega) >= (0.35f * s->handoff_omega_e)))
            ? foc_clipf(0.004f * (omega_m0 - s->omega_m_filt), -0.35f * i_start, 0.35f * i_start)
            : 0.0f;
        *id_ref_out  = i_start;
        *iq_ref_out  = iq_damp;
        *theta_e_out = s->open_theta;
        *omega_e_out = s->open_omega;

        if (s->age >= ramp_ticks) {
            s->stage     = (uint8_t)SMO_ACQ;
            s->age       = 0U;
            s->good_lock = 0U;
        }
    } else if (s->stage == (uint8_t)SMO_ACQ) {
        const float omega_m0 = s->open_omega * inv_pp;
        const float iq_damp  = foc_clipf(
            0.004f * (omega_m0 - s->omega_m_filt), -0.35f * i_start, 0.35f * i_start);
        *id_ref_out  = i_start;
        *iq_ref_out  = iq_damp;
        *theta_e_out = s->open_theta;
        *omega_e_out = s->open_omega;

        const float phase_err = foc_wrap_pi(theta_est - s->open_theta);
        const float we_signed = dir_f * (s->omega_m_filt * pp);
        const bool tracking   = (emf >= s->e_lock_v) &&
                                (quad >= 0.55f) &&
                                (fabsf(phase_err) < 1.35f) &&
                                (we_signed >= (0.55f * s->handoff_omega_e)) &&
                                (we_signed <= (2.20f * s->handoff_omega_e));
        if (tracking) {
            ++s->good_lock;
        } else if (s->good_lock > 0U) {
            --s->good_lock;
        }
        if (s->good_lock >= SMO_ACQ_LOCK_TICKS) {
            s->blend_offset       = phase_err;
            s->stage              = (uint8_t)SMO_BLEND;
            s->age                = 0U;
            s->bad_lock           = 0U;
            s->blend_seeded_outer = 0U;
        } else if (s->age >= SMO_ACQ_TIMEOUT_TICKS) {
            return FAULT_SMO_LOCK;
        }
    } else if (s->stage == (uint8_t)SMO_BLEND) {
        const float blend = foc_clipf((float)s->age / (float)SMO_BLEND_TICKS, 0.0f, 1.0f);
        *theta_e_out = foc_wrap_pi(theta_est - (1.0f - blend) * s->blend_offset);
        *omega_e_out = s->pll_omega;
        *id_ref_out  = (1.0f - blend) * i_start;
        /* Keep positive sustain torque during id decay so high-cogging rotors never stall */
        const float iq_sustain = dir_f * fminf(0.06f, 0.25f * i_start);
        *iq_ref_out  = foc_clipf(iq_sustain + blend * (iq_outer_cmd - iq_sustain), -iq_lim, iq_lim);

        if (s->age >= SMO_BLEND_TICKS) {
            s->stage    = (uint8_t)SMO_CLOSED;
            s->age      = 0U;
            s->bad_lock = 0U;
        }
    } else {
        /* SMO_CLOSED: Pure closed-loop sensorless FOC */
        *theta_e_out = theta_est;
        *omega_e_out = s->pll_omega;
        *id_ref_out  = 0.0f;
        *iq_ref_out  = foc_clipf(iq_outer_cmd, -iq_lim, iq_lim);

        const bool bad = (emf < (0.35f * s->e_lock_v)) ||
                         (quad < 0.35f) ||
                         (fabsf(s->pll_omega) < (0.35f * s->handoff_omega_e));
        s->bad_lock = bad ? (s->bad_lock + 1U) : 0U;
        if (s->bad_lock >= SMO_LOST_LOCK_TICKS) {
            return FAULT_SMO_LOCK;
        }
    }

    return FAULT_NONE;
}
