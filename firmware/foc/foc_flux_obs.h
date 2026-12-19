#ifndef FOC_FLUX_OBS_H
#define FOC_FLUX_OBS_H

#include <stdbool.h>
#include <stdint.h>

#include "foc_types.h"

/* ==========================================================================
 * CMFOC_Prog Per-Axis Bidirectional Nonlinear Flux Observer (VESC Ortega) + PLL
 *
 * Stationary alpha-beta nonlinear magnetic flux linkage observer referencing
 * the VESC Ortega architecture (Ortega et al., IEEE TCST 2011; Bernard &
 * Praly 2019 global-convergence radial clamp; VESC duty/voltage adaptive
 * gain scaling) coupled with a bidirectional 2nd-order angle-tracking PLL
 * and bumpless Align -> I/f -> Acquire -> Blend -> Closed-Loop startup &
 * automatic zero-crossing reversal.
 *
 * Physics (amplitude-invariant alpha-beta frame):
 *   x = [x1, x2]^T = Ls * i_ab + lambda * [cos(theta_e), sin(theta_e)]^T
 *   eta = x - Ls * i_ab  (estimated permanent-magnet rotor flux vector)
 *   err_norm = min(0, 1 - |eta|^2 / lambda^2)
 *   dx/dt = v_ab - Rs * i_ab + (omega_gamma * duty_scale * err_norm) * eta
 *   theta_raw = atan2(eta_b, eta_a)
 * ========================================================================== */

typedef enum {
    FLUX_IDLE   = 0U,
    FLUX_ALIGN  = 1U,
    FLUX_RAMP   = 2U,
    FLUX_ACQ    = 3U,
    FLUX_BLEND  = 4U,
    FLUX_CLOSED = 5U
} flux_obs_stage_t;

typedef struct {
    /* Stator & rotor PM flux linkage state in stationary alpha-beta frame [Wb] */
    float x1;
    float x2;
    float eta_a;
    float eta_b;
    float flux_mag;
    float flux_ratio;     /* |eta| / lambda (~1.0 when locked) */
    float lambda_est;     /* Low-pass filtered flux magnitude diagnostic [Wb] */

    /* Previous two PWM output voltages for center-aligned ZOH averaging [V] */
    float v_prev_a;
    float v_prev_b;
    float v_prev2_a;
    float v_prev2_b;
    uint8_t v_seeded;

    /* Precomputed motor & VESC Ortega observer model coefficients */
    float rs;             /* Stator phase resistance [Ohm] */
    float ls;             /* Stator phase inductance [H] */
    float lambda;         /* Nominal PM flux linkage [Wb] */
    float inv_lambda_sq;  /* 1 / lambda^2 [Wb^-2] */
    float gain_omega;     /* 1000 * flux_gain = 0.5 * gamma_full * lambda^2 [rad/s] */
    float gain_slow;      /* Low-duty adaptive gain floor [0.05..1.0] */
    float handoff_omega_e;/* Open-loop -> closed-loop handoff electrical omega [rad/s] */

    /* Bidirectional 2nd-order VESC angle-tracking PLL */
    float theta_raw;      /* Instantaneous atan2(eta_b, eta_a) [-pi, pi] */
    float pll_theta;      /* PLL tracked electrical angle [-pi, pi] */
    float pll_omega;      /* PLL estimated electrical omega [rad/s] (signed) */
    float theta_est;      /* Active electrical angle output [-pi, pi] */
    float omega_m_filt;   /* Filtered mechanical omega [rad/s] for 2 kHz outer loop */

    /* Exact multi-turn electrical wrap counter (zero double in 20 kHz ISR!) */
    int32_t elec_turns;
    float   prev_theta_est;

    /* Startup & handoff state machine */
    uint8_t  stage;       /* flux_obs_stage_t */
    int8_t   dir;         /* +1 or -1 startup / run direction */
    uint32_t age;         /* ticks in current stage (PWM rate) */
    uint32_t good_lock;
    uint32_t bad_lock;
    float    open_theta;
    float    open_omega;
    float    open_omega_start;
    float    blend_offset;
    uint8_t  blend_seeded_outer;
} foc_flux_obs_t;

const char *foc_flux_obs_stage_name(uint32_t stage);

/* Reset observer & startup FSM; precompute model from cfg */
void foc_flux_obs_reset(foc_flux_obs_t *f, const foc_config_t *cfg, float initial_target_rpm);

/* Refresh precomputed model coefficients when motor/flux params change (safe while stopped) */
void foc_flux_obs_sync_model(foc_flux_obs_t *f, const foc_config_t *cfg);

/* Start bidirectional zero-crossing reversal smoothly from closed-loop low speed */
void foc_flux_obs_request_reversal(foc_flux_obs_t *f, const foc_config_t *cfg, int8_t new_dir);

/* Record applied terminal alpha-beta voltage at end of PWM step (before deadtime FF) */
void foc_flux_obs_record_voltage_20k(foc_flux_obs_t *f, float va_actual, float vb_actual);

/* PWM-rate ISR step: updates VESC Ortega flux observer + PLL + startup FSM */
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
                                   float *iq_ref_out);

#endif /* FOC_FLUX_OBS_H */
