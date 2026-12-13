#ifndef FOC_SMO_H
#define FOC_SMO_H

#include <stdbool.h>
#include <stdint.h>

#include "foc_types.h"

/* ==========================================================================
 * CMFOC_Prog1.0 Per-Axis Bidirectional Sliding-Mode Observer (SMO) + PLL
 *
 * Stationary alpha-beta exact-exponential current observer with smooth
 * boundary layer, Tustin back-EMF filter + phase-lag compensation,
 * bidirectional normalized quadrature PLL, and bumpless Align -> I/f ->
 * Acquire -> Blend -> Closed-Loop startup & automatic reversal.
 * ========================================================================== */

typedef enum {
    SMO_IDLE   = 0U,
    SMO_ALIGN  = 1U,
    SMO_RAMP   = 2U,
    SMO_ACQ    = 3U,
    SMO_BLEND  = 4U,
    SMO_CLOSED = 5U
} smo_stage_t;

typedef struct {
    /* Current observer state (alpha / beta) */
    float i_hat_a;
    float i_hat_b;
    float z_prev_a;
    float z_prev_b;
    float emf_a;
    float emf_b;

    /* Previous two PWM output voltages for center-aligned ZOH averaging */
    float v_prev_a;
    float v_prev_b;
    float v_prev2_a;
    float v_prev2_b;
    uint8_t v_seeded;

    /* Precomputed discrete motor model coefficients (avoid expf in 20 kHz ISR) */
    float obs_f;          /* exp(-Rs * Ts / Ls) */
    float obs_g;          /* (1 - F) / Rs       */
    float boundary_a;     /* chatter-free sliding boundary layer [A] */
    float emf_lpf_a;      /* Tustin LPF coefficient */
    float emf_wc;         /* Back-EMF LPF cutoff [rad/s] */

    /* Bidirectional normalized quadrature PLL */
    float pll_theta;      /* raw filtered electrical angle [-pi, pi] */
    float pll_int;        /* integral electrical omega [rad/s] */
    float pll_omega;      /* estimated electrical omega [rad/s] */
    float theta_est;      /* phase-lag compensated electrical angle [-pi, pi] */
    float omega_m_filt;   /* filtered mechanical omega [rad/s] for 2 kHz loop */
    float emf_mag;        /* |e_alpha, e_beta| [V] */
    float quad;           /* cos(theta_true - theta_hat), ~+1.0 when locked */

    /* Exact multi-turn electrical turns (zero double in 20 kHz ISR!) */
    int32_t elec_turns;
    float   prev_theta_est;

    /* Startup & handoff state machine */
    uint8_t  stage;       /* smo_stage_t */
    int8_t   dir;         /* +1 or -1 startup / run direction */
    uint32_t age;         /* ticks in current stage (20 kHz) */
    uint32_t good_lock;
    uint32_t bad_lock;
    float    open_theta;
    float    open_omega;
    float    open_omega_start;
    float    blend_offset;
    float    handoff_omega_e;
    float    e_lock_v;
    uint8_t  blend_seeded_outer;
} foc_smo_t;

const char *foc_smo_stage_name(uint32_t stage);

/* Reset observer & startup FSM; precompute discrete model from cfg */
void foc_smo_reset(foc_smo_t *s, const foc_config_t *cfg, float initial_target_rpm);

/* Refresh discrete model coefficients when motor/SMO params change (safe while stopped) */
void foc_smo_sync_model(foc_smo_t *s, const foc_config_t *cfg);

/* Start bidirectional reversal smoothly from closed-loop low speed */
void foc_smo_request_reversal(foc_smo_t *s, const foc_config_t *cfg, int8_t new_dir);

/* Record applied terminal alpha-beta voltage at end of 20 kHz step */
void foc_smo_record_voltage_20k(foc_smo_t *s, float va_actual, float vb_actual);

/* 20 kHz ISR step: updates observer + PLL + startup FSM, outputs theta_e/omega_e/id_ref/iq_ref */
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
                              float *iq_ref_out);

#endif /* FOC_SMO_H */
