#ifndef FOC_SIXSTEP_H
#define FOC_SIXSTEP_H

#include <stdint.h>

#include "foc_types.h"

/* ==========================================================================
 * Built-in High-Speed Sensorless Six-Step Commutation ("SIXSTEP" / "BLDC6")
 *
 * Uses an exact-radial ZOH virtual-flux observer (26 krad/s PLL ceiling),
 * auto-timing Id=0 phase servo, volt-second-exact sub-tick 180-deg six-step
 * hexagonal commutation (+10.3% voltage headroom within the clean low-side
 * ADC quiet window), optional smooth high-speed hex mode (mod=1), and fast
 * per-tick peak-current foldback protection.
 *
 * Zero Hall sensors, zero hardware modifications.
 * ========================================================================== */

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
} foc_sixstep_t;

void         foc_sixstep_sync_model(foc_sixstep_t *s, const foc_config_t *cfg);
void         foc_sixstep_reset(foc_sixstep_t *s, const foc_config_t *cfg, float initial_target_rpm);
void         foc_sixstep_request_reversal(foc_sixstep_t *s, const foc_config_t *cfg, int8_t new_dir);
void         foc_sixstep_record_voltage_20k(foc_sixstep_t *s, float va_actual, float vb_actual);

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
                                  uint8_t *flags_out);

#endif /* FOC_SIXSTEP_H */
