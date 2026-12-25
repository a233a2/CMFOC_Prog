#ifndef FOC_AXIS_H
#define FOC_AXIS_H

#include <stdbool.h>
#include <stdint.h>

#include "foc_flux_obs.h"
#include "foc_motor_id.h"
#include "foc_sixstep.h"
#include "foc_smo.h"
#include "foc_types.h"

/* Atomic snapshot passed from 2 kHz outer loop to 20 kHz current loop */
typedef struct {
    float    frac_rad;
    float    pll_omega;
    float    omega_filt;
    float    iq_cmd;
    uint32_t sample_tick;
    uint8_t  valid;
    uint8_t  calibrated;
    int8_t   dir;
    float    elec_zero;
} foc_fast_link_t;

/* Async completion codes returned by foc_axis_step_2k / foc_axis_step_20k */
#define FOC_EVT_NONE        0U
#define FOC_EVT_ALIGN_DONE  1U
#define FOC_EVT_COG_DONE    2U
#define FOC_EVT_FRIC_DONE   3U
#define FOC_EVT_FRIC_FAIL   4U
#define FOC_EVT_DT_DONE     5U
#define FOC_EVT_DT_FAIL     6U
#define FOC_EVT_STEP_DONE   7U
#define FOC_EVT_MID_DONE    8U
#define FOC_EVT_MID_FAIL    9U
#define FOC_EVT_AUDIO_DONE  10U

typedef struct foc_axis_s {
    uint8_t         axis_idx;
    foc_config_t    cfg;
    foc_command_t   cmd;
    foc_observer_t  obs;
    foc_fast_link_t fast;

    /* Phase 3 compensation & identification states */
    foc_cog_t       cog;
    foc_fric_cal_t  fric_cal;
    foc_dt_cal_t    dt_cal;

    /* Phase 4/5/6 per-axis Built-in Sensorless Observers (SMO, Flux, Six-Step) */
    foc_smo_t       smo;
    foc_flux_obs_t  flux_obs;
    foc_sixstep_t   sixstep;
    uint8_t         fb_blend_seeded;

    /* Phase 5 automated motor parameter identification state */
    foc_motor_id_t  motor_id;

    /* 20 kHz dq current PI */
    float           id_int;
    float           iq_int;

    /* 2 kHz speed PI & ramp */
    float           spd_ref_rads;
    float           spd_int;
    float           iq_cmd;

    /* Open-loop rotating electrical angle */
    float           open_theta_e;

    /* Encoder bidirectional ALIGN calibration state machine */
    uint8_t         cal_stage;
    uint32_t        cal_ticks;
    float           cal_theta_e;
    double          cal_mech_start;
    double          cal_mech_peak;
    float           cal_sum_sin;
    float           cal_sum_cos;
    uint32_t        cal_samples;

    uint32_t        run_ticks;
} foc_axis_t;

void         foc_config_set_defaults(foc_config_t *cfg);
float        foc_config_kt(const foc_config_t *cfg);
void         foc_config_sync_imc_gains(foc_config_t *cfg);

void         foc_axis_init(foc_axis_t *ax, uint8_t axis_idx);
void         foc_axis_reset_controllers(foc_axis_t *ax);
void         foc_axis_start_align(foc_axis_t *ax);
void         foc_axis_publish_fast_link(foc_axis_t *ax);

/* 2 kHz outer loop: observer + speed/pos/torque/MIT/COG_CAL/FRIC_CAL/STEP_CAP */
axis_fault_t foc_axis_step_2k(foc_axis_t *ax,
                              volatile axis_telem_t *t,
                              float meas_rad,
                              uint16_t raw_12b,
                              bool read_ok,
                              uint32_t isr_tick,
                              bool bridge_active,
                              uint8_t *done_evt);

/* 20 kHz inner loop (ADC ISR): angle extrapolation + dq current PI + comp + SVPWM */
axis_fault_t foc_axis_step_20k(foc_axis_t *ax,
                               volatile axis_telem_t *t,
                               float iu,
                               float iv,
                               float vbus,
                               uint32_t isr_tick,
                               foc_duty_t *duty,
                               uint8_t *done_evt);

#endif /* FOC_AXIS_H */
