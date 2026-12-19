#ifndef FOC_MOTOR_ID_H
#define FOC_MOTOR_ID_H

#include <stdbool.h>
#include <stdint.h>

#include "foc_types.h"

/* ==========================================================================
 * Automated Motor Parameter Identification (Phase A)
 * ==========================================================================
 * Supports wide motor dynamic range on CMFOC 3.0/3.1 (20 kHz PWM, 10 mOhm):
 *   - Low-R / low-L drone motors (e.g. SunnySky X2212 980KV: 0.065 Ohm, 45 uH, 0.93 mWb)
 *   - High-R / high-L gimbal motors (e.g. DengFOC 2208 130KV: 7.8 Ohm, 4.25 mH, 5.5 mWb)
 *
 * Stages:
 *   1. Adaptive voltage ramp + 3-point locked-rotor OLS -> Rs & deadtime (dt_comp_ns)
 *   2. DC-biased high-frequency square-wave injection + quadrature DFT -> Ls
 *   3. (Sensored FULL only) Bidirectional 1-full-mech-rev sweep -> PP, dir, elec_zero
 *   4. (FULL only) Adaptive closed-loop I/f spin -> BEMF vector magnitude -> Flux, KV, Kt
 *   5. Safe IMC current-loop & SMO gain recommendations (held in staging until user APPLY)
 * ========================================================================== */

#define FOC_MID_MAX_PERIOD      20U
#define FOC_MID_ZERO_PTS        16U

/* Apply bitmask flags for MOTORID APPLY <m> [mask] */
#define FOC_MID_APPLY_MODEL     0x01U  /* pp, rs_ohm, ls_h, flux_wb */
#define FOC_MID_APPLY_DT        0x02U  /* dt_comp_ns, dt_en, dt_rs_meas_ohm */
#define FOC_MID_APPLY_ALIGN     0x04U  /* enc_dir, elec_zero, calibrated (if pp_auto) */
#define FOC_MID_APPLY_TUNING    0x08U  /* IMC cur_bw_hz + SMO gain/istart/handoff/pll */
#define FOC_MID_APPLY_ALL       0x0FU

/* Warning bitmask reported in EVENT ID_DONE */
#define FOC_MID_WARN_CURRENT_CLAMPED  0x01U  /* Bus/vlim clamped actual I_test below requested */
#define FOC_MID_WARN_RS_RESIDUAL      0x02U  /* Elevated OLS residual on Rs fit */
#define FOC_MID_WARN_LOW_SNR_LS       0x04U  /* Low inductive reactance or small AC current */
#define FOC_MID_WARN_PP_NOISY         0x08U  /* PP fractional error > 0.08 */
#define FOC_MID_WARN_FLUX_LOW_EMF     0x10U  /* Measured BEMF < 0.6 V */
#define FOC_MID_WARN_FLUX_SLIP        0x20U  /* Sensored rotor speed deviated from I/f speed */

/* Error codes reported in EVENT ID_FAIL */
#define FOC_MID_ERR_NONE              0U
#define FOC_MID_ERR_OPEN_PHASE        1U  /* Motor disconnected / open winding */
#define FOC_MID_ERR_RS_RANGE          2U  /* Rs OLS degenerate or out of range */
#define FOC_MID_ERR_LS_RANGE          3U  /* Ls DFT invalid or out of range */
#define FOC_MID_ERR_ENC_LOSS          4U  /* Sensored encoder invalid during PP sweep */
#define FOC_MID_ERR_PP_FAIL           5U  /* PP could not be resolved reliably */
#define FOC_MID_ERR_FLUX_FAIL         6U  /* Flux / BEMF invalid or rotor stalled */

typedef enum {
    MID_STAGE_IDLE      = 0U,
    MID_STAGE_RS_RAMP   = 1U,
    MID_STAGE_RS_MEAS   = 2U,
    MID_STAGE_LS_AGC    = 3U,
    MID_STAGE_LS_MEAS   = 4U,
    MID_STAGE_PP_HOLD   = 5U,
    MID_STAGE_PP_FWD    = 6U,
    MID_STAGE_PP_REV    = 7U,
    MID_STAGE_PP_CALC   = 8U,
    MID_STAGE_FLUX_PREP = 9U,
    MID_STAGE_FLUX_RAMP = 10U,
    MID_STAGE_FLUX_MEAS = 11U
} foc_mid_stage_t;

typedef struct {
    /* Request configuration */
    uint8_t  static_only;     /* 1 = Rs + Ls only (no rotation), 0 = full pipeline */
    uint8_t  sensored;        /* 1 = run Stage 3 PP/dir/zero, 0 = sensorless */
    uint8_t  stage;           /* foc_mid_stage_t */
    uint8_t  step_notify;     /* Pending step notification for main loop (1..4, 0=none) */

    uint8_t  valid;           /* 1 = completed & staged result available for APPLY */
    uint8_t  err_code;        /* FOC_MID_ERR_* */
    uint8_t  err_step;        /* Stage number where failure occurred */
    uint8_t  qual_score;      /* Overall confidence 0..100 */
    uint16_t warn_flags;      /* FOC_MID_WARN_* bitmask */
    uint8_t  pp_auto;         /* 1 = PP & align were auto-identified */
    uint8_t  res_pp;          /* Identified or preserved pole pairs */
    int8_t   res_dir;         /* Identified encoder direction (+1/-1) */
    uint8_t  reserved[3];

    /* Identified electrical & alignment results (staged, does NOT mutate cfg until APPLY) */
    float    i_test_req;
    float    i_test_eff;
    float    res_rs_ohm;
    float    res_dt_ns;
    float    res_v_dt_d;
    float    res_ls_h;
    float    res_flux_wb;
    float    res_kv_rpm_v;
    float    res_kt_nm_a;
    float    res_pp_err;
    float    res_elec_zero;
    float    res_cal_err_deg;

    /* Recommended controller parameters */
    float    rec_cur_bw_hz;
    float    rec_smo_gain_v;
    float    rec_smo_i_start_a;
    float    rec_smo_handoff_rpm;
    float    rec_smo_pll_bw_hz;
    float    rec_flux_gain;
    float    rec_flux_handoff_rpm;
    float    rec_flux_pll_bw_hz;

    /* Internal 20 kHz working state */
    uint32_t ticks;
    float    vbus_avg;
    float    id_lpf;
    float    vd_cmd;
    float    ki_probe;
    float    id_int;
    float    iq_int;
    float    kp_id;
    float    ki_id;

    /* Stage 1: 3-point OLS */
    uint8_t  rs_pt;
    float    rs_id_sum;
    float    rs_vd_sum;
    float    rs_vbus_sum;
    uint32_t rs_cnt;
    float    rs_meas_id[3];
    float    rs_meas_vd[3];

    /* Stage 2: HF square-wave injection & DFT */
    uint8_t  ls_half_ticks;
    uint8_t  ls_period;
    uint8_t  ls_phase;
    uint8_t  ls_tab_idx;
    uint32_t ls_cycles;
    float    ls_vd_bias;
    float    ls_id_bias;
    float    ls_v_inj;
    float    ls_cyc_id_sum;
    float    ls_c_sum;
    float    ls_s_sum;
    uint32_t ls_samples;

    /* Stage 3: Bidirectional 1-full-mech-rev PP + zero capture */
    float    theta_e;
    float    pp_elec_span;
    float    prev_mech_rad;
    float    mech_accum;
    float    d_mech_fwd;
    float    d_mech_rev;
    uint8_t  pp_settling;
    uint8_t  zero_fwd_cnt;
    uint8_t  zero_rev_cnt;
    uint8_t  zero_calc_idx;
    float    zero_sum_s;
    float    zero_sum_c;
    float    zero_fwd_te[FOC_MID_ZERO_PTS];
    float    zero_fwd_mr[FOC_MID_ZERO_PTS];
    float    zero_rev_te[FOC_MID_ZERO_PTS];
    float    zero_rev_mr[FOC_MID_ZERO_PTS];

    /* Stage 4: Adaptive I/f Flux measurement */
    float    omega_e;
    float    i_spin;
    float    emf_lpf;
    float    vmag_lpf;
    float    ed_sum;
    float    eq_sum;
    float    we_sum;
    float    wm_sum;
    uint32_t flux_cnt;
} foc_motor_id_t;

/* Forward declaration avoids circular header dependency */
struct foc_axis_s;

void foc_motor_id_start(struct foc_axis_s *ax, float i_test_a, bool static_only);

/* Execute one 20 kHz tick during AXIS_MOTOR_ID; outputs alpha-beta voltages (before SVPWM) */
axis_fault_t foc_motor_id_step_20k(struct foc_axis_s *ax,
                                   float iu,
                                   float iv,
                                   float ia,
                                   float ib,
                                   float vbus,
                                   float *va_out,
                                   float *vb_out,
                                   float *id_out,
                                   float *iq_out,
                                   float *vd_out,
                                   float *vq_out,
                                   float *theta_out,
                                   bool *done_ok,
                                   bool *done_fail);

/* Apply staged results to ax->cfg / ax->obs (must be called in main loop while AXIS_READY) */
bool foc_motor_id_apply(struct foc_axis_s *ax, volatile axis_telem_t *t, uint32_t apply_mask);

const char *foc_motor_id_err_name(uint32_t code);
const char *foc_motor_id_step_name(uint32_t step);

#endif /* FOC_MOTOR_ID_H */
