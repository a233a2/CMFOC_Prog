#ifndef FOC_TYPES_H
#define FOC_TYPES_H

#include <stdbool.h>
#include <stdint.h>

#include "sensor_iface.h"

/* ---- Default DengFOC-2208 KV130 Motor & Bench Safe Defaults ------------- */
#define FOC_DEF_POLE_PAIRS      7U
#define FOC_DEF_RS_OHM          7.80f
#define FOC_DEF_LS_H            4.25e-3f
#define FOC_DEF_FLUX_WB         0.0055f

#define FOC_DEF_CUR_BW_HZ       250.0f
#define FOC_DEF_SPD_KP          0.0080f     /* A / (rad/s) */
#define FOC_DEF_SPD_KI          0.650f      /* A / rad     */
#define FOC_DEF_POS_KP          12.0f       /* (rad/s) / rad */
#define FOC_DEF_POS_KD          0.00f       /* (rad/s) / (rad/s) damping */
#define FOC_DEF_POS_MAX_RPM     300.0f
#define FOC_DEF_ACCEL_RPM_S     2500.0f
#define FOC_DEF_IQ_LIM_A        0.50f       /* Safe default for 24V 1A PSU bench! */
#define FOC_DEF_VLIM_V          10.0f
#define FOC_DEF_OCP_MA          1500U
#define FOC_DEF_PLL_BW_HZ       120.0f
#define FOC_DEF_SPD_LPF_HZ      200.0f
#define FOC_DEF_ENC_LAG_US      250.0f
#define FOC_DEF_CAL_CUR_A       0.35f       /* Safe for 24V 1A PSU bench! */
#define FOC_DEF_OPEN_VQ_V       1.50f
#define FOC_DEF_OPEN_RPM        30.0f

#define FOC_DEF_MAX_RPM         0U          /* 0 = UNLIMITED (no software RPM cap / overspeed trip) */
#define FOC_ABS_MAX_RPM         60000.0f    /* Absolute protocol sanity ceiling [RPM] */
#define FOC_MAX_CMD_RPM         3000.0f     /* Legacy fallback constant */
#define FOC_OVERSPEED_RPM       4500.0f
#define FOC_ENC_GLITCH_RAD      0.35f
#define FOC_ENC_TIMEOUT_MS      25U

/* ---- Phase 3 Compensation & Step-Capture Constants ---------------------- */
#define FOC_COG_BINS            256U
#define FOC_COG_MAX_AMP_A       0.25f
#define FOC_DEF_COG_GAIN        1.0f

#define FOC_FRIC_PTS            5U
#define FOC_DEF_FRIC_VTRANS_RPM 8.0f
#define FOC_FRIC_MAX_IC_A       0.25f

#define FOC_DT_PTS              6U
#define FOC_DEF_DT_BLEND_A      0.040f
#define FOC_DT_MAX_NS           1500.0f

#define FOC_STEP_MAX_SAMPLES    512U

/* ---- Phase 4 Sensorless SMO & ABZ Encoder Defaults ---------------------- */
#define FOC_DEF_ABZ_CPR          4000U      /* 1000-line x4 quadrature (set 10000 for 2500-line Kinco) */
#define FOC_DEF_SMO_GAIN_V       6.0f       /* Sliding gain [V] (> peak BEMF at max speed) */
#define FOC_DEF_SMO_ISTART_A     0.28f      /* Align + I/f ramp current [A] (24V/1A safe) */
#define FOC_DEF_SMO_HANDOFF_RPM  280.0f     /* I/f -> SMO closed-loop handoff speed [RPM] */
#define FOC_DEF_SMO_PLL_BW_HZ    22.0f      /* Quadrature back-EMF PLL bandwidth [Hz] */

/* ---- Phase 5 Sensorless Nonlinear Flux Observer (VESC Ortega) Defaults -- */
#define FOC_DEF_FLUX_GAIN        1.00f      /* Normalized VESC Ortega gain (gamma = 2000*g / lambda^2) */
#define FOC_DEF_FLUX_ISTART_A    0.28f      /* Align + I/f ramp current [A] (24V/1A safe) */
#define FOC_DEF_FLUX_HANDOFF_RPM 120.0f     /* I/f -> Flux closed-loop handoff speed [RPM] */
#define FOC_DEF_FLUX_PLL_BW_HZ   40.0f      /* Bidirectional angle-tracking PLL bandwidth [Hz] */
#define FOC_DEF_FLUX_GAIN_SLOW   0.20f      /* Low-duty adaptive gain floor [0.05..1.0] */

/* ---- Phase 6 User-Registered Feedback Source Generic Parameter Bank ----- */
#define FOC_FB_USER_PARAM_COUNT  8U         /* 8 x float32 per axis, Flash-persisted (CMF5+) */

/* ---- Built-in High-Speed Sensorless Six-Step Commutation Defaults ------- */
#define FOC_DEF_SS_GAIN          1.00f      /* Virtual-flux observer Ortega radial gain [0.1..10.0] */
#define FOC_DEF_SS_ISTART_A      0.60f      /* Align & I/f startup current [A] */
#define FOC_DEF_SS_HANDOFF_RPM   500.0f     /* I/f -> 6-step closed-loop handoff speed [RPM] */
#define FOC_DEF_SS_ADV_DEG       0.0f       /* Extra high-speed electronic advance [deg] (0 = auto-MTPA) */
#define FOC_DEF_SS_MOD_MODE      1U         /* 0 = forced 6-step hex at all speeds, 1 = auto smooth-to-6-step hex */
#define FOC_DEF_SS_RAMP_MS       600U       /* Open-loop startup ramp duration [ms] */
#define FOC_DEF_SS_PLL_BW_HZ     65.0f      /* Angle/speed tracking PLL bandwidth [Hz] */
#define FOC_DEF_SS_SPD_SCALE     0.50f      /* Outer 2 kHz speed PI scale factor */

typedef enum {
    AXIS_CALIBRATE_ADC = 0U,
    AXIS_READY         = 1U,
    AXIS_BOOTSTRAP     = 2U,
    AXIS_ENC_CAL       = 3U,
    AXIS_RUN           = 4U,
    AXIS_FAULT         = 5U,
    AXIS_COG_CAL       = 6U,
    AXIS_FRIC_CAL      = 7U,
    AXIS_DT_CAL        = 8U,
    AXIS_STEP_CAP      = 9U,
    AXIS_MOTOR_ID      = 10U,
    AXIS_AUDIO         = 11U
} axis_state_t;

typedef enum {
    MODE_OFF    = 0U,
    MODE_OPEN   = 1U,
    MODE_TORQUE = 2U,
    MODE_SPEED  = 3U,
    MODE_POS    = 4U,
    MODE_MIT    = 5U
} ctrl_mode_t;

typedef enum {
    FAULT_NONE        = 0U,
    FAULT_CLOCK       = 1U,
    FAULT_ADC_OFFSET  = 2U,
    FAULT_ADC_TIMEOUT = 3U,
    FAULT_TIMING      = 4U,
    FAULT_BUS_RANGE   = 5U,
    FAULT_DRIVER_BKIN = 6U,
    FAULT_OVERCURRENT = 7U,
    FAULT_OVERTEMP    = 8U,
    FAULT_ENC_LOSS    = 9U,
    FAULT_ENC_CAL     = 10U,
    FAULT_OVERSPEED   = 11U,
    FAULT_SMO_LOCK    = 12U,
    FAULT_OVERPOWER   = 13U,
    FAULT_FLUX_LOCK   = 14U,
    FAULT_FB_LOCK     = 15U
} axis_fault_t;

typedef enum {
    CUR_LOOP_IMC      = 0U, /* Kp = wc * Ls, Ki = wc * Rs */
    CUR_LOOP_EXPLICIT = 1U  /* User-specified Kp [V/A], Ki [V/(A*s)] */
} cur_loop_mode_t;

typedef struct {
    float u;
    float v;
    float w;
} foc_duty_t;

/* Persistent motor & control parameters per axis */
typedef struct {
    /* Motor electrical model & feedback source */
    uint8_t  pole_pairs;
    uint8_t  sensor_type;       /* sensor_type_t */
    uint8_t  cur_loop_mode;     /* cur_loop_mode_t */
    uint8_t  ff_enable;         /* cross-coupling + BEMF feedforward */
    float    rs_ohm;
    float    ls_h;
    float    flux_wb;

    /* Current / Speed / Position loop parameters */
    float    cur_bw_hz;
    float    cur_kp;            /* V / A (used when cur_loop_mode == CUR_LOOP_EXPLICIT) */
    float    cur_ki;            /* V / (A*s) */
    float    spd_kp;            /* A / (rad/s) */
    float    spd_ki;            /* A / rad */
    float    pos_kp;            /* (rad/s) / rad */
    float    pos_kd;            /* velocity damping gain */
    float    pos_max_rpm;
    float    accel_rpm_s;

    /* Observer & calibration */
    float    pll_bw_hz;
    float    spd_lpf_hz;
    float    enc_lag_us;
    float    cal_current_a;

    /* Safety limits */
    float    iq_limit_a;
    float    vlim_v;
    uint32_t ocp_ma;

    /* Phase 3: Anti-cogging, Friction & Deadtime Compensation */
    float    cog_gain;          /* [0.0 .. 1.5], 0 = bypass without erasing LUT */
    uint8_t  fric_en;           /* Friction feedforward enable (0/1) */
    uint8_t  dt_en;             /* Deadtime voltage compensation enable (0/1) */
    uint16_t max_rpm;           /* Max speed limit [RPM]; 0 = UNLIMITED (100% CMF3 binary compatible!) */
    float    fric_ic_a;         /* Coulomb friction current [A] */
    float    fric_bv_a_per_rpm; /* Viscous friction slope [A/RPM] */
    float    fric_vtrans_rpm;   /* Smooth zero-crossing half-width [RPM] */
    float    fric_rms_a;        /* Last friction fit RMS [A] */
    float    fric_bias_a;       /* Last friction max direction bias [A] */
    float    dt_comp_ns;        /* Effective deadtime [ns] */
    float    dt_blend_a;        /* Phase current zero-crossing blend half-width [A] */
    float    dt_rs_meas_ohm;    /* Locked-rotor measured Rs [Ohm] */

    /* Phase 4: Sensorless SMO & Hardware ABZ Configuration */
    uint32_t abz_cpr;           /* Quadrature counts/rev (4 * lines) for CMFOC 3.1 ABZ */
    float    smo_gain_v;        /* SMO sliding gain [V] */
    float    smo_i_start_a;     /* SMO align & I/f startup current [A] */
    float    smo_handoff_rpm;   /* SMO I/f -> closed-loop handoff speed [RPM] */
    float    smo_pll_bw_hz;     /* SMO quadrature PLL bandwidth [Hz] */

    /* Phase 5: Sensorless Nonlinear Flux Observer (VESC Ortega) Configuration */
    float    flux_gain;         /* Normalized VESC Ortega gain [0.1..10.0] */
    float    flux_i_start_a;    /* Flux observer align & I/f startup current [A] */
    float    flux_handoff_rpm;  /* Flux observer I/f -> closed-loop handoff speed [RPM] */
    float    flux_pll_bw_hz;    /* Flux observer angle-tracking PLL bandwidth [Hz] */
    float    flux_gain_slow;    /* Low-duty adaptive gain floor [0.05..1.0] */

    /* Phase 6: Generic persistent parameters for user-registered feedback sources */
    float    fb_param[FOC_FB_USER_PARAM_COUNT];

    /* Built-in High-Speed Sensorless Six-Step Commutation Configuration (CMF6) */
    float    ss_gain;           /* Virtual-flux Ortega radial gain [0.1..10.0] */
    float    ss_i_start_a;      /* Align & I/f startup current [A] */
    float    ss_handoff_rpm;    /* I/f -> 6-step closed-loop handoff speed [RPM] */
    float    ss_adv_deg;        /* Extra high-speed electronic advance [deg] [0..25] */
    float    ss_pll_bw_hz;      /* High-speed PLL bandwidth [Hz] [15..350] */
    float    ss_spd_scale;      /* Outer 2 kHz speed PI scale factor [0.05..2.0] */
    uint16_t ss_ramp_ms;        /* Startup ramp duration [ms] [150..3000] */
    uint8_t  ss_mod_mode;       /* 0 = 6-step hex square wave, 1 = smooth HS hex */
    uint8_t  ss_reserved;
} foc_config_t;

/* 256-bin Bidirectional ILC Anti-Cogging Table & Calibration State */
typedef struct {
    uint8_t  valid;
    uint8_t  stage;
    uint8_t  ilc_passes;
    uint8_t  reserved;
    float    rms_ma;
    float    peak_ma;
    float    fric_ma;
    double   ref_pos_rad;
    double   stage_start_rad;
    float    pos_int;
    float    lut[FOC_COG_BINS];
    float    fwd_sum[FOC_COG_BINS];
    float    rev_sum[FOC_COG_BINS];
    uint16_t fwd_cnt[FOC_COG_BINS];
    uint16_t rev_cnt[FOC_COG_BINS];
} foc_cog_t;

/* 10-Point Bidirectional Friction Identification State (2 kHz domain) */
typedef struct {
    uint8_t  active_pt;         /* 0 .. 2*FOC_FRIC_PTS - 1 */
    uint8_t  phase;             /* 0=ramp, 1=settle, 2=collect */
    uint8_t  ok;
    uint8_t  err_code;
    uint32_t phase_ticks;
    uint32_t settle_good;
    uint32_t collect_need;
    uint32_t collect_cnt;
    float    ramped_rpm;
    float    target_rpm;
    float    filt_rpm;
    double   iq_sum;
    double   spd_sum;
    float    pos_iq[FOC_FRIC_PTS];
    float    neg_iq[FOC_FRIC_PTS];
    float    pos_rpm[FOC_FRIC_PTS];
    float    neg_rpm[FOC_FRIC_PTS];
} foc_fric_cal_t;

/* 6-Point Closed-Loop Locked-Rotor Deadtime + Rs Identification State (20 kHz domain) */
typedef struct {
    uint8_t  pt_idx;            /* 0 .. FOC_DT_PTS - 1 */
    uint8_t  ok;
    uint8_t  err_code;
    uint8_t  reserved;
    uint32_t ticks;
    float    id_sum;
    float    vd_sum;
    float    bd_sum;
    float    vbus_sum;
    uint32_t cnt;
    float    meas_id[FOC_DT_PTS];
    float    meas_vd[FOC_DT_PTS];
    float    meas_bd[FOC_DT_PTS];
    float    vbus_avg;
} foc_dt_cal_t;

/* Live command targets (RAM-only, cleared/held safely on mode switch) */
typedef struct {
    ctrl_mode_t mode;
    float       target_iq_a;
    float       target_rpm;
    float       target_pos_deg;
    float       mit_p_des;      /* rad */
    float       mit_v_des;      /* rad/s */
    float       mit_kp;         /* N*m / rad */
    float       mit_kd;         /* N*m*s / rad */
    float       mit_t_ff;       /* N*m */
    float       open_vd_v;
    float       open_vq_v;
    float       open_rpm;
} foc_command_t;

/* Multi-turn mechanical observer state (2 kHz domain) */
typedef struct {
    uint8_t  calibrated;
    int8_t   dir;               /* +1 or -1 */
    float    elec_zero;         /* [0, 2*pi) rad */
    float    cal_err_deg;

    uint8_t  valid;
    uint8_t  seeded;
    uint16_t raw;
    uint32_t fail_streak;
    uint32_t glitch_count;
    uint32_t sample_tick;

    /* Exact multi-turn angle: turns * 2*pi + frac_rad (no float32 drift!) */
    int32_t  turns;
    float    frac_rad;
    float    prev_meas_rad;     /* previous glitch-checked raw angle [rad] */
    float    pll_omega;         /* mech rad/s (raw encoder frame) */
    float    omega_filt;        /* filtered mech rad/s (signed electrical-forward frame) */
    float    omega_fast;        /* low-phase-lag 1st-order derivative [rad/s] for MIT damping */
    double   pos_zero_deg;      /* user zero offset [deg] */
} foc_observer_t;

/* Live telemetry snapshot per axis */
typedef struct {
    uint32_t state;
    uint32_t fault;
    uint32_t mode;
    uint32_t bridge_on;
    uint32_t samples;
    uint32_t max_cycles;
    uint32_t min_write_ticks;

    uint32_t raw_u;
    uint32_t raw_v;
    uint32_t zero_u;
    uint32_t zero_v;
    int32_t  iu_ma;
    int32_t  iv_ma;
    uint32_t peak_ma;
    int32_t  id_ma;
    int32_t  iq_ma;
    int32_t  iq_ref_ma;
    int32_t  vd_mv;
    int32_t  vq_mv;
    uint32_t duty_spread_pm;

    uint32_t enc_raw;
    uint32_t enc_valid;
    uint32_t enc_cal;
    int32_t  enc_dir;
    int32_t  enc_zero_mrad;
    int32_t  cal_err_cdeg;

    int32_t  rpm_c10;
    int32_t  rpm_ref_c10;
    int32_t  pos_cdeg;          /* 0.01 deg, multi-turn relative to pos_zero */
    int32_t  pos_ref_cdeg;
    int32_t  theta_e_mrad;

    /* Phase 3 compensation summary */
    uint32_t cog_valid;
    int32_t  cog_rms_c10;
    int32_t  cog_peak_c10;
    int32_t  cog_fric_c10;

    /* Phase 4/5 sensorless observer live diagnostics (SMO or Nonlinear Flux) */
    uint32_t smo_stage;         /* smo_stage_t / flux_obs_stage_t (0..5) */
    int32_t  smo_emf_mv;        /* SMO back-EMF [mV] */
    int32_t  smo_err_mrad;      /* Shadow angle diff vs sensored enc [mrad], 0 if no enc */
    int32_t  flux_lam_uwb;      /* Nonlinear flux observer |eta| magnitude [uWb] */
} axis_telem_t;

const char *foc_state_name(uint32_t st);
const char *foc_mode_name(uint32_t m);
const char *foc_fault_name(uint32_t f);

#endif /* FOC_TYPES_H */
