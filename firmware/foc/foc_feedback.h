#ifndef FOC_FEEDBACK_H
#define FOC_FEEDBACK_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "foc_types.h"

/* ==========================================================================
 * CMFOC_Prog Unified Feedback Source Plugin Registry
 *
 * Allows built-in sensors/observers (AS5600, SPI, ABZ, SMO, FLUX) AND
 * user-developed algorithms (HFI, EKF, MRAS, Active Flux, ESO, Hall,
 * BiSS-C, Tamagawa, etc.) to register into the FOC pipeline via a single
 * static const descriptor with O(1) ISR dispatch and zero heap allocation.
 *
 * See README_FEEDBACK_PLUGIN.md for the complete agent/developer guide.
 * ========================================================================== */

#define FOC_FB_MAX_SOURCES      ((uint8_t)SENSOR_MAX_COUNT)
#define FOC_FB_ID_AUTO          0xFFU

/* Feedback source execution domain */
typedef enum {
    FOC_FB_KIND_ENCODER    = 0U, /* 2 kHz mechanical angle [0..4095] -> feeds foc_observer_t */
    FOC_FB_KIND_SENSORLESS = 1U  /* 20 kHz ISR observer/estimator -> outputs theta_e/omega_e/id/iq */
} foc_fb_kind_t;

/* Standardized sensorless startup/lock stage (matches smo_stage_t & flux_obs_stage_t) */
typedef enum {
    FOC_FB_STAGE_IDLE   = 0U,
    FOC_FB_STAGE_ALIGN  = 1U,
    FOC_FB_STAGE_RAMP   = 2U,
    FOC_FB_STAGE_ACQ    = 3U,
    FOC_FB_STAGE_BLEND  = 4U,
    FOC_FB_STAGE_CLOSED = 5U
} foc_fb_stage_t;

/* Capability bitflags for foc_fb_ops_t.caps */
#define FOC_FB_CAP_POS_MIT        (1U << 0) /* Allows MODE_POS and MODE_MIT (encoders or zero-speed HFI) */
#define FOC_FB_CAP_INCREMENTAL    (1U << 1) /* Origin lost across MCU reset -> Flash load clears elec_zero */
#define FOC_FB_CAP_REGEN_BRAKE    (1U << 2) /* Sensorless outer loop permits bidirectional braking in CLOSED */
#define FOC_FB_CAP_LOW_R_IF_DAMP  (1U << 3) /* Enable low-R (<1 Ohm) hybrid passive q-damping in RAMP/ACQ */
#define FOC_FB_CAP_CLOSED_FF      (1U << 4) /* Enable dq decoupling + BEMF feedforward when CLOSED */

/* Inputs passed to sensorless step_20k inside the PWM-rate ADC ISR */
typedef struct {
    const foc_config_t  *cfg;
    const foc_command_t *cmd;
    float                ia;            /* Clarke alpha phase current [A] */
    float                ib;            /* Clarke beta phase current [A] */
    float                vbus;          /* Measured DC bus voltage [V] */
    float                iq_outer_cmd;  /* q-axis current reference from 2 kHz outer loop [A] */
    float                iq_lim;        /* Thermal-derated current limit [A] */
} foc_fb_step_in_t;

/* Optional per-tick output flags in foc_fb_step_out_t.flags */
#define FOC_FB_OUT_DIRECT_DQ_VOLT (1U << 0) /* Bypass dq current PI; apply (vd_inj, vq_inj) directly at theta_e */
#define FOC_FB_OUT_HEX_OVERMOD    (1U << 1) /* Allow hexagonal 6-step overmodulation up to BSP_MAX_DUTY_SPREAD */

/* Outputs produced by sensorless step_20k inside the PWM-rate ADC ISR */
typedef struct {
    float   theta_e;    /* Electrical commutation angle for Park/InvPark [-pi, pi] [rad] */
    float   omega_e;    /* Electrical angular velocity [rad/s] */
    float   id_ref;     /* d-axis current reference [A] */
    float   iq_ref;     /* q-axis current reference [A] */
    float   theta_est;  /* Pure observer angle estimate [-pi, pi] [rad] (shadow err vs encoder) */
    float   vd_inj;     /* Optional d-axis carrier/direct voltage [V] (HFI or FOC_FB_OUT_DIRECT_DQ_VOLT) */
    float   vq_inj;     /* Optional q-axis carrier/direct voltage [V] (HFI or FOC_FB_OUT_DIRECT_DQ_VOLT) */
    uint8_t stage;      /* foc_fb_stage_t (0..5) */
    uint8_t flags;      /* Optional FOC_FB_OUT_* bitmask (0 = standard dq current PI + SVPWM) */
    uint8_t reserved[2];
} foc_fb_step_out_t;

/* Atomic snapshot copied under __disable_irq() at 2 kHz for sensorless outer loop & telemetry */
typedef struct {
    float   omega_m_filt;   /* Filtered mechanical angular velocity [rad/s] */
    float   theta_est;      /* Estimated electrical angle [-pi, pi] [rad] */
    int32_t elec_turns;     /* Multi-turn electrical revolution wrap counter */
    uint8_t stage;          /* foc_fb_stage_t (0..5) */
    int8_t  dir;            /* Active startup/run direction (+1 or -1) */
    uint8_t reserved[2];
    float   handoff_rpm;    /* Speed held during BLEND [RPM] (0 if no I/f startup) */
    float   i_start_a;      /* Startup current used to pre-seed speed PI [A] */
    float   min_rpm;        /* Minimum closed-loop speed [RPM] (0 = zero-speed capable, e.g. HFI) */
    float   spd_kp_scale;   /* Scale factor on cfg->spd_kp (default 1.0 if <= 0) */
    float   spd_ki_scale;   /* Scale factor on cfg->spd_ki (default 1.0 if <= 0) */
    int32_t diag_emf_mv;    /* Optional diagnostic: BEMF [mV] stored in t->smo_emf_mv */
    int32_t diag_flux_uwb;  /* Optional diagnostic: flux [uWb] stored in t->flux_lam_uwb */
} foc_fb_outer_snap_t;

struct foc_axis_s;

/* Static const feedback source descriptor (lives in Flash; 0 bytes RAM per descriptor) */
typedef struct {
    /* Identity: 0..4 reserved for built-ins; 5..15 or FOC_FB_ID_AUTO for user plugins */
    uint8_t       id;
    const char   *name;                             /* Primary uppercase CLI token (e.g. "HFI", "EKF") */
    const char   *aliases[3];                       /* Optional uppercase CLI aliases (NULL-padded) */
    foc_fb_kind_t kind;                             /* FOC_FB_KIND_ENCODER or FOC_FB_KIND_SENSORLESS */
    uint32_t      caps;                             /* Bitmask of FOC_FB_CAP_* */
    const char   *param_names[FOC_FB_USER_PARAM_COUNT]; /* Optional names for cfg->fb_param[0..7] */

    /* Lifecycle & configuration callbacks (optional if NULL) */
    bool (*is_hw_supported)(void);
    void (*init)(uint8_t axis_idx);
    void (*set_default_params)(float params[FOC_FB_USER_PARAM_COUNT]);
    bool (*validate_params)(float params[FOC_FB_USER_PARAM_COUNT]);
    void (*sync_model)(uint8_t axis_idx, const foc_config_t *cfg);
    void (*reset)(uint8_t axis_idx, const foc_config_t *cfg, float initial_target_rpm);

    /* Encoder-domain callbacks (at least one of read_enc_2k / read_enc_rad_2k required for user encoders):
     *   - read_enc_2k:     legacy 12-bit [0..4095] mechanical angle at 2 kHz
     *   - read_enc_rad_2k: optional full-resolution [0, 2*pi) rad + 12-bit telemetry count at 2 kHz
     *   - read_enc_rad_20k: optional ISR-safe O(1) float32 [0, 2*pi) rad read inside 20 kHz ADC ISR */
    bool (*read_enc_2k)(uint8_t axis_idx, const foc_config_t *cfg, uint16_t *raw_12b_out);
    bool (*read_enc_rad_2k)(uint8_t axis_idx, const foc_config_t *cfg, float *mech_rad_out, uint16_t *raw_12b_out);
    bool (*read_enc_rad_20k)(uint8_t axis_idx, const foc_config_t *cfg, float *mech_rad_out);

    /* Sensorless-domain callbacks (step_20k & snapshot_2k required for FOC_FB_KIND_SENSORLESS)
     * HARD REAL-TIME INVARIANT: step_20k & record_voltage_20k run inside 20 kHz ADC_IRQn!
     *   - Use single-precision float32 ONLY (NO double, NO printf, NO blocking loops).
     *   - Use BSP_PWM_DT_S / BSP_PWM_HZ (PWM frequency is runtime-adjustable 10..30 kHz).
     *   - snapshot_2k & request_reversal run inside __disable_irq() -> O(1) copy only! */
    axis_fault_t (*step_20k)(uint8_t axis_idx, const foc_fb_step_in_t *in, foc_fb_step_out_t *out);
    void         (*record_voltage_20k)(uint8_t axis_idx, float va_actual, float vb_actual);
    void         (*snapshot_2k)(uint8_t axis_idx, const foc_config_t *cfg, foc_fb_outer_snap_t *snap);
    void         (*request_reversal)(uint8_t axis_idx, const foc_config_t *cfg, int8_t new_dir);

    /* Optional STATUS diagnostic suffix formatter (appends to M1/M2 STATUS line) */
    int (*format_status)(uint8_t axis_idx, const axis_telem_t *t, char *buf, size_t sz);
} foc_fb_ops_t;

/* ---- Registry Management API -------------------------------------------- */
void                foc_fb_registry_init(void);
void                foc_fb_bind_axis(uint8_t axis_idx, struct foc_axis_s *ax);
void                foc_fb_init_hardware_all(void);

/* Register a user feedback source (call from user_fb_register_all()).
 * Returns assigned slot ID [5..15] on success, or negative error code on failure. */
int                 foc_fb_register(const foc_fb_ops_t *ops);

/* O(1) lookup by numeric ID (ISR-safe) */
const foc_fb_ops_t *foc_fb_get(uint8_t id);

/* Lookup by uppercase CLI name, alias, or decimal ID string; returns NULL if not found */
const foc_fb_ops_t *foc_fb_find_by_name(const char *token, uint8_t *id_out);

/* Count of registered sources (built-in + user) */
uint8_t             foc_fb_count(void);

/* Refresh model coefficients for all registered sources on axis_idx */
void                foc_fb_sync_all_models(uint8_t axis_idx, const foc_config_t *cfg);

/* Apply default/validated fb_param values for a given source */
void                foc_fb_apply_default_params(uint8_t id, float params[FOC_FB_USER_PARAM_COUNT]);
bool                foc_fb_validate_params(uint8_t id, float params[FOC_FB_USER_PARAM_COUNT]);

/* Human-readable stage name ("IDLE".."CLOSED") */
const char         *foc_fb_stage_name(uint32_t stage);

#endif /* FOC_FEEDBACK_H */
