#include "foc_feedback.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "bsp_board.h"
#include "cmfoc_version.h"
#include "enc_abz.h"
#include "enc_spi.h"
#include "foc_axis.h"
#include "foc_flux_obs.h"
#include "foc_math.h"
#include "foc_sixstep.h"
#include "foc_smo.h"
#include "user_fb_register.h"

static const foc_fb_ops_t *g_fb_table[FOC_FB_MAX_SOURCES];
static foc_axis_t         *g_fb_axes[CMFOC_AXIS_COUNT];
static bool                g_fb_inited = false;

/* ==========================================================================
 * Built-in Feedback Source Adapters (IDs 0..4)
 * ========================================================================== */

static bool fb_hw_cmfoc31_only(void)
{
#if defined(CMFOC_HW_REV_31)
    return true;
#else
    return false;
#endif
}

static bool fb_spi_read_2k(uint8_t axis_idx, const foc_config_t *cfg, uint16_t *raw_12b_out)
{
    (void)cfg;
    return enc_spi_read_12b(axis_idx, raw_12b_out);
}

static bool fb_abz_read_2k(uint8_t axis_idx, const foc_config_t *cfg, uint16_t *raw_12b_out)
{
    return enc_abz_read_12b(axis_idx, cfg->abz_cpr, raw_12b_out);
}

static bool fb_abz_read_rad_2k(uint8_t axis_idx, const foc_config_t *cfg,
                               float *mech_rad_out, uint16_t *raw_12b_out)
{
    return enc_abz_read_rad(axis_idx, cfg->abz_cpr, mech_rad_out, raw_12b_out);
}

static bool fb_abz_read_rad_20k(uint8_t axis_idx, const foc_config_t *cfg, float *mech_rad_out)
{
    return enc_abz_read_rad_isr(axis_idx, cfg->abz_cpr, mech_rad_out);
}

/* ---- Built-in SMO Adapter (ID = 3) -------------------------------------- */
static void fb_smo_sync(uint8_t axis_idx, const foc_config_t *cfg)
{
    if ((axis_idx < CMFOC_AXIS_COUNT) && (g_fb_axes[axis_idx] != NULL)) {
        foc_smo_sync_model(&g_fb_axes[axis_idx]->smo, cfg);
    }
}

static void fb_smo_reset(uint8_t axis_idx, const foc_config_t *cfg, float initial_target_rpm)
{
    if ((axis_idx < CMFOC_AXIS_COUNT) && (g_fb_axes[axis_idx] != NULL)) {
        foc_smo_reset(&g_fb_axes[axis_idx]->smo, cfg, initial_target_rpm);
    }
}

static axis_fault_t fb_smo_step(uint8_t axis_idx, const foc_fb_step_in_t *in, foc_fb_step_out_t *out)
{
    foc_smo_t *s = &g_fb_axes[axis_idx]->smo;
    const axis_fault_t flt = foc_smo_step_20k(
        s, in->cfg, in->cmd, in->ia, in->ib, in->iq_outer_cmd, in->iq_lim,
        &out->theta_e, &out->omega_e, &out->id_ref, &out->iq_ref);
    out->theta_est = s->theta_est;
    out->vd_inj    = 0.0f;
    out->vq_inj    = 0.0f;
    out->stage     = s->stage;
    return flt;
}

static void fb_smo_record_v(uint8_t axis_idx, float va_actual, float vb_actual)
{
    foc_smo_record_voltage_20k(&g_fb_axes[axis_idx]->smo, va_actual, vb_actual);
}

static void fb_smo_snap(uint8_t axis_idx, const foc_config_t *cfg, foc_fb_outer_snap_t *snap)
{
    const foc_smo_t *s = &g_fb_axes[axis_idx]->smo;
    snap->omega_m_filt  = s->omega_m_filt;
    snap->theta_est     = s->theta_est;
    snap->elec_turns    = s->elec_turns;
    snap->stage         = s->stage;
    snap->dir           = s->dir;
    snap->handoff_rpm   = cfg->smo_handoff_rpm;
    snap->i_start_a     = cfg->smo_i_start_a;
    snap->min_rpm       = fmaxf(0.55f * cfg->smo_handoff_rpm, 50.0f);
    snap->spd_kp_scale  = 0.40f;
    snap->spd_ki_scale  = 0.15f;
    snap->diag_emf_mv   = foc_round_i32(s->emf_mag * 1000.0f);
    snap->diag_flux_uwb = 0;
}

static void fb_smo_reversal(uint8_t axis_idx, const foc_config_t *cfg, int8_t new_dir)
{
    foc_smo_request_reversal(&g_fb_axes[axis_idx]->smo, cfg, new_dir);
}

static int fb_smo_fmt_status(uint8_t axis_idx, const axis_telem_t *t, char *buf, size_t sz)
{
    (void)axis_idx;
    return snprintf(buf, sz, " smo(st=%s,emf=%ldmV,err=%ldmrad)",
                    foc_smo_stage_name(t->smo_stage), (long)t->smo_emf_mv, (long)t->smo_err_mrad);
}

/* ---- Built-in VESC Ortega Nonlinear Flux Observer Adapter (ID = 4) ------ */
static void fb_flux_sync(uint8_t axis_idx, const foc_config_t *cfg)
{
    if ((axis_idx < CMFOC_AXIS_COUNT) && (g_fb_axes[axis_idx] != NULL)) {
        foc_flux_obs_sync_model(&g_fb_axes[axis_idx]->flux_obs, cfg);
    }
}

static void fb_flux_reset(uint8_t axis_idx, const foc_config_t *cfg, float initial_target_rpm)
{
    if ((axis_idx < CMFOC_AXIS_COUNT) && (g_fb_axes[axis_idx] != NULL)) {
        foc_flux_obs_reset(&g_fb_axes[axis_idx]->flux_obs, cfg, initial_target_rpm);
    }
}

static axis_fault_t fb_flux_step(uint8_t axis_idx, const foc_fb_step_in_t *in, foc_fb_step_out_t *out)
{
    foc_flux_obs_t *f = &g_fb_axes[axis_idx]->flux_obs;
    const axis_fault_t flt = foc_flux_obs_step_20k(
        f, in->cfg, in->cmd, in->ia, in->ib, in->vbus, in->iq_outer_cmd, in->iq_lim,
        &out->theta_e, &out->omega_e, &out->id_ref, &out->iq_ref);
    out->theta_est = f->theta_est;
    out->vd_inj    = 0.0f;
    out->vq_inj    = 0.0f;
    out->stage     = f->stage;
    return flt;
}

static void fb_flux_record_v(uint8_t axis_idx, float va_actual, float vb_actual)
{
    foc_flux_obs_record_voltage_20k(&g_fb_axes[axis_idx]->flux_obs, va_actual, vb_actual);
}

static void fb_flux_snap(uint8_t axis_idx, const foc_config_t *cfg, foc_fb_outer_snap_t *snap)
{
    const foc_flux_obs_t *f = &g_fb_axes[axis_idx]->flux_obs;
    snap->omega_m_filt  = f->omega_m_filt;
    snap->theta_est     = f->theta_est;
    snap->elec_turns    = f->elec_turns;
    snap->stage         = f->stage;
    snap->dir           = f->dir;
    snap->handoff_rpm   = cfg->flux_handoff_rpm;
    snap->i_start_a     = cfg->flux_i_start_a;
    snap->min_rpm       = fmaxf(0.45f * cfg->flux_handoff_rpm, 20.0f);
    snap->spd_kp_scale  = 0.65f;
    snap->spd_ki_scale  = 0.30f;
    snap->diag_emf_mv   = 0;
    snap->diag_flux_uwb = foc_round_i32(f->flux_mag * 1.0e6f);
}

static void fb_flux_reversal(uint8_t axis_idx, const foc_config_t *cfg, int8_t new_dir)
{
    foc_flux_obs_request_reversal(&g_fb_axes[axis_idx]->flux_obs, cfg, new_dir);
}

static int fb_flux_fmt_status(uint8_t axis_idx, const axis_telem_t *t, char *buf, size_t sz)
{
    (void)axis_idx;
    return snprintf(buf, sz, " flux(st=%s,lam=%ld.%02ldmWb,err=%ldmrad)",
                    foc_flux_obs_stage_name(t->smo_stage),
                    (long)(t->flux_lam_uwb / 1000),
                    (long)labs((long)((t->flux_lam_uwb % 1000) / 10)),
                    (long)t->smo_err_mrad);
}

/* ---- Built-in High-Speed Sensorless Six-Step Adapter (ID = 5) ----------- */
static void fb_sixstep_sync(uint8_t axis_idx, const foc_config_t *cfg)
{
    if ((axis_idx < CMFOC_AXIS_COUNT) && (g_fb_axes[axis_idx] != NULL)) {
        foc_sixstep_sync_model(&g_fb_axes[axis_idx]->sixstep, cfg);
    }
}

static void fb_sixstep_reset(uint8_t axis_idx, const foc_config_t *cfg, float initial_target_rpm)
{
    if ((axis_idx < CMFOC_AXIS_COUNT) && (g_fb_axes[axis_idx] != NULL)) {
        foc_sixstep_reset(&g_fb_axes[axis_idx]->sixstep, cfg, initial_target_rpm);
    }
}

static axis_fault_t fb_sixstep_step(uint8_t axis_idx, const foc_fb_step_in_t *in, foc_fb_step_out_t *out)
{
    foc_sixstep_t *s = &g_fb_axes[axis_idx]->sixstep;
    const axis_fault_t flt = foc_sixstep_step_20k(
        s, in->cfg, in->cmd, in->ia, in->ib, in->vbus, in->iq_outer_cmd, in->iq_lim,
        &out->theta_e, &out->omega_e, &out->id_ref, &out->iq_ref,
        &out->vd_inj, &out->vq_inj, &out->flags);
    out->theta_est = s->theta_est;
    out->stage     = s->stage;
    return flt;
}

static void fb_sixstep_record_v(uint8_t axis_idx, float va_actual, float vb_actual)
{
    foc_sixstep_record_voltage_20k(&g_fb_axes[axis_idx]->sixstep, va_actual, vb_actual);
}

static void fb_sixstep_snap(uint8_t axis_idx, const foc_config_t *cfg, foc_fb_outer_snap_t *snap)
{
    const foc_sixstep_t *s = &g_fb_axes[axis_idx]->sixstep;
    const float spd_sc     = foc_clipf(cfg->ss_spd_scale, 0.05f, 2.00f);
    snap->omega_m_filt  = s->omega_m_filt;
    snap->theta_est     = s->theta_est;
    snap->elec_turns    = s->elec_turns;
    snap->stage         = s->stage;
    snap->dir           = s->dir;
    snap->handoff_rpm   = cfg->ss_handoff_rpm;
    snap->i_start_a     = cfg->ss_i_start_a;
    snap->min_rpm       = fmaxf(0.45f * cfg->ss_handoff_rpm, 40.0f);
    snap->spd_kp_scale  = spd_sc;
    snap->spd_ki_scale  = 0.50f * spd_sc;
    snap->diag_emf_mv   = foc_round_i32(fabsf(s->pll_omega * s->lambda_est) * 1000.0f);
    snap->diag_flux_uwb = foc_round_i32(s->flux_mag * 1.0e6f);
}

static void fb_sixstep_reversal(uint8_t axis_idx, const foc_config_t *cfg, int8_t new_dir)
{
    foc_sixstep_request_reversal(&g_fb_axes[axis_idx]->sixstep, cfg, new_dir);
}

static int fb_sixstep_fmt_status(uint8_t axis_idx, const axis_telem_t *t, char *buf, size_t sz)
{
    if ((axis_idx >= CMFOC_AXIS_COUNT) || (g_fb_axes[axis_idx] == NULL)) { return 0; }
    const foc_sixstep_t *s  = &g_fb_axes[axis_idx]->sixstep;
    const int32_t trim_d10  = foc_round_i32(s->timing_trim_rad * FOC_RAD_TO_DEG * 10.0f);
    const long    trim_abs  = labs((long)trim_d10);
    const char   *trim_sign = (trim_d10 < 0) ? "-" : "";
    return snprintf(buf, sz, " ss(st=%s,sec=%u,mod=%u,trim=%s%ld.%lddeg,lam=%ld.%02ldmWb,err=%ldmrad)",
                    foc_fb_stage_name(t->smo_stage),
                    (unsigned)s->sector,
                    (unsigned)s->mod_mode,
                    trim_sign,
                    trim_abs / 10L,
                    trim_abs % 10L,
                    (long)(t->flux_lam_uwb / 1000),
                    (long)labs((long)((t->flux_lam_uwb % 1000) / 10)),
                    (long)t->smo_err_mrad);
}

/* Built-in descriptors (Flash const) */
static const foc_fb_ops_t g_builtin_as5600 = {
    .id              = (uint8_t)SENSOR_AS5600_I2C,
    .name            = "AS5600",
    .aliases         = { NULL, NULL, NULL },
    .kind            = FOC_FB_KIND_ENCODER,
    .caps            = FOC_FB_CAP_POS_MIT | FOC_FB_CAP_CLOSED_FF,
    .param_names     = { NULL },
    .is_hw_supported = NULL,
    .read_enc_2k     = NULL /* Batch-polled via enc_as5600_read_mask() in app_drive.c */
};

static const foc_fb_ops_t g_builtin_spi = {
    .id              = (uint8_t)SENSOR_SPI_MAG,
    .name            = "SPI",
    .aliases         = { NULL, NULL, NULL },
    .kind            = FOC_FB_KIND_ENCODER,
    .caps            = FOC_FB_CAP_POS_MIT | FOC_FB_CAP_CLOSED_FF,
    .param_names     = { NULL },
    .is_hw_supported = NULL,
    .read_enc_2k     = fb_spi_read_2k
};

static const foc_fb_ops_t g_builtin_abz = {
    .id               = (uint8_t)SENSOR_ABZ_ENC,
    .name             = "ABZ",
    .aliases          = { NULL, NULL, NULL },
    .kind             = FOC_FB_KIND_ENCODER,
    .caps             = FOC_FB_CAP_POS_MIT | FOC_FB_CAP_INCREMENTAL | FOC_FB_CAP_CLOSED_FF,
    .param_names      = { NULL },
    .is_hw_supported  = fb_hw_cmfoc31_only,
    .read_enc_2k      = fb_abz_read_2k,
    .read_enc_rad_2k  = fb_abz_read_rad_2k,
    .read_enc_rad_20k = fb_abz_read_rad_20k
};

static const foc_fb_ops_t g_builtin_smo = {
    .id                 = (uint8_t)SENSOR_SENSORLESS_SMO,
    .name               = "SENSORLESS",
    .aliases            = { "SMO", NULL, NULL },
    .kind               = FOC_FB_KIND_SENSORLESS,
    .caps               = FOC_FB_CAP_LOW_R_IF_DAMP,
    .param_names        = { NULL },
    .is_hw_supported    = NULL,
    .sync_model         = fb_smo_sync,
    .reset              = fb_smo_reset,
    .step_20k           = fb_smo_step,
    .record_voltage_20k = fb_smo_record_v,
    .snapshot_2k        = fb_smo_snap,
    .request_reversal   = fb_smo_reversal,
    .format_status      = fb_smo_fmt_status
};

static const foc_fb_ops_t g_builtin_flux = {
    .id                 = (uint8_t)SENSOR_SENSORLESS_FLUX,
    .name               = "FLUX",
    .aliases            = { "NFO", "ORTEGA", NULL },
    .kind               = FOC_FB_KIND_SENSORLESS,
    .caps               = FOC_FB_CAP_LOW_R_IF_DAMP | FOC_FB_CAP_REGEN_BRAKE,
    .param_names        = { NULL },
    .is_hw_supported    = NULL,
    .sync_model         = fb_flux_sync,
    .reset              = fb_flux_reset,
    .step_20k           = fb_flux_step,
    .record_voltage_20k = fb_flux_record_v,
    .snapshot_2k        = fb_flux_snap,
    .request_reversal   = fb_flux_reversal,
    .format_status      = fb_flux_fmt_status
};

static const foc_fb_ops_t g_builtin_sixstep = {
    .id                 = (uint8_t)SENSOR_SENSORLESS_SIXSTEP,
    .name               = "SIXSTEP",
    .aliases            = { "BLDC6", "HS6", NULL },
    .kind               = FOC_FB_KIND_SENSORLESS,
    .caps               = FOC_FB_CAP_LOW_R_IF_DAMP | FOC_FB_CAP_REGEN_BRAKE,
    .param_names        = { NULL },
    .is_hw_supported    = NULL,
    .sync_model         = fb_sixstep_sync,
    .reset              = fb_sixstep_reset,
    .step_20k           = fb_sixstep_step,
    .record_voltage_20k = fb_sixstep_record_v,
    .snapshot_2k        = fb_sixstep_snap,
    .request_reversal   = fb_sixstep_reversal,
    .format_status      = fb_sixstep_fmt_status
};

/* ==========================================================================
 * Registry Core
 * ========================================================================== */

static bool name_collides(const char *cand)
{
    if ((cand == NULL) || (cand[0] == '\0')) { return false; }
    for (uint8_t i = 0U; i < FOC_FB_MAX_SOURCES; ++i) {
        const foc_fb_ops_t *e = g_fb_table[i];
        if (e == NULL) { continue; }
        if ((e->name != NULL) && (strcmp(e->name, cand) == 0)) { return true; }
        for (unsigned a = 0U; a < 3U; ++a) {
            if ((e->aliases[a] != NULL) && (strcmp(e->aliases[a], cand) == 0)) { return true; }
        }
    }
    return false;
}

void foc_fb_registry_init(void)
{
    if (g_fb_inited) { return; }
    memset(g_fb_table, 0, sizeof(g_fb_table));
    g_fb_table[SENSOR_AS5600_I2C]      = &g_builtin_as5600;
    g_fb_table[SENSOR_SPI_MAG]         = &g_builtin_spi;
    g_fb_table[SENSOR_ABZ_ENC]         = &g_builtin_abz;
    g_fb_table[SENSOR_SENSORLESS_SMO]     = &g_builtin_smo;
    g_fb_table[SENSOR_SENSORLESS_FLUX]    = &g_builtin_flux;
    g_fb_table[SENSOR_SENSORLESS_SIXSTEP] = &g_builtin_sixstep;
    g_fb_inited = true;

    /* Register user-developed feedback sources from firmware/user_algos/ */
    user_fb_register_all();
}

void foc_fb_bind_axis(uint8_t axis_idx, struct foc_axis_s *ax)
{
    if (axis_idx < CMFOC_AXIS_COUNT) {
        g_fb_axes[axis_idx] = ax;
    }
}

void foc_fb_init_hardware_all(void)
{
    for (uint8_t i = 0U; i < FOC_FB_MAX_SOURCES; ++i) {
        const foc_fb_ops_t *e = g_fb_table[i];
        if ((e == NULL) || (e->init == NULL)) { continue; }
        if ((e->is_hw_supported != NULL) && !e->is_hw_supported()) { continue; }
        for (uint8_t ax = 0U; ax < CMFOC_AXIS_COUNT; ++ax) {
            e->init(ax);
        }
    }
}

int foc_fb_register(const foc_fb_ops_t *ops)
{
    if ((ops == NULL) || (ops->name == NULL) || (ops->name[0] == '\0')) {
        return -1;
    }
    /* Validate required callbacks by kind */
    if (ops->kind == FOC_FB_KIND_SENSORLESS) {
        if ((ops->step_20k == NULL) || (ops->snapshot_2k == NULL)) {
            return -2;
        }
    } else if (ops->kind == FOC_FB_KIND_ENCODER) {
        if ((ops->read_enc_2k == NULL) && (ops->read_enc_rad_2k == NULL)) {
            return -3;
        }
    } else {
        return -4;
    }

    /* Check name & alias uniqueness */
    if (name_collides(ops->name)) { return -5; }
    for (unsigned a = 0U; a < 3U; ++a) {
        if (name_collides(ops->aliases[a])) { return -5; }
    }

    uint8_t slot = FOC_FB_ID_AUTO;
    if (ops->id == FOC_FB_ID_AUTO) {
        for (uint8_t i = (uint8_t)SENSOR_USER_BASE; i < FOC_FB_MAX_SOURCES; ++i) {
            if (g_fb_table[i] == NULL) {
                slot = i;
                break;
            }
        }
    } else if ((ops->id >= (uint8_t)SENSOR_USER_BASE) && (ops->id < FOC_FB_MAX_SOURCES)) {
        if (g_fb_table[ops->id] == NULL) {
            slot = ops->id;
        }
    }
    if (slot >= FOC_FB_MAX_SOURCES) {
        return -6;
    }

    g_fb_table[slot] = ops;
    return (int)slot;
}

const foc_fb_ops_t *foc_fb_get(uint8_t id)
{
    if (id >= FOC_FB_MAX_SOURCES) { return NULL; }
    return g_fb_table[id];
}

const foc_fb_ops_t *foc_fb_find_by_name(const char *token, uint8_t *id_out)
{
    if ((token == NULL) || (token[0] == '\0')) { return NULL; }

    /* Allow numeric ID lookup (e.g. "SENSOR 1 5") */
    if ((token[0] >= '0') && (token[0] <= '9')) {
        char *ep = NULL;
        const unsigned long v = strtoul(token, &ep, 10);
        if ((ep != NULL) && (*ep == '\0') && (v < FOC_FB_MAX_SOURCES) && (g_fb_table[v] != NULL)) {
            if (id_out != NULL) { *id_out = (uint8_t)v; }
            return g_fb_table[v];
        }
    }

    for (uint8_t i = 0U; i < FOC_FB_MAX_SOURCES; ++i) {
        const foc_fb_ops_t *e = g_fb_table[i];
        if (e == NULL) { continue; }
        if ((e->name != NULL) && (strcmp(e->name, token) == 0)) {
            if (id_out != NULL) { *id_out = i; }
            return e;
        }
        for (unsigned a = 0U; a < 3U; ++a) {
            if ((e->aliases[a] != NULL) && (strcmp(e->aliases[a], token) == 0)) {
                if (id_out != NULL) { *id_out = i; }
                return e;
            }
        }
    }
    return NULL;
}

uint8_t foc_fb_count(void)
{
    uint8_t n = 0U;
    for (uint8_t i = 0U; i < FOC_FB_MAX_SOURCES; ++i) {
        if (g_fb_table[i] != NULL) { ++n; }
    }
    return n;
}

void foc_fb_sync_all_models(uint8_t axis_idx, const foc_config_t *cfg)
{
    if ((axis_idx >= CMFOC_AXIS_COUNT) || (cfg == NULL)) { return; }
    for (uint8_t i = 0U; i < FOC_FB_MAX_SOURCES; ++i) {
        const foc_fb_ops_t *e = g_fb_table[i];
        if ((e != NULL) && (e->sync_model != NULL)) {
            e->sync_model(axis_idx, cfg);
        }
    }
}

void foc_fb_apply_default_params(uint8_t id, float params[FOC_FB_USER_PARAM_COUNT])
{
    if (params == NULL) { return; }
    for (unsigned k = 0U; k < FOC_FB_USER_PARAM_COUNT; ++k) {
        params[k] = 0.0f;
    }
    const foc_fb_ops_t *e = foc_fb_get(id);
    if ((e != NULL) && (e->set_default_params != NULL)) {
        e->set_default_params(params);
    }
}

bool foc_fb_validate_params(uint8_t id, float params[FOC_FB_USER_PARAM_COUNT])
{
    if (params == NULL) { return false; }
    for (unsigned k = 0U; k < FOC_FB_USER_PARAM_COUNT; ++k) {
        if (!isfinite(params[k])) {
            params[k] = 0.0f;
        }
    }
    const foc_fb_ops_t *e = foc_fb_get(id);
    if ((e != NULL) && (e->validate_params != NULL)) {
        return e->validate_params(params);
    }
    return true;
}

const char *foc_fb_stage_name(uint32_t stage)
{
    static const char *const names[] = {
        "IDLE", "ALIGN", "RAMP", "ACQ", "BLEND", "CLOSED"
    };
    return (stage < (sizeof(names) / sizeof(names[0]))) ? names[stage] : "?";
}

/* ==========================================================================
 * sensor_iface.h Query Functions (Registry-Backed)
 * ========================================================================== */

bool sensor_type_is_sensorless(uint8_t s)
{
    const foc_fb_ops_t *e = foc_fb_get(s);
    if (e != NULL) {
        return (e->kind == FOC_FB_KIND_SENSORLESS);
    }
    return (s == (uint8_t)SENSOR_SENSORLESS_SMO) ||
           (s == (uint8_t)SENSOR_SENSORLESS_FLUX) ||
           (s == (uint8_t)SENSOR_SENSORLESS_SIXSTEP);
}

bool sensor_type_supports_pos_mit(uint8_t s)
{
    const foc_fb_ops_t *e = foc_fb_get(s);
    if (e != NULL) {
        return (e->caps & FOC_FB_CAP_POS_MIT) != 0U;
    }
    return !sensor_type_is_sensorless(s);
}

bool sensor_type_is_incremental(uint8_t s)
{
    const foc_fb_ops_t *e = foc_fb_get(s);
    if (e != NULL) {
        return (e->caps & FOC_FB_CAP_INCREMENTAL) != 0U;
    }
    return (s == (uint8_t)SENSOR_ABZ_ENC);
}

const char *sensor_type_name(uint8_t s)
{
    const foc_fb_ops_t *e = foc_fb_get(s);
    if ((e != NULL) && (e->name != NULL)) {
        return e->name;
    }
    return "UNKNOWN";
}

bool sensor_type_supported_now(uint8_t s)
{
    const foc_fb_ops_t *e = foc_fb_get(s);
    if (e == NULL) { return false; }
    if (e->is_hw_supported != NULL) {
        return e->is_hw_supported();
    }
    return true;
}
