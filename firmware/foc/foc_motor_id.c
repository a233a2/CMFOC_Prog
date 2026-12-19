#include "foc_motor_id.h"

#include <math.h>
#include <string.h>

#include "bsp_board.h"
#include "foc_axis.h"
#include "foc_comp.h"
#include "foc_math.h"

/* Stage timing constants (20 kHz PWM ticks) */
#define MID_RS_RAMP_MAX_TICKS   BSP_MS_TO_PWM_TICKS(900U)
#define MID_RS_SETTLE_TICKS     BSP_MS_TO_PWM_TICKS(140U)
#define MID_RS_AVG_TICKS        BSP_MS_TO_PWM_TICKS(200U)
#define MID_RS_TOTAL_TICKS      (MID_RS_SETTLE_TICKS + MID_RS_AVG_TICKS)

#define MID_PP_HOLD_TICKS       BSP_MS_TO_PWM_TICKS(350U)
#define MID_PP_SETTLE_TICKS     BSP_MS_TO_PWM_TICKS(200U)
#define MID_PP_ELEC_HZ          2.2f   /* Gentle 2.2 Hz electrical sweep (avoids cogging slip on low-Kt motors; 1 full mech rev cancels 100% eccentricity) */
#define MID_PP_MAX_ELEC_REVS    28.0f  /* Safety ceiling for ultra-high-PP motors */
#define MID_PP_STALL_ELEC_REVS  4.0f   /* Early stall check if encoder barely moves after 4 elec revs */

#define MID_FLUX_PREP_TICKS     BSP_MS_TO_PWM_TICKS(180U)
#define MID_FLUX_SETTLE_TICKS   BSP_MS_TO_PWM_TICKS(350U)
#define MID_FLUX_AVG_TICKS      BSP_MS_TO_PWM_TICKS(400U)
#define MID_FLUX_TOTAL_TICKS    (MID_FLUX_SETTLE_TICKS + MID_FLUX_AVG_TICKS)

#define MID_COOLDOWN_TICKS      BSP_MS_TO_PWM_TICKS(80U)

static const float g_rs_fracs[3] = { 1.00f, 0.72f, 0.44f };

/* Precomputed DFT cos/sin tables for periods 8 (2.5 kHz), 12 (1.67 kHz), 20 (1.0 kHz)
 * Zero trig calls in 20 kHz ISR! */
static const float g_cos8[8] = {
     1.0000000f,  0.7071068f,  0.0000000f, -0.7071068f,
    -1.0000000f, -0.7071068f,  0.0000000f,  0.7071068f
};
static const float g_sin8[8] = {
     0.0000000f,  0.7071068f,  1.0000000f,  0.7071068f,
     0.0000000f, -0.7071068f, -1.0000000f, -0.7071068f
};
static const float g_cos12[12] = {
     1.0000000f,  0.8660254f,  0.5000000f,  0.0000000f, -0.5000000f, -0.8660254f,
    -1.0000000f, -0.8660254f, -0.5000000f,  0.0000000f,  0.5000000f,  0.8660254f
};
static const float g_sin12[12] = {
     0.0000000f,  0.5000000f,  0.8660254f,  1.0000000f,  0.8660254f,  0.5000000f,
     0.0000000f, -0.5000000f, -0.8660254f, -1.0000000f, -0.8660254f, -0.5000000f
};
static const float g_cos20[20] = {
     1.0000000f,  0.9510565f,  0.8090170f,  0.5877853f,  0.3090170f,
     0.0000000f, -0.3090170f, -0.5877853f, -0.8090170f, -0.9510565f,
    -1.0000000f, -0.9510565f, -0.8090170f, -0.5877853f, -0.3090170f,
     0.0000000f,  0.3090170f,  0.5877853f,  0.8090170f,  0.9510565f
};
static const float g_sin20[20] = {
     0.0000000f,  0.3090170f,  0.5877853f,  0.8090170f,  0.9510565f,
     1.0000000f,  0.9510565f,  0.8090170f,  0.5877853f,  0.3090170f,
     0.0000000f, -0.3090170f, -0.5877853f, -0.8090170f, -0.9510565f,
    -1.0000000f, -0.9510565f, -0.8090170f, -0.5877853f, -0.3090170f
};
static const float *const g_ls_cos_tabs[3] = { g_cos8, g_cos12, g_cos20 };
static const float *const g_ls_sin_tabs[3] = { g_sin8, g_sin12, g_sin20 };
/* Exact ZOH sinc(pi / period) for periods 8, 12, 20 */
static const float g_ls_sinc[3] = { 0.9744954f, 0.9886159f, 0.9958927f };

const char *foc_motor_id_err_name(uint32_t code)
{
    static const char *const names[] = {
        "NONE", "OPEN_PHASE", "RS_RANGE", "LS_RANGE", "ENC_LOSS", "PP_FAIL", "FLUX_FAIL"
    };
    return (code < (sizeof(names) / sizeof(names[0]))) ? names[code] : "UNKNOWN";
}

const char *foc_motor_id_step_name(uint32_t step)
{
    static const char *const names[] = {
        "IDLE", "RS", "LS", "PP", "FLUX", "DONE"
    };
    return (step < (sizeof(names) / sizeof(names[0]))) ? names[step] : "?";
}

static void mid_apply_dt_comp(float dt_ns, float iu, float iv, float vbus,
                              float *va, float *vb)
{
    if ((dt_ns <= 10.0f) || (vbus <= 6.0f)) { return; }
    const float inv_b = 1.0f / FOC_DEF_DT_BLEND_A;
    const float iw    = -(iu + iv);
    float su = foc_clipf(iu * inv_b, -1.0f, 1.0f);
    float sv = foc_clipf(iv * inv_b, -1.0f, 1.0f);
    const float sw = foc_clipf(iw * inv_b, -1.0f, 1.0f);
    const float cm = (su + sv + sw) * (1.0f / 3.0f);
    su -= cm;
    sv -= cm;
    const float ba = su;
    const float bb = (su + 2.0f * sv) * FOC_INV_SQRT3;
    const float v_phase = vbus * (float)BSP_PWM_HZ * (dt_ns * 1.0e-9f);
    *va += v_phase * ba;
    *vb += v_phase * bb;
}

static void mid_compute_recommendations(foc_motor_id_t *m, const foc_config_t *cfg)
{
    const float rs   = fmaxf(m->res_rs_ohm, 0.02f);
    const float ls   = fmaxf(m->res_ls_h, 5.0e-6f);
    const float pp   = (float)((m->res_pp > 0U) ? m->res_pp : 1U);
    const float flux = fmaxf(m->res_flux_wb, 1.0e-4f);
    const float vbus = fmaxf(m->vbus_avg, 12.0f);

    m->res_kt_nm_a  = 1.5f * pp * flux;
    /* Standard line-to-line RMS KV approximation: 60 / (2*pi*sqrt(3)*PP*psi) */
    m->res_kv_rpm_v = 60.0f / (FOC_TWO_PI * 1.7320508f * pp * flux);

    /* IMC bandwidth: low-L motors have small kp so 400 Hz stays ultra-quiet while rejecting
     * high-speed BEMF/deadtime disturbances; high-L gimbal motors stay at 200-250 Hz. */
    float bw = 250.0f;
    if (ls < 1.5e-4f) {
        bw = 400.0f;
    } else if ((rs / ls) > 4000.0f) {
        bw = 200.0f;
    }
    m->rec_cur_bw_hz = bw;

    /* SMO sliding gain: >= 1.5x BEMF at 1200 RPM, bounded safely inside bus headroom */
    const float we_ref = 1200.0f * FOC_RPM_TO_RADS * pp;
    const float e_ref  = we_ref * flux;
    m->rec_smo_gain_v  = foc_clipf(1.5f * e_ref, 2.8f, fminf(0.55f * vbus, 12.0f));

    /* SMO startup current: low-Kt (>1200 KV) motors need full 0.80 A to clear friction + accel cleanly */
    const float hard_cal = fminf(cfg->iq_limit_a, BSP_HARD_CAL_A);
    const float i_rec    = (flux < 0.00065f) ? fmaxf(m->i_test_eff, 0.80f) : (0.75f * m->i_test_eff);
    m->rec_smo_i_start_a = foc_clipf(i_rec, 0.25f, fmaxf(hard_cal, 0.25f));

    /* SMO handoff RPM: target ~0.85 V BEMF for crisp PLL lock (up to 1500 RPM for 2000+ KV motors) */
    const float rpm_ho = (60.0f * 0.85f) / (FOC_TWO_PI * pp * flux);
    m->rec_smo_handoff_rpm = foc_clipf(rpm_ho, 180.0f, 1500.0f);
    m->rec_smo_pll_bw_hz   = (flux < 0.0020f) ? 35.0f : 22.0f;

    /* VESC Nonlinear Flux Observer recommendations (normalized gain = 1.0 across all lambdas!) */
    m->rec_flux_gain        = FOC_DEF_FLUX_GAIN;
    m->rec_flux_handoff_rpm = foc_clipf(0.45f * rpm_ho, 60.0f, 600.0f);
    m->rec_flux_pll_bw_hz   = (flux < 0.0020f) ? 60.0f : 40.0f;

    /* Confidence score 0..100 */
    int score = 100;
    if (m->warn_flags & FOC_MID_WARN_CURRENT_CLAMPED) { score -= 5; }
    if (m->warn_flags & FOC_MID_WARN_RS_RESIDUAL)     { score -= 12; }
    if (m->warn_flags & FOC_MID_WARN_LOW_SNR_LS)      { score -= 15; }
    if (m->warn_flags & FOC_MID_WARN_PP_NOISY)        { score -= 12; }
    if (m->warn_flags & FOC_MID_WARN_FLUX_LOW_EMF)    { score -= 10; }
    if (m->warn_flags & FOC_MID_WARN_FLUX_SLIP)       { score -= 25; }
    if (score < 20) { score = 20; }
    m->qual_score = (uint8_t)score;
}

static void mid_setup_ls_stage(foc_motor_id_t *m)
{
    /* Select injection half-period based on measured Rs (zero trig in ISR!) */
    if (m->res_rs_ohm < 0.50f) {
        m->ls_half_ticks = 4U;  /* 2.50 kHz (8 ticks/cycle) */
        m->ls_tab_idx    = 0U;
    } else if (m->res_rs_ohm < 2.50f) {
        m->ls_half_ticks = 6U;  /* 1.67 kHz (12 ticks/cycle) */
        m->ls_tab_idx    = 1U;
    } else {
        m->ls_half_ticks = 10U; /* 1.00 kHz (20 ticks/cycle) */
        m->ls_tab_idx    = 2U;
    }
    m->ls_period = (uint8_t)(2U * m->ls_half_ticks);

    m->ls_id_bias    = fmaxf(0.45f * m->i_test_eff, 0.14f);
    m->ls_vd_bias    = m->res_rs_ohm * m->ls_id_bias + fmaxf(m->res_v_dt_d, 0.0f);
    /* Start gently (30 mV floor) so ultra-low-R/low-L racing motors (0.05 Ohm / 15 uH) never spike OCP before AGC */
    m->ls_v_inj      = foc_clipf(0.12f * m->res_rs_ohm * m->i_test_eff + 0.025f, 0.03f, 0.80f);
    m->ls_phase      = 0U;
    m->ls_cycles     = 0U;
    m->ls_cyc_id_sum = 0.0f;
    m->ls_c_sum      = 0.0f;
    m->ls_s_sum      = 0.0f;
    m->ls_samples    = 0U;
    m->ticks         = 0U;
    m->stage         = (uint8_t)MID_STAGE_LS_AGC;
    m->step_notify   = 2U;
}

static void mid_setup_imc_gains(foc_motor_id_t *m)
{
    /* Use stiffer 250 Hz current loop for low-R/low-L motors so I/f BEMF swings never spike Id */
    const float bw   = (m->res_rs_ohm < 1.0f) ? 250.0f : 180.0f;
    const float wc   = FOC_TWO_PI * bw;
    const float kp_s = 0.35f * m->res_ls_h * (float)BSP_PWM_HZ; /* discrete stability guard */
    m->kp_id         = fminf(fmaxf(wc * m->res_ls_h, (m->res_rs_ohm < 1.0f) ? 0.06f : 0.0f),
                             fmaxf(kp_s, 0.06f));
    m->ki_id         = wc * m->res_rs_ohm;
    m->id_int        = 0.0f;
    m->iq_int        = 0.0f;
}

static void mid_enter_flux_or_done(foc_motor_id_t *m, const foc_config_t *cfg, bool *done_ok)
{
    mid_setup_imc_gains(m);
    if (m->static_only) {
        mid_compute_recommendations(m, cfg);
        m->valid       = 1U;
        m->stage       = (uint8_t)MID_STAGE_IDLE;
        m->step_notify = 5U;
        *done_ok       = true;
        return;
    }
    m->i_spin      = foc_clipf(0.95f * m->i_test_eff, 0.30f, 0.90f);
    m->theta_e     = 0.0f;
    m->omega_e     = 0.0f;
    m->emf_lpf     = 0.0f;
    m->vmag_lpf    = 0.0f;
    m->ed_sum      = 0.0f;
    m->eq_sum      = 0.0f;
    m->we_sum      = 0.0f;
    m->wm_sum      = 0.0f;
    m->flux_cnt    = 0U;
    m->ticks       = 0U;
    m->stage       = (uint8_t)MID_STAGE_FLUX_PREP;
    m->step_notify = 4U;
}

static void mid_fail(foc_motor_id_t *m, uint8_t step, uint8_t code, bool *done_fail)
{
    m->err_step  = step;
    m->err_code  = code;
    m->valid     = 0U;
    m->stage     = (uint8_t)MID_STAGE_IDLE;
    *done_fail   = true;
}

static void mid_run_dq_pi(foc_motor_id_t *m,
                          float id_ref,
                          float iq_ref,
                          float id,
                          float iq,
                          float v_max,
                          float *vd_out,
                          float *vq_out)
{
    const float err_d    = id_ref - id;
    const float err_q    = iq_ref - iq;
    const float trial_id = m->id_int + (m->ki_id * BSP_PWM_DT_S) * err_d;
    const float trial_iq = m->iq_int + (m->ki_id * BSP_PWM_DT_S) * err_q;
    float vd             = trial_id + m->kp_id * err_d;
    float vq             = trial_iq + m->kp_id * err_q;

    const float v_norm = sqrtf(vd * vd + vq * vq);
    if (v_norm > v_max) {
        const float k = v_max / v_norm;
        vd *= k;
        vq *= k;
        if (err_d * vd < 0.0f) { m->id_int = foc_clipf(trial_id, -v_max, v_max); }
        if (err_q * vq < 0.0f) { m->iq_int = foc_clipf(trial_iq, -v_max, v_max); }
    } else {
        m->id_int = foc_clipf(trial_id, -v_max, v_max);
        m->iq_int = foc_clipf(trial_iq, -v_max, v_max);
    }
    *vd_out = vd;
    *vq_out = vq;
}

void foc_motor_id_start(foc_axis_t *ax, float i_test_a, bool static_only)
{
    foc_motor_id_t *m = &ax->motor_id;
    memset(m, 0, sizeof(*m));

    /* Keep test current safely below hardware OCP (leave ~1.8x margin for initial rotor snap) */
    const float ocp_safe = (float)ax->cfg.ocp_ma * 0.00055f;
    const float i_max    = fminf(BSP_HARD_IQ_LIM_A * 0.90f, fmaxf(ocp_safe, 0.25f));
    m->i_test_req        = foc_clipf(i_test_a, 0.20f, i_max);
    m->i_test_eff        = m->i_test_req;
    m->static_only       = static_only ? 1U : 0U;
    /* Auto-fallback to encoderless Rs->Ls->Flux path if sensorless or no valid encoder is connected */
    m->sensored          = (!sensor_type_is_sensorless(ax->cfg.sensor_type) &&
                            (ax->obs.valid != 0U)) ? 1U : 0U;

    /* Preserve existing PP/Flux/Align as fallback if skipped in STATIC or SENSORLESS mode */
    m->res_pp          = (ax->cfg.pole_pairs > 0U) ? ax->cfg.pole_pairs : FOC_DEF_POLE_PAIRS;
    m->res_flux_wb     = ax->cfg.flux_wb;
    m->res_dir         = (ax->obs.dir < 0) ? -1 : 1;
    m->res_elec_zero   = ax->obs.elec_zero;
    m->res_cal_err_deg = ax->obs.cal_err_deg;
    m->stage           = (uint8_t)MID_STAGE_RS_RAMP;
    m->step_notify     = 1U;
}

axis_fault_t foc_motor_id_step_20k(foc_axis_t *ax,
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
                                   bool *done_fail)
{
    foc_motor_id_t *m = &ax->motor_id;
    *done_ok   = false;
    *done_fail = false;

    const float v_bus_max = BSP_MAX_DUTY_SPREAD * vbus * FOC_INV_SQRT3;
    const float v_max     = fminf(foc_clipf(ax->cfg.vlim_v, 1.5f, BSP_HARD_VLIM_V), v_bus_max);
    const float v_lim_id  = fminf(v_max * 0.85f, 10.0f);

    float theta_e = 0.0f;
    float omega_e = 0.0f;
    float vd      = 0.0f;
    float vq      = 0.0f;
    bool  use_dt  = false;

    /* Determine active electrical angle first */
    if ((m->stage == (uint8_t)MID_STAGE_PP_FWD) || (m->stage == (uint8_t)MID_STAGE_PP_REV) ||
        (m->stage == (uint8_t)MID_STAGE_FLUX_RAMP) || (m->stage == (uint8_t)MID_STAGE_FLUX_MEAS)) {
        theta_e = foc_wrap_pi(m->theta_e);
    }

    const float s  = foc_sinf(theta_e);
    const float c  = foc_cosf(theta_e);
    const float id = ia * c + ib * s;
    const float iq = ib * c - ia * s;

    switch ((foc_mid_stage_t)m->stage) {
    case MID_STAGE_RS_RAMP: {
        ++m->ticks;
        /* Two-slope ramp: 3 V/s below 0.8 V so low-R rotors align gently without BEMF current spikes,
         * 12 V/s above 0.8 V so high-R gimbal motors still reach I_test in < 0.9 s. */
        const float slope = (m->vd_cmd < 0.80f) ? 3.0f : 12.0f;
        m->vd_cmd += slope * BSP_PWM_DT_S;
        if (m->vd_cmd > v_lim_id) { m->vd_cmd = v_lim_id; }
        m->id_lpf += 0.03f * (id - m->id_lpf);
        vd = m->vd_cmd;
        vq = 0.0f;

        if ((m->id_lpf >= (0.85f * m->i_test_req)) || (id >= (0.95f * m->i_test_req)) ||
            (m->vd_cmd >= v_lim_id) || (m->ticks >= MID_RS_RAMP_MAX_TICKS)) {
            const float i_hit = fmaxf(m->id_lpf, id);
            if (i_hit < 0.08f) {
                mid_fail(m, 1U, FOC_MID_ERR_OPEN_PHASE, done_fail);
                break;
            }
            if (i_hit < (0.80f * m->i_test_req)) {
                m->i_test_eff = fmaxf(m->id_lpf, 0.12f);
                m->warn_flags |= FOC_MID_WARN_CURRENT_CLAMPED;
            } else {
                m->i_test_eff = m->i_test_req;
            }
            const float rs_rough = foc_clipf(
                fmaxf(m->vd_cmd - 0.15f, 0.01f) / fmaxf(i_hit, 0.05f), 0.02f, 100.0f);
            m->id_int      = m->vd_cmd;
            m->ki_probe    = foc_clipf(35.0f * rs_rough, 3.0f, 1500.0f);
            m->rs_pt       = 0U;
            m->rs_id_sum   = 0.0f;
            m->rs_vd_sum   = 0.0f;
            m->rs_vbus_sum = 0.0f;
            m->rs_cnt      = 0U;
            m->ticks       = 0U;
            m->stage       = (uint8_t)MID_STAGE_RS_MEAS;
        }
        break;
    }

    case MID_STAGE_RS_MEAS: {
        ++m->ticks;
        float id_ref = m->i_test_eff * g_rs_fracs[m->rs_pt];
        if (id_ref < 0.10f) { id_ref = 0.10f; }

        /* Pure-integral regulation: zero derivative noise, unconditionally damped on RL load */
        m->id_int = foc_clipf(m->id_int + (m->ki_probe * BSP_PWM_DT_S) * (id_ref - id),
                              0.0f, v_lim_id);
        vd = m->id_int;
        vq = 0.0f;

        if (m->ticks > MID_RS_SETTLE_TICKS) {
            m->rs_id_sum   += id;
            m->rs_vd_sum   += vd;
            m->rs_vbus_sum += vbus;
            ++m->rs_cnt;
        }

        if (m->ticks >= MID_RS_TOTAL_TICKS) {
            const float inv = (m->rs_cnt > 0U) ? (1.0f / (float)m->rs_cnt) : 0.0f;
            m->rs_meas_id[m->rs_pt] = m->rs_id_sum * inv;
            m->rs_meas_vd[m->rs_pt] = m->rs_vd_sum * inv;
            m->vbus_avg             = m->rs_vbus_sum * inv;

            m->rs_id_sum   = 0.0f;
            m->rs_vd_sum   = 0.0f;
            m->rs_vbus_sum = 0.0f;
            m->rs_cnt      = 0U;
            m->ticks       = 0U;
            ++m->rs_pt;

            if (m->rs_pt >= 3U) {
                /* 3-point linear OLS: Vd = Rs * Id + V_dt_d */
                float mx = 0.0f, my = 0.0f;
                for (unsigned k = 0U; k < 3U; ++k) {
                    mx += m->rs_meas_id[k];
                    my += m->rs_meas_vd[k];
                }
                mx *= (1.0f / 3.0f);
                my *= (1.0f / 3.0f);

                float sxx = 0.0f, sxy = 0.0f;
                for (unsigned k = 0U; k < 3U; ++k) {
                    const float dx = m->rs_meas_id[k] - mx;
                    sxx += dx * dx;
                    sxy += dx * (m->rs_meas_vd[k] - my);
                }
                if (sxx < 1.0e-5f) {
                    mid_fail(m, 1U, FOC_MID_ERR_RS_RANGE, done_fail);
                    break;
                }
                const float rs_est  = sxy / sxx;
                const float vdt_est = my - rs_est * mx;
                if (!isfinite(rs_est) || !isfinite(vdt_est) || (rs_est < 0.015f) || (rs_est > 150.0f)) {
                    mid_fail(m, 1U, FOC_MID_ERR_RS_RANGE, done_fail);
                    break;
                }
                /* Check OLS residual */
                float rss = 0.0f;
                for (unsigned k = 0U; k < 3U; ++k) {
                    const float e = m->rs_meas_vd[k] - (rs_est * m->rs_meas_id[k] + vdt_est);
                    rss += e * e;
                }
                const float rms_v = sqrtf(rss * (1.0f / 3.0f));
                if (rms_v > fmaxf(0.05f, 0.08f * my)) {
                    m->warn_flags |= FOC_MID_WARN_RS_RESIDUAL;
                }

                m->res_rs_ohm = rs_est;
                m->res_v_dt_d = foc_clipf(vdt_est, 0.0f, 1.5f);
                /* At theta_e = 0 with Id > 0, basis_d = 4/3 -> V_dt_phase = 0.75 * V_dt_d */
                const float v_dt_phase = 0.75f * m->res_v_dt_d;
                m->res_dt_ns = foc_clipf(
                    (v_dt_phase / (fmaxf(m->vbus_avg, 6.0f) * (float)BSP_PWM_HZ)) * 1.0e9f,
                    0.0f, 800.0f);

                mid_setup_ls_stage(m);
            }
        }
        break;
    }

    case MID_STAGE_LS_AGC:
    case MID_STAGE_LS_MEAS: {
        const float sq  = (m->ls_phase < m->ls_half_ticks) ? m->ls_v_inj : -m->ls_v_inj;
        vd              = foc_clipf(m->ls_vd_bias + sq, -v_lim_id, v_lim_id);
        vq              = 0.0f;

        /* Safety current guard during injection */
        if (fabsf(id) > (1.15f * m->i_test_eff)) {
            m->ls_v_inj = fmaxf(0.55f * m->ls_v_inj, 0.02f);
        }

        const unsigned p = m->ls_phase;
        const float *ct  = g_ls_cos_tabs[m->ls_tab_idx];
        const float *st  = g_ls_sin_tabs[m->ls_tab_idx];
        m->ls_cyc_id_sum += id;
        if ((m->stage == (uint8_t)MID_STAGE_LS_AGC) || (m->ls_cycles >= 6U)) {
            m->ls_c_sum += id * ct[p];
            m->ls_s_sum += id * st[p];
            ++m->ls_samples;
        }

        if (++m->ls_phase >= m->ls_period) {
            m->ls_phase = 0U;
            ++m->ls_cycles;

            /* Cycle-synchronous DC bias trim: zero interference with AC fundamental! */
            const float id_cyc_avg = m->ls_cyc_id_sum / (float)m->ls_period;
            m->ls_cyc_id_sum       = 0.0f;
            m->ls_vd_bias = foc_clipf(
                m->ls_vd_bias + 0.25f * m->res_rs_ohm * (m->ls_id_bias - id_cyc_avg),
                0.0f, v_lim_id * 0.80f);

            if (m->stage == (uint8_t)MID_STAGE_LS_AGC) {
                if ((m->ls_cycles % 4U) == 0U) {
                    const float inv_n   = (m->ls_samples > 0U) ? (2.0f / (float)m->ls_samples) : 0.0f;
                    const float i1_cur  = inv_n * sqrtf(m->ls_c_sum * m->ls_c_sum + m->ls_s_sum * m->ls_s_sum);
                    const float i1_tgt  = foc_clipf(0.28f * m->i_test_eff, 0.04f, 0.32f);
                    const float v_inj_max = fminf(v_lim_id - m->ls_vd_bias, 0.35f * vbus);
                    const float ratio   = foc_clipf(i1_tgt / fmaxf(i1_cur, 0.005f), 0.65f, 1.50f);
                    m->ls_v_inj         = foc_clipf(m->ls_v_inj * ratio, 0.025f, fmaxf(v_inj_max, 0.05f));
                    m->ls_c_sum         = 0.0f;
                    m->ls_s_sum         = 0.0f;
                    m->ls_samples       = 0U;
                }
                if (m->ls_cycles >= 64U) {
                    m->ls_cycles  = 0U;
                    m->ls_c_sum   = 0.0f;
                    m->ls_s_sum   = 0.0f;
                    m->ls_samples = 0U;
                    m->stage      = (uint8_t)MID_STAGE_LS_MEAS;
                }
            } else {
                const uint32_t need_cycles = (m->ls_half_ticks <= 4U) ? 600U
                                           : ((m->ls_half_ticks <= 6U) ? 400U : 250U);
                if (m->ls_cycles >= (need_cycles + 6U)) {
                    const float inv_n = (m->ls_samples > 0U) ? (2.0f / (float)m->ls_samples) : 0.0f;
                    const float i1    = inv_n * sqrtf(m->ls_c_sum * m->ls_c_sum + m->ls_s_sum * m->ls_s_sum);
                    const float w     = FOC_TWO_PI * ((float)BSP_PWM_HZ / (float)m->ls_period);
                    const float sinc  = g_ls_sinc[m->ls_tab_idx];
                    const float v1    = (4.0f / FOC_PI) * m->ls_v_inj * sinc;

                    if (i1 < 0.015f) {
                        mid_fail(m, 2U, FOC_MID_ERR_LS_RANGE, done_fail);
                        break;
                    }
                    const float z_mag = v1 / i1;
                    const float xl_sq = z_mag * z_mag - m->res_rs_ohm * m->res_rs_ohm;
                    if (xl_sq <= 0.0f) {
                        mid_fail(m, 2U, FOC_MID_ERR_LS_RANGE, done_fail);
                        break;
                    }
                    const float ls_est = sqrtf(xl_sq) / w;
                    if (!isfinite(ls_est) || (ls_est < 5.0e-6f) || (ls_est > 0.50f)) {
                        mid_fail(m, 2U, FOC_MID_ERR_LS_RANGE, done_fail);
                        break;
                    }
                    if ((i1 < 0.030f) || (z_mag < (1.15f * m->res_rs_ohm))) {
                        m->warn_flags |= FOC_MID_WARN_LOW_SNR_LS;
                    }
                    m->res_ls_h = ls_est;

                    if (!m->static_only && m->sensored) {
                        if (!ax->fast.valid) {
                            mid_fail(m, 3U, FOC_MID_ERR_ENC_LOSS, done_fail);
                            break;
                        }
                        mid_setup_imc_gains(m);
                        m->theta_e      = 0.0f;
                        m->pp_elec_span = 0.0f;
                        m->pp_settling  = 0U;
                        m->ticks        = 0U;
                        m->zero_fwd_cnt = 0U;
                        m->zero_rev_cnt = 0U;
                        m->stage        = (uint8_t)MID_STAGE_PP_HOLD;
                        m->step_notify  = 3U;
                    } else {
                        mid_enter_flux_or_done(m, &ax->cfg, done_ok);
                    }
                }
            }
        }
        break;
    }

    case MID_STAGE_PP_HOLD:
    case MID_STAGE_PP_FWD:
    case MID_STAGE_PP_REV: {
        if (!ax->fast.valid) {
            mid_fail(m, 3U, FOC_MID_ERR_ENC_LOSS, done_fail);
            break;
        }
        ++m->ticks;
        /* Low-R/high-KV drone motors (tiny Kt) need >= 0.80 A holding current to overcome cogging smoothly */
        const float ocp_pp_cap = fminf(BSP_HARD_IQ_LIM_A * 0.85f,
                                       fmaxf((float)ax->cfg.ocp_ma * 0.00055f, 0.30f));
        const float id_floor   = (m->res_rs_ohm < 1.0f) ? fminf(0.80f, ocp_pp_cap) : 0.0f;
        const float id_ref     = fminf(fmaxf(m->i_test_eff, id_floor), fminf(0.85f, ocp_pp_cap));
        mid_run_dq_pi(m, id_ref, 0.0f, id, iq, v_max, &vd, &vq);
        use_dt = (m->res_rs_ohm >= 0.8f);

        const float mr_now   = ax->fast.frac_rad;
        const float step_te  = (MID_PP_ELEC_HZ * FOC_TWO_PI) * BSP_PWM_DT_S;
        const float max_te   = MID_PP_MAX_ELEC_REVS * FOC_TWO_PI;
        const float zero_bin = FOC_TWO_PI / (float)FOC_MID_ZERO_PTS;

        if (m->stage == (uint8_t)MID_STAGE_PP_HOLD) {
            if (m->ticks >= MID_PP_HOLD_TICKS) {
                m->prev_mech_rad = mr_now;
                m->mech_accum    = 0.0f;
                m->theta_e       = 0.0f;
                m->pp_elec_span  = 0.0f;
                m->pp_settling   = 0U;
                m->ticks         = 0U;
                m->stage         = (uint8_t)MID_STAGE_PP_FWD;
            }
        } else if (m->stage == (uint8_t)MID_STAGE_PP_FWD) {
            const float dm   = foc_wrap_pi(mr_now - m->prev_mech_rad);
            m->prev_mech_rad = mr_now;
            m->mech_accum   += dm;

            if (!m->pp_settling) {
                m->theta_e += step_te;
                omega_e     = MID_PP_ELEC_HZ * FOC_TWO_PI;
                const float abs_m = fabsf(m->mech_accum);

                /* Sample elec_zero uniformly across the 360-deg mechanical circle so 1x eccentricity cancels */
                if ((m->zero_fwd_cnt < FOC_MID_ZERO_PTS) &&
                    (abs_m >= (((float)m->zero_fwd_cnt + 0.5f) * zero_bin))) {
                    m->zero_fwd_te[m->zero_fwd_cnt] = foc_wrap_pi(m->theta_e);
                    m->zero_fwd_mr[m->zero_fwd_cnt] = mr_now;
                    ++m->zero_fwd_cnt;
                }

                /* Fail fast if rotor/encoder is stalled after 4 electrical revolutions */
                if ((m->theta_e >= (MID_PP_STALL_ELEC_REVS * FOC_TWO_PI)) && (abs_m < 0.08f)) {
                    mid_fail(m, 3U, FOC_MID_ERR_PP_FAIL, done_fail);
                    break;
                }

                /* Stop once we complete 1 full 360-deg mechanical revolution (or reach safety ceiling) */
                if ((abs_m >= FOC_TWO_PI) || (m->theta_e >= max_te)) {
                    m->pp_elec_span = m->theta_e;
                    m->pp_settling  = 1U;
                    m->ticks        = 0U;
                }
            } else if (m->ticks >= MID_PP_SETTLE_TICKS) {
                m->d_mech_fwd  = m->mech_accum;
                m->pp_settling = 0U;
                m->ticks       = 0U;
                m->stage       = (uint8_t)MID_STAGE_PP_REV;
            }
        } else {
            const float dm   = foc_wrap_pi(mr_now - m->prev_mech_rad);
            m->prev_mech_rad = mr_now;
            m->mech_accum   += dm;

            if (!m->pp_settling) {
                if (m->theta_e > step_te) {
                    m->theta_e -= step_te;
                    omega_e     = -(MID_PP_ELEC_HZ * FOC_TWO_PI);
                } else {
                    m->theta_e     = 0.0f;
                    m->pp_settling = 1U;
                    m->ticks       = 0U;
                }
                const float rev_m = fabsf(m->mech_accum - m->d_mech_fwd);
                if ((m->zero_rev_cnt < FOC_MID_ZERO_PTS) &&
                    (rev_m >= (((float)m->zero_rev_cnt + 0.5f) * zero_bin))) {
                    m->zero_rev_te[m->zero_rev_cnt] = foc_wrap_pi(m->theta_e);
                    m->zero_rev_mr[m->zero_rev_cnt] = mr_now;
                    ++m->zero_rev_cnt;
                }
            } else if (m->ticks >= MID_PP_SETTLE_TICKS) {
                m->d_mech_rev = m->mech_accum - m->d_mech_fwd;
                const float af     = fabsf(m->d_mech_fwd);
                const float ar     = fabsf(m->d_mech_rev);
                const float d_mech = 0.5f * (af + ar);
                if ((d_mech < 0.25f) || (m->pp_elec_span < (0.75f * FOC_TWO_PI)) ||
                    ((m->d_mech_fwd * m->d_mech_rev) >= 0.0f)) {
                    mid_fail(m, 3U, FOC_MID_ERR_PP_FAIL, done_fail);
                    break;
                }
                const float pp_est  = m->pp_elec_span / d_mech;
                const int   pp_i    = (int)(pp_est + 0.5f);
                const float pp_err  = fabsf(pp_est - (float)pp_i);
                const float sym_err = fabsf(af - ar) / d_mech;
                if ((pp_i < 1) || (pp_i > 64) || (pp_err > 0.22f) || (sym_err > 0.22f)) {
                    mid_fail(m, 3U, FOC_MID_ERR_PP_FAIL, done_fail);
                    break;
                }
                if ((pp_err > 0.08f) || (sym_err > 0.10f)) {
                    m->warn_flags |= FOC_MID_WARN_PP_NOISY;
                }

                m->res_pp        = (uint8_t)pp_i;
                m->res_dir       = (m->d_mech_fwd >= 0.0f) ? 1 : -1;
                m->res_pp_err    = pp_err;
                m->pp_auto       = 1U;
                m->zero_calc_idx = 0U;
                m->zero_sum_s    = 0.0f;
                m->zero_sum_c    = 0.0f;
                m->stage         = (uint8_t)MID_STAGE_PP_CALC;
            }
        }
        break;
    }

    case MID_STAGE_PP_CALC: {
        /* Compute friction-cancelled circular mean elec_zero incrementally (4 samples/tick < 1 us!) */
        const float id_ref = fminf(m->i_test_eff, 0.85f);
        mid_run_dq_pi(m, id_ref, 0.0f, id, iq, v_max, &vd, &vq);
        use_dt = (m->res_rs_ohm >= 0.8f);

        const float pp_f  = (float)m->res_pp;
        const float dir_f = (float)m->res_dir;
        const uint8_t tot = (uint8_t)(m->zero_fwd_cnt + m->zero_rev_cnt);
        unsigned batch = 4U;
        while ((m->zero_calc_idx < tot) && (batch-- > 0U)) {
            const uint8_t k = m->zero_calc_idx++;
            float te, mr;
            if (k < m->zero_fwd_cnt) {
                te = m->zero_fwd_te[k];
                mr = m->zero_fwd_mr[k];
            } else {
                const uint8_t r = (uint8_t)(k - m->zero_fwd_cnt);
                te = m->zero_rev_te[r];
                mr = m->zero_rev_mr[r];
            }
            const float diff = foc_wrap_pi(te - dir_f * pp_f * mr);
            m->zero_sum_s   += foc_sinf(diff);
            m->zero_sum_c   += foc_cosf(diff);
        }
        if (m->zero_calc_idx >= tot) {
            const float n_tot = fmaxf((float)tot, 1.0f);
            const float r_len = sqrtf(m->zero_sum_s * m->zero_sum_s + m->zero_sum_c * m->zero_sum_c) / n_tot;
            const float sig   = (r_len < 0.999999f)
                                ? sqrtf(fmaxf(0.0f, -2.0f * logf(fmaxf(r_len, 0.01f))))
                                : 0.0f;
            m->res_elec_zero   = foc_wrap_2pi(atan2f(m->zero_sum_s, m->zero_sum_c));
            m->res_cal_err_deg = sig * FOC_RAD_TO_DEG;
            mid_enter_flux_or_done(m, &ax->cfg, done_ok);
        }
        break;
    }

    case MID_STAGE_FLUX_PREP: {
        ++m->ticks;
        const float ramp   = foc_clipf((float)m->ticks / (float)(MID_FLUX_PREP_TICKS / 2U), 0.0f, 1.0f);
        const float id_ref = m->i_spin * ramp;
        mid_run_dq_pi(m, id_ref, 0.0f, id, iq, v_max, &vd, &vq);
        use_dt = (m->res_rs_ohm >= 0.8f);
        if (m->ticks >= MID_FLUX_PREP_TICKS) {
            m->ticks    = 0U;
            m->theta_e  = 0.0f;
            m->omega_e  = 0.0f;
            m->emf_lpf  = 0.0f;
            m->vmag_lpf = 0.0f;
            m->stage    = (uint8_t)MID_STAGE_FLUX_RAMP;
        }
        break;
    }

    case MID_STAGE_FLUX_RAMP:
    case MID_STAGE_FLUX_MEAS: {
        ++m->ticks;
        const float max_we = 160.0f * FOC_TWO_PI; /* 160 Hz elec (~1370 RPM @ 7 PP): reliable for 2000+ KV too */
        const float min_we = 25.0f * FOC_TWO_PI;  /* 25 Hz electrical */
        if (m->stage == (uint8_t)MID_STAGE_FLUX_RAMP) {
            m->omega_e += (28.0f * FOC_TWO_PI) * BSP_PWM_DT_S; /* 28 Hz/s gentle ramp (high pull-in margin) */
            if (m->omega_e > max_we) { m->omega_e = max_we; }
        }
        omega_e    = m->omega_e;
        m->theta_e = foc_wrap_pi(m->theta_e + omega_e * BSP_PWM_DT_S);

        /* Hybrid I/f Flux Spin:
         *  - d-axis: stiff current PI locks rotor synchronously at id = i_spin
         *  - q-axis: soft integral-only voltage regulator (~4 Hz) preserves the motor's natural
         *    passive electromagnetic damping at the 15-50 Hz rotor hunting resonance so low-R
         *    high-KV drone motors (e.g. X2212) NEVER oscillate or slip! */
        {
            const float err_d    = m->i_spin - id;
            const float trial_id = m->id_int + (m->ki_id * BSP_PWM_DT_S) * err_d;
            vd                   = trial_id + m->kp_id * err_d;

            const float ki_q     = foc_clipf(60.0f * m->res_rs_ohm, 8.0f, 400.0f);
            const float err_q    = -iq;
            const float trial_iq = m->iq_int + (ki_q * BSP_PWM_DT_S) * err_q;
            /* Only engage light proportional guard if |iq| exceeds 0.85*i_spin */
            float kp_q_guard     = 0.0f;
            if (fabsf(iq) > (0.85f * m->i_spin)) { kp_q_guard = 0.5f * m->kp_id; }
            vq = trial_iq + kp_q_guard * err_q;

            const float v_norm = sqrtf(vd * vd + vq * vq);
            if (v_norm > v_max) {
                const float k = v_max / v_norm;
                vd *= k;
                vq *= k;
                if (err_d * vd < 0.0f) { m->id_int = foc_clipf(trial_id, -v_max, v_max); }
                if (err_q * vq < 0.0f) { m->iq_int = foc_clipf(trial_iq, -v_max, v_max); }
            } else {
                m->id_int = foc_clipf(trial_id, -v_max, v_max);
                m->iq_int = foc_clipf(trial_iq, -v_max, v_max);
            }
        }
        use_dt = (m->res_rs_ohm >= 0.8f);

        /* Instantaneous back-EMF vector in rotating dq frame (invariant to unknown load angle!) */
        float vd_eff = vd;
        float vq_eff = vq;
        if (!use_dt && (m->res_dt_ns >= 20.0f)) {
            /* Subtract inverter deadtime drop passively (zero negative-R chatter on low-R motors!) */
            float vdt_a = 0.0f, vdt_b = 0.0f;
            mid_apply_dt_comp(fminf(m->res_dt_ns, 280.0f), iu, iv, vbus, &vdt_a, &vdt_b);
            vd_eff -= (vdt_a * c + vdt_b * s);
            vq_eff -= (vdt_b * c - vdt_a * s);
        }
        const float ed   = vd_eff - m->res_rs_ohm * id + omega_e * m->res_ls_h * iq;
        const float eq   = vq_eff - m->res_rs_ohm * iq - omega_e * m->res_ls_h * id;
        const float emag = sqrtf(ed * ed + eq * eq);
        const float vmag = sqrtf(vd * vd + vq * vq);
        m->emf_lpf  += 0.01f * (emag - m->emf_lpf);
        m->vmag_lpf += 0.01f * (vmag - m->vmag_lpf);

        if (m->stage == (uint8_t)MID_STAGE_FLUX_RAMP) {
            const float emf_tgt = fminf(1.25f, 0.10f * vbus);
            if ((omega_e >= min_we) &&
                ((m->emf_lpf >= emf_tgt) || (m->vmag_lpf >= (0.45f * v_max)) || (omega_e >= max_we))) {
                m->ticks    = 0U;
                m->ed_sum   = 0.0f;
                m->eq_sum   = 0.0f;
                m->we_sum   = 0.0f;
                m->wm_sum   = 0.0f;
                m->flux_cnt = 0U;
                m->stage    = (uint8_t)MID_STAGE_FLUX_MEAS;
            }
        } else {
            if (m->ticks > MID_FLUX_SETTLE_TICKS) {
                m->ed_sum += ed;
                m->eq_sum += eq;
                m->we_sum += omega_e;
                if (m->sensored && ax->fast.valid) {
                    m->wm_sum += fabsf(ax->fast.omega_filt);
                }
                ++m->flux_cnt;
            }
            if (m->ticks >= MID_FLUX_TOTAL_TICKS) {
                const float inv    = (m->flux_cnt > 0U) ? (1.0f / (float)m->flux_cnt) : 0.0f;
                const float ed_avg = m->ed_sum * inv;
                const float eq_avg = m->eq_sum * inv;
                const float we_avg = m->we_sum * inv;
                const float e_vec  = sqrtf(ed_avg * ed_avg + eq_avg * eq_avg);

                if ((we_avg < 10.0f) || (e_vec < 0.12f)) {
                    mid_fail(m, 4U, FOC_MID_ERR_FLUX_FAIL, done_fail);
                    break;
                }
                if (e_vec < 0.30f) {
                    m->warn_flags |= FOC_MID_WARN_FLUX_LOW_EMF;
                }

                /* Sensored synchronous speed sanity check */
                if (m->sensored && ax->fast.valid && (m->res_pp > 0U)) {
                    const float wm_avg = m->wm_sum * inv;
                    const float wm_exp = we_avg / (float)m->res_pp;
                    if (fabsf(wm_avg - wm_exp) > (0.25f * fmaxf(wm_exp, 1.0f))) {
                        m->warn_flags |= FOC_MID_WARN_FLUX_SLIP;
                    }
                }

                const float flux_est = e_vec / we_avg;
                if (!isfinite(flux_est) || (flux_est < 1.0e-4f) || (flux_est > 0.50f)) {
                    mid_fail(m, 4U, FOC_MID_ERR_FLUX_FAIL, done_fail);
                    break;
                }
                m->res_flux_wb = flux_est;
                mid_compute_recommendations(m, &ax->cfg);
                /* Finish immediately so main.c disables bridge Hi-Z (no short-circuit brake spike!) */
                m->valid       = 1U;
                m->stage       = (uint8_t)MID_STAGE_IDLE;
                m->step_notify = 5U;
                *done_ok       = true;
            }
        }
        break;
    }

    default:
        vd = 0.0f;
        vq = 0.0f;
        break;
    }

    const float theta_out_rad = foc_wrap_pi(theta_e + (0.5f * BSP_PWM_DT_S) * omega_e);
    const float so            = foc_sinf(theta_out_rad);
    const float co            = foc_cosf(theta_out_rad);
    float va                  = vd * co - vq * so;
    float vb                  = vd * so + vq * co;
    if (use_dt) {
        mid_apply_dt_comp(m->res_dt_ns, iu, iv, vbus, &va, &vb);
    }

    *va_out    = va;
    *vb_out    = vb;
    *id_out    = id;
    *iq_out    = iq;
    *vd_out    = vd;
    *vq_out    = vq;
    *theta_out = theta_e;
    return FAULT_NONE;
}

bool foc_motor_id_apply(foc_axis_t *ax, volatile axis_telem_t *t, uint32_t apply_mask)
{
    const foc_motor_id_t *m = &ax->motor_id;
    if (!m->valid) { return false; }

    if (apply_mask & FOC_MID_APPLY_MODEL) {
        if ((m->res_pp >= 1U) && (m->res_pp <= 64U)) {
            ax->cfg.pole_pairs = m->res_pp;
        }
        ax->cfg.rs_ohm = m->res_rs_ohm;
        ax->cfg.ls_h   = m->res_ls_h;
        if (!m->static_only) {
            ax->cfg.flux_wb = m->res_flux_wb;
        }
        if (ax->cfg.cur_loop_mode == (uint8_t)CUR_LOOP_IMC) {
            foc_config_sync_imc_gains(&ax->cfg);
        }
    }

    if (apply_mask & FOC_MID_APPLY_DT) {
        ax->cfg.dt_comp_ns     = m->res_dt_ns;
        ax->cfg.dt_rs_meas_ohm = m->res_rs_ohm;
        if (ax->cfg.dt_blend_a < 0.005f) {
            ax->cfg.dt_blend_a = FOC_DEF_DT_BLEND_A;
        }
        /* Keep zero-crossing slope (V_dt / blend) well below Rs to avoid negative-R chatter */
        if ((m->res_dt_ns >= 20.0f) && (m->res_rs_ohm >= 0.8f)) {
            const float v_dt_ph = fmaxf(m->vbus_avg, 12.0f) * (float)BSP_PWM_HZ * (m->res_dt_ns * 1.0e-9f);
            const float min_bld = v_dt_ph / (0.45f * m->res_rs_ohm);
            ax->cfg.dt_blend_a  = foc_clipf(fmaxf(FOC_DEF_DT_BLEND_A, min_bld), 0.02f, 0.30f);
            ax->cfg.dt_en       = 1U;
        } else {
            ax->cfg.dt_en       = 0U;
        }
    }

    if ((apply_mask & FOC_MID_APPLY_ALIGN) && m->pp_auto) {
        ax->obs.dir         = m->res_dir;
        ax->obs.elec_zero   = m->res_elec_zero;
        ax->obs.cal_err_deg = m->res_cal_err_deg;
        ax->obs.calibrated  = 1U;
        ax->fast.dir        = m->res_dir;
        ax->fast.elec_zero  = m->res_elec_zero;
        ax->fast.calibrated = 1U;
        t->enc_cal          = 1U;
        t->enc_dir          = m->res_dir;
        t->enc_zero_mrad    = foc_round_i32(m->res_elec_zero * 1000.0f);
        t->cal_err_cdeg     = foc_round_i32(m->res_cal_err_deg * 100.0f);
    }

    if (apply_mask & FOC_MID_APPLY_TUNING) {
        ax->cfg.cur_loop_mode = (uint8_t)CUR_LOOP_IMC;
        ax->cfg.cur_bw_hz     = m->rec_cur_bw_hz;
        foc_config_sync_imc_gains(&ax->cfg);
        if (!m->static_only) {
            ax->cfg.smo_gain_v       = m->rec_smo_gain_v;
            ax->cfg.smo_i_start_a    = m->rec_smo_i_start_a;
            ax->cfg.smo_handoff_rpm  = m->rec_smo_handoff_rpm;
            ax->cfg.smo_pll_bw_hz    = m->rec_smo_pll_bw_hz;
            ax->cfg.flux_gain        = m->rec_flux_gain;
            ax->cfg.flux_i_start_a   = m->rec_smo_i_start_a;
            ax->cfg.flux_handoff_rpm = m->rec_flux_handoff_rpm;
            ax->cfg.flux_pll_bw_hz   = m->rec_flux_pll_bw_hz;
        }
    }

    foc_smo_sync_model(&ax->smo, &ax->cfg);
    foc_flux_obs_sync_model(&ax->flux_obs, &ax->cfg);
    return true;
}
