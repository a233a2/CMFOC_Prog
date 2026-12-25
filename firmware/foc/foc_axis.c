#include "foc_axis.h"

#include <math.h>
#include <string.h>

#include "bsp_board.h"
#include "foc_audio.h"
#include "foc_comp.h"
#include "foc_feedback.h"
#include "foc_math.h"
#include "foc_observer.h"
#include "foc_stepcap.h"

/* Encoder bidirectional ALIGN profile: ramp -> hold -> fwd 1 rev -> rev 1 rev -> fwd 1 rev */
#define CAL_RAMP_TICKS      BSP_MS_TO_PWM_TICKS(250U)
#define CAL_HOLD_TICKS      BSP_MS_TO_PWM_TICKS(300U)
#define CAL_SWEEP_TICKS     BSP_MS_TO_PWM_TICKS(2100U)

void foc_config_sync_imc_gains(foc_config_t *cfg)
{
    const float wc = FOC_TWO_PI * foc_clipf(cfg->cur_bw_hz, 20.0f, 1000.0f);
    cfg->cur_kp = wc * cfg->ls_h;
    cfg->cur_ki = wc * cfg->rs_ohm;
}

float foc_config_kt(const foc_config_t *cfg)
{
    const float kt = 1.5f * (float)cfg->pole_pairs * cfg->flux_wb;
    return (kt > 1e-4f) ? kt : 0.05f;
}

void foc_config_set_defaults(foc_config_t *cfg)
{
    memset(cfg, 0, sizeof(*cfg));
    cfg->pole_pairs    = FOC_DEF_POLE_PAIRS;
    cfg->sensor_type   = (uint8_t)SENSOR_AS5600_I2C;
    cfg->cur_loop_mode = (uint8_t)CUR_LOOP_IMC;
    cfg->ff_enable     = 1U;
    cfg->rs_ohm        = FOC_DEF_RS_OHM;
    cfg->ls_h          = FOC_DEF_LS_H;
    cfg->flux_wb       = FOC_DEF_FLUX_WB;

    cfg->cur_bw_hz     = FOC_DEF_CUR_BW_HZ;
    foc_config_sync_imc_gains(cfg);
    cfg->spd_kp        = FOC_DEF_SPD_KP;
    cfg->spd_ki        = FOC_DEF_SPD_KI;
    cfg->pos_kp        = FOC_DEF_POS_KP;
    cfg->pos_kd        = FOC_DEF_POS_KD;
    cfg->pos_max_rpm   = FOC_DEF_POS_MAX_RPM;
    cfg->accel_rpm_s   = FOC_DEF_ACCEL_RPM_S;

    cfg->pll_bw_hz     = FOC_DEF_PLL_BW_HZ;
    cfg->spd_lpf_hz    = FOC_DEF_SPD_LPF_HZ;
    cfg->enc_lag_us    = FOC_DEF_ENC_LAG_US;
    cfg->cal_current_a = FOC_DEF_CAL_CUR_A;

    cfg->iq_limit_a    = FOC_DEF_IQ_LIM_A;
    cfg->vlim_v        = FOC_DEF_VLIM_V;
    cfg->ocp_ma        = FOC_DEF_OCP_MA;

    cfg->cog_gain          = FOC_DEF_COG_GAIN;
    cfg->fric_en           = 0U;
    cfg->dt_en             = 0U;
    cfg->max_rpm           = FOC_DEF_MAX_RPM;
    cfg->fric_ic_a         = 0.0f;
    cfg->fric_bv_a_per_rpm = 0.0f;
    cfg->fric_vtrans_rpm   = FOC_DEF_FRIC_VTRANS_RPM;
    cfg->fric_rms_a        = 0.0f;
    cfg->fric_bias_a       = 0.0f;
    cfg->dt_comp_ns        = 0.0f;
    cfg->dt_blend_a        = FOC_DEF_DT_BLEND_A;
    cfg->dt_rs_meas_ohm    = 0.0f;

    cfg->abz_cpr           = FOC_DEF_ABZ_CPR;
    cfg->smo_gain_v        = FOC_DEF_SMO_GAIN_V;
    cfg->smo_i_start_a     = FOC_DEF_SMO_ISTART_A;
    cfg->smo_handoff_rpm   = FOC_DEF_SMO_HANDOFF_RPM;
    cfg->smo_pll_bw_hz     = FOC_DEF_SMO_PLL_BW_HZ;

    cfg->flux_gain         = FOC_DEF_FLUX_GAIN;
    cfg->flux_i_start_a    = FOC_DEF_FLUX_ISTART_A;
    cfg->flux_handoff_rpm  = FOC_DEF_FLUX_HANDOFF_RPM;
    cfg->flux_pll_bw_hz    = FOC_DEF_FLUX_PLL_BW_HZ;
    cfg->flux_gain_slow    = FOC_DEF_FLUX_GAIN_SLOW;

    cfg->ss_gain           = FOC_DEF_SS_GAIN;
    cfg->ss_i_start_a      = FOC_DEF_SS_ISTART_A;
    cfg->ss_handoff_rpm    = FOC_DEF_SS_HANDOFF_RPM;
    cfg->ss_adv_deg        = FOC_DEF_SS_ADV_DEG;
    cfg->ss_pll_bw_hz      = FOC_DEF_SS_PLL_BW_HZ;
    cfg->ss_spd_scale      = FOC_DEF_SS_SPD_SCALE;
    cfg->ss_ramp_ms        = FOC_DEF_SS_RAMP_MS;
    cfg->ss_mod_mode       = FOC_DEF_SS_MOD_MODE;
    cfg->ss_reserved       = 0U;
}

void foc_axis_init(foc_axis_t *ax, uint8_t axis_idx)
{
    memset(ax, 0, sizeof(*ax));
    ax->axis_idx = axis_idx;
    foc_config_set_defaults(&ax->cfg);
    foc_observer_init(&ax->obs);

    ax->cmd.mode      = MODE_SPEED;
    ax->cmd.open_vq_v = FOC_DEF_OPEN_VQ_V;
    ax->cmd.open_vd_v = 0.0f;
    ax->cmd.open_rpm  = FOC_DEF_OPEN_RPM;

    ax->fast.dir = 1;
    foc_fb_bind_axis(axis_idx, ax);
}

void foc_axis_reset_controllers(foc_axis_t *ax)
{
    ax->id_int          = 0.0f;
    ax->iq_int          = 0.0f;
    ax->spd_int         = 0.0f;
    ax->iq_cmd          = 0.0f;
    ax->fast.iq_cmd     = 0.0f;
    ax->fb_blend_seeded = 0U;
    const foc_fb_ops_t *fb = foc_fb_get(ax->cfg.sensor_type);
    const bool is_sl       = (fb != NULL) && (fb->kind == FOC_FB_KIND_SENSORLESS);
    ax->spd_ref_rads       = is_sl ? 0.0f : ax->obs.omega_filt;
    ax->open_theta_e       = 0.0f;
    ax->run_ticks          = 0U;
    if ((fb != NULL) && (fb->reset != NULL)) {
        fb->reset(ax->axis_idx, &ax->cfg, ax->cmd.target_rpm);
    }
}

void foc_axis_start_align(foc_axis_t *ax)
{
    foc_axis_reset_controllers(ax);
    ax->cal_stage   = 0U;
    ax->cal_ticks   = 0U;
    ax->cal_theta_e = 0.0f;
    ax->cal_sum_sin = 0.0f;
    ax->cal_sum_cos = 0.0f;
    ax->cal_samples = 0U;
}

void foc_axis_publish_fast_link(foc_axis_t *ax)
{
    const foc_observer_t *e = &ax->obs;
    const uint32_t pm = __get_PRIMASK();
    __disable_irq();
    ax->fast.frac_rad    = e->frac_rad;
    ax->fast.pll_omega   = e->pll_omega;
    ax->fast.omega_filt  = e->omega_filt;
    ax->fast.iq_cmd      = ax->iq_cmd;
    ax->fast.sample_tick = e->sample_tick;
    ax->fast.valid       = e->valid;
    ax->fast.calibrated  = e->calibrated;
    ax->fast.dir         = e->dir;
    ax->fast.elec_zero   = e->elec_zero;
    __set_PRIMASK(pm);
}

axis_fault_t foc_axis_step_2k(foc_axis_t *ax,
                              volatile axis_telem_t *t,
                              float meas_rad,
                              uint16_t raw_12b,
                              bool read_ok,
                              uint32_t isr_tick,
                              bool bridge_active,
                              uint8_t *done_evt)
{
    if (done_evt != NULL) { *done_evt = FOC_EVT_NONE; }
    const foc_config_t *cfg = &ax->cfg;
    const foc_command_t *cmd = &ax->cmd;
    foc_observer_t *e = &ax->obs;

    const foc_fb_ops_t *fb = foc_fb_get(cfg->sensor_type);
    const bool is_sensorless = (fb != NULL) && (fb->kind == FOC_FB_KIND_SENSORLESS);

    /* Always tick physical observer if present (for shadow ground-truth in sensorless mode),
     * but never trip FAULT_ENC_LOSS during bootstrap (AXIS_BOOTSTRAP), sensorless, OPEN,
     * locked-rotor DT/CUR step, or encoderless/STATIC MOTOR_ID! */
    const bool locked_cur_state = (t->state == AXIS_BOOTSTRAP) ||
                                  (t->state == AXIS_DT_CAL) ||
                                  (t->state == AXIS_AUDIO) ||
                                  ((t->state == AXIS_STEP_CAP) &&
                                   (g_stepcap.axis_idx == ax->axis_idx) &&
                                   ((g_stepcap.kind == (uint8_t)STEP_KIND_CUR_D) ||
                                    (g_stepcap.kind == (uint8_t)STEP_KIND_CUR_Q)));
    const bool enc_required = bridge_active && (!is_sensorless) && (cmd->mode != MODE_OPEN) &&
                              (!locked_cur_state) &&
                              ((t->state != AXIS_MOTOR_ID) || (ax->motor_id.sensored != 0U));
    const axis_fault_t obs_fault = foc_observer_update_rad_2k(
        e, cfg, meas_rad, raw_12b, read_ok, isr_tick, enc_required);

    if (!is_sensorless && !e->valid) {
        ax->fast.valid = 0U;
        t->enc_valid   = 0U;
        return obs_fault;
    }

    float               rpm_now   = 0.0f;
    double              pos_deg   = 0.0;
    float               omega_m   = 0.0f;
    uint8_t             obs_stage = 0U;
    int8_t              obs_dir   = 1;
    foc_fb_outer_snap_t snap;
    memset(&snap, 0, sizeof(snap));
    snap.dir          = 1;
    snap.spd_kp_scale = 1.0f;
    snap.spd_ki_scale = 1.0f;

    if (is_sensorless) {
        const float pp = (float)((cfg->pole_pairs > 0U) ? cfg->pole_pairs : 1U);
        const uint32_t pm = __get_PRIMASK();
        __disable_irq();
        if (fb->snapshot_2k != NULL) {
            fb->snapshot_2k(ax->axis_idx, cfg, &snap);
        }
        __set_PRIMASK(pm);

        omega_m          = snap.omega_m_filt;
        obs_stage        = snap.stage;
        obs_dir          = (snap.dir < 0) ? -1 : 1;
        rpm_now          = omega_m * FOC_RADS_TO_RPM;
        pos_deg          = ((double)snap.elec_turns * 360.0 + (double)snap.theta_est * (double)FOC_RAD_TO_DEG) / (double)pp;
        t->smo_stage     = (uint32_t)obs_stage;
        t->smo_emf_mv    = snap.diag_emf_mv;
        t->flux_lam_uwb  = snap.diag_flux_uwb;
        /* When no physical encoder is attached, synthesize virtual 12-bit mechanical count
         * so Studio's Vector Rotor Dial rotates smoothly in pure sensorless mode! */
        const float mech_est = foc_wrap_2pi((float)(pos_deg * (double)FOC_DEG_TO_RAD));
        const uint32_t virt_raw = (uint32_t)(mech_est * (4096.0f / FOC_TWO_PI)) & 0x0FFFU;
        t->enc_raw       = e->valid ? e->raw : virt_raw;
        t->enc_valid     = (bridge_active && (obs_stage >= (uint8_t)FOC_FB_STAGE_BLEND)) ? 1U : (e->valid ? 1U : 0U);
        t->enc_cal       = 1U;
        t->enc_dir       = e->valid ? e->dir : 1;
        t->enc_zero_mrad = e->valid ? foc_round_i32(e->elec_zero * 1000.0f) : 0;
        t->cal_err_cdeg  = e->valid ? foc_round_i32(e->cal_err_deg * 100.0f) : 0;
    } else {
        omega_m          = e->omega_filt;
        rpm_now          = omega_m * FOC_RADS_TO_RPM;
        pos_deg          = foc_observer_pos_deg_rel(e);
        t->smo_stage     = 0U;
        t->smo_emf_mv    = 0;
        t->smo_err_mrad  = 0;
        t->flux_lam_uwb  = 0;
        t->enc_raw       = e->raw;
        t->enc_valid     = 1U;
        t->enc_cal       = e->calibrated;
        t->enc_dir       = e->dir;
        t->enc_zero_mrad = foc_round_i32(e->elec_zero * 1000.0f);
        t->cal_err_cdeg  = foc_round_i32(e->cal_err_deg * 100.0f);
    }
    t->rpm_c10       = foc_round_i32(rpm_now * 10.0f);
    t->pos_cdeg      = foc_round_d32(pos_deg * 100.0);
    t->pos_ref_cdeg  = foc_round_i32(cmd->target_pos_deg * 100.0f);

    const float max_cmd_rpm = (cfg->max_rpm > 0U) ? (float)cfg->max_rpm : FOC_ABS_MAX_RPM;
    if (bridge_active && ((t->state == AXIS_RUN) || (t->state == AXIS_STEP_CAP)) &&
        (cfg->max_rpm > 0U)) {
        const float overspeed_rpm = fmaxf(1.35f * (float)cfg->max_rpm, (float)cfg->max_rpm + 500.0f);
        if (fabsf(rpm_now) > overspeed_rpm) {
            return FAULT_OVERSPEED;
        }
    }

    const float th_scale = (ax->axis_idx < 2U) ? g_bsp_thermal_scale[ax->axis_idx] : 1.0f;
    const float iq_lim   = foc_clipf(cfg->iq_limit_a, 0.05f, BSP_HARD_IQ_LIM_A) * th_scale;

    if (bridge_active && (t->state == AXIS_RUN) && is_sensorless &&
        (cmd->mode != MODE_OPEN) && (cmd->mode != MODE_OFF)) {
        const float ho_rpm   = snap.handoff_rpm;
        const float istart   = snap.i_start_a;
        const float min_rpm  = fmaxf(snap.min_rpm, 0.0f);
        const float dir_f    = (float)obs_dir;
        const bool  can_pos  = ((fb->caps & FOC_FB_CAP_POS_MIT) != 0U);
        if (obs_stage < (uint8_t)FOC_FB_STAGE_BLEND) {
            /* Pre-seed speed PI smoothly before blend handoff */
            ax->fb_blend_seeded = 0U;
            ax->spd_ref_rads    = omega_m;
            if (cmd->mode == MODE_TORQUE) {
                ax->iq_cmd  = foc_clipf(cmd->target_iq_a, -iq_lim, iq_lim);
                ax->spd_int = ax->iq_cmd;
            } else {
                const float ff_hold = dir_f * foc_clipf(istart * 0.22f, 0.04f, iq_lim);
                ax->spd_int = ff_hold;
                ax->iq_cmd  = ff_hold;
            }
            t->rpm_ref_c10 = foc_round_i32(dir_f * ho_rpm * 10.0f);
        } else if (cmd->mode == MODE_TORQUE) {
            ax->fb_blend_seeded = 0U;
            ax->iq_cmd          = foc_clipf(cmd->target_iq_a, -iq_lim, iq_lim);
            ax->spd_ref_rads    = omega_m;
            ax->spd_int         = ax->iq_cmd;
            t->rpm_ref_c10      = t->rpm_c10;
        } else if ((cmd->mode == MODE_MIT) && can_pos) {
            /* Zero-speed capable sensorless MIT impedance mode (e.g. HFI) */
            ax->fb_blend_seeded = 0U;
            const float pos_rad = (float)(pos_deg * (double)FOC_DEG_TO_RAD);
            const float pos_err = cmd->mit_p_des - pos_rad;
            const float vel_err = cmd->mit_v_des - omega_m;
            const float tau_cmd = cmd->mit_kp * pos_err + cmd->mit_kd * vel_err + cmd->mit_t_ff;
            const float kt      = foc_config_kt(cfg);
            ax->iq_cmd          = foc_clipf(tau_cmd / kt, -iq_lim, iq_lim);
            ax->spd_ref_rads    = cmd->mit_v_des;
            ax->spd_int         = ax->iq_cmd;
            t->rpm_ref_c10      = foc_round_i32(cmd->mit_v_des * FOC_RADS_TO_RPM * 10.0f);
            t->pos_ref_cdeg     = foc_round_i32(cmd->mit_p_des * FOC_RAD_TO_DEG * 100.0f);
        } else {
            /* Sensorless closed-loop SPEED (or POS when FOC_FB_CAP_POS_MIT is set) */
            float desired_rpm;
            if ((cmd->mode == MODE_POS) && can_pos) {
                const float pos_err_rad = (float)((double)cmd->target_pos_deg - pos_deg) * FOC_DEG_TO_RAD;
                const float vmax        = foc_clipf(cfg->pos_max_rpm, 5.0f, max_cmd_rpm) * FOC_RPM_TO_RADS;
                const float raw_vel_cmd = cfg->pos_kp * pos_err_rad - cfg->pos_kd * omega_m;
                desired_rpm             = foc_clipf(raw_vel_cmd, -vmax, vmax) * FOC_RADS_TO_RPM;
                ax->fb_blend_seeded     = 0U;
            } else {
                desired_rpm = foc_clipf(cmd->target_rpm, -max_cmd_rpm, max_cmd_rpm);
                if (obs_stage == (uint8_t)FOC_FB_STAGE_BLEND) {
                    /* Hold handoff speed cleanly during blend */
                    desired_rpm = dir_f * ho_rpm;
                    if (!ax->fb_blend_seeded) {
                        ax->spd_ref_rads    = omega_m;
                        ax->fb_blend_seeded = 1U;
                    }
                } else {
                    ax->fb_blend_seeded = 0U;
                    if (min_rpm > 0.0f) {
                        /* Closed-loop: detect requested direction reversal */
                        if ((desired_rpm * dir_f) < -min_rpm) {
                            if ((fabsf(rpm_now) <= (min_rpm * 1.10f)) && (fb->request_reversal != NULL)) {
                                const uint32_t pm = __get_PRIMASK();
                                __disable_irq();
                                fb->request_reversal(ax->axis_idx, cfg, (desired_rpm < 0.0f) ? -1 : 1);
                                __set_PRIMASK(pm);
                                desired_rpm = 0.0f;
                            } else {
                                desired_rpm = dir_f * (min_rpm * 0.85f);
                            }
                        } else if (fabsf(desired_rpm) < min_rpm) {
                            /* Keep above minimum observability speed while running */
                            desired_rpm = dir_f * min_rpm;
                        }
                    }
                }
            }

            const float desired_rads = desired_rpm * FOC_RPM_TO_RADS;
            const float max_step     = fmaxf(cfg->accel_rpm_s, 50.0f) * FOC_RPM_TO_RADS * BSP_OUTER_DT_S;
            const float diff         = desired_rads - ax->spd_ref_rads;
            if (diff > max_step)       { ax->spd_ref_rads += max_step; }
            else if (diff < -max_step) { ax->spd_ref_rads -= max_step; }
            else                       { ax->spd_ref_rads  = desired_rads; }

            const float ref_rpm = ax->spd_ref_rads * FOC_RADS_TO_RPM;
            const float spd_err = ax->spd_ref_rads - omega_m;
            const float kp_s    = ((snap.spd_kp_scale > 0.0f) ? snap.spd_kp_scale : 1.0f) * cfg->spd_kp;
            const float ki_s    = ((snap.spd_ki_scale > 0.0f) ? snap.spd_ki_scale : 1.0f) * cfg->spd_ki;
            const bool allow_brake = ((fb->caps & FOC_FB_CAP_REGEN_BRAKE) != 0U) &&
                                     (obs_stage == (uint8_t)FOC_FB_STAGE_CLOSED) &&
                                     ((min_rpm <= 0.0f) || (fabsf(rpm_now) > (1.50f * min_rpm)));
            const float iq_lo   = allow_brake ? -iq_lim : ((obs_dir > 0) ? 0.0f : -iq_lim);
            const float iq_hi   = allow_brake ?  iq_lim : ((obs_dir > 0) ? iq_lim : 0.0f);
            const float p_term  = kp_s * spd_err;
            const float trial_i = ax->spd_int + (ki_s * BSP_OUTER_DT_S) * spd_err;
            const float ff_fr   = foc_fric_feedforward_a(cfg, ref_rpm);
            const float out_raw = p_term + trial_i + ff_fr;
            const float out_sat = foc_clipf(out_raw, iq_lo, iq_hi);
            if ((out_raw == out_sat) || (spd_err * (out_sat - out_raw) > 0.0f)) {
                ax->spd_int = foc_clipf(trial_i, iq_lo, iq_hi);
            }
            ax->iq_cmd     = out_sat;
            t->rpm_ref_c10 = foc_round_i32(ref_rpm * 10.0f);
        }
        foc_axis_publish_fast_link(ax);
        return FAULT_NONE;
    }

    if (bridge_active && (t->state == AXIS_COG_CAL)) {
        bool done = false;
        foc_cog_step_2k(ax, t, &done);
        if (done && (done_evt != NULL)) { *done_evt = FOC_EVT_COG_DONE; }
    } else if (bridge_active && (t->state == AXIS_FRIC_CAL)) {
        bool done = false, failed = false;
        foc_fric_step_2k(ax, t, &done, &failed);
        if (done_evt != NULL) {
            if (done)        { *done_evt = FOC_EVT_FRIC_DONE; }
            else if (failed) { *done_evt = FOC_EVT_FRIC_FAIL; }
        }
    } else if (bridge_active && (t->state == AXIS_STEP_CAP) &&
               (g_stepcap.kind == (uint8_t)STEP_KIND_SPD) &&
               (g_stepcap.axis_idx == ax->axis_idx)) {
        float step_rpm = 0.0f;
        const bool done = foc_stepcap_step_2k(
            ax->axis_idx, rpm_now, (float)t->iq_ma * 0.001f, (float)t->vq_mv * 0.001f, &step_rpm);
        ax->spd_ref_rads   = step_rpm * FOC_RPM_TO_RADS;
        const float err    = ax->spd_ref_rads - e->omega_filt;
        const float p_term = cfg->spd_kp * err;
        const float ti     = ax->spd_int + (cfg->spd_ki * BSP_OUTER_DT_S) * err;
        const float ff_fr  = foc_fric_feedforward_a(cfg, step_rpm);
        const float raw    = p_term + ti + ff_fr;
        const float sat    = foc_clipf(raw, -iq_lim, iq_lim);
        if ((raw == sat) || (err * sat < 0.0f)) {
            ax->spd_int = foc_clipf(ti, -iq_lim, iq_lim);
        }
        ax->iq_cmd     = done ? 0.0f : sat;
        t->rpm_ref_c10 = foc_round_i32(step_rpm * 10.0f);
        if (done && (done_evt != NULL)) { *done_evt = FOC_EVT_STEP_DONE; }
    } else if (bridge_active && (t->state == AXIS_RUN)) {
        switch (cmd->mode) {
        case MODE_TORQUE:
            ax->iq_cmd       = foc_clipf(cmd->target_iq_a, -iq_lim, iq_lim);
            ax->spd_ref_rads = e->omega_filt;
            ax->spd_int      = ax->iq_cmd;
            t->rpm_ref_c10   = t->rpm_c10;
            break;

        case MODE_MIT: {
            /* Pure passive MIT impedance law (uses low-lag 1st-order omega_fast for
             * high phase margin at 50-100 Hz; no remote-velocity friction bang-bang):
             *   tau = Kp * (p_des - p) + Kd * (v_des - v) + t_ff
             * Anti-cogging feedforward runs smoothly in the 20 kHz inner loop. */
            const float pos_rad = (float)(pos_deg * (double)FOC_DEG_TO_RAD);
            const float pos_err = cmd->mit_p_des - pos_rad;
            const float vel_err = cmd->mit_v_des - e->omega_fast;
            const float tau_cmd = cmd->mit_kp * pos_err + cmd->mit_kd * vel_err + cmd->mit_t_ff;
            const float kt      = foc_config_kt(cfg);
            ax->iq_cmd          = foc_clipf(tau_cmd / kt, -iq_lim, iq_lim);
            ax->spd_ref_rads    = cmd->mit_v_des;
            ax->spd_int         = ax->iq_cmd;
            t->rpm_ref_c10      = foc_round_i32(cmd->mit_v_des * FOC_RADS_TO_RPM * 10.0f);
            t->pos_ref_cdeg     = foc_round_i32(cmd->mit_p_des * FOC_RAD_TO_DEG * 100.0f);
            break;
        }

        case MODE_SPEED:
        case MODE_POS: {
            float desired_rads;
            if (cmd->mode == MODE_POS) {
                const float pos_err_rad = (float)((double)cmd->target_pos_deg - pos_deg) * FOC_DEG_TO_RAD;
                const float vmax        = foc_clipf(cfg->pos_max_rpm, 5.0f, max_cmd_rpm) * FOC_RPM_TO_RADS;
                /* Position PD: P on angle error, D damps measured velocity (no setpoint kick) */
                const float raw_vel_cmd = cfg->pos_kp * pos_err_rad - cfg->pos_kd * e->omega_filt;
                desired_rads            = foc_clipf(raw_vel_cmd, -vmax, vmax);
            } else {
                desired_rads = foc_clipf(cmd->target_rpm, -max_cmd_rpm, max_cmd_rpm) * FOC_RPM_TO_RADS;
            }

            /* Slew-rate limiter */
            const float max_step = fmaxf(cfg->accel_rpm_s, 10.0f) * FOC_RPM_TO_RADS * BSP_OUTER_DT_S;
            const float diff     = desired_rads - ax->spd_ref_rads;
            if (diff > max_step)       { ax->spd_ref_rads += max_step; }
            else if (diff < -max_step) { ax->spd_ref_rads -= max_step; }
            else                       { ax->spd_ref_rads  = desired_rads; }

            const float ref_rpm = ax->spd_ref_rads * FOC_RADS_TO_RPM;
            const float spd_err = ax->spd_ref_rads - e->omega_filt;
            const float p_term  = cfg->spd_kp * spd_err;
            const float trial_i = ax->spd_int + (cfg->spd_ki * BSP_OUTER_DT_S) * spd_err;
            const float ff_fr   = foc_fric_feedforward_a(cfg, ref_rpm);
            const float out_raw = p_term + trial_i + ff_fr;
            const float out_sat = foc_clipf(out_raw, -iq_lim, iq_lim);

            /* Conditional anti-windup */
            if ((out_raw == out_sat) || (spd_err * out_sat < 0.0f)) {
                ax->spd_int = foc_clipf(trial_i, -iq_lim, iq_lim);
            }
            ax->iq_cmd     = out_sat;
            t->rpm_ref_c10 = foc_round_i32(ref_rpm * 10.0f);
            break;
        }

        case MODE_OPEN:
            ax->iq_cmd     = 0.0f;
            t->rpm_ref_c10 = foc_round_i32(cmd->open_rpm * 10.0f);
            break;

        default:
            ax->iq_cmd     = 0.0f;
            t->rpm_ref_c10 = 0;
            break;
        }
    } else {
        t->rpm_ref_c10 = (cmd->mode == MODE_OPEN)
            ? foc_round_i32(cmd->open_rpm * 10.0f)
            : foc_round_i32(cmd->target_rpm * 10.0f);
    }

    foc_axis_publish_fast_link(ax);
    return obs_fault;
}

static void apply_svpwm(volatile axis_telem_t *t, float va, float vb, float vbus, foc_duty_t *duty)
{
    const float inv_vbus   = 1.0f / fmaxf(vbus, 6.0f);
    const float u          = va * inv_vbus;
    const float v          = (-0.5f * va + FOC_SQRT3_2 * vb) * inv_vbus;
    const float w          = (-0.5f * va - FOC_SQRT3_2 * vb) * inv_vbus;

    const float hi         = fmaxf(u, fmaxf(v, w));
    const float lo         = fminf(u, fminf(v, w));
    const float raw_spread = hi - lo;
    const float scale      = BSP_MAX_DUTY_SPREAD / fmaxf(BSP_MAX_DUTY_SPREAD, raw_spread);
    const float mid        = 0.5f * (hi + lo);

    duty->u = 0.5f + (u - mid) * scale;
    duty->v = 0.5f + (v - mid) * scale;
    duty->w = 0.5f + (w - mid) * scale;
    t->duty_spread_pm = (uint32_t)(raw_spread * scale * 1000.0f + 0.5f);
}

axis_fault_t foc_axis_step_20k(foc_axis_t *ax,
                               volatile axis_telem_t *t,
                               float iu,
                               float iv,
                               float vbus,
                               uint32_t isr_tick,
                               foc_duty_t *duty,
                               uint8_t *done_evt)
{
    if (done_evt != NULL) { *done_evt = FOC_EVT_NONE; }
    const foc_config_t  *cfg = &ax->cfg;
    const foc_command_t *cmd = &ax->cmd;
    foc_observer_t      *e   = &ax->obs;
    const float pp = (float)((cfg->pole_pairs > 0U) ? cfg->pole_pairs : 1U);

    /* Clarke transform */
    const float ia = iu;
    const float ib = (iu + 2.0f * iv) * FOC_INV_SQRT3;

    const foc_fb_ops_t  *fb  = foc_fb_get(cfg->sensor_type);
    const bool           is_sl = (fb != NULL) && (fb->kind == FOC_FB_KIND_SENSORLESS);

    float   theta_e      = 0.0f;
    float   omega_e      = 0.0f;
    float   id_ref       = 0.0f;
    float   iq_ref       = 0.0f;
    float   vd_inj       = 0.0f;
    float   vq_inj       = 0.0f;
    uint8_t sl_stage     = (uint8_t)FOC_FB_STAGE_IDLE;
    uint8_t sl_out_flags = 0U;
    bool    voltage_open = false;

    if (t->state == AXIS_AUDIO) {
        return foc_audio_step_20k(ax, t, iu, iv, vbus, duty, done_evt);
    }

    if (t->state == AXIS_MOTOR_ID) {
        float va = 0.0f, vb = 0.0f;
        float id_m = 0.0f, iq_m = 0.0f, vd_m = 0.0f, vq_m = 0.0f, th_m = 0.0f;
        bool mid_ok = false, mid_fail = false;
        const axis_fault_t mf = foc_motor_id_step_20k(
            ax, iu, iv, ia, ib, vbus, &va, &vb,
            &id_m, &iq_m, &vd_m, &vq_m, &th_m, &mid_ok, &mid_fail);
        t->id_ma        = (int32_t)(1000.0f * id_m);
        t->iq_ma        = (int32_t)(1000.0f * iq_m);
        t->iq_ref_ma    = 0;
        t->vd_mv        = (int32_t)(1000.0f * vd_m);
        t->vq_mv        = (int32_t)(1000.0f * vq_m);
        t->theta_e_mrad = (int32_t)(th_m * 1000.0f);
        if (mf != FAULT_NONE) { return mf; }
        if (mid_ok || mid_fail) {
            if (done_evt != NULL) {
                *done_evt = mid_ok ? FOC_EVT_MID_DONE : FOC_EVT_MID_FAIL;
            }
            duty->u = duty->v = duty->w = 0.5f;
            return FAULT_NONE;
        }
        apply_svpwm(t, va, vb, vbus, duty);
        return FAULT_NONE;
    }

    if (t->state == AXIS_ENC_CAL) {
        if (!e->valid) { return FAULT_ENC_LOSS; }
        const float i_cal      = foc_clipf(cfg->cal_current_a, 0.15f, BSP_HARD_CAL_A);
        const float sweep_step = (FOC_TWO_PI * pp) / (float)CAL_SWEEP_TICKS;
        ++ax->cal_ticks;

        if (ax->cal_stage == 0U) {
            const float frac = fminf((float)ax->cal_ticks / (float)CAL_RAMP_TICKS, 1.0f);
            id_ref  = i_cal * frac;
            theta_e = 0.0f;
            if (ax->cal_ticks >= CAL_RAMP_TICKS) {
                ax->cal_stage = 1U;
                ax->cal_ticks = 0U;
            }
        } else if (ax->cal_stage == 1U) {
            id_ref  = i_cal;
            theta_e = 0.0f;
            if (ax->cal_ticks >= CAL_HOLD_TICKS) {
                ax->cal_mech_start = foc_observer_mech_rad_unwrapped(e);
                ax->cal_theta_e    = 0.0f;
                ax->cal_stage      = 2U;
                ax->cal_ticks      = 0U;
            }
        } else if (ax->cal_stage == 2U) {
            id_ref          = i_cal;
            ax->cal_theta_e += sweep_step;
            theta_e         = foc_wrap_pi(ax->cal_theta_e);
            if (ax->cal_ticks >= CAL_SWEEP_TICKS) {
                ax->cal_mech_peak = foc_observer_mech_rad_unwrapped(e);
                const double travel = ax->cal_mech_peak - ax->cal_mech_start;
                if ((fabs(travel) < 0.80 * (double)FOC_TWO_PI) ||
                    (fabs(travel) > 1.20 * (double)FOC_TWO_PI)) {
                    return FAULT_ENC_CAL;
                }
                e->dir          = (travel > 0.0) ? 1 : -1;
                ax->cal_stage   = 3U;
                ax->cal_ticks   = 0U;
                ax->cal_sum_sin = 0.0f;
                ax->cal_sum_cos = 0.0f;
                ax->cal_samples = 0U;
            }
        } else if (ax->cal_stage == 3U) {
            id_ref          = i_cal;
            ax->cal_theta_e -= sweep_step;
            theta_e         = foc_wrap_pi(ax->cal_theta_e);
            if ((ax->cal_ticks % 20U) == 0U) {
                float mech_sample = e->frac_rad;
                if ((fb != NULL) && (fb->read_enc_rad_20k != NULL)) {
                    float live_rad = 0.0f;
                    if (fb->read_enc_rad_20k(ax->axis_idx, cfg, &live_rad)) {
                        mech_sample = live_rad;
                    }
                }
                const float mech_e = (float)e->dir * pp * mech_sample;
                const float diff   = foc_wrap_pi(ax->cal_theta_e - mech_e);
                ax->cal_sum_sin   += foc_sinf(diff);
                ax->cal_sum_cos   += foc_cosf(diff);
                ++ax->cal_samples;
            }
            if (ax->cal_ticks >= CAL_SWEEP_TICKS) {
                ax->cal_stage = 4U;
                ax->cal_ticks = 0U;
            }
        } else {
            id_ref          = i_cal;
            ax->cal_theta_e += sweep_step;
            theta_e         = foc_wrap_pi(ax->cal_theta_e);
            if ((ax->cal_ticks % 20U) == 0U) {
                float mech_sample = e->frac_rad;
                if ((fb != NULL) && (fb->read_enc_rad_20k != NULL)) {
                    float live_rad = 0.0f;
                    if (fb->read_enc_rad_20k(ax->axis_idx, cfg, &live_rad)) {
                        mech_sample = live_rad;
                    }
                }
                const float mech_e = (float)e->dir * pp * mech_sample;
                const float diff   = foc_wrap_pi(ax->cal_theta_e - mech_e);
                ax->cal_sum_sin   += foc_sinf(diff);
                ax->cal_sum_cos   += foc_cosf(diff);
                ++ax->cal_samples;
            }
            if (ax->cal_ticks >= CAL_SWEEP_TICKS) {
                const float zero      = foc_wrap_2pi(atan2f(ax->cal_sum_sin, ax->cal_sum_cos));
                const float r         = hypotf(ax->cal_sum_sin, ax->cal_sum_cos) /
                                        fmaxf((float)ax->cal_samples, 1.0f);
                const float sigma_rad = (r < 0.999999f)
                                        ? sqrtf(fmaxf(0.0f, -2.0f * logf(fmaxf(r, 0.01f))))
                                        : 0.0f;
                e->elec_zero         = zero;
                e->calibrated        = 1U;
                e->cal_err_deg       = sigma_rad * FOC_RAD_TO_DEG;
                ax->fast.elec_zero   = zero;
                ax->fast.calibrated  = 1U;
                ax->fast.dir         = e->dir;
                t->enc_cal           = 1U;
                t->enc_dir           = e->dir;
                t->enc_zero_mrad     = foc_round_i32(zero * 1000.0f);
                t->cal_err_cdeg      = foc_round_i32(e->cal_err_deg * 100.0f);
                if (done_evt != NULL) { *done_evt = FOC_EVT_ALIGN_DONE; }
                duty->u = duty->v = duty->w = 0.5f;
                return FAULT_NONE;
            }
        }
    } else if ((t->state == AXIS_RUN) || (t->state == AXIS_COG_CAL) ||
               (t->state == AXIS_FRIC_CAL) || (t->state == AXIS_DT_CAL) ||
               (t->state == AXIS_STEP_CAP)) {
        ++ax->run_ticks;
        if ((t->state == AXIS_RUN) && (cmd->mode == MODE_OPEN)) {
            omega_e          = cmd->open_rpm * FOC_RPM_TO_RADS * pp;
            ax->open_theta_e = foc_wrap_pi(ax->open_theta_e + omega_e * BSP_PWM_DT_S);
            theta_e          = ax->open_theta_e;
            voltage_open     = true;
        } else if ((t->state == AXIS_RUN) && (cmd->mode == MODE_OFF)) {
            duty->u = duty->v = duty->w = 0.5f;
            return FAULT_NONE;
        } else if ((t->state == AXIS_RUN) && is_sl) {
            const float th_scale = (ax->axis_idx < 2U) ? g_bsp_thermal_scale[ax->axis_idx] : 1.0f;
            const float iq_lim   = foc_clipf(cfg->iq_limit_a, 0.05f, BSP_HARD_IQ_LIM_A) * th_scale;
            const foc_fb_step_in_t fb_in = {
                .cfg          = cfg,
                .cmd          = cmd,
                .ia           = ia,
                .ib           = ib,
                .vbus         = vbus,
                .iq_outer_cmd = ax->fast.iq_cmd,
                .iq_lim       = iq_lim
            };
            foc_fb_step_out_t fb_out;
            memset(&fb_out, 0, sizeof(fb_out));
            const axis_fault_t sl_flt = (fb->step_20k != NULL)
                ? fb->step_20k(ax->axis_idx, &fb_in, &fb_out)
                : FAULT_FB_LOCK;
            if (sl_flt != FAULT_NONE) {
                return sl_flt;
            }
            theta_e  = fb_out.theta_e;
            omega_e  = fb_out.omega_e;
            id_ref   = fb_out.id_ref;
            iq_ref   = fb_out.iq_ref;
            vd_inj       = fb_out.vd_inj;
            vq_inj       = fb_out.vq_inj;
            sl_stage     = fb_out.stage;
            sl_out_flags = fb_out.flags;

            /* Optional shadow ground-truth angle diff vs physical encoder (diagnostics only!) */
            const foc_fast_link_t *fl = &ax->fast;
            if (fl->valid && fl->calibrated) {
                const uint32_t age_ticks = isr_tick - fl->sample_tick;
                const float dt_extrap    = fminf((float)age_ticks * BSP_PWM_DT_S, 0.002f) +
                                           foc_clipf(cfg->enc_lag_us, 0.0f, 1500.0f) * 1.0e-6f;
                const float mech_now     = fl->frac_rad + fl->pll_omega * dt_extrap;
                const float th_enc       = foc_wrap_pi((float)fl->dir * pp * mech_now + fl->elec_zero);
                t->smo_err_mrad          = (int32_t)(1000.0f * foc_wrap_pi(fb_out.theta_est - th_enc));
            } else {
                t->smo_err_mrad = 0;
            }
        } else {
            const foc_fast_link_t *fl = &ax->fast;
            const bool locked_cur_op = (t->state == AXIS_DT_CAL) ||
                                       ((t->state == AXIS_STEP_CAP) &&
                                        ((g_stepcap.kind == (uint8_t)STEP_KIND_CUR_D) ||
                                         (g_stepcap.kind == (uint8_t)STEP_KIND_CUR_Q)));
            float mech_now = 0.0f;
            if (fl->valid && fl->calibrated) {
                if ((fb != NULL) && (fb->read_enc_rad_20k != NULL) &&
                    fb->read_enc_rad_20k(ax->axis_idx, cfg, &mech_now)) {
                    /* Direct hardware timer read (e.g. CMFOC 3.1 ABZ): native CPR precision
                     * with zero 2 kHz polling age and zero I2C lag over-compensation. */
                } else {
                    const uint32_t age_ticks = isr_tick - fl->sample_tick;
                    const float dt_extrap    = fminf((float)age_ticks * BSP_PWM_DT_S, 0.002f) +
                                               foc_clipf(cfg->enc_lag_us, 0.0f, 1500.0f) * 1.0e-6f;
                    mech_now                 = fl->frac_rad + fl->pll_omega * dt_extrap;
                }
                theta_e                  = foc_wrap_pi((float)fl->dir * pp * mech_now + fl->elec_zero);
                omega_e                  = pp * fl->omega_filt;
            } else if (locked_cur_op) {
                /* Locked-rotor Deadtime ID & 20 kHz Current Step work cleanly without an encoder */
                theta_e = 0.0f;
                omega_e = 0.0f;
            } else {
                if (!fl->valid) { return FAULT_ENC_LOSS; }
                return FAULT_ENC_CAL;
            }

            const float th_scale = (ax->axis_idx < 2U) ? g_bsp_thermal_scale[ax->axis_idx] : 1.0f;
            const float iq_lim   = foc_clipf(cfg->iq_limit_a, 0.05f, BSP_HARD_IQ_LIM_A) * th_scale;
            if (t->state == AXIS_DT_CAL) {
                id_ref  = foc_dt_get_id_ref_20k(ax);
                iq_ref  = 0.0f;
                omega_e = 0.0f;
            } else if ((t->state == AXIS_STEP_CAP) &&
                       foc_stepcap_get_cur_ref_20k(ax->axis_idx, &id_ref, &iq_ref)) {
                id_ref = foc_clipf(id_ref, -iq_lim, iq_lim);
                iq_ref = foc_clipf(iq_ref, -iq_lim, iq_lim);
            } else {
                id_ref = 0.0f;
                const float cog_gain = (t->state == AXIS_COG_CAL) ? 1.0f : foc_clipf(cfg->cog_gain, 0.0f, 1.5f);
                const float iq_cog   = foc_cog_lookup_20k(&ax->cog, mech_now, cog_gain);
                iq_ref               = foc_clipf(fl->iq_cmd + iq_cog, -iq_lim, iq_lim);
            }
        }
    }

    const float s  = foc_sinf(theta_e);
    const float c  = foc_cosf(theta_e);
    const float id = ia * c + ib * s;
    const float iq = ib * c - ia * s;

    const bool  direct_volt = ((sl_out_flags & FOC_FB_OUT_DIRECT_DQ_VOLT) != 0U);
    const bool  hex_overmod = ((sl_out_flags & FOC_FB_OUT_HEX_OVERMOD) != 0U);
    const float v_bus_max   = BSP_MAX_DUTY_SPREAD * vbus * (hex_overmod ? (2.0f / 3.0f) : FOC_INV_SQRT3);
    const float v_max       = fminf(foc_clipf(cfg->vlim_v, 1.0f, BSP_HARD_VLIM_V), v_bus_max);

    float vd, vq;
    if (voltage_open) {
        vd = foc_clipf(cmd->open_vd_v, -v_max, v_max);
        vq = foc_clipf(cmd->open_vq_v, -v_max, v_max);
    } else if (direct_volt) {
        vd = vd_inj;
        vq = vq_inj;
        const float v_norm = sqrtf(vd * vd + vq * vq);
        if (v_norm > v_max) {
            const float k = v_max / v_norm;
            vd *= k;
            vq *= k;
        }
        ax->id_int = 0.0f;
        ax->iq_int = 0.0f;
    } else {
        float kp_i, ki_i;
        if (cfg->cur_loop_mode == (uint8_t)CUR_LOOP_EXPLICIT) {
            kp_i = foc_clipf(cfg->cur_kp, 0.01f, 100.0f);
            ki_i = foc_clipf(cfg->cur_ki, 0.0f, 50000.0f);
        } else {
            const float wc = FOC_TWO_PI * foc_clipf(cfg->cur_bw_hz, 20.0f, 1000.0f);
            kp_i = wc * cfg->ls_h;
            ki_i = wc * cfg->rs_ohm;
        }

        const float err_d = id_ref - id;
        const float err_q = iq_ref - iq;

        const bool  ff_ok = ((t->state == AXIS_RUN) &&
                             (!is_sl || (((fb->caps & FOC_FB_CAP_CLOSED_FF) != 0U) &&
                                         (sl_stage == (uint8_t)FOC_FB_STAGE_CLOSED)))) ||
                            (t->state == AXIS_COG_CAL) ||
                            (t->state == AXIS_FRIC_CAL) || (t->state == AXIS_STEP_CAP);
        const float ff    = (cfg->ff_enable && ff_ok) ? 1.0f : 0.0f;
        const float vd_ff = ff * (-omega_e * cfg->ls_h * iq_ref);
        const float vq_ff = ff * (omega_e * cfg->ls_h * id_ref + omega_e * cfg->flux_wb);

        /* Low-R sensorless open-loop I/f hybrid passive damping:
         * Stiff d-axis locks synchronous flux while soft ~8 Hz q-axis preserves natural stator-R
         * electromagnetic damping so ultra-low-R / 2000+ KV rotors never hunt or slip before BLEND! */
        const bool smo_if_damp = (t->state == AXIS_RUN) && is_sl &&
                                 ((fb->caps & FOC_FB_CAP_LOW_R_IF_DAMP) != 0U) &&
                                 (cfg->rs_ohm < 1.0f) &&
                                 ((sl_stage == (uint8_t)FOC_FB_STAGE_RAMP) ||
                                  (sl_stage == (uint8_t)FOC_FB_STAGE_ACQ));
        float kp_q = kp_i;
        float ki_q = ki_i;
        if (smo_if_damp) {
            ki_q = foc_clipf(60.0f * cfg->rs_ohm, 8.0f, 400.0f);
            kp_q = (fabsf(iq) > (0.85f * fmaxf(fabsf(id_ref), 0.30f))) ? (0.5f * kp_i) : 0.0f;
        }

        const float trial_id = ax->id_int + (ki_i * BSP_PWM_DT_S) * err_d;
        const float trial_iq = ax->iq_int + (ki_q * BSP_PWM_DT_S) * err_q;

        vd = trial_id + kp_i * err_d + vd_ff;
        vq = trial_iq + kp_q * err_q + vq_ff;

        const float v_norm = sqrtf(vd * vd + vq * vq);
        if (v_norm > v_max) {
            const float k = v_max / v_norm;
            vd *= k;
            vq *= k;
            if (err_d * vd < 0.0f) { ax->id_int = foc_clipf(trial_id, -v_max, v_max); }
            if (err_q * vq < 0.0f) { ax->iq_int = foc_clipf(trial_iq, -v_max, v_max); }
        } else {
            ax->id_int = foc_clipf(trial_id, -v_max, v_max);
            ax->iq_int = foc_clipf(trial_iq, -v_max, v_max);
        }

        /* Optional carrier voltage injection (e.g. pulsating HFI) from custom feedback source */
        if ((vd_inj != 0.0f) || (vq_inj != 0.0f)) {
            vd += vd_inj;
            vq += vq_inj;
            const float vi_norm = sqrtf(vd * vd + vq * vq);
            if (vi_norm > v_max) {
                const float ki = v_max / vi_norm;
                vd *= ki;
                vq *= ki;
            }
        }
    }

    t->id_ma        = (int32_t)(1000.0f * id);
    t->iq_ma        = (int32_t)(1000.0f * iq);
    t->iq_ref_ma    = (int32_t)(1000.0f * iq_ref);
    t->vd_mv        = (int32_t)(1000.0f * vd);
    t->vq_mv        = (int32_t)(1000.0f * vq);
    t->theta_e_mrad = (int32_t)(theta_e * 1000.0f);

    /* Tick-exact recording for Deadtime ID or 20 kHz Current Step Capture */
    if (t->state == AXIS_DT_CAL) {
        bool dt_done = false, dt_fail = false;
        foc_dt_record_20k(ax, iu, iv, id, vd, s, c, vbus, &dt_done, &dt_fail);
        if (done_evt != NULL) {
            if (dt_done)      { *done_evt = FOC_EVT_DT_DONE; }
            else if (dt_fail) { *done_evt = FOC_EVT_DT_FAIL; }
        }
    } else if (t->state == AXIS_STEP_CAP) {
        if (foc_stepcap_record_20k(ax->axis_idx, id_ref, iq_ref, id, iq, vd, vq)) {
            if (done_evt != NULL) { *done_evt = FOC_EVT_STEP_DONE; }
        }
    }

    /* +0.5*Ts PWM update lead compensation (bypassed when plugin provides explicit commutation angle) */
    float s_out, c_out;
    if (direct_volt) {
        s_out = s;
        c_out = c;
    } else {
        const float theta_out = foc_wrap_pi(theta_e + (0.5f * BSP_PWM_DT_S) * omega_e);
        s_out = foc_sinf(theta_out);
        c_out = foc_cosf(theta_out);
    }
    float va              = vd * c_out - vq * s_out;
    float vb              = vd * s_out + vq * c_out;
    if (hex_overmod) {
        const float inv_vb = 1.0f / fmaxf(vbus, 6.0f);
        const float pu     = va * inv_vb;
        const float pv     = (-0.5f * va + FOC_SQRT3_2 * vb) * inv_vb;
        const float pw     = (-0.5f * va - FOC_SQRT3_2 * vb) * inv_vb;
        const float hi     = fmaxf(pu, fmaxf(pv, pw));
        const float lo     = fminf(pu, fminf(pv, pw));
        const float sp     = hi - lo;
        if (sp > BSP_MAX_DUTY_SPREAD) {
            const float sc = BSP_MAX_DUTY_SPREAD / sp;
            va *= sc;
            vb *= sc;
        }
    }
    /* Record true motor terminal alpha-beta voltage for sensorless observers before deadtime FF */
    if ((t->state == AXIS_RUN) && is_sl && (fb->record_voltage_20k != NULL)) {
        fb->record_voltage_20k(ax->axis_idx, va, vb);
    }
    if ((t->state != AXIS_DT_CAL) && (t->state != AXIS_ENC_CAL)) {
        foc_dt_compensate_ab(cfg, iu, iv, vbus, &va, &vb);
    }
    apply_svpwm(t, va, vb, vbus, duty);
    return FAULT_NONE;
}

const char *foc_state_name(uint32_t st)
{
    static const char *const names[] = {
        "CAL_ADC", "READY", "BOOT", "ENC_CAL", "RUN", "FAULT",
        "COG_CAL", "FRIC_CAL", "DT_CAL", "STEP_CAP", "MOTOR_ID", "AUDIO"
    };
    return (st < (sizeof(names) / sizeof(names[0]))) ? names[st] : "?";
}

const char *foc_mode_name(uint32_t m)
{
    static const char *const names[] = {
        "OFF", "OPEN", "TORQUE", "SPEED", "POS", "MIT"
    };
    return (m < (sizeof(names) / sizeof(names[0]))) ? names[m] : "?";
}

const char *foc_fault_name(uint32_t f)
{
    static const char *const names[] = {
        "NONE", "CLOCK", "ADC_OFFSET", "ADC_TIMEOUT", "TIMING",
        "BUS_RANGE", "DRIVER_BKIN", "OVERCURRENT", "OVERTEMP",
        "ENC_LOSS", "ENC_CAL", "OVERSPEED", "SMO_LOCK", "OVERPOWER",
        "FLUX_LOCK", "FB_LOCK"
    };
    return (f < (sizeof(names) / sizeof(names[0]))) ? names[f] : "?";
}
