#include "app_telem.h"

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

#include "app_runtime.h"
#include "bsp_board.h"
#include "bsp_pwm_adc.h"
#include "bsp_uart.h"
#include "foc_audio.h"
#include "foc_math.h"
#include "foc_motor_id.h"
#include "foc_stepcap.h"
#include "proto_can.h"
#include "sensor_iface.h"

static telem_mode_t g_telem_mode       = TELEM_OFF;
static uint32_t     g_telem_hz         = 200U;
static uint32_t     g_telem_seq        = 0U;
static uint32_t     g_last_telem_t1    = 0U;
static uint32_t     g_last_audio_ms    = 0U;

/* Non-blocking UART dump pumps (zero tx_drops, zero 2 kHz jitter) */
static bool         g_cog_dump_active  = false;
static uint8_t      g_cog_dump_axis    = 0U;
static uint16_t     g_cog_dump_row     = 0U;
static bool         g_step_dump_active = false;
static uint16_t     g_step_dump_idx    = 0U;

void app_telem_set_mode(telem_mode_t mode, uint32_t hz)
{
    g_telem_mode = mode;
    if (mode != TELEM_OFF) {
        g_telem_hz      = hz;
        g_last_telem_t1 = bsp_timer1_ticks();
    }
}

void app_telem_start_cog_dump(uint8_t axis_idx)
{
    g_cog_dump_axis   = axis_idx;
    g_cog_dump_row    = 0U;
    g_cog_dump_active = true;
}

void app_telem_start_step_dump(void)
{
    g_step_dump_idx    = 0U;
    g_step_dump_active = true;
}

void app_telem_format_motor_id_done(unsigned axis_idx, char *buf, size_t sz)
{
    const foc_motor_id_t *m = &g_drv[axis_idx].foc.motor_id;
    (void)snprintf(buf, sz,
        "EVENT ID_DONE M%u mode=%s pp=%u pp_auto=%u pp_err=%.3f rs=%.4f ls_mh=%.4f "
        "flux_mwb=%.4f dt_ns=%.1f kv=%.1f kt=%.2f dir=%d zero=%.4f cal_err=%.2f "
        "rec_bw=%.0f rec_smo_g=%.1f rec_smo_i=%.2f rec_smo_rpm=%.0f rec_smo_pll=%.0f "
        "rec_flux_g=%.2f rec_flux_rpm=%.0f rec_flux_pll=%.0f "
        "qual=%u warn=0x%02X\r\n",
        axis_idx + 1U, m->static_only ? "STATIC" : "FULL",
        (unsigned)m->res_pp, (unsigned)m->pp_auto, (double)m->res_pp_err,
        (double)m->res_rs_ohm, (double)(m->res_ls_h * 1000.0f),
        (double)(m->res_flux_wb * 1000.0f), (double)m->res_dt_ns,
        (double)m->res_kv_rpm_v, (double)(m->res_kt_nm_a * 1000.0f),
        (int)m->res_dir, (double)m->res_elec_zero, (double)m->res_cal_err_deg,
        (double)m->rec_cur_bw_hz, (double)m->rec_smo_gain_v,
        (double)m->rec_smo_i_start_a, (double)m->rec_smo_handoff_rpm,
        (double)m->rec_smo_pll_bw_hz,
        (double)m->rec_flux_gain, (double)m->rec_flux_handoff_rpm,
        (double)m->rec_flux_pll_bw_hz,
        (unsigned)m->qual_score, (unsigned)m->warn_flags);
}

static void build_telem_payload(proto_telem_payload_t *p, uint32_t now_ms)
{
    can_proto_cfg_t ccfg;
    can_proto_stats_t cst;
    proto_can_get_cfg(&ccfg);
    proto_can_get_stats(&cst);

    p->seq       = ++g_telem_seq;
    p->uptime_ms = now_ms;
    p->vbus_mv   = (uint16_t)((g_board.bus_mv > 65535U) ? 65535U : g_board.bus_mv);
    p->t1_c10    = app_clip_i16(bsp_temp_get_c10(0U));
    p->t2_c10    = app_clip_i16(bsp_temp_get_c10(1U));
    const bool thermal_derating = (g_bsp_thermal_scale[0] < 0.995f) || (g_bsp_thermal_scale[1] < 0.995f);
    const bool m1_flux    = (g_drv[0].foc.cfg.sensor_type == (uint8_t)SENSOR_SENSORLESS_FLUX);
    const bool m2_flux    = (g_drv[1].foc.cfg.sensor_type == (uint8_t)SENSOR_SENSORLESS_FLUX);
    const bool m1_sixstep = (g_drv[0].foc.cfg.sensor_type == (uint8_t)SENSOR_SENSORLESS_SIXSTEP);
    const bool m2_sixstep = (g_drv[1].foc.cfg.sensor_type == (uint8_t)SENSOR_SENSORLESS_SIXSTEP);
    const bool m1_user    = (g_drv[0].foc.cfg.sensor_type >= (uint8_t)SENSOR_USER_BASE);
    const bool m2_user    = (g_drv[1].foc.cfg.sensor_type >= (uint8_t)SENSOR_USER_BASE);
    p->board_flags = (uint16_t)(
        (g_board.fault_pin   ? 0x0001U : 0x0000U) |
        (g_flash_loaded      ? 0x0002U : 0x0000U) |
        (cst.hw.ready        ? 0x0004U : 0x0000U) |
        (ccfg.motion_enabled ? 0x0008U : 0x0000U) |
        (cst.hw.bus_off      ? 0x0010U : 0x0000U) |
        ((BSP_HP_MODE != 0U) ? 0x0020U : 0x0000U) |
        (thermal_derating    ? 0x0040U : 0x0000U) |
        (m1_flux             ? 0x0100U : 0x0000U) |
        (m2_flux             ? 0x0200U : 0x0000U) |
        (m1_user             ? 0x0400U : 0x0000U) |
        (m2_user             ? 0x0800U : 0x0000U) |
        (m1_sixstep          ? 0x1000U : 0x0000U) |
        (m2_sixstep          ? 0x2000U : 0x0000U));

    for (unsigned i = 0U; i < 2U; ++i) {
        axis_telem_t a;
        app_snapshot_axis(i, &a);
        const foc_config_t *cfg = &g_drv[i].foc.cfg;
        proto_axis_telem_t *dst = &p->ax[i];

        dst->state = (uint8_t)a.state;
        dst->fault = (uint8_t)a.fault;
        dst->mode  = (uint8_t)a.mode;
        const bool comp_on = (g_drv[i].foc.cog.valid && (cfg->cog_gain > 0.001f)) ||
                             (cfg->fric_en != 0U) || (cfg->dt_en != 0U);
        uint8_t stype_wire;
        if (cfg->sensor_type >= (uint8_t)SENSOR_USER_BASE) {
            stype_wire = sensor_type_is_sensorless(cfg->sensor_type) ? 3U : 0U;
        } else if ((cfg->sensor_type == (uint8_t)SENSOR_SENSORLESS_FLUX) ||
                   (cfg->sensor_type == (uint8_t)SENSOR_SENSORLESS_SIXSTEP)) {
            stype_wire = 3U;
        } else {
            stype_wire = cfg->sensor_type & 0x03U;
        }
        dst->flags = (uint8_t)(
            (a.bridge_on ? 0x01U : 0x00U) |
            (a.enc_valid ? 0x02U : 0x00U) |
            (a.enc_cal   ? 0x04U : 0x00U) |
            ((cfg->cur_loop_mode == (uint8_t)CUR_LOOP_EXPLICIT) ? 0x08U : 0x00U) |
            ((stype_wire & 0x03U) << 4U) |
            (cfg->ff_enable ? 0x40U : 0x00U) |
            (comp_on ? 0x80U : 0x00U));
        dst->enc_raw      = (uint16_t)(a.enc_raw & 0x0FFFU);
        dst->duty_pm      = (uint16_t)((a.duty_spread_pm > 1000U) ? 1000U : a.duty_spread_pm);
        dst->id_ma        = app_clip_i16(a.id_ma);
        dst->iq_ma        = app_clip_i16(a.iq_ma);
        dst->iq_ref_ma    = app_clip_i16(a.iq_ref_ma);
        dst->vd_mv        = app_clip_i16(a.vd_mv);
        dst->vq_mv        = app_clip_i16(a.vq_mv);
        dst->peak_ma      = (uint16_t)((a.peak_ma > 65535U) ? 65535U : a.peak_ma);
        dst->rpm_c10      = a.rpm_c10;
        dst->rpm_ref_c10  = a.rpm_ref_c10;
        dst->pos_cdeg     = a.pos_cdeg;
        dst->pos_ref_cdeg = a.pos_ref_cdeg;
        dst->isr_us_c10   = (uint16_t)((a.max_cycles * 10U) / (BSP_CORE_HZ / 1000000U));
        dst->theta_e_mrad = app_clip_i16(a.theta_e_mrad);
    }
}

void app_telem_poll_events(void)
{
    for (unsigned i = 0U; i < 2U; ++i) {
        const uint8_t mid_st = g_drv[i].foc.motor_id.step_notify;
        if (mid_st != 0U) {
            g_drv[i].foc.motor_id.step_notify = 0U;
            char smsg[128];
            const foc_motor_id_t *m = &g_drv[i].foc.motor_id;
            (void)snprintf(smsg, sizeof(smsg),
                "EVENT ID_STEP M%u step=%u name=%s rs=%.4f ls_mh=%.4f pp=%u\r\n",
                i + 1U, (unsigned)mid_st, foc_motor_id_step_name(mid_st),
                (double)m->res_rs_ohm, (double)(m->res_ls_h * 1000.0f), (unsigned)m->res_pp);
            (void)bsp_uart_puts(smsg);
        }
        const uint8_t evt = g_drv[i].done_evt_flag;
        if (evt == FOC_EVT_NONE) { continue; }
        g_drv[i].done_evt_flag = FOC_EVT_NONE;
        char msg[384];
        const volatile axis_telem_t *t = &g_board.ax[i];
        const foc_config_t *cfg        = &g_drv[i].foc.cfg;
        if (evt == FOC_EVT_ALIGN_DONE) {
            (void)snprintf(msg, sizeof(msg),
                "EVENT CAL_DONE M%u dir=%ld zero=%.4f err=%ld.%02lddeg\r\n",
                i + 1U, (long)t->enc_dir, (double)g_drv[i].foc.obs.elec_zero,
                (long)(t->cal_err_cdeg / 100), (long)labs((long)(t->cal_err_cdeg % 100)));
        } else if (evt == FOC_EVT_COG_DONE) {
            const foc_cog_t *cg = &g_drv[i].foc.cog;
            (void)snprintf(msg, sizeof(msg),
                "EVENT COG_DONE M%u pass=%u rms=%.2fmA peak=%.2fmA fric=%.2fmA\r\n",
                i + 1U, (unsigned)cg->ilc_passes,
                (double)cg->rms_ma, (double)cg->peak_ma, (double)cg->fric_ma);
        } else if (evt == FOC_EVT_FRIC_DONE) {
            (void)snprintf(msg, sizeof(msg),
                "EVENT FRIC_DONE M%u ic=%.2fmA bv=%.2fuA/rpm rms=%.2fmA bias=%.2fmA\r\n",
                i + 1U, (double)(cfg->fric_ic_a * 1000.0f),
                (double)(cfg->fric_bv_a_per_rpm * 1.0e6f),
                (double)(cfg->fric_rms_a * 1000.0f), (double)(cfg->fric_bias_a * 1000.0f));
        } else if (evt == FOC_EVT_FRIC_FAIL) {
            (void)snprintf(msg, sizeof(msg), "EVENT FRIC_FAIL M%u code=%u\r\n",
                i + 1U, (unsigned)g_drv[i].foc.fric_cal.err_code);
        } else if (evt == FOC_EVT_DT_DONE) {
            const float vdt_mv = ((float)g_board.bus_mv * 0.001f) * (float)BSP_PWM_HZ * (cfg->dt_comp_ns * 1.0e-6f);
            (void)snprintf(msg, sizeof(msg),
                "EVENT DT_DONE M%u ns=%.1f vdt=%.1fmV rs=%.3f\r\n",
                i + 1U, (double)cfg->dt_comp_ns, (double)vdt_mv, (double)cfg->dt_rs_meas_ohm);
        } else if (evt == FOC_EVT_DT_FAIL) {
            (void)snprintf(msg, sizeof(msg), "EVENT DT_FAIL M%u code=%u\r\n",
                i + 1U, (unsigned)g_drv[i].foc.dt_cal.err_code);
        } else if (evt == FOC_EVT_STEP_DONE) {
            (void)snprintf(msg, sizeof(msg),
                "EVENT STEP_DONE M%u kind=%s rate=%lu pre=%u n=%u\r\n",
                i + 1U, foc_stepcap_kind_name(g_stepcap.kind),
                (unsigned long)g_stepcap.rate_hz,
                (unsigned)g_stepcap.pre_samples, (unsigned)g_stepcap.total_samples);
        } else if (evt == FOC_EVT_MID_DONE) {
            app_telem_format_motor_id_done(i, msg, sizeof(msg));
        } else if (evt == FOC_EVT_MID_FAIL) {
            const foc_motor_id_t *m = &g_drv[i].foc.motor_id;
            (void)snprintf(msg, sizeof(msg),
                "EVENT ID_FAIL M%u step=%u code=%u msg=%s\r\n",
                i + 1U, (unsigned)m->err_step, (unsigned)m->err_code,
                foc_motor_id_err_name(m->err_code));
        } else if (evt == FOC_EVT_AUDIO_DONE) {
            (void)snprintf(msg, sizeof(msg), "EVENT AUDIO_DONE M%u\r\n", i + 1U);
        } else {
            msg[0] = '\0';
        }
        if (msg[0] != '\0') { (void)bsp_uart_puts(msg); }
    }
}

void app_telem_poll_dumps(void)
{
    if (g_cog_dump_active) {
        unsigned budget = 4U;
        while (g_cog_dump_active && (budget-- > 0U) && (bsp_uart_tx_free() >= 1024U)) {
            const foc_cog_t *cg = &g_drv[g_cog_dump_axis].foc.cog;
            if (g_cog_dump_row < (FOC_COG_BINS / 16U)) {
                char line[160];
                const unsigned base = (unsigned)g_cog_dump_row * 16U;
                int pos = snprintf(line, sizeof(line), "COGLUT M%u %u", (unsigned)g_cog_dump_axis + 1U, base);
                for (unsigned k = 0U; k < 16U; ++k) {
                    const int32_t v10 = foc_round_i32(cg->lut[base + k] * 10000.0f); /* 0.1 mA */
                    pos += snprintf(line + pos, sizeof(line) - (size_t)pos, "%c%ld", (k == 0U) ? ' ' : ',', (long)v10);
                }
                (void)snprintf(line + pos, sizeof(line) - (size_t)pos, "\r\n");
                (void)bsp_uart_puts(line);
                ++g_cog_dump_row;
            } else {
                char done_l[128];
                (void)snprintf(done_l, sizeof(done_l),
                    "COGDONE M%u pass=%u rms=%.2f peak=%.2f fric=%.2f\r\n",
                    (unsigned)g_cog_dump_axis + 1U, (unsigned)cg->ilc_passes,
                    (double)cg->rms_ma, (double)cg->peak_ma, (double)cg->fric_ma);
                (void)bsp_uart_puts(done_l);
                g_cog_dump_active = false;
            }
        }
    }
    if (g_step_dump_active) {
        unsigned budget = 8U;
        while (g_step_dump_active && (budget-- > 0U) && (bsp_uart_tx_free() >= 1024U)) {
            if (g_step_dump_idx < g_stepcap.total_samples) {
                const step_sample_t *sp = &g_stepcap.buf[g_step_dump_idx];
                char line[64];
                (void)snprintf(line, sizeof(line), "STEPDATA %u,%d,%d,%d,%d\r\n",
                    (unsigned)g_step_dump_idx, (int)sp->ref, (int)sp->meas, (int)sp->aux1, (int)sp->aux2);
                (void)bsp_uart_puts(line);
                ++g_step_dump_idx;
            } else {
                (void)bsp_uart_puts("STEPDONE\r\n");
                g_step_dump_active = false;
            }
        }
    }
}

void app_telem_poll_stream(uint32_t now_ms)
{
    /* 50 Hz audio buffer watermark & voice status feedback while Motor Audio is active */
    if (foc_audio_any_active() && ((uint32_t)(now_ms - g_last_audio_ms) >= 20U)) {
        g_last_audio_ms = now_ms;
        proto_audio_stat_payload_t ap;
        ap.uptime_ms = now_ms;
        for (unsigned i = 0U; i < 2U; ++i) {
            foc_audio_axis_stat_t st;
            foc_audio_get_stat((uint8_t)i, &st);
            ap.ax[i].mode      = st.mode;
            ap.ax[i].fill_pct  = st.fill_pct;
            ap.ax[i].voices    = st.voices;
            ap.ax[i].flags     = st.flags;
            ap.ax[i].underruns = st.underruns;
            ap.ax[i].peak_ma   = st.peak_ma;
        }
        (void)proto_uart_send_audio_stat(&ap);
    }

    if (g_telem_mode == TELEM_OFF) { return; }

    const uint32_t t1_cur = bsp_timer1_ticks();
    const uint32_t period = BSP_TIMER1_HZ / ((g_telem_hz > 0U) ? g_telem_hz : 100U);
    if ((uint32_t)(t1_cur - g_last_telem_t1) < period) {
        return;
    }
    g_last_telem_t1 += period;
    if ((uint32_t)(t1_cur - g_last_telem_t1) > period) {
        g_last_telem_t1 = t1_cur;
    }

    proto_telem_payload_t tp;
    build_telem_payload(&tp, now_ms);
    if (g_telem_mode == TELEM_BIN) {
        (void)proto_uart_send_bin_telem(&tp);
    } else {
        (void)proto_uart_send_csv_telem(&tp);
    }
}
