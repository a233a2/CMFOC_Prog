#include "app_cli_reply.h"

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

#include "app_runtime.h"
#include "bsp_board.h"
#include "bsp_pwm_adc.h"
#include "bsp_uart.h"
#include "cmfoc_version.h"
#include "enc_as5600.h"
#include "flash_store.h"
#include "foc_feedback.h"
#include "proto_can.h"
#include "sensor_iface.h"

void app_cli_reply_pwmcfg(void)
{
    const uint32_t adc_khz = bsp_pwm_adc_clock_khz();
    char buf[208];
    (void)snprintf(buf, sizeof(buf),
        "PWMCFG pwm_hz=%lu act_hz=%lu dt_ns=%u dt_act_ns=%u top=%lu adc_mhz=%lu.%u min_hz=%u max_hz=%u min_dt=%u max_dt=%u\r\n",
        (unsigned long)BSP_PWM_REQ_HZ, (unsigned long)BSP_PWM_HZ,
        (unsigned)BSP_DEADTIME_NS, (unsigned)BSP_DEADTIME_ACT_NS,
        (unsigned long)BSP_PWM_TOP, (unsigned long)(adc_khz / 1000U), (unsigned)((adc_khz % 1000U) / 100U),
        (unsigned)BSP_PWM_MIN_HZ, (unsigned)BSP_PWM_MAX_HZ,
        (unsigned)BSP_DEADTIME_MIN_NS, (unsigned)BSP_DEADTIME_MAX_NS);
    (void)bsp_uart_puts(buf);
}

void app_cli_reply_version(void)
{
    char buf[224];
    (void)snprintf(buf, sizeof(buf),
        "VERSION release=%s fw=%s proto=%s hw=%s mcu=GD32F527RMT7 core_hz=%lu pwm_hz=%lu dt_ns=%u baud=%lu clk=%s\r\n",
        CMFOC_RELEASE_TAG, CMFOC_FW_VERSION_STR, CMFOC_PROTO_VER_STR, CMFOC_HW_REV_STR,
        (unsigned long)BSP_CORE_HZ, (unsigned long)BSP_PWM_REQ_HZ, (unsigned)BSP_DEADTIME_NS,
        (unsigned long)bsp_uart_get_baud(), bsp_board_clock_source_name());
    (void)bsp_uart_puts(buf);
}

void app_cli_reply_hpmode(const char *prefix)
{
    char buf[320];
    (void)snprintf(buf, sizeof(buf),
        "%s en=%u hard_iq=%.2fA hard_v=%.1fV hard_ocp=%umA hard_cal=%.2fA duty=%.2f "
        "vbus_max=%.1fV t_derate=%ld.%01ldC t_trip=%ld.%01ldC p_axis=%.0fW p_total=%.0fW "
        "scale1=%.2f scale2=%.2f p1=%.1fW p2=%.1fW\r\n",
        prefix, (unsigned)BSP_HP_MODE,
        (double)BSP_HARD_IQ_LIM_A, (double)BSP_HARD_VLIM_V,
        (unsigned)BSP_HARD_OCP_MA, (double)BSP_HARD_CAL_A, (double)BSP_MAX_DUTY_SPREAD,
        (double)BSP_BUS_RUN_MAX_MV * 0.001,
        (long)(BSP_TEMP_DERATE_C10 / 10), (long)labs((long)(BSP_TEMP_DERATE_C10 % 10)),
        (long)(BSP_TEMP_TRIP_C10 / 10), (long)labs((long)(BSP_TEMP_TRIP_C10 % 10)),
        (double)BSP_HARD_POWER_AXIS_W, (double)BSP_HARD_POWER_TOTAL_W,
        (double)g_bsp_thermal_scale[0], (double)g_bsp_thermal_scale[1],
        (double)g_drv[0].elec_power_w, (double)g_drv[1].elec_power_w);
    (void)bsp_uart_puts(buf);
}

void app_cli_reply_board(void)
{
    bsp_uart_stats_t us;
    flash_store_info_t fi;
    bsp_uart_get_stats(&us);
    flash_store_get_info(&fi);
    char buf[448];
    (void)snprintf(buf, sizeof(buf),
        "BOARD release=%s hw=%s vbus=%lu.%03luV flt_ok=%u T1=%ld.%01ldC T2=%ld.%01ldC "
        "hp=%u hard_iq=%.2fA hard_v=%.1fV hard_ocp=%umA hard_cal=%.2fA duty=%.2f "
        "vbus_max=%.1fV t_derate=%ld.%01ldC t_trip=%ld.%01ldC p_axis=%.0fW p_total=%.0fW "
        "pwm_hz=%lu dt_ns=%u enc_us=%lu flash=%u(saves=%lu,cog=%u) "
        "uart_baud=%lu rxerr=%lu txdrop=%lu uptime_ms=%lu\r\n",
        CMFOC_RELEASE_TAG, CMFOC_HW_REV_STR,
        (unsigned long)(g_board.bus_mv / 1000U), (unsigned long)(g_board.bus_mv % 1000U),
        (unsigned)g_board.fault_pin,
        (long)(bsp_temp_get_c10(0U) / 10), (long)labs((long)(bsp_temp_get_c10(0U) % 10)),
        (long)(bsp_temp_get_c10(1U) / 10), (long)labs((long)(bsp_temp_get_c10(1U) % 10)),
        (unsigned)BSP_HP_MODE,
        (double)BSP_HARD_IQ_LIM_A, (double)BSP_HARD_VLIM_V, (unsigned)BSP_HARD_OCP_MA,
        (double)BSP_HARD_CAL_A, (double)BSP_MAX_DUTY_SPREAD,
        (double)BSP_BUS_RUN_MAX_MV * 0.001,
        (long)(BSP_TEMP_DERATE_C10 / 10), (long)labs((long)(BSP_TEMP_DERATE_C10 % 10)),
        (long)(BSP_TEMP_TRIP_C10 / 10), (long)labs((long)(BSP_TEMP_TRIP_C10 % 10)),
        (double)BSP_HARD_POWER_AXIS_W, (double)BSP_HARD_POWER_TOTAL_W,
        (unsigned long)BSP_PWM_REQ_HZ, (unsigned)BSP_DEADTIME_NS,
        (unsigned long)g_board.enc_loop_us_max,
        fi.valid ? 1U : 0U, (unsigned long)fi.save_count, fi.cog_valid ? 1U : 0U,
        (unsigned long)us.baud, (unsigned long)us.rx_errors, (unsigned long)us.tx_drops,
        (unsigned long)bsp_millis());
    (void)bsp_uart_puts(buf);
}

void app_cli_reply_status(void)
{
    app_cli_reply_board();
    char buf[420];
    for (unsigned i = 0U; i < 2U; ++i) {
        axis_telem_t a;
        app_snapshot_axis(i, &a);
        const volatile as5600_diag_t *ed = &g_as5600_diag[i];
        const uint8_t stype = g_drv[i].foc.cfg.sensor_type;
        int pos = snprintf(buf, sizeof(buf),
            "M%u st=%s flt=%s mode=%s sens=%s brg=%u z=%lu/%lu pk=%lumA id=%ld iq=%ld(ref=%ld) "
            "vd=%ld vq=%ld rpm=%ld.%ld(ref=%ld.%ld) pos=%ld.%02lddeg(ref=%ld.%02ld) "
            "enc=%lu(ok=%u,cal=%u,dir=%ld,z0=%ld,err=%ld.%02ld) "
            "i2c(p=%u,st=0x%02X,agc=%u,mag=%u,ok=%lu,fail=%lu) cyc=%lu vbus_mm=%lu/%lu(trip=%lu)",
            i + 1U, foc_state_name(a.state), foc_fault_name(a.fault), foc_mode_name(a.mode),
            sensor_type_name(stype),
            (unsigned)a.bridge_on, (unsigned long)a.zero_u, (unsigned long)a.zero_v,
            (unsigned long)a.peak_ma, (long)a.id_ma, (long)a.iq_ma, (long)a.iq_ref_ma,
            (long)a.vd_mv, (long)a.vq_mv,
            (long)(a.rpm_c10 / 10), (long)labs((long)(a.rpm_c10 % 10)),
            (long)(a.rpm_ref_c10 / 10), (long)labs((long)(a.rpm_ref_c10 % 10)),
            (long)(a.pos_cdeg / 100), (long)labs((long)(a.pos_cdeg % 100)),
            (long)(a.pos_ref_cdeg / 100), (long)labs((long)(a.pos_ref_cdeg % 100)),
            (unsigned long)a.enc_raw, (unsigned)a.enc_valid, (unsigned)a.enc_cal,
            (long)a.enc_dir, (long)a.enc_zero_mrad,
            (long)(a.cal_err_cdeg / 100), (long)labs((long)(a.cal_err_cdeg % 100)),
            (unsigned)ed->present, (unsigned)ed->status, (unsigned)ed->agc,
            (unsigned)ed->magnitude, (unsigned long)ed->ok, (unsigned long)ed->fail,
            (unsigned long)a.max_cycles,
            (unsigned long)g_board.vbus_min_mv[i], (unsigned long)g_board.vbus_max_mv[i],
            (unsigned long)g_board.trip_bus_mv[i]);
        const foc_fb_ops_t *fb = foc_fb_get(stype);
        if ((fb != NULL) && (fb->format_status != NULL) && (pos > 0) && ((size_t)pos < sizeof(buf) - 16U)) {
            const int added = fb->format_status((uint8_t)i, &a, buf + pos, sizeof(buf) - (size_t)pos - 3U);
            if (added > 0) {
                pos += ((size_t)added < (sizeof(buf) - (size_t)pos - 3U))
                       ? added : (int)(sizeof(buf) - (size_t)pos - 4U);
            }
        }
        if ((pos > 0) && ((size_t)pos < sizeof(buf) - 3U)) {
            buf[pos++] = '\r';
            buf[pos++] = '\n';
            buf[pos]   = '\0';
        }
        (void)bsp_uart_puts(buf);
    }
}

void app_cli_reply_params(unsigned i)
{
    const foc_config_t  *c = &g_drv[i].foc.cfg;
    const foc_command_t *m = &g_drv[i].foc.cmd;
    char buf[768];
    int pos = snprintf(buf, sizeof(buf),
        "PARAMS M%u mode=%s sensor=%s pp=%u rs=%.3f ls_mh=%.3f flux_mwb=%.3f "
        "curmode=%s curbw=%.1f curkp=%.4f curki=%.1f spdkp=%.5f spdki=%.4f "
        "poskp=%.2f poskd=%.4f posmax=%.1f accel=%.0f pllbw=%.1f lpf=%.1f lag=%.0f "
        "ilim=%.2f vlim=%.1f ocp=%lu calA=%.2f maxrpm=%u ff=%u openvq=%.2f openrpm=%.1f "
        "smo_g=%.1f smo_i=%.2f smo_rpm=%.0f smo_pll=%.0f "
        "flux_g=%.2f flux_i=%.2f flux_rpm=%.0f flux_pll=%.0f flux_slow=%.2f "
        "ss_g=%.2f ss_i=%.2f ss_rpm=%.0f ss_adv=%.1f ss_mod=%u ss_ramp=%u ss_pll=%.0f ss_spd=%.2f abz_cpr=%lu",
        i + 1U, foc_mode_name((uint32_t)m->mode), sensor_type_name(c->sensor_type),
        (unsigned)c->pole_pairs, (double)c->rs_ohm, (double)(c->ls_h * 1000.0f),
        (double)(c->flux_wb * 1000.0f),
        (c->cur_loop_mode == (uint8_t)CUR_LOOP_EXPLICIT) ? "PI" : "IMC",
        (double)c->cur_bw_hz, (double)c->cur_kp, (double)c->cur_ki,
        (double)c->spd_kp, (double)c->spd_ki,
        (double)c->pos_kp, (double)c->pos_kd, (double)c->pos_max_rpm,
        (double)c->accel_rpm_s, (double)c->pll_bw_hz, (double)c->spd_lpf_hz,
        (double)c->enc_lag_us, (double)c->iq_limit_a, (double)c->vlim_v,
        (unsigned long)c->ocp_ma, (double)c->cal_current_a, (unsigned)c->max_rpm, (unsigned)c->ff_enable,
        (double)m->open_vq_v, (double)m->open_rpm,
        (double)c->smo_gain_v, (double)c->smo_i_start_a,
        (double)c->smo_handoff_rpm, (double)c->smo_pll_bw_hz,
        (double)c->flux_gain, (double)c->flux_i_start_a,
        (double)c->flux_handoff_rpm, (double)c->flux_pll_bw_hz, (double)c->flux_gain_slow,
        (double)c->ss_gain, (double)c->ss_i_start_a, (double)c->ss_handoff_rpm,
        (double)c->ss_adv_deg, (unsigned)c->ss_mod_mode, (unsigned)c->ss_ramp_ms,
        (double)c->ss_pll_bw_hz, (double)c->ss_spd_scale,
        (unsigned long)c->abz_cpr);
    if ((c->sensor_type >= (uint8_t)SENSOR_USER_BASE) && (pos > 0) && ((size_t)pos < sizeof(buf) - 96U)) {
        pos += snprintf(buf + pos, sizeof(buf) - (size_t)pos,
            " fbp=%.4g,%.4g,%.4g,%.4g,%.4g,%.4g,%.4g,%.4g",
            (double)c->fb_param[0], (double)c->fb_param[1],
            (double)c->fb_param[2], (double)c->fb_param[3],
            (double)c->fb_param[4], (double)c->fb_param[5],
            (double)c->fb_param[6], (double)c->fb_param[7]);
    }
    if ((pos > 0) && ((size_t)pos < sizeof(buf) - 3U)) {
        buf[pos++] = '\r';
        buf[pos++] = '\n';
        buf[pos]   = '\0';
    }
    (void)bsp_uart_puts(buf);
}

void app_cli_reply_can_show(void)
{
    can_proto_cfg_t cfg;
    can_proto_stats_t st;
    proto_can_get_cfg(&cfg);
    proto_can_get_stats(&st);
    char buf[320];
    (void)snprintf(buf, sizeof(buf),
        "CAN baud=%lu ready=%u auth=%u lb=%u bo=%u stb=%u upload_ms=%u pos=%s tout_ms=%lu "
        "M1(rx=0x%03X,tx=0x%03X,cmds=%lu) M2(rx=0x%03X,tx=0x%03X,cmds=%lu) "
        "rx=%lu tx=%lu ovf=%lu drop=%lu rej=%lu tout=%lu tec=%u rec=%u err=%u\r\n",
        (unsigned long)cfg.baud_kbps, (unsigned)st.hw.ready, (unsigned)cfg.motion_enabled,
        (unsigned)st.hw.loopback, (unsigned)st.hw.bus_off, (unsigned)st.hw.stb_level,
        (unsigned)cfg.upload_period_ms, cfg.pos_multi ? "MULTI" : "SINGLE",
        (unsigned long)cfg.timeout_ms,
        (unsigned)cfg.axis[0].rx_id, (unsigned)cfg.axis[0].master_id, (unsigned long)st.axis_cmds[0],
        (unsigned)cfg.axis[1].rx_id, (unsigned)cfg.axis[1].master_id, (unsigned long)st.axis_cmds[1],
        (unsigned long)st.hw.rx_frames, (unsigned long)st.hw.tx_frames,
        (unsigned long)st.hw.rx_ovf, (unsigned long)st.hw.tx_drop,
        (unsigned long)st.rejected, (unsigned long)st.timeouts,
        (unsigned)st.hw.tec, (unsigned)st.hw.rec, (unsigned)st.hw.err_type);
    (void)bsp_uart_puts(buf);
    (void)snprintf(buf, sizeof(buf),
        "CANRANGE P=%.2f V=%.2f KP=%.3f KD=%.4f T=%.4f\r\n",
        (double)cfg.range.p_max, (double)cfg.range.v_max,
        (double)cfg.range.kp_max, (double)cfg.range.kd_max, (double)cfg.range.t_max);
    (void)bsp_uart_puts(buf);
}

void app_cli_reply_comp(unsigned i)
{
    const foc_config_t *c  = &g_drv[i].foc.cfg;
    const foc_cog_t    *cg = &g_drv[i].foc.cog;
    char buf[320];
    (void)snprintf(buf, sizeof(buf),
        "COMP M%u cog_valid=%u cog_pass=%u cog_gain=%.2f cog_rms=%.2f cog_pk=%.2f cog_fric=%.2f "
        "fric_en=%u ic_ma=%.2f bv_ua=%.2f vtrans=%.1f fric_rms=%.2f fric_bias=%.2f "
        "dt_en=%u dt_ns=%.1f dt_blend=%.1f dt_rs=%.3f\r\n",
        i + 1U,
        (unsigned)cg->valid, (unsigned)cg->ilc_passes, (double)c->cog_gain,
        (double)cg->rms_ma, (double)cg->peak_ma, (double)cg->fric_ma,
        (unsigned)c->fric_en, (double)(c->fric_ic_a * 1000.0f),
        (double)(c->fric_bv_a_per_rpm * 1.0e6f), (double)c->fric_vtrans_rpm,
        (double)(c->fric_rms_a * 1000.0f), (double)(c->fric_bias_a * 1000.0f),
        (unsigned)c->dt_en, (double)c->dt_comp_ns,
        (double)(c->dt_blend_a * 1000.0f), (double)c->dt_rs_meas_ohm);
    (void)bsp_uart_puts(buf);
}

void app_cli_reply_encdiag(void)
{
    char reply[192];
    for (unsigned i = 0U; i < 2U; ++i) {
        (void)enc_as5600_read_diag(i);
        const volatile as5600_diag_t *ed = &g_as5600_diag[i];
        (void)snprintf(reply, sizeof(reply),
            "ENCDIAG M%u present=%u conf=0x%04X status=0x%02X agc=%u mag=%u ok=%lu fail=%lu rst=%lu clr=%lu\r\n",
            i + 1U, (unsigned)ed->present, (unsigned)ed->conf, (unsigned)ed->status,
            (unsigned)ed->agc, (unsigned)ed->magnitude,
            (unsigned long)ed->ok, (unsigned long)ed->fail,
            (unsigned long)ed->restarts, (unsigned long)ed->bus_clears);
        (void)bsp_uart_puts(reply);
    }
}

void app_cli_reply_fbsources(void)
{
    char line[256];
    uint8_t count = 0U;
    for (uint8_t id = 0U; id < FOC_FB_MAX_SOURCES; ++id) {
        const foc_fb_ops_t *fb = foc_fb_get(id);
        if (fb == NULL) { continue; }
        ++count;
        const bool hw_ok = (fb->is_hw_supported == NULL) ? true : fb->is_hw_supported();
        int pos = snprintf(line, sizeof(line),
            "FBSOURCE id=%u name=%s kind=%s cap=0x%02lX hw_ok=%u",
            (unsigned)id, fb->name,
            (fb->kind == FOC_FB_KIND_SENSORLESS) ? "SENSORLESS" : "ENC",
            (unsigned long)fb->caps, hw_ok ? 1U : 0U);
        bool has_alias = false;
        for (unsigned a = 0U; a < 3U; ++a) {
            if ((fb->aliases[a] != NULL) && (fb->aliases[a][0] != '\0')) {
                pos += snprintf(line + pos, sizeof(line) - (size_t)pos,
                    "%s%s", has_alias ? "," : " aliases=", fb->aliases[a]);
                has_alias = true;
            }
        }
        bool has_param = false;
        for (unsigned k = 0U; k < FOC_FB_USER_PARAM_COUNT; ++k) {
            if ((fb->param_names[k] != NULL) && (fb->param_names[k][0] != '\0') &&
                ((size_t)pos < sizeof(line) - 24U)) {
                pos += snprintf(line + pos, sizeof(line) - (size_t)pos,
                    "%s%s", has_param ? "," : " params=", fb->param_names[k]);
                has_param = true;
            }
        }
        if ((pos > 0) && ((size_t)pos < sizeof(line) - 3U)) {
            line[pos++] = '\r';
            line[pos++] = '\n';
            line[pos]   = '\0';
        }
        (void)bsp_uart_puts(line);
    }
    (void)snprintf(line, sizeof(line), "OK FBSOURCES count=%u m1=%s m2=%s\r\n",
                   (unsigned)count,
                   sensor_type_name(g_drv[0].foc.cfg.sensor_type),
                   sensor_type_name(g_drv[1].foc.cfg.sensor_type));
    (void)bsp_uart_puts(line);
}

void app_cli_reply_fbparams(unsigned i)
{
    const foc_config_t *c  = &g_drv[i].foc.cfg;
    const foc_fb_ops_t *fb = foc_fb_get(c->sensor_type);
    char line[320];
    int pos = snprintf(line, sizeof(line), "FBPARAM M%u id=%u sensor=%s",
                       i + 1U, (unsigned)c->sensor_type, sensor_type_name(c->sensor_type));
    for (unsigned k = 0U; k < FOC_FB_USER_PARAM_COUNT; ++k) {
        const char *pname = ((fb != NULL) && (fb->param_names[k] != NULL) && (fb->param_names[k][0] != '\0'))
                            ? fb->param_names[k] : NULL;
        if ((size_t)pos >= sizeof(line) - 32U) { break; }
        if (pname != NULL) {
            pos += snprintf(line + pos, sizeof(line) - (size_t)pos,
                            " %u:%s=%.4g", k, pname, (double)c->fb_param[k]);
        } else {
            pos += snprintf(line + pos, sizeof(line) - (size_t)pos,
                            " p%u=%.4g", k, (double)c->fb_param[k]);
        }
    }
    if ((pos > 0) && ((size_t)pos < sizeof(line) - 3U)) {
        line[pos++] = '\r';
        line[pos++] = '\n';
        line[pos]   = '\0';
    }
    (void)bsp_uart_puts(line);
}

void app_cli_reply_help(void)
{
    (void)bsp_uart_puts(
        "CMFOC_Prog1.0 Commands (v1.0, 1500000 baud):\r\n"
        "  PING | VERSION | BOARD | STATUS | PARAMS [m] | COMP [m] | ENCDIAG | FBSOURCES | HELP\r\n"
        "  TELEM <OFF|BIN|CSV> [hz] | KEEP [ms|OFF]\r\n"
        "  MODE <m> <OFF|OPEN|TORQUE|SPEED|POS|MIT> | START <m> | STOP [m] | CLEAR [m] | ZERO [m]\r\n"
        "  OPEN <m> <vq_V> <rpm> [vd_V] | IQ <m> <A> | RPM <m> <rpm> | POS <m> <deg> | MIT <m> <p> <v> <kp> <kd> <t>\r\n"
        "  MOTOR <m> <pp> <Rs> <Ls_mH> <flux_mWb> | SENSOR <m> <NAME|ALIAS|ID> | SENSOR LIST\r\n"
        "  FBPARAM <m> <SHOW|RESET|SET v0..v7|<idx|name> <val>>\r\n"
        "  SMO <m> <gain_V> <i_start_A> <handoff_rpm> [pll_hz] | FLUX <m> <gain> <i_start_A> <handoff_rpm> [pll_hz] [gain_slow] | ABZ <m> <cpr>\r\n"
        "  SIXSTEP <m> <gain> <i_start_A> <handoff_rpm> [adv_deg] [mod] [ramp_ms] [pll_hz] [spd_scale]\r\n"
        "  TUNE <m> <CUR bw|CURPI kp ki|SPD kp ki [acc]|POS kp kd [vmax]|OBS pll lpf [lag]|FF 0|1>\r\n"
        "  LIMIT <m> <iq_A> [vlim_V] [ocp_mA] [cal_A] [max_rpm] | MAXRPM <m> <0|rpm> | HPMODE [0|1] | DEFAULTS [m] | CAL <m> | SAVE | LOAD | ERASE\r\n"
        "  COGCAL <1|2> | COGCLEAR [m] | COGGAIN <m> <g> | COGDUMP <1|2>\r\n"
        "  FRICCAL <1|2> | FRIC <m> <ON|OFF> | FRICSET <m> <ic_mA> <bv_uA> [vt] | FRICDATA <1|2>\r\n"
        "  DTCAL <1|2> | DT <m> <ON|OFF> | DTSET <m> <ns> [blend_mA]\r\n"
        "  MOTORID <1|2> [I_test_A] [FULL|STATIC] | MOTORID SHOW <1|2> | MOTORID APPLY <1|2> [mask]\r\n"
        "  STEP <1|2> <CUR|CURQ> <A> [n] | STEP <1|2> SPD <base> <targ> [n] | STEP DUMP\r\n"
        "  AUDIO <START|STOP|DRIVE|VOL|TONE|DEMO|STATUS> (motor singing: Q-loud/D-quiet synth & PCM)\r\n"
        "  CAN <SHOW|MODE|BAUD|ID|UPLOAD|POS|PRESET|TIMEOUT|FEEDBACK|LOOPBACK>\r\n");
}
