#include "app_cli_cfg.h"

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "app_cli.h"
#include "app_cli_reply.h"
#include "app_runtime.h"
#include "app_supervisor.h"
#include "bsp_board.h"
#include "bsp_pwm_adc.h"
#include "bsp_uart.h"
#include "flash_store.h"
#include "foc_feedback.h"
#include "foc_flux_obs.h"
#include "foc_sixstep.h"
#include "foc_smo.h"
#include "proto_can.h"
#include "sensor_iface.h"

static void handle_can_cli(const char *arg)
{
    char reply[160];
    arg = app_cli_skip_ws(arg);
    if ((arg[0] == '\0') || (strcmp(arg, "SHOW") == 0)) {
        app_cli_reply_can_show();
    } else if (strcmp(arg, "LOOPBACK") == 0) {
        if (app_any_bridge_active()) { (void)bsp_uart_puts("ERR STOP_FIRST\r\n"); return; }
        uint32_t ok = 0U; float err = 0.0f;
        const bool pass = proto_can_loopback_selftest(&ok, &err);
        (void)snprintf(reply, sizeof(reply), "%s CAN_LOOPBACK rx=%lu/2 err=%.6f\r\n",
                       pass ? "OK" : "ERR", (unsigned long)ok, (double)err);
        (void)bsp_uart_puts(reply);
    } else if (strncmp(arg, "MODE ", 5U) == 0) {
        const char *m = app_cli_skip_ws(arg + 5);
        if (strcmp(m, "ENABLE") == 0) {
            if (app_any_bridge_active()) { (void)bsp_uart_puts("ERR STOP_FIRST\r\n"); return; }
            proto_can_set_authority(true);
            (void)bsp_uart_puts("OK CAN AUTH=ENABLE\r\n");
        } else if (strcmp(m, "DISABLE") == 0) {
            g_drv[0].pending = PENDING_STOP;
            g_drv[1].pending = PENDING_STOP;
            proto_can_set_authority(false);
            (void)bsp_uart_puts("OK CAN AUTH=DISABLE\r\n");
        } else {
            (void)bsp_uart_puts("ERR CAN MODE <ENABLE|DISABLE>\r\n");
        }
    } else if (strncmp(arg, "BAUD ", 5U) == 0) {
        if (app_any_bridge_active()) { (void)bsp_uart_puts("ERR STOP_FIRST\r\n"); return; }
        const uint32_t b = (uint32_t)strtoul(arg + 5, NULL, 10);
        if (!proto_can_reconfig_baud(b, false)) {
            (void)bsp_uart_puts("ERR CAN BAUD <125|250|500|1000>\r\n");
            return;
        }
        (void)snprintf(reply, sizeof(reply), "OK CAN BAUD=%lu\r\n", (unsigned long)b);
        (void)bsp_uart_puts(reply);
    } else if (strncmp(arg, "ID ", 3U) == 0) {
        if (app_any_bridge_active()) { (void)bsp_uart_puts("ERR STOP_FIRST\r\n"); return; }
        const char *p = arg + 3;
        char *ep = NULL;
        const unsigned ax = (unsigned)strtoul(p, &ep, 10);
        const uint32_t rx = (ep != NULL) ? (uint32_t)strtoul(ep, &ep, 0) : 0U;
        const uint32_t tx = (ep != NULL) ? (uint32_t)strtoul(ep, NULL, 0) : 0U;
        if ((ax < 1U) || (ax > 2U) || (rx > 0x7FFU) || (tx > 0x7FFU) || (rx == tx)) {
            (void)bsp_uart_puts("ERR CAN ID <1|2> <rx_id> <master_id>\r\n");
            return;
        }
        proto_can_set_ids(ax - 1U, (uint16_t)rx, (uint16_t)tx);
        (void)snprintf(reply, sizeof(reply), "OK CAN ID M%u rx=0x%03X master=0x%03X\r\n",
                       ax, (unsigned)rx, (unsigned)tx);
        (void)bsp_uart_puts(reply);
    } else if (strncmp(arg, "UPLOAD ", 7U) == 0) {
        const uint32_t ms = (uint32_t)strtoul(arg + 7, NULL, 10);
        if (ms > 5000U) { (void)bsp_uart_puts("ERR CAN UPLOAD <0|5..5000>\r\n"); return; }
        proto_can_set_upload((uint16_t)ms);
        (void)snprintf(reply, sizeof(reply), "OK CAN UPLOAD=%lums\r\n", (unsigned long)ms);
        (void)bsp_uart_puts(reply);
    } else if (strncmp(arg, "POS ", 4U) == 0) {
        const char *m = app_cli_skip_ws(arg + 4);
        if (strcmp(m, "SINGLE") == 0)      { proto_can_set_pos_multi(false); (void)bsp_uart_puts("OK CAN POS=SINGLE\r\n"); }
        else if (strcmp(m, "MULTI") == 0)  { proto_can_set_pos_multi(true);  (void)bsp_uart_puts("OK CAN POS=MULTI\r\n"); }
        else                               { (void)bsp_uart_puts("ERR CAN POS <SINGLE|MULTI>\r\n"); }
    } else if (strncmp(arg, "PRESET ", 7U) == 0) {
        const char *m = app_cli_skip_ws(arg + 7);
        if (strcmp(m, "2208") == 0)     { proto_can_set_preset(false); (void)bsp_uart_puts("OK CAN PRESET=2208\r\n"); }
        else if (strcmp(m, "STD") == 0) { proto_can_set_preset(true);  (void)bsp_uart_puts("OK CAN PRESET=STD\r\n"); }
        else                            { (void)bsp_uart_puts("ERR CAN PRESET <2208|STD>\r\n"); }
    } else if (strncmp(arg, "TIMEOUT ", 8U) == 0) {
        const uint32_t ms = (uint32_t)strtoul(arg + 8, NULL, 10);
        proto_can_set_timeout(ms);
        (void)snprintf(reply, sizeof(reply), "OK CAN TIMEOUT=%lums\r\n", (unsigned long)ms);
        (void)bsp_uart_puts(reply);
    } else if (strcmp(arg, "FEEDBACK") == 0) {
        (void)proto_can_send_feedback(0U);
        (void)proto_can_send_feedback(1U);
        (void)bsp_uart_puts("OK CAN FEEDBACK SENT\r\n");
    } else {
        (void)bsp_uart_puts("ERR CAN <SHOW|MODE|BAUD|ID|UPLOAD|POS|PRESET|TIMEOUT|FEEDBACK|LOOPBACK>\r\n");
    }
}

static void handle_tune_cli(const char *arg)
{
    char reply[160];
    const char *p = arg;
    const uint32_t mask = app_cli_parse_axis_mask(&p);
    p = app_cli_skip_ws(p);
    if (mask == 0U) { (void)bsp_uart_puts("ERR TUNE <1|2|ALL> <CUR|CURPI|SPD|POS|OBS> ...\r\n"); return; }

    if (strncmp(p, "CUR ", 4U) == 0) {
        const float bw = strtof(p + 4, NULL);
        if ((bw < 20.0f) || (bw > 1000.0f)) { (void)bsp_uart_puts("ERR CUR BW [20..1000]\r\n"); return; }
        __disable_irq();
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) {
                g_drv[i].foc.cfg.cur_loop_mode = (uint8_t)CUR_LOOP_IMC;
                g_drv[i].foc.cfg.cur_bw_hz     = bw;
                foc_config_sync_imc_gains(&g_drv[i].foc.cfg);
            }
        }
        __enable_irq();
        (void)snprintf(reply, sizeof(reply), "OK TUNE CUR IMC bw=%.1fHz\r\n", (double)bw);
        (void)bsp_uart_puts(reply);
    } else if (strncmp(p, "CURPI ", 6U) == 0) {
        char *ep = NULL;
        const float kp = strtof(p + 6, &ep);
        const float ki = (ep != NULL) ? strtof(ep, NULL) : -1.0f;
        if ((kp < 0.01f) || (kp > 100.0f) || (ki < 0.0f) || (ki > 50000.0f)) {
            (void)bsp_uart_puts("ERR TUNE <m> CURPI <kp> <ki>\r\n");
            return;
        }
        __disable_irq();
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) {
                g_drv[i].foc.cfg.cur_loop_mode = (uint8_t)CUR_LOOP_EXPLICIT;
                g_drv[i].foc.cfg.cur_kp        = kp;
                g_drv[i].foc.cfg.cur_ki        = ki;
            }
        }
        __enable_irq();
        (void)snprintf(reply, sizeof(reply), "OK TUNE CUR PI kp=%.4f ki=%.1f\r\n", (double)kp, (double)ki);
        (void)bsp_uart_puts(reply);
    } else if (strncmp(p, "SPD ", 4U) == 0) {
        char *ep = NULL;
        const float kp  = strtof(p + 4, &ep);
        const float ki  = (ep != NULL) ? strtof(ep, &ep) : -1.0f;
        const float acc = ((ep != NULL) && (*app_cli_skip_ws(ep) != '\0')) ? strtof(ep, NULL) : -1.0f;
        if ((kp < 0.0f) || (kp > 5.0f) || (ki < 0.0f) || (ki > 500.0f)) {
            (void)bsp_uart_puts("ERR TUNE <m> SPD <kp> <ki> [accel_rpm_s]\r\n");
            return;
        }
        __disable_irq();
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) {
                g_drv[i].foc.cfg.spd_kp = kp;
                g_drv[i].foc.cfg.spd_ki = ki;
                if ((acc >= 10.0f) && (acc <= 50000.0f)) { g_drv[i].foc.cfg.accel_rpm_s = acc; }
            }
        }
        __enable_irq();
        (void)snprintf(reply, sizeof(reply), "OK TUNE SPD kp=%.5f ki=%.4f\r\n", (double)kp, (double)ki);
        (void)bsp_uart_puts(reply);
    } else if (strncmp(p, "POS ", 4U) == 0) {
        char *ep = NULL;
        const float kp   = strtof(p + 4, &ep);
        const float kd   = (ep != NULL) ? strtof(ep, &ep) : 0.0f;
        const float vmax = ((ep != NULL) && (*app_cli_skip_ws(ep) != '\0')) ? strtof(ep, NULL) : -1.0f;
        if ((kp < 0.0f) || (kp > 500.0f) || (kd < 0.0f) || (kd > 50.0f)) {
            (void)bsp_uart_puts("ERR TUNE <m> POS <kp> <kd> [max_rpm]\r\n");
            return;
        }
        __disable_irq();
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) {
                g_drv[i].foc.cfg.pos_kp = kp;
                g_drv[i].foc.cfg.pos_kd = kd;
                if ((vmax >= 5.0f) && (vmax <= FOC_ABS_MAX_RPM)) { g_drv[i].foc.cfg.pos_max_rpm = vmax; }
            }
        }
        __enable_irq();
        (void)snprintf(reply, sizeof(reply), "OK TUNE POS kp=%.2f kd=%.4f\r\n", (double)kp, (double)kd);
        (void)bsp_uart_puts(reply);
    } else if (strncmp(p, "OBS ", 4U) == 0) {
        char *ep = NULL;
        const float pll = strtof(p + 4, &ep);
        const float lpf = (ep != NULL) ? strtof(ep, &ep) : 0.0f;
        const float lag = ((ep != NULL) && (*app_cli_skip_ws(ep) != '\0')) ? strtof(ep, NULL) : -1.0f;
        if ((pll < 5.0f) || (pll > 250.0f) || (lpf < 5.0f) || (lpf > 350.0f)) {
            (void)bsp_uart_puts("ERR TUNE <m> OBS <pll_bw> <spd_lpf> [lag_us]\r\n");
            return;
        }
        __disable_irq();
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) {
                g_drv[i].foc.cfg.pll_bw_hz  = pll;
                g_drv[i].foc.cfg.spd_lpf_hz = lpf;
                if ((lag >= 0.0f) && (lag <= 1500.0f)) { g_drv[i].foc.cfg.enc_lag_us = lag; }
            }
        }
        __enable_irq();
        (void)snprintf(reply, sizeof(reply), "OK TUNE OBS pll=%.1f lpf=%.1f\r\n", (double)pll, (double)lpf);
        (void)bsp_uart_puts(reply);
    } else if (strncmp(p, "FF ", 3U) == 0) {
        const uint32_t en = (uint32_t)strtoul(p + 3, NULL, 10);
        __disable_irq();
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) { g_drv[i].foc.cfg.ff_enable = (en != 0U) ? 1U : 0U; }
        }
        __enable_irq();
        (void)snprintf(reply, sizeof(reply), "OK TUNE FF=%u\r\n", (en != 0U) ? 1U : 0U);
        (void)bsp_uart_puts(reply);
    } else {
        (void)bsp_uart_puts("ERR TUNE <m> <CUR|CURPI|SPD|POS|OBS|FF>\r\n");
    }
}

static void sync_sensorless_models(uint32_t mask)
{
    for (unsigned i = 0U; i < 2U; ++i) {
        if (mask & (1U << i)) {
            foc_fb_sync_all_models((uint8_t)i, &g_drv[i].foc.cfg);
        }
    }
}

static int resolve_fb_param_index(uint8_t stype, const char *tok)
{
    if ((tok == NULL) || (tok[0] == '\0')) { return -1; }
    if ((tok[0] >= '0') && (tok[0] <= '9')) {
        char *ep = NULL;
        const unsigned long idx = strtoul(tok, &ep, 10);
        if ((ep != NULL) && (*ep == '\0') && (idx < FOC_FB_USER_PARAM_COUNT)) {
            return (int)idx;
        }
    }
    const foc_fb_ops_t *fb = foc_fb_get(stype);
    if (fb != NULL) {
        for (unsigned k = 0U; k < FOC_FB_USER_PARAM_COUNT; ++k) {
            if ((fb->param_names[k] != NULL) && (strcmp(fb->param_names[k], tok) == 0)) {
                return (int)k;
            }
        }
    }
    return -1;
}

static void handle_fbparam_cli(const char *arg)
{
    char reply[192];
    const char *p = app_cli_skip_ws(arg);
    if (*p == '\0') {
        app_cli_reply_fbparams(0U);
        app_cli_reply_fbparams(1U);
        return;
    }
    const uint32_t mask = app_cli_parse_axis_mask(&p);
    p = app_cli_skip_ws(p);
    if (mask == 0U) {
        (void)bsp_uart_puts("ERR FBPARAM <1|2|ALL> <SHOW|RESET|SET v0..v7|<idx|name> <val>>\r\n");
        return;
    }
    if ((*p == '\0') || (strcmp(p, "SHOW") == 0)) {
        if (mask & 1U) { app_cli_reply_fbparams(0U); }
        if (mask & 2U) { app_cli_reply_fbparams(1U); }
        return;
    }
    if (app_any_bridge_active()) {
        (void)bsp_uart_puts("ERR STOP_FIRST\r\n");
        return;
    }
    if (strcmp(p, "RESET") == 0) {
        __disable_irq();
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) {
                foc_fb_apply_default_params(g_drv[i].foc.cfg.sensor_type, g_drv[i].foc.cfg.fb_param);
            }
        }
        __enable_irq();
        sync_sensorless_models(mask);
        (void)snprintf(reply, sizeof(reply), "OK FBPARAM RESET mask=%lu\r\n", (unsigned long)mask);
        (void)bsp_uart_puts(reply);
        return;
    }
    if (strncmp(p, "SET ", 4U) == 0) {
        const char *q = app_cli_skip_ws(p + 4);
        float vals[FOC_FB_USER_PARAM_COUNT];
        unsigned cnt = 0U;
        while ((*q != '\0') && (cnt < FOC_FB_USER_PARAM_COUNT)) {
            char *ep = NULL;
            const float v = strtof(q, &ep);
            if ((ep == NULL) || (ep == q)) { break; }
            vals[cnt++] = v;
            q = app_cli_skip_ws(ep);
        }
        if (cnt == 0U) {
            (void)bsp_uart_puts("ERR FBPARAM <m> SET <v0> [v1..v7]\r\n");
            return;
        }
        for (unsigned i = 0U; i < 2U; ++i) {
            if (!(mask & (1U << i))) { continue; }
            float trial[FOC_FB_USER_PARAM_COUNT];
            memcpy(trial, g_drv[i].foc.cfg.fb_param, sizeof(trial));
            for (unsigned k = 0U; k < cnt; ++k) { trial[k] = vals[k]; }
            if (!foc_fb_validate_params(g_drv[i].foc.cfg.sensor_type, trial)) {
                (void)snprintf(reply, sizeof(reply), "ERR FBPARAM M%u OUT_OF_RANGE\r\n", i + 1U);
                (void)bsp_uart_puts(reply);
                return;
            }
            __disable_irq();
            memcpy(g_drv[i].foc.cfg.fb_param, trial, sizeof(trial));
            __enable_irq();
        }
        sync_sensorless_models(mask);
        (void)snprintf(reply, sizeof(reply), "OK FBPARAM SET count=%u mask=%lu\r\n", cnt, (unsigned long)mask);
        (void)bsp_uart_puts(reply);
        return;
    }

    /* Single parameter: FBPARAM <m> <idx|name> <value> */
    char key[24];
    unsigned klen = 0U;
    while ((*p != '\0') && (*p != ' ') && (*p != '\t') && (klen < sizeof(key) - 1U)) {
        key[klen++] = *p++;
    }
    key[klen] = '\0';
    p = app_cli_skip_ws(p);
    if ((klen == 0U) || (*p == '\0')) {
        (void)bsp_uart_puts("ERR FBPARAM <1|2|ALL> <idx|name> <val>\r\n");
        return;
    }
    char *ep = NULL;
    const float val = strtof(p, &ep);
    if ((ep == NULL) || (ep == p)) {
        (void)bsp_uart_puts("ERR FBPARAM INVALID_FLOAT\r\n");
        return;
    }
    for (unsigned i = 0U; i < 2U; ++i) {
        if (!(mask & (1U << i))) { continue; }
        const int idx = resolve_fb_param_index(g_drv[i].foc.cfg.sensor_type, key);
        if (idx < 0) {
            (void)snprintf(reply, sizeof(reply), "ERR FBPARAM M%u UNKNOWN_KEY=%s\r\n", i + 1U, key);
            (void)bsp_uart_puts(reply);
            return;
        }
        float trial[FOC_FB_USER_PARAM_COUNT];
        memcpy(trial, g_drv[i].foc.cfg.fb_param, sizeof(trial));
        trial[idx] = val;
        if (!foc_fb_validate_params(g_drv[i].foc.cfg.sensor_type, trial)) {
            (void)snprintf(reply, sizeof(reply), "ERR FBPARAM M%u OUT_OF_RANGE key=%s\r\n", i + 1U, key);
            (void)bsp_uart_puts(reply);
            return;
        }
        __disable_irq();
        memcpy(g_drv[i].foc.cfg.fb_param, trial, sizeof(trial));
        __enable_irq();
    }
    sync_sensorless_models(mask);
    (void)snprintf(reply, sizeof(reply), "OK FBPARAM %s=%.4g mask=%lu\r\n", key, (double)val, (unsigned long)mask);
    (void)bsp_uart_puts(reply);
}

bool app_cli_cfg_try_handle(const char *s)
{
    char reply[192];

    if (strncmp(s, "MOTOR ", 6U) == 0) {
        if (app_any_bridge_active()) { (void)bsp_uart_puts("ERR STOP_FIRST\r\n"); return true; }
        const char *p = s + 6;
        const uint32_t mask = app_cli_parse_axis_mask(&p);
        char *ep = NULL;
        const unsigned pp   = (unsigned)strtoul(p, &ep, 10);
        const float rs      = (ep != NULL) ? strtof(ep, &ep) : 0.0f;
        const float ls_mh   = (ep != NULL) ? strtof(ep, &ep) : 0.0f;
        const float fl_mwb  = (ep != NULL) ? strtof(ep, NULL) : 0.0f;
        if ((mask == 0U) || (pp < 1U) || (pp > 64U) || (rs < 0.02f) || (rs > 200.0f) ||
            (ls_mh < 0.005f) || (ls_mh > 500.0f) || (fl_mwb < 0.1f) || (fl_mwb > 500.0f)) {
            (void)bsp_uart_puts("ERR MOTOR <1|2|ALL> <pp> <Rs_ohm> <Ls_mH> <flux_mWb>\r\n");
            return true;
        }
        __disable_irq();
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) {
                foc_config_t *c = &g_drv[i].foc.cfg;
                c->pole_pairs = (uint8_t)pp;
                c->rs_ohm     = rs;
                c->ls_h       = ls_mh * 1e-3f;
                c->flux_wb    = fl_mwb * 1e-3f;
                if (c->cur_loop_mode == (uint8_t)CUR_LOOP_IMC) { foc_config_sync_imc_gains(c); }
            }
        }
        __enable_irq();
        sync_sensorless_models(mask);
        (void)snprintf(reply, sizeof(reply), "OK MOTOR pp=%u Rs=%.3f Ls=%.3fmH Flux=%.3fmWb\r\n",
                       pp, (double)rs, (double)ls_mh, (double)fl_mwb);
        (void)bsp_uart_puts(reply);
        return true;
    }

    if (strcmp(s, "FBSOURCES") == 0) {
        app_cli_reply_fbsources();
        return true;
    }

    if ((strcmp(s, "FBPARAM") == 0) || (strncmp(s, "FBPARAM ", 8U) == 0)) {
        handle_fbparam_cli((s[7] == '\0') ? "" : (s + 8));
        return true;
    }

    if (strncmp(s, "SENSOR ", 7U) == 0) {
        const char *p = app_cli_skip_ws(s + 7);
        if (strcmp(p, "LIST") == 0) {
            app_cli_reply_fbsources();
            return true;
        }
        if (app_any_bridge_active()) { (void)bsp_uart_puts("ERR STOP_FIRST\r\n"); return true; }
        const uint32_t mask = app_cli_parse_axis_mask(&p);
        p = app_cli_skip_ws(p);
        if (mask == 0U) { (void)bsp_uart_puts("ERR SENSOR <1|2|ALL> <NAME|ALIAS|ID> (or SENSOR LIST)\r\n"); return true; }
        uint8_t ntype = 0xFFU;
        const foc_fb_ops_t *fb = foc_fb_find_by_name(p, &ntype);
        if (fb == NULL) {
            (void)snprintf(reply, sizeof(reply), "ERR SENSOR UNKNOWN=%s (run FBSOURCES)\r\n", p);
            (void)bsp_uart_puts(reply);
            return true;
        }
        if (!sensor_type_supported_now(ntype)) {
            (void)snprintf(reply, sizeof(reply), "ERR SENSOR_%s_NOT_SUPPORTED_ON_HW\r\n", fb->name);
            (void)bsp_uart_puts(reply);
            return true;
        }
        __disable_irq();
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) {
                const uint8_t prev = g_drv[i].foc.cfg.sensor_type;
                g_drv[i].foc.cfg.sensor_type = ntype;
                if ((ntype >= (uint8_t)SENSOR_USER_BASE) && (prev != ntype)) {
                    foc_fb_apply_default_params(ntype, g_drv[i].foc.cfg.fb_param);
                }
            }
        }
        __enable_irq();
        sync_sensorless_models(mask);
        (void)snprintf(reply, sizeof(reply), "OK SENSOR=%s id=%u mask=%lu\r\n",
                       sensor_type_name(ntype), (unsigned)ntype, (unsigned long)mask);
        (void)bsp_uart_puts(reply);
        return true;
    }

    if (strncmp(s, "SIXSTEP ", 8U) == 0) {
        if (app_any_bridge_active()) { (void)bsp_uart_puts("ERR STOP_FIRST\r\n"); return true; }
        const char *p = s + 8;
        const uint32_t mask = app_cli_parse_axis_mask(&p);
        char *ep = NULL;
        const float gain     = strtof(p, &ep);
        const float istart_a = (ep != NULL) ? strtof(ep, &ep) : 0.0f;
        const float ho_rpm   = (ep != NULL) ? strtof(ep, &ep) : 0.0f;
        const float adv_deg  = ((ep != NULL) && (*app_cli_skip_ws(ep) != '\0')) ? strtof(ep, &ep) : FOC_DEF_SS_ADV_DEG;
        const uint32_t mod_m = ((ep != NULL) && (*app_cli_skip_ws(ep) != '\0')) ? (uint32_t)strtoul(ep, &ep, 10) : (uint32_t)FOC_DEF_SS_MOD_MODE;
        const uint32_t rmp_m = ((ep != NULL) && (*app_cli_skip_ws(ep) != '\0')) ? (uint32_t)strtoul(ep, &ep, 10) : (uint32_t)FOC_DEF_SS_RAMP_MS;
        const float pll_hz   = ((ep != NULL) && (*app_cli_skip_ws(ep) != '\0')) ? strtof(ep, &ep) : FOC_DEF_SS_PLL_BW_HZ;
        const float spd_sc   = ((ep != NULL) && (*app_cli_skip_ws(ep) != '\0')) ? strtof(ep, NULL) : FOC_DEF_SS_SPD_SCALE;
        if ((mask == 0U) || (gain < 0.10f) || (gain > 10.0f) ||
            (istart_a < 0.10f) || (istart_a > BSP_HARD_CAL_A) ||
            (ho_rpm < 60.0f) || (ho_rpm > 3000.0f) ||
            (adv_deg < 0.0f) || (adv_deg > 25.0f) ||
            (mod_m > 1U) || (rmp_m < 150U) || (rmp_m > 3000U) ||
            (pll_hz < 15.0f) || (pll_hz > 350.0f) ||
            (spd_sc < 0.05f) || (spd_sc > 2.00f)) {
            (void)bsp_uart_puts("ERR SIXSTEP <1|2|ALL> <gain[0.1..10]> <i_start_A[0.1..hard_cal]> <handoff_rpm[60..3000]> [adv_deg[0..25]] [mod[0|1]] [ramp_ms[150..3000]] [pll_hz[15..350]] [spd_scale[0.05..2]]\r\n");
            return true;
        }
        __disable_irq();
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) {
                foc_config_t *c   = &g_drv[i].foc.cfg;
                c->ss_gain        = gain;
                c->ss_i_start_a   = istart_a;
                c->ss_handoff_rpm = ho_rpm;
                c->ss_adv_deg     = adv_deg;
                c->ss_mod_mode    = (uint8_t)mod_m;
                c->ss_ramp_ms     = (uint16_t)rmp_m;
                c->ss_pll_bw_hz   = pll_hz;
                c->ss_spd_scale   = spd_sc;
            }
        }
        __enable_irq();
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) { foc_sixstep_sync_model(&g_drv[i].foc.sixstep, &g_drv[i].foc.cfg); }
        }
        (void)snprintf(reply, sizeof(reply),
                       "OK SIXSTEP gain=%.2f istart=%.2fA handoff=%.0fRPM adv=%.1fdeg mod=%lu ramp=%lums pll=%.0fHz spd=%.2f\r\n",
                       (double)gain, (double)istart_a, (double)ho_rpm, (double)adv_deg,
                       (unsigned long)mod_m, (unsigned long)rmp_m, (double)pll_hz, (double)spd_sc);
        (void)bsp_uart_puts(reply);
        return true;
    }

    if (strncmp(s, "FLUX ", 5U) == 0) {
        if (app_any_bridge_active()) { (void)bsp_uart_puts("ERR STOP_FIRST\r\n"); return true; }
        const char *p = s + 5;
        const uint32_t mask = app_cli_parse_axis_mask(&p);
        char *ep = NULL;
        const float gain     = strtof(p, &ep);
        const float istart_a = (ep != NULL) ? strtof(ep, &ep) : 0.0f;
        const float ho_rpm   = (ep != NULL) ? strtof(ep, &ep) : 0.0f;
        const float pll_hz   = ((ep != NULL) && (*app_cli_skip_ws(ep) != '\0')) ? strtof(ep, &ep) : FOC_DEF_FLUX_PLL_BW_HZ;
        const float g_slow   = ((ep != NULL) && (*app_cli_skip_ws(ep) != '\0')) ? strtof(ep, NULL) : FOC_DEF_FLUX_GAIN_SLOW;
        if ((mask == 0U) || (gain < 0.10f) || (gain > 10.0f) ||
            (istart_a < 0.10f) || (istart_a > BSP_HARD_CAL_A) ||
            (ho_rpm < 30.0f) || (ho_rpm > 1500.0f) ||
            (pll_hz < 10.0f) || (pll_hz > 300.0f) ||
            (g_slow < 0.05f) || (g_slow > 1.0f)) {
            (void)bsp_uart_puts("ERR FLUX <1|2|ALL> <gain[0.1..10]> <i_start_A[0.1..hard_cal]> <handoff_rpm[30..1500]> [pll_hz[10..300]] [gain_slow[0.05..1.0]]\r\n");
            return true;
        }
        __disable_irq();
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) {
                foc_config_t *c     = &g_drv[i].foc.cfg;
                c->flux_gain        = gain;
                c->flux_i_start_a   = istart_a;
                c->flux_handoff_rpm = ho_rpm;
                c->flux_pll_bw_hz   = pll_hz;
                c->flux_gain_slow   = g_slow;
            }
        }
        __enable_irq();
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) { foc_flux_obs_sync_model(&g_drv[i].foc.flux_obs, &g_drv[i].foc.cfg); }
        }
        (void)snprintf(reply, sizeof(reply), "OK FLUX gain=%.2f istart=%.2fA handoff=%.0fRPM pll=%.0fHz slow=%.2f\r\n",
                       (double)gain, (double)istart_a, (double)ho_rpm, (double)pll_hz, (double)g_slow);
        (void)bsp_uart_puts(reply);
        return true;
    }

    if (strncmp(s, "SMO ", 4U) == 0) {
        if (app_any_bridge_active()) { (void)bsp_uart_puts("ERR STOP_FIRST\r\n"); return true; }
        const char *p = s + 4;
        const uint32_t mask = app_cli_parse_axis_mask(&p);
        char *ep = NULL;
        const float gain_v   = strtof(p, &ep);
        const float istart_a = (ep != NULL) ? strtof(ep, &ep) : 0.0f;
        const float ho_rpm   = (ep != NULL) ? strtof(ep, &ep) : 0.0f;
        const float pll_hz   = ((ep != NULL) && (*app_cli_skip_ws(ep) != '\0')) ? strtof(ep, NULL) : FOC_DEF_SMO_PLL_BW_HZ;
        if ((mask == 0U) || (gain_v < 0.8f) || (gain_v > 24.0f) ||
            (istart_a < 0.10f) || (istart_a > BSP_HARD_CAL_A) ||
            (ho_rpm < 60.0f) || (ho_rpm > 1500.0f) ||
            (pll_hz < 10.0f) || (pll_hz > 200.0f)) {
            (void)bsp_uart_puts("ERR SMO <1|2|ALL> <gain_V[0.8..24]> <i_start_A[0.1..0.8]> <handoff_rpm[60..1500]> [pll_hz[10..200]]\r\n");
            return true;
        }
        __disable_irq();
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) {
                foc_config_t *c    = &g_drv[i].foc.cfg;
                c->smo_gain_v      = gain_v;
                c->smo_i_start_a   = istart_a;
                c->smo_handoff_rpm = ho_rpm;
                c->smo_pll_bw_hz   = pll_hz;
            }
        }
        __enable_irq();
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) { foc_smo_sync_model(&g_drv[i].foc.smo, &g_drv[i].foc.cfg); }
        }
        (void)snprintf(reply, sizeof(reply), "OK SMO gain=%.1fV istart=%.2fA handoff=%.0fRPM pll=%.0fHz\r\n",
                       (double)gain_v, (double)istart_a, (double)ho_rpm, (double)pll_hz);
        (void)bsp_uart_puts(reply);
        return true;
    }

    if (strncmp(s, "ABZ ", 4U) == 0) {
        if (app_any_bridge_active()) { (void)bsp_uart_puts("ERR STOP_FIRST\r\n"); return true; }
        const char *p = s + 4;
        const uint32_t mask = app_cli_parse_axis_mask(&p);
        const uint32_t cpr  = (uint32_t)strtoul(p, NULL, 10);
        if ((mask == 0U) || (cpr < 64U) || (cpr > 65536U)) {
            (void)bsp_uart_puts("ERR ABZ <1|2|ALL> <cpr[64..65536]>\r\n");
            return true;
        }
        __disable_irq();
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) {
                g_drv[i].foc.cfg.abz_cpr      = cpr;
                g_drv[i].foc.obs.seeded       = 0U;
                g_drv[i].foc.obs.glitch_count = 0U;
            }
        }
        __enable_irq();
        (void)snprintf(reply, sizeof(reply), "OK ABZ cpr=%lu mask=%lu\r\n", (unsigned long)cpr, (unsigned long)mask);
        (void)bsp_uart_puts(reply);
        return true;
    }

    if (strncmp(s, "MAXRPM ", 7U) == 0) {
        const char *p = s + 7;
        const uint32_t mask = app_cli_parse_axis_mask(&p);
        const uint32_t mr   = (uint32_t)strtoul(p, NULL, 10);
        if ((mask == 0U) || ((mr != 0U) && ((mr < 60U) || (mr > 60000U)))) {
            (void)bsp_uart_puts("ERR MAXRPM <1|2|ALL> <0(unlimited)|60..60000>\r\n");
            return true;
        }
        __disable_irq();
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) { g_drv[i].foc.cfg.max_rpm = (uint16_t)mr; }
        }
        __enable_irq();
        (void)snprintf(reply, sizeof(reply), "OK MAXRPM=%lu mask=%lu\r\n", (unsigned long)mr, (unsigned long)mask);
        (void)bsp_uart_puts(reply);
        return true;
    }

    if (strncmp(s, "LIMIT ", 6U) == 0) {
        const char *p = s + 6;
        const uint32_t mask = app_cli_parse_axis_mask(&p);
        char *ep = NULL;
        const float iq   = strtof(p, &ep);
        const float vl   = ((ep != NULL) && (*app_cli_skip_ws(ep) != '\0')) ? strtof(ep, &ep) : -1.0f;
        const uint32_t o = ((ep != NULL) && (*app_cli_skip_ws(ep) != '\0')) ? (uint32_t)strtoul(ep, &ep, 10) : 0U;
        const float cala = ((ep != NULL) && (*app_cli_skip_ws(ep) != '\0')) ? strtof(ep, &ep) : -1.0f;
        const bool has_mr = (ep != NULL) && (*app_cli_skip_ws(ep) != '\0');
        const uint32_t mr = has_mr ? (uint32_t)strtoul(ep, NULL, 10) : 0U;
        if ((mask == 0U) || (iq < 0.05f) || (iq > BSP_HARD_IQ_LIM_A) ||
            (has_mr && (mr != 0U) && ((mr < 60U) || (mr > 60000U)))) {
            (void)bsp_uart_puts("ERR LIMIT <1|2|ALL> <iq_A> [vlim_V] [ocp_mA] [cal_A] [max_rpm(0=unlimited)]\r\n");
            return true;
        }
        __disable_irq();
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) {
                g_drv[i].foc.cfg.iq_limit_a = iq;
                if ((vl >= 1.0f) && (vl <= BSP_HARD_VLIM_V)) { g_drv[i].foc.cfg.vlim_v = vl; }
                if ((o >= 300U) && (o <= BSP_HARD_OCP_MA))   { g_drv[i].foc.cfg.ocp_ma = o; }
                if ((cala >= 0.15f) && (cala <= BSP_HARD_CAL_A)) { g_drv[i].foc.cfg.cal_current_a = cala; }
                if (has_mr) { g_drv[i].foc.cfg.max_rpm = (uint16_t)mr; }
            }
        }
        __enable_irq();
        (void)snprintf(reply, sizeof(reply), "OK LIMIT iq=%.2fA maxrpm=%lu mask=%lu\r\n",
                       (double)iq, (unsigned long)(has_mr ? mr : g_drv[(mask == 2U) ? 1U : 0U].foc.cfg.max_rpm),
                       (unsigned long)mask);
        (void)bsp_uart_puts(reply);
        return true;
    }

    if (strncmp(s, "TUNE ", 5U) == 0) {
        handle_tune_cli(s + 5);
        return true;
    }

    if (strncmp(s, "DEFAULTS", 8U) == 0) {
        if (app_any_bridge_active()) { (void)bsp_uart_puts("ERR STOP_FIRST\r\n"); return true; }
        const char *p = s + 8;
        uint32_t mask = app_cli_parse_axis_mask(&p);
        if (mask == 0U) { mask = 3U; }
        __disable_irq();
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) { foc_config_set_defaults(&g_drv[i].foc.cfg); }
        }
        __enable_irq();
        if ((mask == 3U) && !app_any_bridge_active() &&
            ((BSP_PWM_REQ_HZ != BSP_PWM_DEFAULT_HZ) || (BSP_DEADTIME_NS != BSP_DEADTIME_DEFAULT_NS))) {
            (void)bsp_pwm_reconfigure(BSP_PWM_DEFAULT_HZ, BSP_DEADTIME_DEFAULT_NS);
            bsp_delay_ms(2U);
            app_sync_prev_samples();
        }
        sync_sensorless_models(mask);
        (void)snprintf(reply, sizeof(reply), "OK DEFAULTS mask=%lu\r\n", (unsigned long)mask);
        (void)bsp_uart_puts(reply);
        return true;
    }

    if ((strcmp(s, "HPMODE") == 0) || (strncmp(s, "HPMODE ", 7U) == 0)) {
        const char *p = (s[6] == '\0') ? "" : app_cli_skip_ws(s + 7);
        if ((*p == '\0') || (strcmp(p, "SHOW") == 0)) {
            app_cli_reply_hpmode("HPMODE");
            return true;
        }
        bool want_on = false;
        if ((strcmp(p, "1") == 0) || (strcmp(p, "ON") == 0)) {
            want_on = true;
        } else if ((strcmp(p, "0") == 0) || (strcmp(p, "OFF") == 0)) {
            want_on = false;
        } else {
            (void)bsp_uart_puts("ERR HPMODE <0|1|OFF|ON|SHOW>\r\n");
            return true;
        }
        if (app_any_bridge_active()) {
            (void)bsp_uart_puts("ERR STOP_BEFORE_HPMODE\r\n");
            return true;
        }
        bsp_board_set_hp_mode(want_on);
        app_supervisor_reset_power_timers();
        app_cli_reply_hpmode("OK HPMODE");
        return true;
    }

    if ((strcmp(s, "PWMCFG") == 0) || (strncmp(s, "PWMCFG ", 7U) == 0)) {
        const char *p = (s[6] == '\0') ? "" : app_cli_skip_ws(s + 7);
        if ((*p == '\0') || (strcmp(p, "SHOW") == 0)) {
            app_cli_reply_pwmcfg();
            return true;
        }
        if (app_any_bridge_active()) { (void)bsp_uart_puts("ERR STOP_BEFORE_PWMCFG\r\n"); return true; }
        char *ep = NULL;
        const uint32_t hz = (uint32_t)strtoul(p, &ep, 10);
        const char *p2 = (ep != NULL) ? app_cli_skip_ws(ep) : "";
        const uint32_t dt = (*p2 != '\0') ? (uint32_t)strtoul(p2, NULL, 10) : (uint32_t)BSP_DEADTIME_NS;
        if ((hz < BSP_PWM_MIN_HZ) || (hz > BSP_PWM_MAX_HZ) ||
            (dt < BSP_DEADTIME_MIN_NS) || (dt > BSP_DEADTIME_MAX_NS)) {
            (void)snprintf(reply, sizeof(reply),
                "ERR PWMCFG <hz:%u..%u> [deadtime_ns:%u..%u]\r\n",
                (unsigned)BSP_PWM_MIN_HZ, (unsigned)BSP_PWM_MAX_HZ,
                (unsigned)BSP_DEADTIME_MIN_NS, (unsigned)BSP_DEADTIME_MAX_NS);
            (void)bsp_uart_puts(reply);
            return true;
        }
        if (!bsp_pwm_reconfigure(hz, (uint16_t)dt)) {
            (void)bsp_uart_puts("ERR PWMCFG_RECONFIG_FAIL\r\n");
            return true;
        }
        bsp_delay_ms(2U);
        app_sync_prev_samples();
        sync_sensorless_models(3U);
        const uint32_t adc_khz = bsp_pwm_adc_clock_khz();
        (void)snprintf(reply, sizeof(reply),
            "OK PWMCFG pwm_hz=%lu act_hz=%lu dt_ns=%u dt_act_ns=%u top=%lu adc_mhz=%lu.%u\r\n",
            (unsigned long)BSP_PWM_REQ_HZ, (unsigned long)BSP_PWM_HZ,
            (unsigned)BSP_DEADTIME_NS, (unsigned)BSP_DEADTIME_ACT_NS,
            (unsigned long)BSP_PWM_TOP, (unsigned long)(adc_khz / 1000U), (unsigned)((adc_khz % 1000U) / 100U));
        (void)bsp_uart_puts(reply);
        return true;
    }

    if (strncmp(s, "DEADTIME ", 9U) == 0) {
        if (app_any_bridge_active()) { (void)bsp_uart_puts("ERR STOP_BEFORE_DEADTIME\r\n"); return true; }
        const uint32_t dt = (uint32_t)strtoul(app_cli_skip_ws(s + 9), NULL, 10);
        if ((dt < BSP_DEADTIME_MIN_NS) || (dt > BSP_DEADTIME_MAX_NS)) {
            (void)snprintf(reply, sizeof(reply), "ERR DEADTIME <%u..%u ns>\r\n",
                (unsigned)BSP_DEADTIME_MIN_NS, (unsigned)BSP_DEADTIME_MAX_NS);
            (void)bsp_uart_puts(reply);
            return true;
        }
        if (!bsp_pwm_reconfigure(BSP_PWM_REQ_HZ, (uint16_t)dt)) {
            (void)bsp_uart_puts("ERR DEADTIME_RECONFIG_FAIL\r\n");
            return true;
        }
        bsp_delay_ms(2U);
        app_sync_prev_samples();
        sync_sensorless_models(3U);
        const uint32_t adc_khz = bsp_pwm_adc_clock_khz();
        (void)snprintf(reply, sizeof(reply),
            "OK PWMCFG pwm_hz=%lu act_hz=%lu dt_ns=%u dt_act_ns=%u top=%lu adc_mhz=%lu.%u\r\n",
            (unsigned long)BSP_PWM_REQ_HZ, (unsigned long)BSP_PWM_HZ,
            (unsigned)BSP_DEADTIME_NS, (unsigned)BSP_DEADTIME_ACT_NS,
            (unsigned long)BSP_PWM_TOP, (unsigned long)(adc_khz / 1000U), (unsigned)((adc_khz % 1000U) / 100U));
        (void)bsp_uart_puts(reply);
        return true;
    }

    if (strcmp(s, "SAVE") == 0) {
        if (app_any_bridge_active()) { (void)bsp_uart_puts("ERR STOP_BEFORE_SAVE\r\n"); return true; }
        can_proto_cfg_t ccfg;
        proto_can_get_cfg(&ccfg);
        const flash_board_cfg_t bcfg = {
            .pwm_hz      = (uint16_t)BSP_PWM_REQ_HZ,
            .deadtime_ns = (uint16_t)BSP_DEADTIME_NS
        };
        uint32_t err = 0U;
        bsp_pwm_adc_suspend_for_nvm();
        const bool ok = flash_store_save(&g_drv[0].foc, &g_drv[1].foc, &ccfg, &bcfg, &err);
        bsp_pwm_adc_resume_after_nvm();
        bsp_delay_ms(2U);
        app_sync_prev_samples();
        if (ok) {
            g_flash_loaded = true;
            flash_store_info_t fi;
            flash_store_get_info(&fi);
            (void)snprintf(reply, sizeof(reply), "OK SAVED addr=0x%08lX saves=%lu\r\n",
                           (unsigned long)FLASH_STORE_CFG_ADDR, (unsigned long)fi.save_count);
            (void)bsp_uart_puts(reply);
        } else {
            (void)snprintf(reply, sizeof(reply), "ERR SAVE_FAIL code=0x%lX\r\n", (unsigned long)err);
            (void)bsp_uart_puts(reply);
        }
        return true;
    }

    if (strcmp(s, "LOAD") == 0) {
        if (app_any_bridge_active()) { (void)bsp_uart_puts("ERR STOP_BEFORE_LOAD\r\n"); return true; }
        can_proto_cfg_t ccfg;
        proto_can_get_cfg(&ccfg);
        flash_board_cfg_t bcfg = { (uint16_t)BSP_PWM_DEFAULT_HZ, (uint16_t)BSP_DEADTIME_DEFAULT_NS };
        /* Suspend ADC ISR during Bank 1 Flash read so FMC read wait-states never stall FOC */
        bsp_pwm_adc_suspend_for_nvm();
        const bool ok = flash_store_load(&g_drv[0].foc, &g_board.ax[0], &g_drv[1].foc, &g_board.ax[1], &ccfg, &bcfg);
        if (ok && ((bcfg.pwm_hz != BSP_PWM_REQ_HZ) || (bcfg.deadtime_ns != BSP_DEADTIME_NS))) {
            (void)bsp_pwm_reconfigure(bcfg.pwm_hz, bcfg.deadtime_ns);
        } else {
            bsp_pwm_adc_resume_after_nvm();
        }
        bsp_delay_ms(2U);
        app_sync_prev_samples();
        if (ok) {
            g_flash_loaded = true;
            sync_sensorless_models(3U);
            (void)bsp_uart_puts("OK LOADED FLASH\r\n");
        } else {
            (void)bsp_uart_puts("ERR FLASH_EMPTY_OR_INVALID\r\n");
        }
        return true;
    }

    if (strcmp(s, "ERASE") == 0) {
        if (app_any_bridge_active()) { (void)bsp_uart_puts("ERR STOP_BEFORE_ERASE\r\n"); return true; }
        uint32_t err = 0U;
        bsp_pwm_adc_suspend_for_nvm();
        const bool ok = flash_store_erase(&err);
        bsp_pwm_adc_resume_after_nvm();
        bsp_delay_ms(2U);
        app_sync_prev_samples();
        if (ok) {
            g_flash_loaded = false;
            (void)bsp_uart_puts("OK FLASH_ERASED\r\n");
        } else {
            (void)snprintf(reply, sizeof(reply), "ERR ERASE_FAIL code=0x%lX\r\n", (unsigned long)err);
            (void)bsp_uart_puts(reply);
        }
        return true;
    }

    if ((strcmp(s, "CAN") == 0) || (strncmp(s, "CAN ", 4U) == 0)) {
        handle_can_cli((s[3] == '\0') ? "" : (s + 4));
        return true;
    }

    return false;
}
