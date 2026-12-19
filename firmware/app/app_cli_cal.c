#include "app_cli_cal.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "app_cli.h"
#include "app_cli_reply.h"
#include "app_runtime.h"
#include "app_telem.h"
#include "bsp_board.h"
#include "bsp_uart.h"
#include "foc_comp.h"
#include "foc_motor_id.h"
#include "foc_stepcap.h"
#include "sensor_iface.h"

static void handle_step_cli(const char *arg)
{
    char reply[160];
    const char *p = app_cli_skip_ws(arg);
    if (strcmp(p, "DUMP") == 0) {
        if (!g_stepcap.valid || (g_stepcap.total_samples == 0U)) {
            (void)bsp_uart_puts("ERR STEP_EMPTY\r\n");
            return;
        }
        (void)snprintf(reply, sizeof(reply),
            "STEPINFO M%u kind=%s rate=%lu pre=%u n=%u base=%.3f step=%.3f\r\n",
            (unsigned)g_stepcap.axis_idx + 1U, foc_stepcap_kind_name(g_stepcap.kind),
            (unsigned long)g_stepcap.rate_hz, (unsigned)g_stepcap.pre_samples,
            (unsigned)g_stepcap.total_samples, (double)g_stepcap.base_val, (double)g_stepcap.step_val);
        (void)bsp_uart_puts(reply);
        app_telem_start_step_dump();
        return;
    }

    const uint32_t mask = app_cli_parse_axis_mask(&p);
    if ((mask != 1U) && (mask != 2U)) {
        (void)bsp_uart_puts("ERR STEP <1|2> <CUR|CURQ|SPD> ... | STEP DUMP\r\n");
        return;
    }
    const unsigned ax = (mask == 1U) ? 0U : 1U;
    if (g_board.ax[ax].state != AXIS_READY) {
        (void)snprintf(reply, sizeof(reply), "ERR M%u NOT_READY(%s)\r\n", ax + 1U, foc_state_name(g_board.ax[ax].state));
        (void)bsp_uart_puts(reply);
        return;
    }
    if (g_stepcap.active) { (void)bsp_uart_puts("ERR STEP_BUSY\r\n"); return; }

    p = app_cli_skip_ws(p);
    if ((strncmp(p, "CUR ", 4U) == 0) || (strncmp(p, "CURQ ", 5U) == 0)) {
        const bool is_q = (p[3] == 'Q');
        const char *ap = app_cli_skip_ws(p + (is_q ? 5U : 4U));
        char *ep = NULL;
        const float amp = strtof(ap, &ep);
        const uint32_t n = ((ep != NULL) && (*app_cli_skip_ws(ep) != '\0')) ? (uint32_t)strtoul(ep, NULL, 10) : 400U;
        const float lim = fminf(g_drv[ax].foc.cfg.iq_limit_a, 0.45f);
        if ((fabsf(amp) < 0.03f) || (fabsf(amp) > lim)) {
            (void)snprintf(reply, sizeof(reply), "ERR STEP CUR amp in [0.03..%.2fA]\r\n", (double)lim);
            (void)bsp_uart_puts(reply);
            return;
        }
        if (!foc_stepcap_arm((uint8_t)ax, is_q ? STEP_KIND_CUR_Q : STEP_KIND_CUR_D, 0.0f, amp, (uint16_t)n)) {
            (void)bsp_uart_puts("ERR STEP_ARM_FAIL\r\n");
            return;
        }
        g_drv[ax].pending = PENDING_STEPCAP;
        (void)snprintf(reply, sizeof(reply), "OK STEP M%u %s amp=%.3fA n=%u\r\n",
                       ax + 1U, is_q ? "CURQ" : "CUR_D", (double)amp, (unsigned)g_stepcap.total_samples);
        (void)bsp_uart_puts(reply);
    } else if (strncmp(p, "SPD ", 4U) == 0) {
        if (!app_cli_check_axis_ready_cal(ax, reply, sizeof(reply))) { return; }
        char *ep = NULL;
        const float base = strtof(p + 4, &ep);
        const float targ = (ep != NULL) ? strtof(ep, &ep) : 0.0f;
        const uint32_t n = ((ep != NULL) && (*app_cli_skip_ws(ep) != '\0')) ? (uint32_t)strtoul(ep, NULL, 10) : 500U;
        if ((fabsf(base) > 800.0f) || (fabsf(targ) > 800.0f) || (fabsf(targ - base) < 10.0f)) {
            (void)bsp_uart_puts("ERR STEP <m> SPD <base_rpm> <target_rpm> [n=500]\r\n");
            return;
        }
        if (!foc_stepcap_arm((uint8_t)ax, STEP_KIND_SPD, base, targ, (uint16_t)n)) {
            (void)bsp_uart_puts("ERR STEP_ARM_FAIL\r\n");
            return;
        }
        g_drv[ax].pending = PENDING_STEPCAP;
        (void)snprintf(reply, sizeof(reply), "OK STEP M%u SPD %.1f->%.1fRPM n=%u\r\n",
                       ax + 1U, (double)base, (double)targ, (unsigned)g_stepcap.total_samples);
        (void)bsp_uart_puts(reply);
    } else {
        (void)bsp_uart_puts("ERR STEP <1|2> <CUR amp [n]|CURQ amp [n]|SPD base targ [n]> | STEP DUMP\r\n");
    }
}

static void handle_motorid_cli(const char *arg)
{
    char reply[192];
    const char *p = app_cli_skip_ws(arg);
    if (strncmp(p, "SHOW ", 5U) == 0) {
        const char *q = p + 5;
        const uint32_t mask = app_cli_parse_axis_mask(&q);
        if ((mask != 1U) && (mask != 2U)) {
            (void)bsp_uart_puts("ERR MOTORID SHOW <1|2>\r\n");
            return;
        }
        const unsigned ax = (mask == 1U) ? 0U : 1U;
        if (!g_drv[ax].foc.motor_id.valid) {
            (void)bsp_uart_puts("ERR NO_MOTORID_RESULT\r\n");
            return;
        }
        char line[384];
        app_telem_format_motor_id_done(ax, line, sizeof(line));
        (void)bsp_uart_puts(line);
    } else if (strncmp(p, "APPLY ", 6U) == 0) {
        const char *q = p + 6;
        const uint32_t mask = app_cli_parse_axis_mask(&q);
        if ((mask != 1U) && (mask != 2U)) {
            (void)bsp_uart_puts("ERR MOTORID APPLY <1|2> [mask_hex_or_dec]\r\n");
            return;
        }
        const unsigned ax = (mask == 1U) ? 0U : 1U;
        if (g_board.ax[ax].state != AXIS_READY) {
            (void)bsp_uart_puts("ERR STOP_BEFORE_APPLY\r\n");
            return;
        }
        q = app_cli_skip_ws(q);
        const uint32_t apply_mask = (*q != '\0') ? (uint32_t)strtoul(q, NULL, 0) : FOC_MID_APPLY_ALL;
        __disable_irq();
        const bool ok_apply = foc_motor_id_apply(&g_drv[ax].foc, &g_board.ax[ax], apply_mask);
        __enable_irq();
        if (!ok_apply) {
            (void)bsp_uart_puts("ERR NO_MOTORID_RESULT\r\n");
            return;
        }
        (void)snprintf(reply, sizeof(reply), "OK MOTORID APPLIED M%u mask=0x%02lX\r\n",
                       ax + 1U, (unsigned long)(apply_mask & FOC_MID_APPLY_ALL));
        (void)bsp_uart_puts(reply);
    } else {
        const uint32_t mask = app_cli_parse_axis_mask(&p);
        if ((mask != 1U) && (mask != 2U)) {
            (void)bsp_uart_puts("ERR MOTORID <1|2> [I_test_A] [FULL|STATIC]\r\n");
            return;
        }
        const unsigned ax = (mask == 1U) ? 0U : 1U;
        if (g_board.ax[ax].state != AXIS_READY) {
            (void)snprintf(reply, sizeof(reply), "ERR NOT_READY M%u st=%s\r\n",
                           ax + 1U, foc_state_name(g_board.ax[ax].state));
            (void)bsp_uart_puts(reply);
            return;
        }
        if (!g_board.fault_pin || !app_bus_ready_ok(g_board.bus_mv)) {
            (void)bsp_uart_puts("ERR BUS_OR_FAULT_NOT_READY\r\n");
            return;
        }
        p = app_cli_skip_ws(p);
        float i_test = 0.50f;
        bool static_only = false;
        if ((*p != '\0') && (strncmp(p, "FULL", 4U) != 0) && (strncmp(p, "STATIC", 6U) != 0)) {
            char *ep = NULL;
            i_test = strtof(p, &ep);
            p = (ep != NULL) ? app_cli_skip_ws(ep) : "";
        }
        if (strncmp(p, "STATIC", 6U) == 0) { static_only = true; }
        if ((i_test < 0.20f) || (i_test > BSP_HARD_IQ_LIM_A)) {
            (void)bsp_uart_puts("ERR MOTORID I_test out of range [0.20..hard_iq]\r\n");
            return;
        }
        foc_motor_id_start(&g_drv[ax].foc, i_test, static_only);
        g_drv[ax].pending = PENDING_MOTORID;
        const char *sens_tag = sensor_type_name(g_drv[ax].foc.cfg.sensor_type);
        if (!static_only &&
            !sensor_type_is_sensorless(g_drv[ax].foc.cfg.sensor_type) &&
            !g_drv[ax].foc.obs.valid) {
            sens_tag = "NO_ENC";
        }
        (void)snprintf(reply, sizeof(reply),
                       "OK MOTORID STARTED M%u mode=%s itest=%.2fA sens=%s\r\n",
                       ax + 1U, static_only ? "STATIC" : "FULL",
                       (double)g_drv[ax].foc.motor_id.i_test_req,
                       sens_tag);
        (void)bsp_uart_puts(reply);
    }
}

bool app_cli_cal_try_handle(const char *s)
{
    char reply[192];

    if (strncmp(s, "COMP", 4U) == 0) {
        const char *p = s + 4;
        uint32_t mask = app_cli_parse_axis_mask(&p);
        if (mask == 0U) { mask = 3U; }
        if (mask & 1U) { app_cli_reply_comp(0U); }
        if (mask & 2U) { app_cli_reply_comp(1U); }
        return true;
    }

    if (strncmp(s, "COGCAL ", 7U) == 0) {
        const char *p = s + 7;
        const uint32_t mask = app_cli_parse_axis_mask(&p);
        if ((mask != 1U) && (mask != 2U)) {
            (void)bsp_uart_puts("ERR COGCAL <1|2> (single axis at a time)\r\n");
            return true;
        }
        const unsigned ax = (mask == 1U) ? 0U : 1U;
        if (!app_cli_check_axis_ready_cal(ax, reply, sizeof(reply))) { return true; }
        foc_cog_prepare(&g_drv[ax].foc);
        g_drv[ax].pending = PENDING_COGCAL;
        (void)snprintf(reply, sizeof(reply), "OK COGCAL M%u STARTED (pass=%u)\r\n",
                       ax + 1U, (unsigned)g_drv[ax].foc.cog.ilc_passes + 1U);
        (void)bsp_uart_puts(reply);
        return true;
    }

    if (strncmp(s, "COGCLEAR", 8U) == 0) {
        if (app_any_bridge_active()) { (void)bsp_uart_puts("ERR STOP_FIRST\r\n"); return true; }
        const char *p = s + 8;
        uint32_t mask = app_cli_parse_axis_mask(&p);
        if (mask == 0U) { mask = 3U; }
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) { foc_cog_clear(&g_drv[i].foc, &g_board.ax[i]); }
        }
        (void)snprintf(reply, sizeof(reply), "OK COGCLEAR mask=%lu\r\n", (unsigned long)mask);
        (void)bsp_uart_puts(reply);
        return true;
    }

    if (strncmp(s, "COGGAIN ", 8U) == 0) {
        const char *p = s + 8;
        const uint32_t mask = app_cli_parse_axis_mask(&p);
        const float g = strtof(p, NULL);
        if ((mask == 0U) || (g < 0.0f) || (g > 1.5f)) {
            (void)bsp_uart_puts("ERR COGGAIN <1|2|ALL> <0.0..1.5>\r\n");
            return true;
        }
        __disable_irq();
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) { g_drv[i].foc.cfg.cog_gain = g; }
        }
        __enable_irq();
        (void)snprintf(reply, sizeof(reply), "OK COGGAIN=%.2f mask=%lu\r\n", (double)g, (unsigned long)mask);
        (void)bsp_uart_puts(reply);
        return true;
    }

    if (strncmp(s, "COGDUMP ", 8U) == 0) {
        const char *p = s + 8;
        const uint32_t mask = app_cli_parse_axis_mask(&p);
        if ((mask != 1U) && (mask != 2U)) { (void)bsp_uart_puts("ERR COGDUMP <1|2>\r\n"); return true; }
        const unsigned ax = (mask == 1U) ? 0U : 1U;
        if (!g_drv[ax].foc.cog.valid) { (void)bsp_uart_puts("ERR COG_EMPTY\r\n"); return true; }
        app_telem_start_cog_dump((uint8_t)ax);
        return true;
    }

    if (strncmp(s, "FRICCAL ", 8U) == 0) {
        const char *p = s + 8;
        const uint32_t mask = app_cli_parse_axis_mask(&p);
        if ((mask != 1U) && (mask != 2U)) {
            (void)bsp_uart_puts("ERR FRICCAL <1|2> (single axis at a time)\r\n");
            return true;
        }
        const unsigned ax = (mask == 1U) ? 0U : 1U;
        if (!app_cli_check_axis_ready_cal(ax, reply, sizeof(reply))) { return true; }
        g_drv[ax].pending = PENDING_FRICCAL;
        (void)snprintf(reply, sizeof(reply), "OK FRICCAL M%u STARTED (10 pts)\r\n", ax + 1U);
        (void)bsp_uart_puts(reply);
        return true;
    }

    if (strncmp(s, "FRIC ", 5U) == 0) {
        const char *p = s + 5;
        const uint32_t mask = app_cli_parse_axis_mask(&p);
        p = app_cli_skip_ws(p);
        if ((mask == 0U) || ((strcmp(p, "ON") != 0) && (strcmp(p, "OFF") != 0))) {
            (void)bsp_uart_puts("ERR FRIC <1|2|ALL> <ON|OFF>\r\n");
            return true;
        }
        const uint8_t en = (strcmp(p, "ON") == 0) ? 1U : 0U;
        __disable_irq();
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) { g_drv[i].foc.cfg.fric_en = en; }
        }
        __enable_irq();
        (void)snprintf(reply, sizeof(reply), "OK FRIC=%s mask=%lu\r\n", en ? "ON" : "OFF", (unsigned long)mask);
        (void)bsp_uart_puts(reply);
        return true;
    }

    if (strncmp(s, "FRICSET ", 8U) == 0) {
        const char *p = s + 8;
        const uint32_t mask = app_cli_parse_axis_mask(&p);
        char *ep = NULL;
        const float ic_ma = strtof(p, &ep);
        const float bv_ua = (ep != NULL) ? strtof(ep, &ep) : 0.0f;
        const float vt    = ((ep != NULL) && (*app_cli_skip_ws(ep) != '\0')) ? strtof(ep, NULL) : FOC_DEF_FRIC_VTRANS_RPM;
        if ((mask == 0U) || (ic_ma < 0.0f) || (ic_ma > 250.0f) || (bv_ua < 0.0f) || (bv_ua > 5000.0f) ||
            (vt < 1.0f) || (vt > 50.0f)) {
            (void)bsp_uart_puts("ERR FRICSET <1|2|ALL> <ic_mA> <bv_uA_per_rpm> [vtrans_rpm]\r\n");
            return true;
        }
        __disable_irq();
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) {
                g_drv[i].foc.cfg.fric_ic_a         = ic_ma * 1.0e-3f;
                g_drv[i].foc.cfg.fric_bv_a_per_rpm = bv_ua * 1.0e-6f;
                g_drv[i].foc.cfg.fric_vtrans_rpm   = vt;
            }
        }
        __enable_irq();
        (void)snprintf(reply, sizeof(reply), "OK FRICSET ic=%.2fmA bv=%.2fuA/rpm vt=%.1f\r\n",
                       (double)ic_ma, (double)bv_ua, (double)vt);
        (void)bsp_uart_puts(reply);
        return true;
    }

    if (strncmp(s, "FRICDATA ", 9U) == 0) {
        const char *p = s + 9;
        const uint32_t mask = app_cli_parse_axis_mask(&p);
        if ((mask != 1U) && (mask != 2U)) { (void)bsp_uart_puts("ERR FRICDATA <1|2>\r\n"); return true; }
        const unsigned ax = (mask == 1U) ? 0U : 1U;
        const foc_fric_cal_t *fc = &g_drv[ax].foc.fric_cal;
        for (unsigned k = 0U; k < FOC_FRIC_PTS; ++k) {
            (void)snprintf(reply, sizeof(reply),
                "FRICPT M%u i=%u sp=%.1f piq=%.2f niq=%.2f prpm=%.1f nrpm=%.1f\r\n",
                ax + 1U, k, (double)foc_fric_speed_pt(k),
                (double)(fc->pos_iq[k] * 1000.0f), (double)(fc->neg_iq[k] * 1000.0f),
                (double)fc->pos_rpm[k], (double)fc->neg_rpm[k]);
            (void)bsp_uart_puts(reply);
        }
        return true;
    }

    if (strncmp(s, "DTCAL ", 6U) == 0) {
        const char *p = s + 6;
        const uint32_t mask = app_cli_parse_axis_mask(&p);
        if ((mask != 1U) && (mask != 2U)) {
            (void)bsp_uart_puts("ERR DTCAL <1|2> (single axis at a time)\r\n");
            return true;
        }
        const unsigned ax = (mask == 1U) ? 0U : 1U;
        if (g_board.ax[ax].state != AXIS_READY) {
            (void)snprintf(reply, sizeof(reply), "ERR M%u NOT_READY(%s)\r\n", ax + 1U, foc_state_name(g_board.ax[ax].state));
            (void)bsp_uart_puts(reply);
            return true;
        }
        g_drv[ax].pending = PENDING_DTCAL;
        (void)snprintf(reply, sizeof(reply), "OK DTCAL M%u STARTED (locked-rotor 6 pts)\r\n", ax + 1U);
        (void)bsp_uart_puts(reply);
        return true;
    }

    if (strncmp(s, "DT ", 3U) == 0) {
        const char *p = s + 3;
        const uint32_t mask = app_cli_parse_axis_mask(&p);
        p = app_cli_skip_ws(p);
        if ((mask == 0U) || ((strcmp(p, "ON") != 0) && (strcmp(p, "OFF") != 0))) {
            (void)bsp_uart_puts("ERR DT <1|2|ALL> <ON|OFF>\r\n");
            return true;
        }
        const uint8_t en = (strcmp(p, "ON") == 0) ? 1U : 0U;
        __disable_irq();
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) { g_drv[i].foc.cfg.dt_en = en; }
        }
        __enable_irq();
        (void)snprintf(reply, sizeof(reply), "OK DT=%s mask=%lu\r\n", en ? "ON" : "OFF", (unsigned long)mask);
        (void)bsp_uart_puts(reply);
        return true;
    }

    if (strncmp(s, "DTSET ", 6U) == 0) {
        const char *p = s + 6;
        const uint32_t mask = app_cli_parse_axis_mask(&p);
        char *ep = NULL;
        const float ns    = strtof(p, &ep);
        const float bl_ma = ((ep != NULL) && (*app_cli_skip_ws(ep) != '\0')) ? strtof(ep, NULL) : (FOC_DEF_DT_BLEND_A * 1000.0f);
        if ((mask == 0U) || (ns < 0.0f) || (ns > FOC_DT_MAX_NS) || (bl_ma < 5.0f) || (bl_ma > 300.0f)) {
            (void)bsp_uart_puts("ERR DTSET <1|2|ALL> <ns[0..1500]> [blend_mA[5..300]]\r\n");
            return true;
        }
        __disable_irq();
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) {
                g_drv[i].foc.cfg.dt_comp_ns = ns;
                g_drv[i].foc.cfg.dt_blend_a = bl_ma * 1.0e-3f;
            }
        }
        __enable_irq();
        (void)snprintf(reply, sizeof(reply), "OK DTSET ns=%.1f blend=%.1fmA\r\n", (double)ns, (double)bl_ma);
        (void)bsp_uart_puts(reply);
        return true;
    }

    if (strncmp(s, "STEP ", 5U) == 0) {
        handle_step_cli(s + 5);
        return true;
    }

    if (strncmp(s, "MOTORID ", 8U) == 0) {
        handle_motorid_cli(s + 8);
        return true;
    }

    return false;
}
