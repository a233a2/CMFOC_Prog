#include "app_cli.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "app_can_bridge.h"
#include "app_cli_audio.h"
#include "app_cli_cal.h"
#include "app_cli_cfg.h"
#include "app_cli_reply.h"
#include "app_runtime.h"
#include "app_telem.h"
#include "bsp_board.h"
#include "bsp_uart.h"
#include "cmfoc_version.h"
#include "foc_math.h"
#include "foc_observer.h"
#include "proto_can.h"
#include "proto_uart.h"
#include "sensor_iface.h"

static bool     g_keep_armed      = false;
static uint32_t g_last_keep_ms    = 0U;
static uint32_t g_keep_timeout_ms = 2000U;

static void str_toupper(char *s)
{
    for (; *s != '\0'; ++s) {
        if ((*s >= 'a') && (*s <= 'z')) { *s = (char)(*s - 'a' + 'A'); }
    }
}

const char *app_cli_skip_ws(const char *p)
{
    while ((*p == ' ') || (*p == '\t')) { ++p; }
    return p;
}

uint32_t app_cli_parse_axis_mask(const char **pp)
{
    const char *p = app_cli_skip_ws(*pp);
    if ((strncmp(p, "ALL", 3U) == 0) && ((p[3] == '\0') || (p[3] == ' '))) {
        *pp = p + 3;
        return 3U;
    }
    if ((p[0] == '1') && ((p[1] == '\0') || (p[1] == ' '))) { *pp = p + 1; return 1U; }
    if ((p[0] == '2') && ((p[1] == '\0') || (p[1] == ' '))) { *pp = p + 1; return 2U; }
    if (((p[0] == '0') || (p[0] == 'A')) && ((p[1] == '\0') || (p[1] == ' '))) { *pp = p + 1; return 3U; }
    return 0U;
}

bool app_cli_check_axis_ready_cal(unsigned i, char *reply, size_t rsz)
{
    if (g_board.ax[i].state != AXIS_READY) {
        (void)snprintf(reply, rsz, "ERR M%u NOT_READY(%s)\r\n", i + 1U, foc_state_name(g_board.ax[i].state));
        (void)bsp_uart_puts(reply);
        return false;
    }
    if (!g_drv[i].foc.obs.valid || !g_drv[i].foc.obs.calibrated) {
        (void)snprintf(reply, rsz, "ERR M%u NOT_CALIBRATED (run CAL %u)\r\n", i + 1U, i + 1U);
        (void)bsp_uart_puts(reply);
        return false;
    }
    return true;
}

static void handle_cli(char *cmd, uint32_t now_ms)
{
    str_toupper(cmd);
    const char *s = app_cli_skip_ws(cmd);
    if (*s == '\0') { return; }

    char reply[192];

    if (strcmp(s, "PING") == 0) {
        (void)snprintf(reply, sizeof(reply), "PONG %s proto=%s hw=%s\r\n",
                       CMFOC_RELEASE_TAG, CMFOC_PROTO_VER_STR, CMFOC_HW_REV_STR);
        (void)bsp_uart_puts(reply);
    } else if (strcmp(s, "VERSION") == 0) {
        app_cli_reply_version();
    } else if (strcmp(s, "BOARD") == 0) {
        app_cli_reply_board();
    } else if (strcmp(s, "STATUS") == 0) {
        app_cli_reply_status();
    } else if (strncmp(s, "PARAMS", 6U) == 0) {
        const char *p = s + 6;
        uint32_t mask = app_cli_parse_axis_mask(&p);
        if (mask == 0U) { mask = 3U; }
        if (mask & 1U) { app_cli_reply_params(0U); }
        if (mask & 2U) { app_cli_reply_params(1U); }
    } else if (strcmp(s, "ENCDIAG") == 0) {
        app_cli_reply_encdiag();
    } else if (strncmp(s, "TELEM ", 6U) == 0) {
        const char *p = app_cli_skip_ws(s + 6);
        if (strcmp(p, "OFF") == 0) {
            app_telem_set_mode(TELEM_OFF, 0U);
            (void)bsp_uart_puts("OK TELEM OFF\r\n");
        } else if ((strncmp(p, "BIN", 3U) == 0) || (strncmp(p, "CSV", 3U) == 0)) {
            const telem_mode_t m = (p[0] == 'B') ? TELEM_BIN : TELEM_CSV;
            const char *hp = app_cli_skip_ws(p + 3);
            uint32_t hz = (*hp != '\0') ? (uint32_t)strtoul(hp, NULL, 10) : 200U;
            if (hz < 5U)    { hz = 5U; }
            if (hz > 1000U) { hz = 1000U; }
            if ((m == TELEM_CSV) && (hz > 250U)) { hz = 250U; }
            app_telem_set_mode(m, hz);
            (void)snprintf(reply, sizeof(reply), "OK TELEM %s %luHz\r\n",
                           (m == TELEM_BIN) ? "BIN" : "CSV", (unsigned long)hz);
            (void)bsp_uart_puts(reply);
        } else {
            (void)bsp_uart_puts("ERR TELEM <OFF|BIN|CSV> [hz]\r\n");
        }
    } else if (strncmp(s, "KEEP", 4U) == 0) {
        const char *p = app_cli_skip_ws(s + 4);
        if (strcmp(p, "OFF") == 0) {
            g_keep_armed = false;
            (void)bsp_uart_puts("OK KEEP OFF\r\n");
        } else {
            if (*p != '\0') {
                const uint32_t ms = (uint32_t)strtoul(p, NULL, 10);
                if ((ms >= 200U) && (ms <= 30000U)) { g_keep_timeout_ms = ms; }
            }
            g_keep_armed   = true;
            g_last_keep_ms = now_ms;
            (void)bsp_uart_puts("OK KEEP\r\n");
        }
    } else if (strncmp(s, "STOP", 4U) == 0) {
        const char *p = s + 4;
        uint32_t mask = app_cli_parse_axis_mask(&p);
        if (mask == 0U) { mask = 3U; }
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) { g_drv[i].pending = PENDING_STOP; }
        }
        /* Serial STOP safely revokes CAN motion authority (queries still work) */
        if (mask == 3U) { proto_can_set_authority(false); }
        (void)snprintf(reply, sizeof(reply), "OK STOP mask=%lu\r\n", (unsigned long)mask);
        (void)bsp_uart_puts(reply);
    } else if (strncmp(s, "CLEAR", 5U) == 0) {
        const char *p = s + 5;
        uint32_t mask = app_cli_parse_axis_mask(&p);
        if (mask == 0U) { mask = 3U; }
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) { g_drv[i].pending = PENDING_CLEAR; }
        }
        (void)snprintf(reply, sizeof(reply), "OK CLEAR mask=%lu\r\n", (unsigned long)mask);
        (void)bsp_uart_puts(reply);
    } else if (strncmp(s, "START ", 6U) == 0) {
        const char *p = s + 6;
        const uint32_t mask = app_cli_parse_axis_mask(&p);
        if (mask == 0U) { (void)bsp_uart_puts("ERR START <1|2|ALL>\r\n"); return; }
        for (unsigned i = 0U; i < 2U; ++i) {
            if (!(mask & (1U << i))) { continue; }
            if (g_board.ax[i].state != AXIS_READY) {
                (void)snprintf(reply, sizeof(reply), "ERR M%u NOT_READY(%s)\r\n",
                               i + 1U, foc_state_name(g_board.ax[i].state));
                (void)bsp_uart_puts(reply);
                return;
            }
            const ctrl_mode_t m  = g_drv[i].foc.cmd.mode;
            const uint8_t stype  = g_drv[i].foc.cfg.sensor_type;
            const bool is_sl     = sensor_type_is_sensorless(stype);
            const bool can_pos   = sensor_type_supports_pos_mit(stype);
            if (is_sl) {
                if (((m == MODE_POS) || (m == MODE_MIT)) && !can_pos) {
                    (void)snprintf(reply, sizeof(reply),
                        "ERR M%u SENSORLESS_NEEDS_SPEED_OR_TORQUE (not %s)\r\n",
                        i + 1U, foc_mode_name((uint32_t)m));
                    (void)bsp_uart_puts(reply);
                    return;
                }
            } else if ((m != MODE_OPEN) && (m != MODE_OFF)) {
                if (!g_drv[i].foc.obs.valid) {
                    (void)snprintf(reply, sizeof(reply),
                        "ERR M%u NO_ENCODER (connect encoder or run SENSOR %u SENSORLESS|FLUX)\r\n",
                        i + 1U, i + 1U);
                    (void)bsp_uart_puts(reply);
                    return;
                }
                if (!g_drv[i].foc.obs.calibrated) {
                    (void)snprintf(reply, sizeof(reply), "ERR M%u NOT_CALIBRATED (run CAL %u)\r\n",
                                   i + 1U, i + 1U);
                    (void)bsp_uart_puts(reply);
                    return;
                }
            }
        }
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) { g_drv[i].pending = PENDING_START; }
        }
        (void)snprintf(reply, sizeof(reply), "OK START mask=%lu\r\n", (unsigned long)mask);
        (void)bsp_uart_puts(reply);
    } else if (strncmp(s, "MODE ", 5U) == 0) {
        const char *p = s + 5;
        const uint32_t mask = app_cli_parse_axis_mask(&p);
        p = app_cli_skip_ws(p);
        if (mask == 0U) { (void)bsp_uart_puts("ERR MODE <1|2|ALL> <OFF|OPEN|TORQUE|SPEED|POS|MIT>\r\n"); return; }
        ctrl_mode_t nm = MODE_OFF;
        if      (strcmp(p, "OFF") == 0)    { nm = MODE_OFF; }
        else if (strcmp(p, "OPEN") == 0)   { nm = MODE_OPEN; }
        else if (strcmp(p, "TORQUE") == 0) { nm = MODE_TORQUE; }
        else if (strcmp(p, "SPEED") == 0)  { nm = MODE_SPEED; }
        else if (strcmp(p, "POS") == 0)    { nm = MODE_POS; }
        else if (strcmp(p, "MIT") == 0)    { nm = MODE_MIT; }
        else { (void)bsp_uart_puts("ERR MODE <OFF|OPEN|TORQUE|SPEED|POS|MIT>\r\n"); return; }
        for (unsigned i = 0U; i < 2U; ++i) {
            if ((mask & (1U << i)) && (g_board.ax[i].bridge_on != 0U) &&
                ((nm == MODE_OPEN) || (g_drv[i].foc.cmd.mode == MODE_OPEN))) {
                (void)bsp_uart_puts("ERR STOP_BEFORE_OPEN_SWITCH\r\n");
                return;
            }
        }
        float pos_init[2] = { 0.0f, 0.0f };
        if (nm == MODE_POS) {
            for (unsigned i = 0U; i < 2U; ++i) {
                if (mask & (1U << i)) {
                    pos_init[i] = (float)foc_observer_pos_deg_rel(&g_drv[i].foc.obs);
                }
            }
        }
        __disable_irq();
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) {
                g_drv[i].foc.cmd.mode = nm;
                if (nm == MODE_POS) {
                    g_drv[i].foc.cmd.target_pos_deg = pos_init[i];
                }
            }
        }
        __enable_irq();
        (void)snprintf(reply, sizeof(reply), "OK MODE=%s mask=%lu\r\n", foc_mode_name((uint32_t)nm), (unsigned long)mask);
        (void)bsp_uart_puts(reply);
    } else if (strncmp(s, "OPEN ", 5U) == 0) {
        const char *p = s + 5;
        const uint32_t mask = app_cli_parse_axis_mask(&p);
        char *ep = NULL;
        const float vq  = strtof(p, &ep);
        const float rpm = (ep != NULL) ? strtof(ep, &ep) : 0.0f;
        const float vd  = ((ep != NULL) && (*app_cli_skip_ws(ep) != '\0')) ? strtof(ep, NULL) : 0.0f;
        if ((mask == 0U) || (fabsf(vq) > 6.0f) || (fabsf(vd) > 6.0f) || (fabsf(rpm) > 300.0f)) {
            (void)bsp_uart_puts("ERR OPEN <1|2|ALL> <vq_V[-6..6]> <rpm[-300..300]> [vd_V]\r\n");
            return;
        }
        __disable_irq();
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) {
                g_drv[i].foc.cmd.open_vq_v = vq;
                g_drv[i].foc.cmd.open_vd_v = vd;
                g_drv[i].foc.cmd.open_rpm  = rpm;
            }
        }
        __enable_irq();
        (void)snprintf(reply, sizeof(reply), "OK OPEN vq=%.2fV vd=%.2fV rpm=%.1f\r\n",
                       (double)vq, (double)vd, (double)rpm);
        (void)bsp_uart_puts(reply);
    } else if (strncmp(s, "IQ ", 3U) == 0) {
        const char *p = s + 3;
        const uint32_t mask = app_cli_parse_axis_mask(&p);
        const float iq = strtof(p, NULL);
        if ((mask == 0U) || (fabsf(iq) > BSP_HARD_IQ_LIM_A)) {
            (void)bsp_uart_puts("ERR IQ <1|2|ALL> <amps>\r\n");
            return;
        }
        __disable_irq();
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) {
                g_drv[i].foc.cmd.mode        = MODE_TORQUE;
                g_drv[i].foc.cmd.target_iq_a = iq;
            }
        }
        __enable_irq();
        (void)snprintf(reply, sizeof(reply), "OK IQ=%.3fA mask=%lu\r\n", (double)iq, (unsigned long)mask);
        (void)bsp_uart_puts(reply);
    } else if (strncmp(s, "RPM ", 4U) == 0) {
        const char *p = s + 4;
        const uint32_t mask = app_cli_parse_axis_mask(&p);
        const float rpm = strtof(p, NULL);
        if ((mask == 0U) || !isfinite(rpm) || (fabsf(rpm) > FOC_ABS_MAX_RPM)) {
            (void)bsp_uart_puts("ERR RPM <1|2|ALL> <rpm>\r\n");
            return;
        }
        __disable_irq();
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) {
                const uint16_t lim = g_drv[i].foc.cfg.max_rpm;
                const float r_cmd  = (lim > 0U) ? foc_clipf(rpm, -(float)lim, (float)lim) : rpm;
                g_drv[i].foc.cmd.mode       = MODE_SPEED;
                g_drv[i].foc.cmd.target_rpm = r_cmd;
            }
        }
        __enable_irq();
        (void)snprintf(reply, sizeof(reply), "OK RPM=%.1f mask=%lu\r\n", (double)rpm, (unsigned long)mask);
        (void)bsp_uart_puts(reply);
    } else if (strncmp(s, "POS ", 4U) == 0) {
        const char *p = s + 4;
        const uint32_t mask = app_cli_parse_axis_mask(&p);
        const float deg = strtof(p, NULL);
        if (mask == 0U) { (void)bsp_uart_puts("ERR POS <1|2|ALL> <deg>\r\n"); return; }
        __disable_irq();
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) {
                g_drv[i].foc.cmd.mode           = MODE_POS;
                g_drv[i].foc.cmd.target_pos_deg = deg;
            }
        }
        __enable_irq();
        (void)snprintf(reply, sizeof(reply), "OK POS=%.2fdeg mask=%lu\r\n", (double)deg, (unsigned long)mask);
        (void)bsp_uart_puts(reply);
    } else if (strncmp(s, "ZERO", 4U) == 0) {
        const char *p = s + 4;
        uint32_t mask = app_cli_parse_axis_mask(&p);
        if (mask == 0U) { mask = 3U; }
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) {
                foc_observer_zero_position(&g_drv[i].foc.obs);
            }
        }
        __disable_irq();
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) {
                g_drv[i].foc.cmd.target_pos_deg = 0.0f;
                g_drv[i].foc.cmd.mit_p_des      = 0.0f;
            }
        }
        __enable_irq();
        (void)snprintf(reply, sizeof(reply), "OK ZERO mask=%lu\r\n", (unsigned long)mask);
        (void)bsp_uart_puts(reply);
    } else if (strncmp(s, "MIT ", 4U) == 0) {
        const char *p = s + 4;
        const uint32_t mask = app_cli_parse_axis_mask(&p);
        char *ep = NULL;
        const float pdes = strtof(p, &ep);
        const float vdes = (ep != NULL) ? strtof(ep, &ep) : 0.0f;
        const float kp   = (ep != NULL) ? strtof(ep, &ep) : 0.0f;
        const float kd   = (ep != NULL) ? strtof(ep, &ep) : 0.0f;
        const float tff  = (ep != NULL) ? strtof(ep, NULL) : 0.0f;
        if ((mask == 0U) || (kp < 0.0f) || (kd < 0.0f)) {
            (void)bsp_uart_puts("ERR MIT <1|2|ALL> <p_rad> <v_rads> <kp> <kd> <tff>\r\n");
            return;
        }
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) { app_can_set_mit_cmd(i, pdes, vdes, kp, kd, tff); }
        }
        (void)snprintf(reply, sizeof(reply), "OK MIT p=%.3f v=%.2f kp=%.3f kd=%.4f t=%.4f\r\n",
                       (double)pdes, (double)vdes, (double)kp, (double)kd, (double)tff);
        (void)bsp_uart_puts(reply);
    } else if (strncmp(s, "CAL ", 4U) == 0) {
        const char *p = s + 4;
        const uint32_t mask = app_cli_parse_axis_mask(&p);
        if (mask == 0U) { (void)bsp_uart_puts("ERR CAL <1|2|ALL>\r\n"); return; }
        for (unsigned i = 0U; i < 2U; ++i) {
            if ((mask & (1U << i)) && (g_board.ax[i].state != AXIS_READY)) {
                (void)snprintf(reply, sizeof(reply), "ERR M%u NOT_READY\r\n", i + 1U);
                (void)bsp_uart_puts(reply);
                return;
            }
            if ((mask & (1U << i)) && (!g_drv[i].foc.obs.valid)) {
                (void)snprintf(reply, sizeof(reply), "ERR M%u NO_ENCODER\r\n", i + 1U);
                (void)bsp_uart_puts(reply);
                return;
            }
        }
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) { g_drv[i].pending = PENDING_ALIGN; }
        }
        (void)snprintf(reply, sizeof(reply), "OK CAL STARTED mask=%lu\r\n", (unsigned long)mask);
        (void)bsp_uart_puts(reply);
    } else if (strcmp(s, "HELP") == 0) {
        app_cli_reply_help();
    } else if (app_cli_cfg_try_handle(s)) {
        return;
    } else if (app_cli_cal_try_handle(s)) {
        return;
    } else if (app_cli_audio_try_handle(s)) {
        return;
    } else {
        (void)bsp_uart_puts("ERR UNKNOWN (try HELP)\r\n");
    }
}

void app_cli_poll(uint32_t now_ms)
{
    char cmd_buf[160];
    while (proto_uart_read_line(cmd_buf, sizeof(cmd_buf))) {
        handle_cli(cmd_buf, now_ms);
    }
}

void app_cli_poll_keepalive(uint32_t now_ms)
{
    if (g_keep_armed && ((uint32_t)(now_ms - g_last_keep_ms) >= g_keep_timeout_ms)) {
        g_keep_armed     = false;
        g_drv[0].pending = PENDING_STOP;
        g_drv[1].pending = PENDING_STOP;
        (void)bsp_uart_puts("EVENT STOP KEEPALIVE_TIMEOUT\r\n");
    }
}
