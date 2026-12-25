#include "app_cli_audio.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "app_cli.h"
#include "app_runtime.h"
#include "bsp_board.h"
#include "bsp_uart.h"
#include "foc_audio.h"
#include "proto_uart.h"

static uint8_t parse_wave_token(const char *p)
{
    if (strncmp(p, "SIN", 3U) == 0) { return (uint8_t)AUDIO_WAVE_SIN; }
    if (strncmp(p, "TRI", 3U) == 0) { return (uint8_t)AUDIO_WAVE_TRI; }
    if (strncmp(p, "SQR", 3U) == 0) { return (uint8_t)AUDIO_WAVE_SQR; }
    if (strncmp(p, "SAW", 3U) == 0) { return (uint8_t)AUDIO_WAVE_SAW; }
    const unsigned long v = strtoul(p, NULL, 10);
    return (v <= (unsigned long)AUDIO_WAVE_SAW) ? (uint8_t)v : (uint8_t)AUDIO_WAVE_TRI;
}

static bool check_axes_ready_for_audio(uint32_t mask, bool allow_already_audio)
{
    char reply[96];
    for (unsigned i = 0U; i < 2U; ++i) {
        if (!(mask & (1U << i))) { continue; }
        const uint32_t st = g_board.ax[i].state;
        if ((st != AXIS_READY) && !(allow_already_audio && (st == AXIS_AUDIO))) {
            (void)snprintf(reply, sizeof(reply), "ERR M%u NOT_READY(%s)\r\n",
                           i + 1U, foc_state_name(st));
            (void)bsp_uart_puts(reply);
            return false;
        }
    }
    return true;
}

bool app_cli_audio_try_handle(const char *s)
{
    if (strncmp(s, "AUDIO", 5U) != 0) {
        return false;
    }
    if ((s[5] != '\0') && (s[5] != ' ')) {
        return false;
    }

    char reply[224];
    const char *p = app_cli_skip_ws(s + 5);
    if ((*p == '\0') || (strcmp(p, "STATUS") == 0)) {
        foc_audio_axis_stat_t st0, st1;
        foc_audio_get_stat(0U, &st0);
        foc_audio_get_stat(1U, &st1);
        (void)snprintf(reply, sizeof(reply),
            "AUDIO M1(mode=%s,act=%u,buf=%u%%,v=%u,ur=%u,pk=%umA,agc=%u) "
            "M2(mode=%s,act=%u,buf=%u%%,v=%u,ur=%u,pk=%umA,agc=%u)\r\n",
            foc_audio_mode_name(st0.mode), (unsigned)(st0.flags & 1U),
            (unsigned)st0.fill_pct, (unsigned)st0.voices,
            (unsigned)st0.underruns, (unsigned)st0.peak_ma, (unsigned)((st0.flags >> 2U) & 1U),
            foc_audio_mode_name(st1.mode), (unsigned)(st1.flags & 1U),
            (unsigned)st1.fill_pct, (unsigned)st1.voices,
            (unsigned)st1.underruns, (unsigned)st1.peak_ma, (unsigned)((st1.flags >> 2U) & 1U));
        (void)bsp_uart_puts(reply);
        return true;
    }

    if (strncmp(p, "STOP", 4U) == 0) {
        p = p + 4;
        uint32_t mask = app_cli_parse_axis_mask(&p);
        if (mask == 0U) { mask = 3U; }
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) {
                if ((g_board.ax[i].state == AXIS_AUDIO) ||
                    (g_board.ax[i].state == AXIS_BOOTSTRAP)) {
                    g_drv[i].pending = PENDING_STOP;
                }
                foc_audio_on_stop_axis((uint8_t)i);
            }
        }
        (void)snprintf(reply, sizeof(reply), "OK AUDIO STOP mask=%lu\r\n", (unsigned long)mask);
        (void)bsp_uart_puts(reply);
        return true;
    }

    if (strncmp(p, "START ", 6U) == 0) {
        p = p + 6;
        const uint32_t mask = app_cli_parse_axis_mask(&p);
        p = app_cli_skip_ws(p);
        if (mask == 0U) {
            (void)bsp_uart_puts("ERR AUDIO START <1|2|ALL> <SYNTH|PCM> [rate_hz] [i_max_A] [dc_hold_A]\r\n");
            return true;
        }
        foc_audio_mode_t mode = AUDIO_MODE_SYNTH;
        if (strncmp(p, "SYNTH", 5U) == 0) {
            mode = AUDIO_MODE_SYNTH;
            p += 5;
        } else if (strncmp(p, "PCM", 3U) == 0) {
            mode = AUDIO_MODE_PCM;
            p += 3;
        } else {
            (void)bsp_uart_puts("ERR AUDIO START <1|2|ALL> <SYNTH|PCM> [rate_hz] [i_max_A] [dc_hold_A]\r\n");
            return true;
        }

        uint32_t rate_hz   = FOC_AUDIO_DEFAULT_RATE_HZ;
        float    i_max_a   = FOC_AUDIO_DEF_IMAX_A;
        float    dc_hold_a = FOC_AUDIO_DEF_DCHOLD_A;
        char *ep = NULL;
        p = app_cli_skip_ws(p);
        if (*p != '\0') {
            rate_hz = (uint32_t)strtoul(p, &ep, 10);
            p = (ep != NULL) ? app_cli_skip_ws(ep) : "";
        }
        if (*p != '\0') {
            i_max_a = strtof(p, &ep);
            p = (ep != NULL) ? app_cli_skip_ws(ep) : "";
        }
        if (*p != '\0') {
            dc_hold_a = strtof(p, NULL);
        }

        if (!check_axes_ready_for_audio(mask, true)) { return true; }
        for (unsigned i = 0U; i < 2U; ++i) {
            if (!(mask & (1U << i))) { continue; }
            foc_audio_prepare((uint8_t)i, &g_drv[i].foc.cfg, mode, rate_hz, i_max_a, dc_hold_a, 0U);
            if (g_board.ax[i].state == AXIS_AUDIO) {
                foc_audio_on_enter_axis((uint8_t)i, &g_drv[i].foc);
            } else {
                g_drv[i].pending = PENDING_AUDIO;
            }
        }
        (void)snprintf(reply, sizeof(reply),
            "OK AUDIO START mask=%lu mode=%s rate=%lu i_max=%.2fA dc=%.2fA\r\n",
            (unsigned long)mask, foc_audio_mode_name((uint8_t)mode),
            (unsigned long)rate_hz, (double)i_max_a, (double)dc_hold_a);
        (void)bsp_uart_puts(reply);
        return true;
    }

    if (strncmp(p, "VOL ", 4U) == 0) {
        p = p + 4;
        const uint32_t mask = app_cli_parse_axis_mask(&p);
        char *ep = NULL;
        const float vol_pct = strtof(p, &ep);
        const float i_max_a = ((ep != NULL) && (*app_cli_skip_ws(ep) != '\0')) ? strtof(ep, NULL) : 0.0f;
        if ((mask == 0U) || !isfinite(vol_pct) || (vol_pct < 0.0f) || (vol_pct > 100.0f)) {
            (void)bsp_uart_puts("ERR AUDIO VOL <1|2|ALL> <0..100> [i_max_A]\r\n");
            return true;
        }
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) {
                foc_audio_set_volume((uint8_t)i, &g_drv[i].foc.cfg, vol_pct * 0.01f, i_max_a);
            }
        }
        (void)snprintf(reply, sizeof(reply), "OK AUDIO VOL mask=%lu vol=%.0f%%\r\n",
                       (unsigned long)mask, (double)vol_pct);
        (void)bsp_uart_puts(reply);
        return true;
    }

    if (strncmp(p, "TONE ", 5U) == 0) {
        p = p + 5;
        const uint32_t mask = app_cli_parse_axis_mask(&p);
        char *ep = NULL;
        const float    freq_hz = strtof(p, &ep);
        const uint32_t dur_ms  = ((ep != NULL) && (*app_cli_skip_ws(ep) != '\0'))
                                 ? (uint32_t)strtoul(ep, &ep, 10) : 300U;
        const float    vol_pct = ((ep != NULL) && (*app_cli_skip_ws(ep) != '\0'))
                                 ? strtof(ep, &ep) : 70.0f;
        const uint8_t  wave    = ((ep != NULL) && (*app_cli_skip_ws(ep) != '\0'))
                                 ? parse_wave_token(app_cli_skip_ws(ep)) : (uint8_t)AUDIO_WAVE_TRI;
        if ((mask == 0U) || !isfinite(freq_hz) || (freq_hz < 40.0f) || (freq_hz > 6000.0f)) {
            (void)bsp_uart_puts("ERR AUDIO TONE <1|2|ALL> <freq_Hz> [dur_ms] [vol_pct] [SIN|TRI|SQR|SAW]\r\n");
            return true;
        }
        if (!check_axes_ready_for_audio(mask, true)) { return true; }
        for (unsigned i = 0U; i < 2U; ++i) {
            if (!(mask & (1U << i))) { continue; }
            if (g_board.ax[i].state != AXIS_AUDIO) {
                foc_audio_prepare((uint8_t)i, &g_drv[i].foc.cfg, AUDIO_MODE_SYNTH,
                                  FOC_AUDIO_DEFAULT_RATE_HZ, FOC_AUDIO_DEF_IMAX_A,
                                  FOC_AUDIO_DEF_DCHOLD_A, 0U);
                g_drv[i].pending = PENDING_AUDIO;
            }
            foc_audio_set_tone((uint8_t)i, &g_drv[i].foc.cfg,
                               freq_hz, dur_ms, vol_pct * 0.01f, wave);
        }
        (void)snprintf(reply, sizeof(reply),
            "OK AUDIO TONE mask=%lu freq=%.1fHz dur=%lums vol=%.0f%%\r\n",
            (unsigned long)mask, (double)freq_hz, (unsigned long)dur_ms, (double)vol_pct);
        (void)bsp_uart_puts(reply);
        return true;
    }

    if (strncmp(p, "DEMO", 4U) == 0) {
        p = p + 4;
        uint32_t mask = app_cli_parse_axis_mask(&p);
        if (mask == 0U) { mask = 1U; }
        p = app_cli_skip_ws(p);
        const uint8_t song_id = (*p != '\0') ? (uint8_t)strtoul(p, NULL, 10) : 0U;
        if (!check_axes_ready_for_audio(mask, true)) { return true; }
        for (unsigned i = 0U; i < 2U; ++i) {
            if (!(mask & (1U << i))) { continue; }
            foc_audio_prepare((uint8_t)i, &g_drv[i].foc.cfg, AUDIO_MODE_DEMO,
                              FOC_AUDIO_DEFAULT_RATE_HZ, FOC_AUDIO_DEF_IMAX_A,
                              FOC_AUDIO_DEF_DCHOLD_A, song_id);
            if (g_board.ax[i].state == AXIS_AUDIO) {
                foc_audio_on_enter_axis((uint8_t)i, &g_drv[i].foc);
            } else {
                g_drv[i].pending = PENDING_AUDIO;
            }
        }
        (void)snprintf(reply, sizeof(reply), "OK AUDIO DEMO mask=%lu song=%u\r\n",
                       (unsigned long)mask, (unsigned)song_id);
        (void)bsp_uart_puts(reply);
        return true;
    }

    (void)bsp_uart_puts("ERR AUDIO <START|STOP|VOL|TONE|DEMO|STATUS>\r\n");
    return true;
}

void app_cli_audio_on_bin_frame(uint8_t type, const uint8_t *payload, uint8_t len)
{
    if (payload == NULL) { return; }

    if (type == PROTO_TYPE_AUDIO_PCM) {
        /* [axis_mask(u8)][fmt(u8)][seq_lo(u8)][seq_hi(u8)][ulaw_bytes...] */
        if (len <= 4U) { return; }
        const uint8_t axis_mask  = payload[0] & 0x03U;
        const uint8_t fmt_stereo = payload[1] & 0x01U;
        foc_audio_push_pcm_ulaw(axis_mask, fmt_stereo, &payload[4], (uint32_t)(len - 4U));
    } else if (type == PROTO_TYPE_AUDIO_SYNTH) {
        /* [axis_mask(u8)][voice_count(u8)][flags(u8)][rsv(u8)][6B * voice_count] */
        if (len < 4U) { return; }
        const uint8_t axis_mask = payload[0] & 0x03U;
        const uint8_t v_cnt     = payload[1];
        if ((uint32_t)len < (4U + (uint32_t)v_cnt * 6U)) { return; }
        for (unsigned i = 0U; i < 2U; ++i) {
            if (axis_mask & (1U << i)) {
                foc_audio_apply_synth_frame((uint8_t)i, &g_drv[i].foc.cfg, v_cnt, &payload[4]);
            }
        }
    }
}
