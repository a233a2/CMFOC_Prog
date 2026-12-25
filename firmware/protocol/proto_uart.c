#include "proto_uart.h"

#include <stdio.h>
#include <string.h>

#include "bsp_uart.h"

typedef enum {
    RX_ASCII = 0U,
    RX_SYNC1 = 1U,
    RX_VER   = 2U,
    RX_TYPE  = 3U,
    RX_LEN   = 4U,
    RX_BODY  = 5U
} rx_parse_state_t;

static char              g_line_buf[160];
static uint32_t          g_line_len    = 0U;
static bool              g_discard     = false;

static rx_parse_state_t  g_rx_st       = RX_ASCII;
static uint8_t           g_bin_buf[3U + 240U + 2U]; /* ver, type, len, payload[<=240], crc16 */
static uint32_t          g_bin_pos     = 0U;
static uint32_t          g_bin_need    = 0U;
static proto_rx_bin_cb_t g_bin_rx_cb   = NULL;

uint16_t proto_crc16_ccitt(const uint8_t *data, uint32_t len)
{
    uint16_t crc = 0xFFFFU;
    for (uint32_t i = 0U; i < len; ++i) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8U);
        for (unsigned b = 0U; b < 8U; ++b) {
            if ((crc & 0x8000U) != 0U) {
                crc = (uint16_t)((crc << 1U) ^ 0x1021U);
            } else {
                crc = (uint16_t)(crc << 1U);
            }
        }
    }
    return crc;
}

void proto_uart_set_bin_rx_cb(proto_rx_bin_cb_t cb)
{
    g_bin_rx_cb = cb;
}

bool proto_uart_read_line(char *out_buf, uint32_t max_len)
{
    uint8_t b = 0U;
    while (bsp_uart_read_byte(&b)) {
        if (g_rx_st != RX_ASCII) {
            if (g_rx_st == RX_SYNC1) {
                if (b == PROTO_SYNC_1) {
                    g_rx_st = RX_VER;
                } else if (b == PROTO_SYNC_0) {
                    g_rx_st = RX_SYNC1;
                } else {
                    g_rx_st = RX_ASCII;
                    if ((b >= 32U) && (b <= 126U)) {
                        g_line_buf[0] = (char)b;
                        g_line_len    = 1U;
                        g_discard     = false;
                    }
                }
            } else if (g_rx_st == RX_VER) {
                g_bin_buf[0] = b;
                g_rx_st = (b == (uint8_t)CMFOC_PROTO_VER_BYTE) ? RX_TYPE : RX_ASCII;
            } else if (g_rx_st == RX_TYPE) {
                g_bin_buf[1] = b;
                g_rx_st      = RX_LEN;
            } else if (g_rx_st == RX_LEN) {
                g_bin_buf[2] = b;
                if (b > 240U) {
                    g_rx_st = RX_ASCII;
                } else {
                    g_bin_pos  = 3U;
                    g_bin_need = 3U + (uint32_t)b + 2U;
                    g_rx_st    = RX_BODY;
                }
            } else {
                /* RX_BODY: collect payload + CRC16 */
                g_bin_buf[g_bin_pos++] = b;
                if (g_bin_pos >= g_bin_need) {
                    const uint8_t  plen   = g_bin_buf[2];
                    const uint16_t rx_crc = (uint16_t)g_bin_buf[3U + plen] |
                                            ((uint16_t)g_bin_buf[4U + plen] << 8U);
                    const uint16_t calc   = proto_crc16_ccitt(g_bin_buf, 3U + (uint32_t)plen);
                    g_rx_st = RX_ASCII;
                    if ((rx_crc == calc) && (g_bin_rx_cb != NULL)) {
                        g_bin_rx_cb(g_bin_buf[1], &g_bin_buf[3], plen);
                    }
                }
            }
            continue;
        }

        /* RX_ASCII: detect binary sync header cleanly (0xAA is non-ASCII) */
        if (b == PROTO_SYNC_0) {
            g_line_len = 0U;
            g_discard  = false;
            g_rx_st    = RX_SYNC1;
            continue;
        }

        if ((b == '\n') || (b == '\r')) {
            if ((g_line_len == 0U) && !g_discard) { continue; }
            if (g_discard) {
                g_line_len = 0U;
                g_discard  = false;
                continue;
            }
            g_line_buf[g_line_len] = '\0';
            if (max_len > 0U) {
                const uint32_t n = (g_line_len < (max_len - 1U)) ? g_line_len : (max_len - 1U);
                memcpy(out_buf, g_line_buf, n);
                out_buf[n] = '\0';
            }
            g_line_len = 0U;
            return true;
        }
        if (g_discard) { continue; }
        if ((b < 32U) || (b > 126U) || (g_line_len >= (sizeof(g_line_buf) - 1U))) {
            g_discard = true;
        } else {
            g_line_buf[g_line_len++] = (char)b;
        }
    }
    return false;
}

bool proto_uart_send_bin_frame(uint8_t type, const void *payload, uint8_t len)
{
    if (len > 240U) { return false; }
    uint8_t frame[5U + 240U + 2U];
    frame[0] = PROTO_SYNC_0;
    frame[1] = PROTO_SYNC_1;
    frame[2] = (uint8_t)CMFOC_PROTO_VER_BYTE;
    frame[3] = type;
    frame[4] = len;
    if ((len > 0U) && (payload != NULL)) {
        memcpy(&frame[5], payload, len);
    }
    const uint16_t crc = proto_crc16_ccitt(&frame[2], 3U + (uint32_t)len);
    frame[5U + len]     = (uint8_t)(crc & 0xFFU);
    frame[5U + len + 1U] = (uint8_t)((crc >> 8U) & 0xFFU);
    return bsp_uart_write(frame, 5U + (uint32_t)len + 2U);
}

bool proto_uart_send_bin_telem(const proto_telem_payload_t *payload)
{
    return proto_uart_send_bin_frame(PROTO_TYPE_TELEM_DUAL, payload, (uint8_t)sizeof(proto_telem_payload_t));
}

bool proto_uart_send_audio_stat(const proto_audio_stat_payload_t *payload)
{
    return proto_uart_send_bin_frame(PROTO_TYPE_AUDIO_STAT, payload, (uint8_t)sizeof(proto_audio_stat_payload_t));
}

bool proto_uart_send_csv_telem(const proto_telem_payload_t *p)
{
    char buf[256];
    const int n = snprintf(buf, sizeof(buf),
        "T,%lu,%lu,%u,%d,%d,"
        "%u,%u,%u,%ld,%ld,%d,%d,%d,%ld,%ld,%u,"
        "%u,%u,%u,%ld,%ld,%d,%d,%d,%ld,%ld,%u\r\n",
        (unsigned long)p->seq, (unsigned long)p->uptime_ms,
        (unsigned)p->vbus_mv, (int)p->t1_c10, (int)p->t2_c10,
        (unsigned)p->ax[0].state, (unsigned)p->ax[0].fault, (unsigned)p->ax[0].mode,
        (long)p->ax[0].rpm_c10, (long)p->ax[0].rpm_ref_c10,
        (int)p->ax[0].iq_ma, (int)p->ax[0].iq_ref_ma, (int)p->ax[0].id_ma,
        (long)p->ax[0].pos_cdeg, (long)p->ax[0].pos_ref_cdeg, (unsigned)p->ax[0].enc_raw,
        (unsigned)p->ax[1].state, (unsigned)p->ax[1].fault, (unsigned)p->ax[1].mode,
        (long)p->ax[1].rpm_c10, (long)p->ax[1].rpm_ref_c10,
        (int)p->ax[1].iq_ma, (int)p->ax[1].iq_ref_ma, (int)p->ax[1].id_ma,
        (long)p->ax[1].pos_cdeg, (long)p->ax[1].pos_ref_cdeg, (unsigned)p->ax[1].enc_raw);
    if (n <= 0) { return false; }
    return bsp_uart_write((const uint8_t *)buf, (uint32_t)n);
}
