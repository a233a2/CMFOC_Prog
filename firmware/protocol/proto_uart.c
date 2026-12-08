#include "proto_uart.h"

#include <stdio.h>
#include <string.h>

#include "bsp_uart.h"

static char     g_line_buf[160];
static uint32_t g_line_len    = 0U;
static bool     g_discard     = false;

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

bool proto_uart_read_line(char *out_buf, uint32_t max_len)
{
    uint8_t b = 0U;
    while (bsp_uart_read_byte(&b)) {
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

bool proto_uart_send_bin_telem(const proto_telem_payload_t *payload)
{
    uint8_t frame[5U + sizeof(proto_telem_payload_t) + 2U];
    frame[0] = PROTO_SYNC_0;
    frame[1] = PROTO_SYNC_1;
    frame[2] = (uint8_t)CMFOC_PROTO_VER_BYTE;
    frame[3] = PROTO_TYPE_TELEM_DUAL;
    frame[4] = (uint8_t)sizeof(proto_telem_payload_t);
    memcpy(&frame[5], payload, sizeof(proto_telem_payload_t));

    const uint16_t crc = proto_crc16_ccitt(&frame[2], 3U + sizeof(proto_telem_payload_t));
    frame[5U + sizeof(proto_telem_payload_t)]     = (uint8_t)(crc & 0xFFU);
    frame[5U + sizeof(proto_telem_payload_t) + 1U] = (uint8_t)((crc >> 8U) & 0xFFU);

    return bsp_uart_write(frame, (uint32_t)sizeof(frame));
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
