#ifndef PROTO_UART_H
#define PROTO_UART_H

#include <stdbool.h>
#include <stdint.h>

#include "cmfoc_version.h"

#define PROTO_SYNC_0            0xAAU
#define PROTO_SYNC_1            0xBBU
#define PROTO_TYPE_TELEM_DUAL   0x01U
#define PROTO_TYPE_AUDIO_PCM    0x10U /* Host -> MCU: [axis_mask(u8)][fmt(u8)][seq(u16)][ulaw_bytes...] */
#define PROTO_TYPE_AUDIO_SYNTH  0x11U /* Host -> MCU: [axis_idx(u8)][v_cnt(u8)][flags(u8)][rsv(u8)][6B*v_cnt] */
#define PROTO_TYPE_AUDIO_STAT   0x12U /* MCU -> Host: 20B dual-axis audio buffer & status feedback */

typedef enum {
    TELEM_OFF = 0U,
    TELEM_BIN = 1U,
    TELEM_CSV = 2U
} telem_mode_t;

typedef struct __attribute__((packed)) {
    uint8_t  state;
    uint8_t  fault;
    uint8_t  mode;
    uint8_t  flags;          /* bit0=brg, bit1=enc_ok, bit2=enc_cal, bit3=cur_exp, [5:4]=sensor, bit6=ff */
    uint16_t enc_raw;
    uint16_t duty_pm;
    int16_t  id_ma;
    int16_t  iq_ma;
    int16_t  iq_ref_ma;
    int16_t  vd_mv;
    int16_t  vq_mv;
    uint16_t peak_ma;
    int32_t  rpm_c10;
    int32_t  rpm_ref_c10;
    int32_t  pos_cdeg;
    int32_t  pos_ref_cdeg;
    uint16_t isr_us_c10;     /* 0.1 us */
    int16_t  theta_e_mrad;
} proto_axis_telem_t;

typedef struct __attribute__((packed)) {
    uint32_t           seq;
    uint32_t           uptime_ms;
    uint16_t           vbus_mv;
    int16_t            t1_c10;
    int16_t            t2_c10;
    uint16_t           board_flags; /* bit0=flt_ok, bit1=flash_ok, bit2=can_rdy, bit3=can_auth, bit4=can_bo,
                                     * bit5=hp_mode, bit6=thermal_derate, bit8=m1_flux_obs, bit9=m2_flux_obs,
                                     * bit10=m1_user_fb, bit11=m2_user_fb */
    proto_axis_telem_t ax[2];
} proto_telem_payload_t;

typedef struct __attribute__((packed)) {
    uint8_t  mode;           /* foc_audio_mode_t */
    uint8_t  fill_pct;       /* PCM ring buffer fill [0..100] */
    uint8_t  voices;         /* Active synth voices */
    uint8_t  flags;          /* bit0=active, bit1=prebuf_ok, bit2=agc, bit3=demo */
    uint16_t underruns;
    uint16_t peak_ma;
} proto_audio_axis_stat_t;

typedef struct __attribute__((packed)) {
    uint32_t                uptime_ms;
    proto_audio_axis_stat_t ax[2];
} proto_audio_stat_payload_t;

_Static_assert(sizeof(proto_axis_telem_t) == 40U, "proto_axis_telem_t must be 40 bytes");
_Static_assert(sizeof(proto_telem_payload_t) == 96U, "proto_telem_payload_t must be 96 bytes");
_Static_assert(sizeof(proto_audio_axis_stat_t) == 8U, "proto_audio_axis_stat_t must be 8 bytes");
_Static_assert(sizeof(proto_audio_stat_payload_t) == 20U, "proto_audio_stat_payload_t must be 20 bytes");

typedef void (*proto_rx_bin_cb_t)(uint8_t type, const uint8_t *payload, uint8_t len);

uint16_t proto_crc16_ccitt(const uint8_t *data, uint32_t len);
void     proto_uart_set_bin_rx_cb(proto_rx_bin_cb_t cb);
bool     proto_uart_read_line(char *out_buf, uint32_t max_len);
bool     proto_uart_send_bin_frame(uint8_t type, const void *payload, uint8_t len);
bool     proto_uart_send_bin_telem(const proto_telem_payload_t *payload);
bool     proto_uart_send_audio_stat(const proto_audio_stat_payload_t *payload);
bool     proto_uart_send_csv_telem(const proto_telem_payload_t *payload);

#endif /* PROTO_UART_H */
