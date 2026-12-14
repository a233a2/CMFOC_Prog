#ifndef CMFOC_PROTO_H
#define CMFOC_PROTO_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"
#include "sdkconfig.h"

#ifdef __cplusplus
extern "C" {
#endif

#if CONFIG_IDF_TARGET_ESP32C3
/* CMFOC 3.1 | Wi-Fi UART R02 (ESP32-C3-MINI-1-H4X -> J2 -> CMFOC J9) */
#define CMFOC_BOARD_NAME         "ESP32-C3-MINI-1 (Wi-Fi UART R02)"
#define CMFOC_ESP_FW_VER         "CMFOC3-ESP32C3-1.0"
#define CMFOC_UART_LABEL         "UART1"
#define CMFOC_UART_PORT          UART_NUM_1
#define CMFOC_UART_TX_GPIO       4
#define CMFOC_UART_RX_GPIO       5
#else
/* Prototype hardware pinout (ESP32-WROOM-32 -> CMFOC 3.0 USART2) */
#define CMFOC_BOARD_NAME         "ESP32-WROOM-32"
#define CMFOC_ESP_FW_VER         "CMFOC3-ESP32-1.0"
#define CMFOC_UART_LABEL         "UART2"
#define CMFOC_UART_PORT          UART_NUM_2
#define CMFOC_UART_RX_GPIO       16
#define CMFOC_UART_TX_GPIO       17
#endif
#define CMFOC_UART_BAUD          1500000
#define CMFOC_TELEM_RATE_HZ      20

/* Unified CMFOC_Prog1.0 binary wire framing (v1.0) */
#define CMFOC_SYNC_0             0xAAU
#define CMFOC_SYNC_1             0xBBU
#define CMFOC_PROTO_VER          0x10U
#define CMFOC_TYPE_TELEM_DUAL    0x01U
#define CMFOC_TELEM_PAYLOAD_LEN  96U

typedef struct __attribute__((packed)) {
    uint8_t  state;
    uint8_t  fault;
    uint8_t  mode;
    uint8_t  flags;        /* bit0=brg, bit1=enc_ok, bit2=enc_cal, bit3=cur_pi, [5:4]=sensor, bit6=ff, bit7=comp */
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
    uint16_t isr_us_c10;
    int16_t  theta_e_mrad;
} cmfoc_axis_telem_t;

typedef struct __attribute__((packed)) {
    uint32_t           seq;
    uint32_t           uptime_ms;
    uint16_t           vbus_mv;
    int16_t            t1_c10;
    int16_t            t2_c10;
    uint16_t           board_flags;
    cmfoc_axis_telem_t ax[2];
} cmfoc_telem_payload_t;

_Static_assert(sizeof(cmfoc_axis_telem_t) == 40U, "cmfoc_axis_telem_t must be 40 bytes");
_Static_assert(sizeof(cmfoc_telem_payload_t) == 96U, "cmfoc_telem_payload_t must be 96 bytes");

typedef struct {
    bool                  link_ok;
    bool                  telem_valid;
    uint32_t              rx_bytes;
    uint32_t              rx_frames;
    uint32_t              rx_lines;
    uint32_t              crc_errors;
    uint32_t              tx_cmds;
    uint32_t              last_telem_age_ms;
    uint32_t              actual_baud;
    bool                  pins_swapped;
    cmfoc_telem_payload_t telem;
} cmfoc_telem_state_t;

typedef void (*cmfoc_ascii_cb_t)(const char *line);

uint16_t  cmfoc_crc16_ccitt(const uint8_t *data, size_t len);
esp_err_t cmfoc_proto_init(cmfoc_ascii_cb_t ascii_cb);
esp_err_t cmfoc_proto_set_pin_swap(bool swap);
esp_err_t cmfoc_send_cmd(const char *cmd);
void      cmfoc_emergency_stop(const char *reason);
void      cmfoc_request_sync(void);
void      cmfoc_notify_ws_clients(int active_ws_clients);
void      cmfoc_set_failsafe_auto_stop(bool enabled);
bool      cmfoc_get_failsafe_auto_stop(void);
bool      cmfoc_is_any_axis_active(void);
void      cmfoc_get_telem_state(cmfoc_telem_state_t *out);

/* Build compact JSON payloads for WebSocket / REST */
size_t    cmfoc_build_telem_json(char *buf, size_t cap, int ws_clients, int sta_clients);
size_t    cmfoc_build_hello_json(char *buf, size_t cap, const char *ssid, const char *ip_str, int sta_clients, int tx_qdbm);
size_t    cmfoc_build_line_json(char *buf, size_t cap, const char *line);

#ifdef __cplusplus
}
#endif

#endif /* CMFOC_PROTO_H */
