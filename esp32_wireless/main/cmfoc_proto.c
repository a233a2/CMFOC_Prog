#include "cmfoc_proto.h"

#include <ctype.h>
#include <stdio.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_idf_version.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

static const char *TAG = "cmfoc_proto";

#define CMFOC_RX_BUF_SIZE      4096
#define CMFOC_TX_BUF_SIZE      1024
#define CMFOC_ASCII_LINE_MAX   448
#define CMFOC_LOG_RING_SIZE    16
#define CMFOC_LINK_TIMEOUT_MS  2500
#define CMFOC_FAILSAFE_MS      2000

typedef enum {
    PARSE_IDLE = 0,
    PARSE_SYNC1,
    PARSE_HDR_VER,
    PARSE_HDR_TYPE,
    PARSE_HDR_LEN,
    PARSE_BODY
} parse_state_t;

typedef struct {
    SemaphoreHandle_t     lock;
    SemaphoreHandle_t     tx_lock;
    cmfoc_ascii_cb_t      ascii_cb;

    bool                  link_ok;
    bool                  handshake_done;
    bool                  telem_valid;
    bool                  failsafe_enabled;
    int                   ws_clients;
    int64_t               ws_zero_since_ms;
    bool                  failsafe_fired;

    int64_t               last_rx_ms;
    int64_t               last_telem_ms;
    uint32_t              rx_bytes;
    uint32_t              rx_frames;
    uint32_t              rx_lines;
    uint32_t              crc_errors;
    uint32_t              tx_cmds;
    uint32_t              actual_baud;
    bool                  pins_swapped;

    cmfoc_telem_payload_t telem;
    char                  version[192];
    char                  board[320];
    char                  pwmcfg[224];
    char                  hpmode[320];
    char                  params_m1[420];
    char                  params_m2[420];
    char                  comp_m1[256];
    char                  comp_m2[256];
    char                  status_m1[256];
    char                  status_m2[256];

    char                  log_ring[CMFOC_LOG_RING_SIZE][192];
    uint32_t              log_head;
    uint32_t              log_count;
} proto_ctx_t;

static proto_ctx_t s_ctx;

static inline int64_t now_ms(void)
{
    return esp_timer_get_time() / 1000LL;
}

uint16_t cmfoc_crc16_ccitt(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFFU;
    for (size_t i = 0; i < len; ++i) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8U);
        for (int b = 0; b < 8; ++b) {
            if ((crc & 0x8000U) != 0U) {
                crc = (uint16_t)((crc << 1U) ^ 0x1021U);
            } else {
                crc = (uint16_t)(crc << 1U);
            }
        }
    }
    return crc;
}

static size_t json_escape_append(char *dst, size_t cap, size_t pos, const char *src)
{
    if (pos >= cap) {
        return pos;
    }
    for (const unsigned char *p = (const unsigned char *)src; *p != '\0' && (pos + 2) < cap; ++p) {
        unsigned char c = *p;
        if (c == '"' || c == '\\') {
            if ((pos + 3) >= cap) {
                break;
            }
            dst[pos++] = '\\';
            dst[pos++] = (char)c;
        } else if (c >= 0x20U && c <= 0x7EU) {
            dst[pos++] = (char)c;
        } else if (c == '\t') {
            dst[pos++] = ' ';
        }
    }
    dst[pos] = '\0';
    return pos;
}

static bool is_axis_active_locked(void)
{
    if (!s_ctx.telem_valid || !s_ctx.link_ok) {
        return false;
    }
    for (int i = 0; i < 2; ++i) {
        uint8_t st = s_ctx.telem.ax[i].state;
        /* 2=BOOT, 3=ENC_CAL, 4=RUN, 6=COG_CAL, 7=FRIC_CAL, 8=DT_CAL, 9=STEP_CAP, 10=MOTOR_ID */
        if (st == 2U || st == 3U || st == 4U || (st >= 6U && st <= 10U)) {
            return true;
        }
    }
    return false;
}

static void record_ascii_line(const char *line)
{
    if (line[0] == '\0') {
        return;
    }
    const int64_t t_ms = now_ms();

    xSemaphoreTake(s_ctx.lock, portMAX_DELAY);
    s_ctx.last_rx_ms = t_ms;
    s_ctx.link_ok = true;
    s_ctx.rx_lines++;

    if (strncmp(line, "VERSION ", 8) == 0 || strncmp(line, "PONG ", 5) == 0) {
        if (strncmp(line, "VERSION ", 8) == 0 || s_ctx.version[0] == '\0') {
            strncpy(s_ctx.version, line, sizeof(s_ctx.version) - 1U);
            s_ctx.version[sizeof(s_ctx.version) - 1U] = '\0';
        }
    } else if (strncmp(line, "BOARD ", 6) == 0) {
        strncpy(s_ctx.board, line, sizeof(s_ctx.board) - 1U);
        s_ctx.board[sizeof(s_ctx.board) - 1U] = '\0';
    } else if (strncmp(line, "PWMCFG ", 7) == 0 || strncmp(line, "OK PWMCFG ", 10) == 0) {
        strncpy(s_ctx.pwmcfg, line, sizeof(s_ctx.pwmcfg) - 1U);
        s_ctx.pwmcfg[sizeof(s_ctx.pwmcfg) - 1U] = '\0';
    } else if (strncmp(line, "HPMODE ", 7) == 0 || strncmp(line, "OK HPMODE ", 10) == 0) {
        strncpy(s_ctx.hpmode, line, sizeof(s_ctx.hpmode) - 1U);
        s_ctx.hpmode[sizeof(s_ctx.hpmode) - 1U] = '\0';
    } else if (strncmp(line, "PARAMS M1 ", 10) == 0) {
        strncpy(s_ctx.params_m1, line, sizeof(s_ctx.params_m1) - 1U);
        s_ctx.params_m1[sizeof(s_ctx.params_m1) - 1U] = '\0';
    } else if (strncmp(line, "PARAMS M2 ", 10) == 0) {
        strncpy(s_ctx.params_m2, line, sizeof(s_ctx.params_m2) - 1U);
        s_ctx.params_m2[sizeof(s_ctx.params_m2) - 1U] = '\0';
    } else if (strncmp(line, "COMP M1 ", 8) == 0) {
        strncpy(s_ctx.comp_m1, line, sizeof(s_ctx.comp_m1) - 1U);
        s_ctx.comp_m1[sizeof(s_ctx.comp_m1) - 1U] = '\0';
    } else if (strncmp(line, "COMP M2 ", 8) == 0) {
        strncpy(s_ctx.comp_m2, line, sizeof(s_ctx.comp_m2) - 1U);
        s_ctx.comp_m2[sizeof(s_ctx.comp_m2) - 1U] = '\0';
    } else if (strncmp(line, "M1 ", 3) == 0) {
        strncpy(s_ctx.status_m1, line, sizeof(s_ctx.status_m1) - 1U);
        s_ctx.status_m1[sizeof(s_ctx.status_m1) - 1U] = '\0';
    } else if (strncmp(line, "M2 ", 3) == 0) {
        strncpy(s_ctx.status_m2, line, sizeof(s_ctx.status_m2) - 1U);
        s_ctx.status_m2[sizeof(s_ctx.status_m2) - 1U] = '\0';
    }

    strncpy(s_ctx.log_ring[s_ctx.log_head], line, sizeof(s_ctx.log_ring[0]) - 1U);
    s_ctx.log_ring[s_ctx.log_head][sizeof(s_ctx.log_ring[0]) - 1U] = '\0';
    s_ctx.log_head = (s_ctx.log_head + 1U) % CMFOC_LOG_RING_SIZE;
    if (s_ctx.log_count < CMFOC_LOG_RING_SIZE) {
        s_ctx.log_count++;
    }
    cmfoc_ascii_cb_t cb = s_ctx.ascii_cb;
    xSemaphoreGive(s_ctx.lock);

    /* Log important non-bulk ASCII replies to UART0 for PC monitoring */
    if (strncmp(line, "STEPDATA ", 9) != 0 && strncmp(line, "COGLUT ", 7) != 0) {
        ESP_LOGI(TAG, "RX< %s", line);
    }

    if (cb != NULL) {
        cb(line);
    }
}

static void handle_binary_frame(const uint8_t *frame_buf, size_t payload_len, uint8_t ftype)
{
    /* frame_buf[0..2] = ver, type, len; frame_buf[3..3+payload_len-1] = payload;
       frame_buf[3+payload_len..4+payload_len] = crc16 little-endian */
    const uint16_t rx_crc = (uint16_t)frame_buf[3U + payload_len] |
                            ((uint16_t)frame_buf[4U + payload_len] << 8U);
    const uint16_t calc_crc = cmfoc_crc16_ccitt(frame_buf, 3U + payload_len);

    if (rx_crc != calc_crc) {
        xSemaphoreTake(s_ctx.lock, portMAX_DELAY);
        s_ctx.crc_errors++;
        xSemaphoreGive(s_ctx.lock);
        return;
    }

    if (ftype == CMFOC_TYPE_TELEM_DUAL && payload_len == CMFOC_TELEM_PAYLOAD_LEN) {
        const int64_t t_ms = now_ms();
        xSemaphoreTake(s_ctx.lock, portMAX_DELAY);
        memcpy(&s_ctx.telem, &frame_buf[3], sizeof(cmfoc_telem_payload_t));
        s_ctx.telem_valid = true;
        s_ctx.link_ok = true;
        s_ctx.last_rx_ms = t_ms;
        s_ctx.last_telem_ms = t_ms;
        s_ctx.rx_frames++;
        xSemaphoreGive(s_ctx.lock);
    }
}

static void uart_rx_task(void *arg)
{
    (void)arg;
    uint8_t rx_chunk[256];
    uint8_t bin_buf[3U + CMFOC_TELEM_PAYLOAD_LEN + 2U];
    char    ascii_buf[CMFOC_ASCII_LINE_MAX];
    size_t  ascii_len = 0;

    parse_state_t st = PARSE_IDLE;
    uint8_t fver = 0;
    uint8_t ftype = 0;
    uint8_t flen = 0;
    size_t  body_idx = 0;
    size_t  body_need = 0;

    for (;;) {
        int n = uart_read_bytes(CMFOC_UART_PORT, rx_chunk, sizeof(rx_chunk), pdMS_TO_TICKS(15));
        if (n <= 0) {
            continue;
        }
        bool need_hex = false;
        const int64_t t_now = now_ms();
        static int64_t s_last_hex_ms = 0;
        xSemaphoreTake(s_ctx.lock, portMAX_DELAY);
        s_ctx.rx_bytes += (uint32_t)n;
        if (!s_ctx.link_ok && (t_now - s_last_hex_ms) >= 800) {
            s_last_hex_ms = t_now;
            need_hex = true;
        }
        xSemaphoreGive(s_ctx.lock);
        if (need_hex) {
            int dump_n = (n > 32) ? 32 : n;
            ESP_LOGW(TAG, "RAW RX (%d B while unlinked):", n);
            ESP_LOG_BUFFER_HEXDUMP(TAG, rx_chunk, (uint16_t)dump_n, ESP_LOG_WARN);
        }

        for (int i = 0; i < n; ++i) {
            uint8_t b = rx_chunk[i];

            switch (st) {
            case PARSE_IDLE:
                if (b == CMFOC_SYNC_0) {
                    st = PARSE_SYNC1;
                } else if (b == '\r' || b == '\n') {
                    if (ascii_len > 0U) {
                        ascii_buf[ascii_len] = '\0';
                        record_ascii_line(ascii_buf);
                        ascii_len = 0U;
                    }
                } else if ((b >= 0x20U && b <= 0x7EU) || b == '\t') {
                    if (ascii_len + 1U < sizeof(ascii_buf)) {
                        ascii_buf[ascii_len++] = (char)b;
                    } else {
                        ascii_len = 0U;
                    }
                }
                break;

            case PARSE_SYNC1:
                if (b == CMFOC_SYNC_1) {
                    st = PARSE_HDR_VER;
                } else if (b == CMFOC_SYNC_0) {
                    st = PARSE_SYNC1;
                } else {
                    st = PARSE_IDLE;
                    if ((b >= 0x20U && b <= 0x7EU) && ascii_len + 1U < sizeof(ascii_buf)) {
                        ascii_buf[ascii_len++] = (char)b;
                    }
                }
                break;

            case PARSE_HDR_VER:
                fver = b;
                if (fver == CMFOC_PROTO_VER) {
                    bin_buf[0] = fver;
                    st = PARSE_HDR_TYPE;
                } else {
                    st = PARSE_IDLE;
                }
                break;

            case PARSE_HDR_TYPE:
                ftype = b;
                bin_buf[1] = ftype;
                st = PARSE_HDR_LEN;
                break;

            case PARSE_HDR_LEN:
                flen = b;
                if (flen == CMFOC_TELEM_PAYLOAD_LEN && ftype == CMFOC_TYPE_TELEM_DUAL) {
                    bin_buf[2] = flen;
                    body_idx = 0U;
                    body_need = (size_t)flen + 2U; /* payload + crc16 */
                    st = PARSE_BODY;
                } else {
                    st = PARSE_IDLE;
                }
                break;

            case PARSE_BODY:
                bin_buf[3U + body_idx++] = b;
                if (body_idx >= body_need) {
                    handle_binary_frame(bin_buf, flen, ftype);
                    st = PARSE_IDLE;
                }
                break;
            }
        }
    }
}

static void run_initial_handshake(void)
{
    char telem_cmd[32];
    snprintf(telem_cmd, sizeof(telem_cmd), "TELEM BIN %d", CMFOC_TELEM_RATE_HZ);

    const char *cmds[] = {
        "VERSION",
        "BOARD",
        "PWMCFG",
        "HPMODE",
        "STATUS",
        "PARAMS ALL",
        "COMP ALL",
        telem_cmd
    };
    for (size_t i = 0; i < sizeof(cmds) / sizeof(cmds[0]); ++i) {
        cmfoc_send_cmd(cmds[i]);
        vTaskDelay(pdMS_TO_TICKS(45));
    }
}

static void link_monitor_task(void *arg)
{
    (void)arg;
    vTaskDelay(pdMS_TO_TICKS(350));

    int64_t last_probe_ms = 0;

    for (;;) {
        const int64_t t_ms = now_ms();
        bool need_probe = false;
        bool need_handshake = false;
        bool need_failsafe_stop = false;

        xSemaphoreTake(s_ctx.lock, portMAX_DELAY);
        if (s_ctx.link_ok && (t_ms - s_ctx.last_rx_ms) > CMFOC_LINK_TIMEOUT_MS) {
            s_ctx.link_ok = false;
            s_ctx.handshake_done = false;
            ESP_LOGW(TAG, "CMFOC %s link timeout (> %d ms), probing...", CMFOC_UART_LABEL, CMFOC_LINK_TIMEOUT_MS);
        }

        if (!s_ctx.link_ok) {
            if ((t_ms - last_probe_ms) >= 1800) {
                need_probe = true;
                last_probe_ms = t_ms;
            }
        } else if (!s_ctx.handshake_done) {
            s_ctx.handshake_done = true;
            need_handshake = true;
        }

        /* Wireless disconnect failsafe: if all phones disconnect while a motor is active */
        if (s_ctx.failsafe_enabled && s_ctx.ws_clients == 0 && s_ctx.ws_zero_since_ms > 0) {
            if (!s_ctx.failsafe_fired && (t_ms - s_ctx.ws_zero_since_ms) >= CMFOC_FAILSAFE_MS) {
                if (is_axis_active_locked()) {
                    s_ctx.failsafe_fired = true;
                    need_failsafe_stop = true;
                } else {
                    s_ctx.ws_zero_since_ms = 0;
                }
            }
        }
        xSemaphoreGive(s_ctx.lock);

        if (need_probe) {
            cmfoc_send_cmd("PING");
        }
        if (need_handshake) {
            ESP_LOGI(TAG, "CMFOC %s link detected! Running parameter & telemetry sync...", CMFOC_UART_LABEL);
            run_initial_handshake();
        }
        if (need_failsafe_stop) {
            cmfoc_emergency_stop("ws_client_disconnect");
        }

        vTaskDelay(pdMS_TO_TICKS(150));
    }
}

static void probe_uart_pins(void)
{
    const int pins[2] = { CMFOC_UART_RX_GPIO, CMFOC_UART_TX_GPIO };
    int pd[2] = {0, 0};
    int pu[2] = {0, 0};

    for (int i = 0; i < 2; ++i) {
        gpio_reset_pin(pins[i]);
        gpio_set_direction(pins[i], GPIO_MODE_INPUT);
        gpio_set_pull_mode(pins[i], GPIO_PULLDOWN_ONLY);
    }
    vTaskDelay(pdMS_TO_TICKS(5));
    for (int i = 0; i < 2; ++i) {
        pd[i] = gpio_get_level(pins[i]);
        gpio_set_pull_mode(pins[i], GPIO_PULLUP_ONLY);
    }
    vTaskDelay(pdMS_TO_TICKS(5));
    for (int i = 0; i < 2; ++i) {
        pu[i] = gpio_get_level(pins[i]);
    }
    ESP_LOGI(TAG, "PIN PROBE: GPIO%d(pd=%d,pu=%d) GPIO%d(pd=%d,pu=%d) [pd=1 means actively driven HIGH by peer TX]",
             pins[0], pd[0], pu[0], pins[1], pd[1], pu[1]);
}

esp_err_t cmfoc_proto_init(cmfoc_ascii_cb_t ascii_cb)
{
    memset(&s_ctx, 0, sizeof(s_ctx));
    s_ctx.lock = xSemaphoreCreateMutex();
    s_ctx.tx_lock = xSemaphoreCreateMutex();
    s_ctx.ascii_cb = ascii_cb;
    s_ctx.failsafe_enabled = true;

    if (s_ctx.lock == NULL || s_ctx.tx_lock == NULL) {
        return ESP_ERR_NO_MEM;
    }

    probe_uart_pins();

    const uart_config_t cfg = {
        .baud_rate = CMFOC_UART_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .rx_flow_ctrl_thresh = 0,
        .source_clk = UART_SCLK_DEFAULT,
    };

    esp_err_t err = uart_driver_install(CMFOC_UART_PORT, CMFOC_RX_BUF_SIZE, CMFOC_TX_BUF_SIZE, 0, NULL, 0);
    if (err != ESP_OK) {
        return err;
    }
    err = uart_param_config(CMFOC_UART_PORT, &cfg);
    if (err != ESP_OK) {
        return err;
    }
    gpio_reset_pin(CMFOC_UART_RX_GPIO);
    gpio_reset_pin(CMFOC_UART_TX_GPIO);
    err = uart_set_pin(CMFOC_UART_PORT, CMFOC_UART_TX_GPIO, CMFOC_UART_RX_GPIO,
                       UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (err != ESP_OK) {
        return err;
    }
    uint32_t actual_baud = 0;
    uart_get_baudrate(CMFOC_UART_PORT, &actual_baud);
    s_ctx.actual_baud = actual_baud;
    s_ctx.pins_swapped = false;
    uart_flush_input(CMFOC_UART_PORT);

    xTaskCreate(uart_rx_task, "cmfoc_uart_rx", 5120, NULL, 12, NULL);
    xTaskCreate(link_monitor_task, "cmfoc_link", 4096, NULL, 6, NULL);

    ESP_LOGI(TAG, "%s ready: RX=GPIO%d TX=GPIO%d @ %lu bps (req=%d)",
             CMFOC_UART_LABEL, CMFOC_UART_RX_GPIO, CMFOC_UART_TX_GPIO, (unsigned long)actual_baud, CMFOC_UART_BAUD);
    return ESP_OK;
}

esp_err_t cmfoc_proto_set_pin_swap(bool swap)
{
    const int tx_pin = swap ? CMFOC_UART_RX_GPIO : CMFOC_UART_TX_GPIO;
    const int rx_pin = swap ? CMFOC_UART_TX_GPIO : CMFOC_UART_RX_GPIO;
    gpio_reset_pin(CMFOC_UART_RX_GPIO);
    gpio_reset_pin(CMFOC_UART_TX_GPIO);
    esp_err_t err = uart_set_pin(CMFOC_UART_PORT, tx_pin, rx_pin,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (err == ESP_OK) {
        vTaskDelay(pdMS_TO_TICKS(5));
        uart_flush_input(CMFOC_UART_PORT);
        xSemaphoreTake(s_ctx.lock, portMAX_DELAY);
        s_ctx.pins_swapped = swap;
        s_ctx.link_ok = false;
        s_ctx.handshake_done = false;
        xSemaphoreGive(s_ctx.lock);
        ESP_LOGW(TAG, "%s pins %s: RX=GPIO%d TX=GPIO%d",
                 CMFOC_UART_LABEL, swap ? "SWAPPED" : "NORMAL", rx_pin, tx_pin);
    }
    return err;
}

esp_err_t cmfoc_send_cmd(const char *cmd)
{
    if (cmd == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    char clean[224];
    size_t j = 0U;
    for (size_t i = 0; cmd[i] != '\0' && j + 3U < sizeof(clean); ++i) {
        unsigned char c = (unsigned char)cmd[i];
        if (c == '\r' || c == '\n') {
            break;
        }
        if (c >= 0x20U && c <= 0x7EU) {
            clean[j++] = (char)c;
        }
    }
    while (j > 0U && clean[j - 1U] == ' ') {
        --j;
    }
    if (j == 0U) {
        return ESP_ERR_INVALID_ARG;
    }
    clean[j] = '\0';

    /* Suppress noisy high-rate PING logs when link is disconnected */
    if (strcmp(clean, "PING") != 0) {
        ESP_LOGI(TAG, "TX> %s", clean);
    }

    clean[j++] = '\r';
    clean[j++] = '\n';

    xSemaphoreTake(s_ctx.tx_lock, portMAX_DELAY);
    int written = uart_write_bytes(CMFOC_UART_PORT, clean, j);
    xSemaphoreGive(s_ctx.tx_lock);

    if (written < 0) {
        return ESP_FAIL;
    }

    xSemaphoreTake(s_ctx.lock, portMAX_DELAY);
    s_ctx.tx_cmds++;
    xSemaphoreGive(s_ctx.lock);
    return ESP_OK;
}

void cmfoc_emergency_stop(const char *reason)
{
    ESP_LOGW(TAG, "EMERGENCY STOP ALL triggered (reason=%s)", reason ? reason : "unknown");
    cmfoc_send_cmd("STOP ALL");
    vTaskDelay(pdMS_TO_TICKS(10));
    cmfoc_send_cmd("STOP ALL");
}

void cmfoc_request_sync(void)
{
    char telem_cmd[32];
    snprintf(telem_cmd, sizeof(telem_cmd), "TELEM BIN %d", CMFOC_TELEM_RATE_HZ);
    cmfoc_send_cmd("VERSION");
    vTaskDelay(pdMS_TO_TICKS(25));
    cmfoc_send_cmd("BOARD");
    vTaskDelay(pdMS_TO_TICKS(25));
    cmfoc_send_cmd("PWMCFG");
    vTaskDelay(pdMS_TO_TICKS(25));
    cmfoc_send_cmd("HPMODE");
    vTaskDelay(pdMS_TO_TICKS(25));
    cmfoc_send_cmd("STATUS");
    vTaskDelay(pdMS_TO_TICKS(25));
    cmfoc_send_cmd("PARAMS ALL");
    vTaskDelay(pdMS_TO_TICKS(25));
    cmfoc_send_cmd("COMP ALL");
    vTaskDelay(pdMS_TO_TICKS(25));
    cmfoc_send_cmd(telem_cmd);
}

void cmfoc_notify_ws_clients(int active_ws_clients)
{
    xSemaphoreTake(s_ctx.lock, portMAX_DELAY);
    int prev = s_ctx.ws_clients;
    s_ctx.ws_clients = active_ws_clients;
    if (active_ws_clients > 0) {
        s_ctx.ws_zero_since_ms = 0;
        s_ctx.failsafe_fired = false;
    } else if (prev > 0 && active_ws_clients == 0) {
        s_ctx.ws_zero_since_ms = now_ms();
        s_ctx.failsafe_fired = false;
    }
    xSemaphoreGive(s_ctx.lock);
}

void cmfoc_set_failsafe_auto_stop(bool enabled)
{
    xSemaphoreTake(s_ctx.lock, portMAX_DELAY);
    s_ctx.failsafe_enabled = enabled;
    xSemaphoreGive(s_ctx.lock);
}

bool cmfoc_get_failsafe_auto_stop(void)
{
    xSemaphoreTake(s_ctx.lock, portMAX_DELAY);
    bool en = s_ctx.failsafe_enabled;
    xSemaphoreGive(s_ctx.lock);
    return en;
}

bool cmfoc_is_any_axis_active(void)
{
    xSemaphoreTake(s_ctx.lock, portMAX_DELAY);
    bool active = is_axis_active_locked();
    xSemaphoreGive(s_ctx.lock);
    return active;
}

void cmfoc_get_telem_state(cmfoc_telem_state_t *out)
{
    if (out == NULL) {
        return;
    }
    const int64_t t_ms = now_ms();
    xSemaphoreTake(s_ctx.lock, portMAX_DELAY);
    out->link_ok = s_ctx.link_ok;
    out->telem_valid = s_ctx.telem_valid;
    out->rx_bytes = s_ctx.rx_bytes;
    out->rx_frames = s_ctx.rx_frames;
    out->rx_lines = s_ctx.rx_lines;
    out->crc_errors = s_ctx.crc_errors;
    out->tx_cmds = s_ctx.tx_cmds;
    out->last_telem_age_ms = (s_ctx.last_telem_ms > 0) ? (uint32_t)(t_ms - s_ctx.last_telem_ms) : 99999U;
    out->actual_baud = s_ctx.actual_baud;
    out->pins_swapped = s_ctx.pins_swapped;
    out->telem = s_ctx.telem;
    xSemaphoreGive(s_ctx.lock);
}

size_t cmfoc_build_telem_json(char *buf, size_t cap, int ws_clients, int sta_clients)
{
    cmfoc_telem_state_t s;
    cmfoc_get_telem_state(&s);
    const cmfoc_telem_payload_t *p = &s.telem;
    const cmfoc_axis_telem_t *a0 = &p->ax[0];
    const cmfoc_axis_telem_t *a1 = &p->ax[1];

    int n = snprintf(
        buf, cap,
        "{\"type\":\"telem\",\"link\":%d,\"valid\":%d,\"age\":%lu,\"rx\":%lu,\"err\":%lu,"
        "\"ws\":%d,\"sta\":%d,\"fs\":%d,"
        "\"seq\":%lu,\"up\":%lu,\"vbus\":%u,\"t1\":%d,\"t2\":%d,\"bf\":%u,\"ax\":["
        "{\"st\":%u,\"flt\":%u,\"m\":%u,\"f\":%u,\"enc\":%u,\"du\":%u,"
        "\"id\":%d,\"iq\":%d,\"iqr\":%d,\"vd\":%d,\"vq\":%d,\"pk\":%u,"
        "\"rpm\":%ld,\"rpmr\":%ld,\"pos\":%ld,\"posr\":%ld,\"isr\":%u,\"th\":%d},"
        "{\"st\":%u,\"flt\":%u,\"m\":%u,\"f\":%u,\"enc\":%u,\"du\":%u,"
        "\"id\":%d,\"iq\":%d,\"iqr\":%d,\"vd\":%d,\"vq\":%d,\"pk\":%u,"
        "\"rpm\":%ld,\"rpmr\":%ld,\"pos\":%ld,\"posr\":%ld,\"isr\":%u,\"th\":%d}]}",
        s.link_ok ? 1 : 0,
        s.telem_valid ? 1 : 0,
        (unsigned long)s.last_telem_age_ms,
        (unsigned long)s.rx_frames,
        (unsigned long)s.crc_errors,
        ws_clients,
        sta_clients,
        cmfoc_get_failsafe_auto_stop() ? 1 : 0,
        (unsigned long)p->seq,
        (unsigned long)p->uptime_ms,
        (unsigned)p->vbus_mv,
        (int)p->t1_c10,
        (int)p->t2_c10,
        (unsigned)p->board_flags,
        (unsigned)a0->state, (unsigned)a0->fault, (unsigned)a0->mode, (unsigned)a0->flags,
        (unsigned)a0->enc_raw, (unsigned)a0->duty_pm,
        (int)a0->id_ma, (int)a0->iq_ma, (int)a0->iq_ref_ma,
        (int)a0->vd_mv, (int)a0->vq_mv, (unsigned)a0->peak_ma,
        (long)a0->rpm_c10, (long)a0->rpm_ref_c10,
        (long)a0->pos_cdeg, (long)a0->pos_ref_cdeg,
        (unsigned)a0->isr_us_c10, (int)a0->theta_e_mrad,
        (unsigned)a1->state, (unsigned)a1->fault, (unsigned)a1->mode, (unsigned)a1->flags,
        (unsigned)a1->enc_raw, (unsigned)a1->duty_pm,
        (int)a1->id_ma, (int)a1->iq_ma, (int)a1->iq_ref_ma,
        (int)a1->vd_mv, (int)a1->vq_mv, (unsigned)a1->peak_ma,
        (long)a1->rpm_c10, (long)a1->rpm_ref_c10,
        (long)a1->pos_cdeg, (long)a1->pos_ref_cdeg,
        (unsigned)a1->isr_us_c10, (int)a1->theta_e_mrad);

    if (n < 0) {
        return 0U;
    }
    return ((size_t)n < cap) ? (size_t)n : (cap - 1U);
}

size_t cmfoc_build_hello_json(char *buf, size_t cap, const char *ssid, const char *ip_str, int sta_clients, int tx_qdbm)
{
    xSemaphoreTake(s_ctx.lock, portMAX_DELAY);

    size_t pos = 0U;
    int w = snprintf(buf, cap,
                     "{\"type\":\"hello\",\"esp_fw\":\"%s\",\"idf\":\"%s\","
                     "\"ssid\":\"%s\",\"ip\":\"%s\",\"uart\":\"%s RX%d/TX%d %lu bps\","
                     "\"tx_dbm\":%.2f,\"link\":%d,\"sta\":%d,\"fs\":%d",
                     CMFOC_ESP_FW_VER,
                     esp_get_idf_version(),
                     ssid ? ssid : "",
                     ip_str ? ip_str : "192.168.4.1",
                     CMFOC_UART_LABEL,
                     s_ctx.pins_swapped ? CMFOC_UART_TX_GPIO : CMFOC_UART_RX_GPIO,
                     s_ctx.pins_swapped ? CMFOC_UART_RX_GPIO : CMFOC_UART_TX_GPIO,
                     (unsigned long)s_ctx.actual_baud,
                     tx_qdbm * 0.25f,
                     s_ctx.link_ok ? 1 : 0,
                     sta_clients,
                     s_ctx.failsafe_enabled ? 1 : 0);
    if (w < 0 || (size_t)w >= cap) {
        xSemaphoreGive(s_ctx.lock);
        return 0U;
    }
    pos = (size_t)w;

    const struct {
        const char *key;
        const char *val;
    } fields[] = {
        { "version",   s_ctx.version },
        { "board",     s_ctx.board },
        { "pwmcfg",    s_ctx.pwmcfg },
        { "hpmode",    s_ctx.hpmode },
        { "params_m1", s_ctx.params_m1 },
        { "params_m2", s_ctx.params_m2 },
        { "comp_m1",   s_ctx.comp_m1 },
        { "comp_m2",   s_ctx.comp_m2 },
        { "status_m1", s_ctx.status_m1 },
        { "status_m2", s_ctx.status_m2 },
    };

    for (size_t i = 0; i < sizeof(fields) / sizeof(fields[0]); ++i) {
        int k = snprintf(buf + pos, cap - pos, ",\"%s\":\"", fields[i].key);
        if (k < 0 || pos + (size_t)k >= cap) {
            break;
        }
        pos += (size_t)k;
        pos = json_escape_append(buf, cap, pos, fields[i].val);
        if (pos + 2U < cap) {
            buf[pos++] = '"';
            buf[pos] = '\0';
        }
    }

    int arr_k = snprintf(buf + pos, cap - pos, ",\"logs\":[");
    if (arr_k > 0 && pos + (size_t)arr_k < cap) {
        pos += (size_t)arr_k;
        uint32_t cnt = s_ctx.log_count;
        uint32_t start = (s_ctx.log_head + CMFOC_LOG_RING_SIZE - cnt) % CMFOC_LOG_RING_SIZE;
        for (uint32_t i = 0; i < cnt; ++i) {
            const char *line = s_ctx.log_ring[(start + i) % CMFOC_LOG_RING_SIZE];
            if (pos + 8U >= cap) {
                break;
            }
            if (i > 0U) {
                buf[pos++] = ',';
            }
            buf[pos++] = '"';
            pos = json_escape_append(buf, cap, pos, line);
            if (pos + 4U < cap) {
                buf[pos++] = '"';
                buf[pos] = '\0';
            }
        }
        if (pos + 3U < cap) {
            buf[pos++] = ']';
            buf[pos++] = '}';
            buf[pos] = '\0';
        }
    }

    xSemaphoreGive(s_ctx.lock);
    return pos;
}

size_t cmfoc_build_line_json(char *buf, size_t cap, const char *line)
{
    if (cap < 24U) {
        return 0U;
    }
    size_t pos = (size_t)snprintf(buf, cap, "{\"type\":\"line\",\"text\":\"");
    pos = json_escape_append(buf, cap, pos, line ? line : "");
    if (pos + 3U < cap) {
        buf[pos++] = '"';
        buf[pos++] = '}';
        buf[pos] = '\0';
    }
    return pos;
}
