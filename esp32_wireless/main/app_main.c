#include <stdio.h>
#include <string.h>

#include "cmfoc_proto.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_event.h"
#include "esp_idf_version.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"
#include "web_server.h"
#include "wifi_ap_dns.h"

static const char *TAG = "cmfoc_app";

static const char *state_name(uint8_t s)
{
    static const char *k[] = {
        "CAL_ADC", "READY", "BOOT", "ENC_CAL", "RUN",
        "FAULT", "COG_CAL", "FRIC_CAL", "DT_CAL", "STEP_CAP"
    };
    return (s < sizeof(k) / sizeof(k[0])) ? k[s] : "?";
}

static const char *fault_name(uint8_t f)
{
    static const char *k[] = {
        "NONE", "CLOCK", "ADC_OFF", "ADC_TO", "TIMING", "BUS_RNG",
        "BKIN", "OCP", "OVT", "ENC_LOSS", "ENC_CAL", "OVERSPD", "SMO_LCK"
    };
    return (f < sizeof(k) / sizeof(k[0])) ? k[f] : "?";
}

static void on_cmfoc_ascii(const char *line)
{
    web_server_broadcast_ascii(line);
}

static void print_health_line(void)
{
    cmfoc_telem_state_t s;
    cmfoc_get_telem_state(&s);

    if (s.link_ok && s.telem_valid) {
        ESP_LOGI(TAG,
                 "[HEALTH] LINK=OK rxB=%lu frm=%lu err=%lu sta=%d ws=%d | Vbus=%.2fV T=%.1f/%.1fC | "
                 "M1:%s(%s) %.1frpm iq=%dmA | M2:%s(%s) %.1frpm iq=%dmA",
                 (unsigned long)s.rx_bytes,
                 (unsigned long)s.rx_frames,
                 (unsigned long)s.crc_errors,
                 wifi_ap_get_sta_count(),
                 web_server_get_ws_count(),
                 s.telem.vbus_mv * 0.001f,
                 s.telem.t1_c10 * 0.1f,
                 s.telem.t2_c10 * 0.1f,
                 state_name(s.telem.ax[0].state), fault_name(s.telem.ax[0].fault),
                 s.telem.ax[0].rpm_c10 * 0.1f, (int)s.telem.ax[0].iq_ma,
                 state_name(s.telem.ax[1].state), fault_name(s.telem.ax[1].fault),
                 s.telem.ax[1].rpm_c10 * 0.1f, (int)s.telem.ax[1].iq_ma);
    } else if (s.link_ok) {
        ESP_LOGI(TAG, "[HEALTH] LINK=ASCII_OK rxB=%lu lines=%lu frm=%lu sta=%d ws=%d (awaiting binary telem)",
                 (unsigned long)s.rx_bytes, (unsigned long)s.rx_lines, (unsigned long)s.rx_frames,
                 wifi_ap_get_sta_count(), web_server_get_ws_count());
    } else {
        ESP_LOGW(TAG, "[HEALTH] LINK=WAIT rxB=%lu tx=%lu baud=%lu swap=%d sta=%d ws=%d | Check CMFOC power & TX/RX cross",
                 (unsigned long)s.rx_bytes, (unsigned long)s.tx_cmds, (unsigned long)s.actual_baud,
                 s.pins_swapped ? 1 : 0, wifi_ap_get_sta_count(), web_server_get_ws_count());
    }
}

static void scan_safe_gpios(void)
{
    static const int pins[] = {
        4, 5, 13, 14, 15, 16, 17, 18, 19, 21, 22, 23, 25, 26, 27, 32, 33, 34, 35
    };
    ESP_LOGI(TAG, "=== ESP32 GPIO LEVEL SCAN (pd=1 => externally driven HIGH, e.g. peer TX) ===");
    for (size_t i = 0; i < sizeof(pins) / sizeof(pins[0]); ++i) {
        int p = pins[i];
        if (p == CMFOC_UART_RX_GPIO || p == CMFOC_UART_TX_GPIO) {
            continue;
        }
        gpio_reset_pin(p);
        gpio_set_direction(p, GPIO_MODE_INPUT);
        if (p < 34) {
            gpio_set_pull_mode(p, GPIO_PULLDOWN_ONLY);
        }
        vTaskDelay(pdMS_TO_TICKS(2));
        int pd = gpio_get_level(p);
        int pu = pd;
        if (p < 34) {
            gpio_set_pull_mode(p, GPIO_PULLUP_ONLY);
            vTaskDelay(pdMS_TO_TICKS(2));
            pu = gpio_get_level(p);
            gpio_set_pull_mode(p, GPIO_FLOATING);
        }
        if (pd == 1 || pu == 0) {
            ESP_LOGW(TAG, "  GPIO%02d: pd=%d pu=%d  <-- ACTIVE SIGNAL / LOAD DETECTED", p, pd, pu);
        }
    }
    ESP_LOGI(TAG, "=== GPIO SCAN DONE (silent pins were floating: pd=0, pu=1) ===");
}

/* Optional PC developer console on UART0 (CP2102): INFO / STOP / SYNC / SCAN / CM <cmd> */
static void uart0_dev_console_task(void *arg)
{
    (void)arg;
    uart_driver_install(UART_NUM_0, 512, 0, 0, NULL, 0);

    char line[192];
    size_t len = 0;
    uint8_t ch = 0;

    for (;;) {
        int n = uart_read_bytes(UART_NUM_0, &ch, 1, pdMS_TO_TICKS(100));
        if (n <= 0) {
            continue;
        }
        if (ch == '\r' || ch == '\n') {
            if (len == 0U) {
                continue;
            }
            line[len] = '\0';
            len = 0U;

            if (strcmp(line, "INFO") == 0 || strcmp(line, "info") == 0) {
                ESP_LOGI(TAG, "AP SSID=\"%s\" PASS=\"%s\" URL=http://%s/",
                         wifi_ap_get_ssid(), CMFOC_AP_PASSWORD, wifi_ap_get_ip());
                print_health_line();
            } else if (strcmp(line, "STOP") == 0 || strcmp(line, "stop") == 0) {
                cmfoc_emergency_stop("uart0_console");
            } else if (strcmp(line, "SYNC") == 0 || strcmp(line, "sync") == 0) {
                cmfoc_request_sync();
            } else if (strcmp(line, "SWAP") == 0 || strcmp(line, "swap") == 0) {
                cmfoc_telem_state_t st;
                cmfoc_get_telem_state(&st);
                cmfoc_proto_set_pin_swap(!st.pins_swapped);
                cmfoc_send_cmd("PING");
            } else if (strcmp(line, "SCAN") == 0 || strcmp(line, "scan") == 0) {
                scan_safe_gpios();
            } else if (strncmp(line, "CM ", 3) == 0 || strncmp(line, "cm ", 3) == 0) {
                cmfoc_send_cmd(line + 3);
            } else {
                ESP_LOGI(TAG, "Dev console commands: INFO | SYNC | SWAP | SCAN | STOP | CM <cmfoc_cli_cmd>");
            }
        } else if (ch >= 0x20U && ch <= 0x7EU && len + 1U < sizeof(line)) {
            line[len++] = (char)ch;
        }
    }
}

void app_main(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    ESP_LOGI(TAG, "============================================================");
    ESP_LOGI(TAG, "  CMFOC 3 Wireless Debug Bridge (ESP32-WROOM-32)");
    ESP_LOGI(TAG, "  ESP-IDF: %s | UART2: RX=GPIO%d TX=GPIO%d @ %d bps",
             esp_get_idf_version(), CMFOC_UART_RX_GPIO, CMFOC_UART_TX_GPIO, CMFOC_UART_BAUD);
    ESP_LOGI(TAG, "============================================================");

    ESP_ERROR_CHECK(cmfoc_proto_init(on_cmfoc_ascii));
    ESP_ERROR_CHECK(wifi_ap_dns_start());
    ESP_ERROR_CHECK(web_server_start());

    ESP_LOGI(TAG, "READY! Connect phone Wi-Fi to SSID=\"%s\" (pass=\"%s\")",
             wifi_ap_get_ssid(), CMFOC_AP_PASSWORD);
    ESP_LOGI(TAG, "Open browser -> http://%s/ (offline, zero internet required)",
             wifi_ap_get_ip());
    ESP_LOGI(TAG, "PC UART0 dev commands: INFO | SYNC | SWAP | STOP | CM <cmd>");

    xTaskCreatePinnedToCore(uart0_dev_console_task, "uart0_dev", 4096, NULL, 3, NULL, 0);

    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(5000));
        print_health_line();
    }
}
