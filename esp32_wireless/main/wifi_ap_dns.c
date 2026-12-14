#include "wifi_ap_dns.h"

#include <errno.h>
#include <stdio.h>
#include <string.h>

#include "esp_event.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lwip/inet.h"
#include "lwip/sockets.h"

static const char *TAG = "wifi_ap_dns";

static char s_ssid[32] = "CMFOC3-WIFI";
static volatile int s_sta_count = 0;
static volatile int s_tx_power_qdbm = CMFOC_DEFAULT_TX_POWER_QDBM;

static void wifi_event_handler(void *arg, esp_event_base_t event_base, int32_t event_id, void *event_data)
{
    (void)arg;
    if (event_base != WIFI_EVENT) {
        return;
    }
    if (event_id == WIFI_EVENT_AP_STACONNECTED) {
        const wifi_event_ap_staconnected_t *ev = (const wifi_event_ap_staconnected_t *)event_data;
        s_sta_count++;
        ESP_LOGI(TAG, "Phone joined AP: " MACSTR " (AID=%d, sta=%d)",
                 MAC2STR(ev->mac), ev->aid, (int)s_sta_count);
    } else if (event_id == WIFI_EVENT_AP_STADISCONNECTED) {
        const wifi_event_ap_stadisconnected_t *ev = (const wifi_event_ap_stadisconnected_t *)event_data;
        if (s_sta_count > 0) {
            s_sta_count--;
        }
        ESP_LOGI(TAG, "Phone left AP: " MACSTR " (AID=%d, sta=%d)",
                 MAC2STR(ev->mac), ev->aid, (int)s_sta_count);
    }
}

/* Lightweight Captive-Portal DNS server (UDP 53): resolves any A query to 192.168.4.1 */
static void captive_dns_task(void *arg)
{
    (void)arg;
    uint8_t rx[256];
    uint8_t tx[288];

    int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (sock < 0) {
        ESP_LOGE(TAG, "DNS socket create failed (errno=%d)", errno);
        vTaskDelete(NULL);
        return;
    }

    int opt = 1;
    setsockopt(sock, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    struct sockaddr_in bind_addr;
    memset(&bind_addr, 0, sizeof(bind_addr));
    bind_addr.sin_family = AF_INET;
    bind_addr.sin_addr.s_addr = htonl(INADDR_ANY);
    bind_addr.sin_port = htons(53);

    if (bind(sock, (struct sockaddr *)&bind_addr, sizeof(bind_addr)) < 0) {
        ESP_LOGE(TAG, "DNS bind :53 failed (errno=%d)", errno);
        close(sock);
        vTaskDelete(NULL);
        return;
    }

    ESP_LOGI(TAG, "Captive Portal DNS active on UDP:53 -> %s", CMFOC_AP_IP_STR);

    for (;;) {
        struct sockaddr_in client_addr;
        socklen_t client_len = sizeof(client_addr);
        ssize_t len = recvfrom(sock, rx, sizeof(rx), 0, (struct sockaddr *)&client_addr, &client_len);
        if (len < 12) {
            continue;
        }

        /* Skip standard 12-byte header and parse single question */
        uint16_t qdcount = (uint16_t)(((uint16_t)rx[4] << 8U) | rx[5]);
        if (qdcount == 0U) {
            continue;
        }

        ssize_t off = 12;
        while (off < len && rx[off] != 0U) {
            uint8_t label_len = rx[off];
            if ((label_len & 0xC0U) != 0U) {
                off += 2;
                break;
            }
            off += 1 + (ssize_t)label_len;
        }
        if (off < len && rx[off] == 0U) {
            off += 1;
        }
        if (off + 4 > len) {
            continue;
        }

        uint16_t qtype = (uint16_t)(((uint16_t)rx[off] << 8U) | rx[off + 1]);
        uint16_t qclass = (uint16_t)(((uint16_t)rx[off + 2] << 8U) | rx[off + 3]);
        ssize_t qend = off + 4;

        if ((size_t)qend + 16U > sizeof(tx)) {
            continue;
        }

        memcpy(tx, rx, (size_t)qend);
        /* Response flags: QR=1, AA=1, RD copied, RA=0, RCODE=0 */
        tx[2] = (uint8_t)(0x84U | (rx[2] & 0x01U));
        tx[3] = 0x00U;
        tx[4] = 0x00U;
        tx[5] = 0x01U; /* QDCOUNT=1 */
        tx[8] = 0x00U;
        tx[9] = 0x00U;
        tx[10] = 0x00U;
        tx[11] = 0x00U;

        ssize_t out_len = qend;
        if ((qtype == 1U || qtype == 255U) && qclass == 1U) {
            /* Answer Type A = 192.168.4.1 */
            tx[6] = 0x00U;
            tx[7] = 0x01U; /* ANCOUNT=1 */

            tx[out_len++] = 0xC0U; /* Pointer to QNAME at offset 12 */
            tx[out_len++] = 0x0CU;
            tx[out_len++] = 0x00U;
            tx[out_len++] = 0x01U; /* TYPE A */
            tx[out_len++] = 0x00U;
            tx[out_len++] = 0x01U; /* CLASS IN */
            tx[out_len++] = 0x00U;
            tx[out_len++] = 0x00U;
            tx[out_len++] = 0x00U;
            tx[out_len++] = 30U;   /* TTL 30s */
            tx[out_len++] = 0x00U;
            tx[out_len++] = 0x04U; /* RDLENGTH 4 */
            tx[out_len++] = 192U;
            tx[out_len++] = 168U;
            tx[out_len++] = 4U;
            tx[out_len++] = 1U;
        } else {
            /* NOERROR with 0 answers (avoids IPv6 AAAA/HTTPS stall on phones) */
            tx[6] = 0x00U;
            tx[7] = 0x00U;
        }

        sendto(sock, tx, (size_t)out_len, 0, (struct sockaddr *)&client_addr, client_len);
    }
}

esp_err_t wifi_ap_dns_start(void)
{
    esp_netif_t *ap_netif = esp_netif_create_default_wifi_ap();
    if (ap_netif == NULL) {
        return ESP_FAIL;
    }

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    esp_err_t err = esp_wifi_init(&cfg);
    if (err != ESP_OK) {
        return err;
    }

    err = esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL, NULL);
    if (err != ESP_OK) {
        return err;
    }

    uint8_t mac[6] = {0};
    esp_read_mac(mac, ESP_MAC_WIFI_SOFTAP);
    snprintf(s_ssid, sizeof(s_ssid), "CMFOC3-%02X%02X", mac[4], mac[5]);

    wifi_config_t wifi_cfg;
    memset(&wifi_cfg, 0, sizeof(wifi_cfg));
    strncpy((char *)wifi_cfg.ap.ssid, s_ssid, sizeof(wifi_cfg.ap.ssid) - 1U);
    wifi_cfg.ap.ssid_len = (uint8_t)strlen(s_ssid);
    strncpy((char *)wifi_cfg.ap.password, CMFOC_AP_PASSWORD, sizeof(wifi_cfg.ap.password) - 1U);
    wifi_cfg.ap.channel = CMFOC_AP_CHANNEL;
    wifi_cfg.ap.max_connection = CMFOC_AP_MAX_CONN;
    wifi_cfg.ap.authmode = WIFI_AUTH_WPA2_PSK;
    wifi_cfg.ap.pmf_cfg.capable = true;
    wifi_cfg.ap.pmf_cfg.required = false;

    err = esp_wifi_set_mode(WIFI_MODE_AP);
    if (err != ESP_OK) {
        return err;
    }
    err = esp_wifi_set_config(WIFI_IF_AP, &wifi_cfg);
    if (err != ESP_OK) {
        return err;
    }
    /* Force narrow 20 MHz channel (lower RF power & better indoor stability) */
    (void)esp_wifi_set_bandwidth(WIFI_IF_AP, WIFI_BW20);

    err = esp_wifi_start();
    if (err != ESP_OK) {
        return err;
    }
    /* Cap runtime Wi-Fi TX power right after start to protect shared 3.3V LDO */
    (void)wifi_ap_set_tx_power_qdbm(CMFOC_DEFAULT_TX_POWER_QDBM);
    /* Keep Wi-Fi awake for crisp low-latency mobile WebSocket telemetry */
    esp_wifi_set_ps(WIFI_PS_NONE);

    xTaskCreate(captive_dns_task, "captive_dns", 3072, NULL, 4, NULL);

    ESP_LOGI(TAG, "SoftAP UP: SSID=\"%s\" PASS=\"%s\" IP=%s CH=%d BW=HT20 TX=%.2f dBm (q=%d)",
             s_ssid, CMFOC_AP_PASSWORD, CMFOC_AP_IP_STR, CMFOC_AP_CHANNEL,
             s_tx_power_qdbm * 0.25f, (int)s_tx_power_qdbm);
    return ESP_OK;
}

esp_err_t wifi_ap_set_tx_power_qdbm(int8_t qdbm)
{
    if (qdbm < 8) {
        qdbm = 8;
    } else if (qdbm > 80) {
        qdbm = 80;
    }
    esp_err_t err = esp_wifi_set_max_tx_power(qdbm);
    int8_t actual = qdbm;
    if (esp_wifi_get_max_tx_power(&actual) == ESP_OK) {
        s_tx_power_qdbm = (int)actual;
    }
    ESP_LOGI(TAG, "Wi-Fi max TX power: req=%d (%.2f dBm) -> actual=%d (%.2f dBm) [err=%d]",
             (int)qdbm, qdbm * 0.25f, (int)actual, actual * 0.25f, (int)err);
    return err;
}

int wifi_ap_get_tx_power_qdbm(void)
{
    return (int)s_tx_power_qdbm;
}

const char *wifi_ap_get_ssid(void)
{
    return s_ssid;
}

const char *wifi_ap_get_ip(void)
{
    return CMFOC_AP_IP_STR;
}

int wifi_ap_get_sta_count(void)
{
    return (int)s_sta_count;
}
