#ifndef WIFI_AP_DNS_H
#define WIFI_AP_DNS_H

#include <stdint.h>

#include "esp_err.h"
#include "sdkconfig.h"

#ifdef __cplusplus
extern "C" {
#endif

#define CMFOC_AP_PASSWORD      "12345678"
#define CMFOC_AP_CHANNEL       6
#define CMFOC_AP_MAX_CONN      4
#define CMFOC_AP_IP_STR        "192.168.4.1"

/* Wi-Fi max TX power in 0.25 dBm steps (range 8..80 => 2.0..20.0 dBm).
 * On ESP32-C3 R02 (powered by CMFOC shared 3.3V LDO), default to 34 (8.5 dBm, ~7 mW)
 * to keep RF TX current peaks low and prevent 3.3V droop / AMS1117 overheating. */
#if CONFIG_IDF_TARGET_ESP32C3
#define CMFOC_DEFAULT_TX_POWER_QDBM  34
#else
#define CMFOC_DEFAULT_TX_POWER_QDBM  52
#endif

esp_err_t   wifi_ap_dns_start(void);
esp_err_t   wifi_ap_set_tx_power_qdbm(int8_t qdbm);
int         wifi_ap_get_tx_power_qdbm(void);
const char *wifi_ap_get_ssid(void);
const char *wifi_ap_get_ip(void);
int         wifi_ap_get_sta_count(void);

#ifdef __cplusplus
}
#endif

#endif /* WIFI_AP_DNS_H */
