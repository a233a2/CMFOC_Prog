#ifndef WIFI_AP_DNS_H
#define WIFI_AP_DNS_H

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define CMFOC_AP_PASSWORD      "12345678"
#define CMFOC_AP_CHANNEL       6
#define CMFOC_AP_MAX_CONN      4
#define CMFOC_AP_IP_STR        "192.168.4.1"

esp_err_t   wifi_ap_dns_start(void);
const char *wifi_ap_get_ssid(void);
const char *wifi_ap_get_ip(void);
int         wifi_ap_get_sta_count(void);

#ifdef __cplusplus
}
#endif

#endif /* WIFI_AP_DNS_H */
