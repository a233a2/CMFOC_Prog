#include "web_server.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "cmfoc_proto.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "wifi_ap_dns.h"

static const char *TAG = "web_server";

/* Embedded static assets from esp32_wireless/web/ */
extern const uint8_t index_html_start[] asm("_binary_index_html_start");
extern const uint8_t index_html_end[]   asm("_binary_index_html_end");
extern const uint8_t app_css_start[]    asm("_binary_app_css_start");
extern const uint8_t app_css_end[]      asm("_binary_app_css_end");
extern const uint8_t app_js_start[]     asm("_binary_app_js_start");
extern const uint8_t app_js_end[]       asm("_binary_app_js_end");

static httpd_handle_t s_server = NULL;
static volatile int   s_ws_count = 0;

typedef struct {
    size_t len;
    char   data[];
} ws_bcast_msg_t;

static int count_ws_clients_excluding(int exclude_fd)
{
    if (s_server == NULL) {
        return 0;
    }
    int fds[CONFIG_LWIP_MAX_SOCKETS];
    size_t nfds = sizeof(fds) / sizeof(fds[0]);
    if (httpd_get_client_list(s_server, &nfds, fds) != ESP_OK) {
        return 0;
    }
    int ws_n = 0;
    for (size_t i = 0; i < nfds; ++i) {
        if (fds[i] == exclude_fd) {
            continue;
        }
        if (httpd_ws_get_fd_info(s_server, fds[i]) == HTTPD_WS_CLIENT_WEBSOCKET) {
            ws_n++;
        }
    }
    return ws_n;
}

static void ws_send_hello_work(void *arg)
{
    int fd = (int)(intptr_t)arg;
    if (s_server == NULL || httpd_ws_get_fd_info(s_server, fd) != HTTPD_WS_CLIENT_WEBSOCKET) {
        return;
    }
    char *hello = (char *)malloc(4096);
    if (hello == NULL) {
        return;
    }
    size_t hlen = cmfoc_build_hello_json(hello, 4096, wifi_ap_get_ssid(),
                                         wifi_ap_get_ip(), wifi_ap_get_sta_count(),
                                         wifi_ap_get_tx_power_qdbm());
    if (hlen > 0U) {
        httpd_ws_frame_t frame;
        memset(&frame, 0, sizeof(frame));
        frame.type = HTTPD_WS_TYPE_TEXT;
        frame.payload = (uint8_t *)hello;
        frame.len = hlen;
        httpd_ws_send_frame_async(s_server, fd, &frame);
    }
    free(hello);
}

static void ws_broadcast_work(void *arg)
{
    ws_bcast_msg_t *msg = (ws_bcast_msg_t *)arg;
    if (msg == NULL) {
        return;
    }
    if (s_server == NULL) {
        free(msg);
        return;
    }

    int fds[CONFIG_LWIP_MAX_SOCKETS];
    size_t nfds = sizeof(fds) / sizeof(fds[0]);
    if (httpd_get_client_list(s_server, &nfds, fds) == ESP_OK) {
        httpd_ws_frame_t frame;
        memset(&frame, 0, sizeof(frame));
        frame.type = HTTPD_WS_TYPE_TEXT;
        frame.payload = (uint8_t *)msg->data;
        frame.len = msg->len;

        int ws_n = 0;
        for (size_t i = 0; i < nfds; ++i) {
            if (httpd_ws_get_fd_info(s_server, fds[i]) == HTTPD_WS_CLIENT_WEBSOCKET) {
                ws_n++;
                esp_err_t e = httpd_ws_send_frame_async(s_server, fds[i], &frame);
                if (e != ESP_OK) {
                    ESP_LOGD(TAG, "WS async send fd=%d failed (%d)", fds[i], (int)e);
                }
            }
        }
        s_ws_count = ws_n;
        cmfoc_notify_ws_clients(ws_n);
    }
    free(msg);
}

static void queue_ws_broadcast(const char *json, size_t len)
{
    if (s_server == NULL || json == NULL || len == 0U) {
        return;
    }
    if (s_ws_count <= 0) {
        return;
    }
    ws_bcast_msg_t *msg = (ws_bcast_msg_t *)malloc(sizeof(ws_bcast_msg_t) + len + 1U);
    if (msg == NULL) {
        return;
    }
    msg->len = len;
    memcpy(msg->data, json, len);
    msg->data[len] = '\0';

    if (httpd_queue_work(s_server, ws_broadcast_work, msg) != ESP_OK) {
        free(msg);
    }
}

void web_server_broadcast_ascii(const char *line)
{
    if (line == NULL || s_server == NULL || s_ws_count <= 0) {
        return;
    }
    char buf[576];
    size_t len = cmfoc_build_line_json(buf, sizeof(buf), line);
    if (len > 0U) {
        queue_ws_broadcast(buf, len);
    }
}

int web_server_get_ws_count(void)
{
    return (int)s_ws_count;
}

/* Minimal JSON string field extractor: finds `"key":"value"` into out */
static bool extract_json_string(const char *json, const char *key, char *out, size_t cap)
{
    char pat[32];
    snprintf(pat, sizeof(pat), "\"%s\"", key);
    const char *p = strstr(json, pat);
    if (p == NULL) {
        return false;
    }
    p += strlen(pat);
    while (*p == ' ' || *p == '\t' || *p == ':') {
        ++p;
    }
    if (*p != '"') {
        return false;
    }
    ++p;
    size_t j = 0U;
    while (*p != '\0' && *p != '"' && j + 1U < cap) {
        if (*p == '\\' && p[1] != '\0') {
            ++p;
        }
        out[j++] = *p++;
    }
    out[j] = '\0';
    return j > 0U;
}

/* ------------------ Static Asset & Captive Portal Handlers ------------------ */

static esp_err_t index_get_handler(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, (const char *)index_html_start,
                           (ssize_t)(index_html_end - index_html_start));
}

static esp_err_t send_cmd_batch(const char *cmd_str)
{
    if (cmd_str == NULL || cmd_str[0] == '\0') {
        return ESP_ERR_INVALID_ARG;
    }
    char copy[256];
    strncpy(copy, cmd_str, sizeof(copy) - 1U);
    copy[sizeof(copy) - 1U] = '\0';

    esp_err_t last_err = ESP_OK;
    char *saveptr = NULL;
    char *tok = strtok_r(copy, ";\r\n", &saveptr);
    int idx = 0;
    while (tok != NULL) {
        while (*tok == ' ' || *tok == '\t') {
            ++tok;
        }
        if (*tok != '\0') {
            if (idx > 0) {
                vTaskDelay(pdMS_TO_TICKS(8));
            }
            last_err = cmfoc_send_cmd(tok);
            idx++;
        }
        tok = strtok_r(NULL, ";\r\n", &saveptr);
    }
    return (idx > 0) ? last_err : ESP_ERR_INVALID_ARG;
}

static esp_err_t css_get_handler(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/css; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, (const char *)app_css_start,
                           (ssize_t)(app_css_end - app_css_start));
}

static esp_err_t js_get_handler(httpd_req_t *req)
{
    httpd_resp_set_type(req, "application/javascript; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, (const char *)app_js_start,
                           (ssize_t)(app_js_end - app_js_start));
}

static esp_err_t captive_redirect_handler(httpd_req_t *req)
{
    httpd_resp_set_status(req, "302 Found");
    httpd_resp_set_hdr(req, "Location", "http://192.168.4.1/");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, "Redirecting to CMFOC3 WebUI", HTTPD_RESP_USE_STRLEN);
}

static esp_err_t http_404_error_handler(httpd_req_t *req, httpd_err_code_t err)
{
    (void)err;
    if (strncmp(req->uri, "/api/", 5) == 0) {
        httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "API not found");
        return ESP_FAIL;
    }
    return captive_redirect_handler(req);
}

/* ----------------------------- REST API Handlers ---------------------------- */

static esp_err_t api_status_handler(httpd_req_t *req)
{
    char *buf = (char *)malloc(5120);
    char *telem = (char *)malloc(768);
    char *hello = (char *)malloc(4096);
    if (buf == NULL || telem == NULL || hello == NULL) {
        free(buf);
        free(telem);
        free(hello);
        return httpd_resp_send_500(req);
    }
    (void)cmfoc_build_telem_json(telem, 768, (int)s_ws_count, wifi_ap_get_sta_count());
    (void)cmfoc_build_hello_json(hello, 4096, wifi_ap_get_ssid(),
                                 wifi_ap_get_ip(), wifi_ap_get_sta_count(),
                                 wifi_ap_get_tx_power_qdbm());
    int n = snprintf(buf, 5120, "{\"hello\":%s,\"telem\":%s}", hello, telem);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    esp_err_t res = httpd_resp_send(req, buf, n);
    free(hello);
    free(telem);
    free(buf);
    return res;
}

static esp_err_t api_stop_handler(httpd_req_t *req)
{
    cmfoc_emergency_stop("http_api_stop");
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, "{\"ok\":true,\"action\":\"STOP ALL\"}");
}

static esp_err_t api_cmd_handler(httpd_req_t *req)
{
    char body[256];
    int total = req->content_len;
    if (total <= 0 || total >= (int)sizeof(body)) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid command length");
        return ESP_FAIL;
    }
    int r = httpd_req_recv(req, body, (size_t)total);
    if (r <= 0) {
        return ESP_FAIL;
    }
    body[r] = '\0';

    char cmd[224];
    if (!extract_json_string(body, "cmd", cmd, sizeof(cmd))) {
        strncpy(cmd, body, sizeof(cmd) - 1U);
        cmd[sizeof(cmd) - 1U] = '\0';
    }
    ESP_LOGI(TAG, "API CMD: %s", cmd);
    esp_err_t err = send_cmd_batch(cmd);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    if (err != ESP_OK) {
        return httpd_resp_sendstr(req, "{\"ok\":false}");
    }
    return httpd_resp_sendstr(req, "{\"ok\":true}");
}

static esp_err_t api_failsafe_handler(httpd_req_t *req)
{
    char body[64];
    int total = req->content_len;
    if (total <= 0 || total >= (int)sizeof(body)) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid body");
        return ESP_FAIL;
    }
    int r = httpd_req_recv(req, body, (size_t)total);
    if (r <= 0) {
        return ESP_FAIL;
    }
    body[r] = '\0';
    bool en = (strstr(body, "0") == NULL && strstr(body, "false") == NULL);
    cmfoc_set_failsafe_auto_stop(en);
    ESP_LOGI(TAG, "API failsafe auto-stop set to %s", en ? "ON" : "OFF");
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_sendstr(req, en ? "{\"ok\":true,\"fs\":1}" : "{\"ok\":true,\"fs\":0}");
}

/* ----------------------------- WebSocket Handler ---------------------------- */

static esp_err_t ws_handler(httpd_req_t *req)
{
    if (req->method == HTTP_GET) {
        int fd = httpd_req_to_sockfd(req);
        int ws_n = count_ws_clients_excluding(-1);
        if (ws_n < 1) {
            ws_n = 1;
        }
        s_ws_count = ws_n;
        cmfoc_notify_ws_clients(ws_n);
        ESP_LOGI(TAG, "WS client connected (fd=%d, total=%d)", fd, ws_n);

        /* Queue hello bundle right after HTTP 101 handshake completes */
        httpd_queue_work(s_server, ws_send_hello_work, (void *)(intptr_t)fd);
        return ESP_OK;
    }

    httpd_ws_frame_t ws_pkt;
    memset(&ws_pkt, 0, sizeof(ws_pkt));
    ws_pkt.type = HTTPD_WS_TYPE_TEXT;
    esp_err_t ret = httpd_ws_recv_frame(req, &ws_pkt, 0);
    if (ret != ESP_OK) {
        return ret;
    }
    if (ws_pkt.len == 0U || ws_pkt.len > 384U) {
        return ESP_OK;
    }

    char payload[392];
    ws_pkt.payload = (uint8_t *)payload;
    ret = httpd_ws_recv_frame(req, &ws_pkt, ws_pkt.len);
    if (ret != ESP_OK) {
        return ret;
    }
    payload[ws_pkt.len] = '\0';
    ESP_LOGI(TAG, "WS RX (%u B): %s", (unsigned)ws_pkt.len, payload);

    if (ws_pkt.type == HTTPD_WS_TYPE_CLOSE) {
        int fd = httpd_req_to_sockfd(req);
        int ws_n = count_ws_clients_excluding(fd);
        s_ws_count = ws_n;
        cmfoc_notify_ws_clients(ws_n);
        return ESP_OK;
    }

    char msg_type[32] = {0};
    char cmd_str[224] = {0};

    if (extract_json_string(payload, "type", msg_type, sizeof(msg_type))) {
        if (strcmp(msg_type, "stop") == 0) {
            cmfoc_emergency_stop("ws_stop");
        } else if (strcmp(msg_type, "cmd") == 0) {
            if (extract_json_string(payload, "cmd", cmd_str, sizeof(cmd_str))) {
                send_cmd_batch(cmd_str);
            }
        } else if (strcmp(msg_type, "hello") == 0) {
            int fd = httpd_req_to_sockfd(req);
            int ws_n = count_ws_clients_excluding(-1);
            if (ws_n < 1) {
                ws_n = 1;
            }
            s_ws_count = ws_n;
            cmfoc_notify_ws_clients(ws_n);
            ESP_LOGI(TAG, "WS client ready (fd=%d, total=%d)", fd, ws_n);
            httpd_queue_work(s_server, ws_send_hello_work, (void *)(intptr_t)fd);
        } else if (strcmp(msg_type, "sync") == 0) {
            cmfoc_request_sync();
        } else if (strcmp(msg_type, "failsafe") == 0) {
            bool en = (strstr(payload, "\"en\":0") == NULL && strstr(payload, "\"en\":false") == NULL);
            cmfoc_set_failsafe_auto_stop(en);
            ESP_LOGI(TAG, "WS failsafe auto-stop set to %s", en ? "ON" : "OFF");
        } else if (strcmp(msg_type, "ping") == 0) {
            const char *pong = "{\"type\":\"pong\"}";
            httpd_ws_frame_t rframe;
            memset(&rframe, 0, sizeof(rframe));
            rframe.type = HTTPD_WS_TYPE_TEXT;
            rframe.payload = (uint8_t *)pong;
            rframe.len = strlen(pong);
            httpd_ws_send_frame(req, &rframe);
        }
    } else if (payload[0] != '{') {
        send_cmd_batch(payload);
    }

    return ESP_OK;
}

static void ws_close_cb(httpd_handle_t hd, int sockfd)
{
    (void)hd;
    int ws_n = count_ws_clients_excluding(sockfd);
    close(sockfd);
    if (ws_n != s_ws_count) {
        ESP_LOGI(TAG, "Session closed (fd=%d, ws_remaining=%d)", sockfd, ws_n);
    }
    s_ws_count = ws_n;
    cmfoc_notify_ws_clients(ws_n);
}

/* Periodic telemetry push task (15 Hz when WS clients are connected) */
static void telem_push_task(void *arg)
{
    (void)arg;
    char json[700];

    for (;;) {
        if (s_server != NULL && s_ws_count > 0) {
            size_t len = cmfoc_build_telem_json(json, sizeof(json), (int)s_ws_count, wifi_ap_get_sta_count());
            if (len > 0U) {
                queue_ws_broadcast(json, len);
            }
            vTaskDelay(pdMS_TO_TICKS(66)); /* ~15 Hz smooth mobile UI & scope */
        } else {
            /* Keep ws count accurate even when idle */
            int ws_n = count_ws_clients_excluding(-1);
            s_ws_count = ws_n;
            cmfoc_notify_ws_clients(ws_n);
            vTaskDelay(pdMS_TO_TICKS(250));
        }
    }
}

esp_err_t web_server_start(void)
{
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.max_uri_handlers = 20;
    config.max_open_sockets = 7;
    config.lru_purge_enable = true;
    config.stack_size = 8192;
    config.close_fn = ws_close_cb;

    esp_err_t err = httpd_start(&s_server, &config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "httpd_start failed (%d)", (int)err);
        return err;
    }

    const httpd_uri_t uris[] = {
        { .uri = "/",                    .method = HTTP_GET,  .handler = index_get_handler },
        { .uri = "/index.html",          .method = HTTP_GET,  .handler = index_get_handler },
        { .uri = "/app.css",             .method = HTTP_GET,  .handler = css_get_handler },
        { .uri = "/app.js",              .method = HTTP_GET,  .handler = js_get_handler },
        { .uri = "/ws",                  .method = HTTP_GET,  .handler = ws_handler, .is_websocket = true },
        { .uri = "/api/status",          .method = HTTP_GET,  .handler = api_status_handler },
        { .uri = "/api/stop",            .method = HTTP_POST, .handler = api_stop_handler },
        { .uri = "/api/cmd",             .method = HTTP_POST, .handler = api_cmd_handler },
        { .uri = "/api/failsafe",        .method = HTTP_POST, .handler = api_failsafe_handler },
        /* Captive portal probe endpoints (Android / iOS / Windows) */
        { .uri = "/generate_204",        .method = HTTP_GET,  .handler = captive_redirect_handler },
        { .uri = "/gen_204",             .method = HTTP_GET,  .handler = captive_redirect_handler },
        { .uri = "/hotspot-detect.html", .method = HTTP_GET,  .handler = captive_redirect_handler },
        { .uri = "/connecttest.txt",     .method = HTTP_GET,  .handler = captive_redirect_handler },
        { .uri = "/ncsi.txt",            .method = HTTP_GET,  .handler = captive_redirect_handler },
        { .uri = "/canonical.html",      .method = HTTP_GET,  .handler = captive_redirect_handler },
    };

    for (size_t i = 0; i < sizeof(uris) / sizeof(uris[0]); ++i) {
        httpd_register_uri_handler(s_server, &uris[i]);
    }
    httpd_register_err_handler(s_server, HTTPD_404_NOT_FOUND, http_404_error_handler);

    xTaskCreate(telem_push_task, "ws_telem_push", 5120, NULL, 7, NULL);

    ESP_LOGI(TAG, "HTTP+WS server UP on http://%s/ (index=%uB css=%uB js=%uB)",
             wifi_ap_get_ip(),
             (unsigned)(index_html_end - index_html_start),
             (unsigned)(app_css_end - app_css_start),
             (unsigned)(app_js_end - app_js_start));
    return ESP_OK;
}
