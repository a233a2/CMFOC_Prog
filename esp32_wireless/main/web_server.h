#ifndef WEB_SERVER_H
#define WEB_SERVER_H

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

esp_err_t web_server_start(void);
void      web_server_broadcast_ascii(const char *line);
int       web_server_get_ws_count(void);

#ifdef __cplusplus
}
#endif

#endif /* WEB_SERVER_H */
