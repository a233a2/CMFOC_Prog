#ifndef APP_CLI_H
#define APP_CLI_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* ==========================================================================
 * CMFOC_Prog1.0 UART ASCII CLI Command Engine & Host Keepalive Guard
 * ========================================================================== */

const char *app_cli_skip_ws(const char *p);
uint32_t    app_cli_parse_axis_mask(const char **pp);
bool        app_cli_check_axis_ready_cal(unsigned axis_idx, char *reply, size_t rsz);

void app_cli_poll(uint32_t now_ms);
void app_cli_poll_keepalive(uint32_t now_ms);

#endif /* APP_CLI_H */
