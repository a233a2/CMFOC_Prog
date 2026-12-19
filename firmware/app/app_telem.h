#ifndef APP_TELEM_H
#define APP_TELEM_H

#include <stddef.h>
#include <stdint.h>

#include "proto_uart.h"

/* ==========================================================================
 * CMFOC_Prog1.0 Telemetry Stream, Async Event Reporter & Non-Blocking Dumps
 * ========================================================================== */

void app_telem_set_mode(telem_mode_t mode, uint32_t hz);
void app_telem_start_cog_dump(uint8_t axis_idx);
void app_telem_start_step_dump(void);

void app_telem_format_motor_id_done(unsigned axis_idx, char *buf, size_t sz);

void app_telem_poll_events(void);
void app_telem_poll_dumps(void);
void app_telem_poll_stream(uint32_t now_ms);

#endif /* APP_TELEM_H */
