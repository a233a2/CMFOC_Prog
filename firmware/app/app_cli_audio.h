#ifndef APP_CLI_AUDIO_H
#define APP_CLI_AUDIO_H

#include <stdbool.h>
#include <stdint.h>

/* ==========================================================================
 * CMFOC Motor Audio / Singing CLI & Binary Stream Handler
 * - ASCII CLI: AUDIO START | STOP | VOL | TONE | DEMO | STATUS
 * - Binary RX: 0x10 (PCM u-law stream), 0x11 (Polyphonic Synth frame)
 * ========================================================================== */

bool app_cli_audio_try_handle(const char *s);
void app_cli_audio_on_bin_frame(uint8_t type, const uint8_t *payload, uint8_t len);

#endif /* APP_CLI_AUDIO_H */
