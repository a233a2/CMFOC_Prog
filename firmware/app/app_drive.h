#ifndef APP_DRIVE_H
#define APP_DRIVE_H

#include "bsp_pwm_adc.h"

/* ==========================================================================
 * CMFOC_Prog1.0 Real-Time Drive Orchestrator (20 kHz ISR + 2 kHz Outer Loop)
 * ========================================================================== */

void app_drive_init(void);
void app_drive_on_adc_20k(unsigned idx, const bsp_adc_sample_t *s);
void app_drive_poll_2k(void);

#endif /* APP_DRIVE_H */
