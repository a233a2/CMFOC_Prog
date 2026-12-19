#ifndef APP_SUPERVISOR_H
#define APP_SUPERVISOR_H

#include <stdint.h>

/* ==========================================================================
 * CMFOC_Prog1.0 System Supervisor (10 Hz Thermal + 500 Hz Power/WDT/LED)
 * ========================================================================== */

void app_supervisor_init(uint32_t now_ms);
void app_supervisor_reset_power_timers(void);
void app_supervisor_poll(uint32_t now_ms);

#endif /* APP_SUPERVISOR_H */
