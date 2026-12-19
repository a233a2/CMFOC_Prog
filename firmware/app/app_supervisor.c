#include "app_supervisor.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#include "app_runtime.h"
#include "bsp_board.h"
#include "bsp_pwm_adc.h"

static uint32_t g_last_temp_ms       = 0U;
static uint32_t g_last_sup_ms        = 0U;
static uint32_t g_total_overpower_ms = 0U;

void app_supervisor_init(uint32_t now_ms)
{
    g_last_temp_ms       = now_ms;
    g_last_sup_ms        = now_ms;
    g_total_overpower_ms = 0U;
}

void app_supervisor_reset_power_timers(void)
{
    g_drv[0].overpower_ms = 0U;
    g_drv[1].overpower_ms = 0U;
    g_total_overpower_ms  = 0U;
}

void app_supervisor_poll(uint32_t now_ms)
{
    /* 10 Hz NTC conversion, smooth thermal foldback (HP mode) & over-temperature protection */
    if ((uint32_t)(now_ms - g_last_temp_ms) >= 100U) {
        g_last_temp_ms = now_ms;
        bsp_temp_update_10hz();
        for (unsigned i = 0U; i < 2U; ++i) {
            const int32_t tc10 = bsp_temp_get_c10(i);
            if (BSP_HP_MODE != 0U) {
                if (tc10 <= BSP_HP_TEMP_DERATE_C10) {
                    g_bsp_thermal_scale[i] = 1.0f;
                } else if (tc10 >= BSP_HP_TEMP_FLOOR_C10) {
                    g_bsp_thermal_scale[i] = 0.40f;
                } else {
                    const float frac = (float)(tc10 - BSP_HP_TEMP_DERATE_C10) /
                                       (float)(BSP_HP_TEMP_FLOOR_C10 - BSP_HP_TEMP_DERATE_C10);
                    g_bsp_thermal_scale[i] = 1.0f - 0.60f * frac;
                }
            } else {
                g_bsp_thermal_scale[i] = 1.0f;
            }
            if ((tc10 > BSP_TEMP_TRIP_C10) && (g_board.ax[i].bridge_on != 0U)) {
                g_drv[i].overtemp_ms += 100U;
                if (g_drv[i].overtemp_ms >= BSP_TEMP_HOLD_MS) {
                    __disable_irq();
                    app_trip_axis(&g_drv[i], FAULT_OVERTEMP);
                    __enable_irq();
                }
            } else {
                g_drv[i].overtemp_ms = 0U;
            }
        }
    }

    /* 500 Hz supervisor: ADC ISR liveness, electrical power guard, hardware watchdog, status LED */
    const uint32_t sup_now = bsp_millis();
    if ((uint32_t)(sup_now - g_last_sup_ms) >= 2U) {
        const uint32_t sup_dt_ms = (uint32_t)(sup_now - g_last_sup_ms);
        g_last_sup_ms = sup_now;
        bool any_active = false;
        bool any_fault  = false;
        for (unsigned i = 0U; i < 2U; ++i) {
            const uint32_t s = g_board.ax[i].samples;
            if ((s == g_drv[i].prev_samples) && (g_board.ax[i].state != AXIS_FAULT)) {
                __disable_irq();
                app_trip_axis(&g_drv[i], FAULT_ADC_TIMEOUT);
                __enable_irq();
            }
            g_drv[i].prev_samples = s;
            if (g_board.ax[i].bridge_on != 0U) {
                any_active = true;
                axis_telem_t snap;
                app_snapshot_axis(i, &snap);
                /* Instantaneous 3-phase electrical power: P = 1.5 * (vd*id + vq*iq) [W] */
                const float p_inst = 1.5e-6f *
                    ((float)snap.vd_mv * (float)snap.id_ma + (float)snap.vq_mv * (float)snap.iq_ma);
                g_drv[i].elec_power_w += 0.04f * (p_inst - g_drv[i].elec_power_w);
                if (fabsf(g_drv[i].elec_power_w) > BSP_HARD_POWER_AXIS_W) {
                    g_drv[i].overpower_ms += sup_dt_ms;
                    if (g_drv[i].overpower_ms >= BSP_OVERPOWER_HOLD_MS) {
                        __disable_irq();
                        app_trip_axis(&g_drv[i], FAULT_OVERPOWER);
                        __enable_irq();
                    }
                } else {
                    g_drv[i].overpower_ms = 0U;
                }
            } else {
                g_drv[i].elec_power_w = 0.0f;
                g_drv[i].overpower_ms = 0U;
            }
            if (g_board.ax[i].state == AXIS_FAULT) { any_fault = true; }
        }
        /* Net bus input power guard (protects F1 10A input fuse; back-to-back regen cancels net draw!) */
        const float p_net_w = g_drv[0].elec_power_w + g_drv[1].elec_power_w;
        if (any_active && (p_net_w > BSP_HARD_POWER_TOTAL_W)) {
            g_total_overpower_ms += sup_dt_ms;
            if (g_total_overpower_ms >= BSP_OVERPOWER_HOLD_MS) {
                g_total_overpower_ms = 0U;
                __disable_irq();
                app_trip_both(FAULT_OVERPOWER);
                __enable_irq();
            }
        } else {
            g_total_overpower_ms = 0U;
        }
        bsp_board_watchdog_feed();

        /* LED2: fault = fast 6 Hz blink; active = solid ON; ready = 1 Hz heartbeat pulse */
        const bool led_on = any_fault
            ? ((sup_now % 160U) < 80U)
            : (any_active || ((sup_now % 1000U) < 60U));
        bsp_led_set(led_on);
    }
}
