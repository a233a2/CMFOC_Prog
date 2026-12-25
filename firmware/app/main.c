#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "app_can_bridge.h"
#include "app_cli.h"
#include "app_cli_audio.h"
#include "app_drive.h"
#include "app_runtime.h"
#include "app_supervisor.h"
#include "app_telem.h"
#include "bsp_board.h"
#include "bsp_pwm_adc.h"
#include "bsp_uart.h"
#include "cmfoc_version.h"
#include "enc_as5600.h"
#include "flash_store.h"
#include "foc_feedback.h"
#include "proto_can.h"

/* ==========================================================================
 * CMFOC_Prog1.0 Main Entry & Deterministic Superloop Orchestrator
 * ========================================================================== */

int main(void)
{
    bsp_board_early_init();
    app_runtime_init();
    foc_fb_registry_init();

    can_proto_cfg_t can_cfg;
    proto_can_set_defaults(&can_cfg);
    flash_board_cfg_t board_cfg = { (uint16_t)BSP_PWM_DEFAULT_HZ, (uint16_t)BSP_DEADTIME_DEFAULT_NS };

    g_flash_loaded = flash_store_load(&g_drv[0].foc, &g_board.ax[0],
                                      &g_drv[1].foc, &g_board.ax[1],
                                      &can_cfg, &board_cfg);

    uint32_t reset_flags = 0U;
    if (!bsp_board_clock_and_timers_init(&reset_flags)) {
        app_trip_both(FAULT_CLOCK);
        for (;;) { __WFI(); }
    }
    g_board.reset_flags = reset_flags;

    bsp_pwm_adc_init(app_drive_on_adc_20k, board_cfg.pwm_hz, board_cfg.deadtime_ns);
    bsp_uart_init(BSP_UART_DEFAULT_BAUD);
    proto_uart_set_bin_rx_cb(app_cli_audio_on_bin_frame);
    enc_as5600_init();
    foc_fb_init_hardware_all();
    foc_fb_sync_all_models(0U, &g_drv[0].foc.cfg);
    foc_fb_sync_all_models(1U, &g_drv[1].foc.cfg);
    app_can_bridge_init(&can_cfg);

    if ((reset_flags & RCU_RSTSCK_FWDGTRSTF) != 0U) {
        app_trip_both(FAULT_ADC_TIMEOUT);
    }

    if (!bsp_board_watchdog_init()) {
        app_trip_both(FAULT_ADC_TIMEOUT);
        for (;;) { __WFI(); }
    }

    bsp_pwm_start_interleaved();
    bsp_delay_ms(5U);

    (void)bsp_uart_puts("\r\n" CMFOC_RELEASE_TAG " (" CMFOC_HW_REV_STR ", proto v" CMFOC_PROTO_VER_STR ", 1.5Mbps) Ready\r\n");
    if (g_flash_loaded) {
        char fmsg[128];
        (void)snprintf(fmsg, sizeof(fmsg), "EVENT FLASH_LOADED M1(cal=%u) M2(cal=%u)\r\n",
                       (unsigned)g_board.ax[0].enc_cal, (unsigned)g_board.ax[1].enc_cal);
        (void)bsp_uart_puts(fmsg);
    }

    app_drive_init();
    app_supervisor_init(bsp_millis());

    for (;;) {
        /* 1. 2 kHz dual encoder read + Luenberger observer + outer FOC loops */
        app_drive_poll_2k();

        /* 2. Service CAN0 v1.0 protocol & UART ASCII CLI */
        const uint32_t now_ms = bsp_millis();
        proto_can_poll(now_ms);
        app_cli_poll(now_ms);

        /* 3. Notify async calibration/ID events & pump non-blocking UART dumps */
        app_telem_poll_events();
        app_telem_poll_dumps();

        /* 4. High-rate binary or CSV telemetry stream (up to 1 kHz) */
        app_telem_poll_stream(now_ms);

        /* 5. Optional host keepalive guard */
        app_cli_poll_keepalive(now_ms);

        /* 6. 10 Hz NTC thermal foldback/trip & 500 Hz ISR/power/WDT/LED supervisor */
        app_supervisor_poll(now_ms);
    }
}
