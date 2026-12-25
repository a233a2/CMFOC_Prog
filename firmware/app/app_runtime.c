#include "app_runtime.h"

#include "bsp_pwm_adc.h"
#include "foc_audio.h"
#include "foc_axis.h"
#include "foc_stepcap.h"

volatile board_runtime_t g_board = {
    .magic = BOARD_TELEM_MAGIC,
    .vbus_min_mv = { UINT32_MAX, UINT32_MAX },
    .ax = {
        { .min_write_ticks = UINT32_MAX },
        { .min_write_ticks = UINT32_MAX }
    }
};

drive_axis_t g_drv[2] = {
    { .idx = 0U, .lo_u = 4095U, .lo_v = 4095U },
    { .idx = 1U, .lo_u = 4095U, .lo_v = 4095U }
};

bool g_flash_loaded = false;

void app_runtime_init(void)
{
    foc_axis_init(&g_drv[0].foc, 0U);
    foc_axis_init(&g_drv[1].foc, 1U);
    foc_stepcap_reset();
    foc_audio_init();
}

void app_axis_bridge_off(drive_axis_t *d)
{
    bsp_bridge_disable(d->idx);
    g_board.ax[d->idx].bridge_on = 0U;
}

void app_trip_axis(drive_axis_t *d, axis_fault_t reason)
{
    app_axis_bridge_off(d);
    foc_audio_on_stop_axis((uint8_t)d->idx);
    g_board.ax[d->idx].fault = (uint32_t)reason;
    g_board.ax[d->idx].state = AXIS_FAULT;
    d->pending               = PENDING_NONE;
    d->overpower_ms          = 0U;
    d->elec_power_w          = 0.0f;

    /* High-Power Mode dual-axis fault interlock (critical for back-to-back dyno safety):
     * if one axis faults under high load, immediately disarm the peer axis too. */
    if (BSP_HP_MODE != 0U) {
        drive_axis_t *peer = &g_drv[1U - d->idx];
        volatile axis_telem_t *pt = &g_board.ax[peer->idx];
        if ((pt->bridge_on != 0U) ||
            ((pt->state != AXIS_READY) && (pt->state != AXIS_FAULT) && (pt->state != AXIS_CALIBRATE_ADC))) {
            app_axis_bridge_off(peer);
            pt->state          = AXIS_READY;
            pt->id_ma          = 0;
            pt->iq_ma          = 0;
            pt->iq_ref_ma      = 0;
            pt->vd_mv          = 0;
            pt->vq_mv          = 0;
            pt->duty_spread_pm = 0U;
            peer->pending      = PENDING_NONE;
            peer->overpower_ms = 0U;
            peer->elec_power_w = 0.0f;
        }
    }
}

void app_trip_both(axis_fault_t reason)
{
    app_trip_axis(&g_drv[0], reason);
    app_trip_axis(&g_drv[1], reason);
}

bool app_any_bridge_active(void)
{
    for (unsigned i = 0U; i < 2U; ++i) {
        const uint32_t st = g_board.ax[i].state;
        if ((g_board.ax[i].bridge_on != 0U) ||
            (st == AXIS_BOOTSTRAP) || (st == AXIS_ENC_CAL) ||
            (st == AXIS_COG_CAL)   || (st == AXIS_FRIC_CAL) ||
            (st == AXIS_DT_CAL)    || (st == AXIS_STEP_CAP) ||
            (st == AXIS_MOTOR_ID)  || (st == AXIS_AUDIO)) {
            return true;
        }
    }
    return false;
}

void app_snapshot_axis(unsigned idx, axis_telem_t *out)
{
    uint32_t s0, s1;
    unsigned tries = 0U;
    do {
        s0 = g_board.ax[idx].samples;
        __DMB();
        *out = g_board.ax[idx];
        __DMB();
        s1 = g_board.ax[idx].samples;
    } while ((s0 != s1) && (++tries < 4U));
}

void app_sync_prev_samples(void)
{
    g_drv[0].prev_samples = g_board.ax[0].samples - 1U;
    g_drv[1].prev_samples = g_board.ax[1].samples - 1U;
}

static void fatal_cpu_fault(void)
{
    __disable_irq();
    bsp_bridge_disable_all();
    bsp_motor_gpios_safe_off();
    app_trip_both(FAULT_TIMING);
    for (;;) { __WFI(); }
}

void NMI_Handler(void)        { fatal_cpu_fault(); }
void HardFault_Handler(void)  { fatal_cpu_fault(); }
void MemManage_Handler(void)  { fatal_cpu_fault(); }
void BusFault_Handler(void)   { fatal_cpu_fault(); }
void UsageFault_Handler(void) { fatal_cpu_fault(); }
