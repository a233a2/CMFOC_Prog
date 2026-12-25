#include "app_drive.h"

#include <stdbool.h>
#include <stdint.h>

#include "app_runtime.h"
#include "bsp_board.h"
#include "enc_abz.h"
#include "enc_as5600.h"
#include "enc_spi.h"
#include "foc_audio.h"
#include "foc_axis.h"
#include "foc_comp.h"
#include "foc_feedback.h"
#include "foc_math.h"
#include "foc_stepcap.h"
#include "sensor_iface.h"

static uint32_t g_last_enc_t1 = 0U;

static void reset_adc_cal(drive_axis_t *d)
{
    d->stable_ticks = 0U;
    d->cal_count    = 0U;
    d->sum_u        = 0U;
    d->sum_v        = 0U;
    d->lo_u         = 4095U;
    d->lo_v         = 4095U;
    d->hi_u         = 0U;
    d->hi_v         = 0U;
    d->overtemp_ms  = 0U;
    g_board.ax[d->idx].fault = FAULT_NONE;
    g_board.ax[d->idx].state = AXIS_CALIBRATE_ADC;
}

static void step_adc_cal(drive_axis_t *d, uint32_t u, uint32_t v)
{
    d->sum_u += u;
    d->sum_v += v;
    if (u < d->lo_u) { d->lo_u = u; }
    if (v < d->lo_v) { d->lo_v = v; }
    if (u > d->hi_u) { d->hi_u = u; }
    if (v > d->hi_v) { d->hi_v = v; }
    if (++d->cal_count != BSP_OFFSET_SAMPLES) { return; }

    volatile axis_telem_t *t = &g_board.ax[d->idx];
    t->zero_u = (d->sum_u + BSP_OFFSET_SAMPLES / 2U) / BSP_OFFSET_SAMPLES;
    t->zero_v = (d->sum_v + BSP_OFFSET_SAMPLES / 2U) / BSP_OFFSET_SAMPLES;
    if ((d->lo_u < 1850U) || (d->hi_u > 2250U) ||
        (d->lo_v < 1850U) || (d->hi_v > 2250U) ||
        ((d->hi_u - d->lo_u) > 45U) || ((d->hi_v - d->lo_v) > 45U)) {
        app_trip_axis(d, FAULT_ADC_OFFSET);
    } else {
        t->state = AXIS_READY;
    }
}

static void begin_bootstrap(drive_axis_t *d, uint32_t target_state)
{
    volatile axis_telem_t *t = &g_board.ax[d->idx];
    const int32_t du = (int32_t)t->raw_u - (int32_t)t->zero_u;
    const int32_t dv = (int32_t)t->raw_v - (int32_t)t->zero_v;
    if ((du < -35) || (du > 35) || (dv < -35) || (dv > 35)) {
        app_trip_axis(d, FAULT_ADC_OFFSET);
        return;
    }
    if (bsp_temp_get_c10(d->idx) > BSP_TEMP_TRIP_C10) {
        app_trip_axis(d, FAULT_OVERTEMP);
        return;
    }

    app_axis_bridge_off(d);
    bsp_bridge_set_zero_duties(d->idx);
    bsp_bridge_brk_flag_clear(d->idx);

    t->peak_ma                  = 0U;
    t->min_write_ticks          = UINT32_MAX;
    g_board.vbus_min_mv[d->idx] = UINT32_MAX;
    g_board.vbus_max_mv[d->idx] = 0U;
    g_board.trip_bus_mv[d->idx] = 0U;
    d->bus_fault_streak         = 0U;
    d->bootstrap_ticks          = 0U;
    d->next_state               = target_state;
    if (target_state == AXIS_ENC_CAL) {
        foc_axis_start_align(&d->foc);
    } else if (target_state == AXIS_COG_CAL) {
        foc_cog_start(&d->foc);
    } else if (target_state == AXIS_FRIC_CAL) {
        foc_fric_start(&d->foc);
    } else if (target_state == AXIS_DT_CAL) {
        foc_dt_start(&d->foc);
    } else if (target_state == AXIS_AUDIO) {
        foc_audio_on_enter_axis((uint8_t)d->idx, &d->foc);
    } else {
        foc_axis_reset_controllers(&d->foc);
    }
    t->state = AXIS_BOOTSTRAP;
}

void app_drive_init(void)
{
    g_last_enc_t1 = bsp_timer1_ticks();
}

void app_drive_on_adc_20k(unsigned idx, const bsp_adc_sample_t *s)
{
    const uint32_t cyc0 = bsp_dwt_cycles();
    drive_axis_t *d = &g_drv[idx];
    volatile axis_telem_t *t = &g_board.ax[idx];

    if (!s->adc_pair_ok) {
        app_trip_axis(d, FAULT_ADC_TIMEOUT);
        return;
    }

    if ((t->samples != 0U) &&
        ((s->interval_ticks < (BSP_ISR_INTERVAL_NOM - BSP_ISR_INTERVAL_TOL)) ||
         (s->interval_ticks > (BSP_ISR_INTERVAL_NOM + BSP_ISR_INTERVAL_TOL)) ||
         !s->timer_dir_down)) {
        if (t->state != AXIS_FAULT) {
            g_board.timing_diag[0] = 10U + idx;
            g_board.timing_diag[1] = s->interval_ticks;
            g_board.timing_diag[2] = s->timer_dir_down;
            g_board.timing_diag[3] = s->timer_cnt;
            app_trip_axis(d, FAULT_TIMING);
        }
    }

    ++t->samples;
    t->raw_u = s->raw_u;
    t->raw_v = s->raw_v;
    t->mode  = (uint32_t)d->foc.cmd.mode;

    const uint32_t bus_mv = (uint32_t)((float)s->vbus_raw * BSP_BUS_MV_PER_COUNT + 0.5f);
    g_board.bus_mv        = bus_mv;
    const bool flt_ok     = bsp_fault_pin_is_ok();
    g_board.fault_pin     = flt_ok ? 1U : 0U;

    const uint32_t act = d->pending;
    if (t->state == AXIS_FAULT) {
        if (act == PENDING_CLEAR) {
            d->pending = PENDING_NONE;
            if ((t->fault != FAULT_CLOCK) && (t->fault != FAULT_ADC_TIMEOUT) &&
                flt_ok && app_bus_ready_ok(bus_mv)) {
                reset_adc_cal(d);
            }
        }
        goto done_isr;
    }

    if ((t->state == AXIS_CALIBRATE_ADC) || (t->state == AXIS_READY)) {
        const uint32_t stable_req = BSP_PWM_HZ / 5U;
        if (app_bus_ready_ok(bus_mv) && flt_ok) {
            if (d->stable_ticks < stable_req) { ++d->stable_ticks; }
            else if (d->stable_ticks > stable_req) { d->stable_ticks = stable_req; }
        } else {
            d->stable_ticks = 0U;
        }
        if (d->stable_ticks < stable_req) { goto done_isr; }

        if (t->state == AXIS_CALIBRATE_ADC) {
            step_adc_cal(d, s->raw_u, s->raw_v);
        } else if (act == PENDING_ALIGN) {
            d->pending = PENDING_NONE;
            begin_bootstrap(d, AXIS_ENC_CAL);
        } else if (act == PENDING_COGCAL) {
            d->pending = PENDING_NONE;
            begin_bootstrap(d, AXIS_COG_CAL);
        } else if (act == PENDING_FRICCAL) {
            d->pending = PENDING_NONE;
            begin_bootstrap(d, AXIS_FRIC_CAL);
        } else if (act == PENDING_DTCAL) {
            d->pending = PENDING_NONE;
            begin_bootstrap(d, AXIS_DT_CAL);
        } else if (act == PENDING_STEPCAP) {
            d->pending = PENDING_NONE;
            begin_bootstrap(d, AXIS_STEP_CAP);
        } else if (act == PENDING_MOTORID) {
            d->pending = PENDING_NONE;
            begin_bootstrap(d, AXIS_MOTOR_ID);
        } else if (act == PENDING_AUDIO) {
            d->pending = PENDING_NONE;
            begin_bootstrap(d, AXIS_AUDIO);
        } else if (act == PENDING_START) {
            d->pending = PENDING_NONE;
            begin_bootstrap(d, AXIS_RUN);
        } else if ((act == PENDING_STOP) || (act == PENDING_CLEAR)) {
            d->pending = PENDING_NONE;
        }
        goto done_isr;
    }

    /* Active states: immediate STOP check first */
    if (act == PENDING_STOP) {
        d->pending = PENDING_NONE;
        if ((t->state == AXIS_STEP_CAP) && (g_stepcap.axis_idx == idx)) {
            g_stepcap.active = 0U;
        }
        if (t->state == AXIS_AUDIO) {
            foc_audio_on_stop_axis((uint8_t)idx);
        }
        app_axis_bridge_off(d);
        t->state          = AXIS_READY;
        t->id_ma          = 0;
        t->iq_ma          = 0;
        t->iq_ref_ma      = 0;
        t->vd_mv          = 0;
        t->vq_mv          = 0;
        t->duty_spread_pm = 0U;
        goto done_isr;
    }

    if (!flt_ok || bsp_bridge_brk_flag_get(idx) ||
        ((t->bridge_on != 0U) && !bsp_bridge_is_poen_active(idx))) {
        app_trip_axis(d, FAULT_DRIVER_BKIN);
        goto done_isr;
    }
    if (bus_mv < g_board.vbus_min_mv[idx]) { g_board.vbus_min_mv[idx] = bus_mv; }
    if (bus_mv > g_board.vbus_max_mv[idx]) { g_board.vbus_max_mv[idx] = bus_mv; }
    if (!app_bus_run_ok(bus_mv)) {
        if (++d->bus_fault_streak >= 4U) {
            g_board.trip_bus_mv[idx] = bus_mv;
            app_trip_axis(d, FAULT_BUS_RANGE);
            goto done_isr;
        }
    } else {
        d->bus_fault_streak = 0U;
    }

    const float iu     = (float)((int32_t)s->raw_u - (int32_t)t->zero_u) * BSP_PHASE_A_PER_COUNT;
    const float iv     = (float)((int32_t)s->raw_v - (int32_t)t->zero_v) * BSP_PHASE_A_PER_COUNT;
    const uint32_t uma = app_abs_ma(iu);
    const uint32_t vma = app_abs_ma(iv);
    const uint32_t wma = app_abs_ma(iu + iv);
    uint32_t peak = (uma > vma) ? uma : vma;
    if (wma > peak)        { peak = wma; }
    if (peak > t->peak_ma) { t->peak_ma = peak; }
    t->iu_ma = (int32_t)(1000.0f * iu);
    t->iv_ma = (int32_t)(1000.0f * iv);
    const uint32_t eff_ocp = (d->foc.cfg.ocp_ma < BSP_HARD_OCP_MA) ? d->foc.cfg.ocp_ma : BSP_HARD_OCP_MA;
    if (peak >= eff_ocp) {
        app_trip_axis(d, FAULT_OVERCURRENT);
        goto done_isr;
    }

    if (t->state == AXIS_BOOTSTRAP) {
        if (d->bootstrap_ticks == 0U) {
            bsp_bridge_enable(idx);
            t->bridge_on = 1U;
        }
        if (++d->bootstrap_ticks < (BSP_PWM_HZ / 500U)) { goto done_isr; }
        t->state = d->next_state;
    }

    foc_duty_t duty;
    uint8_t done_evt = FOC_EVT_NONE;
    const axis_fault_t f = foc_axis_step_20k(
        &d->foc, t, iu, iv, (float)bus_mv * 0.001f, t->samples, &duty, &done_evt);
    if (f != FAULT_NONE) {
        if ((t->state == AXIS_STEP_CAP) && (g_stepcap.axis_idx == idx)) {
            g_stepcap.active = 0U;
        }
        app_trip_axis(d, f);
        goto done_isr;
    }
    if (done_evt != FOC_EVT_NONE) {
        app_axis_bridge_off(d);
        t->state         = AXIS_READY;
        d->done_evt_flag = done_evt;
        goto done_isr;
    }

    uint32_t cnt = 0U, dir_down = 0U;
    if (!bsp_bridge_check_write_window(idx, &cnt, &dir_down)) {
        g_board.timing_diag[0] = 20U + idx;
        g_board.timing_diag[1] = 0U;
        g_board.timing_diag[2] = dir_down;
        g_board.timing_diag[3] = cnt;
        app_trip_axis(d, FAULT_TIMING);
        goto done_isr;
    }
    if (cnt < t->min_write_ticks) { t->min_write_ticks = cnt; }
    bsp_bridge_set_duties(idx, duty.u, duty.v, duty.w);

done_isr:
    {
        const uint32_t elapsed = bsp_dwt_cycles() - cyc0;
        if (elapsed > t->max_cycles) { t->max_cycles = elapsed; }
    }
}

void app_drive_poll_2k(void)
{
    const uint32_t outer_period_t1 = BSP_TIMER1_HZ / BSP_OUTER_HZ;
    const uint32_t t1_now = bsp_timer1_ticks();
    if ((uint32_t)(t1_now - g_last_enc_t1) < outer_period_t1) {
        return;
    }
    g_last_enc_t1 += outer_period_t1;
    if ((uint32_t)(t1_now - g_last_enc_t1) > outer_period_t1) {
        g_last_enc_t1 = t1_now;
    }

    const uint32_t c0 = bsp_dwt_cycles();
    float    meas_rad[2] = { 0.0f, 0.0f };
    uint16_t raw[2]      = { 0U, 0U };
    bool     ok[2]       = { false, false };

    static uint32_t i2c_probe_div = 0U;
    ++i2c_probe_div;
    uint8_t i2c_mask = 0U;
    for (unsigned i = 0U; i < 2U; ++i) {
        const uint8_t st = g_drv[i].foc.cfg.sensor_type;
        if (st == (uint8_t)SENSOR_AS5600_I2C) {
            /* Poll present/active bus at 2 kHz; throttle absent idle bus to 20 Hz hot-plug probe */
            if (g_as5600_diag[i].present || (g_board.ax[i].bridge_on != 0U) ||
                ((i2c_probe_div % 100U) == 0U)) {
                i2c_mask |= (uint8_t)(1U << i);
            }
        } else if (sensor_type_is_sensorless(st) && g_as5600_diag[i].present) {
            /* Shadow ground-truth ONLY if a physical AS5600 is actually connected */
            i2c_mask |= (uint8_t)(1U << i);
        }
    }
    if (i2c_mask != 0U) {
        enc_as5600_read_mask(i2c_mask, raw, ok);
        for (unsigned i = 0U; i < 2U; ++i) {
            if (i2c_mask & (uint8_t)(1U << i)) {
                meas_rad[i] = (float)(raw[i] & 0x0FFFU) * (FOC_TWO_PI / 4096.0f);
            }
        }
    }
    for (unsigned i = 0U; i < 2U; ++i) {
        const uint8_t st = g_drv[i].foc.cfg.sensor_type;
        if (st == (uint8_t)SENSOR_AS5600_I2C) { continue; }
        const foc_fb_ops_t *fb = foc_fb_get(st);
        if ((fb != NULL) && (fb->kind == FOC_FB_KIND_ENCODER)) {
            if (fb->read_enc_rad_2k != NULL) {
                ok[i] = fb->read_enc_rad_2k((uint8_t)i, &g_drv[i].foc.cfg, &meas_rad[i], &raw[i]);
            } else if (fb->read_enc_2k != NULL) {
                ok[i] = fb->read_enc_2k((uint8_t)i, &g_drv[i].foc.cfg, &raw[i]);
                meas_rad[i] = (float)(raw[i] & 0x0FFFU) * (FOC_TWO_PI / 4096.0f);
            }
        }
    }

    for (unsigned i = 0U; i < 2U; ++i) {
        const uint32_t tick   = g_board.ax[i].samples;
        const bool     active = (g_board.ax[i].bridge_on != 0U);
        uint8_t done_evt      = FOC_EVT_NONE;
        const axis_fault_t f  = foc_axis_step_2k(
            &g_drv[i].foc, &g_board.ax[i], meas_rad[i], raw[i], ok[i], tick, active, &done_evt);
        if (f != FAULT_NONE) {
            __disable_irq();
            if ((g_board.ax[i].state == AXIS_STEP_CAP) && (g_stepcap.axis_idx == i)) {
                g_stepcap.active = 0U;
            }
            app_trip_axis(&g_drv[i], f);
            __enable_irq();
        } else if (done_evt != FOC_EVT_NONE) {
            __disable_irq();
            app_axis_bridge_off(&g_drv[i]);
            g_board.ax[i].state    = AXIS_READY;
            g_drv[i].done_evt_flag = done_evt;
            __enable_irq();
        }
    }
    const uint32_t us = bsp_cycles_to_us(bsp_dwt_cycles() - c0);
    if (us > g_board.enc_loop_us_max) { g_board.enc_loop_us_max = us; }
}
