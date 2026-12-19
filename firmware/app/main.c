#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "bsp_board.h"
#include "bsp_can.h"
#include "bsp_pwm_adc.h"
#include "bsp_uart.h"
#include "cmfoc_version.h"
#include "enc_abz.h"
#include "enc_as5600.h"
#include "enc_spi.h"
#include "flash_store.h"
#include "foc_axis.h"
#include "foc_comp.h"
#include "foc_flux_obs.h"
#include "foc_math.h"
#include "foc_motor_id.h"
#include "foc_observer.h"
#include "foc_smo.h"
#include "foc_stepcap.h"
#include "proto_can.h"
#include "proto_uart.h"

/* ==========================================================================
 * CMFOC_Prog1.0 Main Application & Real-Time Orchestrator
 * ========================================================================== */

#define BOARD_TELEM_MAGIC   0x434D4631U /* "CMF1" */
#define PENDING_NONE        0U
#define PENDING_ALIGN       1U
#define PENDING_START       2U
#define PENDING_STOP        3U
#define PENDING_CLEAR       4U
#define PENDING_COGCAL      5U
#define PENDING_FRICCAL     6U
#define PENDING_DTCAL       7U
#define PENDING_STEPCAP     8U
#define PENDING_MOTORID     9U

typedef struct {
    uint32_t     magic;
    uint32_t     bus_mv;
    uint32_t     fault_pin;
    uint32_t     reset_flags;
    uint32_t     enc_loop_us_max;
    uint32_t     timing_diag[4];
    uint32_t     vbus_min_mv[2];
    uint32_t     vbus_max_mv[2];
    uint32_t     trip_bus_mv[2];
    axis_telem_t ax[2];
} board_runtime_t;

volatile board_runtime_t g_board = {
    .magic = BOARD_TELEM_MAGIC,
    .vbus_min_mv = { UINT32_MAX, UINT32_MAX },
    .ax = {
        { .min_write_ticks = UINT32_MAX },
        { .min_write_ticks = UINT32_MAX }
    }
};

typedef struct {
    unsigned          idx;
    foc_axis_t        foc;
    uint32_t          stable_ticks;
    uint32_t          cal_count, sum_u, sum_v;
    uint32_t          lo_u, lo_v, hi_u, hi_v;
    uint32_t          bootstrap_ticks;
    uint32_t          next_state;
    uint32_t          prev_samples;
    uint32_t          overtemp_ms;
    uint32_t          overpower_ms;
    float             elec_power_w;
    uint8_t           bus_fault_streak;
    volatile uint32_t pending;
    volatile uint8_t  done_evt_flag;
} drive_axis_t;

static drive_axis_t g_drv[2] = {
    { .idx = 0U, .lo_u = 4095U, .lo_v = 4095U },
    { .idx = 1U, .lo_u = 4095U, .lo_v = 4095U }
};

static telem_mode_t g_telem_mode     = TELEM_OFF;
static uint32_t     g_telem_hz       = 200U;
static uint32_t     g_telem_seq      = 0U;
static uint32_t     g_last_telem_t1  = 0U;
static bool         g_flash_loaded   = false;
static bool         g_keep_armed     = false;
static uint32_t     g_last_keep_ms   = 0U;
static uint32_t     g_keep_timeout_ms = 2000U;
static uint32_t     g_total_overpower_ms = 0U;

/* Non-blocking UART dump pumps (zero tx_drops, zero 2 kHz jitter) */
static bool         g_cog_dump_active  = false;
static uint8_t      g_cog_dump_axis    = 0U;
static uint16_t     g_cog_dump_row     = 0U;
static bool         g_step_dump_active = false;
static uint16_t     g_step_dump_idx    = 0U;

/* ========================= Safety & Fault Helpers ========================= */

static void axis_bridge_off(drive_axis_t *d)
{
    bsp_bridge_disable(d->idx);
    g_board.ax[d->idx].bridge_on = 0U;
}

static void trip_axis(drive_axis_t *d, axis_fault_t reason)
{
    axis_bridge_off(d);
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
            axis_bridge_off(peer);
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

static void trip_both(axis_fault_t reason)
{
    trip_axis(&g_drv[0], reason);
    trip_axis(&g_drv[1], reason);
}

static void fatal_cpu_fault(void)
{
    __disable_irq();
    bsp_bridge_disable_all();
    bsp_motor_gpios_safe_off();
    trip_both(FAULT_TIMING);
    for (;;) { __WFI(); }
}

void NMI_Handler(void)        { fatal_cpu_fault(); }
void HardFault_Handler(void)  { fatal_cpu_fault(); }
void MemManage_Handler(void)  { fatal_cpu_fault(); }
void BusFault_Handler(void)   { fatal_cpu_fault(); }
void UsageFault_Handler(void) { fatal_cpu_fault(); }

static inline bool bus_ready_ok(uint32_t mv)
{
    return (mv >= BSP_BUS_READY_MIN_MV) && (mv <= BSP_BUS_READY_MAX_MV);
}

static inline bool bus_run_ok(uint32_t mv)
{
    return (mv >= BSP_BUS_RUN_MIN_MV) && (mv <= BSP_BUS_RUN_MAX_MV);
}

static inline uint32_t abs_ma(float a)
{
    return (uint32_t)(((a < 0.0f) ? -a : a) * 1000.0f);
}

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
        trip_axis(d, FAULT_ADC_OFFSET);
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
        trip_axis(d, FAULT_ADC_OFFSET);
        return;
    }
    if (bsp_temp_get_c10(d->idx) > BSP_TEMP_TRIP_C10) {
        trip_axis(d, FAULT_OVERTEMP);
        return;
    }

    axis_bridge_off(d);
    bsp_bridge_set_zero_duties(d->idx);
    bsp_bridge_brk_flag_clear(d->idx);

    t->peak_ma         = 0U;
    t->min_write_ticks = UINT32_MAX;
    g_board.vbus_min_mv[d->idx] = UINT32_MAX;
    g_board.vbus_max_mv[d->idx] = 0U;
    g_board.trip_bus_mv[d->idx] = 0U;
    d->bus_fault_streak         = 0U;
    d->bootstrap_ticks = 0U;
    d->next_state      = target_state;
    if (target_state == AXIS_ENC_CAL) {
        foc_axis_start_align(&d->foc);
    } else if (target_state == AXIS_COG_CAL) {
        foc_cog_start(&d->foc);
    } else if (target_state == AXIS_FRIC_CAL) {
        foc_fric_start(&d->foc);
    } else if (target_state == AXIS_DT_CAL) {
        foc_dt_start(&d->foc);
    } else {
        foc_axis_reset_controllers(&d->foc);
    }
    t->state = AXIS_BOOTSTRAP;
}

/* ========================= 20 kHz ADC ISR Callback ======================== */

static void on_adc_axis_20k(unsigned idx, const bsp_adc_sample_t *s)
{
    const uint32_t cyc0 = bsp_dwt_cycles();
    drive_axis_t *d = &g_drv[idx];
    volatile axis_telem_t *t = &g_board.ax[idx];

    if (!s->adc_pair_ok) {
        trip_axis(d, FAULT_ADC_TIMEOUT);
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
            trip_axis(d, FAULT_TIMING);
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
                flt_ok && bus_ready_ok(bus_mv)) {
                reset_adc_cal(d);
            }
        }
        goto done_isr;
    }

    if ((t->state == AXIS_CALIBRATE_ADC) || (t->state == AXIS_READY)) {
        const uint32_t stable_req = BSP_PWM_HZ / 5U;
        if (bus_ready_ok(bus_mv) && flt_ok) {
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
        if (t->state == AXIS_STEP_CAP && g_stepcap.axis_idx == idx) {
            g_stepcap.active = 0U;
        }
        axis_bridge_off(d);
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
        trip_axis(d, FAULT_DRIVER_BKIN);
        goto done_isr;
    }
    if (bus_mv < g_board.vbus_min_mv[idx]) { g_board.vbus_min_mv[idx] = bus_mv; }
    if (bus_mv > g_board.vbus_max_mv[idx]) { g_board.vbus_max_mv[idx] = bus_mv; }
    if (!bus_run_ok(bus_mv)) {
        if (++d->bus_fault_streak >= 4U) {
            g_board.trip_bus_mv[idx] = bus_mv;
            trip_axis(d, FAULT_BUS_RANGE);
            goto done_isr;
        }
    } else {
        d->bus_fault_streak = 0U;
    }

    const float iu     = (float)((int32_t)s->raw_u - (int32_t)t->zero_u) * BSP_PHASE_A_PER_COUNT;
    const float iv     = (float)((int32_t)s->raw_v - (int32_t)t->zero_v) * BSP_PHASE_A_PER_COUNT;
    const uint32_t uma = abs_ma(iu);
    const uint32_t vma = abs_ma(iv);
    const uint32_t wma = abs_ma(iu + iv);
    uint32_t peak = (uma > vma) ? uma : vma;
    if (wma > peak)       { peak = wma; }
    if (peak > t->peak_ma) { t->peak_ma = peak; }
    t->iu_ma = (int32_t)(1000.0f * iu);
    t->iv_ma = (int32_t)(1000.0f * iv);
    const uint32_t eff_ocp = (d->foc.cfg.ocp_ma < BSP_HARD_OCP_MA) ? d->foc.cfg.ocp_ma : BSP_HARD_OCP_MA;
    if (peak >= eff_ocp) {
        trip_axis(d, FAULT_OVERCURRENT);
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
        trip_axis(d, f);
        goto done_isr;
    }
    if (done_evt != FOC_EVT_NONE) {
        axis_bridge_off(d);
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
        trip_axis(d, FAULT_TIMING);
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

/* ========================= Snapshot & Telemetry =========================== */

static void snapshot_axis(unsigned idx, axis_telem_t *out)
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

static int16_t clip_i16(int32_t v)
{
    if (v >  32767) { return  32767; }
    if (v < -32768) { return -32768; }
    return (int16_t)v;
}

static void build_telem_payload(proto_telem_payload_t *p, uint32_t now_ms)
{
    can_proto_cfg_t ccfg;
    can_proto_stats_t cst;
    proto_can_get_cfg(&ccfg);
    proto_can_get_stats(&cst);

    p->seq       = ++g_telem_seq;
    p->uptime_ms = now_ms;
    p->vbus_mv   = (uint16_t)((g_board.bus_mv > 65535U) ? 65535U : g_board.bus_mv);
    p->t1_c10    = clip_i16(bsp_temp_get_c10(0U));
    p->t2_c10    = clip_i16(bsp_temp_get_c10(1U));
    const bool thermal_derating = (g_bsp_thermal_scale[0] < 0.995f) || (g_bsp_thermal_scale[1] < 0.995f);
    const bool m1_flux = (g_drv[0].foc.cfg.sensor_type == (uint8_t)SENSOR_SENSORLESS_FLUX);
    const bool m2_flux = (g_drv[1].foc.cfg.sensor_type == (uint8_t)SENSOR_SENSORLESS_FLUX);
    p->board_flags = (uint16_t)(
        (g_board.fault_pin   ? 0x0001U : 0x0000U) |
        (g_flash_loaded      ? 0x0002U : 0x0000U) |
        (cst.hw.ready        ? 0x0004U : 0x0000U) |
        (ccfg.motion_enabled ? 0x0008U : 0x0000U) |
        (cst.hw.bus_off      ? 0x0010U : 0x0000U) |
        ((BSP_HP_MODE != 0U) ? 0x0020U : 0x0000U) |
        (thermal_derating    ? 0x0040U : 0x0000U) |
        (m1_flux             ? 0x0100U : 0x0000U) |
        (m2_flux             ? 0x0200U : 0x0000U));

    for (unsigned i = 0U; i < 2U; ++i) {
        axis_telem_t a;
        snapshot_axis(i, &a);
        const foc_config_t *cfg = &g_drv[i].foc.cfg;
        proto_axis_telem_t *dst = &p->ax[i];

        dst->state = (uint8_t)a.state;
        dst->fault = (uint8_t)a.fault;
        dst->mode  = (uint8_t)a.mode;
        const bool comp_on = (g_drv[i].foc.cog.valid && (cfg->cog_gain > 0.001f)) ||
                             (cfg->fric_en != 0U) || (cfg->dt_en != 0U);
        const uint8_t stype_wire = (cfg->sensor_type == (uint8_t)SENSOR_SENSORLESS_FLUX)
                                   ? 3U : (cfg->sensor_type & 0x03U);
        dst->flags = (uint8_t)(
            (a.bridge_on ? 0x01U : 0x00U) |
            (a.enc_valid ? 0x02U : 0x00U) |
            (a.enc_cal   ? 0x04U : 0x00U) |
            ((cfg->cur_loop_mode == (uint8_t)CUR_LOOP_EXPLICIT) ? 0x08U : 0x00U) |
            ((stype_wire & 0x03U) << 4U) |
            (cfg->ff_enable ? 0x40U : 0x00U) |
            (comp_on ? 0x80U : 0x00U));
        dst->enc_raw      = (uint16_t)(a.enc_raw & 0x0FFFU);
        dst->duty_pm      = (uint16_t)((a.duty_spread_pm > 1000U) ? 1000U : a.duty_spread_pm);
        dst->id_ma        = clip_i16(a.id_ma);
        dst->iq_ma        = clip_i16(a.iq_ma);
        dst->iq_ref_ma    = clip_i16(a.iq_ref_ma);
        dst->vd_mv        = clip_i16(a.vd_mv);
        dst->vq_mv        = clip_i16(a.vq_mv);
        dst->peak_ma      = (uint16_t)((a.peak_ma > 65535U) ? 65535U : a.peak_ma);
        dst->rpm_c10      = a.rpm_c10;
        dst->rpm_ref_c10  = a.rpm_ref_c10;
        dst->pos_cdeg     = a.pos_cdeg;
        dst->pos_ref_cdeg = a.pos_ref_cdeg;
        dst->isr_us_c10   = (uint16_t)((a.max_cycles * 10U) / (BSP_CORE_HZ / 1000000U));
        dst->theta_e_mrad = clip_i16(a.theta_e_mrad);
    }
}

/* ========================= CAN Callbacks ================================== */

static void can_cb_enable(unsigned idx)
{
    if (idx >= 2U) { return; }
    foc_axis_t *ax = &g_drv[idx].foc;
    /* Precompute soft-float double position outside IRQ-disabled section to keep ADC_IRQn latency < 1 us */
    const float mit_p_init = (float)(foc_observer_pos_deg_rel(&ax->obs) * (double)FOC_DEG_TO_RAD);
    __disable_irq();
    const bool is_sl = sensor_type_is_sensorless(ax->cfg.sensor_type);
    const bool sensor_ok = is_sl
        ? ((ax->cmd.mode == MODE_SPEED) || (ax->cmd.mode == MODE_TORQUE) || (ax->cmd.mode == MODE_OPEN))
        : (ax->obs.valid && ax->obs.calibrated);
    if ((g_board.ax[idx].state == AXIS_READY) && g_board.fault_pin &&
        bus_ready_ok(g_board.bus_mv) && sensor_ok) {
        if (ax->cmd.mode == MODE_MIT) {
            ax->cmd.mit_p_des = mit_p_init;
            ax->cmd.mit_v_des = 0.0f;
            ax->cmd.mit_kp    = 0.0f;
            ax->cmd.mit_kd    = 0.0f;
            ax->cmd.mit_t_ff  = 0.0f;
        }
        g_drv[idx].pending = PENDING_START;
    }
    __enable_irq();
}

static void can_cb_disable(unsigned idx)
{
    if (idx >= 2U) { return; }
    __disable_irq();
    g_drv[idx].foc.cmd.mit_kp    = 0.0f;
    g_drv[idx].foc.cmd.mit_kd    = 0.0f;
    g_drv[idx].foc.cmd.mit_t_ff  = 0.0f;
    g_drv[idx].foc.cmd.mit_v_des = 0.0f;
    g_drv[idx].pending           = PENDING_STOP;
    __enable_irq();
}

static void can_cb_zero_pos(unsigned idx)
{
    if (idx >= 2U) { return; }
    if (g_board.ax[idx].bridge_on != 0U) { return; }
    foc_observer_zero_position(&g_drv[idx].foc.obs);
    __disable_irq();
    g_drv[idx].foc.cmd.target_pos_deg = 0.0f;
    g_drv[idx].foc.cmd.mit_p_des      = 0.0f;
    __enable_irq();
}

static void can_cb_clear_fault(unsigned idx)
{
    if (idx >= 2U) { return; }
    g_drv[idx].pending = PENDING_CLEAR;
}

static bool can_cb_set_mode(unsigned idx, ctrl_mode_t mode)
{
    if ((idx >= 2U) || (g_board.ax[idx].bridge_on != 0U)) { return false; }
    __disable_irq();
    g_drv[idx].foc.cmd.mode = mode;
    __enable_irq();
    return true;
}

static void can_cb_set_target(unsigned idx, ctrl_mode_t mode, float val)
{
    if (idx >= 2U) { return; }
    __disable_irq();
    foc_command_t *c = &g_drv[idx].foc.cmd;
    if (mode == MODE_TORQUE)     { c->target_iq_a    = val; }
    else if (mode == MODE_SPEED) { c->target_rpm     = val; }
    else if (mode == MODE_POS)   { c->target_pos_deg = val; }
    __enable_irq();
}

static void can_cb_mit_cmd(unsigned idx, float p_des, float v_des,
                           float kp, float kd, float t_ff)
{
    if (idx >= 2U) { return; }
    __disable_irq();
    foc_command_t *c = &g_drv[idx].foc.cmd;
    c->mode      = MODE_MIT;
    c->mit_p_des = p_des;
    c->mit_v_des = v_des;
    c->mit_kp    = kp;
    c->mit_kd    = kd;
    c->mit_t_ff  = t_ff;
    __enable_irq();
}

static void can_cb_timeout(unsigned idx)
{
    can_cb_disable(idx);
    char msg[64];
    (void)snprintf(msg, sizeof(msg), "EVENT CAN_TIMEOUT M%u\r\n", idx + 1U);
    (void)bsp_uart_puts(msg);
}

static void can_cb_get_fb(unsigned idx, can_axis_fb_t *out)
{
    if ((idx >= 2U) || (out == NULL)) { return; }
    axis_telem_t a;
    snapshot_axis(idx, &a);
    out->pos_rad         = (float)a.pos_cdeg * (FOC_DEG_TO_RAD * 0.01f);
    out->single_turn_rad = foc_observer_single_turn_deg(&g_drv[idx].foc.obs) * FOC_DEG_TO_RAD;
    out->vel_rads        = (float)a.rpm_c10 * (FOC_RPM_TO_RADS * 0.1f);
    out->tau_nm          = (float)a.iq_ma * 0.001f * foc_config_kt(&g_drv[idx].foc.cfg);
    out->state           = (uint8_t)a.state;
    out->fault           = (uint8_t)a.fault;
    out->mode            = (uint8_t)a.mode;
    out->flags           = (uint8_t)((a.bridge_on ? 1U : 0U) | (a.enc_valid ? 2U : 0U) | (a.enc_cal ? 4U : 0U));
    out->vbus_mv         = (uint16_t)((g_board.bus_mv > 65535U) ? 65535U : g_board.bus_mv);
    int32_t tc = bsp_temp_get_c10(idx) / 10;
    if (tc < -40) { tc = -40; }
    if (tc > 125) { tc = 125; }
    out->t_mos_c = (int8_t)tc;
}

static bool can_cb_is_bridge_on(unsigned idx)
{
    return (idx < 2U) && (g_board.ax[idx].bridge_on != 0U);
}

/* ========================= ASCII CLI Command Engine ======================= */

static void str_toupper(char *s)
{
    for (; *s != '\0'; ++s) {
        if ((*s >= 'a') && (*s <= 'z')) { *s = (char)(*s - 'a' + 'A'); }
    }
}

static const char *skip_ws(const char *p)
{
    while ((*p == ' ') || (*p == '\t')) { ++p; }
    return p;
}

static uint32_t parse_axis_mask(const char **pp)
{
    const char *p = skip_ws(*pp);
    if ((strncmp(p, "ALL", 3U) == 0) && ((p[3] == '\0') || (p[3] == ' '))) {
        *pp = p + 3;
        return 3U;
    }
    if ((p[0] == '1') && ((p[1] == '\0') || (p[1] == ' '))) { *pp = p + 1; return 1U; }
    if ((p[0] == '2') && ((p[1] == '\0') || (p[1] == ' '))) { *pp = p + 1; return 2U; }
    if (((p[0] == '0') || (p[0] == 'A')) && ((p[1] == '\0') || (p[1] == ' '))) { *pp = p + 1; return 3U; }
    return 0U;
}

static bool any_bridge_active(void)
{
    for (unsigned i = 0U; i < 2U; ++i) {
        const uint32_t st = g_board.ax[i].state;
        if ((g_board.ax[i].bridge_on != 0U) ||
            (st == AXIS_BOOTSTRAP) || (st == AXIS_ENC_CAL) ||
            (st == AXIS_COG_CAL)   || (st == AXIS_FRIC_CAL) ||
            (st == AXIS_DT_CAL)    || (st == AXIS_STEP_CAP) ||
            (st == AXIS_MOTOR_ID)) {
            return true;
        }
    }
    return false;
}

static void reply_pwmcfg(void)
{
    const uint32_t adc_khz = bsp_pwm_adc_clock_khz();
    char buf[208];
    (void)snprintf(buf, sizeof(buf),
        "PWMCFG pwm_hz=%lu act_hz=%lu dt_ns=%u dt_act_ns=%u top=%lu adc_mhz=%lu.%u min_hz=%u max_hz=%u min_dt=%u max_dt=%u\r\n",
        (unsigned long)BSP_PWM_REQ_HZ, (unsigned long)BSP_PWM_HZ,
        (unsigned)BSP_DEADTIME_NS, (unsigned)BSP_DEADTIME_ACT_NS,
        (unsigned long)BSP_PWM_TOP, (unsigned long)(adc_khz / 1000U), (unsigned)((adc_khz % 1000U) / 100U),
        (unsigned)BSP_PWM_MIN_HZ, (unsigned)BSP_PWM_MAX_HZ,
        (unsigned)BSP_DEADTIME_MIN_NS, (unsigned)BSP_DEADTIME_MAX_NS);
    (void)bsp_uart_puts(buf);
}

static void reply_version(void)
{
    char buf[224];
    (void)snprintf(buf, sizeof(buf),
        "VERSION release=%s fw=%s proto=%s hw=%s mcu=GD32F527RMT7 core_hz=%lu pwm_hz=%lu dt_ns=%u baud=%lu clk=%s\r\n",
        CMFOC_RELEASE_TAG, CMFOC_FW_VERSION_STR, CMFOC_PROTO_VER_STR, CMFOC_HW_REV_STR,
        (unsigned long)BSP_CORE_HZ, (unsigned long)BSP_PWM_REQ_HZ, (unsigned)BSP_DEADTIME_NS,
        (unsigned long)bsp_uart_get_baud(), bsp_board_clock_source_name());
    (void)bsp_uart_puts(buf);
}

static void reply_hpmode(const char *prefix)
{
    char buf[320];
    (void)snprintf(buf, sizeof(buf),
        "%s en=%u hard_iq=%.2fA hard_v=%.1fV hard_ocp=%umA hard_cal=%.2fA duty=%.2f "
        "vbus_max=%.1fV t_derate=%ld.%01ldC t_trip=%ld.%01ldC p_axis=%.0fW p_total=%.0fW "
        "scale1=%.2f scale2=%.2f p1=%.1fW p2=%.1fW\r\n",
        prefix, (unsigned)BSP_HP_MODE,
        (double)BSP_HARD_IQ_LIM_A, (double)BSP_HARD_VLIM_V,
        (unsigned)BSP_HARD_OCP_MA, (double)BSP_HARD_CAL_A, (double)BSP_MAX_DUTY_SPREAD,
        (double)BSP_BUS_RUN_MAX_MV * 0.001,
        (long)(BSP_TEMP_DERATE_C10 / 10), (long)labs((long)(BSP_TEMP_DERATE_C10 % 10)),
        (long)(BSP_TEMP_TRIP_C10 / 10), (long)labs((long)(BSP_TEMP_TRIP_C10 % 10)),
        (double)BSP_HARD_POWER_AXIS_W, (double)BSP_HARD_POWER_TOTAL_W,
        (double)g_bsp_thermal_scale[0], (double)g_bsp_thermal_scale[1],
        (double)g_drv[0].elec_power_w, (double)g_drv[1].elec_power_w);
    (void)bsp_uart_puts(buf);
}

static void reply_board(void)
{
    bsp_uart_stats_t us;
    flash_store_info_t fi;
    bsp_uart_get_stats(&us);
    flash_store_get_info(&fi);
    char buf[448];
    (void)snprintf(buf, sizeof(buf),
        "BOARD release=%s hw=%s vbus=%lu.%03luV flt_ok=%u T1=%ld.%01ldC T2=%ld.%01ldC "
        "hp=%u hard_iq=%.2fA hard_v=%.1fV hard_ocp=%umA hard_cal=%.2fA duty=%.2f "
        "vbus_max=%.1fV t_derate=%ld.%01ldC t_trip=%ld.%01ldC p_axis=%.0fW p_total=%.0fW "
        "pwm_hz=%lu dt_ns=%u enc_us=%lu flash=%u(saves=%lu,cog=%u) "
        "uart_baud=%lu rxerr=%lu txdrop=%lu uptime_ms=%lu\r\n",
        CMFOC_RELEASE_TAG, CMFOC_HW_REV_STR,
        (unsigned long)(g_board.bus_mv / 1000U), (unsigned long)(g_board.bus_mv % 1000U),
        (unsigned)g_board.fault_pin,
        (long)(bsp_temp_get_c10(0U) / 10), (long)labs((long)(bsp_temp_get_c10(0U) % 10)),
        (long)(bsp_temp_get_c10(1U) / 10), (long)labs((long)(bsp_temp_get_c10(1U) % 10)),
        (unsigned)BSP_HP_MODE,
        (double)BSP_HARD_IQ_LIM_A, (double)BSP_HARD_VLIM_V, (unsigned)BSP_HARD_OCP_MA,
        (double)BSP_HARD_CAL_A, (double)BSP_MAX_DUTY_SPREAD,
        (double)BSP_BUS_RUN_MAX_MV * 0.001,
        (long)(BSP_TEMP_DERATE_C10 / 10), (long)labs((long)(BSP_TEMP_DERATE_C10 % 10)),
        (long)(BSP_TEMP_TRIP_C10 / 10), (long)labs((long)(BSP_TEMP_TRIP_C10 % 10)),
        (double)BSP_HARD_POWER_AXIS_W, (double)BSP_HARD_POWER_TOTAL_W,
        (unsigned long)BSP_PWM_REQ_HZ, (unsigned)BSP_DEADTIME_NS,
        (unsigned long)g_board.enc_loop_us_max,
        fi.valid ? 1U : 0U, (unsigned long)fi.save_count, fi.cog_valid ? 1U : 0U,
        (unsigned long)us.baud, (unsigned long)us.rx_errors, (unsigned long)us.tx_drops,
        (unsigned long)bsp_millis());
    (void)bsp_uart_puts(buf);
}

static void reply_status(void)
{
    reply_board();
    char buf[420];
    for (unsigned i = 0U; i < 2U; ++i) {
        axis_telem_t a;
        snapshot_axis(i, &a);
        const volatile as5600_diag_t *ed = &g_as5600_diag[i];
        const uint8_t stype = g_drv[i].foc.cfg.sensor_type;
        int pos = snprintf(buf, sizeof(buf),
            "M%u st=%s flt=%s mode=%s sens=%s brg=%u z=%lu/%lu pk=%lumA id=%ld iq=%ld(ref=%ld) "
            "vd=%ld vq=%ld rpm=%ld.%ld(ref=%ld.%ld) pos=%ld.%02lddeg(ref=%ld.%02ld) "
            "enc=%lu(ok=%u,cal=%u,dir=%ld,z0=%ld,err=%ld.%02ld) "
            "i2c(p=%u,st=0x%02X,agc=%u,mag=%u,ok=%lu,fail=%lu) cyc=%lu vbus_mm=%lu/%lu(trip=%lu)",
            i + 1U, foc_state_name(a.state), foc_fault_name(a.fault), foc_mode_name(a.mode),
            sensor_type_name(stype),
            (unsigned)a.bridge_on, (unsigned long)a.zero_u, (unsigned long)a.zero_v,
            (unsigned long)a.peak_ma, (long)a.id_ma, (long)a.iq_ma, (long)a.iq_ref_ma,
            (long)a.vd_mv, (long)a.vq_mv,
            (long)(a.rpm_c10 / 10), (long)labs((long)(a.rpm_c10 % 10)),
            (long)(a.rpm_ref_c10 / 10), (long)labs((long)(a.rpm_ref_c10 % 10)),
            (long)(a.pos_cdeg / 100), (long)labs((long)(a.pos_cdeg % 100)),
            (long)(a.pos_ref_cdeg / 100), (long)labs((long)(a.pos_ref_cdeg % 100)),
            (unsigned long)a.enc_raw, (unsigned)a.enc_valid, (unsigned)a.enc_cal,
            (long)a.enc_dir, (long)a.enc_zero_mrad,
            (long)(a.cal_err_cdeg / 100), (long)labs((long)(a.cal_err_cdeg % 100)),
            (unsigned)ed->present, (unsigned)ed->status, (unsigned)ed->agc,
            (unsigned)ed->magnitude, (unsigned long)ed->ok, (unsigned long)ed->fail,
            (unsigned long)a.max_cycles,
            (unsigned long)g_board.vbus_min_mv[i], (unsigned long)g_board.vbus_max_mv[i],
            (unsigned long)g_board.trip_bus_mv[i]);
        if ((stype == (uint8_t)SENSOR_SENSORLESS_SMO) && (pos > 0) && ((size_t)pos < sizeof(buf) - 48U)) {
            pos += snprintf(buf + pos, sizeof(buf) - (size_t)pos,
                " smo(st=%s,emf=%ldmV,err=%ldmrad)",
                foc_smo_stage_name(a.smo_stage), (long)a.smo_emf_mv, (long)a.smo_err_mrad);
        } else if ((stype == (uint8_t)SENSOR_SENSORLESS_FLUX) && (pos > 0) && ((size_t)pos < sizeof(buf) - 56U)) {
            pos += snprintf(buf + pos, sizeof(buf) - (size_t)pos,
                " flux(st=%s,lam=%ld.%02ldmWb,err=%ldmrad)",
                foc_flux_obs_stage_name(a.smo_stage),
                (long)(a.flux_lam_uwb / 1000), (long)labs((long)((a.flux_lam_uwb % 1000) / 10)),
                (long)a.smo_err_mrad);
        }
        if ((pos > 0) && ((size_t)pos < sizeof(buf) - 3U)) {
            buf[pos++] = '\r';
            buf[pos++] = '\n';
            buf[pos]   = '\0';
        }
        (void)bsp_uart_puts(buf);
    }
}

static void reply_params(unsigned i)
{
    const foc_config_t  *c = &g_drv[i].foc.cfg;
    const foc_command_t *m = &g_drv[i].foc.cmd;
    char buf[512];
    (void)snprintf(buf, sizeof(buf),
        "PARAMS M%u mode=%s sensor=%s pp=%u rs=%.3f ls_mh=%.3f flux_mwb=%.3f "
        "curmode=%s curbw=%.1f curkp=%.4f curki=%.1f spdkp=%.5f spdki=%.4f "
        "poskp=%.2f poskd=%.4f posmax=%.1f accel=%.0f pllbw=%.1f lpf=%.1f lag=%.0f "
        "ilim=%.2f vlim=%.1f ocp=%lu calA=%.2f maxrpm=%u ff=%u openvq=%.2f openrpm=%.1f "
        "smo_g=%.1f smo_i=%.2f smo_rpm=%.0f smo_pll=%.0f "
        "flux_g=%.2f flux_i=%.2f flux_rpm=%.0f flux_pll=%.0f flux_slow=%.2f abz_cpr=%lu\r\n",
        i + 1U, foc_mode_name((uint32_t)m->mode), sensor_type_name(c->sensor_type),
        (unsigned)c->pole_pairs, (double)c->rs_ohm, (double)(c->ls_h * 1000.0f),
        (double)(c->flux_wb * 1000.0f),
        (c->cur_loop_mode == (uint8_t)CUR_LOOP_EXPLICIT) ? "PI" : "IMC",
        (double)c->cur_bw_hz, (double)c->cur_kp, (double)c->cur_ki,
        (double)c->spd_kp, (double)c->spd_ki,
        (double)c->pos_kp, (double)c->pos_kd, (double)c->pos_max_rpm,
        (double)c->accel_rpm_s, (double)c->pll_bw_hz, (double)c->spd_lpf_hz,
        (double)c->enc_lag_us, (double)c->iq_limit_a, (double)c->vlim_v,
        (unsigned long)c->ocp_ma, (double)c->cal_current_a, (unsigned)c->max_rpm, (unsigned)c->ff_enable,
        (double)m->open_vq_v, (double)m->open_rpm,
        (double)c->smo_gain_v, (double)c->smo_i_start_a,
        (double)c->smo_handoff_rpm, (double)c->smo_pll_bw_hz,
        (double)c->flux_gain, (double)c->flux_i_start_a,
        (double)c->flux_handoff_rpm, (double)c->flux_pll_bw_hz, (double)c->flux_gain_slow,
        (unsigned long)c->abz_cpr);
    (void)bsp_uart_puts(buf);
}

static void reply_can_show(void)
{
    can_proto_cfg_t cfg;
    can_proto_stats_t st;
    proto_can_get_cfg(&cfg);
    proto_can_get_stats(&st);
    char buf[320];
    (void)snprintf(buf, sizeof(buf),
        "CAN baud=%lu ready=%u auth=%u lb=%u bo=%u stb=%u upload_ms=%u pos=%s tout_ms=%lu "
        "M1(rx=0x%03X,tx=0x%03X,cmds=%lu) M2(rx=0x%03X,tx=0x%03X,cmds=%lu) "
        "rx=%lu tx=%lu ovf=%lu drop=%lu rej=%lu tout=%lu tec=%u rec=%u err=%u\r\n",
        (unsigned long)cfg.baud_kbps, (unsigned)st.hw.ready, (unsigned)cfg.motion_enabled,
        (unsigned)st.hw.loopback, (unsigned)st.hw.bus_off, (unsigned)st.hw.stb_level,
        (unsigned)cfg.upload_period_ms, cfg.pos_multi ? "MULTI" : "SINGLE",
        (unsigned long)cfg.timeout_ms,
        (unsigned)cfg.axis[0].rx_id, (unsigned)cfg.axis[0].master_id, (unsigned long)st.axis_cmds[0],
        (unsigned)cfg.axis[1].rx_id, (unsigned)cfg.axis[1].master_id, (unsigned long)st.axis_cmds[1],
        (unsigned long)st.hw.rx_frames, (unsigned long)st.hw.tx_frames,
        (unsigned long)st.hw.rx_ovf, (unsigned long)st.hw.tx_drop,
        (unsigned long)st.rejected, (unsigned long)st.timeouts,
        (unsigned)st.hw.tec, (unsigned)st.hw.rec, (unsigned)st.hw.err_type);
    (void)bsp_uart_puts(buf);
    (void)snprintf(buf, sizeof(buf),
        "CANRANGE P=%.2f V=%.2f KP=%.3f KD=%.4f T=%.4f\r\n",
        (double)cfg.range.p_max, (double)cfg.range.v_max,
        (double)cfg.range.kp_max, (double)cfg.range.kd_max, (double)cfg.range.t_max);
    (void)bsp_uart_puts(buf);
}

static void reply_comp(unsigned i)
{
    const foc_config_t *c  = &g_drv[i].foc.cfg;
    const foc_cog_t    *cg = &g_drv[i].foc.cog;
    char buf[320];
    (void)snprintf(buf, sizeof(buf),
        "COMP M%u cog_valid=%u cog_pass=%u cog_gain=%.2f cog_rms=%.2f cog_pk=%.2f cog_fric=%.2f "
        "fric_en=%u ic_ma=%.2f bv_ua=%.2f vtrans=%.1f fric_rms=%.2f fric_bias=%.2f "
        "dt_en=%u dt_ns=%.1f dt_blend=%.1f dt_rs=%.3f\r\n",
        i + 1U,
        (unsigned)cg->valid, (unsigned)cg->ilc_passes, (double)c->cog_gain,
        (double)cg->rms_ma, (double)cg->peak_ma, (double)cg->fric_ma,
        (unsigned)c->fric_en, (double)(c->fric_ic_a * 1000.0f),
        (double)(c->fric_bv_a_per_rpm * 1.0e6f), (double)c->fric_vtrans_rpm,
        (double)(c->fric_rms_a * 1000.0f), (double)(c->fric_bias_a * 1000.0f),
        (unsigned)c->dt_en, (double)c->dt_comp_ns,
        (double)(c->dt_blend_a * 1000.0f), (double)c->dt_rs_meas_ohm);
    (void)bsp_uart_puts(buf);
}

static bool check_axis_ready_cal(unsigned i, char *reply, size_t rsz)
{
    if (g_board.ax[i].state != AXIS_READY) {
        (void)snprintf(reply, rsz, "ERR M%u NOT_READY(%s)\r\n", i + 1U, foc_state_name(g_board.ax[i].state));
        (void)bsp_uart_puts(reply);
        return false;
    }
    if (!g_drv[i].foc.obs.valid || !g_drv[i].foc.obs.calibrated) {
        (void)snprintf(reply, rsz, "ERR M%u NOT_CALIBRATED (run CAL %u)\r\n", i + 1U, i + 1U);
        (void)bsp_uart_puts(reply);
        return false;
    }
    return true;
}

static void handle_step_cli(const char *arg)
{
    char reply[160];
    const char *p = skip_ws(arg);
    if (strcmp(p, "DUMP") == 0) {
        if (!g_stepcap.valid || (g_stepcap.total_samples == 0U)) {
            (void)bsp_uart_puts("ERR STEP_EMPTY\r\n");
            return;
        }
        (void)snprintf(reply, sizeof(reply),
            "STEPINFO M%u kind=%s rate=%lu pre=%u n=%u base=%.3f step=%.3f\r\n",
            (unsigned)g_stepcap.axis_idx + 1U, foc_stepcap_kind_name(g_stepcap.kind),
            (unsigned long)g_stepcap.rate_hz, (unsigned)g_stepcap.pre_samples,
            (unsigned)g_stepcap.total_samples, (double)g_stepcap.base_val, (double)g_stepcap.step_val);
        (void)bsp_uart_puts(reply);
        g_step_dump_idx    = 0U;
        g_step_dump_active = true;
        return;
    }

    const uint32_t mask = parse_axis_mask(&p);
    if ((mask != 1U) && (mask != 2U)) {
        (void)bsp_uart_puts("ERR STEP <1|2> <CUR|CURQ|SPD> ... | STEP DUMP\r\n");
        return;
    }
    const unsigned ax = (mask == 1U) ? 0U : 1U;
    if (g_board.ax[ax].state != AXIS_READY) {
        (void)snprintf(reply, sizeof(reply), "ERR M%u NOT_READY(%s)\r\n", ax + 1U, foc_state_name(g_board.ax[ax].state));
        (void)bsp_uart_puts(reply);
        return;
    }
    if (g_stepcap.active) { (void)bsp_uart_puts("ERR STEP_BUSY\r\n"); return; }

    p = skip_ws(p);
    if ((strncmp(p, "CUR ", 4U) == 0) || (strncmp(p, "CURQ ", 5U) == 0)) {
        const bool is_q = (p[3] == 'Q');
        const char *ap = skip_ws(p + (is_q ? 5U : 4U));
        char *ep = NULL;
        const float amp = strtof(ap, &ep);
        const uint32_t n = ((ep != NULL) && (*skip_ws(ep) != '\0')) ? (uint32_t)strtoul(ep, NULL, 10) : 400U;
        const float lim = fminf(g_drv[ax].foc.cfg.iq_limit_a, 0.45f);
        if ((fabsf(amp) < 0.03f) || (fabsf(amp) > lim)) {
            (void)snprintf(reply, sizeof(reply), "ERR STEP CUR amp in [0.03..%.2fA]\r\n", (double)lim);
            (void)bsp_uart_puts(reply);
            return;
        }
        if (!foc_stepcap_arm((uint8_t)ax, is_q ? STEP_KIND_CUR_Q : STEP_KIND_CUR_D, 0.0f, amp, (uint16_t)n)) {
            (void)bsp_uart_puts("ERR STEP_ARM_FAIL\r\n");
            return;
        }
        g_drv[ax].pending = PENDING_STEPCAP;
        (void)snprintf(reply, sizeof(reply), "OK STEP M%u %s amp=%.3fA n=%u\r\n",
                       ax + 1U, is_q ? "CURQ" : "CUR_D", (double)amp, (unsigned)g_stepcap.total_samples);
        (void)bsp_uart_puts(reply);
    } else if (strncmp(p, "SPD ", 4U) == 0) {
        if (!check_axis_ready_cal(ax, reply, sizeof(reply))) { return; }
        char *ep = NULL;
        const float base = strtof(p + 4, &ep);
        const float targ = (ep != NULL) ? strtof(ep, &ep) : 0.0f;
        const uint32_t n = ((ep != NULL) && (*skip_ws(ep) != '\0')) ? (uint32_t)strtoul(ep, NULL, 10) : 500U;
        if ((fabsf(base) > 800.0f) || (fabsf(targ) > 800.0f) || (fabsf(targ - base) < 10.0f)) {
            (void)bsp_uart_puts("ERR STEP <m> SPD <base_rpm> <target_rpm> [n=500]\r\n");
            return;
        }
        if (!foc_stepcap_arm((uint8_t)ax, STEP_KIND_SPD, base, targ, (uint16_t)n)) {
            (void)bsp_uart_puts("ERR STEP_ARM_FAIL\r\n");
            return;
        }
        g_drv[ax].pending = PENDING_STEPCAP;
        (void)snprintf(reply, sizeof(reply), "OK STEP M%u SPD %.1f->%.1fRPM n=%u\r\n",
                       ax + 1U, (double)base, (double)targ, (unsigned)g_stepcap.total_samples);
        (void)bsp_uart_puts(reply);
    } else {
        (void)bsp_uart_puts("ERR STEP <1|2> <CUR amp [n]|CURQ amp [n]|SPD base targ [n]> | STEP DUMP\r\n");
    }
}

static void handle_can_cli(const char *arg)
{
    char reply[160];
    arg = skip_ws(arg);
    if ((arg[0] == '\0') || (strcmp(arg, "SHOW") == 0)) {
        reply_can_show();
    } else if (strcmp(arg, "LOOPBACK") == 0) {
        if (any_bridge_active()) { (void)bsp_uart_puts("ERR STOP_FIRST\r\n"); return; }
        uint32_t ok = 0U; float err = 0.0f;
        const bool pass = proto_can_loopback_selftest(&ok, &err);
        (void)snprintf(reply, sizeof(reply), "%s CAN_LOOPBACK rx=%lu/2 err=%.6f\r\n",
                       pass ? "OK" : "ERR", (unsigned long)ok, (double)err);
        (void)bsp_uart_puts(reply);
    } else if (strncmp(arg, "MODE ", 5U) == 0) {
        const char *m = skip_ws(arg + 5);
        if (strcmp(m, "ENABLE") == 0) {
            if (any_bridge_active()) { (void)bsp_uart_puts("ERR STOP_FIRST\r\n"); return; }
            proto_can_set_authority(true);
            (void)bsp_uart_puts("OK CAN AUTH=ENABLE\r\n");
        } else if (strcmp(m, "DISABLE") == 0) {
            g_drv[0].pending = PENDING_STOP;
            g_drv[1].pending = PENDING_STOP;
            proto_can_set_authority(false);
            (void)bsp_uart_puts("OK CAN AUTH=DISABLE\r\n");
        } else {
            (void)bsp_uart_puts("ERR CAN MODE <ENABLE|DISABLE>\r\n");
        }
    } else if (strncmp(arg, "BAUD ", 5U) == 0) {
        if (any_bridge_active()) { (void)bsp_uart_puts("ERR STOP_FIRST\r\n"); return; }
        const uint32_t b = (uint32_t)strtoul(arg + 5, NULL, 10);
        if (!proto_can_reconfig_baud(b, false)) {
            (void)bsp_uart_puts("ERR CAN BAUD <125|250|500|1000>\r\n");
            return;
        }
        (void)snprintf(reply, sizeof(reply), "OK CAN BAUD=%lu\r\n", (unsigned long)b);
        (void)bsp_uart_puts(reply);
    } else if (strncmp(arg, "ID ", 3U) == 0) {
        if (any_bridge_active()) { (void)bsp_uart_puts("ERR STOP_FIRST\r\n"); return; }
        const char *p = arg + 3;
        char *ep = NULL;
        const unsigned ax = (unsigned)strtoul(p, &ep, 10);
        const uint32_t rx = (ep != NULL) ? (uint32_t)strtoul(ep, &ep, 0) : 0U;
        const uint32_t tx = (ep != NULL) ? (uint32_t)strtoul(ep, NULL, 0) : 0U;
        if ((ax < 1U) || (ax > 2U) || (rx > 0x7FFU) || (tx > 0x7FFU) || (rx == tx)) {
            (void)bsp_uart_puts("ERR CAN ID <1|2> <rx_id> <master_id>\r\n");
            return;
        }
        proto_can_set_ids(ax - 1U, (uint16_t)rx, (uint16_t)tx);
        (void)snprintf(reply, sizeof(reply), "OK CAN ID M%u rx=0x%03X master=0x%03X\r\n",
                       ax, (unsigned)rx, (unsigned)tx);
        (void)bsp_uart_puts(reply);
    } else if (strncmp(arg, "UPLOAD ", 7U) == 0) {
        const uint32_t ms = (uint32_t)strtoul(arg + 7, NULL, 10);
        if (ms > 5000U) { (void)bsp_uart_puts("ERR CAN UPLOAD <0|5..5000>\r\n"); return; }
        proto_can_set_upload((uint16_t)ms);
        (void)snprintf(reply, sizeof(reply), "OK CAN UPLOAD=%lums\r\n", (unsigned long)ms);
        (void)bsp_uart_puts(reply);
    } else if (strncmp(arg, "POS ", 4U) == 0) {
        const char *m = skip_ws(arg + 4);
        if (strcmp(m, "SINGLE") == 0)      { proto_can_set_pos_multi(false); (void)bsp_uart_puts("OK CAN POS=SINGLE\r\n"); }
        else if (strcmp(m, "MULTI") == 0)  { proto_can_set_pos_multi(true);  (void)bsp_uart_puts("OK CAN POS=MULTI\r\n"); }
        else                               { (void)bsp_uart_puts("ERR CAN POS <SINGLE|MULTI>\r\n"); }
    } else if (strncmp(arg, "PRESET ", 7U) == 0) {
        const char *m = skip_ws(arg + 7);
        if (strcmp(m, "2208") == 0)     { proto_can_set_preset(false); (void)bsp_uart_puts("OK CAN PRESET=2208\r\n"); }
        else if (strcmp(m, "STD") == 0) { proto_can_set_preset(true);  (void)bsp_uart_puts("OK CAN PRESET=STD\r\n"); }
        else                            { (void)bsp_uart_puts("ERR CAN PRESET <2208|STD>\r\n"); }
    } else if (strncmp(arg, "TIMEOUT ", 8U) == 0) {
        const uint32_t ms = (uint32_t)strtoul(arg + 8, NULL, 10);
        proto_can_set_timeout(ms);
        (void)snprintf(reply, sizeof(reply), "OK CAN TIMEOUT=%lums\r\n", (unsigned long)ms);
        (void)bsp_uart_puts(reply);
    } else if (strcmp(arg, "FEEDBACK") == 0) {
        (void)proto_can_send_feedback(0U);
        (void)proto_can_send_feedback(1U);
        (void)bsp_uart_puts("OK CAN FEEDBACK SENT\r\n");
    } else {
        (void)bsp_uart_puts("ERR CAN <SHOW|MODE|BAUD|ID|UPLOAD|POS|PRESET|TIMEOUT|FEEDBACK|LOOPBACK>\r\n");
    }
}

static void handle_tune_cli(const char *arg)
{
    char reply[160];
    const char *p = arg;
    const uint32_t mask = parse_axis_mask(&p);
    p = skip_ws(p);
    if (mask == 0U) { (void)bsp_uart_puts("ERR TUNE <1|2|ALL> <CUR|CURPI|SPD|POS|OBS> ...\r\n"); return; }

    if (strncmp(p, "CUR ", 4U) == 0) {
        const float bw = strtof(p + 4, NULL);
        if ((bw < 20.0f) || (bw > 1000.0f)) { (void)bsp_uart_puts("ERR CUR BW [20..1000]\r\n"); return; }
        __disable_irq();
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) {
                g_drv[i].foc.cfg.cur_loop_mode = (uint8_t)CUR_LOOP_IMC;
                g_drv[i].foc.cfg.cur_bw_hz     = bw;
                foc_config_sync_imc_gains(&g_drv[i].foc.cfg);
            }
        }
        __enable_irq();
        (void)snprintf(reply, sizeof(reply), "OK TUNE CUR IMC bw=%.1fHz\r\n", (double)bw);
        (void)bsp_uart_puts(reply);
    } else if (strncmp(p, "CURPI ", 6U) == 0) {
        char *ep = NULL;
        const float kp = strtof(p + 6, &ep);
        const float ki = (ep != NULL) ? strtof(ep, NULL) : -1.0f;
        if ((kp < 0.01f) || (kp > 100.0f) || (ki < 0.0f) || (ki > 50000.0f)) {
            (void)bsp_uart_puts("ERR TUNE <m> CURPI <kp> <ki>\r\n");
            return;
        }
        __disable_irq();
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) {
                g_drv[i].foc.cfg.cur_loop_mode = (uint8_t)CUR_LOOP_EXPLICIT;
                g_drv[i].foc.cfg.cur_kp        = kp;
                g_drv[i].foc.cfg.cur_ki        = ki;
            }
        }
        __enable_irq();
        (void)snprintf(reply, sizeof(reply), "OK TUNE CUR PI kp=%.4f ki=%.1f\r\n", (double)kp, (double)ki);
        (void)bsp_uart_puts(reply);
    } else if (strncmp(p, "SPD ", 4U) == 0) {
        char *ep = NULL;
        const float kp  = strtof(p + 4, &ep);
        const float ki  = (ep != NULL) ? strtof(ep, &ep) : -1.0f;
        const float acc = ((ep != NULL) && (*skip_ws(ep) != '\0')) ? strtof(ep, NULL) : -1.0f;
        if ((kp < 0.0f) || (kp > 5.0f) || (ki < 0.0f) || (ki > 500.0f)) {
            (void)bsp_uart_puts("ERR TUNE <m> SPD <kp> <ki> [accel_rpm_s]\r\n");
            return;
        }
        __disable_irq();
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) {
                g_drv[i].foc.cfg.spd_kp = kp;
                g_drv[i].foc.cfg.spd_ki = ki;
                if ((acc >= 10.0f) && (acc <= 50000.0f)) { g_drv[i].foc.cfg.accel_rpm_s = acc; }
            }
        }
        __enable_irq();
        (void)snprintf(reply, sizeof(reply), "OK TUNE SPD kp=%.5f ki=%.4f\r\n", (double)kp, (double)ki);
        (void)bsp_uart_puts(reply);
    } else if (strncmp(p, "POS ", 4U) == 0) {
        char *ep = NULL;
        const float kp   = strtof(p + 4, &ep);
        const float kd   = (ep != NULL) ? strtof(ep, &ep) : 0.0f;
        const float vmax = ((ep != NULL) && (*skip_ws(ep) != '\0')) ? strtof(ep, NULL) : -1.0f;
        if ((kp < 0.0f) || (kp > 500.0f) || (kd < 0.0f) || (kd > 50.0f)) {
            (void)bsp_uart_puts("ERR TUNE <m> POS <kp> <kd> [max_rpm]\r\n");
            return;
        }
        __disable_irq();
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) {
                g_drv[i].foc.cfg.pos_kp = kp;
                g_drv[i].foc.cfg.pos_kd = kd;
                if ((vmax >= 5.0f) && (vmax <= FOC_ABS_MAX_RPM)) { g_drv[i].foc.cfg.pos_max_rpm = vmax; }
            }
        }
        __enable_irq();
        (void)snprintf(reply, sizeof(reply), "OK TUNE POS kp=%.2f kd=%.4f\r\n", (double)kp, (double)kd);
        (void)bsp_uart_puts(reply);
    } else if (strncmp(p, "OBS ", 4U) == 0) {
        char *ep = NULL;
        const float pll = strtof(p + 4, &ep);
        const float lpf = (ep != NULL) ? strtof(ep, &ep) : 0.0f;
        const float lag = ((ep != NULL) && (*skip_ws(ep) != '\0')) ? strtof(ep, NULL) : -1.0f;
        if ((pll < 5.0f) || (pll > 250.0f) || (lpf < 5.0f) || (lpf > 350.0f)) {
            (void)bsp_uart_puts("ERR TUNE <m> OBS <pll_bw> <spd_lpf> [lag_us]\r\n");
            return;
        }
        __disable_irq();
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) {
                g_drv[i].foc.cfg.pll_bw_hz  = pll;
                g_drv[i].foc.cfg.spd_lpf_hz = lpf;
                if ((lag >= 0.0f) && (lag <= 1500.0f)) { g_drv[i].foc.cfg.enc_lag_us = lag; }
            }
        }
        __enable_irq();
        (void)snprintf(reply, sizeof(reply), "OK TUNE OBS pll=%.1f lpf=%.1f\r\n", (double)pll, (double)lpf);
        (void)bsp_uart_puts(reply);
    } else if (strncmp(p, "FF ", 3U) == 0) {
        const uint32_t en = (uint32_t)strtoul(p + 3, NULL, 10);
        __disable_irq();
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) { g_drv[i].foc.cfg.ff_enable = (en != 0U) ? 1U : 0U; }
        }
        __enable_irq();
        (void)snprintf(reply, sizeof(reply), "OK TUNE FF=%u\r\n", (en != 0U) ? 1U : 0U);
        (void)bsp_uart_puts(reply);
    } else {
        (void)bsp_uart_puts("ERR TUNE <m> <CUR|CURPI|SPD|POS|OBS|FF>\r\n");
    }
}

static void handle_cli(char *cmd, uint32_t now_ms)
{
    str_toupper(cmd);
    const char *s = skip_ws(cmd);
    if (*s == '\0') { return; }

    char reply[192];

    if (strcmp(s, "PING") == 0) {
        (void)snprintf(reply, sizeof(reply), "PONG %s proto=%s hw=%s\r\n",
                       CMFOC_RELEASE_TAG, CMFOC_PROTO_VER_STR, CMFOC_HW_REV_STR);
        (void)bsp_uart_puts(reply);
    } else if (strcmp(s, "VERSION") == 0) {
        reply_version();
    } else if (strcmp(s, "BOARD") == 0) {
        reply_board();
    } else if (strcmp(s, "STATUS") == 0) {
        reply_status();
    } else if (strncmp(s, "PARAMS", 6U) == 0) {
        const char *p = s + 6;
        uint32_t mask = parse_axis_mask(&p);
        if (mask == 0U) { mask = 3U; }
        if (mask & 1U) { reply_params(0U); }
        if (mask & 2U) { reply_params(1U); }
    } else if (strcmp(s, "ENCDIAG") == 0) {
        for (unsigned i = 0U; i < 2U; ++i) {
            (void)enc_as5600_read_diag(i);
            const volatile as5600_diag_t *ed = &g_as5600_diag[i];
            (void)snprintf(reply, sizeof(reply),
                "ENCDIAG M%u present=%u conf=0x%04X status=0x%02X agc=%u mag=%u ok=%lu fail=%lu rst=%lu clr=%lu\r\n",
                i + 1U, (unsigned)ed->present, (unsigned)ed->conf, (unsigned)ed->status,
                (unsigned)ed->agc, (unsigned)ed->magnitude,
                (unsigned long)ed->ok, (unsigned long)ed->fail,
                (unsigned long)ed->restarts, (unsigned long)ed->bus_clears);
            (void)bsp_uart_puts(reply);
        }
    } else if (strncmp(s, "TELEM ", 6U) == 0) {
        const char *p = skip_ws(s + 6);
        if (strcmp(p, "OFF") == 0) {
            g_telem_mode = TELEM_OFF;
            (void)bsp_uart_puts("OK TELEM OFF\r\n");
        } else if ((strncmp(p, "BIN", 3U) == 0) || (strncmp(p, "CSV", 3U) == 0)) {
            const telem_mode_t m = (p[0] == 'B') ? TELEM_BIN : TELEM_CSV;
            const char *hp = skip_ws(p + 3);
            uint32_t hz = (*hp != '\0') ? (uint32_t)strtoul(hp, NULL, 10) : 200U;
            if (hz < 5U)    { hz = 5U; }
            if (hz > 1000U) { hz = 1000U; }
            if ((m == TELEM_CSV) && (hz > 250U)) { hz = 250U; }
            g_telem_hz      = hz;
            g_telem_mode    = m;
            g_last_telem_t1 = bsp_timer1_ticks();
            (void)snprintf(reply, sizeof(reply), "OK TELEM %s %luHz\r\n",
                           (m == TELEM_BIN) ? "BIN" : "CSV", (unsigned long)hz);
            (void)bsp_uart_puts(reply);
        } else {
            (void)bsp_uart_puts("ERR TELEM <OFF|BIN|CSV> [hz]\r\n");
        }
    } else if (strncmp(s, "KEEP", 4U) == 0) {
        const char *p = skip_ws(s + 4);
        if (strcmp(p, "OFF") == 0) {
            g_keep_armed = false;
            (void)bsp_uart_puts("OK KEEP OFF\r\n");
        } else {
            if (*p != '\0') {
                const uint32_t ms = (uint32_t)strtoul(p, NULL, 10);
                if (ms >= 200U && ms <= 30000U) { g_keep_timeout_ms = ms; }
            }
            g_keep_armed   = true;
            g_last_keep_ms = now_ms;
            (void)bsp_uart_puts("OK KEEP\r\n");
        }
    } else if (strncmp(s, "STOP", 4U) == 0) {
        const char *p = s + 4;
        uint32_t mask = parse_axis_mask(&p);
        if (mask == 0U) { mask = 3U; }
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) { g_drv[i].pending = PENDING_STOP; }
        }
        /* Serial STOP safely revokes CAN motion authority (queries still work) */
        if (mask == 3U) { proto_can_set_authority(false); }
        (void)snprintf(reply, sizeof(reply), "OK STOP mask=%lu\r\n", (unsigned long)mask);
        (void)bsp_uart_puts(reply);
    } else if (strncmp(s, "CLEAR", 5U) == 0) {
        const char *p = s + 5;
        uint32_t mask = parse_axis_mask(&p);
        if (mask == 0U) { mask = 3U; }
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) { g_drv[i].pending = PENDING_CLEAR; }
        }
        (void)snprintf(reply, sizeof(reply), "OK CLEAR mask=%lu\r\n", (unsigned long)mask);
        (void)bsp_uart_puts(reply);
    } else if (strncmp(s, "START ", 6U) == 0) {
        const char *p = s + 6;
        const uint32_t mask = parse_axis_mask(&p);
        if (mask == 0U) { (void)bsp_uart_puts("ERR START <1|2|ALL>\r\n"); return; }
        for (unsigned i = 0U; i < 2U; ++i) {
            if (!(mask & (1U << i))) { continue; }
            if (g_board.ax[i].state != AXIS_READY) {
                (void)snprintf(reply, sizeof(reply), "ERR M%u NOT_READY(%s)\r\n",
                               i + 1U, foc_state_name(g_board.ax[i].state));
                (void)bsp_uart_puts(reply);
                return;
            }
            const ctrl_mode_t m  = g_drv[i].foc.cmd.mode;
            const bool is_sl     = sensor_type_is_sensorless(g_drv[i].foc.cfg.sensor_type);
            if (is_sl) {
                if ((m == MODE_POS) || (m == MODE_MIT)) {
                    (void)snprintf(reply, sizeof(reply),
                        "ERR M%u SENSORLESS_NEEDS_SPEED_OR_TORQUE (not %s)\r\n",
                        i + 1U, foc_mode_name((uint32_t)m));
                    (void)bsp_uart_puts(reply);
                    return;
                }
            } else if ((m != MODE_OPEN) && (m != MODE_OFF)) {
                if (!g_drv[i].foc.obs.valid) {
                    (void)snprintf(reply, sizeof(reply),
                        "ERR M%u NO_ENCODER (connect encoder or run SENSOR %u SENSORLESS|FLUX)\r\n",
                        i + 1U, i + 1U);
                    (void)bsp_uart_puts(reply);
                    return;
                }
                if (!g_drv[i].foc.obs.calibrated) {
                    (void)snprintf(reply, sizeof(reply), "ERR M%u NOT_CALIBRATED (run CAL %u)\r\n",
                                   i + 1U, i + 1U);
                    (void)bsp_uart_puts(reply);
                    return;
                }
            }
        }
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) { g_drv[i].pending = PENDING_START; }
        }
        (void)snprintf(reply, sizeof(reply), "OK START mask=%lu\r\n", (unsigned long)mask);
        (void)bsp_uart_puts(reply);
    } else if (strncmp(s, "MODE ", 5U) == 0) {
        const char *p = s + 5;
        const uint32_t mask = parse_axis_mask(&p);
        p = skip_ws(p);
        if (mask == 0U) { (void)bsp_uart_puts("ERR MODE <1|2|ALL> <OFF|OPEN|TORQUE|SPEED|POS|MIT>\r\n"); return; }
        ctrl_mode_t nm = MODE_OFF;
        if      (strcmp(p, "OFF") == 0)    { nm = MODE_OFF; }
        else if (strcmp(p, "OPEN") == 0)   { nm = MODE_OPEN; }
        else if (strcmp(p, "TORQUE") == 0) { nm = MODE_TORQUE; }
        else if (strcmp(p, "SPEED") == 0)  { nm = MODE_SPEED; }
        else if (strcmp(p, "POS") == 0)    { nm = MODE_POS; }
        else if (strcmp(p, "MIT") == 0)    { nm = MODE_MIT; }
        else { (void)bsp_uart_puts("ERR MODE <OFF|OPEN|TORQUE|SPEED|POS|MIT>\r\n"); return; }
        for (unsigned i = 0U; i < 2U; ++i) {
            if ((mask & (1U << i)) && (g_board.ax[i].bridge_on != 0U) &&
                ((nm == MODE_OPEN) || (g_drv[i].foc.cmd.mode == MODE_OPEN))) {
                (void)bsp_uart_puts("ERR STOP_BEFORE_OPEN_SWITCH\r\n");
                return;
            }
        }
        float pos_init[2] = { 0.0f, 0.0f };
        if (nm == MODE_POS) {
            for (unsigned i = 0U; i < 2U; ++i) {
                if (mask & (1U << i)) {
                    pos_init[i] = (float)foc_observer_pos_deg_rel(&g_drv[i].foc.obs);
                }
            }
        }
        __disable_irq();
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) {
                g_drv[i].foc.cmd.mode = nm;
                if (nm == MODE_POS) {
                    g_drv[i].foc.cmd.target_pos_deg = pos_init[i];
                }
            }
        }
        __enable_irq();
        (void)snprintf(reply, sizeof(reply), "OK MODE=%s mask=%lu\r\n", foc_mode_name((uint32_t)nm), (unsigned long)mask);
        (void)bsp_uart_puts(reply);
    } else if (strncmp(s, "OPEN ", 5U) == 0) {
        const char *p = s + 5;
        const uint32_t mask = parse_axis_mask(&p);
        char *ep = NULL;
        const float vq  = strtof(p, &ep);
        const float rpm = (ep != NULL) ? strtof(ep, &ep) : 0.0f;
        const float vd  = ((ep != NULL) && (*skip_ws(ep) != '\0')) ? strtof(ep, NULL) : 0.0f;
        if ((mask == 0U) || (fabsf(vq) > 6.0f) || (fabsf(vd) > 6.0f) || (fabsf(rpm) > 300.0f)) {
            (void)bsp_uart_puts("ERR OPEN <1|2|ALL> <vq_V[-6..6]> <rpm[-300..300]> [vd_V]\r\n");
            return;
        }
        __disable_irq();
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) {
                g_drv[i].foc.cmd.open_vq_v = vq;
                g_drv[i].foc.cmd.open_vd_v = vd;
                g_drv[i].foc.cmd.open_rpm  = rpm;
            }
        }
        __enable_irq();
        (void)snprintf(reply, sizeof(reply), "OK OPEN vq=%.2fV vd=%.2fV rpm=%.1f\r\n",
                       (double)vq, (double)vd, (double)rpm);
        (void)bsp_uart_puts(reply);
    } else if (strncmp(s, "IQ ", 3U) == 0) {
        const char *p = s + 3;
        const uint32_t mask = parse_axis_mask(&p);
        const float iq = strtof(p, NULL);
        if ((mask == 0U) || (fabsf(iq) > BSP_HARD_IQ_LIM_A)) {
            (void)bsp_uart_puts("ERR IQ <1|2|ALL> <amps>\r\n");
            return;
        }
        __disable_irq();
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) {
                g_drv[i].foc.cmd.mode        = MODE_TORQUE;
                g_drv[i].foc.cmd.target_iq_a = iq;
            }
        }
        __enable_irq();
        (void)snprintf(reply, sizeof(reply), "OK IQ=%.3fA mask=%lu\r\n", (double)iq, (unsigned long)mask);
        (void)bsp_uart_puts(reply);
    } else if (strncmp(s, "RPM ", 4U) == 0) {
        const char *p = s + 4;
        const uint32_t mask = parse_axis_mask(&p);
        const float rpm = strtof(p, NULL);
        if ((mask == 0U) || !isfinite(rpm) || (fabsf(rpm) > FOC_ABS_MAX_RPM)) {
            (void)bsp_uart_puts("ERR RPM <1|2|ALL> <rpm>\r\n");
            return;
        }
        __disable_irq();
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) {
                const uint16_t lim = g_drv[i].foc.cfg.max_rpm;
                const float r_cmd  = (lim > 0U) ? foc_clipf(rpm, -(float)lim, (float)lim) : rpm;
                g_drv[i].foc.cmd.mode       = MODE_SPEED;
                g_drv[i].foc.cmd.target_rpm = r_cmd;
            }
        }
        __enable_irq();
        (void)snprintf(reply, sizeof(reply), "OK RPM=%.1f mask=%lu\r\n", (double)rpm, (unsigned long)mask);
        (void)bsp_uart_puts(reply);
    } else if (strncmp(s, "POS ", 4U) == 0) {
        const char *p = s + 4;
        const uint32_t mask = parse_axis_mask(&p);
        const float deg = strtof(p, NULL);
        if (mask == 0U) { (void)bsp_uart_puts("ERR POS <1|2|ALL> <deg>\r\n"); return; }
        __disable_irq();
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) {
                g_drv[i].foc.cmd.mode           = MODE_POS;
                g_drv[i].foc.cmd.target_pos_deg = deg;
            }
        }
        __enable_irq();
        (void)snprintf(reply, sizeof(reply), "OK POS=%.2fdeg mask=%lu\r\n", (double)deg, (unsigned long)mask);
        (void)bsp_uart_puts(reply);
    } else if (strncmp(s, "ZERO", 4U) == 0) {
        const char *p = s + 4;
        uint32_t mask = parse_axis_mask(&p);
        if (mask == 0U) { mask = 3U; }
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) {
                foc_observer_zero_position(&g_drv[i].foc.obs);
            }
        }
        __disable_irq();
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) {
                g_drv[i].foc.cmd.target_pos_deg = 0.0f;
                g_drv[i].foc.cmd.mit_p_des      = 0.0f;
            }
        }
        __enable_irq();
        (void)snprintf(reply, sizeof(reply), "OK ZERO mask=%lu\r\n", (unsigned long)mask);
        (void)bsp_uart_puts(reply);
    } else if (strncmp(s, "MIT ", 4U) == 0) {
        const char *p = s + 4;
        const uint32_t mask = parse_axis_mask(&p);
        char *ep = NULL;
        const float pdes = strtof(p, &ep);
        const float vdes = (ep != NULL) ? strtof(ep, &ep) : 0.0f;
        const float kp   = (ep != NULL) ? strtof(ep, &ep) : 0.0f;
        const float kd   = (ep != NULL) ? strtof(ep, &ep) : 0.0f;
        const float tff  = (ep != NULL) ? strtof(ep, NULL) : 0.0f;
        if ((mask == 0U) || (kp < 0.0f) || (kd < 0.0f)) {
            (void)bsp_uart_puts("ERR MIT <1|2|ALL> <p_rad> <v_rads> <kp> <kd> <tff>\r\n");
            return;
        }
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) { can_cb_mit_cmd(i, pdes, vdes, kp, kd, tff); }
        }
        (void)snprintf(reply, sizeof(reply), "OK MIT p=%.3f v=%.2f kp=%.3f kd=%.4f t=%.4f\r\n",
                       (double)pdes, (double)vdes, (double)kp, (double)kd, (double)tff);
        (void)bsp_uart_puts(reply);
    } else if (strncmp(s, "CAL ", 4U) == 0) {
        const char *p = s + 4;
        const uint32_t mask = parse_axis_mask(&p);
        if (mask == 0U) { (void)bsp_uart_puts("ERR CAL <1|2|ALL>\r\n"); return; }
        for (unsigned i = 0U; i < 2U; ++i) {
            if ((mask & (1U << i)) && (g_board.ax[i].state != AXIS_READY)) {
                (void)snprintf(reply, sizeof(reply), "ERR M%u NOT_READY\r\n", i + 1U);
                (void)bsp_uart_puts(reply);
                return;
            }
            if ((mask & (1U << i)) && (!g_drv[i].foc.obs.valid)) {
                (void)snprintf(reply, sizeof(reply), "ERR M%u NO_ENCODER\r\n", i + 1U);
                (void)bsp_uart_puts(reply);
                return;
            }
        }
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) { g_drv[i].pending = PENDING_ALIGN; }
        }
        (void)snprintf(reply, sizeof(reply), "OK CAL STARTED mask=%lu\r\n", (unsigned long)mask);
        (void)bsp_uart_puts(reply);
    } else if (strncmp(s, "MOTOR ", 6U) == 0) {
        if (any_bridge_active()) { (void)bsp_uart_puts("ERR STOP_FIRST\r\n"); return; }
        const char *p = s + 6;
        const uint32_t mask = parse_axis_mask(&p);
        char *ep = NULL;
        const unsigned pp   = (unsigned)strtoul(p, &ep, 10);
        const float rs      = (ep != NULL) ? strtof(ep, &ep) : 0.0f;
        const float ls_mh   = (ep != NULL) ? strtof(ep, &ep) : 0.0f;
        const float fl_mwb  = (ep != NULL) ? strtof(ep, NULL) : 0.0f;
        if ((mask == 0U) || (pp < 1U) || (pp > 64U) || (rs < 0.02f) || (rs > 200.0f) ||
            (ls_mh < 0.005f) || (ls_mh > 500.0f) || (fl_mwb < 0.1f) || (fl_mwb > 500.0f)) {
            (void)bsp_uart_puts("ERR MOTOR <1|2|ALL> <pp> <Rs_ohm> <Ls_mH> <flux_mWb>\r\n");
            return;
        }
        __disable_irq();
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) {
                foc_config_t *c = &g_drv[i].foc.cfg;
                c->pole_pairs = (uint8_t)pp;
                c->rs_ohm     = rs;
                c->ls_h       = ls_mh * 1e-3f;
                c->flux_wb    = fl_mwb * 1e-3f;
                if (c->cur_loop_mode == (uint8_t)CUR_LOOP_IMC) { foc_config_sync_imc_gains(c); }
            }
        }
        __enable_irq();
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) {
                foc_smo_sync_model(&g_drv[i].foc.smo, &g_drv[i].foc.cfg);
                foc_flux_obs_sync_model(&g_drv[i].foc.flux_obs, &g_drv[i].foc.cfg);
            }
        }
        (void)snprintf(reply, sizeof(reply), "OK MOTOR pp=%u Rs=%.3f Ls=%.3fmH Flux=%.3fmWb\r\n",
                       pp, (double)rs, (double)ls_mh, (double)fl_mwb);
        (void)bsp_uart_puts(reply);
    } else if (strncmp(s, "SENSOR ", 7U) == 0) {
        if (any_bridge_active()) { (void)bsp_uart_puts("ERR STOP_FIRST\r\n"); return; }
        const char *p = s + 7;
        const uint32_t mask = parse_axis_mask(&p);
        p = skip_ws(p);
        if (mask == 0U) { (void)bsp_uart_puts("ERR SENSOR <1|2|ALL> <AS5600|SPI|ABZ|SENSORLESS|FLUX>\r\n"); return; }
        uint8_t ntype = 0xFFU;
        if      (strcmp(p, "AS5600") == 0)     { ntype = (uint8_t)SENSOR_AS5600_I2C; }
        else if (strcmp(p, "SPI") == 0)        { ntype = (uint8_t)SENSOR_SPI_MAG; }
        else if (strcmp(p, "ABZ") == 0)        { ntype = (uint8_t)SENSOR_ABZ_ENC; }
        else if ((strcmp(p, "SENSORLESS") == 0) || (strcmp(p, "SMO") == 0)) {
            ntype = (uint8_t)SENSOR_SENSORLESS_SMO;
        } else if ((strcmp(p, "FLUX") == 0) || (strcmp(p, "NFO") == 0) || (strcmp(p, "ORTEGA") == 0)) {
            ntype = (uint8_t)SENSOR_SENSORLESS_FLUX;
        } else {
            (void)bsp_uart_puts("ERR SENSOR <1|2|ALL> <AS5600|SPI|ABZ|SENSORLESS|FLUX>\r\n");
            return;
        }
        if (!sensor_type_supported_now(ntype)) {
            (void)snprintf(reply, sizeof(reply), "ERR SENSOR_%s_NEEDS_CMFOC31\r\n", p);
            (void)bsp_uart_puts(reply);
            return;
        }
        __disable_irq();
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) {
                g_drv[i].foc.cfg.sensor_type = ntype;
            }
        }
        __enable_irq();
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) {
                foc_smo_sync_model(&g_drv[i].foc.smo, &g_drv[i].foc.cfg);
                foc_flux_obs_sync_model(&g_drv[i].foc.flux_obs, &g_drv[i].foc.cfg);
            }
        }
        (void)snprintf(reply, sizeof(reply), "OK SENSOR=%s mask=%lu\r\n",
                       sensor_type_name(ntype), (unsigned long)mask);
        (void)bsp_uart_puts(reply);
    } else if (strncmp(s, "FLUX ", 5U) == 0) {
        if (any_bridge_active()) { (void)bsp_uart_puts("ERR STOP_FIRST\r\n"); return; }
        const char *p = s + 5;
        const uint32_t mask = parse_axis_mask(&p);
        char *ep = NULL;
        const float gain     = strtof(p, &ep);
        const float istart_a = (ep != NULL) ? strtof(ep, &ep) : 0.0f;
        const float ho_rpm   = (ep != NULL) ? strtof(ep, &ep) : 0.0f;
        const float pll_hz   = ((ep != NULL) && (*skip_ws(ep) != '\0')) ? strtof(ep, &ep) : FOC_DEF_FLUX_PLL_BW_HZ;
        const float g_slow   = ((ep != NULL) && (*skip_ws(ep) != '\0')) ? strtof(ep, NULL) : FOC_DEF_FLUX_GAIN_SLOW;
        if ((mask == 0U) || (gain < 0.10f) || (gain > 10.0f) ||
            (istart_a < 0.10f) || (istart_a > BSP_HARD_CAL_A) ||
            (ho_rpm < 30.0f) || (ho_rpm > 1500.0f) ||
            (pll_hz < 10.0f) || (pll_hz > 300.0f) ||
            (g_slow < 0.05f) || (g_slow > 1.0f)) {
            (void)bsp_uart_puts("ERR FLUX <1|2|ALL> <gain[0.1..10]> <i_start_A[0.1..hard_cal]> <handoff_rpm[30..1500]> [pll_hz[10..300]] [gain_slow[0.05..1.0]]\r\n");
            return;
        }
        __disable_irq();
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) {
                foc_config_t *c     = &g_drv[i].foc.cfg;
                c->flux_gain        = gain;
                c->flux_i_start_a   = istart_a;
                c->flux_handoff_rpm = ho_rpm;
                c->flux_pll_bw_hz   = pll_hz;
                c->flux_gain_slow   = g_slow;
            }
        }
        __enable_irq();
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) { foc_flux_obs_sync_model(&g_drv[i].foc.flux_obs, &g_drv[i].foc.cfg); }
        }
        (void)snprintf(reply, sizeof(reply), "OK FLUX gain=%.2f istart=%.2fA handoff=%.0fRPM pll=%.0fHz slow=%.2f\r\n",
                       (double)gain, (double)istart_a, (double)ho_rpm, (double)pll_hz, (double)g_slow);
        (void)bsp_uart_puts(reply);
    } else if (strncmp(s, "SMO ", 4U) == 0) {
        if (any_bridge_active()) { (void)bsp_uart_puts("ERR STOP_FIRST\r\n"); return; }
        const char *p = s + 4;
        const uint32_t mask = parse_axis_mask(&p);
        char *ep = NULL;
        const float gain_v   = strtof(p, &ep);
        const float istart_a = (ep != NULL) ? strtof(ep, &ep) : 0.0f;
        const float ho_rpm   = (ep != NULL) ? strtof(ep, &ep) : 0.0f;
        const float pll_hz   = ((ep != NULL) && (*skip_ws(ep) != '\0')) ? strtof(ep, NULL) : FOC_DEF_SMO_PLL_BW_HZ;
        if ((mask == 0U) || (gain_v < 0.8f) || (gain_v > 24.0f) ||
            (istart_a < 0.10f) || (istart_a > BSP_HARD_CAL_A) ||
            (ho_rpm < 60.0f) || (ho_rpm > 1500.0f) ||
            (pll_hz < 10.0f) || (pll_hz > 200.0f)) {
            (void)bsp_uart_puts("ERR SMO <1|2|ALL> <gain_V[0.8..24]> <i_start_A[0.1..0.8]> <handoff_rpm[60..1500]> [pll_hz[10..200]]\r\n");
            return;
        }
        __disable_irq();
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) {
                foc_config_t *c    = &g_drv[i].foc.cfg;
                c->smo_gain_v      = gain_v;
                c->smo_i_start_a   = istart_a;
                c->smo_handoff_rpm = ho_rpm;
                c->smo_pll_bw_hz   = pll_hz;
            }
        }
        __enable_irq();
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) { foc_smo_sync_model(&g_drv[i].foc.smo, &g_drv[i].foc.cfg); }
        }
        (void)snprintf(reply, sizeof(reply), "OK SMO gain=%.1fV istart=%.2fA handoff=%.0fRPM pll=%.0fHz\r\n",
                       (double)gain_v, (double)istart_a, (double)ho_rpm, (double)pll_hz);
        (void)bsp_uart_puts(reply);
    } else if (strncmp(s, "ABZ ", 4U) == 0) {
        if (any_bridge_active()) { (void)bsp_uart_puts("ERR STOP_FIRST\r\n"); return; }
        const char *p = s + 4;
        const uint32_t mask = parse_axis_mask(&p);
        const uint32_t cpr  = (uint32_t)strtoul(p, NULL, 10);
        if ((mask == 0U) || (cpr < 64U) || (cpr > 65536U)) {
            (void)bsp_uart_puts("ERR ABZ <1|2|ALL> <cpr[64..65536]>\r\n");
            return;
        }
        __disable_irq();
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) {
                g_drv[i].foc.cfg.abz_cpr      = cpr;
                g_drv[i].foc.obs.seeded       = 0U;
                g_drv[i].foc.obs.glitch_count = 0U;
            }
        }
        __enable_irq();
        (void)snprintf(reply, sizeof(reply), "OK ABZ cpr=%lu mask=%lu\r\n", (unsigned long)cpr, (unsigned long)mask);
        (void)bsp_uart_puts(reply);
    } else if (strncmp(s, "MAXRPM ", 7U) == 0) {
        const char *p = s + 7;
        const uint32_t mask = parse_axis_mask(&p);
        const uint32_t mr   = (uint32_t)strtoul(p, NULL, 10);
        if ((mask == 0U) || ((mr != 0U) && ((mr < 60U) || (mr > 60000U)))) {
            (void)bsp_uart_puts("ERR MAXRPM <1|2|ALL> <0(unlimited)|60..60000>\r\n");
            return;
        }
        __disable_irq();
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) { g_drv[i].foc.cfg.max_rpm = (uint16_t)mr; }
        }
        __enable_irq();
        (void)snprintf(reply, sizeof(reply), "OK MAXRPM=%lu mask=%lu\r\n", (unsigned long)mr, (unsigned long)mask);
        (void)bsp_uart_puts(reply);
    } else if (strncmp(s, "LIMIT ", 6U) == 0) {
        const char *p = s + 6;
        const uint32_t mask = parse_axis_mask(&p);
        char *ep = NULL;
        const float iq   = strtof(p, &ep);
        const float vl   = ((ep != NULL) && (*skip_ws(ep) != '\0')) ? strtof(ep, &ep) : -1.0f;
        const uint32_t o = ((ep != NULL) && (*skip_ws(ep) != '\0')) ? (uint32_t)strtoul(ep, &ep, 10) : 0U;
        const float cala = ((ep != NULL) && (*skip_ws(ep) != '\0')) ? strtof(ep, &ep) : -1.0f;
        const bool has_mr = (ep != NULL) && (*skip_ws(ep) != '\0');
        const uint32_t mr = has_mr ? (uint32_t)strtoul(ep, NULL, 10) : 0U;
        if ((mask == 0U) || (iq < 0.05f) || (iq > BSP_HARD_IQ_LIM_A) ||
            (has_mr && (mr != 0U) && ((mr < 60U) || (mr > 60000U)))) {
            (void)bsp_uart_puts("ERR LIMIT <1|2|ALL> <iq_A> [vlim_V] [ocp_mA] [cal_A] [max_rpm(0=unlimited)]\r\n");
            return;
        }
        __disable_irq();
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) {
                g_drv[i].foc.cfg.iq_limit_a = iq;
                if ((vl >= 1.0f) && (vl <= BSP_HARD_VLIM_V)) { g_drv[i].foc.cfg.vlim_v = vl; }
                if ((o >= 300U) && (o <= BSP_HARD_OCP_MA))   { g_drv[i].foc.cfg.ocp_ma = o; }
                if ((cala >= 0.15f) && (cala <= BSP_HARD_CAL_A)) { g_drv[i].foc.cfg.cal_current_a = cala; }
                if (has_mr) { g_drv[i].foc.cfg.max_rpm = (uint16_t)mr; }
            }
        }
        __enable_irq();
        (void)snprintf(reply, sizeof(reply), "OK LIMIT iq=%.2fA maxrpm=%lu mask=%lu\r\n",
                       (double)iq, (unsigned long)(has_mr ? mr : g_drv[(mask == 2U) ? 1U : 0U].foc.cfg.max_rpm),
                       (unsigned long)mask);
        (void)bsp_uart_puts(reply);
    } else if (strncmp(s, "TUNE ", 5U) == 0) {
        handle_tune_cli(s + 5);
    } else if (strncmp(s, "DEFAULTS", 8U) == 0) {
        if (any_bridge_active()) { (void)bsp_uart_puts("ERR STOP_FIRST\r\n"); return; }
        const char *p = s + 8;
        uint32_t mask = parse_axis_mask(&p);
        if (mask == 0U) { mask = 3U; }
        __disable_irq();
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) { foc_config_set_defaults(&g_drv[i].foc.cfg); }
        }
        __enable_irq();
        if ((mask == 3U) && !any_bridge_active() &&
            ((BSP_PWM_REQ_HZ != BSP_PWM_DEFAULT_HZ) || (BSP_DEADTIME_NS != BSP_DEADTIME_DEFAULT_NS))) {
            (void)bsp_pwm_reconfigure(BSP_PWM_DEFAULT_HZ, BSP_DEADTIME_DEFAULT_NS);
            bsp_delay_ms(2U);
            g_drv[0].prev_samples = g_board.ax[0].samples - 1U;
            g_drv[1].prev_samples = g_board.ax[1].samples - 1U;
        }
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) {
                foc_smo_sync_model(&g_drv[i].foc.smo, &g_drv[i].foc.cfg);
                foc_flux_obs_sync_model(&g_drv[i].foc.flux_obs, &g_drv[i].foc.cfg);
            }
        }
        (void)snprintf(reply, sizeof(reply), "OK DEFAULTS mask=%lu\r\n", (unsigned long)mask);
        (void)bsp_uart_puts(reply);
    } else if ((strcmp(s, "HPMODE") == 0) || (strncmp(s, "HPMODE ", 7U) == 0)) {
        const char *p = (s[6] == '\0') ? "" : skip_ws(s + 7);
        if ((*p == '\0') || (strcmp(p, "SHOW") == 0)) {
            reply_hpmode("HPMODE");
            return;
        }
        bool want_on = false;
        if ((strcmp(p, "1") == 0) || (strcmp(p, "ON") == 0)) {
            want_on = true;
        } else if ((strcmp(p, "0") == 0) || (strcmp(p, "OFF") == 0)) {
            want_on = false;
        } else {
            (void)bsp_uart_puts("ERR HPMODE <0|1|OFF|ON|SHOW>\r\n");
            return;
        }
        if (any_bridge_active()) {
            (void)bsp_uart_puts("ERR STOP_BEFORE_HPMODE\r\n");
            return;
        }
        bsp_board_set_hp_mode(want_on);
        g_drv[0].overpower_ms = 0U;
        g_drv[1].overpower_ms = 0U;
        g_total_overpower_ms  = 0U;
        reply_hpmode("OK HPMODE");
    } else if ((strcmp(s, "PWMCFG") == 0) || (strncmp(s, "PWMCFG ", 7U) == 0)) {
        const char *p = (s[6] == '\0') ? "" : skip_ws(s + 7);
        if ((*p == '\0') || (strcmp(p, "SHOW") == 0)) {
            reply_pwmcfg();
            return;
        }
        if (any_bridge_active()) { (void)bsp_uart_puts("ERR STOP_BEFORE_PWMCFG\r\n"); return; }
        char *ep = NULL;
        const uint32_t hz = (uint32_t)strtoul(p, &ep, 10);
        const char *p2 = (ep != NULL) ? skip_ws(ep) : "";
        const uint32_t dt = (*p2 != '\0') ? (uint32_t)strtoul(p2, NULL, 10) : (uint32_t)BSP_DEADTIME_NS;
        if ((hz < BSP_PWM_MIN_HZ) || (hz > BSP_PWM_MAX_HZ) ||
            (dt < BSP_DEADTIME_MIN_NS) || (dt > BSP_DEADTIME_MAX_NS)) {
            (void)snprintf(reply, sizeof(reply),
                "ERR PWMCFG <hz:%u..%u> [deadtime_ns:%u..%u]\r\n",
                (unsigned)BSP_PWM_MIN_HZ, (unsigned)BSP_PWM_MAX_HZ,
                (unsigned)BSP_DEADTIME_MIN_NS, (unsigned)BSP_DEADTIME_MAX_NS);
            (void)bsp_uart_puts(reply);
            return;
        }
        if (!bsp_pwm_reconfigure(hz, (uint16_t)dt)) {
            (void)bsp_uart_puts("ERR PWMCFG_RECONFIG_FAIL\r\n");
            return;
        }
        bsp_delay_ms(2U);
        g_drv[0].prev_samples = g_board.ax[0].samples - 1U;
        g_drv[1].prev_samples = g_board.ax[1].samples - 1U;
        for (unsigned i = 0U; i < 2U; ++i) {
            foc_smo_sync_model(&g_drv[i].foc.smo, &g_drv[i].foc.cfg);
            foc_flux_obs_sync_model(&g_drv[i].foc.flux_obs, &g_drv[i].foc.cfg);
        }
        const uint32_t adc_khz = bsp_pwm_adc_clock_khz();
        (void)snprintf(reply, sizeof(reply),
            "OK PWMCFG pwm_hz=%lu act_hz=%lu dt_ns=%u dt_act_ns=%u top=%lu adc_mhz=%lu.%u\r\n",
            (unsigned long)BSP_PWM_REQ_HZ, (unsigned long)BSP_PWM_HZ,
            (unsigned)BSP_DEADTIME_NS, (unsigned)BSP_DEADTIME_ACT_NS,
            (unsigned long)BSP_PWM_TOP, (unsigned long)(adc_khz / 1000U), (unsigned)((adc_khz % 1000U) / 100U));
        (void)bsp_uart_puts(reply);
    } else if (strncmp(s, "DEADTIME ", 9U) == 0) {
        if (any_bridge_active()) { (void)bsp_uart_puts("ERR STOP_BEFORE_DEADTIME\r\n"); return; }
        const uint32_t dt = (uint32_t)strtoul(skip_ws(s + 9), NULL, 10);
        if ((dt < BSP_DEADTIME_MIN_NS) || (dt > BSP_DEADTIME_MAX_NS)) {
            (void)snprintf(reply, sizeof(reply), "ERR DEADTIME <%u..%u ns>\r\n",
                (unsigned)BSP_DEADTIME_MIN_NS, (unsigned)BSP_DEADTIME_MAX_NS);
            (void)bsp_uart_puts(reply);
            return;
        }
        if (!bsp_pwm_reconfigure(BSP_PWM_REQ_HZ, (uint16_t)dt)) {
            (void)bsp_uart_puts("ERR DEADTIME_RECONFIG_FAIL\r\n");
            return;
        }
        bsp_delay_ms(2U);
        g_drv[0].prev_samples = g_board.ax[0].samples - 1U;
        g_drv[1].prev_samples = g_board.ax[1].samples - 1U;
        for (unsigned i = 0U; i < 2U; ++i) {
            foc_smo_sync_model(&g_drv[i].foc.smo, &g_drv[i].foc.cfg);
            foc_flux_obs_sync_model(&g_drv[i].foc.flux_obs, &g_drv[i].foc.cfg);
        }
        const uint32_t adc_khz = bsp_pwm_adc_clock_khz();
        (void)snprintf(reply, sizeof(reply),
            "OK PWMCFG pwm_hz=%lu act_hz=%lu dt_ns=%u dt_act_ns=%u top=%lu adc_mhz=%lu.%u\r\n",
            (unsigned long)BSP_PWM_REQ_HZ, (unsigned long)BSP_PWM_HZ,
            (unsigned)BSP_DEADTIME_NS, (unsigned)BSP_DEADTIME_ACT_NS,
            (unsigned long)BSP_PWM_TOP, (unsigned long)(adc_khz / 1000U), (unsigned)((adc_khz % 1000U) / 100U));
        (void)bsp_uart_puts(reply);
    } else if (strcmp(s, "SAVE") == 0) {
        if (any_bridge_active()) { (void)bsp_uart_puts("ERR STOP_BEFORE_SAVE\r\n"); return; }
        can_proto_cfg_t ccfg;
        proto_can_get_cfg(&ccfg);
        const flash_board_cfg_t bcfg = {
            .pwm_hz      = (uint16_t)BSP_PWM_REQ_HZ,
            .deadtime_ns = (uint16_t)BSP_DEADTIME_NS
        };
        uint32_t err = 0U;
        bsp_pwm_adc_suspend_for_nvm();
        const bool ok = flash_store_save(&g_drv[0].foc, &g_drv[1].foc, &ccfg, &bcfg, &err);
        bsp_pwm_adc_resume_after_nvm();
        bsp_delay_ms(2U);
        g_drv[0].prev_samples = g_board.ax[0].samples - 1U;
        g_drv[1].prev_samples = g_board.ax[1].samples - 1U;
        if (ok) {
            g_flash_loaded = true;
            flash_store_info_t fi;
            flash_store_get_info(&fi);
            (void)snprintf(reply, sizeof(reply), "OK SAVED addr=0x%08lX saves=%lu\r\n",
                           (unsigned long)FLASH_STORE_CFG_ADDR, (unsigned long)fi.save_count);
            (void)bsp_uart_puts(reply);
        } else {
            (void)snprintf(reply, sizeof(reply), "ERR SAVE_FAIL code=0x%lX\r\n", (unsigned long)err);
            (void)bsp_uart_puts(reply);
        }
    } else if (strcmp(s, "LOAD") == 0) {
        if (any_bridge_active()) { (void)bsp_uart_puts("ERR STOP_BEFORE_LOAD\r\n"); return; }
        can_proto_cfg_t ccfg;
        proto_can_get_cfg(&ccfg);
        flash_board_cfg_t bcfg = { (uint16_t)BSP_PWM_DEFAULT_HZ, (uint16_t)BSP_DEADTIME_DEFAULT_NS };
        /* Suspend ADC ISR during Bank 1 Flash read so FMC read wait-states never stall FOC */
        bsp_pwm_adc_suspend_for_nvm();
        const bool ok = flash_store_load(&g_drv[0].foc, &g_board.ax[0], &g_drv[1].foc, &g_board.ax[1], &ccfg, &bcfg);
        if (ok && ((bcfg.pwm_hz != BSP_PWM_REQ_HZ) || (bcfg.deadtime_ns != BSP_DEADTIME_NS))) {
            (void)bsp_pwm_reconfigure(bcfg.pwm_hz, bcfg.deadtime_ns);
        } else {
            bsp_pwm_adc_resume_after_nvm();
        }
        bsp_delay_ms(2U);
        g_drv[0].prev_samples = g_board.ax[0].samples - 1U;
        g_drv[1].prev_samples = g_board.ax[1].samples - 1U;
        if (ok) {
            g_flash_loaded = true;
            for (unsigned i = 0U; i < 2U; ++i) {
                foc_smo_sync_model(&g_drv[i].foc.smo, &g_drv[i].foc.cfg);
                foc_flux_obs_sync_model(&g_drv[i].foc.flux_obs, &g_drv[i].foc.cfg);
            }
            (void)bsp_uart_puts("OK LOADED FLASH\r\n");
        } else {
            (void)bsp_uart_puts("ERR FLASH_EMPTY_OR_INVALID\r\n");
        }
    } else if (strcmp(s, "ERASE") == 0) {
        if (any_bridge_active()) { (void)bsp_uart_puts("ERR STOP_BEFORE_ERASE\r\n"); return; }
        uint32_t err = 0U;
        bsp_pwm_adc_suspend_for_nvm();
        const bool ok = flash_store_erase(&err);
        bsp_pwm_adc_resume_after_nvm();
        bsp_delay_ms(2U);
        g_drv[0].prev_samples = g_board.ax[0].samples - 1U;
        g_drv[1].prev_samples = g_board.ax[1].samples - 1U;
        if (ok) {
            g_flash_loaded = false;
            (void)bsp_uart_puts("OK FLASH_ERASED\r\n");
        } else {
            (void)snprintf(reply, sizeof(reply), "ERR ERASE_FAIL code=0x%lX\r\n", (unsigned long)err);
            (void)bsp_uart_puts(reply);
        }
    } else if ((strcmp(s, "CAN") == 0) || (strncmp(s, "CAN ", 4U) == 0)) {
        handle_can_cli((s[3] == '\0') ? "" : (s + 4));
    } else if (strncmp(s, "COMP", 4U) == 0) {
        const char *p = s + 4;
        uint32_t mask = parse_axis_mask(&p);
        if (mask == 0U) { mask = 3U; }
        if (mask & 1U) { reply_comp(0U); }
        if (mask & 2U) { reply_comp(1U); }
    } else if (strncmp(s, "COGCAL ", 7U) == 0) {
        const char *p = s + 7;
        const uint32_t mask = parse_axis_mask(&p);
        if ((mask != 1U) && (mask != 2U)) {
            (void)bsp_uart_puts("ERR COGCAL <1|2> (single axis at a time)\r\n");
            return;
        }
        const unsigned ax = (mask == 1U) ? 0U : 1U;
        if (!check_axis_ready_cal(ax, reply, sizeof(reply))) { return; }
        foc_cog_prepare(&g_drv[ax].foc);
        g_drv[ax].pending = PENDING_COGCAL;
        (void)snprintf(reply, sizeof(reply), "OK COGCAL M%u STARTED (pass=%u)\r\n",
                       ax + 1U, (unsigned)g_drv[ax].foc.cog.ilc_passes + 1U);
        (void)bsp_uart_puts(reply);
    } else if (strncmp(s, "COGCLEAR", 8U) == 0) {
        if (any_bridge_active()) { (void)bsp_uart_puts("ERR STOP_FIRST\r\n"); return; }
        const char *p = s + 8;
        uint32_t mask = parse_axis_mask(&p);
        if (mask == 0U) { mask = 3U; }
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) { foc_cog_clear(&g_drv[i].foc, &g_board.ax[i]); }
        }
        (void)snprintf(reply, sizeof(reply), "OK COGCLEAR mask=%lu\r\n", (unsigned long)mask);
        (void)bsp_uart_puts(reply);
    } else if (strncmp(s, "COGGAIN ", 8U) == 0) {
        const char *p = s + 8;
        const uint32_t mask = parse_axis_mask(&p);
        const float g = strtof(p, NULL);
        if ((mask == 0U) || (g < 0.0f) || (g > 1.5f)) {
            (void)bsp_uart_puts("ERR COGGAIN <1|2|ALL> <0.0..1.5>\r\n");
            return;
        }
        __disable_irq();
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) { g_drv[i].foc.cfg.cog_gain = g; }
        }
        __enable_irq();
        (void)snprintf(reply, sizeof(reply), "OK COGGAIN=%.2f mask=%lu\r\n", (double)g, (unsigned long)mask);
        (void)bsp_uart_puts(reply);
    } else if (strncmp(s, "COGDUMP ", 8U) == 0) {
        const char *p = s + 8;
        const uint32_t mask = parse_axis_mask(&p);
        if ((mask != 1U) && (mask != 2U)) { (void)bsp_uart_puts("ERR COGDUMP <1|2>\r\n"); return; }
        const unsigned ax = (mask == 1U) ? 0U : 1U;
        if (!g_drv[ax].foc.cog.valid) { (void)bsp_uart_puts("ERR COG_EMPTY\r\n"); return; }
        g_cog_dump_axis   = (uint8_t)ax;
        g_cog_dump_row    = 0U;
        g_cog_dump_active = true;
    } else if (strncmp(s, "FRICCAL ", 8U) == 0) {
        const char *p = s + 8;
        const uint32_t mask = parse_axis_mask(&p);
        if ((mask != 1U) && (mask != 2U)) {
            (void)bsp_uart_puts("ERR FRICCAL <1|2> (single axis at a time)\r\n");
            return;
        }
        const unsigned ax = (mask == 1U) ? 0U : 1U;
        if (!check_axis_ready_cal(ax, reply, sizeof(reply))) { return; }
        g_drv[ax].pending = PENDING_FRICCAL;
        (void)snprintf(reply, sizeof(reply), "OK FRICCAL M%u STARTED (10 pts)\r\n", ax + 1U);
        (void)bsp_uart_puts(reply);
    } else if (strncmp(s, "FRIC ", 5U) == 0) {
        const char *p = s + 5;
        const uint32_t mask = parse_axis_mask(&p);
        p = skip_ws(p);
        if ((mask == 0U) || ((strcmp(p, "ON") != 0) && (strcmp(p, "OFF") != 0))) {
            (void)bsp_uart_puts("ERR FRIC <1|2|ALL> <ON|OFF>\r\n");
            return;
        }
        const uint8_t en = (strcmp(p, "ON") == 0) ? 1U : 0U;
        __disable_irq();
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) { g_drv[i].foc.cfg.fric_en = en; }
        }
        __enable_irq();
        (void)snprintf(reply, sizeof(reply), "OK FRIC=%s mask=%lu\r\n", en ? "ON" : "OFF", (unsigned long)mask);
        (void)bsp_uart_puts(reply);
    } else if (strncmp(s, "FRICSET ", 8U) == 0) {
        const char *p = s + 8;
        const uint32_t mask = parse_axis_mask(&p);
        char *ep = NULL;
        const float ic_ma = strtof(p, &ep);
        const float bv_ua = (ep != NULL) ? strtof(ep, &ep) : 0.0f;
        const float vt    = ((ep != NULL) && (*skip_ws(ep) != '\0')) ? strtof(ep, NULL) : FOC_DEF_FRIC_VTRANS_RPM;
        if ((mask == 0U) || (ic_ma < 0.0f) || (ic_ma > 250.0f) || (bv_ua < 0.0f) || (bv_ua > 5000.0f) ||
            (vt < 1.0f) || (vt > 50.0f)) {
            (void)bsp_uart_puts("ERR FRICSET <1|2|ALL> <ic_mA> <bv_uA_per_rpm> [vtrans_rpm]\r\n");
            return;
        }
        __disable_irq();
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) {
                g_drv[i].foc.cfg.fric_ic_a         = ic_ma * 1.0e-3f;
                g_drv[i].foc.cfg.fric_bv_a_per_rpm = bv_ua * 1.0e-6f;
                g_drv[i].foc.cfg.fric_vtrans_rpm   = vt;
            }
        }
        __enable_irq();
        (void)snprintf(reply, sizeof(reply), "OK FRICSET ic=%.2fmA bv=%.2fuA/rpm vt=%.1f\r\n",
                       (double)ic_ma, (double)bv_ua, (double)vt);
        (void)bsp_uart_puts(reply);
    } else if (strncmp(s, "FRICDATA ", 9U) == 0) {
        const char *p = s + 9;
        const uint32_t mask = parse_axis_mask(&p);
        if ((mask != 1U) && (mask != 2U)) { (void)bsp_uart_puts("ERR FRICDATA <1|2>\r\n"); return; }
        const unsigned ax = (mask == 1U) ? 0U : 1U;
        const foc_fric_cal_t *fc = &g_drv[ax].foc.fric_cal;
        for (unsigned k = 0U; k < FOC_FRIC_PTS; ++k) {
            (void)snprintf(reply, sizeof(reply),
                "FRICPT M%u i=%u sp=%.1f piq=%.2f niq=%.2f prpm=%.1f nrpm=%.1f\r\n",
                ax + 1U, k, (double)foc_fric_speed_pt(k),
                (double)(fc->pos_iq[k] * 1000.0f), (double)(fc->neg_iq[k] * 1000.0f),
                (double)fc->pos_rpm[k], (double)fc->neg_rpm[k]);
            (void)bsp_uart_puts(reply);
        }
    } else if (strncmp(s, "DTCAL ", 6U) == 0) {
        const char *p = s + 6;
        const uint32_t mask = parse_axis_mask(&p);
        if ((mask != 1U) && (mask != 2U)) {
            (void)bsp_uart_puts("ERR DTCAL <1|2> (single axis at a time)\r\n");
            return;
        }
        const unsigned ax = (mask == 1U) ? 0U : 1U;
        if (g_board.ax[ax].state != AXIS_READY) {
            (void)snprintf(reply, sizeof(reply), "ERR M%u NOT_READY(%s)\r\n", ax + 1U, foc_state_name(g_board.ax[ax].state));
            (void)bsp_uart_puts(reply);
            return;
        }
        g_drv[ax].pending = PENDING_DTCAL;
        (void)snprintf(reply, sizeof(reply), "OK DTCAL M%u STARTED (locked-rotor 6 pts)\r\n", ax + 1U);
        (void)bsp_uart_puts(reply);
    } else if (strncmp(s, "DT ", 3U) == 0) {
        const char *p = s + 3;
        const uint32_t mask = parse_axis_mask(&p);
        p = skip_ws(p);
        if ((mask == 0U) || ((strcmp(p, "ON") != 0) && (strcmp(p, "OFF") != 0))) {
            (void)bsp_uart_puts("ERR DT <1|2|ALL> <ON|OFF>\r\n");
            return;
        }
        const uint8_t en = (strcmp(p, "ON") == 0) ? 1U : 0U;
        __disable_irq();
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) { g_drv[i].foc.cfg.dt_en = en; }
        }
        __enable_irq();
        (void)snprintf(reply, sizeof(reply), "OK DT=%s mask=%lu\r\n", en ? "ON" : "OFF", (unsigned long)mask);
        (void)bsp_uart_puts(reply);
    } else if (strncmp(s, "DTSET ", 6U) == 0) {
        const char *p = s + 6;
        const uint32_t mask = parse_axis_mask(&p);
        char *ep = NULL;
        const float ns    = strtof(p, &ep);
        const float bl_ma = ((ep != NULL) && (*skip_ws(ep) != '\0')) ? strtof(ep, NULL) : (FOC_DEF_DT_BLEND_A * 1000.0f);
        if ((mask == 0U) || (ns < 0.0f) || (ns > FOC_DT_MAX_NS) || (bl_ma < 5.0f) || (bl_ma > 300.0f)) {
            (void)bsp_uart_puts("ERR DTSET <1|2|ALL> <ns[0..1500]> [blend_mA[5..300]]\r\n");
            return;
        }
        __disable_irq();
        for (unsigned i = 0U; i < 2U; ++i) {
            if (mask & (1U << i)) {
                g_drv[i].foc.cfg.dt_comp_ns = ns;
                g_drv[i].foc.cfg.dt_blend_a = bl_ma * 1.0e-3f;
            }
        }
        __enable_irq();
        (void)snprintf(reply, sizeof(reply), "OK DTSET ns=%.1f blend=%.1fmA\r\n", (double)ns, (double)bl_ma);
        (void)bsp_uart_puts(reply);
    } else if (strncmp(s, "STEP ", 5U) == 0) {
        handle_step_cli(s + 5);
    } else if (strncmp(s, "MOTORID ", 8U) == 0) {
        const char *p = skip_ws(s + 8);
        if (strncmp(p, "SHOW ", 5U) == 0) {
            const char *q = p + 5;
            const uint32_t mask = parse_axis_mask(&q);
            if ((mask != 1U) && (mask != 2U)) {
                (void)bsp_uart_puts("ERR MOTORID SHOW <1|2>\r\n");
                return;
            }
            const unsigned ax = (mask == 1U) ? 0U : 1U;
            const foc_motor_id_t *m = &g_drv[ax].foc.motor_id;
            if (!m->valid) {
                (void)bsp_uart_puts("ERR NO_MOTORID_RESULT\r\n");
                return;
            }
            char line[384];
            (void)snprintf(line, sizeof(line),
                "EVENT ID_DONE M%u mode=%s pp=%u pp_auto=%u pp_err=%.3f rs=%.4f ls_mh=%.4f "
                "flux_mwb=%.4f dt_ns=%.1f kv=%.1f kt=%.2f dir=%d zero=%.4f cal_err=%.2f "
                "rec_bw=%.0f rec_smo_g=%.1f rec_smo_i=%.2f rec_smo_rpm=%.0f rec_smo_pll=%.0f "
                "rec_flux_g=%.2f rec_flux_rpm=%.0f rec_flux_pll=%.0f "
                "qual=%u warn=0x%02X\r\n",
                ax + 1U, m->static_only ? "STATIC" : "FULL",
                (unsigned)m->res_pp, (unsigned)m->pp_auto, (double)m->res_pp_err,
                (double)m->res_rs_ohm, (double)(m->res_ls_h * 1000.0f),
                (double)(m->res_flux_wb * 1000.0f), (double)m->res_dt_ns,
                (double)m->res_kv_rpm_v, (double)(m->res_kt_nm_a * 1000.0f),
                (int)m->res_dir, (double)m->res_elec_zero, (double)m->res_cal_err_deg,
                (double)m->rec_cur_bw_hz, (double)m->rec_smo_gain_v,
                (double)m->rec_smo_i_start_a, (double)m->rec_smo_handoff_rpm,
                (double)m->rec_smo_pll_bw_hz,
                (double)m->rec_flux_gain, (double)m->rec_flux_handoff_rpm,
                (double)m->rec_flux_pll_bw_hz,
                (unsigned)m->qual_score, (unsigned)m->warn_flags);
            (void)bsp_uart_puts(line);
        } else if (strncmp(p, "APPLY ", 6U) == 0) {
            const char *q = p + 6;
            const uint32_t mask = parse_axis_mask(&q);
            if ((mask != 1U) && (mask != 2U)) {
                (void)bsp_uart_puts("ERR MOTORID APPLY <1|2> [mask_hex_or_dec]\r\n");
                return;
            }
            const unsigned ax = (mask == 1U) ? 0U : 1U;
            if (g_board.ax[ax].state != AXIS_READY) {
                (void)bsp_uart_puts("ERR STOP_BEFORE_APPLY\r\n");
                return;
            }
            q = skip_ws(q);
            const uint32_t apply_mask = (*q != '\0') ? (uint32_t)strtoul(q, NULL, 0) : FOC_MID_APPLY_ALL;
            __disable_irq();
            const bool ok_apply = foc_motor_id_apply(&g_drv[ax].foc, &g_board.ax[ax], apply_mask);
            __enable_irq();
            if (!ok_apply) {
                (void)bsp_uart_puts("ERR NO_MOTORID_RESULT\r\n");
                return;
            }
            (void)snprintf(reply, sizeof(reply), "OK MOTORID APPLIED M%u mask=0x%02lX\r\n",
                           ax + 1U, (unsigned long)(apply_mask & FOC_MID_APPLY_ALL));
            (void)bsp_uart_puts(reply);
        } else {
            const uint32_t mask = parse_axis_mask(&p);
            if ((mask != 1U) && (mask != 2U)) {
                (void)bsp_uart_puts("ERR MOTORID <1|2> [I_test_A] [FULL|STATIC]\r\n");
                return;
            }
            const unsigned ax = (mask == 1U) ? 0U : 1U;
            if (g_board.ax[ax].state != AXIS_READY) {
                (void)snprintf(reply, sizeof(reply), "ERR NOT_READY M%u st=%s\r\n",
                               ax + 1U, foc_state_name(g_board.ax[ax].state));
                (void)bsp_uart_puts(reply);
                return;
            }
            if (!g_board.fault_pin || !bus_ready_ok(g_board.bus_mv)) {
                (void)bsp_uart_puts("ERR BUS_OR_FAULT_NOT_READY\r\n");
                return;
            }
            p = skip_ws(p);
            float i_test = 0.50f;
            bool static_only = false;
            if ((*p != '\0') && (strncmp(p, "FULL", 4U) != 0) && (strncmp(p, "STATIC", 6U) != 0)) {
                char *ep = NULL;
                i_test = strtof(p, &ep);
                p = (ep != NULL) ? skip_ws(ep) : "";
            }
            if (strncmp(p, "STATIC", 6U) == 0) { static_only = true; }
            if ((i_test < 0.20f) || (i_test > BSP_HARD_IQ_LIM_A)) {
                (void)bsp_uart_puts("ERR MOTORID I_test out of range [0.20..hard_iq]\r\n");
                return;
            }
            foc_motor_id_start(&g_drv[ax].foc, i_test, static_only);
            g_drv[ax].pending = PENDING_MOTORID;
            const char *sens_tag = sensor_type_name(g_drv[ax].foc.cfg.sensor_type);
            if (!static_only &&
                !sensor_type_is_sensorless(g_drv[ax].foc.cfg.sensor_type) &&
                !g_drv[ax].foc.obs.valid) {
                sens_tag = "NO_ENC";
            }
            (void)snprintf(reply, sizeof(reply),
                           "OK MOTORID STARTED M%u mode=%s itest=%.2fA sens=%s\r\n",
                           ax + 1U, static_only ? "STATIC" : "FULL",
                           (double)g_drv[ax].foc.motor_id.i_test_req,
                           sens_tag);
            (void)bsp_uart_puts(reply);
        }
    } else if (strcmp(s, "HELP") == 0) {
        (void)bsp_uart_puts(
            "CMFOC_Prog1.0 Commands (v1.0, 1500000 baud):\r\n"
            "  PING | VERSION | BOARD | STATUS | PARAMS [m] | COMP [m] | ENCDIAG | HELP\r\n"
            "  TELEM <OFF|BIN|CSV> [hz] | KEEP [ms|OFF]\r\n"
            "  MODE <m> <OFF|OPEN|TORQUE|SPEED|POS|MIT> | START <m> | STOP [m] | CLEAR [m] | ZERO [m]\r\n"
            "  OPEN <m> <vq_V> <rpm> [vd_V] | IQ <m> <A> | RPM <m> <rpm> | POS <m> <deg> | MIT <m> <p> <v> <kp> <kd> <t>\r\n"
            "  MOTOR <m> <pp> <Rs> <Ls_mH> <flux_mWb> | SENSOR <m> <AS5600|SPI|ABZ|SENSORLESS|FLUX>\r\n"
            "  SMO <m> <gain_V> <i_start_A> <handoff_rpm> [pll_hz] | FLUX <m> <gain> <i_start_A> <handoff_rpm> [pll_hz] [gain_slow] | ABZ <m> <cpr>\r\n"
            "  TUNE <m> <CUR bw|CURPI kp ki|SPD kp ki [acc]|POS kp kd [vmax]|OBS pll lpf [lag]|FF 0|1>\r\n"
            "  LIMIT <m> <iq_A> [vlim_V] [ocp_mA] [cal_A] [max_rpm] | MAXRPM <m> <0|rpm> | HPMODE [0|1] | DEFAULTS [m] | CAL <m> | SAVE | LOAD | ERASE\r\n"
            "  COGCAL <1|2> | COGCLEAR [m] | COGGAIN <m> <g> | COGDUMP <1|2>\r\n"
            "  FRICCAL <1|2> | FRIC <m> <ON|OFF> | FRICSET <m> <ic_mA> <bv_uA> [vt] | FRICDATA <1|2>\r\n"
            "  DTCAL <1|2> | DT <m> <ON|OFF> | DTSET <m> <ns> [blend_mA]\r\n"
            "  MOTORID <1|2> [I_test_A] [FULL|STATIC] | MOTORID SHOW <1|2> | MOTORID APPLY <1|2> [mask]\r\n"
            "  STEP <1|2> <CUR|CURQ> <A> [n] | STEP <1|2> SPD <base> <targ> [n] | STEP DUMP\r\n"
            "  CAN <SHOW|MODE|BAUD|ID|UPLOAD|POS|PRESET|TIMEOUT|FEEDBACK|LOOPBACK>\r\n");
    } else {
        (void)bsp_uart_puts("ERR UNKNOWN (try HELP)\r\n");
    }
}

/* ========================= Main Entry & Scheduler ========================= */

int main(void)
{
    bsp_board_early_init();

    foc_axis_init(&g_drv[0].foc, 0U);
    foc_axis_init(&g_drv[1].foc, 1U);
    foc_stepcap_reset();

    can_proto_cfg_t can_cfg;
    proto_can_set_defaults(&can_cfg);
    flash_board_cfg_t board_cfg = { (uint16_t)BSP_PWM_DEFAULT_HZ, (uint16_t)BSP_DEADTIME_DEFAULT_NS };

    g_flash_loaded = flash_store_load(&g_drv[0].foc, &g_board.ax[0],
                                      &g_drv[1].foc, &g_board.ax[1],
                                      &can_cfg, &board_cfg);

    uint32_t reset_flags = 0U;
    if (!bsp_board_clock_and_timers_init(&reset_flags)) {
        trip_both(FAULT_CLOCK);
        for (;;) { __WFI(); }
    }
    g_board.reset_flags = reset_flags;

    bsp_pwm_adc_init(on_adc_axis_20k, board_cfg.pwm_hz, board_cfg.deadtime_ns);
    bsp_uart_init(BSP_UART_DEFAULT_BAUD);
    enc_as5600_init();

    {
        const can_proto_cb_t cb = {
            .on_enable      = can_cb_enable,
            .on_disable     = can_cb_disable,
            .on_zero_pos    = can_cb_zero_pos,
            .on_clear_fault = can_cb_clear_fault,
            .on_set_mode    = can_cb_set_mode,
            .on_set_target  = can_cb_set_target,
            .on_mit_cmd     = can_cb_mit_cmd,
            .on_timeout     = can_cb_timeout,
            .get_fb         = can_cb_get_fb,
            .is_bridge_on   = can_cb_is_bridge_on
        };
        (void)proto_can_init(&can_cfg, &cb);
    }

    if ((reset_flags & RCU_RSTSCK_FWDGTRSTF) != 0U) {
        trip_both(FAULT_ADC_TIMEOUT);
    }

    if (!bsp_board_watchdog_init()) {
        trip_both(FAULT_ADC_TIMEOUT);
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

    const uint32_t outer_period_t1 = BSP_TIMER1_HZ / BSP_OUTER_HZ; /* 30000 ticks = 500 us */
    uint32_t last_enc_t1  = bsp_timer1_ticks();
    uint32_t last_sup_ms  = bsp_millis();
    uint32_t last_temp_ms = bsp_millis();
    char cmd_buf[160];

    for (;;) {
        /* 1. 2 kHz dual AS5600 read + Luenberger observer + outer FOC loops */
        const uint32_t t1_now = bsp_timer1_ticks();
        if ((uint32_t)(t1_now - last_enc_t1) >= outer_period_t1) {
            last_enc_t1 += outer_period_t1;
            if ((uint32_t)(t1_now - last_enc_t1) > outer_period_t1) {
                last_enc_t1 = t1_now;
            }
            const uint32_t c0 = bsp_dwt_cycles();
            uint16_t raw[2] = { 0U, 0U };
            bool     ok[2]  = { false, false };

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
            }
            for (unsigned i = 0U; i < 2U; ++i) {
                const uint8_t st = g_drv[i].foc.cfg.sensor_type;
                if (st == (uint8_t)SENSOR_ABZ_ENC) {
                    ok[i] = enc_abz_read_12b(i, g_drv[i].foc.cfg.abz_cpr, &raw[i]);
                } else if (st == (uint8_t)SENSOR_SPI_MAG) {
                    ok[i] = enc_spi_read_12b(i, &raw[i]);
                }
            }

            for (unsigned i = 0U; i < 2U; ++i) {
                const uint32_t tick   = g_board.ax[i].samples;
                const bool     active = (g_board.ax[i].bridge_on != 0U);
                uint8_t done_evt      = FOC_EVT_NONE;
                const axis_fault_t f  = foc_axis_step_2k(
                    &g_drv[i].foc, &g_board.ax[i], raw[i], ok[i], tick, active, &done_evt);
                if (f != FAULT_NONE) {
                    __disable_irq();
                    if ((g_board.ax[i].state == AXIS_STEP_CAP) && (g_stepcap.axis_idx == i)) {
                        g_stepcap.active = 0U;
                    }
                    trip_axis(&g_drv[i], f);
                    __enable_irq();
                } else if (done_evt != FOC_EVT_NONE) {
                    __disable_irq();
                    axis_bridge_off(&g_drv[i]);
                    g_board.ax[i].state    = AXIS_READY;
                    g_drv[i].done_evt_flag = done_evt;
                    __enable_irq();
                }
            }
            const uint32_t us = bsp_cycles_to_us(bsp_dwt_cycles() - c0);
            if (us > g_board.enc_loop_us_max) { g_board.enc_loop_us_max = us; }
        }

        /* 2. Service CAN0 v1.0 protocol & UART CLI */
        const uint32_t now_ms = bsp_millis();
        proto_can_poll(now_ms);
        while (proto_uart_read_line(cmd_buf, sizeof(cmd_buf))) {
            handle_cli(cmd_buf, now_ms);
        }

        /* 3. Notify async calibration / identification / step-capture completions */
        for (unsigned i = 0U; i < 2U; ++i) {
            const uint8_t mid_st = g_drv[i].foc.motor_id.step_notify;
            if (mid_st != 0U) {
                g_drv[i].foc.motor_id.step_notify = 0U;
                char smsg[128];
                const foc_motor_id_t *m = &g_drv[i].foc.motor_id;
                (void)snprintf(smsg, sizeof(smsg),
                    "EVENT ID_STEP M%u step=%u name=%s rs=%.4f ls_mh=%.4f pp=%u\r\n",
                    i + 1U, (unsigned)mid_st, foc_motor_id_step_name(mid_st),
                    (double)m->res_rs_ohm, (double)(m->res_ls_h * 1000.0f), (unsigned)m->res_pp);
                (void)bsp_uart_puts(smsg);
            }
            const uint8_t evt = g_drv[i].done_evt_flag;
            if (evt == FOC_EVT_NONE) { continue; }
            g_drv[i].done_evt_flag = FOC_EVT_NONE;
            char msg[384];
            const volatile axis_telem_t *t = &g_board.ax[i];
            const foc_config_t *cfg        = &g_drv[i].foc.cfg;
            if (evt == FOC_EVT_ALIGN_DONE) {
                (void)snprintf(msg, sizeof(msg),
                    "EVENT CAL_DONE M%u dir=%ld zero=%.4f err=%ld.%02lddeg\r\n",
                    i + 1U, (long)t->enc_dir, (double)g_drv[i].foc.obs.elec_zero,
                    (long)(t->cal_err_cdeg / 100), (long)labs((long)(t->cal_err_cdeg % 100)));
            } else if (evt == FOC_EVT_COG_DONE) {
                const foc_cog_t *cg = &g_drv[i].foc.cog;
                (void)snprintf(msg, sizeof(msg),
                    "EVENT COG_DONE M%u pass=%u rms=%.2fmA peak=%.2fmA fric=%.2fmA\r\n",
                    i + 1U, (unsigned)cg->ilc_passes,
                    (double)cg->rms_ma, (double)cg->peak_ma, (double)cg->fric_ma);
            } else if (evt == FOC_EVT_FRIC_DONE) {
                (void)snprintf(msg, sizeof(msg),
                    "EVENT FRIC_DONE M%u ic=%.2fmA bv=%.2fuA/rpm rms=%.2fmA bias=%.2fmA\r\n",
                    i + 1U, (double)(cfg->fric_ic_a * 1000.0f),
                    (double)(cfg->fric_bv_a_per_rpm * 1.0e6f),
                    (double)(cfg->fric_rms_a * 1000.0f), (double)(cfg->fric_bias_a * 1000.0f));
            } else if (evt == FOC_EVT_FRIC_FAIL) {
                (void)snprintf(msg, sizeof(msg), "EVENT FRIC_FAIL M%u code=%u\r\n",
                    i + 1U, (unsigned)g_drv[i].foc.fric_cal.err_code);
            } else if (evt == FOC_EVT_DT_DONE) {
                const float vdt_mv = ((float)g_board.bus_mv * 0.001f) * (float)BSP_PWM_HZ * (cfg->dt_comp_ns * 1.0e-6f);
                (void)snprintf(msg, sizeof(msg),
                    "EVENT DT_DONE M%u ns=%.1f vdt=%.1fmV rs=%.3f\r\n",
                    i + 1U, (double)cfg->dt_comp_ns, (double)vdt_mv, (double)cfg->dt_rs_meas_ohm);
            } else if (evt == FOC_EVT_DT_FAIL) {
                (void)snprintf(msg, sizeof(msg), "EVENT DT_FAIL M%u code=%u\r\n",
                    i + 1U, (unsigned)g_drv[i].foc.dt_cal.err_code);
            } else if (evt == FOC_EVT_STEP_DONE) {
                (void)snprintf(msg, sizeof(msg),
                    "EVENT STEP_DONE M%u kind=%s rate=%lu pre=%u n=%u\r\n",
                    i + 1U, foc_stepcap_kind_name(g_stepcap.kind),
                    (unsigned long)g_stepcap.rate_hz,
                    (unsigned)g_stepcap.pre_samples, (unsigned)g_stepcap.total_samples);
            } else if (evt == FOC_EVT_MID_DONE) {
                const foc_motor_id_t *m = &g_drv[i].foc.motor_id;
                (void)snprintf(msg, sizeof(msg),
                    "EVENT ID_DONE M%u mode=%s pp=%u pp_auto=%u pp_err=%.3f rs=%.4f ls_mh=%.4f "
                    "flux_mwb=%.4f dt_ns=%.1f kv=%.1f kt=%.2f dir=%d zero=%.4f cal_err=%.2f "
                    "rec_bw=%.0f rec_smo_g=%.1f rec_smo_i=%.2f rec_smo_rpm=%.0f rec_smo_pll=%.0f "
                    "rec_flux_g=%.2f rec_flux_rpm=%.0f rec_flux_pll=%.0f "
                    "qual=%u warn=0x%02X\r\n",
                    i + 1U, m->static_only ? "STATIC" : "FULL",
                    (unsigned)m->res_pp, (unsigned)m->pp_auto, (double)m->res_pp_err,
                    (double)m->res_rs_ohm, (double)(m->res_ls_h * 1000.0f),
                    (double)(m->res_flux_wb * 1000.0f), (double)m->res_dt_ns,
                    (double)m->res_kv_rpm_v, (double)(m->res_kt_nm_a * 1000.0f),
                    (int)m->res_dir, (double)m->res_elec_zero, (double)m->res_cal_err_deg,
                    (double)m->rec_cur_bw_hz, (double)m->rec_smo_gain_v,
                    (double)m->rec_smo_i_start_a, (double)m->rec_smo_handoff_rpm,
                    (double)m->rec_smo_pll_bw_hz,
                    (double)m->rec_flux_gain, (double)m->rec_flux_handoff_rpm,
                    (double)m->rec_flux_pll_bw_hz,
                    (unsigned)m->qual_score, (unsigned)m->warn_flags);
            } else if (evt == FOC_EVT_MID_FAIL) {
                const foc_motor_id_t *m = &g_drv[i].foc.motor_id;
                (void)snprintf(msg, sizeof(msg),
                    "EVENT ID_FAIL M%u step=%u code=%u msg=%s\r\n",
                    i + 1U, (unsigned)m->err_step, (unsigned)m->err_code,
                    foc_motor_id_err_name(m->err_code));
            } else {
                msg[0] = '\0';
            }
            if (msg[0] != '\0') { (void)bsp_uart_puts(msg); }
        }

        /* 3b. Non-blocking UART dump pumps for COGDUMP & STEP DUMP (zero tx_drop) */
        if (g_cog_dump_active) {
            unsigned budget = 4U;
            while (g_cog_dump_active && (budget-- > 0U) && (bsp_uart_tx_free() >= 1024U)) {
                const foc_cog_t *cg = &g_drv[g_cog_dump_axis].foc.cog;
                if (g_cog_dump_row < (FOC_COG_BINS / 16U)) {
                    char line[160];
                    const unsigned base = (unsigned)g_cog_dump_row * 16U;
                    int pos = snprintf(line, sizeof(line), "COGLUT M%u %u", (unsigned)g_cog_dump_axis + 1U, base);
                    for (unsigned k = 0U; k < 16U; ++k) {
                        const int32_t v10 = foc_round_i32(cg->lut[base + k] * 10000.0f); /* 0.1 mA */
                        pos += snprintf(line + pos, sizeof(line) - (size_t)pos, "%c%ld", (k == 0U) ? ' ' : ',', (long)v10);
                    }
                    (void)snprintf(line + pos, sizeof(line) - (size_t)pos, "\r\n");
                    (void)bsp_uart_puts(line);
                    ++g_cog_dump_row;
                } else {
                    char done_l[128];
                    (void)snprintf(done_l, sizeof(done_l),
                        "COGDONE M%u pass=%u rms=%.2f peak=%.2f fric=%.2f\r\n",
                        (unsigned)g_cog_dump_axis + 1U, (unsigned)cg->ilc_passes,
                        (double)cg->rms_ma, (double)cg->peak_ma, (double)cg->fric_ma);
                    (void)bsp_uart_puts(done_l);
                    g_cog_dump_active = false;
                }
            }
        }
        if (g_step_dump_active) {
            unsigned budget = 8U;
            while (g_step_dump_active && (budget-- > 0U) && (bsp_uart_tx_free() >= 1024U)) {
                if (g_step_dump_idx < g_stepcap.total_samples) {
                    const step_sample_t *sp = &g_stepcap.buf[g_step_dump_idx];
                    char line[64];
                    (void)snprintf(line, sizeof(line), "STEPDATA %u,%d,%d,%d,%d\r\n",
                        (unsigned)g_step_dump_idx, (int)sp->ref, (int)sp->meas, (int)sp->aux1, (int)sp->aux2);
                    (void)bsp_uart_puts(line);
                    ++g_step_dump_idx;
                } else {
                    (void)bsp_uart_puts("STEPDONE\r\n");
                    g_step_dump_active = false;
                }
            }
        }

        /* 4. High-rate binary or CSV telemetry stream (TIMER1 sub-ms pacing up to 1 kHz) */
        if (g_telem_mode != TELEM_OFF) {
            const uint32_t t1_cur = bsp_timer1_ticks();
            const uint32_t period = BSP_TIMER1_HZ / ((g_telem_hz > 0U) ? g_telem_hz : 100U);
            if ((uint32_t)(t1_cur - g_last_telem_t1) >= period) {
                g_last_telem_t1 += period;
                if ((uint32_t)(t1_cur - g_last_telem_t1) > period) {
                    g_last_telem_t1 = t1_cur;
                }
                proto_telem_payload_t tp;
                build_telem_payload(&tp, now_ms);
                if (g_telem_mode == TELEM_BIN) {
                    (void)proto_uart_send_bin_telem(&tp);
                } else {
                    (void)proto_uart_send_csv_telem(&tp);
                }
            }
        }

        /* 5. Optional host keepalive guard */
        if (g_keep_armed && ((uint32_t)(now_ms - g_last_keep_ms) >= g_keep_timeout_ms)) {
            g_keep_armed     = false;
            g_drv[0].pending = PENDING_STOP;
            g_drv[1].pending = PENDING_STOP;
            (void)bsp_uart_puts("EVENT STOP KEEPALIVE_TIMEOUT\r\n");
        }

        /* 6. 10 Hz NTC conversion, smooth thermal foldback (HP mode) & over-temperature protection */
        if ((uint32_t)(now_ms - last_temp_ms) >= 100U) {
            last_temp_ms = now_ms;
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
                        trip_axis(&g_drv[i], FAULT_OVERTEMP);
                        __enable_irq();
                    }
                } else {
                    g_drv[i].overtemp_ms = 0U;
                }
            }
        }

        /* 7. 500 Hz supervisor: ADC ISR liveness, electrical power guard, hardware watchdog, status LED */
        const uint32_t sup_now = bsp_millis();
        if ((uint32_t)(sup_now - last_sup_ms) >= 2U) {
            const uint32_t sup_dt_ms = (uint32_t)(sup_now - last_sup_ms);
            last_sup_ms = sup_now;
            bool any_active = false;
            bool any_fault  = false;
            for (unsigned i = 0U; i < 2U; ++i) {
                const uint32_t s = g_board.ax[i].samples;
                if ((s == g_drv[i].prev_samples) && (g_board.ax[i].state != AXIS_FAULT)) {
                    __disable_irq();
                    trip_axis(&g_drv[i], FAULT_ADC_TIMEOUT);
                    __enable_irq();
                }
                g_drv[i].prev_samples = s;
                if (g_board.ax[i].bridge_on != 0U) {
                    any_active = true;
                    axis_telem_t snap;
                    snapshot_axis(i, &snap);
                    /* Instantaneous 3-phase electrical power: P = 1.5 * (vd*id + vq*iq) [W] */
                    const float p_inst = 1.5e-6f *
                        ((float)snap.vd_mv * (float)snap.id_ma + (float)snap.vq_mv * (float)snap.iq_ma);
                    g_drv[i].elec_power_w += 0.04f * (p_inst - g_drv[i].elec_power_w);
                    if (fabsf(g_drv[i].elec_power_w) > BSP_HARD_POWER_AXIS_W) {
                        g_drv[i].overpower_ms += sup_dt_ms;
                        if (g_drv[i].overpower_ms >= BSP_OVERPOWER_HOLD_MS) {
                            __disable_irq();
                            trip_axis(&g_drv[i], FAULT_OVERPOWER);
                            __enable_irq();
                        }
                    } else {
                        g_drv[i].overpower_ms = 0U;
                    }
                } else {
                    g_drv[i].elec_power_w = 0.0f;
                    g_drv[i].overpower_ms = 0U;
                }
                if (g_board.ax[i].state == AXIS_FAULT) { any_fault  = true; }
            }
            /* Net bus input power guard (protects F1 10A input fuse; back-to-back regen cancels net draw!) */
            const float p_net_w = g_drv[0].elec_power_w + g_drv[1].elec_power_w;
            if (any_active && (p_net_w > BSP_HARD_POWER_TOTAL_W)) {
                g_total_overpower_ms += sup_dt_ms;
                if (g_total_overpower_ms >= BSP_OVERPOWER_HOLD_MS) {
                    g_total_overpower_ms = 0U;
                    __disable_irq();
                    trip_both(FAULT_OVERPOWER);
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
}
