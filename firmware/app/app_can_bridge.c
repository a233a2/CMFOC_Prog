#include "app_can_bridge.h"

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "app_runtime.h"
#include "bsp_board.h"
#include "bsp_pwm_adc.h"
#include "bsp_uart.h"
#include "foc_math.h"
#include "foc_observer.h"
#include "sensor_iface.h"

static void can_cb_enable(unsigned idx)
{
    if (idx >= 2U) { return; }
    foc_axis_t *ax = &g_drv[idx].foc;
    /* Precompute soft-float double position outside IRQ-disabled section to keep ADC_IRQn latency < 1 us */
    const float mit_p_init = (float)(foc_observer_pos_deg_rel(&ax->obs) * (double)FOC_DEG_TO_RAD);
    __disable_irq();
    const bool is_sl = sensor_type_is_sensorless(ax->cfg.sensor_type);
    const bool can_pos = sensor_type_supports_pos_mit(ax->cfg.sensor_type);
    const bool sensor_ok = is_sl
        ? (can_pos || (ax->cmd.mode == MODE_SPEED) || (ax->cmd.mode == MODE_TORQUE) || (ax->cmd.mode == MODE_OPEN))
        : (ax->obs.valid && ax->obs.calibrated);
    if ((g_board.ax[idx].state == AXIS_READY) && g_board.fault_pin &&
        app_bus_ready_ok(g_board.bus_mv) && sensor_ok) {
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

void app_can_set_mit_cmd(unsigned idx, float p_des, float v_des,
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
    app_snapshot_axis(idx, &a);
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

void app_can_bridge_init(const can_proto_cfg_t *cfg)
{
    const can_proto_cb_t cb = {
        .on_enable      = can_cb_enable,
        .on_disable     = can_cb_disable,
        .on_zero_pos    = can_cb_zero_pos,
        .on_clear_fault = can_cb_clear_fault,
        .on_set_mode    = can_cb_set_mode,
        .on_set_target  = can_cb_set_target,
        .on_mit_cmd     = app_can_set_mit_cmd,
        .on_timeout     = can_cb_timeout,
        .get_fb         = can_cb_get_fb,
        .is_bridge_on   = can_cb_is_bridge_on
    };
    (void)proto_can_init(cfg, &cb);
}
