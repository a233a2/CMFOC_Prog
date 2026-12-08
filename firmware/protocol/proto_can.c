#include "proto_can.h"

#include <math.h>
#include <string.h>

#include "bsp_board.h"
#include "cmfoc_version.h"

static can_proto_cfg_t g_cfg;
static can_proto_cb_t  g_cb;

static uint32_t g_axis_cmds[2]   = { 0U, 0U };
static uint32_t g_last_cmd_ms[2] = { 0U, 0U };
static bool     g_cmd_seen[2]    = { false, false };
static uint32_t g_last_upload_ms = 0U;
static uint32_t g_rejected       = 0U;
static uint32_t g_timeouts       = 0U;
static uint16_t g_last_rx_id     = 0U;
static uint8_t  g_last_rx_dlc    = 0U;
static uint8_t  g_last_rx_data[8];

static inline uint32_t float_to_uint(float x, float x_min, float x_max, unsigned bits)
{
    if (x < x_min) { x = x_min; }
    if (x > x_max) { x = x_max; }
    const float span = x_max - x_min;
    const uint32_t max_int = (1UL << bits) - 1UL;
    if (span <= 0.0f) { return 0U; }
    const float scaled = ((x - x_min) * (float)max_int) / span + 0.5f;
    if (scaled <= 0.0f) { return 0U; }
    const uint32_t u = (uint32_t)scaled;
    return (u > max_int) ? max_int : u;
}

static inline float uint_to_float(uint32_t x_int, float x_min, float x_max, unsigned bits)
{
    const float span  = x_max - x_min;
    const float denom = (float)((1UL << bits) - 1UL);
    return ((float)x_int * span) / denom + x_min;
}

void proto_can_pack_mit_cmd(const can_mit_range_t *r, float p, float v,
                            float kp, float kd, float t_ff, uint8_t out[8])
{
    const uint32_t p_u  = float_to_uint(p,    -r->p_max,  r->p_max,  16U);
    const uint32_t v_u  = float_to_uint(v,    -r->v_max,  r->v_max,  12U);
    const uint32_t kp_u = float_to_uint(kp,    0.0f,      r->kp_max, 12U);
    const uint32_t kd_u = float_to_uint(kd,    0.0f,      r->kd_max, 12U);
    const uint32_t t_u  = float_to_uint(t_ff, -r->t_max,  r->t_max,  12U);

    out[0] = (uint8_t)((p_u >> 8U) & 0xFFU);
    out[1] = (uint8_t)(p_u & 0xFFU);
    out[2] = (uint8_t)((v_u >> 4U) & 0xFFU);
    out[3] = (uint8_t)(((v_u & 0x0FU) << 4U) | ((kp_u >> 8U) & 0x0FU));
    out[4] = (uint8_t)(kp_u & 0xFFU);
    out[5] = (uint8_t)((kd_u >> 4U) & 0xFFU);
    out[6] = (uint8_t)(((kd_u & 0x0FU) << 4U) | ((t_u >> 8U) & 0x0FU));
    out[7] = (uint8_t)(t_u & 0xFFU);
}

void proto_can_unpack_mit_cmd(const can_mit_range_t *r, const uint8_t in[8],
                              float *p, float *v, float *kp, float *kd, float *t_ff)
{
    const uint32_t p_u  = ((uint32_t)in[0] << 8U) | (uint32_t)in[1];
    const uint32_t v_u  = ((uint32_t)in[2] << 4U) | ((uint32_t)in[3] >> 4U);
    const uint32_t kp_u = (((uint32_t)in[3] & 0x0FU) << 8U) | (uint32_t)in[4];
    const uint32_t kd_u = ((uint32_t)in[5] << 4U) | ((uint32_t)in[6] >> 4U);
    const uint32_t t_u  = (((uint32_t)in[6] & 0x0FU) << 8U) | (uint32_t)in[7];

    *p    = uint_to_float(p_u,  -r->p_max,  r->p_max,  16U);
    *v    = uint_to_float(v_u,  -r->v_max,  r->v_max,  12U);
    *kp   = uint_to_float(kp_u,  0.0f,      r->kp_max, 12U);
    *kd   = uint_to_float(kd_u,  0.0f,      r->kd_max, 12U);
    *t_ff = uint_to_float(t_u,  -r->t_max,  r->t_max,  12U);
}

void proto_can_set_defaults(can_proto_cfg_t *cfg)
{
    memset(cfg, 0, sizeof(*cfg));
    cfg->baud_kbps        = BSP_CAN_DEFAULT_KBPS;
    cfg->timeout_ms       = 0U;
    cfg->upload_period_ms = 0U;
    cfg->pos_multi        = 1U; /* multi-turn rad in MIT feedback by default */
    cfg->motion_enabled   = 1U;
    /* Tuned for DengFOC-2208 high 12-bit resolution */
    cfg->range.p_max      = 12.5f;
    cfg->range.v_max      = 45.0f;
    cfg->range.kp_max     = 1.0f;
    cfg->range.kd_max     = 0.02f;
    cfg->range.t_max      = 0.10f;
    cfg->axis[0].rx_id     = 0x01U;
    cfg->axis[0].master_id = 0x00U;
    cfg->axis[1].rx_id     = 0x02U;
    cfg->axis[1].master_id = 0x00U;
}

bool proto_can_init(const can_proto_cfg_t *cfg, const can_proto_cb_t *cb)
{
    if (cfg != NULL) { g_cfg = *cfg; } else { proto_can_set_defaults(&g_cfg); }
    if (cb != NULL)  { g_cb  = *cb;  } else { memset(&g_cb, 0, sizeof(g_cb)); }
    g_axis_cmds[0] = g_axis_cmds[1] = 0U;
    g_cmd_seen[0]  = g_cmd_seen[1]  = false;
    g_rejected     = 0U;
    g_timeouts     = 0U;
    return bsp_can_init(g_cfg.baud_kbps, false);
}

bool proto_can_reconfig_baud(uint32_t baud_kbps, bool loopback)
{
    if (!bsp_can_init(baud_kbps, loopback)) { return false; }
    g_cfg.baud_kbps = baud_kbps;
    return true;
}

bool proto_can_send_feedback(unsigned axis_idx)
{
    if ((axis_idx >= 2U) || (g_cb.get_fb == NULL)) { return false; }
    can_axis_fb_t fb;
    memset(&fb, 0, sizeof(fb));
    g_cb.get_fb(axis_idx, &fb);

    const float pos_val = g_cfg.pos_multi ? fb.pos_rad : fb.single_turn_rad;
    const uint32_t p_u  = float_to_uint(pos_val,    -g_cfg.range.p_max, g_cfg.range.p_max, 16U);
    const uint32_t v_u  = float_to_uint(fb.vel_rads, -g_cfg.range.v_max, g_cfg.range.v_max, 12U);
    const uint32_t t_u  = float_to_uint(fb.tau_nm,   -g_cfg.range.t_max, g_cfg.range.t_max, 12U);

    bsp_can_frame_t tx;
    tx.id      = g_cfg.axis[axis_idx].master_id;
    tx.is_ext  = 0U;
    tx.dlc     = 8U;
    tx.data[0] = (uint8_t)(((fb.fault & 0x0FU) << 4U) | (g_cfg.axis[axis_idx].rx_id & 0x0FU));
    tx.data[1] = (uint8_t)((p_u >> 8U) & 0xFFU);
    tx.data[2] = (uint8_t)(p_u & 0xFFU);
    tx.data[3] = (uint8_t)((v_u >> 4U) & 0xFFU);
    tx.data[4] = (uint8_t)(((v_u & 0x0FU) << 4U) | ((t_u >> 8U) & 0x0FU));
    tx.data[5] = (uint8_t)(t_u & 0xFFU);
    tx.data[6] = (uint8_t)fb.t_mos_c;
    tx.data[7] = (uint8_t)(((fb.mode & 0x07U) << 5U) | ((fb.state & 0x07U) << 2U) | (fb.flags & 0x03U));
    return bsp_can_send(&tx);
}

static bool is_special_prefix(const uint8_t d[8])
{
    return (d[0] == 0xFFU) && (d[1] == 0xFFU) && (d[2] == 0xFFU) && (d[3] == 0xFFU) &&
           (d[4] == 0xFFU) && (d[5] == 0xFFU) && (d[6] == 0xFFU);
}

static void handle_mit_frame(unsigned idx, const bsp_can_frame_t *f, uint32_t now_ms)
{
    ++g_axis_cmds[idx];
    g_last_cmd_ms[idx] = now_ms;
    g_cmd_seen[idx]    = true;

    if (f->dlc == 0U) {
        (void)proto_can_send_feedback(idx);
        return;
    }
    if (f->dlc != 8U) {
        ++g_rejected;
        return;
    }

    if (is_special_prefix(f->data)) {
        switch (f->data[7]) {
        case 0xFCU:
            if (g_cfg.motion_enabled && (g_cb.on_enable != NULL)) { g_cb.on_enable(idx); }
            else { ++g_rejected; }
            break;
        case 0xFDU:
            if (g_cb.on_disable != NULL) { g_cb.on_disable(idx); }
            break;
        case 0xFEU:
            if (g_cfg.motion_enabled && (g_cb.on_zero_pos != NULL)) { g_cb.on_zero_pos(idx); }
            else { ++g_rejected; }
            break;
        case 0xFBU:
            if (g_cb.on_clear_fault != NULL) { g_cb.on_clear_fault(idx); }
            break;
        case 0xF9U:
            if (!g_cfg.motion_enabled || (g_cb.on_set_mode == NULL) || !g_cb.on_set_mode(idx, MODE_TORQUE)) { ++g_rejected; }
            break;
        case 0xFAU:
            if (!g_cfg.motion_enabled || (g_cb.on_set_mode == NULL) || !g_cb.on_set_mode(idx, MODE_SPEED)) { ++g_rejected; }
            break;
        case 0xF8U:
            if (!g_cfg.motion_enabled || (g_cb.on_set_mode == NULL) || !g_cb.on_set_mode(idx, MODE_POS)) { ++g_rejected; }
            break;
        case 0xF7U:
            if (!g_cfg.motion_enabled || (g_cb.on_set_mode == NULL) || !g_cb.on_set_mode(idx, MODE_MIT)) { ++g_rejected; }
            break;
        default:
            ++g_rejected;
            break;
        }
        (void)proto_can_send_feedback(idx);
        return;
    }

    if (!g_cfg.motion_enabled) {
        ++g_rejected;
        (void)proto_can_send_feedback(idx);
        return;
    }

    float p_des, v_des, kp, kd, t_ff;
    proto_can_unpack_mit_cmd(&g_cfg.range, f->data, &p_des, &v_des, &kp, &kd, &t_ff);
    if (g_cb.on_mit_cmd != NULL) {
        g_cb.on_mit_cmd(idx, p_des, v_des, kp, kd, t_ff);
    }
    (void)proto_can_send_feedback(idx);
}

static void handle_structured_cmd(unsigned idx, const bsp_can_frame_t *f, uint32_t now_ms)
{
    if (f->dlc < 1U) { ++g_rejected; return; }
    bsp_can_frame_t rsp;
    memset(&rsp, 0, sizeof(rsp));
    rsp.id     = (uint32_t)(CAN_RSP_ID_OFFSET + g_cfg.axis[idx].rx_id);
    rsp.is_ext = 0U;
    rsp.dlc    = 8U;

    const uint8_t cmd = f->data[0];
    rsp.data[0] = cmd;

    switch (cmd) {
    case 0x01U: /* Query version (always allowed even if CAN motion disabled) */
        rsp.data[1] = (uint8_t)CMFOC_FW_MAJOR;
        rsp.data[2] = (uint8_t)CMFOC_FW_MINOR;
        rsp.data[3] = (uint8_t)CMFOC_FW_PATCH;
        rsp.data[4] = (uint8_t)CMFOC_PROTO_VER_BYTE;
        rsp.data[5] = (uint8_t)CMFOC_HW_REV_CODE;
        rsp.data[6] = (uint8_t)CMFOC_AXIS_COUNT;
        rsp.data[7] = (uint8_t)(idx + 1U);
        (void)bsp_can_send(&rsp);
        break;

    case 0x02U: { /* Query status (always allowed) */
        can_axis_fb_t fb;
        memset(&fb, 0, sizeof(fb));
        if (g_cb.get_fb != NULL) { g_cb.get_fb(idx, &fb); }
        rsp.data[1] = fb.state;
        rsp.data[2] = fb.fault;
        rsp.data[3] = fb.mode;
        rsp.data[4] = fb.flags;
        rsp.data[5] = (uint8_t)((fb.vbus_mv + 50U) / 100U); /* 0.1 V */
        rsp.data[6] = (uint8_t)fb.t_mos_c;
        rsp.data[7] = g_cfg.motion_enabled;
        (void)bsp_can_send(&rsp);
        break;
    }

    case 0x03U: { /* Set target: [0x03, mode, f32_le(4B)] */
        if (!g_cfg.motion_enabled || (f->dlc < 6U)) {
            ++g_rejected;
            rsp.data[1] = 0xFFU;
            (void)bsp_can_send(&rsp);
            break;
        }
        const ctrl_mode_t m = (ctrl_mode_t)f->data[1];
        float val = 0.0f;
        memcpy(&val, &f->data[2], sizeof(float));
        if (isfinite(val) && (g_cb.on_set_target != NULL) &&
            ((m == MODE_TORQUE) || (m == MODE_SPEED) || (m == MODE_POS))) {
            g_last_cmd_ms[idx] = now_ms;
            g_cmd_seen[idx]    = true;
            g_cb.on_set_target(idx, m, val);
            rsp.data[1] = 0x00U;
            memcpy(&rsp.data[2], &val, sizeof(float));
        } else {
            ++g_rejected;
            rsp.data[1] = 0xFEU;
        }
        (void)bsp_can_send(&rsp);
        break;
    }

    case 0x04U: { /* Configure periodic feedback upload: [0x04, period_lo, period_hi, pos_multi] */
        if (f->dlc >= 3U) {
            const uint16_t per = (uint16_t)((uint16_t)f->data[1] | ((uint16_t)f->data[2] << 8U));
            g_cfg.upload_period_ms = (per > 0U && per < 5U) ? 5U : per;
        }
        if (f->dlc >= 4U) {
            g_cfg.pos_multi = (f->data[3] != 0U) ? 1U : 0U;
        }
        rsp.data[1] = (uint8_t)(g_cfg.upload_period_ms & 0xFFU);
        rsp.data[2] = (uint8_t)((g_cfg.upload_period_ms >> 8U) & 0xFFU);
        rsp.data[3] = g_cfg.pos_multi;
        (void)bsp_can_send(&rsp);
        break;
    }

    default:
        ++g_rejected;
        break;
    }
}

void proto_can_poll(uint32_t now_ms)
{
    /* Process up to 8 RX frames per main-loop pass (never starves UART or 2 kHz I2C) */
    bsp_can_frame_t frame;
    unsigned budget = 8U;
    while ((budget-- > 0U) && bsp_can_pop_rx(&frame)) {
        g_last_rx_id  = (uint16_t)(frame.id & 0x7FFU);
        g_last_rx_dlc = frame.dlc;
        memcpy(g_last_rx_data, frame.data, 8U);

        if (frame.is_ext) { continue; }
        for (unsigned i = 0U; i < 2U; ++i) {
            if (frame.id == g_cfg.axis[i].rx_id) {
                handle_mit_frame(i, &frame, now_ms);
            } else if (frame.id == (uint32_t)(CAN_CMD_ID_OFFSET + g_cfg.axis[i].rx_id)) {
                handle_structured_cmd(i, &frame, now_ms);
            }
        }
    }

    /* Optional periodic feedback upload */
    if ((g_cfg.upload_period_ms >= 5U) &&
        ((uint32_t)(now_ms - g_last_upload_ms) >= (uint32_t)g_cfg.upload_period_ms)) {
        g_last_upload_ms = now_ms;
        (void)proto_can_send_feedback(0U);
        (void)proto_can_send_feedback(1U);
    }

    /* Optional CAN command watchdog timeout */
    if ((g_cfg.timeout_ms > 0U) && (g_cb.is_bridge_on != NULL) && (g_cb.on_timeout != NULL)) {
        for (unsigned i = 0U; i < 2U; ++i) {
            if (g_cmd_seen[i] && g_cb.is_bridge_on(i) &&
                ((uint32_t)(now_ms - g_last_cmd_ms[i]) >= g_cfg.timeout_ms)) {
                g_cmd_seen[i] = false;
                ++g_timeouts;
                g_cb.on_timeout(i);
            }
        }
    }
}

bool proto_can_loopback_selftest(uint32_t *rx_ok_out, float *max_err_out)
{
    bsp_can_hw_stats_t saved;
    bsp_can_get_hw_stats(&saved);

    if (!bsp_can_init(g_cfg.baud_kbps, true)) { return false; }

    const float vecs[2][5] = {
        {  1.5708f,  2.50f, 0.35f, 0.006f,  0.015f },
        { -3.1416f, -5.00f, 0.08f, 0.002f, -0.020f }
    };

    uint32_t rx_ok = 0U;
    float max_err = 0.0f;

    for (unsigned k = 0U; k < 2U; ++k) {
        bsp_can_frame_t tx;
        tx.id     = g_cfg.axis[k].rx_id;
        tx.is_ext = 0U;
        tx.dlc    = 8U;
        proto_can_pack_mit_cmd(&g_cfg.range, vecs[k][0], vecs[k][1],
                               vecs[k][2], vecs[k][3], vecs[k][4], tx.data);
        if (!bsp_can_send(&tx)) { continue; }

        bsp_can_frame_t rx;
        bool got = false;
        for (uint32_t spin = 0U; spin < 100000U; ++spin) {
            if (bsp_can_pop_rx(&rx)) { got = true; break; }
        }
        if (got && (rx.id == tx.id) && (rx.dlc == 8U) && (memcmp(rx.data, tx.data, 8U) == 0)) {
            float p, v, kp, kd, t_ff;
            proto_can_unpack_mit_cmd(&g_cfg.range, rx.data, &p, &v, &kp, &kd, &t_ff);
            const float e0 = fabsf(p    - vecs[k][0]) / (2.0f * g_cfg.range.p_max);
            const float e1 = fabsf(v    - vecs[k][1]) / (2.0f * g_cfg.range.v_max);
            const float e2 = fabsf(kp   - vecs[k][2]) / g_cfg.range.kp_max;
            const float e3 = fabsf(kd   - vecs[k][3]) / g_cfg.range.kd_max;
            const float e4 = fabsf(t_ff - vecs[k][4]) / (2.0f * g_cfg.range.t_max);
            const float em = fmaxf(e0, fmaxf(e1, fmaxf(e2, fmaxf(e3, e4))));
            if (em > max_err) { max_err = em; }
            ++rx_ok;
        }
    }

    (void)bsp_can_init(g_cfg.baud_kbps, saved.loopback != 0U);
    if (rx_ok_out != NULL)   { *rx_ok_out = rx_ok; }
    if (max_err_out != NULL) { *max_err_out = max_err; }
    return (rx_ok == 2U) && (max_err < 0.001f);
}

void proto_can_set_authority(bool enabled)          { g_cfg.motion_enabled = enabled ? 1U : 0U; }
void proto_can_set_timeout(uint32_t timeout_ms)     { g_cfg.timeout_ms = timeout_ms; }
void proto_can_set_upload(uint16_t period_ms)       { g_cfg.upload_period_ms = (period_ms > 0U && period_ms < 5U) ? 5U : period_ms; }
void proto_can_set_pos_multi(bool multi)            { g_cfg.pos_multi = multi ? 1U : 0U; }

void proto_can_set_ids(unsigned axis_idx, uint16_t rx_id, uint16_t master_id)
{
    if (axis_idx >= 2U) { return; }
    g_cfg.axis[axis_idx].rx_id     = (uint16_t)(rx_id & 0x7FFU);
    g_cfg.axis[axis_idx].master_id = (uint16_t)(master_id & 0x7FFU);
}

void proto_can_set_range(float p_max, float v_max, float kp_max, float kd_max, float t_max)
{
    g_cfg.range.p_max  = p_max;
    g_cfg.range.v_max  = v_max;
    g_cfg.range.kp_max = kp_max;
    g_cfg.range.kd_max = kd_max;
    g_cfg.range.t_max  = t_max;
}

void proto_can_set_preset(bool std_cheetah)
{
    if (std_cheetah) {
        proto_can_set_range(12.5f, 45.0f, 500.0f, 5.0f, 18.0f);
    } else {
        proto_can_set_range(12.5f, 45.0f, 1.0f, 0.02f, 0.10f);
    }
}

void proto_can_get_cfg(can_proto_cfg_t *out)
{
    if (out != NULL) { *out = g_cfg; }
}

void proto_can_get_stats(can_proto_stats_t *out)
{
    if (out == NULL) { return; }
    bsp_can_get_hw_stats(&out->hw);
    out->axis_cmds[0] = g_axis_cmds[0];
    out->axis_cmds[1] = g_axis_cmds[1];
    out->rejected     = g_rejected;
    out->timeouts     = g_timeouts;
    out->last_rx_id   = g_last_rx_id;
    out->last_rx_dlc  = g_last_rx_dlc;
    memcpy(out->last_rx_data, g_last_rx_data, 8U);
}
