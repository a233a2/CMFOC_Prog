#ifndef PROTO_CAN_H
#define PROTO_CAN_H

#include <stdbool.h>
#include <stdint.h>

#include "bsp_can.h"
#include "foc_types.h"

/* ==========================================================================
 * CMFOC_Prog1.0 Unified CAN Protocol (v1.0, Classic CAN 2.0, 1 Mbps default)
 *
 * 1. Standard 11-bit MIT Control Frames (ID = axis.rx_id, default M1=0x01, M2=0x02):
 *    - Special frames (FF FF FF FF FF FF FF <cmd>):
 *        0xFC: Enable axis (requires CAN authority + calibrated + no fault)
 *        0xFD: Disable axis & clear rearm lock
 *        0xFE: Zero user mechanical position (stopped)
 *        0xFB: Clear recoverable fault
 *        0xF9: Select TORQUE mode (stopped)
 *        0xFA: Select SPEED mode (stopped)
 *        0xF8: Select POS mode (stopped)
 *        0xF7: Select MIT mode (stopped)
 *    - MIT 8-byte control frame: p_des(16b) | v_des(12b) | kp(12b) | kd(12b) | t_ff(12b)
 *    - Immediate feedback on axis.master_id (default 0x00)
 *
 * 2. Structured CMFOC v1.0 Command/Query (ID = 0x100 + rx_id -> Reply 0x200 + rx_id):
 *    - byte0 = cmd:
 *        0x01: Query Version -> [0x01, fw_maj, fw_min, fw_patch, proto_ver, hw_rev, axis_cnt, axis_idx]
 *        0x02: Query Status  -> [0x02, state, fault, mode, flags, vbus_dV, t_mos_c, can_auth]
 *        0x03: Set Target    -> byte1=mode(2=IQ,3=RPM,4=POS), bytes2..5=float32 LE target
 *        0x04: Set Upload    -> byte1=period_ms_lo, byte2=period_ms_hi, byte3=pos_multi(0/1)
 * ========================================================================== */

#define CAN_CMD_ID_OFFSET   0x100U
#define CAN_RSP_ID_OFFSET   0x200U

typedef struct {
    float p_max;    /* rad */
    float v_max;    /* rad/s */
    float kp_max;   /* N*m / rad */
    float kd_max;   /* N*m*s / rad */
    float t_max;    /* N*m */
} can_mit_range_t;

typedef struct {
    uint16_t rx_id;
    uint16_t master_id;
} can_axis_id_t;

typedef struct {
    uint32_t        baud_kbps;
    uint32_t        timeout_ms;
    uint16_t        upload_period_ms;   /* 0 = disabled */
    uint8_t         pos_multi;          /* 0 = single-turn, 1 = multi-turn */
    uint8_t         motion_enabled;     /* 1 = CAN has motion authority */
    can_mit_range_t range;
    can_axis_id_t   axis[2];
} can_proto_cfg_t;

typedef struct {
    float    pos_rad;           /* multi-turn relative [rad] */
    float    single_turn_rad;   /* physical single-turn [0, 2*pi) [rad] */
    float    vel_rads;
    float    tau_nm;
    uint8_t  state;
    uint8_t  fault;
    uint8_t  mode;
    uint8_t  flags;             /* bit0=bridge, bit1=enc_ok, bit2=enc_cal */
    uint16_t vbus_mv;
    int8_t   t_mos_c;
} can_axis_fb_t;

typedef struct {
    void (*on_enable)(unsigned axis_idx);
    void (*on_disable)(unsigned axis_idx);
    void (*on_zero_pos)(unsigned axis_idx);
    void (*on_clear_fault)(unsigned axis_idx);
    bool (*on_set_mode)(unsigned axis_idx, ctrl_mode_t mode);
    void (*on_set_target)(unsigned axis_idx, ctrl_mode_t mode, float value);
    void (*on_mit_cmd)(unsigned axis_idx, float p_des, float v_des,
                       float kp, float kd, float t_ff);
    void (*on_timeout)(unsigned axis_idx);
    void (*get_fb)(unsigned axis_idx, can_axis_fb_t *out);
    bool (*is_bridge_on)(unsigned axis_idx);
} can_proto_cb_t;

typedef struct {
    bsp_can_hw_stats_t hw;
    uint32_t           axis_cmds[2];
    uint32_t           rejected;
    uint32_t           timeouts;
    uint16_t           last_rx_id;
    uint8_t            last_rx_dlc;
    uint8_t            last_rx_data[8];
} can_proto_stats_t;

void proto_can_set_defaults(can_proto_cfg_t *cfg);
bool proto_can_init(const can_proto_cfg_t *cfg, const can_proto_cb_t *cb);
bool proto_can_reconfig_baud(uint32_t baud_kbps, bool loopback);

void proto_can_poll(uint32_t now_ms);
bool proto_can_send_feedback(unsigned axis_idx);
bool proto_can_loopback_selftest(uint32_t *rx_ok_out, float *max_err_out);

void proto_can_set_authority(bool enabled);
void proto_can_set_ids(unsigned axis_idx, uint16_t rx_id, uint16_t master_id);
void proto_can_set_range(float p_max, float v_max, float kp_max, float kd_max, float t_max);
void proto_can_set_preset(bool std_cheetah);
void proto_can_set_timeout(uint32_t timeout_ms);
void proto_can_set_upload(uint16_t period_ms);
void proto_can_set_pos_multi(bool multi);

void proto_can_get_cfg(can_proto_cfg_t *out);
void proto_can_get_stats(can_proto_stats_t *out);

void proto_can_pack_mit_cmd(const can_mit_range_t *r, float p, float v,
                            float kp, float kd, float t_ff, uint8_t out[8]);
void proto_can_unpack_mit_cmd(const can_mit_range_t *r, const uint8_t in[8],
                              float *p, float *v, float *kp, float *kd, float *t_ff);

#endif /* PROTO_CAN_H */
