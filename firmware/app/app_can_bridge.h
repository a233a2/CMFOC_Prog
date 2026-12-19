#ifndef APP_CAN_BRIDGE_H
#define APP_CAN_BRIDGE_H

#include "proto_can.h"

/* ==========================================================================
 * CMFOC_Prog1.0 CAN Protocol Application Bridge
 * ========================================================================== */

void app_can_bridge_init(const can_proto_cfg_t *cfg);
void app_can_set_mit_cmd(unsigned idx, float p_des, float v_des,
                         float kp, float kd, float t_ff);

#endif /* APP_CAN_BRIDGE_H */
