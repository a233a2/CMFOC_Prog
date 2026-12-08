#ifndef BSP_CAN_H
#define BSP_CAN_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint32_t id;
    uint8_t  dlc;
    uint8_t  is_ext;
    uint8_t  data[8];
} bsp_can_frame_t;

typedef struct {
    uint32_t baud_kbps;
    uint8_t  ready;
    uint8_t  loopback;
    uint8_t  bus_off;
    uint8_t  stb_level;
    uint8_t  tec;
    uint8_t  rec;
    uint8_t  err_type;
    uint32_t rx_frames;
    uint32_t tx_frames;
    uint32_t rx_ovf;
    uint32_t tx_drop;
} bsp_can_hw_stats_t;

bool bsp_can_init(uint32_t baud_kbps, bool loopback);
bool bsp_can_send(const bsp_can_frame_t *frame);
bool bsp_can_pop_rx(bsp_can_frame_t *out);
void bsp_can_flush_rx(void);
void bsp_can_get_hw_stats(bsp_can_hw_stats_t *out);

#endif /* BSP_CAN_H */
