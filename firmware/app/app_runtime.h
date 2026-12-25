#ifndef APP_RUNTIME_H
#define APP_RUNTIME_H

#include <stdbool.h>
#include <stdint.h>

#include "bsp_board.h"
#include "foc_axis.h"
#include "foc_types.h"

/* ==========================================================================
 * CMFOC_Prog1.0 Application Runtime State, Safety Interlocks & Fault Helpers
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
#define PENDING_AUDIO       10U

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

extern volatile board_runtime_t g_board;
extern drive_axis_t             g_drv[2];
extern bool                     g_flash_loaded;

static inline bool app_bus_ready_ok(uint32_t mv)
{
    return (mv >= BSP_BUS_READY_MIN_MV) && (mv <= BSP_BUS_READY_MAX_MV);
}

static inline bool app_bus_run_ok(uint32_t mv)
{
    return (mv >= BSP_BUS_RUN_MIN_MV) && (mv <= BSP_BUS_RUN_MAX_MV);
}

static inline uint32_t app_abs_ma(float a)
{
    return (uint32_t)(((a < 0.0f) ? -a : a) * 1000.0f);
}

static inline int16_t app_clip_i16(int32_t v)
{
    if (v >  32767) { return  32767; }
    if (v < -32768) { return -32768; }
    return (int16_t)v;
}

void app_runtime_init(void);
void app_axis_bridge_off(drive_axis_t *d);
void app_trip_axis(drive_axis_t *d, axis_fault_t reason);
void app_trip_both(axis_fault_t reason);
bool app_any_bridge_active(void);
void app_snapshot_axis(unsigned idx, axis_telem_t *out);
void app_sync_prev_samples(void);

#endif /* APP_RUNTIME_H */
