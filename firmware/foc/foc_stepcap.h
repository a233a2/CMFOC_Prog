#ifndef FOC_STEPCAP_H
#define FOC_STEPCAP_H

#include <stdbool.h>
#include <stdint.h>

#include "foc_types.h"

/* ==========================================================================
 * Onboard High-Rate Step Response Capture Engine
 *  - STEP_KIND_CUR_D / CUR_Q : 20,000 Hz exact ISR capture (50 us/sample)
 *  - STEP_KIND_SPD           :  1,000 Hz decimated outer-loop capture (1 ms)
 * ========================================================================== */

typedef enum {
    STEP_KIND_NONE  = 0U,
    STEP_KIND_CUR_D = 1U,
    STEP_KIND_CUR_Q = 2U,
    STEP_KIND_SPD   = 3U
} step_kind_t;

typedef struct {
    int16_t ref;   /* mA (CUR) or 0.1 RPM (SPD) */
    int16_t meas;  /* mA (CUR) or 0.1 RPM (SPD) */
    int16_t aux1;  /* mV (Vd/Vq for CUR) or mA (Iq for SPD) */
    int16_t aux2;  /* mA (Iq/Id for CUR) or mV (Vq for SPD) */
} step_sample_t;

typedef struct {
    uint8_t       active;
    uint8_t       valid;
    uint8_t       axis_idx;
    uint8_t       kind;         /* step_kind_t */
    uint32_t      rate_hz;
    uint16_t      pre_samples;
    uint16_t      total_samples;
    uint16_t      write_idx;
    uint16_t      settle_ticks;
    uint8_t       decim_tog;
    float         base_val;     /* A (CUR) or RPM (SPD) */
    float         step_val;     /* A (CUR) or RPM (SPD) */
    step_sample_t buf[FOC_STEP_MAX_SAMPLES];
} foc_stepcap_t;

extern foc_stepcap_t g_stepcap;

void foc_stepcap_reset(void);

bool foc_stepcap_arm(uint8_t axis_idx,
                     step_kind_t kind,
                     float base_val,
                     float step_val,
                     uint16_t total_samples);

/* Query active 20 kHz current-step reference BEFORE PI (returns true if CUR step owns this axis) */
bool foc_stepcap_get_cur_ref_20k(uint8_t axis_idx,
                                 float *id_ref_out,
                                 float *iq_ref_out);

/* Record tick-exact sample AFTER PI (returns true when capture just finished) */
bool foc_stepcap_record_20k(uint8_t axis_idx,
                            float id_ref,
                            float iq_ref,
                            float id_meas,
                            float iq_meas,
                            float vd_v,
                            float vq_v);

/* Returns true when speed capture just finished on this axis */
bool foc_stepcap_step_2k(uint8_t axis_idx,
                         float rpm_meas,
                         float iq_meas,
                         float vq_v,
                         float *rpm_ref_out);

const char *foc_stepcap_kind_name(uint8_t kind);

#endif /* FOC_STEPCAP_H */
