#ifndef FOC_COMP_H
#define FOC_COMP_H

#include <stdbool.h>
#include <stdint.h>

#include "foc_axis.h"

/* ==========================================================================
 * CMFOC_Prog1.0 Phase 3 Compensation & Identification Suite
 *  1) 256-bin Bidirectional ILC Anti-Cogging
 *  2) 10-point Bidirectional OLS Friction Identification & Feedforward
 *  3) 6-point Locked-Rotor Closed-Loop Deadtime (+ Rs) ID & 20kHz Comp
 * ========================================================================== */

/* ---- Anti-Cogging -------------------------------------------------------- */
void  foc_cog_clear(foc_axis_t *ax, volatile axis_telem_t *t);
void  foc_cog_prepare(foc_axis_t *ax);
void  foc_cog_start(foc_axis_t *ax);
void  foc_cog_sync_telem(const foc_axis_t *ax, volatile axis_telem_t *t);
void  foc_cog_step_2k(foc_axis_t *ax, volatile axis_telem_t *t, bool *done);
float foc_cog_lookup_20k(const foc_cog_t *cg, float mech_rad, float gain);

/* ---- Friction Identification & Feedforward ------------------------------- */
void  foc_fric_start(foc_axis_t *ax);
void  foc_fric_step_2k(foc_axis_t *ax, volatile axis_telem_t *t, bool *done, bool *failed);
float foc_fric_feedforward_a(const foc_config_t *cfg, float ref_rpm);
float foc_fric_speed_pt(unsigned idx);

/* ---- Deadtime Identification & 20 kHz Compensation ----------------------- */
void  foc_dt_start(foc_axis_t *ax);
float foc_dt_get_id_ref_20k(const foc_axis_t *ax);
void  foc_dt_record_20k(foc_axis_t *ax,
                        float iu,
                        float iv,
                        float id,
                        float vd,
                        float sin_e,
                        float cos_e,
                        float vbus,
                        bool *done,
                        bool *failed);
void  foc_dt_compensate_ab(const foc_config_t *cfg,
                           float iu,
                           float iv,
                           float vbus,
                           float *va,
                           float *vb);

#endif /* FOC_COMP_H */
