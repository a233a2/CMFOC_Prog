#ifndef ENC_ABZ_H
#define ENC_ABZ_H

#include <stdbool.h>
#include <stdint.h>

/* ==========================================================================
 * CMFOC 3.1 Dual 32-bit Hardware Quadrature ABZ Encoder Driver
 *   M1 (J32): TIMER1_CH0/CH1 (PA15 / PB3, AF1, 32-bit) + Z index PC9  (EXTI9)
 *   M2 (J33): TIMER4_CH0/CH1 (PA0  / PA1, AF2, 32-bit) + Z index PC14 (EXTI14)
 * Compiles as a lightweight stub on CMFOC 3.0 (CMFOC_HW_REV_30).
 * ========================================================================== */

typedef struct {
    uint8_t  initialized;
    uint32_t raw_cnt;
    uint32_t z_pulses;
    uint32_t z_latched_cnt;
} abz_diag_t;

extern volatile abz_diag_t g_abz_diag[2];

/* Lazy-init hardware quadrature timer + Z index EXTI for axis (0=M1, 1=M2) */
void enc_abz_ensure_init(unsigned axis_idx);

/* Read 32-bit signed quadrature counter */
int32_t enc_abz_read_count(unsigned axis_idx);

/* Read native-resolution single-turn angle [0, 2*pi) rad + optional 12-bit display count.
 * Lazy-inits hardware timer on first call; wrap-safe across 32-bit counter rollover. */
bool enc_abz_read_rad(unsigned axis_idx, uint32_t cpr, float *mech_rad_out, uint16_t *raw_12b_out);

/* ISR-safe O(1) float32 native-resolution angle read [0, 2*pi) rad for 20 kHz current loop.
 * Requires prior initialization via enc_abz_ensure_init() / enc_abz_read_rad(). */
bool enc_abz_read_rad_isr(unsigned axis_idx, uint32_t cpr, float *mech_rad_out);

/* Read single-turn normalized 12-bit angle [0..4095] (legacy / telemetry helper) */
bool enc_abz_read_12b(unsigned axis_idx, uint32_t cpr, uint16_t *raw_12b_out);

#endif /* ENC_ABZ_H */
