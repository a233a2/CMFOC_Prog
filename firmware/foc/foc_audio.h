#ifndef FOC_AUDIO_H
#define FOC_AUDIO_H

#include <stdbool.h>
#include <stdint.h>

#include "foc_types.h"

/* ==========================================================================
 * CMFOC Motor Audio / Singing Engine (20-30 kHz Class-D d-Axis Injection)
 * - Polyphonic DDS Synthesizer (6 voices/axis, impedance-compensated |Z(f)|)
 * - Real-Time 8-bit u-law PCM Streaming (32 KB/axis SRAM ring, linear interp)
 * - Built-in Flash Demo Melodies & Single-Tone Test Generator
 * - Universal Safe Drive: works with or without encoder, live OCP soft-limiter
 * ========================================================================== */

#define FOC_AUDIO_MAX_VOICES      6U
#define FOC_AUDIO_PCM_RING_SIZE   32768U /* Power of 2: 32 KB/axis (~2.7s @ 12 kHz u-law) */
#define FOC_AUDIO_PCM_RING_MASK   (FOC_AUDIO_PCM_RING_SIZE - 1U)

#define FOC_AUDIO_DEFAULT_RATE_HZ 12000U
#define FOC_AUDIO_MIN_RATE_HZ     6000U
#define FOC_AUDIO_MAX_RATE_HZ     24000U

#define FOC_AUDIO_DEF_IMAX_A      0.30f
#define FOC_AUDIO_DEF_DCHOLD_A    0.08f

typedef enum {
    AUDIO_MODE_OFF   = 0U,
    AUDIO_MODE_SYNTH = 1U,
    AUDIO_MODE_PCM   = 2U,
    AUDIO_MODE_DEMO  = 3U
} foc_audio_mode_t;

typedef enum {
    AUDIO_WAVE_SIN = 0U,
    AUDIO_WAVE_TRI = 1U,
    AUDIO_WAVE_SQR = 2U,
    AUDIO_WAVE_SAW = 3U
} foc_audio_wave_t;

typedef struct {
    float    freq_hz;
    float    z_ohm;       /* Precomputed |Z(f)| = sqrt(Rs^2 + (2*pi*f*Ls)^2) */
    float    target_amp;  /* [0.0 .. 1.0] */
    float    cur_amp;     /* Smoothed envelope [0.0 .. 1.0] */
    float    phase;       /* [0.0 .. 1.0) normalized phase */
    uint32_t ttl_ticks;   /* 0 = continuous, >0 = countdown in PWM ticks */
    uint8_t  wave;        /* foc_audio_wave_t */
    uint8_t  active;
} foc_audio_voice_t;

typedef struct {
    uint8_t  mode;        /* foc_audio_mode_t */
    uint8_t  fill_pct;    /* PCM ring buffer fill [0..100] */
    uint8_t  voices;      /* Active synth voice count */
    uint8_t  flags;       /* bit0=active, bit1=prebuf_ready, bit2=agc_active, bit3=demo */
    uint16_t underruns;
    uint16_t peak_ma;
} foc_audio_axis_stat_t;

struct foc_axis_s;

void foc_audio_init(void);

/* Configure axis before entering AXIS_AUDIO (called from CLI / main context) */
void foc_audio_prepare(uint8_t axis_idx,
                       const foc_config_t *cfg,
                       foc_audio_mode_t mode,
                       uint32_t pcm_rate_hz,
                       float i_max_a,
                       float dc_hold_a,
                       uint8_t demo_id);

/* Hook called on AXIS_BOOTSTRAP -> AXIS_AUDIO transition and on STOP/FAULT */
void foc_audio_on_enter_axis(uint8_t axis_idx, const struct foc_axis_s *ax);
void foc_audio_on_stop_axis(uint8_t axis_idx);

/* Runtime controls (safe to call from main loop while AXIS_AUDIO is running) */
void foc_audio_set_volume(uint8_t axis_idx, const foc_config_t *cfg, float vol_01, float i_max_a);
void foc_audio_set_tone(uint8_t axis_idx, const foc_config_t *cfg,
                        float freq_hz, uint32_t dur_ms, float amp_01, uint8_t wave);
void foc_audio_apply_synth_frame(uint8_t axis_idx, const foc_config_t *cfg,
                                 uint8_t voice_count, const uint8_t *voice_records);
void foc_audio_push_pcm_ulaw(uint8_t axis_mask, uint8_t fmt_stereo,
                             const uint8_t *samples, uint32_t count);

/* Query live telemetry for 50 Hz binary status frame & CLI AUDIO STATUS */
bool foc_audio_any_active(void);
void foc_audio_get_stat(uint8_t axis_idx, foc_audio_axis_stat_t *out);
const char *foc_audio_mode_name(uint8_t mode);

/* 20-30 kHz ADC ISR step (single-precision FPU only, zero double arithmetic) */
axis_fault_t foc_audio_step_20k(struct foc_axis_s *ax,
                                volatile axis_telem_t *t,
                                float iu,
                                float iv,
                                float vbus,
                                foc_duty_t *duty,
                                uint8_t *done_evt);

#endif /* FOC_AUDIO_H */
