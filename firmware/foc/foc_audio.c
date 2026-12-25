#include "foc_audio.h"

#include <math.h>
#include <string.h>

#include "bsp_board.h"
#include "foc_axis.h"
#include "foc_math.h"

/* ==========================================================================
 * ITU-T G.711 u-law (mu=255) 256-entry decode LUT -> [-1.0f, +1.0f]
 * One single-cycle RAM load in 20 kHz ISR with ~14-bit quiet-signal precision.
 * ========================================================================== */
static float ulaw_decode_one(uint8_t uval)
{
    const uint8_t u = (uint8_t)(~uval);
    const int32_t sign = (u & 0x80U) ? -1 : 1;
    const uint32_t exp = (uint32_t)((u >> 4U) & 0x07U);
    const uint32_t man = (uint32_t)(u & 0x0FU);
    const int32_t mag  = (int32_t)(((man << 3U) + 0x84U) << exp) - 0x84;
    return (float)(sign * mag) * (1.0f / 32124.0f);
}

static float g_ulaw_lut[256];
static bool  g_ulaw_ready = false;

/* Built-in demo note format: freq_hz (0 = rest), dur_ms */
typedef struct {
    uint16_t freq_hz;
    uint16_t dur_ms;
} demo_note_t;

/* Demo 0: CMFOC Startup Chime / Arpeggio */
static const demo_note_t k_demo_0[] = {
    {  523U, 110U }, {  659U, 110U }, {  784U, 110U }, { 1047U, 260U },
    {    0U,  70U }, {  784U, 110U }, { 1047U, 360U }, {    0U, 120U }
};

/* Demo 1: Ode to Joy (Beethoven) */
static const demo_note_t k_demo_1[] = {
    {  659U, 260U }, {  659U, 260U }, {  698U, 260U }, {  784U, 260U },
    {  784U, 260U }, {  698U, 260U }, {  659U, 260U }, {  587U, 260U },
    {  523U, 260U }, {  523U, 260U }, {  587U, 260U }, {  659U, 260U },
    {  659U, 390U }, {  587U, 130U }, {  587U, 520U }, {    0U, 120U },
    {  659U, 260U }, {  659U, 260U }, {  698U, 260U }, {  784U, 260U },
    {  784U, 260U }, {  698U, 260U }, {  659U, 260U }, {  587U, 260U },
    {  523U, 260U }, {  523U, 260U }, {  587U, 260U }, {  659U, 260U },
    {  587U, 390U }, {  523U, 130U }, {  523U, 520U }, {    0U, 140U }
};

/* Demo 2: Twinkle Twinkle Little Star */
static const demo_note_t k_demo_2[] = {
    {  523U, 240U }, {  523U, 240U }, {  784U, 240U }, {  784U, 240U },
    {  880U, 240U }, {  880U, 240U }, {  784U, 480U },
    {  698U, 240U }, {  698U, 240U }, {  659U, 240U }, {  659U, 240U },
    {  587U, 240U }, {  587U, 240U }, {  523U, 480U }, {    0U, 140U }
};

typedef struct {
    volatile uint8_t  active;
    volatile uint8_t  mode;
    volatile uint8_t  drive_mode;     /* AUDIO_DRIVE_D_QUIET (0) or AUDIO_DRIVE_Q_LOUD (1) */
    uint8_t           demo_id;
    uint8_t           pcm_prebuf_ok;
    uint8_t           agc_active;
    uint8_t           tone_auto_exit;

    float             lock_theta_e;
    float             lock_sin;
    float             lock_cos;

    float             i_max_a;
    float             dc_hold_a;
    float             master_vol;
    float             env_gain;
    float             agc_gain;
    float             z_ref_ohm;      /* Impedance at 1 kHz for PCM voltage scaling */

    uint32_t          align_ticks;
    uint32_t          align_req_ticks;
    uint32_t          silent_ticks;

    /* 1st-order DC / sub-bass blocker for PCM stream */
    float             dc_x_prev;
    float             dc_y_prev;

    /* Polyphonic synth voices */
    foc_audio_voice_t voices[FOC_AUDIO_MAX_VOICES];

    /* Built-in demo sequencer */
    uint16_t          demo_idx;
    uint32_t          demo_ticks_rem;

    /* PCM u-law ring buffer (lock-free SPSC: main writes head, ISR reads tail) */
    uint32_t          pcm_rate_hz;
    float             pcm_frac;
    float             pcm_s0;
    float             pcm_s1;
    volatile uint32_t pcm_head;
    volatile uint32_t pcm_tail;
    volatile uint32_t pcm_underruns;
    volatile uint32_t pcm_overflows;
    uint16_t          peak_ma;
    uint8_t           pcm_ring[FOC_AUDIO_PCM_RING_SIZE];
} audio_axis_ctx_t;

static audio_axis_ctx_t g_aud[2];

static float calc_motor_z_ohm(const foc_config_t *cfg, float freq_hz)
{
    const float rs = foc_clipf(cfg->rs_ohm, 0.03f, 100.0f);
    const float ls = foc_clipf(cfg->ls_h, 1.0e-6f, 0.5f);
    const float xl = FOC_TWO_PI * freq_hz * ls;
    return sqrtf(rs * rs + xl * xl);
}

/* AC audio RMS heating is ~0.35-0.55x of peak amplitude (and inductive reactive power
 * circulates in the bridge rather than loading the DC PSU). Allow AC peak current up to
 * min(2.2 * iq_limit, 0.78 * ocp_a, BSP_HARD_IQ_LIM_A) while OCP, AGC, NTC & Overpower
 * stay 100% active. */
static float clamp_safe_imax(const foc_config_t *cfg, float req_i)
{
    const float ocp_a   = 0.001f * (float)((cfg->ocp_ma < BSP_HARD_OCP_MA) ? cfg->ocp_ma : BSP_HARD_OCP_MA);
    const float iq_lim  = foc_clipf(cfg->iq_limit_a, 0.05f, BSP_HARD_IQ_LIM_A);
    const float ceiling = fminf(fminf(2.20f * iq_lim, 0.78f * ocp_a), BSP_HARD_IQ_LIM_A);
    return foc_clipf(req_i, 0.05f, fmaxf(0.05f, ceiling));
}

static uint32_t pcm_ring_level(const audio_axis_ctx_t *a)
{
    return (a->pcm_head - a->pcm_tail) & FOC_AUDIO_PCM_RING_MASK;
}

static uint32_t pcm_ring_free(const audio_axis_ctx_t *a)
{
    return (a->pcm_tail - a->pcm_head - 1U) & FOC_AUDIO_PCM_RING_MASK;
}

static void get_demo_song(uint8_t demo_id, const demo_note_t **notes, uint16_t *count)
{
    if (demo_id == 1U) {
        *notes = k_demo_1;
        *count = (uint16_t)(sizeof(k_demo_1) / sizeof(k_demo_1[0]));
    } else if (demo_id == 2U) {
        *notes = k_demo_2;
        *count = (uint16_t)(sizeof(k_demo_2) / sizeof(k_demo_2[0]));
    } else {
        *notes = k_demo_0;
        *count = (uint16_t)(sizeof(k_demo_0) / sizeof(k_demo_0[0]));
    }
}

void foc_audio_init(void)
{
    if (!g_ulaw_ready) {
        for (uint32_t i = 0U; i < 256U; ++i) {
            g_ulaw_lut[i] = ulaw_decode_one((uint8_t)i);
        }
        g_ulaw_ready = true;
    }
    memset(g_aud, 0, sizeof(g_aud));
    for (unsigned i = 0U; i < 2U; ++i) {
        g_aud[i].drive_mode  = (uint8_t)AUDIO_DRIVE_Q_LOUD;
        g_aud[i].i_max_a     = FOC_AUDIO_DEF_IMAX_A;
        g_aud[i].dc_hold_a   = FOC_AUDIO_DEF_DCHOLD_A;
        g_aud[i].master_vol  = 0.85f;
        g_aud[i].agc_gain    = 1.0f;
        g_aud[i].pcm_rate_hz = FOC_AUDIO_DEFAULT_RATE_HZ;
    }
}

void foc_audio_prepare(uint8_t axis_idx,
                       const foc_config_t *cfg,
                       foc_audio_mode_t mode,
                       uint32_t pcm_rate_hz,
                       float i_max_a,
                       float dc_hold_a,
                       foc_audio_drive_t drive_mode,
                       uint8_t demo_id)
{
    if (axis_idx >= 2U) { return; }
    if (!g_ulaw_ready) { foc_audio_init(); }
    audio_axis_ctx_t *a = &g_aud[axis_idx];

    const float safe_i  = clamp_safe_imax(cfg, (i_max_a > 0.01f) ? i_max_a : FOC_AUDIO_DEF_IMAX_A);
    const float safe_dc = foc_clipf((dc_hold_a >= 0.0f) ? dc_hold_a : FOC_AUDIO_DEF_DCHOLD_A,
                                    0.0f, fminf(0.45f * safe_i, 0.50f));
    uint32_t rate = (pcm_rate_hz == 0U) ? FOC_AUDIO_DEFAULT_RATE_HZ : pcm_rate_hz;
    if (rate < FOC_AUDIO_MIN_RATE_HZ) { rate = FOC_AUDIO_MIN_RATE_HZ; }
    if (rate > FOC_AUDIO_MAX_RATE_HZ) { rate = FOC_AUDIO_MAX_RATE_HZ; }

    const uint32_t pm = __get_PRIMASK();
    __disable_irq();
    a->active          = 0U;
    a->mode            = (uint8_t)mode;
    a->drive_mode      = (drive_mode == AUDIO_DRIVE_D_QUIET)
                         ? (uint8_t)AUDIO_DRIVE_D_QUIET : (uint8_t)AUDIO_DRIVE_Q_LOUD;
    a->demo_id         = demo_id;
    a->pcm_prebuf_ok   = 0U;
    a->agc_active      = 0U;
    a->tone_auto_exit  = 0U;
    a->i_max_a         = safe_i;
    a->dc_hold_a       = safe_dc;
    a->master_vol      = 1.0f;
    a->env_gain        = 0.0f;
    a->agc_gain        = 1.0f;
    a->z_ref_ohm       = calc_motor_z_ohm(cfg, 1000.0f);
    a->align_ticks     = 0U;
    a->align_req_ticks = BSP_MS_TO_PWM_TICKS(180U);
    a->silent_ticks    = 0U;
    a->dc_x_prev       = 0.0f;
    a->dc_y_prev       = 0.0f;
    memset(a->voices, 0, sizeof(a->voices));
    a->demo_idx        = 0U;
    a->demo_ticks_rem  = 0U;
    a->pcm_rate_hz     = rate;
    a->pcm_frac        = 0.0f;
    a->pcm_s0          = 0.0f;
    a->pcm_s1          = 0.0f;
    a->pcm_head        = 0U;
    a->pcm_tail        = 0U;
    a->pcm_underruns   = 0U;
    a->pcm_overflows   = 0U;
    a->peak_ma         = 0U;
    __set_PRIMASK(pm);
}

void foc_audio_on_enter_axis(uint8_t axis_idx, const foc_axis_t *ax)
{
    if ((axis_idx >= 2U) || (ax == NULL)) { return; }
    audio_axis_ctx_t *a = &g_aud[axis_idx];
    float lock_th = 0.0f;
    if (ax->fast.valid && ax->fast.calibrated) {
        const float pp = (float)((ax->cfg.pole_pairs > 0U) ? ax->cfg.pole_pairs : 1U);
        lock_th = foc_wrap_pi((float)ax->fast.dir * pp * ax->fast.frac_rad + ax->fast.elec_zero);
        a->align_req_ticks = BSP_MS_TO_PWM_TICKS(40U);
    } else {
        a->align_req_ticks = BSP_MS_TO_PWM_TICKS(180U);
    }
    a->lock_theta_e = lock_th;
    a->lock_sin     = foc_sinf(lock_th);
    a->lock_cos     = foc_cosf(lock_th);
    a->align_ticks  = 0U;
    a->env_gain     = 0.0f;
    a->agc_gain     = 1.0f;
    a->z_ref_ohm    = calc_motor_z_ohm(&ax->cfg, 1000.0f);
    a->active       = 1U;
}

void foc_audio_on_stop_axis(uint8_t axis_idx)
{
    if (axis_idx >= 2U) { return; }
    audio_axis_ctx_t *a = &g_aud[axis_idx];
    a->active         = 0U;
    a->mode           = (uint8_t)AUDIO_MODE_OFF;
    a->tone_auto_exit = 0U;
    a->pcm_head       = 0U;
    a->pcm_tail       = 0U;
    memset(a->voices, 0, sizeof(a->voices));
}

void foc_audio_set_volume(uint8_t axis_idx, const foc_config_t *cfg, float vol_01, float i_max_a)
{
    if (axis_idx >= 2U) { return; }
    audio_axis_ctx_t *a = &g_aud[axis_idx];
    const float v    = foc_clipf(vol_01, 0.0f, 1.0f);
    const float imax = (i_max_a > 0.01f) ? clamp_safe_imax(cfg, i_max_a) : a->i_max_a;
    const float zref = calc_motor_z_ohm(cfg, 1000.0f);
    const uint32_t pm = __get_PRIMASK();
    __disable_irq();
    a->master_vol = v;
    a->i_max_a    = imax;
    if (a->dc_hold_a > 0.45f * imax) { a->dc_hold_a = 0.45f * imax; }
    a->z_ref_ohm  = zref;
    __set_PRIMASK(pm);
}

void foc_audio_set_drive_mode(uint8_t axis_idx, foc_audio_drive_t drive_mode)
{
    if (axis_idx >= 2U) { return; }
    g_aud[axis_idx].drive_mode = (drive_mode == AUDIO_DRIVE_D_QUIET)
                                 ? (uint8_t)AUDIO_DRIVE_D_QUIET
                                 : (uint8_t)AUDIO_DRIVE_Q_LOUD;
}

foc_audio_drive_t foc_audio_get_drive_mode(uint8_t axis_idx)
{
    if (axis_idx >= 2U) { return AUDIO_DRIVE_Q_LOUD; }
    return (g_aud[axis_idx].drive_mode == (uint8_t)AUDIO_DRIVE_D_QUIET)
           ? AUDIO_DRIVE_D_QUIET : AUDIO_DRIVE_Q_LOUD;
}

void foc_audio_set_tone(uint8_t axis_idx, const foc_config_t *cfg,
                        float freq_hz, uint32_t dur_ms, float amp_01, uint8_t wave)
{
    if (axis_idx >= 2U) { return; }
    audio_axis_ctx_t *a = &g_aud[axis_idx];
    const float f   = foc_clipf(freq_hz, 40.0f, 6000.0f);
    const float z   = calc_motor_z_ohm(cfg, f);
    const float amp = foc_clipf(amp_01, 0.0f, 1.0f);
    const uint32_t ttl = (dur_ms > 0U) ? BSP_MS_TO_PWM_TICKS(dur_ms) : 0U;

    const uint32_t pm = __get_PRIMASK();
    __disable_irq();
    memset(a->voices, 0, sizeof(a->voices));
    a->voices[0].freq_hz    = f;
    a->voices[0].z_ohm      = z;
    a->voices[0].target_amp = amp;
    a->voices[0].cur_amp    = 0.0f;
    a->voices[0].phase      = 0.0f;
    a->voices[0].ttl_ticks  = ttl;
    a->voices[0].wave       = (wave <= (uint8_t)AUDIO_WAVE_SAW) ? wave : (uint8_t)AUDIO_WAVE_SQR;
    a->voices[0].active     = (amp > 0.001f) ? 1U : 0U;
    a->tone_auto_exit       = (dur_ms > 0U) ? 1U : 0U;
    a->silent_ticks         = 0U;
    __set_PRIMASK(pm);
}

void foc_audio_apply_synth_frame(uint8_t axis_idx, const foc_config_t *cfg,
                                 uint8_t voice_count, const uint8_t *voice_records)
{
    if (axis_idx >= 2U) { return; }
    audio_axis_ctx_t *a = &g_aud[axis_idx];
    if (voice_count > FOC_AUDIO_MAX_VOICES) { voice_count = FOC_AUDIO_MAX_VOICES; }

    float freqs[FOC_AUDIO_MAX_VOICES];
    float zs[FOC_AUDIO_MAX_VOICES];
    float amps[FOC_AUDIO_MAX_VOICES];
    uint8_t waves[FOC_AUDIO_MAX_VOICES];
    for (uint8_t k = 0U; k < voice_count; ++k) {
        const uint8_t *r = &voice_records[(uint32_t)k * 6U];
        const uint16_t f_dhz  = (uint16_t)r[0] | ((uint16_t)r[1] << 8U);
        const uint16_t amp_pm = (uint16_t)r[2] | ((uint16_t)r[3] << 8U);
        const uint8_t  wv     = r[4];
        freqs[k] = foc_clipf((float)f_dhz * 0.1f, 30.0f, 6500.0f);
        zs[k]    = calc_motor_z_ohm(cfg, freqs[k]);
        amps[k]  = foc_clipf((float)amp_pm * 0.001f, 0.0f, 1.0f);
        waves[k] = (wv <= (uint8_t)AUDIO_WAVE_SAW) ? wv : (uint8_t)AUDIO_WAVE_TRI;
    }

    const uint32_t pm = __get_PRIMASK();
    __disable_irq();
    a->tone_auto_exit = 0U;
    for (uint8_t k = 0U; k < FOC_AUDIO_MAX_VOICES; ++k) {
        foc_audio_voice_t *v = &a->voices[k];
        if ((k < voice_count) && (amps[k] > 0.001f)) {
            if (!v->active || (fabsf(v->freq_hz - freqs[k]) > 1.5f)) {
                v->freq_hz = freqs[k];
                v->z_ohm   = zs[k];
            }
            v->target_amp = amps[k];
            v->wave       = waves[k];
            v->ttl_ticks  = 0U;
            v->active     = 1U;
        } else {
            v->target_amp = 0.0f;
            v->ttl_ticks  = 0U;
        }
    }
    __set_PRIMASK(pm);
}

void foc_audio_push_pcm_ulaw(uint8_t axis_mask, uint8_t fmt_stereo,
                             const uint8_t *samples, uint32_t count)
{
    if ((samples == NULL) || (count == 0U)) { return; }
    if (fmt_stereo != 0U) {
        const uint32_t pairs = count / 2U;
        for (uint32_t p = 0U; p < pairs; ++p) {
            if (axis_mask & 1U) {
                audio_axis_ctx_t *a0 = &g_aud[0];
                if (pcm_ring_free(a0) > 0U) {
                    const uint32_t h = a0->pcm_head;
                    a0->pcm_ring[h] = samples[p * 2U];
                    __DMB();
                    a0->pcm_head = (h + 1U) & FOC_AUDIO_PCM_RING_MASK;
                } else {
                    ++a0->pcm_overflows;
                }
            }
            if (axis_mask & 2U) {
                audio_axis_ctx_t *a1 = &g_aud[1];
                if (pcm_ring_free(a1) > 0U) {
                    const uint32_t h = a1->pcm_head;
                    a1->pcm_ring[h] = samples[p * 2U + 1U];
                    __DMB();
                    a1->pcm_head = (h + 1U) & FOC_AUDIO_PCM_RING_MASK;
                } else {
                    ++a1->pcm_overflows;
                }
            }
        }
    } else {
        for (unsigned ax = 0U; ax < 2U; ++ax) {
            if (!(axis_mask & (1U << ax))) { continue; }
            audio_axis_ctx_t *a = &g_aud[ax];
            uint32_t free_n = pcm_ring_free(a);
            uint32_t to_wr  = (count <= free_n) ? count : free_n;
            if (to_wr < count) {
                a->pcm_overflows += (count - to_wr);
            }
            uint32_t h = a->pcm_head;
            for (uint32_t k = 0U; k < to_wr; ++k) {
                a->pcm_ring[h] = samples[k];
                h = (h + 1U) & FOC_AUDIO_PCM_RING_MASK;
            }
            __DMB();
            a->pcm_head = h;
        }
    }
}

bool foc_audio_any_active(void)
{
    return (g_aud[0].active != 0U) || (g_aud[1].active != 0U);
}

void foc_audio_get_stat(uint8_t axis_idx, foc_audio_axis_stat_t *out)
{
    if ((axis_idx >= 2U) || (out == NULL)) { return; }
    const audio_axis_ctx_t *a = &g_aud[axis_idx];
    const uint32_t lvl = pcm_ring_level(a);
    uint8_t vcnt = 0U;
    for (unsigned k = 0U; k < FOC_AUDIO_MAX_VOICES; ++k) {
        if (a->voices[k].active && (a->voices[k].cur_amp > 0.005f)) { ++vcnt; }
    }
    out->mode      = a->mode;
    out->fill_pct  = (uint8_t)((lvl * 100U) / FOC_AUDIO_PCM_RING_SIZE);
    out->voices    = vcnt;
    out->flags     = (uint8_t)(
        (a->active        ? 0x01U : 0x00U) |
        (a->pcm_prebuf_ok ? 0x02U : 0x00U) |
        (a->agc_active    ? 0x04U : 0x00U) |
        ((a->mode == (uint8_t)AUDIO_MODE_DEMO) ? 0x08U : 0x00U) |
        ((a->drive_mode == (uint8_t)AUDIO_DRIVE_Q_LOUD) ? 0x10U : 0x00U));
    out->underruns = (uint16_t)((a->pcm_underruns > 65535U) ? 65535U : a->pcm_underruns);
    out->peak_ma   = a->peak_ma;
}

const char *foc_audio_mode_name(uint8_t mode)
{
    static const char *const names[] = { "OFF", "SYNTH", "PCM", "DEMO" };
    return (mode < (sizeof(names) / sizeof(names[0]))) ? names[mode] : "?";
}

const char *foc_audio_drive_name(uint8_t drive_mode)
{
    return (drive_mode == (uint8_t)AUDIO_DRIVE_Q_LOUD) ? "Q" : "D";
}

/* Fast single-precision FPU oscillator evaluation over phase in [0, 1) */
static inline float eval_wave(uint8_t wave, float ph)
{
    if (wave == (uint8_t)AUDIO_WAVE_SIN) {
        return foc_sinf((ph - 0.5f) * FOC_TWO_PI);
    }
    if (wave == (uint8_t)AUDIO_WAVE_TRI) {
        return (ph < 0.5f) ? (4.0f * ph - 1.0f) : (3.0f - 4.0f * ph);
    }
    if (wave == (uint8_t)AUDIO_WAVE_SQR) {
        /* Normalized full-scale soft-edged square wave (rich harmonics, max punch) */
        const float s = foc_sinf((ph - 0.5f) * FOC_TWO_PI);
        const float k = 4.5f * s;
        return foc_clipf(1.22f * k / (1.0f + fabsf(k)), -1.0f, 1.0f);
    }
    /* AUDIO_WAVE_SAW */
    return 2.0f * ph - 1.0f;
}

/* 20-30 kHz Audio Deadtime Voltage Feedforward Compensation:
 * Recovers small audio voltages on ultra-low-R motors (e.g. 0.06-0.2 Ohm FPV motors)
 * that would otherwise be swallowed by the 0.15-0.30 V MOSFET deadtime deadband.
 * Uses measured phase current polarity when |i| >= blend, smoothly seeded by voltage
 * polarity inside the deadband, capped conservatively at <= 72% of HW deadtime so
 * it never overcompensates or self-oscillates. */
static void audio_deadtime_compensate_ab(const foc_config_t *cfg,
                                         float iu,
                                         float iv,
                                         float vbus,
                                         float *va,
                                         float *vb)
{
    if (vbus <= 6.0f) { return; }
    float dt_ns = (cfg->dt_en && (cfg->dt_comp_ns > 10.0f))
                  ? (0.85f * cfg->dt_comp_ns)
                  : (0.72f * (float)BSP_DEADTIME_ACT_NS);
    dt_ns = foc_clipf(dt_ns, 0.0f, 1200.0f);
    if (dt_ns <= 10.0f) { return; }

    const float v_dt = vbus * (float)BSP_PWM_HZ * (dt_ns * 1.0e-9f);
    const float blend_i = (cfg->dt_blend_a >= 0.015f) ? cfg->dt_blend_a : 0.045f;
    const float iw = -(iu + iv);

    /* Phase command voltages for deadband breakaway polarity */
    const float vu = *va;
    const float vv = -0.5f * (*va) + FOC_SQRT3_2 * (*vb);
    const float vw = -0.5f * (*va) - FOC_SQRT3_2 * (*vb);
    const float v_blend = fmaxf(0.18f * v_dt, 0.03f);

    float su = foc_clipf(iu / blend_i, -1.0f, 1.0f);
    float sv = foc_clipf(iv / blend_i, -1.0f, 1.0f);
    float sw = foc_clipf(iw / blend_i, -1.0f, 1.0f);
    if (fabsf(su) < 0.99f) {
        const float cu = foc_clipf(vu / v_blend, -1.0f, 1.0f);
        su += (1.0f - fabsf(su)) * 0.65f * cu;
    }
    if (fabsf(sv) < 0.99f) {
        const float cv = foc_clipf(vv / v_blend, -1.0f, 1.0f);
        sv += (1.0f - fabsf(sv)) * 0.65f * cv;
    }
    if (fabsf(sw) < 0.99f) {
        const float cw = foc_clipf(vw / v_blend, -1.0f, 1.0f);
        sw += (1.0f - fabsf(sw)) * 0.65f * cw;
    }

    /* Clarke projection of balanced per-phase deadtime sign vector */
    const float ba = (2.0f / 3.0f) * (su - 0.5f * (sv + sw));
    const float bb = FOC_INV_SQRT3 * (sv - sw);
    *va += v_dt * ba;
    *vb += v_dt * bb;
}

static void apply_audio_svpwm(volatile axis_telem_t *t,
                              float va,
                              float vb,
                              float vbus,
                              foc_duty_t *duty)
{
    const float inv_vbus = 1.0f / fmaxf(vbus, 6.0f);
    const float pu = va * inv_vbus;
    const float pv = (-0.5f * va + FOC_SQRT3_2 * vb) * inv_vbus;
    const float pw = (-0.5f * va - FOC_SQRT3_2 * vb) * inv_vbus;

    const float vhi = fmaxf(pu, fmaxf(pv, pw));
    const float vlo = fminf(pu, fminf(pv, pw));
    const float off = 0.5f * (vhi + vlo);
    const float half_max = 0.5f * BSP_MAX_DUTY_SPREAD;

    float du = 0.5f + foc_clipf(pu - off, -half_max, half_max);
    float dv = 0.5f + foc_clipf(pv - off, -half_max, half_max);
    float dw = 0.5f + foc_clipf(pw - off, -half_max, half_max);

    const float dhi = fmaxf(du, fmaxf(dv, dw));
    const float dlo = fminf(du, fminf(dv, dw));
    t->duty_spread_pm = (uint32_t)((dhi - dlo) * 1000.0f + 0.5f);
    duty->u = du;
    duty->v = dv;
    duty->w = dw;
}

axis_fault_t foc_audio_step_20k(foc_axis_t *ax,
                                volatile axis_telem_t *t,
                                float iu,
                                float iv,
                                float vbus,
                                foc_duty_t *duty,
                                uint8_t *done_evt)
{
    const uint8_t idx = ax->axis_idx;
    audio_axis_ctx_t *a = &g_aud[idx];
    const foc_config_t *cfg = &ax->cfg;

    /* Clarke & Park into locked magnetic d-axis frame */
    const float ia = iu;
    const float ib = (iu + 2.0f * iv) * FOC_INV_SQRT3;
    const float s  = a->lock_sin;
    const float c  = a->lock_cos;
    const float id = ia * c + ib * s;
    const float iq = ib * c - ia * s;

    const float th_scale  = (idx < 2U) ? g_bsp_thermal_scale[idx] : 1.0f;
    const float i_eff     = a->i_max_a * th_scale;
    const float rs        = foc_clipf(cfg->rs_ohm, 0.03f, 100.0f);
    const float v_bus_max = BSP_MAX_DUTY_SPREAD * vbus * FOC_INV_SQRT3;
    const float v_max     = fminf(foc_clipf(cfg->vlim_v, 1.0f, BSP_HARD_VLIM_V), v_bus_max);

    /* Phase 1: Soft d-axis alignment ramp (locks rotor magnetically with zero jerk) */
    if (a->align_ticks < a->align_req_ticks) {
        ++a->align_ticks;
        const float frac = (float)a->align_ticks / (float)((a->align_req_ticks > 0U) ? a->align_req_ticks : 1U);
        const float v_hold = foc_clipf(frac * a->dc_hold_a * rs, 0.0f, 0.5f * v_max);
        t->id_ma        = (int32_t)(1000.0f * id);
        t->iq_ma        = (int32_t)(1000.0f * iq);
        t->iq_ref_ma    = 0;
        t->vd_mv        = (int32_t)(1000.0f * v_hold);
        t->vq_mv        = 0;
        t->theta_e_mrad = (int32_t)(a->lock_theta_e * 1000.0f);
        float va = v_hold * c;
        float vb = v_hold * s;
        audio_deadtime_compensate_ab(cfg, iu, iv, vbus, &va, &vb);
        apply_audio_svpwm(t, va, vb, vbus, duty);
        return FAULT_NONE;
    }

    /* Smooth master fade-in */
    if (a->env_gain < 1.0f) {
        a->env_gain = fminf(1.0f, a->env_gain + 28.0f * BSP_PWM_DT_S);
    }

    float v_audio   = 0.0f;
    bool  has_sound = false;

    if (a->mode == (uint8_t)AUDIO_MODE_DEMO) {
        const demo_note_t *notes = NULL;
        uint16_t ncnt = 0U;
        get_demo_song(a->demo_id, &notes, &ncnt);

        if (a->demo_ticks_rem == 0U) {
            if (a->demo_idx >= ncnt) {
                a->active = 0U;
                a->mode   = (uint8_t)AUDIO_MODE_OFF;
                if (done_evt != NULL) { *done_evt = FOC_EVT_AUDIO_DONE; }
                duty->u = duty->v = duty->w = 0.5f;
                return FAULT_NONE;
            }
            const demo_note_t *nt = &notes[a->demo_idx++];
            a->demo_ticks_rem = BSP_MS_TO_PWM_TICKS(nt->dur_ms);
            if (nt->freq_hz > 0U) {
                a->voices[0].freq_hz    = (float)nt->freq_hz;
                a->voices[0].z_ohm      = calc_motor_z_ohm(cfg, (float)nt->freq_hz);
                a->voices[0].target_amp = 0.95f;
                a->voices[0].wave       = (uint8_t)AUDIO_WAVE_SQR;
                a->voices[0].active     = 1U;
            } else {
                a->voices[0].target_amp = 0.0f;
            }
        } else {
            --a->demo_ticks_rem;
            if (a->demo_ticks_rem <= BSP_MS_TO_PWM_TICKS(12U)) {
                a->voices[0].target_amp = 0.0f;
            }
        }
    }

    if ((a->mode == (uint8_t)AUDIO_MODE_SYNTH) || (a->mode == (uint8_t)AUDIO_MODE_DEMO)) {
        const float dt       = BSP_PWM_DT_S;
        const float atk_step = 200.0f * dt;  /* ~5 ms click-free attack */
        const float rel_step = 100.0f * dt;  /* ~10 ms smooth release */
        float v_sum = 0.0f;
        uint8_t live_cnt = 0U;

        for (uint8_t k = 0U; k < FOC_AUDIO_MAX_VOICES; ++k) {
            foc_audio_voice_t *v = &a->voices[k];
            if (!v->active) { continue; }
            if (v->ttl_ticks > 0U) {
                if (--v->ttl_ticks == 0U) {
                    v->target_amp = 0.0f;
                }
            }
            if (v->cur_amp < v->target_amp) {
                v->cur_amp = fminf(v->target_amp, v->cur_amp + atk_step);
            } else if (v->cur_amp > v->target_amp) {
                v->cur_amp = fmaxf(v->target_amp, v->cur_amp - rel_step);
            }
            if ((v->target_amp <= 0.001f) && (v->cur_amp <= 0.002f)) {
                v->cur_amp = 0.0f;
                v->active  = 0U;
                continue;
            }
            ++live_cnt;
            v->phase += v->freq_hz * dt;
            if (v->phase >= 1.0f) { v->phase -= 1.0f; }
            const float w = eval_wave(v->wave, v->phase);
            /* Impedance-aware voltage: V = amp * i_eff * |Z(f)| keeps pitch loudness uniform */
            v_sum += w * v->cur_amp * i_eff * v->z_ohm;
        }

        if (live_cnt > 1U) {
            const float norm = (live_cnt == 2U) ? 0.74f :
                               (live_cnt == 3U) ? 0.60f :
                               (live_cnt == 4U) ? 0.52f : 0.44f;
            v_sum *= norm;
        }
        v_audio   = v_sum * a->master_vol * a->env_gain;
        has_sound = (live_cnt > 0U);

        if ((a->mode == (uint8_t)AUDIO_MODE_SYNTH) && a->tone_auto_exit && !has_sound) {
            a->active         = 0U;
            a->mode           = (uint8_t)AUDIO_MODE_OFF;
            a->tone_auto_exit = 0U;
            if (done_evt != NULL) { *done_evt = FOC_EVT_AUDIO_DONE; }
            duty->u = duty->v = duty->w = 0.5f;
            return FAULT_NONE;
        }
    } else if (a->mode == (uint8_t)AUDIO_MODE_PCM) {
        const uint32_t lvl = pcm_ring_level(a);
        const uint32_t prebuf_thresh = (a->pcm_rate_hz / 12U); /* ~83 ms pre-buffer */
        if (!a->pcm_prebuf_ok) {
            if (lvl >= prebuf_thresh) {
                const uint32_t tail = a->pcm_tail;
                a->pcm_s0 = g_ulaw_lut[a->pcm_ring[tail]];
                a->pcm_s1 = g_ulaw_lut[a->pcm_ring[(tail + 1U) & FOC_AUDIO_PCM_RING_MASK]];
                __DMB();
                a->pcm_tail = (tail + 2U) & FOC_AUDIO_PCM_RING_MASK;
                a->pcm_frac = 0.0f;
                a->pcm_prebuf_ok = 1U;
            }
        }
        if (a->pcm_prebuf_ok) {
            const float step = (float)a->pcm_rate_hz * BSP_PWM_DT_S;
            a->pcm_frac += step;
            while (a->pcm_frac >= 1.0f) {
                a->pcm_frac -= 1.0f;
                const uint32_t tail = a->pcm_tail;
                if (tail != a->pcm_head) {
                    a->pcm_s0 = a->pcm_s1;
                    a->pcm_s1 = g_ulaw_lut[a->pcm_ring[tail]];
                    __DMB();
                    a->pcm_tail = (tail + 1U) & FOC_AUDIO_PCM_RING_MASK;
                } else {
                    ++a->pcm_underruns;
                    a->pcm_s0 *= 0.92f;
                    a->pcm_s1  = 0.0f;
                    if (fabsf(a->pcm_s0) < 0.002f) {
                        a->pcm_prebuf_ok = 0U;
                    }
                    break;
                }
            }
            const float raw_s = a->pcm_s0 + a->pcm_frac * (a->pcm_s1 - a->pcm_s0);
            /* PWM-rate-aware 1st-order HPF / DC blocker (~90 Hz in Q-loud to prevent rotor creep,
             * ~20 Hz in D-quiet to remove DC offset) */
            const float fc_hp = (a->drive_mode == (uint8_t)AUDIO_DRIVE_Q_LOUD) ? 90.0f : 20.0f;
            const float alpha = 1.0f / (1.0f + FOC_TWO_PI * fc_hp * BSP_PWM_DT_S);
            const float y     = alpha * (a->dc_y_prev + raw_s - a->dc_x_prev);
            a->dc_x_prev = raw_s;
            a->dc_y_prev = y;
            /* 1.85x scale delivers full vocal presence while AGC guards peak current */
            v_audio   = y * (1.85f * i_eff * a->z_ref_ohm) * a->master_vol * a->env_gain;
            has_sound = true;
        }
    }

    /* Auto-idle thermal relief: when silent >600 ms, relax DC hold to 0 V */
    float dc_scale = 1.0f;
    if (has_sound) {
        a->silent_ticks = 0U;
    } else {
        if (a->silent_ticks < BSP_PWM_HZ) { ++a->silent_ticks; }
        if (a->silent_ticks > ((BSP_PWM_HZ * 3U) / 5U)) {
            dc_scale = 0.0f;
        }
    }

    /* Real-time peak current soft-limiter (prevents OCP trips on ultra-low-R motors
     * while letting clean AC peaks reach full requested loudness!) */
    const float ocp_a = 0.001f * (float)((cfg->ocp_ma < BSP_HARD_OCP_MA) ? cfg->ocp_ma : BSP_HARD_OCP_MA);
    const float i_abs = fmaxf(fabsf(id), fabsf(iq));
    const uint32_t i_ma = (uint32_t)(i_abs * 1000.0f);
    if (i_ma > (uint32_t)a->peak_ma) {
        a->peak_ma = (uint16_t)((i_ma > 65535U) ? 65535U : i_ma);
    }
    const float agc_thresh = fminf(1.08f * i_eff + a->dc_hold_a, 0.85f * ocp_a);
    if (i_abs > agc_thresh) {
        a->agc_gain   = fmaxf(0.12f, a->agc_gain * 0.86f);
        a->agc_active = 1U;
    } else {
        a->agc_gain = fminf(1.0f, a->agc_gain + 0.0025f * (1.0f - a->agc_gain));
        if (a->agc_gain > 0.96f) { a->agc_active = 0U; }
    }

    const float v_hold = dc_scale * a->dc_hold_a * rs;
    const float v_sig  = a->agc_gain * v_audio;
    float vd, vq;
    if (a->drive_mode == (uint8_t)AUDIO_DRIVE_Q_LOUD) {
        /* Loud Mode: light d-axis magnetic spring holds rotor centered;
         * high-frequency AC on q-axis drives tangential bell resonance (3-10x louder!) */
        vd = v_hold;
        vq = v_sig;
    } else {
        /* Quiet Stable Mode: pure d-axis radial injection (zero tangential torque) */
        vd = v_hold + v_sig;
        vq = 0.0f;
    }

    const float v_norm = sqrtf(vd * vd + vq * vq);
    if (v_norm > v_max) {
        const float k = v_max / v_norm;
        vd *= k;
        vq *= k;
    }

    t->id_ma        = (int32_t)(1000.0f * id);
    t->iq_ma        = (int32_t)(1000.0f * iq);
    t->iq_ref_ma    = 0;
    t->vd_mv        = (int32_t)(1000.0f * vd);
    t->vq_mv        = (int32_t)(1000.0f * vq);
    t->theta_e_mrad = (int32_t)(a->lock_theta_e * 1000.0f);

    float va = vd * c - vq * s;
    float vb = vd * s + vq * c;
    audio_deadtime_compensate_ab(cfg, iu, iv, vbus, &va, &vb);
    apply_audio_svpwm(t, va, vb, vbus, duty);
    return FAULT_NONE;
}
