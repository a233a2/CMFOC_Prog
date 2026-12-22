#include "foc_observer.h"

#include <math.h>
#include <string.h>

#include "bsp_board.h"
#include "foc_math.h"

void foc_observer_init(foc_observer_t *obs)
{
    memset(obs, 0, sizeof(*obs));
    obs->dir = 1;
}

double foc_observer_mech_rad_unwrapped(const foc_observer_t *obs)
{
    return (double)obs->turns * (double)FOC_TWO_PI + (double)obs->frac_rad;
}

double foc_observer_pos_deg_rel(const foc_observer_t *obs)
{
    return (double)obs->dir * foc_observer_mech_rad_unwrapped(obs) * (double)FOC_RAD_TO_DEG - obs->pos_zero_deg;
}

float foc_observer_single_turn_deg(const foc_observer_t *obs)
{
    float ang = (float)obs->dir * obs->frac_rad;
    ang = foc_wrap_2pi(ang);
    return ang * FOC_RAD_TO_DEG;
}

void foc_observer_zero_position(foc_observer_t *obs)
{
    obs->pos_zero_deg = (double)obs->dir * foc_observer_mech_rad_unwrapped(obs) * (double)FOC_RAD_TO_DEG;
}

axis_fault_t foc_observer_update_rad_2k(foc_observer_t *obs,
                                        const foc_config_t *cfg,
                                        float meas_rad_in,
                                        uint16_t raw_12b,
                                        bool read_ok,
                                        uint32_t isr_tick,
                                        bool bridge_active)
{
    if (!read_ok) {
        ++obs->fail_streak;
        if (obs->fail_streak >= (FOC_ENC_TIMEOUT_MS * BSP_OUTER_HZ / 1000U)) {
            obs->valid = 0U;
            if (bridge_active) {
                return FAULT_ENC_LOSS;
            }
        }
        return FAULT_NONE;
    }

    obs->fail_streak = 0U;
    obs->raw         = raw_12b & 0x0FFFU;
    obs->valid       = 1U;
    const float meas_rad = foc_wrap_2pi(meas_rad_in);

    if (!obs->seeded) {
        obs->turns         = 0;
        obs->frac_rad      = meas_rad;
        obs->prev_meas_rad = meas_rad;
        obs->pll_omega     = 0.0f;
        obs->omega_filt    = 0.0f;
        obs->omega_fast    = 0.0f;
        obs->seeded        = 1U;
        obs->sample_tick   = isr_tick;
    } else {
        float pred_frac    = obs->frac_rad + obs->pll_omega * BSP_OUTER_DT_S;
        int32_t pred_turns = obs->turns;
        if (pred_frac >= FOC_TWO_PI) { pred_frac -= FOC_TWO_PI; ++pred_turns; }
        else if (pred_frac < 0.0f)   { pred_frac += FOC_TWO_PI; --pred_turns; }

        float err = foc_wrap_pi(meas_rad - pred_frac);

        /* Reject impossible single-sample I2C glitch */
        bool glitch = false;
        if (fabsf(err) > FOC_ENC_GLITCH_RAD) {
            glitch = true;
            ++obs->glitch_count;
            if (obs->glitch_count >= 6U) {
                if (bridge_active) {
                    return FAULT_ENC_LOSS;
                }
                /* Re-seed cleanly to new angle (must also update pred_frac so line 104 doesn't revert it!) */
                pred_frac          = meas_rad;
                obs->frac_rad      = meas_rad;
                obs->prev_meas_rad = meas_rad;
                obs->pll_omega     = 0.0f;
                obs->omega_fast    = 0.0f;
                obs->omega_filt    = 0.0f;
                obs->glitch_count  = 0U;
            }
            err = 0.0f;
        } else {
            obs->glitch_count = 0U;
        }

        /* Critically-damped discrete-time alpha-beta Luenberger observer
         * Double real pole at z = r = exp(-wn*T): zero overshoot, zero steady-state ramp lag. */
        const float wn        = FOC_TWO_PI * foc_clipf(cfg->pll_bw_hz, 5.0f, 250.0f);
        const float r         = expf(-wn * BSP_OUTER_DT_S);
        const float obs_alpha = 1.0f - r * r;
        const float obs_beta  = ((1.0f - r) * (1.0f - r)) / BSP_OUTER_DT_S;

        float next_frac    = pred_frac + obs_alpha * err;
        int32_t next_turns = pred_turns;
        while (next_frac >= FOC_TWO_PI) { next_frac -= FOC_TWO_PI; ++next_turns; }
        while (next_frac <  0.0f)       { next_frac += FOC_TWO_PI; --next_turns; }

        obs->pll_omega   = foc_clipf(obs->pll_omega + obs_beta * err, -400.0f, 400.0f);
        obs->turns       = next_turns;
        obs->frac_rad    = next_frac;
        obs->sample_tick = isr_tick;

        /* Low-phase-lag 1st-order band-limited derivative (140 Hz) for MIT impedance damping.
         * Recovers ~38 deg phase margin at 50-80 Hz vs 3rd-order (PLL + LPF) omega_filt. */
        if (!glitch) {
            const float d_meas  = foc_wrap_pi(meas_rad - obs->prev_meas_rad);
            obs->prev_meas_rad  = meas_rad;
            const float raw_vel = foc_clipf((float)obs->dir * (d_meas * (float)BSP_OUTER_HZ), -400.0f, 400.0f);
            const float wd      = FOC_TWO_PI * 140.0f;
            const float ad      = (wd * BSP_OUTER_DT_S) / (1.0f + wd * BSP_OUTER_DT_S);
            obs->omega_fast    += ad * (raw_vel - obs->omega_fast);
        }
    }

    const float omega_signed = (float)obs->dir * obs->pll_omega;
    const float wc_spd       = FOC_TWO_PI * foc_clipf(cfg->spd_lpf_hz, 5.0f, 350.0f);
    const float lpf_alpha    = (wc_spd * BSP_OUTER_DT_S) / (1.0f + wc_spd * BSP_OUTER_DT_S);
    obs->omega_filt         += lpf_alpha * (omega_signed - obs->omega_filt);

    return FAULT_NONE;
}

axis_fault_t foc_observer_update_2k(foc_observer_t *obs,
                                    const foc_config_t *cfg,
                                    uint16_t raw_12b,
                                    bool read_ok,
                                    uint32_t isr_tick,
                                    bool bridge_active)
{
    const float meas_rad = (float)(raw_12b & 0x0FFFU) * (FOC_TWO_PI / 4096.0f);
    return foc_observer_update_rad_2k(obs, cfg, meas_rad, raw_12b, read_ok, isr_tick, bridge_active);
}
