#include "fb_template_encoder.h"

#include <stdint.h>

#include "cmfoc_version.h"

/* ==========================================================================
 * CMFOC Reference Template: Custom 2 kHz Physical Encoder / Sensor
 *
 * Replace tpl_enc_init() and tpl_enc_read_2k() with your hardware driver
 * (e.g. Hall GPIO/timer interpolation, BiSS-C, Tamagawa RS-485, MA730 SPI,
 * resolver RDC, etc.). Return a 12-bit mechanical angle [0..4095] covering
 * [0, 360 deg). CMFOC automatically handles multi-turn unwrapping, Luenberger
 * velocity estimation, 20 kHz angle extrapolation, ALIGN, Anti-Cogging,
 * Friction ID, POS, and MIT modes!
 * ========================================================================== */

static uint16_t g_tpl_enc_raw[CMFOC_AXIS_COUNT];

static void tpl_enc_init(uint8_t axis_idx)
{
    if (axis_idx < CMFOC_AXIS_COUNT) {
        g_tpl_enc_raw[axis_idx] = 0U;
    }
    /* Initialize your peripheral (GPIO / SPI / Timer / UART) here */
}

static bool tpl_enc_read_2k(uint8_t axis_idx, const foc_config_t *cfg, uint16_t *raw_12b_out)
{
    (void)cfg;
    if ((axis_idx >= CMFOC_AXIS_COUNT) || (raw_12b_out == NULL)) {
        return false;
    }
    /* Read your sensor and map [0..360 deg) -> [0..4095] */
    *raw_12b_out = g_tpl_enc_raw[axis_idx] & 0x0FFFU;
    return true;
}

const foc_fb_ops_t g_fb_template_encoder_ops = {
    .id                 = FOC_FB_ID_AUTO,
    .name               = "TPL_ENC",
    .aliases            = { "TEMPLATE_ENC", NULL, NULL },
    .kind               = FOC_FB_KIND_ENCODER,
    .caps               = FOC_FB_CAP_POS_MIT | FOC_FB_CAP_CLOSED_FF,
    .param_names        = { NULL },
    .is_hw_supported    = NULL,
    .init               = tpl_enc_init,
    .set_default_params = NULL,
    .validate_params    = NULL,
    .sync_model         = NULL,
    .reset              = NULL,
    .read_enc_2k        = tpl_enc_read_2k,
    .step_20k           = NULL,
    .record_voltage_20k = NULL,
    .snapshot_2k        = NULL,
    .request_reversal   = NULL,
    .format_status      = NULL
};
