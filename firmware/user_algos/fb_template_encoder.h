#ifndef FB_TEMPLATE_ENCODER_H
#define FB_TEMPLATE_ENCODER_H

#include "foc_feedback.h"

/* Example custom 2 kHz physical encoder/sensor template (e.g. Hall, BiSS-C,
 * Tamagawa, custom SPI/I2C encoder). Feeds directly into CMFOC's multi-turn
 * Luenberger observer, ALIGN, Anti-Cogging, POS, and MIT control modes. */
extern const foc_fb_ops_t g_fb_template_encoder_ops;

#endif /* FB_TEMPLATE_ENCODER_H */
