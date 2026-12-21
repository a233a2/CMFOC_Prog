#ifndef FB_TEMPLATE_SENSORLESS_H
#define FB_TEMPLATE_SENSORLESS_H

#include "foc_feedback.h"

/* Example custom 20 kHz sensorless observer template.
 * Copy & rename this file pair to implement your own estimator (HFI, EKF,
 * MRAS, Active Flux, ESO/LADRC, Super-Twisting SMO, etc.). */
extern const foc_fb_ops_t g_fb_template_sensorless_ops;

#endif /* FB_TEMPLATE_SENSORLESS_H */
