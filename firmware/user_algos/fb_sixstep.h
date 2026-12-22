#ifndef FB_SIXSTEP_H
#define FB_SIXSTEP_H

#include "foc_feedback.h"

/* High-speed sensorless six-step commutation feedback source ("SIXSTEP" / "BLDC6" / "HS6").
 *
 * Uses a trapezoidal ZOH virtual-flux observer with speed-adaptive DC leak
 * (tolerant to rough flux_wb estimates), a high-speed 26 krad/s tracking PLL,
 * virtual 3-phase Hall sector quantization with hysteresis + digital delay &
 * electronic advance timing, hexagonal 180-deg six-step overmodulation, and
 * fast per-tick peak-current foldback protection.
 *
 * Designed for high-KV, low-R/low-L brushless motors (e.g. X2212 KV980 @ 12-24V)
 * with zero hardware modification and zero Hall sensors.
 */
extern const foc_fb_ops_t g_fb_sixstep_ops;

#endif /* FB_SIXSTEP_H */
