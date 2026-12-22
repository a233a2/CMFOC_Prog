#include "user_fb_register.h"

#include "fb_sixstep.h"
#include "foc_feedback.h"

/* ==========================================================================
 * User Feedback Source Registration Entry Point
 *
 * To register your own feedback source algorithm (sensorless observer or
 * custom physical encoder):
 *   1. Place your .h/.c files in firmware/user_algos/ (auto-discovered by
 *      both tools/build.ps1 and VS Code EIDE 4.1!).
 *   2. Include your header below and call foc_fb_register(&g_fb_my_algo_ops).
 *   3. Build & flash, then run:
 *        FBSOURCES
 *        SENSOR 1 MY_ALGO
 *        FBPARAM 1 SHOW
 *
 * Reference templates (unconditionally type-checked, stripped by --gc-sections
 * until registered below):
 *   - fb_template_sensorless.h / .c  (20 kHz ISR observer / estimator)
 *   - fb_template_encoder.h    / .c  (2 kHz custom physical sensor)
 *
 * See README_FEEDBACK_PLUGIN.md for full instructions and safety invariants.
 * ========================================================================== */

/* Optional compile-time smoke-test flag: -DCMFOC_ENABLE_USER_FB_TEMPLATES=1 */
#if defined(CMFOC_ENABLE_USER_FB_TEMPLATES) && (CMFOC_ENABLE_USER_FB_TEMPLATES != 0)
#include "fb_template_encoder.h"
#include "fb_template_sensorless.h"
#endif

void user_fb_register_all(void)
{
#if defined(CMFOC_ENABLE_USER_FB_TEMPLATES) && (CMFOC_ENABLE_USER_FB_TEMPLATES != 0)
    (void)foc_fb_register(&g_fb_template_sensorless_ops);
    (void)foc_fb_register(&g_fb_template_encoder_ops);
#endif

    /* Built-in high-speed sensorless six-step commutation plugin (ID = 5) */
    (void)foc_fb_register(&g_fb_sixstep_ops);

    /* Add your custom feedback source registration calls below:
     *   (void)foc_fb_register(&g_fb_my_algo_ops);
     */
}
