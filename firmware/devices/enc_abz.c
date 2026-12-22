#include "enc_abz.h"

#include <stddef.h>

#include "bsp_board.h"
#include "foc_math.h"

volatile abz_diag_t g_abz_diag[2] = { { 0 }, { 0 } };

#if defined(CMFOC_HW_REV_31)

typedef struct {
    uint32_t last_hw;
    uint32_t last_cpr;
    int64_t  total_cnt;
    int32_t  mod_cnt;
} abz_unwrap_t;

static abz_unwrap_t g_abz_unwrap[2];

static int32_t abz_sample_mod_atomic(unsigned axis_idx, uint32_t cpr)
{
    const int32_t icpr = (int32_t)cpr;
    abz_unwrap_t *u    = &g_abz_unwrap[axis_idx];
    const uint32_t pm  = __get_PRIMASK();
    __disable_irq();

    const uint32_t hw    = (axis_idx == 0U) ? TIMER_CNT(TIMER1) : TIMER_CNT(TIMER4);
    const int32_t  delta = (int32_t)(hw - u->last_hw);
    u->last_hw    = hw;
    u->total_cnt += (int64_t)delta;

    int32_t m;
    if (u->last_cpr != cpr) {
        m = (int32_t)(u->total_cnt % (int64_t)icpr);
        if (m < 0) { m += icpr; }
        u->last_cpr = cpr;
    } else {
        m = u->mod_cnt + delta;
        if ((m >= icpr) || (m < 0)) {
            m %= icpr;
            if (m < 0) { m += icpr; }
        }
    }
    u->mod_cnt = m;
    g_abz_diag[axis_idx].raw_cnt = hw;

    __set_PRIMASK(pm);
    return m;
}

static void init_quad_timer(uint32_t timer_periph)
{
    timer_deinit(timer_periph);
    timer_parameter_struct tb = {
        .prescaler         = 0U,
        .alignedmode       = TIMER_COUNTER_EDGE,
        .counterdirection  = TIMER_COUNTER_UP,
        .period            = UINT32_MAX,
        .clockdivision     = TIMER_CKDIV_DIV1,
        .repetitioncounter = 0U
    };
    timer_init(timer_periph, &tb);

    /* Configure input capture digital filter for EMI immunity (~0.32 us @ 100 MHz, 0.40 us @ 60 MHz) */
    timer_ic_parameter_struct ic = {
        .icpolarity  = TIMER_IC_POLARITY_RISING,
        .icselection = TIMER_IC_SELECTION_DIRECTTI,
        .icprescaler = TIMER_IC_PSC_DIV1,
        .icfilter    = (BSP_APB1_HZ >= 45000000U) ? 7U : 6U
    };
    timer_input_capture_config(timer_periph, TIMER_CH_0, &ic);
    timer_input_capture_config(timer_periph, TIMER_CH_1, &ic);
    timer_quadrature_decoder_mode_config(
        timer_periph, TIMER_ENCODER_MODE2, TIMER_IC_POLARITY_RISING, TIMER_IC_POLARITY_RISING);
    timer_counter_value_config(timer_periph, 0U);
    timer_enable(timer_periph);
}

void enc_abz_ensure_init(unsigned axis_idx)
{
    if ((axis_idx >= 2U) || g_abz_diag[axis_idx].initialized) { return; }

    rcu_periph_clock_enable(RCU_SYSCFG);

    if (axis_idx == 0U) {
        /* M1 ABZ (J32): PA15 (TIMER1_CH0 AF1), PB3 (TIMER1_CH1 AF1), PC9 (Z EXTI9) */
        rcu_periph_clock_enable(RCU_GPIOA);
        rcu_periph_clock_enable(RCU_GPIOB);
        rcu_periph_clock_enable(RCU_GPIOC);
        rcu_periph_clock_enable(RCU_TIMER1);

        gpio_af_set(GPIOA, GPIO_AF_1, GPIO_PIN_15);
        gpio_mode_set(GPIOA, GPIO_MODE_AF, GPIO_PUPD_PULLUP, GPIO_PIN_15);
        gpio_af_set(GPIOB, GPIO_AF_1, GPIO_PIN_3);
        gpio_mode_set(GPIOB, GPIO_MODE_AF, GPIO_PUPD_PULLUP, GPIO_PIN_3);

        init_quad_timer(TIMER1);

        /* Z index input on PC9 -> EXTI_9 (low priority, never preempts 20 kHz FOC) */
        gpio_mode_set(GPIOC, GPIO_MODE_INPUT, GPIO_PUPD_PULLUP, GPIO_PIN_9);
        syscfg_exti_line_config(EXTI_SOURCE_GPIOC, EXTI_SOURCE_PIN9);
        exti_init(EXTI_9, EXTI_INTERRUPT, EXTI_TRIG_RISING);
        exti_interrupt_flag_clear(EXTI_9);
        NVIC_SetPriority(EXTI5_9_IRQn, 4U);
        NVIC_EnableIRQ(EXTI5_9_IRQn);
    } else {
        /* M2 ABZ (J33): PA0 (TIMER4_CH0 AF2), PA1 (TIMER4_CH1 AF2), PC14 (Z EXTI14) */
        rcu_periph_clock_enable(RCU_GPIOA);
        rcu_periph_clock_enable(RCU_GPIOC);
        rcu_periph_clock_enable(RCU_TIMER4);

        gpio_af_set(GPIOA, GPIO_AF_2, GPIO_PIN_0 | GPIO_PIN_1);
        gpio_mode_set(GPIOA, GPIO_MODE_AF, GPIO_PUPD_PULLUP, GPIO_PIN_0 | GPIO_PIN_1);

        init_quad_timer(TIMER4);

        /* Z index input on PC14 -> EXTI_14 (LXTAL kept disabled) */
        gpio_mode_set(GPIOC, GPIO_MODE_INPUT, GPIO_PUPD_PULLUP, GPIO_PIN_14);
        syscfg_exti_line_config(EXTI_SOURCE_GPIOC, EXTI_SOURCE_PIN14);
        exti_init(EXTI_14, EXTI_INTERRUPT, EXTI_TRIG_RISING);
        exti_interrupt_flag_clear(EXTI_14);
        NVIC_SetPriority(EXTI10_15_IRQn, 4U);
        NVIC_EnableIRQ(EXTI10_15_IRQn);
    }

    g_abz_unwrap[axis_idx].last_hw   = 0U;
    g_abz_unwrap[axis_idx].last_cpr  = 0U;
    g_abz_unwrap[axis_idx].total_cnt = 0;
    g_abz_unwrap[axis_idx].mod_cnt   = 0;
    g_abz_diag[axis_idx].initialized = 1U;
}

void EXTI5_9_IRQHandler(void)
{
    if (exti_interrupt_flag_get(EXTI_9) != RESET) {
        exti_interrupt_flag_clear(EXTI_9);
        g_abz_diag[0].z_latched_cnt = TIMER_CNT(TIMER1);
        ++g_abz_diag[0].z_pulses;
    }
}

void EXTI10_15_IRQHandler(void)
{
    if (exti_interrupt_flag_get(EXTI_14) != RESET) {
        exti_interrupt_flag_clear(EXTI_14);
        g_abz_diag[1].z_latched_cnt = TIMER_CNT(TIMER4);
        ++g_abz_diag[1].z_pulses;
    }
}

int32_t enc_abz_read_count(unsigned axis_idx)
{
    if ((axis_idx >= 2U) || !g_abz_diag[axis_idx].initialized) { return 0; }
    const uint32_t cnt = (axis_idx == 0U) ? TIMER_CNT(TIMER1) : TIMER_CNT(TIMER4);
    g_abz_diag[axis_idx].raw_cnt = cnt;
    return (int32_t)cnt;
}

bool enc_abz_read_rad(unsigned axis_idx, uint32_t cpr, float *mech_rad_out, uint16_t *raw_12b_out)
{
    if ((axis_idx >= 2U) || (mech_rad_out == NULL) || (cpr < 64U)) { return false; }
    enc_abz_ensure_init(axis_idx);
    const int32_t mod = abz_sample_mod_atomic(axis_idx, cpr);
    float rad = (float)mod * (FOC_TWO_PI / (float)cpr);
    if (rad >= FOC_TWO_PI) { rad = 0.0f; }
    *mech_rad_out = rad;
    if (raw_12b_out != NULL) {
        const uint32_t scaled = (uint32_t)(((uint64_t)(uint32_t)mod * 4096ULL) / (uint64_t)cpr);
        *raw_12b_out = (uint16_t)(scaled & 0x0FFFU);
    }
    return true;
}

bool enc_abz_read_rad_isr(unsigned axis_idx, uint32_t cpr, float *mech_rad_out)
{
    if ((axis_idx >= 2U) || !g_abz_diag[axis_idx].initialized ||
        (mech_rad_out == NULL) || (cpr < 64U)) {
        return false;
    }
    const int32_t mod = abz_sample_mod_atomic(axis_idx, cpr);
    float rad = (float)mod * (FOC_TWO_PI / (float)cpr);
    if (rad >= FOC_TWO_PI) { rad = 0.0f; }
    *mech_rad_out = rad;
    return true;
}

bool enc_abz_read_12b(unsigned axis_idx, uint32_t cpr, uint16_t *raw_12b_out)
{
    float mech_rad = 0.0f;
    if (raw_12b_out == NULL) { return false; }
    return enc_abz_read_rad(axis_idx, cpr, &mech_rad, raw_12b_out);
}

#else /* CMFOC_HW_REV_30: no hardware ABZ pins */

void enc_abz_ensure_init(unsigned axis_idx)
{
    (void)axis_idx;
}

int32_t enc_abz_read_count(unsigned axis_idx)
{
    (void)axis_idx;
    return 0;
}

bool enc_abz_read_rad(unsigned axis_idx, uint32_t cpr, float *mech_rad_out, uint16_t *raw_12b_out)
{
    (void)axis_idx;
    (void)cpr;
    if (mech_rad_out != NULL) { *mech_rad_out = 0.0f; }
    if (raw_12b_out != NULL)  { *raw_12b_out  = 0U; }
    return false;
}

bool enc_abz_read_rad_isr(unsigned axis_idx, uint32_t cpr, float *mech_rad_out)
{
    (void)axis_idx;
    (void)cpr;
    if (mech_rad_out != NULL) { *mech_rad_out = 0.0f; }
    return false;
}

bool enc_abz_read_12b(unsigned axis_idx, uint32_t cpr, uint16_t *raw_12b_out)
{
    (void)axis_idx;
    (void)cpr;
    if (raw_12b_out != NULL) { *raw_12b_out = 0U; }
    return false;
}

#endif
