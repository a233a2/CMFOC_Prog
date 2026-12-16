#include "bsp_pwm_adc.h"

#include <math.h>
#include <stddef.h>

#include "bsp_board.h"

/* Live runtime PWM & deadtime parameters (single-cycle SRAM reads in FOC ISR) */
uint32_t g_bsp_pwm_req_hz       = BSP_PWM_DEFAULT_HZ;
uint32_t g_bsp_pwm_hz           = BSP_PWM_DEFAULT_HZ;
float    g_bsp_pwm_dt_s         = 1.0f / (float)BSP_PWM_DEFAULT_HZ;
uint32_t g_bsp_pwm_top          = BSP_CORE_HZ / (2U * BSP_PWM_DEFAULT_HZ);
uint16_t g_bsp_deadtime_req_ns  = BSP_DEADTIME_DEFAULT_NS;
uint16_t g_bsp_deadtime_act_ns  = BSP_DEADTIME_DEFAULT_NS;
uint8_t  g_bsp_deadtime_dtg     = 100U;
uint32_t g_bsp_isr_interval_nom = BSP_TIMEBASE_HZ / BSP_PWM_DEFAULT_HZ;
uint32_t g_bsp_isr_interval_tol = BSP_TIMEBASE_HZ / 240000U;

/* Clock-scaled PWM trigger leads (independent of BSP_CORE_HZ & adjustable PWM frequency) */
#define PWM_M1_TRIG_LEAD_TICKS   (BSP_CORE_HZ / 1000000U)           /* 1.00 us lead before peak */
#define PWM_M2_TRIG_LEAD_LO      (25U * (BSP_CORE_HZ / 10000000U))  /* 2.50 us lead (<=25 kHz, 33.3 MHz ADC) */
#define PWM_M2_TRIG_LEAD_HI      (22U * (BSP_CORE_HZ / 10000000U))  /* 2.20 us lead (>25 kHz, 40.0 MHz ADC) */
#define PWM_INTERLEAVE_LEAD      (BSP_CORE_HZ / 6000000U)           /* ~0.17 us before peak */
#define PWM_NVM_VALLEY_THRESH    (g_bsp_pwm_top / 5U)               /* lower 20% of half-period */

static uint32_t g_adc_clk_khz = 33333U;

void bsp_pwm_encode_deadtime(uint16_t req_ns, uint8_t *dtg_out, uint16_t *actual_ns_out)
{
    /* GD32F527 TIMER_CCHP.DTCFG[7:0] 4-segment encoding (t_DTS = 1 / BSP_CORE_HZ):
     *   0xxxxxxx (0..127)  : DT = k * t_DTS              (0..635 ns @ 200 MHz, 5 ns step)
     *   10xxxxxx (128..191): DT = (64 + k) * 2 * t_DTS   (640..1270 ns @ 200 MHz, 10 ns step)
     *   110xxxxx (192..223): DT = (32 + k) * 8 * t_DTS   (1280..2520 ns @ 200 MHz, 40 ns step)
     *   111xxxxx (224..255): DT = (32 + k) * 16 * t_DTS  (2560..5040 ns @ 200 MHz, 80 ns step)
     * Round UP to guarantee realized deadtime >= requested deadtime (shoot-through safe). */
    const uint32_t mhz   = BSP_CORE_HZ / 1000000U;
    const uint32_t ticks = ((uint32_t)req_ns * mhz + 999U) / 1000U; /* ceil(req_ns / t_DTS) */
    uint8_t  dtg = 0U;
    uint32_t act_ticks = 0U;

    if (ticks <= 127U) {
        dtg       = (uint8_t)ticks;
        act_ticks = ticks;
    } else if (ticks <= 254U) {
        uint32_t half = (ticks + 1U) / 2U; /* 64..127 */
        if (half < 64U)  { half = 64U; }
        if (half > 127U) { half = 127U; }
        dtg       = (uint8_t)(0x80U | (half - 64U));
        act_ticks = half * 2U;
    } else if (ticks <= 504U) {
        uint32_t oct = (ticks + 7U) / 8U; /* 32..63 */
        if (oct < 32U) { oct = 32U; }
        if (oct > 63U) { oct = 63U; }
        dtg       = (uint8_t)(0xC0U | (oct - 32U));
        act_ticks = oct * 8U;
    } else {
        uint32_t hex = (ticks + 15U) / 16U; /* 32..63 */
        if (hex < 32U) { hex = 32U; }
        if (hex > 63U) { hex = 63U; }
        dtg       = (uint8_t)(0xE0U | (hex - 32U));
        act_ticks = hex * 16U;
    }

    const uint32_t act_ns = (act_ticks * 1000U + (mhz / 2U)) / mhz;
    if (dtg_out != NULL)       { *dtg_out = dtg; }
    if (actual_ns_out != NULL) { *actual_ns_out = (uint16_t)act_ns; }
}

static void apply_cached_pwm_params(uint32_t pwm_hz, uint16_t deadtime_ns)
{
    if ((pwm_hz < BSP_PWM_MIN_HZ) || (pwm_hz > BSP_PWM_MAX_HZ)) {
        pwm_hz = BSP_PWM_DEFAULT_HZ;
    }
    if ((deadtime_ns < BSP_DEADTIME_MIN_NS) || (deadtime_ns > BSP_DEADTIME_MAX_NS)) {
        deadtime_ns = BSP_DEADTIME_DEFAULT_NS;
    }
    uint32_t top = (BSP_CORE_HZ + pwm_hz) / (2U * pwm_hz);
    if (top < 1000U) { top = 1000U; }

    uint8_t  dtg    = 100U;
    uint16_t act_ns = deadtime_ns;
    bsp_pwm_encode_deadtime(deadtime_ns, &dtg, &act_ns);

    g_bsp_pwm_req_hz       = pwm_hz;
    g_bsp_pwm_hz           = BSP_CORE_HZ / (2U * top); /* Exact realized carrier Hz */
    g_bsp_pwm_dt_s         = 1.0f / (float)g_bsp_pwm_hz;
    g_bsp_pwm_top          = top;
    g_bsp_deadtime_req_ns  = deadtime_ns;
    g_bsp_deadtime_act_ns  = act_ns;
    g_bsp_deadtime_dtg     = dtg;
    g_bsp_isr_interval_nom = BSP_TIMEBASE_HZ / g_bsp_pwm_hz;
    g_bsp_isr_interval_tol = BSP_TIMEBASE_HZ / 240000U; /* +/-4.17 us */
    bsp_board_sync_duty_spread(g_bsp_pwm_hz);
}

uint32_t bsp_pwm_adc_clock_khz(void)
{
    return g_adc_clk_khz;
}

static const uint32_t g_axis_timer[2] = { TIMER0, TIMER7 };
static const uint32_t g_axis_adc[2]   = { ADC1,   ADC0   };

static bsp_adc_axis_cb_t g_adc_cb = NULL;
static uint32_t g_last_t1[2] = { 0U, 0U };
static bool     g_has_t1[2]  = { false, false };

static volatile float   g_temp_raw_filt[2] = { 2048.0f, 2048.0f };
static volatile int32_t g_temp_c10[2]      = { 250, 250 };

static void init_bridge_pins(uint32_t timer)
{
    if (timer == TIMER0) {
        const uint32_t hi = GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10;
        const uint32_t lo = GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15;
        gpio_af_set(GPIOB, GPIO_AF_1, GPIO_PIN_12 | lo);
        gpio_mode_set(GPIOB, GPIO_MODE_AF, GPIO_PUPD_PULLUP, GPIO_PIN_12);
        gpio_mode_set(GPIOB, GPIO_MODE_AF, GPIO_PUPD_PULLDOWN, lo);
        gpio_af_set(GPIOA, GPIO_AF_1, hi);
        gpio_mode_set(GPIOA, GPIO_MODE_AF, GPIO_PUPD_PULLDOWN, hi);
    } else {
        const uint32_t hi   = GPIO_PIN_6 | GPIO_PIN_7 | GPIO_PIN_8;
        const uint32_t lo_b = GPIO_PIN_0 | GPIO_PIN_1;
        gpio_af_set(GPIOA, GPIO_AF_3, GPIO_PIN_6 | GPIO_PIN_7);
        gpio_mode_set(GPIOA, GPIO_MODE_AF, GPIO_PUPD_PULLUP, GPIO_PIN_6);
        gpio_mode_set(GPIOA, GPIO_MODE_AF, GPIO_PUPD_PULLDOWN, GPIO_PIN_7);
        gpio_af_set(GPIOB, GPIO_AF_3, lo_b);
        gpio_mode_set(GPIOB, GPIO_MODE_AF, GPIO_PUPD_PULLDOWN, lo_b);
        gpio_af_set(GPIOC, GPIO_AF_3, hi);
        gpio_mode_set(GPIOC, GPIO_MODE_AF, GPIO_PUPD_PULLDOWN, hi);
    }
}

static void init_bridge_timer(unsigned axis_idx)
{
    const uint32_t timer = g_axis_timer[axis_idx];
    rcu_periph_clock_enable((timer == TIMER0) ? RCU_TIMER0 : RCU_TIMER7);
    timer_deinit(timer);

    timer_parameter_struct tb = {
        .prescaler         = 0U,
        .alignedmode       = (timer == TIMER0) ? TIMER_COUNTER_CENTER_BOTH : TIMER_COUNTER_CENTER_UP,
        .counterdirection  = TIMER_COUNTER_UP,
        .period            = BSP_PWM_TOP,
        .clockdivision     = TIMER_CKDIV_DIV1,
        .repetitioncounter = 0U
    };
    timer_init(timer, &tb);

    timer_oc_parameter_struct oc = {
        .outputstate  = TIMER_CCX_ENABLE,
        .outputnstate = TIMER_CCXN_ENABLE,
        .ocpolarity   = TIMER_OC_POLARITY_HIGH,
        .ocnpolarity  = TIMER_OCN_POLARITY_HIGH,
        .ocidlestate  = TIMER_OC_IDLE_STATE_LOW,
        .ocnidlestate = TIMER_OC_IDLE_STATE_LOW
    };
    for (uint16_t ch = TIMER_CH_0; ch <= TIMER_CH_2; ++ch) {
        timer_channel_output_config(timer, ch, &oc);
        timer_channel_output_mode_config(timer, ch, TIMER_OC_MODE_PWM0);
        timer_channel_output_pulse_value_config(timer, ch, 0U);
        timer_channel_output_shadow_config(timer, ch, TIMER_OC_SHADOW_ENABLE);
    }

    timer_channel_output_mode_config(timer, TIMER_CH_3, TIMER_OC_MODE_PWM0);
    if (timer == TIMER0) {
        /* 1.0 us lead before center peak -> hardware TRGO to ADC1 + ADC2 */
        timer_channel_output_pulse_value_config(timer, TIMER_CH_3, g_bsp_pwm_top - PWM_M1_TRIG_LEAD_TICKS);
        timer_master_output_trigger_source_select(timer, TIMER_TRI_OUT_SRC_O3CPRE);
    } else {
        /* 2.5 us (<=25 kHz) or 2.2 us (>25 kHz) lead on UP count -> priority-0 IRQ triggers ADC0 SWICST */
        const uint32_t m2_lead = (g_bsp_pwm_hz > 25000U) ? PWM_M2_TRIG_LEAD_HI : PWM_M2_TRIG_LEAD_LO;
        timer_channel_output_pulse_value_config(timer, TIMER_CH_3, g_bsp_pwm_top - m2_lead);
        timer_interrupt_flag_clear(timer, TIMER_INT_FLAG_CH3);
        timer_interrupt_enable(timer, TIMER_INT_CH3);
        NVIC_SetPriority(TIMER7_Channel_IRQn, 0U);
        NVIC_ClearPendingIRQ(TIMER7_Channel_IRQn);
        NVIC_EnableIRQ(TIMER7_Channel_IRQn);
    }

    timer_break_parameter_struct brk = {
        .runoffstate     = TIMER_ROS_STATE_ENABLE,
        .ideloffstate    = TIMER_IOS_STATE_ENABLE,
        .deadtime        = BSP_DEADTIME_TICKS,
        .breakpolarity   = TIMER_BREAK_POLARITY_LOW,
        .outputautostate = TIMER_OUTAUTO_DISABLE, /* Latched hardware BKIN (OAEN=0) */
        .protectmode     = TIMER_CCHP_PROT_OFF,
        .breakstate      = TIMER_BREAK_ENABLE
    };
    timer_break_config(timer, &brk);
    bsp_bridge_disable(axis_idx);
    init_bridge_pins(timer);
}

static void init_adcs(void)
{
    rcu_periph_clock_enable(RCU_ADC0);
    rcu_periph_clock_enable(RCU_ADC1);
    rcu_periph_clock_enable(RCU_ADC2);

    gpio_mode_set(GPIOA, GPIO_MODE_ANALOG, GPIO_PUPD_NONE,
                  BSP_ADC_VBUS_PIN | BSP_ADC_T1_PIN | BSP_ADC_T2_PIN);
    gpio_mode_set(GPIOC, GPIO_MODE_ANALOG, GPIO_PUPD_NONE,
                  GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3);

    adc_deinit();
#if (BSP_CORE_HZ >= 180000000U)
    if (g_bsp_pwm_hz > 25000U) {
        /* 26..30 kHz PWM: 200 MHz / 5 = 40.0 MHz ADC (fits +/-2.08 us quiet window at 30 kHz) */
        adc_clock_config(ADC_ADCCK_HCLK_DIV5);
        g_adc_clk_khz = (BSP_CORE_HZ / 5U) / 1000U;
    } else {
        /* 10..25 kHz PWM: 200 MHz / 6 = 33.33 MHz ADC (extra source-impedance margin) */
        adc_clock_config(ADC_ADCCK_HCLK_DIV6);
        g_adc_clk_khz = (BSP_CORE_HZ / 6U) / 1000U;
    }
#else
    adc_clock_config(ADC_ADCCK_PCLK2_DIV2); /* 30 MHz ADC clock */
    g_adc_clk_khz = (BSP_APB2_HZ / 2U) / 1000U;
#endif

    /* ADC1 (M1 primary): Rank0=M1_IA(CH10,28), Rank1=VBUS(56) -> 109 cyc (3.27 us @ 33.3 MHz).
     * Starts at -1.00 us -> finishes at +2.27 us, strictly inside the +/-3.125 us
     * zero-switching quiet window even at max 75% duty spread! */
    adc_special_function_config(ADC1, ADC_SCAN_MODE, ENABLE);
    adc_data_alignment_config(ADC1, ADC_DATAALIGN_RIGHT);
    adc_channel_length_config(ADC1, ADC_INSERTED_CHANNEL, 2U);
    adc_inserted_channel_config(ADC1, 0U, ADC_CHANNEL_10,  ADC_SAMPLETIME_28);
    adc_inserted_channel_config(ADC1, 1U, BSP_ADC_VBUS_CH, ADC_SAMPLETIME_56);
    adc_enable(ADC1);

    /* ADC2 (M1 secondary + NTC temps): Rank0=M1_IB(28), Rank1=T1(15), Rank2=T2(15)
     * -> 95.5 cyc = 3.18 us, strictly finishing BEFORE ADC1 (3.63 us) fires EOIC! */
    adc_special_function_config(ADC2, ADC_SCAN_MODE, ENABLE);
    adc_data_alignment_config(ADC2, ADC_DATAALIGN_RIGHT);
    adc_channel_length_config(ADC2, ADC_INSERTED_CHANNEL, 3U);
    adc_inserted_channel_config(ADC2, 0U, ADC_CHANNEL_11, ADC_SAMPLETIME_28);
    adc_inserted_channel_config(ADC2, 1U, BSP_ADC_T1_CH,  ADC_SAMPLETIME_15);
    adc_inserted_channel_config(ADC2, 2U, BSP_ADC_T2_CH,  ADC_SAMPLETIME_15);
    adc_enable(ADC2);

    /* ADC0 (M2 via TIMER7 CH3 SWICST): Rank0=M2_IA(28), Rank1=M2_IB(28), Rank2=VBUS(56)
     * -> 149.5 cyc = 4.98 us from -2.10 us -> finishes at +2.88 us (< +3.125 us). */
    adc_special_function_config(ADC0, ADC_SCAN_MODE, ENABLE);
    adc_data_alignment_config(ADC0, ADC_DATAALIGN_RIGHT);
    adc_channel_length_config(ADC0, ADC_INSERTED_CHANNEL, 3U);
    adc_inserted_channel_config(ADC0, 0U, ADC_CHANNEL_12,  ADC_SAMPLETIME_28);
    adc_inserted_channel_config(ADC0, 1U, ADC_CHANNEL_13,  ADC_SAMPLETIME_28);
    adc_inserted_channel_config(ADC0, 2U, BSP_ADC_VBUS_CH, ADC_SAMPLETIME_56);
    adc_enable(ADC0);

    bsp_delay_ms(2U);
    adc_calibration_enable(ADC0);
    adc_calibration_enable(ADC1);
    adc_calibration_enable(ADC2);

    adc_external_trigger_source_config(ADC1, ADC_INSERTED_CHANNEL, ADC_EXTTRIG_INSERTED_T0_TRGO);
    adc_external_trigger_config(ADC1, ADC_INSERTED_CHANNEL, EXTERNAL_TRIGGER_FALLING);
    adc_external_trigger_source_config(ADC2, ADC_INSERTED_CHANNEL, ADC_EXTTRIG_INSERTED_T0_TRGO);
    adc_external_trigger_config(ADC2, ADC_INSERTED_CHANNEL, EXTERNAL_TRIGGER_FALLING);
    adc_external_trigger_config(ADC0, ADC_INSERTED_CHANNEL, EXTERNAL_TRIGGER_DISABLE);

    adc_interrupt_flag_clear(ADC0, ADC_INT_FLAG_EOIC);
    adc_interrupt_flag_clear(ADC1, ADC_INT_FLAG_EOIC);
    adc_interrupt_flag_clear(ADC2, ADC_INT_FLAG_EOIC);
    adc_interrupt_enable(ADC0, ADC_INT_EOIC);
    adc_interrupt_enable(ADC1, ADC_INT_EOIC);

    NVIC_SetPriority(ADC_IRQn, 1U);
    NVIC_ClearPendingIRQ(ADC_IRQn);
    NVIC_EnableIRQ(ADC_IRQn);
}

void bsp_pwm_adc_init(bsp_adc_axis_cb_t cb, uint32_t pwm_hz, uint16_t deadtime_ns)
{
    g_adc_cb = cb;
    g_has_t1[0] = false;
    g_has_t1[1] = false;
    apply_cached_pwm_params(pwm_hz, deadtime_ns);
    init_bridge_timer(0U);
    init_bridge_timer(1U);
    init_adcs();
}

bool bsp_pwm_reconfigure(uint32_t pwm_hz, uint16_t deadtime_ns)
{
    if ((pwm_hz < BSP_PWM_MIN_HZ) || (pwm_hz > BSP_PWM_MAX_HZ) ||
        (deadtime_ns < BSP_DEADTIME_MIN_NS) || (deadtime_ns > BSP_DEADTIME_MAX_NS)) {
        return false;
    }
    /* Bridges MUST be disabled before calling; force safe-off and silence IRQs */
    bsp_pwm_adc_suspend_for_nvm();
    TIMER_CTL0(TIMER0) &= ~TIMER_CTL0_CEN;
    TIMER_CTL0(TIMER7) &= ~TIMER_CTL0_CEN;
    timer_interrupt_flag_clear(TIMER7, TIMER_INT_FLAG_CH3);
    adc_interrupt_flag_clear(ADC0, ADC_INT_FLAG_EOIC);
    adc_interrupt_flag_clear(ADC1, ADC_INT_FLAG_EOIC);
    adc_interrupt_flag_clear(ADC2, ADC_INT_FLAG_EOIC);
    NVIC_ClearPendingIRQ(TIMER7_Channel_IRQn);
    NVIC_ClearPendingIRQ(ADC_IRQn);

    apply_cached_pwm_params(pwm_hz, deadtime_ns);
    g_has_t1[0] = false;
    g_has_t1[1] = false;

    init_bridge_timer(0U);
    init_bridge_timer(1U);
    init_adcs();
    bsp_pwm_start_interleaved();
    return true;
}

void bsp_pwm_start_interleaved(void)
{
    /* Start TIMER0 and TIMER7 180 deg (25 us) apart so M1/M2 ISRs never collide */
    __disable_irq();
    TIMER_CTL0(TIMER0) |= TIMER_CTL0_CEN;
    const uint32_t t0 = bsp_dwt_cycles();
    while (TIMER_CNT(TIMER0) < (BSP_PWM_TOP - PWM_INTERLEAVE_LEAD)) {
        if ((uint32_t)(bsp_dwt_cycles() - t0) > (BSP_CORE_HZ / 10000U)) {
            break;
        }
    }
    TIMER_CTL0(TIMER7) |= TIMER_CTL0_CEN;
    __enable_irq();
}

void bsp_pwm_adc_suspend_for_nvm(void)
{
    bsp_bridge_disable_all();
    NVIC_DisableIRQ(ADC_IRQn);
    NVIC_DisableIRQ(TIMER7_Channel_IRQn);
}

void bsp_pwm_adc_resume_after_nvm(void)
{
    /* Wait for TIMER0 near valley (away from peak ADC trigger) before clearing flags */
    const uint32_t t0 = bsp_dwt_cycles();
    while ((TIMER_CNT(TIMER0) > PWM_NVM_VALLEY_THRESH) &&
           ((uint32_t)(bsp_dwt_cycles() - t0) < (BSP_CORE_HZ / 5000U))) {
        __NOP();
    }
    /* Discard stale flags accumulated during Flash stall and reset interval epoch */
    timer_interrupt_flag_clear(TIMER7, TIMER_INT_FLAG_CH3);
    adc_interrupt_flag_clear(ADC0, ADC_INT_FLAG_EOIC);
    adc_interrupt_flag_clear(ADC1, ADC_INT_FLAG_EOIC);
    adc_interrupt_flag_clear(ADC2, ADC_INT_FLAG_EOIC);
    g_has_t1[0] = false;
    g_has_t1[1] = false;
    NVIC_ClearPendingIRQ(TIMER7_Channel_IRQn);
    NVIC_ClearPendingIRQ(ADC_IRQn);
    NVIC_EnableIRQ(TIMER7_Channel_IRQn);
    NVIC_EnableIRQ(ADC_IRQn);
}

void bsp_bridge_enable(unsigned axis_idx)
{
    if (axis_idx >= 2U) { return; }
    timer_primary_output_config(g_axis_timer[axis_idx], ENABLE);
}

void bsp_bridge_disable(unsigned axis_idx)
{
    if (axis_idx >= 2U) { return; }
    const uint32_t timer = g_axis_timer[axis_idx];
    const uint32_t en_bit = (timer == TIMER0) ? RCU_APB2EN_TIMER0EN : RCU_APB2EN_TIMER7EN;
    if ((RCU_APB2EN & en_bit) != 0U) {
        TIMER_CCHP(timer) &= ~TIMER_CCHP_POEN;
    }
}

void bsp_bridge_disable_all(void)
{
    bsp_bridge_disable(0U);
    bsp_bridge_disable(1U);
}

bool bsp_bridge_is_poen_active(unsigned axis_idx)
{
    if (axis_idx >= 2U) { return false; }
    return (TIMER_CCHP(g_axis_timer[axis_idx]) & TIMER_CCHP_POEN) != 0U;
}

bool bsp_bridge_brk_flag_get(unsigned axis_idx)
{
    if (axis_idx >= 2U) { return true; }
    return timer_flag_get(g_axis_timer[axis_idx], TIMER_FLAG_BRK) != RESET;
}

void bsp_bridge_brk_flag_clear(unsigned axis_idx)
{
    if (axis_idx >= 2U) { return; }
    timer_flag_clear(g_axis_timer[axis_idx], TIMER_FLAG_BRK);
}

void bsp_bridge_set_zero_duties(unsigned axis_idx)
{
    if (axis_idx >= 2U) { return; }
    const uint32_t timer = g_axis_timer[axis_idx];
    TIMER_CH0CV(timer) = 0U;
    TIMER_CH1CV(timer) = 0U;
    TIMER_CH2CV(timer) = 0U;
}

void bsp_bridge_set_duties(unsigned axis_idx, float du, float dv, float dw)
{
    if (axis_idx >= 2U) { return; }
    const uint32_t timer = g_axis_timer[axis_idx];
    TIMER_CH0CV(timer) = (uint32_t)(du * (float)BSP_PWM_TOP + 0.5f);
    TIMER_CH1CV(timer) = (uint32_t)(dv * (float)BSP_PWM_TOP + 0.5f);
    TIMER_CH2CV(timer) = (uint32_t)(dw * (float)BSP_PWM_TOP + 0.5f);
}

bool bsp_bridge_check_write_window(unsigned axis_idx, uint32_t *cnt_out, uint32_t *dir_down_out)
{
    if (axis_idx >= 2U) { return false; }
    const uint32_t timer = g_axis_timer[axis_idx];
    const uint32_t dir_down = (TIMER_CTL0(timer) & TIMER_CTL0_DIR) != 0U;
    const uint32_t cnt = TIMER_CNT(timer);
    if (cnt_out != NULL)      { *cnt_out = cnt; }
    if (dir_down_out != NULL) { *dir_down_out = dir_down; }
    return (dir_down != 0U) && (cnt >= BSP_MIN_WRITE_TICKS);
}

static int32_t ntc_adc_to_c10(uint32_t raw)
{
    if ((raw < 30U) || (raw > 4065U)) { return -999; }
    const float r_ntc = BSP_NTC_PULLUP_OHM * ((float)raw / (4095.0f - (float)raw));
    const float inv_t = (1.0f / 298.15f) + (logf(r_ntc / BSP_NTC_R25_OHM) / BSP_NTC_BETA_K);
    const float tc = (1.0f / inv_t) - 273.15f;
    return (int32_t)(tc * 10.0f + ((tc >= 0.0f) ? 0.5f : -0.5f));
}

void bsp_temp_update_10hz(void)
{
    for (unsigned i = 0U; i < 2U; ++i) {
        g_temp_c10[i] = ntc_adc_to_c10((uint32_t)(g_temp_raw_filt[i] + 0.5f));
    }
}

int32_t bsp_temp_get_c10(unsigned axis_idx)
{
    return (axis_idx < 2U) ? g_temp_c10[axis_idx] : -999;
}

void TIMER7_Channel_IRQHandler(void)
{
    TIMER_INTF(TIMER7) = ~((uint32_t)TIMER_FLAG_CH3);
    ADC_CTL1(ADC0) |= ADC_CTL1_SWICST;
}

static void service_adc_axis(unsigned axis_idx)
{
    const uint32_t adc = g_axis_adc[axis_idx];
    if ((ADC_STAT(adc) & ADC_FLAG_EOIC) == 0U) { return; }

    const uint32_t t1 = bsp_timer1_ticks();
    const uint32_t timer = g_axis_timer[axis_idx];
    bsp_adc_sample_t s;
    s.timer_dir_down = ((TIMER_CTL0(timer) & TIMER_CTL0_DIR) != 0U) ? 1U : 0U;
    s.timer_cnt      = TIMER_CNT(timer);
    s.interval_ticks = g_has_t1[axis_idx] ? (t1 - g_last_t1[axis_idx]) : BSP_ISR_INTERVAL_NOM;
    g_last_t1[axis_idx] = t1;
    g_has_t1[axis_idx]  = true;

    if (axis_idx == 0U) {
        s.raw_u    = ADC_IDATA0(ADC1);
        s.vbus_raw = ADC_IDATA1(ADC1);
        adc_interrupt_flag_clear(ADC1, ADC_INT_FLAG_EOIC);
        if ((ADC_STAT(ADC2) & ADC_FLAG_EOIC) == 0U) {
            s.raw_v       = 0U;
            s.adc_pair_ok = 0U;
        } else {
            s.raw_v       = ADC_IDATA0(ADC2);
            s.adc_pair_ok = 1U;
            const uint32_t t1_raw = ADC_IDATA1(ADC2);
            const uint32_t t2_raw = ADC_IDATA2(ADC2);
            adc_interrupt_flag_clear(ADC2, ADC_INT_FLAG_EOIC);
            g_temp_raw_filt[0] += 0.002f * ((float)t1_raw - g_temp_raw_filt[0]);
            g_temp_raw_filt[1] += 0.002f * ((float)t2_raw - g_temp_raw_filt[1]);
        }
    } else {
        s.raw_u       = ADC_IDATA0(ADC0);
        s.raw_v       = ADC_IDATA1(ADC0);
        s.vbus_raw    = ADC_IDATA2(ADC0);
        s.adc_pair_ok = 1U;
        adc_interrupt_flag_clear(ADC0, ADC_INT_FLAG_EOIC);
    }

    if (g_adc_cb != NULL) {
        g_adc_cb(axis_idx, &s);
    }
}

void ADC_IRQHandler(void)
{
    service_adc_axis(0U);
    service_adc_axis(1U);
}
