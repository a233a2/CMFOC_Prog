#include "bsp_board.h"

#include <stddef.h>

static volatile uint32_t g_systick_ms = 0U;

/* Live SRAM-cached safety envelope (cold-boots to Standard bench-safe mode) */
uint8_t  g_bsp_hp_mode            = 0U;
float    g_bsp_max_duty_spread    = BSP_STD_MAX_DUTY_SPREAD;
uint32_t g_bsp_bus_ready_max_mv   = BSP_STD_BUS_READY_MAX_MV;
uint32_t g_bsp_bus_run_max_mv     = BSP_STD_BUS_RUN_MAX_MV;
int32_t  g_bsp_temp_derate_c10    = BSP_STD_TEMP_DERATE_C10;
int32_t  g_bsp_temp_trip_c10      = BSP_STD_TEMP_TRIP_C10;
float    g_bsp_hard_iq_lim_a      = BSP_STD_HARD_IQ_LIM_A;
float    g_bsp_hard_vlim_v        = BSP_STD_HARD_VLIM_V;
uint32_t g_bsp_hard_ocp_ma        = BSP_STD_HARD_OCP_MA;
float    g_bsp_hard_cal_a         = BSP_STD_HARD_CAL_A;
float    g_bsp_hard_power_axis_w  = BSP_STD_POWER_AXIS_W;
float    g_bsp_hard_power_total_w = BSP_STD_POWER_TOTAL_W;
float    g_bsp_thermal_scale[2]   = { 1.0f, 1.0f };

void bsp_board_sync_duty_spread(uint32_t pwm_hz)
{
    if (g_bsp_hp_mode == 0U) {
        g_bsp_max_duty_spread = BSP_STD_MAX_DUTY_SPREAD;
        return;
    }
    if (pwm_hz <= 16000U) {
        g_bsp_max_duty_spread = BSP_HP_MAX_DUTY_LO_HZ;
    } else if (pwm_hz <= 20000U) {
        g_bsp_max_duty_spread = BSP_HP_MAX_DUTY_MID_HZ;
    } else {
        g_bsp_max_duty_spread = BSP_HP_MAX_DUTY_HI_HZ;
    }
}

void bsp_board_set_hp_mode(bool enable)
{
    __disable_irq();
    if (enable) {
        g_bsp_hp_mode            = 1U;
        g_bsp_bus_ready_max_mv   = BSP_HP_BUS_READY_MAX_MV;
        g_bsp_bus_run_max_mv     = BSP_HP_BUS_RUN_MAX_MV;
        g_bsp_temp_derate_c10    = BSP_HP_TEMP_DERATE_C10;
        g_bsp_temp_trip_c10      = BSP_HP_TEMP_TRIP_C10;
        g_bsp_hard_iq_lim_a      = BSP_HP_HARD_IQ_LIM_A;
        g_bsp_hard_vlim_v        = BSP_HP_HARD_VLIM_V;
        g_bsp_hard_ocp_ma        = BSP_HP_HARD_OCP_MA;
        g_bsp_hard_cal_a         = BSP_HP_HARD_CAL_A;
        g_bsp_hard_power_axis_w  = BSP_HP_POWER_AXIS_W;
        g_bsp_hard_power_total_w = BSP_HP_POWER_TOTAL_W;
    } else {
        g_bsp_hp_mode            = 0U;
        g_bsp_bus_ready_max_mv   = BSP_STD_BUS_READY_MAX_MV;
        g_bsp_bus_run_max_mv     = BSP_STD_BUS_RUN_MAX_MV;
        g_bsp_temp_derate_c10    = BSP_STD_TEMP_DERATE_C10;
        g_bsp_temp_trip_c10      = BSP_STD_TEMP_TRIP_C10;
        g_bsp_hard_iq_lim_a      = BSP_STD_HARD_IQ_LIM_A;
        g_bsp_hard_vlim_v        = BSP_STD_HARD_VLIM_V;
        g_bsp_hard_ocp_ma        = BSP_STD_HARD_OCP_MA;
        g_bsp_hard_cal_a         = BSP_STD_HARD_CAL_A;
        g_bsp_hard_power_axis_w  = BSP_STD_POWER_AXIS_W;
        g_bsp_hard_power_total_w = BSP_STD_POWER_TOTAL_W;
        g_bsp_thermal_scale[0]   = 1.0f;
        g_bsp_thermal_scale[1]   = 1.0f;
    }
    bsp_board_sync_duty_spread(g_bsp_pwm_hz);
    __enable_irq();
}

void SysTick_Handler(void)
{
    ++g_systick_ms;
}

void bsp_motor_gpios_safe_off(void)
{
    GPIO_BC(GPIOA) = BSP_MOTOR_A_PINS;
    GPIO_BC(GPIOB) = BSP_MOTOR_B_PINS;
    GPIO_BC(GPIOC) = BSP_MOTOR_C_PINS;
}

static void init_motor_gpio_safe_low(uint32_t port, uint32_t pins)
{
    /* Clear output latches BEFORE switching pins to output mode */
    gpio_bit_reset(port, pins);
    gpio_output_options_set(port, GPIO_OTYPE_PP, GPIO_OSPEED_2MHZ, pins);
    gpio_mode_set(port, GPIO_MODE_OUTPUT, GPIO_PUPD_PULLDOWN, pins);
}

void bsp_board_early_init(void)
{
    rcu_periph_clock_enable(RCU_GPIOA);
    rcu_periph_clock_enable(RCU_GPIOB);
    rcu_periph_clock_enable(RCU_GPIOC);
    rcu_periph_clock_enable(RCU_GPIOD);
    __DSB();

    /* Immediately force all 12 gate-driver inputs LOW */
    bsp_motor_gpios_safe_off();
    init_motor_gpio_safe_low(GPIOA, BSP_MOTOR_A_PINS);
    init_motor_gpio_safe_low(GPIOB, BSP_MOTOR_B_PINS);
    init_motor_gpio_safe_low(GPIOC, BSP_MOTOR_C_PINS);

    /* LED2 on PC13 (open-drain, active LOW -> start OFF) */
    gpio_bit_set(BSP_LED_PORT, BSP_LED_PIN);
    gpio_output_options_set(BSP_LED_PORT, GPIO_OTYPE_OD, GPIO_OSPEED_2MHZ, BSP_LED_PIN);
    gpio_mode_set(BSP_LED_PORT, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, BSP_LED_PIN);

    /* Hardware fault readback on PD2 */
    gpio_mode_set(BSP_FAULT_PORT, GPIO_MODE_INPUT, GPIO_PUPD_NONE, BSP_FAULT_PIN);
}

bool bsp_board_clock_and_timers_init(uint32_t *reset_flags_out)
{
    const uint32_t rf = RCU_RSTSCK;
    if (reset_flags_out != NULL) {
        *reset_flags_out = rf;
    }
    RCU_RSTSCK |= RCU_RSTSCK_RSTFC;

    SystemCoreClockUpdate();
    if ((SystemCoreClock != BSP_CORE_HZ) ||
        (rcu_clock_freq_get(CK_APB2) != BSP_APB2_HZ) ||
        (rcu_clock_freq_get(CK_APB1) != BSP_APB1_HZ) ||
        (SysTick_Config(BSP_CORE_HZ / 1000U) != 0U)) {
        return false;
    }
    /* Same preemption priority (1) as ADC_IRQn so ADC_IRQn can never preempt
     * SysTick_Handler between hardware PENDSTSET clear and ++g_systick_ms, while
     * staying strictly below TIMER7_Channel_IRQn (0) for zero M2 trigger jitter. */
    NVIC_SetPriority(SysTick_IRQn, 1U);

    /* NOTE: Do NOT rely on CoreDebug/DWT->CYCCNT on GD32F527 (Cortex-M33):
     * DWT sits in the debug power domain and stays frozen at 0 on cold boot
     * when no SWD/DAPLink probe is attached. Use pure APB TIMER1 (3.0) or
     * core SysTick (3.1) instead. */

    /* TIMERx clock = APBx * 2 -> TIMER0/7 = BSP_CORE_HZ, TIMER1/4 = BSP_CORE_HZ / 2 */
    rcu_timer_clock_prescaler_config(RCU_TIMER_PSC_MUL2);

#if !defined(CMFOC_HW_REV_31)
    /* CMFOC 3.0: TIMER1 is a 32-bit free-running (BSP_CORE_HZ / 2) hardware timer for
     * 2 kHz loop, ISR interval check, I2C microsecond delays, and sub-microsecond profiling. */
    rcu_periph_clock_enable(RCU_TIMER1);
    timer_deinit(TIMER1);
    timer_parameter_struct tb = {
        .prescaler         = 0U,
        .alignedmode       = TIMER_COUNTER_EDGE,
        .counterdirection  = TIMER_COUNTER_UP,
        .period            = UINT32_MAX,
        .clockdivision     = TIMER_CKDIV_DIV1,
        .repetitioncounter = 0U
    };
    timer_init(TIMER1, &tb);
    timer_enable(TIMER1);
#endif

    return true;
}

bool bsp_board_watchdog_init(void)
{
    /* Freeze FWDGT and PWM/timebase timers during SWD debug halt so OpenOCD probe never trips FWDGT/TIMING */
    dbg_periph_enable(DBG_FWDGT_HOLD);
    dbg_periph_enable(DBG_TIMER0_HOLD);
#if !defined(CMFOC_HW_REV_31)
    dbg_periph_enable(DBG_TIMER1_HOLD);
#endif
    dbg_periph_enable(DBG_TIMER7_HOLD);

    /* ~80 ms timeout on IRC32K / 4 (8 kHz -> 640 ticks = 80 ms):
     * Fast hardware failsafe while giving 4x margin over GD32F527 4 KB page erase (~15-20 ms). */
    if (fwdgt_config(639U, FWDGT_PSC_DIV4) != SUCCESS) {
        return false;
    }
    fwdgt_counter_reload();
    fwdgt_enable();
    return true;
}

void bsp_board_watchdog_feed(void)
{
    fwdgt_counter_reload();
}

bool bsp_fault_pin_is_ok(void)
{
    return (GPIO_ISTAT(BSP_FAULT_PORT) & BSP_FAULT_PIN) != 0U;
}

void bsp_led_on(void)
{
    gpio_bit_reset(BSP_LED_PORT, BSP_LED_PIN);
}

void bsp_led_off(void)
{
    gpio_bit_set(BSP_LED_PORT, BSP_LED_PIN);
}

void bsp_led_set(bool on)
{
    if (on) { bsp_led_on(); } else { bsp_led_off(); }
}

const char *bsp_board_clock_source_name(void)
{
    return ((RCU_PLL & RCU_PLL_PLLSEL) == RCU_PLLSRC_HXTAL) ? "HXTAL" : "IRC16M";
}

uint32_t bsp_millis(void)
{
    return g_systick_ms;
}

void bsp_delay_ms(uint32_t ms)
{
    const uint32_t t0 = g_systick_ms;
    while ((uint32_t)(g_systick_ms - t0) < ms) {
        __WFI();
    }
}

#if defined(CMFOC_HW_REV_31)
static uint32_t bsp_systick_cycles(void)
{
    const uint32_t ticks_per_ms = BSP_CORE_HZ / 1000U;
    uint32_t ms1, val;
    for (;;) {
        ms1 = g_systick_ms;
        const uint32_t pend1 = SCB->ICSR & SCB_ICSR_PENDSTSET_Msk;
        val = SysTick->VAL;
        const uint32_t pend2 = SCB->ICSR & SCB_ICSR_PENDSTSET_Msk;
        const uint32_t ms2   = g_systick_ms;
        if (ms1 != ms2) {
            continue;
        }
        if ((pend2 != 0U) && (val > (ticks_per_ms / 2U))) {
            ++ms1;
            break;
        }
        if (pend1 == pend2) {
            break;
        }
    }
    return (uint32_t)((uint64_t)ms1 * (uint64_t)ticks_per_ms + ((ticks_per_ms - 1U) - val));
}
#endif

uint32_t bsp_dwt_cycles(void)
{
#if defined(CMFOC_HW_REV_31)
    return bsp_systick_cycles();
#else
    /* TIMER1 runs at BSP_CORE_HZ / 2; shifting left by 1 yields an exact
     * BSP_CORE_HZ-equivalent 32-bit wrapping cycle counter with zero SWD/DWT dependency. */
    return (uint32_t)(TIMER_CNT(TIMER1) << 1U);
#endif
}

uint32_t bsp_timer1_ticks(void)
{
#if defined(CMFOC_HW_REV_31)
    return bsp_systick_cycles();
#else
    return TIMER_CNT(TIMER1);
#endif
}

uint32_t bsp_cycles_to_us(uint32_t cycles)
{
    return cycles / (BSP_CORE_HZ / 1000000U);
}
