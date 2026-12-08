#include "bsp_board.h"

#include <stddef.h>

static volatile uint32_t g_systick_ms = 0U;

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
    NVIC_SetPriority(SysTick_IRQn, 15U);

    /* Enable DWT cycle counter for sub-microsecond profiling & I2C delays */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    /* TIMERx clock = APBx * 2 -> TIMER0/7 = 120 MHz, TIMER1/4 = 60 MHz */
    rcu_timer_clock_prescaler_config(RCU_TIMER_PSC_MUL2);

#if !defined(CMFOC_HW_REV_31)
    /* CMFOC 3.0: TIMER1 is a 32-bit free-running 60 MHz timebase for 2 kHz loop & ISR interval check.
     * On CMFOC 3.1, TIMER1 is reserved for M1 32-bit ABZ encoder and DWT->CYCCNT provides the timebase. */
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

uint32_t bsp_dwt_cycles(void)
{
    return DWT->CYCCNT;
}

uint32_t bsp_timer1_ticks(void)
{
#if defined(CMFOC_HW_REV_31)
    return DWT->CYCCNT;
#else
    return TIMER_CNT(TIMER1);
#endif
}

uint32_t bsp_cycles_to_us(uint32_t cycles)
{
    return cycles / (BSP_CORE_HZ / 1000000U);
}
