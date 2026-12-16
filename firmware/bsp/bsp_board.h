#ifndef BSP_BOARD_H
#define BSP_BOARD_H

#include <stdbool.h>
#include <stdint.h>

#include "cmfoc_version.h"
#include "gd32f527.h"

/* ==========================================================================
 * CMFOC3 Board Support Package Configuration
 * Supports CMFOC 3.0 (verified Rev A.5) and future CMFOC 3.1 board profiles.
 * ========================================================================== */

/* ---- System & Control Timing -------------------------------------------- */
#if defined(CMFOC3_CLOCK_200M)
#define BSP_CORE_HZ             200000000U
#elif defined(CMFOC3_CLOCK_120M)
#define BSP_CORE_HZ             120000000U
#else
#define BSP_CORE_HZ             16000000U
#endif
#define BSP_APB2_HZ             (BSP_CORE_HZ / 2U)     /* 100 MHz @ 200M */
#define BSP_APB1_HZ             (BSP_CORE_HZ / 4U)     /* 50 MHz @ 200M */
#if defined(CMFOC_HW_REV_31)
/* CMFOC 3.1 allocates TIMER1 to M1 ABZ (PA15/PB3) and TIMER4 to M2 ABZ (PA0/PA1),
 * so the 32-bit free-running timebase uses lock-free SysTick @ BSP_CORE_HZ (zero SWD/DWT dependency). */
#define BSP_TIMEBASE_HZ         BSP_CORE_HZ            /* 200 MHz SysTick */
#else
#define BSP_TIMEBASE_HZ         (BSP_APB1_HZ * 2U)     /* 100 MHz TIMER1 (CMFOC 3.0) */
#endif
#define BSP_TIMER1_HZ           BSP_TIMEBASE_HZ        /* Backward-compatible alias */

/* Runtime-adjustable PWM frequency & hardware deadtime envelopes */
#define BSP_PWM_DEFAULT_HZ      20000U
#define BSP_PWM_MIN_HZ          10000U
#define BSP_PWM_MAX_HZ          30000U
#define BSP_DEADTIME_DEFAULT_NS 500U
#define BSP_DEADTIME_MIN_NS     100U
#define BSP_DEADTIME_MAX_NS     1500U

/* Live cached PWM / timing parameters (updated atomically while bridges are OFF) */
extern uint32_t g_bsp_pwm_req_hz;
extern uint32_t g_bsp_pwm_hz;
extern float    g_bsp_pwm_dt_s;
extern uint32_t g_bsp_pwm_top;
extern uint16_t g_bsp_deadtime_req_ns;
extern uint16_t g_bsp_deadtime_act_ns;
extern uint8_t  g_bsp_deadtime_dtg;
extern uint32_t g_bsp_isr_interval_nom;
extern uint32_t g_bsp_isr_interval_tol;

#define BSP_PWM_REQ_HZ          (g_bsp_pwm_req_hz)
#define BSP_PWM_HZ              (g_bsp_pwm_hz)
#define BSP_PWM_DT_S            (g_bsp_pwm_dt_s)
#define BSP_PWM_TOP             (g_bsp_pwm_top)
#define BSP_DEADTIME_NS         (g_bsp_deadtime_req_ns)
#define BSP_DEADTIME_ACT_NS     (g_bsp_deadtime_act_ns)
#define BSP_DEADTIME_TICKS      (g_bsp_deadtime_dtg)
#define BSP_ISR_INTERVAL_NOM    (g_bsp_isr_interval_nom)
#define BSP_ISR_INTERVAL_TOL    (g_bsp_isr_interval_tol)
#define BSP_MIN_WRITE_TICKS     (BSP_CORE_HZ / 1200000U)          /* 0.83 us guard before valley */
#define BSP_OFFSET_SAMPLES      256U

/* Fixed 2 kHz outer loop (decoupled from adjustable PWM carrier frequency) */
#define BSP_OUTER_HZ            2000U
#define BSP_OUTER_DT_S          (1.0f / (float)BSP_OUTER_HZ)
#define BSP_MS_TO_PWM_TICKS(ms) ((((uint32_t)(ms) * g_bsp_pwm_hz) + 500U) / 1000U)

/* ---- Analog Calibration (10 mOhm + INA181A1 20 V/V = 0.20 V/A) ---------- */
#define BSP_BUS_MV_PER_COUNT    ((3300.0f * 13.4f) / 4095.0f)
/* Positive phase current = current flowing OUT of half-bridge into motor */
#define BSP_PHASE_A_PER_COUNT   (-3.3f / (4095.0f * 20.0f * 0.010f))
#define BSP_NTC_PULLUP_OHM      10000.0f
#define BSP_NTC_R25_OHM         10000.0f
#define BSP_NTC_BETA_K          3950.0f

/* ---- Dual-Profile Hardware Safety Envelopes ----------------------------- */
/* Standard bench-safe defaults (cold-boot default, protects 24V/1A & small motors) */
#define BSP_STD_MAX_DUTY_SPREAD  0.75f                 /* [0.125, 0.875] clean shunt window */
#define BSP_STD_BUS_READY_MIN_MV 11000U
#define BSP_STD_BUS_READY_MAX_MV 27000U
#define BSP_STD_BUS_RUN_MIN_MV   10000U
#define BSP_STD_BUS_RUN_MAX_MV   28000U
#define BSP_STD_TEMP_DERATE_C10  850                   /* No foldback in standard mode */
#define BSP_STD_TEMP_TRIP_C10    850                   /* 85.0 C hard trip */
#define BSP_STD_HARD_IQ_LIM_A    2.00f
#define BSP_STD_HARD_VLIM_V      12.0f
#define BSP_STD_HARD_OCP_MA      3500U
#define BSP_STD_HARD_CAL_A       0.80f
#define BSP_STD_POWER_AXIS_W     45.0f                 /* Per-axis sustained electrical power trip [W] */
#define BSP_STD_POWER_TOTAL_W    75.0f                 /* Net dual-axis bus input power trip [W] */

/* High-Power Mode (explicitly unlocked via HPMODE 1 after safety acknowledgement).
 * Aggressively tuned to CMFOC 3.1 physical boundaries while strictly preserving:
 *   - INA181A1 (+/-8.25 A ADC rail -> 7.8 A OCP / 7.0 A Iq)
 *   - 28.5 V hardware brake chopper ON & 30.0 V hardware OV BKIN -> 29.5 V SW run ceiling
 *   - F1 10 A fast fuse -> 225 W net bus input cap (back-to-back regen cancels net draw)
 *   - DOD2606 Tj & electrolytic safety -> 80 C smooth thermal foldback, 95 C hard trip
 *   - Low-side ADC quiet window -> PWM-frequency-aware duty spread (0.85/0.80/0.75) */
#define BSP_HP_MAX_DUTY_LO_HZ    0.85f                 /* <=16 kHz PWM: +/-2.50+ us quiet window */
#define BSP_HP_MAX_DUTY_MID_HZ   0.80f                 /* 17..20 kHz PWM: +/-2.50+ us quiet window */
#define BSP_HP_MAX_DUTY_HI_HZ    0.75f                 /* >20 kHz PWM: preserves 25..30 kHz window */
#define BSP_HP_BUS_READY_MAX_MV  27500U
#define BSP_HP_BUS_RUN_MAX_MV    29500U
#define BSP_HP_TEMP_DERATE_C10   800                   /* 80.0 C: begin linear foldback */
#define BSP_HP_TEMP_FLOOR_C10    930                   /* 93.0 C: foldback floor (40%) */
#define BSP_HP_TEMP_TRIP_C10     950                   /* 95.0 C: hard overtemp shutdown */
#define BSP_HP_HARD_IQ_LIM_A     7.00f
#define BSP_HP_HARD_VLIM_V       13.2f
#define BSP_HP_HARD_OCP_MA       7800U
#define BSP_HP_HARD_CAL_A        2.50f
#define BSP_HP_POWER_AXIS_W      135.0f
#define BSP_HP_POWER_TOTAL_W     225.0f

#define BSP_BUS_READY_MIN_MV     BSP_STD_BUS_READY_MIN_MV
#define BSP_BUS_RUN_MIN_MV       BSP_STD_BUS_RUN_MIN_MV
#define BSP_TEMP_HOLD_MS         500U
#define BSP_OVERPOWER_HOLD_MS    250U

/* Live SRAM-cached safety envelope (single-cycle reads in 20 kHz ISR; cold-boots to STD) */
extern uint8_t  g_bsp_hp_mode;
extern float    g_bsp_max_duty_spread;
extern uint32_t g_bsp_bus_ready_max_mv;
extern uint32_t g_bsp_bus_run_max_mv;
extern int32_t  g_bsp_temp_derate_c10;
extern int32_t  g_bsp_temp_trip_c10;
extern float    g_bsp_hard_iq_lim_a;
extern float    g_bsp_hard_vlim_v;
extern uint32_t g_bsp_hard_ocp_ma;
extern float    g_bsp_hard_cal_a;
extern float    g_bsp_hard_power_axis_w;
extern float    g_bsp_hard_power_total_w;
extern float    g_bsp_thermal_scale[2];

#define BSP_HP_MODE              (g_bsp_hp_mode)
#define BSP_MAX_DUTY_SPREAD      (g_bsp_max_duty_spread)
#define BSP_BUS_READY_MAX_MV     (g_bsp_bus_ready_max_mv)
#define BSP_BUS_RUN_MAX_MV       (g_bsp_bus_run_max_mv)
#define BSP_TEMP_DERATE_C10      (g_bsp_temp_derate_c10)
#define BSP_TEMP_TRIP_C10        (g_bsp_temp_trip_c10)
#define BSP_HARD_IQ_LIM_A        (g_bsp_hard_iq_lim_a)
#define BSP_HARD_VLIM_V          (g_bsp_hard_vlim_v)
#define BSP_HARD_OCP_MA          (g_bsp_hard_ocp_ma)
#define BSP_HARD_CAL_A           (g_bsp_hard_cal_a)
#define BSP_HARD_POWER_AXIS_W    (g_bsp_hard_power_axis_w)
#define BSP_HARD_POWER_TOTAL_W   (g_bsp_hard_power_total_w)

/* ---- Communication Defaults --------------------------------------------- */
/* 1.5 Mbps: APB1=50 MHz on 8 MHz HXTAL -> +1.01% exact crystal-locked baud error */
#define BSP_UART_DEFAULT_BAUD   1500000U
#define BSP_CAN_DEFAULT_KBPS    1000U

/* ---- GPIO Definitions --------------------------------------------------- */
#define BSP_LED_PORT            GPIOC
#define BSP_LED_PIN             GPIO_PIN_13            /* Active LOW */

#define BSP_FAULT_PORT          GPIOD
#define BSP_FAULT_PIN           GPIO_PIN_2             /* Active LOW hardware fault readback */

/* Power stage GPIO masks (safe-off at reset before timers start) */
#define BSP_MOTOR_A_PINS        (GPIO_PIN_7 | GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10)
#define BSP_MOTOR_B_PINS        (GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15)
#define BSP_MOTOR_C_PINS        (GPIO_PIN_6 | GPIO_PIN_7 | GPIO_PIN_8)

/* Analog channel mapping differences between CMFOC 3.0 and CMFOC 3.1 */
#if defined(CMFOC_HW_REV_31)
#define BSP_ADC_VBUS_PIN        GPIO_PIN_4             /* PA4 -> ADC_CH4 */
#define BSP_ADC_VBUS_CH         ADC_CHANNEL_4
#define BSP_ADC_T1_PIN          GPIO_PIN_3             /* PA3 -> ADC_CH3 */
#define BSP_ADC_T1_CH           ADC_CHANNEL_3
#define BSP_ADC_T2_PIN          GPIO_PIN_2             /* PA2 -> ADC_CH2 */
#define BSP_ADC_T2_CH           ADC_CHANNEL_2
#else /* CMFOC_HW_REV_30 */
#define BSP_ADC_VBUS_PIN        GPIO_PIN_0             /* PA0 -> ADC_CH0 */
#define BSP_ADC_VBUS_CH         ADC_CHANNEL_0
#define BSP_ADC_T1_PIN          GPIO_PIN_1             /* PA1 -> ADC_CH1 */
#define BSP_ADC_T1_CH           ADC_CHANNEL_1
#define BSP_ADC_T2_PIN          GPIO_PIN_2             /* PA2 -> ADC_CH2 */
#define BSP_ADC_T2_CH           ADC_CHANNEL_2
#endif

/* ---- Board Lifecycle & Utilities ---------------------------------------- */
void     bsp_board_early_init(void);
bool     bsp_board_clock_and_timers_init(uint32_t *reset_flags_out);
bool     bsp_board_watchdog_init(void);
void     bsp_board_watchdog_feed(void);

void     bsp_board_set_hp_mode(bool enable);
void     bsp_board_sync_duty_spread(uint32_t pwm_hz);

void     bsp_motor_gpios_safe_off(void);
bool     bsp_fault_pin_is_ok(void);

void     bsp_led_on(void);
void     bsp_led_off(void);
void     bsp_led_set(bool on);

const char *bsp_board_clock_source_name(void);
uint32_t bsp_millis(void);
void     bsp_delay_ms(uint32_t ms);
uint32_t bsp_dwt_cycles(void);
uint32_t bsp_timer1_ticks(void);
uint32_t bsp_cycles_to_us(uint32_t cycles);

#endif /* BSP_BOARD_H */
