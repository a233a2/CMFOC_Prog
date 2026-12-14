#ifndef BSP_PWM_ADC_H
#define BSP_PWM_ADC_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint32_t raw_u;
    uint32_t raw_v;
    uint32_t vbus_raw;
    uint32_t interval_ticks;
    uint32_t timer_cnt;
    uint8_t  timer_dir_down;
    uint8_t  adc_pair_ok;
} bsp_adc_sample_t;

typedef void (*bsp_adc_axis_cb_t)(unsigned axis_idx, const bsp_adc_sample_t *sample);

void     bsp_pwm_adc_init(bsp_adc_axis_cb_t cb, uint32_t pwm_hz, uint16_t deadtime_ns);
bool     bsp_pwm_reconfigure(uint32_t pwm_hz, uint16_t deadtime_ns);
void     bsp_pwm_start_interleaved(void);
void     bsp_pwm_adc_suspend_for_nvm(void);
void     bsp_pwm_adc_resume_after_nvm(void);
uint32_t bsp_pwm_adc_clock_khz(void);
void     bsp_pwm_encode_deadtime(uint16_t req_ns, uint8_t *dtg_out, uint16_t *actual_ns_out);

void     bsp_bridge_enable(unsigned axis_idx);
void     bsp_bridge_disable(unsigned axis_idx);
void     bsp_bridge_disable_all(void);
bool     bsp_bridge_is_poen_active(unsigned axis_idx);
bool     bsp_bridge_brk_flag_get(unsigned axis_idx);
void     bsp_bridge_brk_flag_clear(unsigned axis_idx);
void     bsp_bridge_set_zero_duties(unsigned axis_idx);
void     bsp_bridge_set_duties(unsigned axis_idx, float du, float dv, float dw);
bool     bsp_bridge_check_write_window(unsigned axis_idx, uint32_t *cnt_out, uint32_t *dir_down_out);

void     bsp_temp_update_10hz(void);
int32_t  bsp_temp_get_c10(unsigned axis_idx);

#endif /* BSP_PWM_ADC_H */
