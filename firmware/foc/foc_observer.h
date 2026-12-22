#ifndef FOC_OBSERVER_H
#define FOC_OBSERVER_H

#include <stdbool.h>
#include <stdint.h>

#include "foc_types.h"

void         foc_observer_init(foc_observer_t *obs);
void         foc_observer_zero_position(foc_observer_t *obs);
double       foc_observer_mech_rad_unwrapped(const foc_observer_t *obs);
double       foc_observer_pos_deg_rel(const foc_observer_t *obs);
float        foc_observer_single_turn_deg(const foc_observer_t *obs);

axis_fault_t foc_observer_update_rad_2k(foc_observer_t *obs,
                                        const foc_config_t *cfg,
                                        float meas_rad,
                                        uint16_t raw_12b,
                                        bool read_ok,
                                        uint32_t isr_tick,
                                        bool bridge_active);

axis_fault_t foc_observer_update_2k(foc_observer_t *obs,
                                    const foc_config_t *cfg,
                                    uint16_t raw_12b,
                                    bool read_ok,
                                    uint32_t isr_tick,
                                    bool bridge_active);

#endif /* FOC_OBSERVER_H */
