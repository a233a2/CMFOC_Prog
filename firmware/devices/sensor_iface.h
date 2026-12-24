#ifndef SENSOR_IFACE_H
#define SENSOR_IFACE_H

#include <stdbool.h>
#include <stdint.h>

/* Unified per-axis position/velocity feedback source selector.
 * Built-in IDs 0..5 are fixed for protocol & Flash compatibility;
 * IDs 6..15 (SENSOR_USER_BASE .. SENSOR_MAX_COUNT - 1) are dynamically
 * registered by user-developed algorithms via foc_fb_register() in
 * firmware/user_algos/user_fb_register.c. */
typedef enum {
    SENSOR_AS5600_I2C         = 0U, /* 12-bit magnetic I2C0 / I2C1 (CMFOC 3.0 & 3.1) */
    SENSOR_SPI_MAG            = 1U, /* 14-bit SPI0 MT6701/AS5048A */
    SENSOR_ABZ_ENC            = 2U, /* 32-bit hardware ABZ TIMER1/TIMER4 (CMFOC 3.1) */
    SENSOR_SENSORLESS_SMO     = 3U, /* Sensorless Sliding-Mode Observer + PLL */
    SENSOR_SENSORLESS_FLUX    = 4U, /* Sensorless Nonlinear Flux Observer (VESC Ortega) + PLL */
    SENSOR_SENSORLESS_SIXSTEP = 5U, /* Sensorless High-Speed Six-Step Commutation + Hex Overmod */
    SENSOR_USER_BASE          = 6U, /* First ID reserved for user-registered feedback sources */
    SENSOR_MAX_COUNT          = 16U /* Maximum total registered feedback sources (O(1) table) */
} sensor_type_t;

/* Implemented in firmware/foc/foc_feedback.c using the unified O(1) registry */
bool        sensor_type_is_sensorless(uint8_t s);
bool        sensor_type_supports_pos_mit(uint8_t s);
bool        sensor_type_is_incremental(uint8_t s);
const char *sensor_type_name(uint8_t s);
bool        sensor_type_supported_now(uint8_t s);

#endif /* SENSOR_IFACE_H */
