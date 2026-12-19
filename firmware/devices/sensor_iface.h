#ifndef SENSOR_IFACE_H
#define SENSOR_IFACE_H

#include <stdbool.h>
#include <stdint.h>

/* Unified per-axis position/velocity source selector (configured from Host GUI).
 * CMFOC_Prog1.0 Phase 1-2 implements SENSOR_AS5600_I2C on CMFOC 3.0;
 * SPI magnetic, CMFOC 3.1 32-bit ABZ, and Sensorless SMO plug into the same slot. */
typedef enum {
    SENSOR_AS5600_I2C       = 0U, /* 12-bit magnetic I2C0 / I2C1 (CMFOC 3.0 & 3.1) */
    SENSOR_SPI_MAG          = 1U, /* 14-bit SPI0 MT6701/AS5048A */
    SENSOR_ABZ_ENC          = 2U, /* 32-bit hardware ABZ TIMER1/TIMER4 (CMFOC 3.1) */
    SENSOR_SENSORLESS_SMO   = 3U, /* Sensorless Sliding-Mode Observer + PLL */
    SENSOR_SENSORLESS_FLUX  = 4U  /* Sensorless Nonlinear Flux Observer (VESC Ortega) + PLL */
} sensor_type_t;

static inline bool sensor_type_is_sensorless(uint8_t s)
{
    return (s == (uint8_t)SENSOR_SENSORLESS_SMO) ||
           (s == (uint8_t)SENSOR_SENSORLESS_FLUX);
}

static inline const char *sensor_type_name(uint8_t s)
{
    switch ((sensor_type_t)s) {
    case SENSOR_AS5600_I2C:      return "AS5600";
    case SENSOR_SPI_MAG:         return "SPI";
    case SENSOR_ABZ_ENC:         return "ABZ";
    case SENSOR_SENSORLESS_SMO:  return "SENSORLESS";
    case SENSOR_SENSORLESS_FLUX: return "FLUX";
    default:                     return "UNKNOWN";
    }
}

static inline bool sensor_type_supported_now(uint8_t s)
{
    if ((s == (uint8_t)SENSOR_AS5600_I2C) ||
        (s == (uint8_t)SENSOR_SENSORLESS_SMO) ||
        (s == (uint8_t)SENSOR_SENSORLESS_FLUX) ||
        (s == (uint8_t)SENSOR_SPI_MAG)) {
        return true;
    }
#if defined(CMFOC_HW_REV_31)
    if (s == (uint8_t)SENSOR_ABZ_ENC) {
        return true;
    }
#endif
    return false;
}

#endif /* SENSOR_IFACE_H */
