#ifndef ENC_SPI_H
#define ENC_SPI_H

#include <stdbool.h>
#include <stdint.h>

/* ==========================================================================
 * CMFOC3 Shared SPI0 14-bit Magnetic Encoder Driver (MT6701 / AS5048A)
 *   SPI0 (AF5): PA5 SCK, PB4 MISO, PB5 MOSI @ 3.75 MHz (APB2 / 16)
 *   Chip Selects: M1 = PC4, M2 = PC5 (active LOW)
 * Lazy-initialized only when an axis selects SENSOR_SPI_MAG.
 * ========================================================================== */

typedef struct {
    uint8_t  initialized;
    uint16_t raw_14b;
    uint32_t ok;
    uint32_t fail;
} spi_enc_diag_t;

extern volatile spi_enc_diag_t g_spi_enc_diag[2];

void enc_spi_ensure_init(void);
bool enc_spi_read_12b(unsigned axis_idx, uint16_t *raw_12b_out);

#endif /* ENC_SPI_H */
