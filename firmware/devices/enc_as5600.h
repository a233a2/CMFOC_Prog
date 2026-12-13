#ifndef ENC_AS5600_H
#define ENC_AS5600_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint32_t ok;
    uint32_t fail;
    uint32_t restarts;
    uint32_t bus_clears;
    uint32_t last_stat0;
    uint32_t last_stat1;
    uint32_t last_pins;
    uint16_t conf;
    uint16_t magnitude;
    uint8_t  status;
    uint8_t  agc;
    uint8_t  present;
} as5600_diag_t;

extern volatile as5600_diag_t g_as5600_diag[2];

void     enc_as5600_init(void);
void     enc_as5600_read_mask(uint8_t bus_mask, uint16_t raw[2], bool ok[2]);
void     enc_as5600_read_both(uint16_t raw[2], bool ok[2]);
bool     enc_as5600_read_diag(unsigned idx);
unsigned enc_as5600_scan_bus(unsigned idx, uint8_t *idle_pins, uint8_t *addrs, unsigned max_addrs);

#endif /* ENC_AS5600_H */
