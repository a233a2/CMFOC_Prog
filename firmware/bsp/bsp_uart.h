#ifndef BSP_UART_H
#define BSP_UART_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint32_t baud;
    uint32_t rx_bytes;
    uint32_t tx_bytes;
    uint32_t rx_errors;
    uint32_t rx_overflows;
    uint32_t tx_drops;
} bsp_uart_stats_t;

void     bsp_uart_init(uint32_t baud);
uint32_t bsp_uart_get_baud(void);

/* Non-blocking IRQ-fed RX reader */
bool     bsp_uart_read_byte(uint8_t *out_byte);

/* Atomic all-or-nothing non-blocking IRQ-driven TX (safe for binary frames + ASCII lines) */
bool     bsp_uart_write(const uint8_t *data, uint32_t len);
bool     bsp_uart_puts(const char *s);
uint32_t bsp_uart_tx_free(void);

void     bsp_uart_get_stats(bsp_uart_stats_t *out);

#endif /* BSP_UART_H */
