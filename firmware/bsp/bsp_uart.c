#include "bsp_uart.h"

#include <string.h>

#include "bsp_board.h"

#define UART_RX_SIZE  4096U /* power of 2: hardware circular DMA0 CH1 RX ring (27 ms @ 1.5 Mbps) */
#define UART_RX_MASK  (UART_RX_SIZE - 1U)
#define UART_TX_SIZE  8192U /* power of 2: IRQ-driven TX ring for binary telemetry + CLI */
#define UART_TX_MASK  (UART_TX_SIZE - 1U)

static volatile uint8_t  g_rx_buf[UART_RX_SIZE];
static uint32_t          g_rx_tail = 0U;

static volatile uint8_t  g_tx_buf[UART_TX_SIZE];
static volatile uint32_t g_tx_head = 0U;
static volatile uint32_t g_tx_tail = 0U;

static volatile uint32_t g_baud       = BSP_UART_DEFAULT_BAUD;
static volatile uint32_t g_rx_bytes   = 0U;
static volatile uint32_t g_tx_bytes   = 0U;
static volatile uint32_t g_rx_errors  = 0U;
static volatile uint32_t g_rx_ovf     = 0U;
static volatile uint32_t g_tx_drops   = 0U;

void bsp_uart_init(uint32_t baud)
{
    if (baud == 0U) { baud = BSP_UART_DEFAULT_BAUD; }
    g_baud = baud;

    NVIC_DisableIRQ(USART2_IRQn);

    const uint32_t pins = GPIO_PIN_10 | GPIO_PIN_11;
    rcu_periph_clock_enable(RCU_GPIOC);
    rcu_periph_clock_enable(RCU_USART2);
    rcu_periph_clock_enable(RCU_DMA0);
    rcu_periph_reset_enable(RCU_USART2RST);
    rcu_periph_reset_disable(RCU_USART2RST);

    gpio_af_set(GPIOC, GPIO_AF_7, pins);
    gpio_output_options_set(GPIOC, GPIO_OTYPE_PP, GPIO_OSPEED_50MHZ, GPIO_PIN_10);
    gpio_mode_set(GPIOC, GPIO_MODE_AF, GPIO_PUPD_PULLUP, pins);

    g_rx_tail   = 0U;
    g_tx_head   = 0U;
    g_tx_tail   = 0U;
    g_rx_bytes  = 0U;
    g_tx_bytes  = 0U;
    g_rx_errors = 0U;
    g_rx_ovf    = 0U;
    g_tx_drops  = 0U;

    /* Configure USART2 @ 1.5 Mbps (16x oversampling, 8N1) */
    usart_deinit(USART2);
    usart_oversample_config(USART2, USART_OVSMOD_16);
    usart_baudrate_set(USART2, baud);
    usart_word_length_set(USART2, USART_WL_8BIT);
    usart_stop_bit_set(USART2, USART_STB_1BIT);
    usart_parity_config(USART2, USART_PM_NONE);
    usart_hardware_flow_rts_config(USART2, USART_RTS_DISABLE);
    usart_hardware_flow_cts_config(USART2, USART_CTS_DISABLE);
    usart_transmit_config(USART2, USART_TRANSMIT_ENABLE);
    usart_receive_config(USART2, USART_RECEIVE_ENABLE);

    /* Hardware Circular RX DMA: DMA0 Channel 1, Subperipheral 4 = USART2_RX.
     * Drains incoming 1.5 Mbps RX bytes into SRAM with zero CPU involvement,
     * eliminating RX overrun even during 20 kHz FOC ISRs. */
    dma_deinit(DMA0, DMA_CH1);
    dma_single_data_parameter_struct dcfg;
    dma_single_data_para_struct_init(&dcfg);
    dcfg.periph_addr         = (uint32_t)&USART_DATA(USART2);
    dcfg.periph_inc          = DMA_PERIPH_INCREASE_DISABLE;
    dcfg.memory0_addr        = (uint32_t)g_rx_buf;
    dcfg.memory_inc          = DMA_MEMORY_INCREASE_ENABLE;
    dcfg.periph_memory_width = DMA_PERIPH_WIDTH_8BIT;
    dcfg.circular_mode       = DMA_CIRCULAR_MODE_ENABLE;
    dcfg.direction           = DMA_PERIPH_TO_MEMORY;
    dcfg.number              = UART_RX_SIZE;
    dcfg.priority            = DMA_PRIORITY_HIGH;
    dma_single_data_mode_init(DMA0, DMA_CH1, &dcfg);
    dma_channel_subperipheral_select(DMA0, DMA_CH1, DMA_SUBPERI4);
    dma_channel_enable(DMA0, DMA_CH1);

    usart_dma_receive_config(USART2, USART_DENR_ENABLE);
    usart_enable(USART2);

    /* Priority 3: strictly below TIMER7_Channel (0), ADC_IRQn (1), CAN0_RX0 (2) */
    NVIC_SetPriority(USART2_IRQn, 3U);
    NVIC_ClearPendingIRQ(USART2_IRQn);
    NVIC_EnableIRQ(USART2_IRQn);
}

uint32_t bsp_uart_get_baud(void)
{
    return g_baud;
}

void USART2_IRQHandler(void)
{
    const uint32_t st = USART_STAT0(USART2);
    if (((USART_CTL0(USART2) & USART_CTL0_TBEIE) != 0U) &&
        ((st & USART_STAT0_TBE) != 0U)) {
        const uint32_t tail = g_tx_tail;
        if (tail != g_tx_head) {
            USART_DATA(USART2) = g_tx_buf[tail];
            __DMB();
            g_tx_tail = (tail + 1U) & UART_TX_MASK;
            ++g_tx_bytes;
        } else {
            USART_CTL0(USART2) &= ~USART_CTL0_TBEIE;
        }
    }
}

bool bsp_uart_read_byte(uint8_t *out_byte)
{
    const uint32_t st = USART_STAT0(USART2);
    if ((st & (USART_STAT0_ORERR | USART_STAT0_FERR | USART_STAT0_NERR | USART_STAT0_PERR)) != 0U) {
        ++g_rx_errors;
        (void)USART_DATA(USART2);
    }
    const uint32_t rem  = dma_transfer_number_get(DMA0, DMA_CH1);
    const uint32_t head = (UART_RX_SIZE - rem) & UART_RX_MASK;
    if (g_rx_tail == head) {
        return false;
    }
    *out_byte = g_rx_buf[g_rx_tail];
    g_rx_tail = (g_rx_tail + 1U) & UART_RX_MASK;
    ++g_rx_bytes;
    return true;
}

uint32_t bsp_uart_tx_free(void)
{
    return (g_tx_tail - g_tx_head - 1U) & UART_TX_MASK;
}

bool bsp_uart_write(const uint8_t *data, uint32_t len)
{
    if (len == 0U) { return true; }
    if (len > bsp_uart_tx_free()) {
        ++g_tx_drops;
        return false;
    }
    uint32_t head = g_tx_head;
    for (uint32_t i = 0U; i < len; ++i) {
        g_tx_buf[head] = data[i];
        head = (head + 1U) & UART_TX_MASK;
    }
    __DMB();
    g_tx_head = head;

    const uint32_t pm = __get_PRIMASK();
    __disable_irq();
    USART_CTL0(USART2) |= USART_CTL0_TBEIE;
    __set_PRIMASK(pm);
    return true;
}

bool bsp_uart_puts(const char *s)
{
    return bsp_uart_write((const uint8_t *)s, (uint32_t)strlen(s));
}

void bsp_uart_get_stats(bsp_uart_stats_t *out)
{
    if (out == NULL) { return; }
    out->baud         = g_baud;
    out->rx_bytes     = g_rx_bytes;
    out->tx_bytes     = g_tx_bytes;
    out->rx_errors    = g_rx_errors;
    out->rx_overflows = g_rx_ovf;
    out->tx_drops     = g_tx_drops;
}
