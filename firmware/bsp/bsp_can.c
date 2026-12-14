#include "bsp_can.h"

#include <string.h>

#include "bsp_board.h"

#define CAN_RX_RING_SIZE 32U /* power of 2 */
#define CAN_RX_RING_MASK (CAN_RX_RING_SIZE - 1U)

static volatile bsp_can_frame_t g_rx_ring[CAN_RX_RING_SIZE];
static volatile uint32_t g_rx_head   = 0U;
static volatile uint32_t g_rx_tail   = 0U;
static volatile uint32_t g_rx_frames = 0U;
static volatile uint32_t g_rx_ovf    = 0U;

static uint32_t g_baud_kbps = BSP_CAN_DEFAULT_KBPS;
static uint32_t g_tx_frames = 0U;
static uint32_t g_tx_drop   = 0U;
static bool     g_ready     = false;
static bool     g_loopback  = false;

bool bsp_can_init(uint32_t baud_kbps, bool loopback)
{
    /* Dynamic APB1 prescaler -> exact 10 TQ/bit (1 SYNC + 7 BS1 + 2 BS2, 80% sample point).
     * APB1=50 MHz (200M): psc = 5/10/20/40; APB1=30 MHz (120M): psc = 3/6/12/24. */
    if ((baud_kbps != 1000U) && (baud_kbps != 500U) &&
        (baud_kbps != 250U)  && (baud_kbps != 125U)) {
        return false;
    }
    const uint32_t apb1_hz = rcu_clock_freq_get(CK_APB1);
    const uint32_t denom   = baud_kbps * 1000U * 10U;
    if ((denom == 0U) || ((apb1_hz % denom) != 0U)) {
        return false;
    }
    const uint16_t psc = (uint16_t)(apb1_hz / denom);

    NVIC_DisableIRQ(CAN0_RX0_IRQn);

    rcu_periph_clock_enable(RCU_CAN0);
    rcu_periph_clock_enable(RCU_GPIOB);
    rcu_periph_clock_enable(RCU_GPIOC);

    /* PC12 = CAN_STB (SIT1042AT/3): LOW = Normal mode */
    gpio_mode_set(GPIOC, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, GPIO_PIN_12);
    gpio_output_options_set(GPIOC, GPIO_OTYPE_PP, GPIO_OSPEED_2MHZ, GPIO_PIN_12);
    gpio_bit_reset(GPIOC, GPIO_PIN_12);

    /* PB8 = CAN0_RX, PB9 = CAN0_TX (AF9) */
    gpio_af_set(GPIOB, GPIO_AF_9, GPIO_PIN_8 | GPIO_PIN_9);
    gpio_mode_set(GPIOB, GPIO_MODE_AF, GPIO_PUPD_PULLUP, GPIO_PIN_8);
    gpio_mode_set(GPIOB, GPIO_MODE_AF, GPIO_PUPD_NONE, GPIO_PIN_9);
    gpio_output_options_set(GPIOB, GPIO_OTYPE_PP, GPIO_OSPEED_50MHZ, GPIO_PIN_8 | GPIO_PIN_9);

    can_deinit(CAN0);

    can_parameter_struct cp;
    can_struct_para_init(CAN_INIT_STRUCT, &cp);
    cp.time_triggered        = DISABLE;
    cp.auto_bus_off_recovery = ENABLE;
    cp.auto_wake_up          = DISABLE;
    cp.auto_retrans          = ENABLE;
    cp.rec_fifo_overwrite    = DISABLE;
    cp.trans_fifo_order      = ENABLE;
    cp.working_mode          = loopback ? CAN_SILENT_LOOPBACK_MODE : CAN_NORMAL_MODE;
    cp.resync_jump_width     = CAN_BT_SJW_1TQ;
    cp.time_segment_1        = CAN_BT_BS1_7TQ;
    cp.time_segment_2        = CAN_BT_BS2_2TQ;
    cp.prescaler             = psc;

    if (can_init(CAN0, &cp) != SUCCESS) {
        g_ready = false;
        return false;
    }

    /* Filter bank 0: accept all Standard & Extended frames into FIFO0 */
    can1_filter_start_bank(14U);
    can_filter_parameter_struct flt;
    can_struct_para_init(CAN_FILTER_STRUCT, &flt);
    flt.filter_number      = 0U;
    flt.filter_mode        = CAN_FILTERMODE_MASK;
    flt.filter_bits        = CAN_FILTERBITS_32BIT;
    flt.filter_list_high   = 0x0000U;
    flt.filter_list_low    = 0x0000U;
    flt.filter_mask_high   = 0x0000U;
    flt.filter_mask_low    = 0x0000U;
    flt.filter_fifo_number = CAN_FIFO0;
    flt.filter_enable      = ENABLE;
    can_filter_init(&flt);

    g_rx_head   = 0U;
    g_rx_tail   = 0U;
    g_baud_kbps = baud_kbps;
    g_loopback  = loopback;
    g_ready     = true;

    can_interrupt_enable(CAN0, CAN_INT_RFNE0);
    NVIC_SetPriority(CAN0_RX0_IRQn, 2U);
    NVIC_ClearPendingIRQ(CAN0_RX0_IRQn);
    NVIC_EnableIRQ(CAN0_RX0_IRQn);
    return true;
}

void CAN0_RX0_IRQHandler(void)
{
    while (can_receive_message_length_get(CAN0, CAN_FIFO0) > 0U) {
        can_receive_message_struct rx;
        can_message_receive(CAN0, CAN_FIFO0, &rx);
        if (rx.rx_ft != CAN_FT_DATA) {
            continue;
        }
        ++g_rx_frames;
        const uint32_t next = (g_rx_head + 1U) & CAN_RX_RING_MASK;
        if (next == g_rx_tail) {
            ++g_rx_ovf;
            continue;
        }
        volatile bsp_can_frame_t *s = &g_rx_ring[g_rx_head];
        if (rx.rx_ff == CAN_FF_EXTENDED) {
            s->is_ext = 1U;
            s->id     = rx.rx_efid & 0x1FFFFFFFU;
        } else {
            s->is_ext = 0U;
            s->id     = rx.rx_sfid & 0x7FFU;
        }
        s->dlc = (rx.rx_dlen <= 8U) ? rx.rx_dlen : 8U;
        for (unsigned i = 0U; i < 8U; ++i) {
            s->data[i] = rx.rx_data[i];
        }
        __DMB();
        g_rx_head = next;
    }
}

bool bsp_can_send(const bsp_can_frame_t *frame)
{
    if (!g_ready || (frame == NULL)) { return false; }

    can_transmit_message_struct tx;
    can_struct_para_init(CAN_TX_MESSAGE_STRUCT, &tx);
    if (frame->is_ext) {
        tx.tx_ff   = CAN_FF_EXTENDED;
        tx.tx_efid = frame->id & 0x1FFFFFFFU;
    } else {
        tx.tx_ff   = CAN_FF_STANDARD;
        tx.tx_sfid = frame->id & 0x7FFU;
    }
    tx.tx_ft   = CAN_FT_DATA;
    tx.fd_flag = CAN_FDF_CLASSIC;
    tx.tx_dlen = (frame->dlc <= 8U) ? frame->dlc : 8U;
    for (unsigned i = 0U; i < tx.tx_dlen; ++i) {
        tx.tx_data[i] = frame->data[i];
    }

    uint8_t mb = can_message_transmit(CAN0, &tx);
    if (mb == CAN_NOMAILBOX) {
        /* Evict stale pending mailbox 0 (e.g., no ACK earlier) and retry once */
        (void)can_transmission_stop(CAN0, CAN_MAILBOX0);
        mb = can_message_transmit(CAN0, &tx);
        if (mb == CAN_NOMAILBOX) {
            ++g_tx_drop;
            return false;
        }
    }
    ++g_tx_frames;
    return true;
}

bool bsp_can_pop_rx(bsp_can_frame_t *out)
{
    const uint32_t tail = g_rx_tail;
    if (tail == g_rx_head) {
        return false;
    }
    const volatile bsp_can_frame_t *s = &g_rx_ring[tail];
    out->id     = s->id;
    out->dlc    = s->dlc;
    out->is_ext = s->is_ext;
    for (unsigned i = 0U; i < 8U; ++i) {
        out->data[i] = s->data[i];
    }
    __DMB();
    g_rx_tail = (tail + 1U) & CAN_RX_RING_MASK;
    return true;
}

void bsp_can_flush_rx(void)
{
    g_rx_tail = g_rx_head;
}

void bsp_can_get_hw_stats(bsp_can_hw_stats_t *out)
{
    if (out == NULL) { return; }
    out->baud_kbps = g_baud_kbps;
    out->ready     = g_ready ? 1U : 0U;
    out->loopback  = g_loopback ? 1U : 0U;
    out->bus_off   = (g_ready && (can_flag_get(CAN0, CAN_FLAG_BOERR) != RESET)) ? 1U : 0U;
    out->stb_level = (gpio_output_bit_get(GPIOC, GPIO_PIN_12) != RESET) ? 1U : 0U;
    out->tec       = g_ready ? can_transmit_error_number_get(CAN0) : 0U;
    out->rec       = g_ready ? can_receive_error_number_get(CAN0)  : 0U;
    out->err_type  = g_ready ? (uint8_t)can_error_get(CAN0) : 0U;
    out->rx_frames = g_rx_frames;
    out->tx_frames = g_tx_frames;
    out->rx_ovf    = g_rx_ovf;
    out->tx_drop   = g_tx_drop;
}
