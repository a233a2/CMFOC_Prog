#include "enc_spi.h"

#include <stddef.h>

#include "bsp_board.h"

#define SPI_CS1_PORT    GPIOC
#define SPI_CS1_PIN     GPIO_PIN_4
#define SPI_CS2_PORT    GPIOC
#define SPI_CS2_PIN     GPIO_PIN_5

volatile spi_enc_diag_t g_spi_enc_diag[2] = { { 0 }, { 0 } };
static bool g_spi_inited = false;

static bool even_parity_16(uint16_t v)
{
    v ^= (uint16_t)(v >> 8U);
    v ^= (uint16_t)(v >> 4U);
    v ^= (uint16_t)(v >> 2U);
    v ^= (uint16_t)(v >> 1U);
    return (v & 1U) == 0U;
}

void enc_spi_ensure_init(void)
{
    if (g_spi_inited) { return; }

    rcu_periph_clock_enable(RCU_GPIOA);
    rcu_periph_clock_enable(RCU_GPIOB);
    rcu_periph_clock_enable(RCU_GPIOC);
    rcu_periph_clock_enable(RCU_SPI0);

    /* PA5 = SPI0_SCK, PB4 = SPI0_MISO, PB5 = SPI0_MOSI (AF5) */
    gpio_af_set(GPIOA, GPIO_AF_5, GPIO_PIN_5);
    gpio_output_options_set(GPIOA, GPIO_OTYPE_PP, GPIO_OSPEED_50MHZ, GPIO_PIN_5);
    gpio_mode_set(GPIOA, GPIO_MODE_AF, GPIO_PUPD_NONE, GPIO_PIN_5);

    gpio_af_set(GPIOB, GPIO_AF_5, GPIO_PIN_4 | GPIO_PIN_5);
    gpio_output_options_set(GPIOB, GPIO_OTYPE_PP, GPIO_OSPEED_50MHZ, GPIO_PIN_4 | GPIO_PIN_5);
    gpio_mode_set(GPIOB, GPIO_MODE_AF, GPIO_PUPD_NONE, GPIO_PIN_4 | GPIO_PIN_5);

    /* CS1 = PC4, CS2 = PC5 (idle HIGH) */
    gpio_bit_set(SPI_CS1_PORT, SPI_CS1_PIN | SPI_CS2_PIN);
    gpio_output_options_set(SPI_CS1_PORT, GPIO_OTYPE_PP, GPIO_OSPEED_50MHZ, SPI_CS1_PIN | SPI_CS2_PIN);
    gpio_mode_set(SPI_CS1_PORT, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, SPI_CS1_PIN | SPI_CS2_PIN);

    spi_i2s_deinit(SPI0);
    spi_parameter_struct sp = {
        .device_mode          = SPI_MASTER,
        .trans_mode           = SPI_TRANSMODE_FULLDUPLEX,
        .frame_size           = SPI_FRAMESIZE_16BIT,
        .nss                  = SPI_NSS_SOFT,
        .endian               = SPI_ENDIAN_MSB,
        .clock_polarity_phase = SPI_CK_PL_LOW_PH_2EDGE, /* Mode 1: AS5048A / MT6701 standard */
#if (BSP_APB2_HZ > 64000000U)
        .prescale             = SPI_PSC_32              /* 100 MHz / 32 = 3.125 MHz */
#else
        .prescale             = SPI_PSC_16              /* 60 MHz / 16 = 3.75 MHz */
#endif
    };
    spi_init(SPI0, &sp);
    spi_enable(SPI0);

    g_spi_inited                  = true;
    g_spi_enc_diag[0].initialized = 1U;
    g_spi_enc_diag[1].initialized = 1U;
}

bool enc_spi_read_12b(unsigned axis_idx, uint16_t *raw_12b_out)
{
    if ((axis_idx >= 2U) || (raw_12b_out == NULL)) { return false; }
    enc_spi_ensure_init();

    const uint32_t cs_pin = (axis_idx == 0U) ? SPI_CS1_PIN : SPI_CS2_PIN;

    /* Flush stale RX */
    while (spi_i2s_flag_get(SPI0, SPI_FLAG_RBNE) != RESET) {
        (void)spi_i2s_data_receive(SPI0);
    }

    gpio_bit_reset(SPI_CS1_PORT, cs_pin);
    /* Exact >= 500 ns CS setup delay (AS5048A t_L min = 350 ns), clock-independent */
    const uint32_t cs_t0 = bsp_dwt_cycles();
    const uint32_t cs_wait = (BSP_CORE_HZ / 2000000U);
    while ((uint32_t)(bsp_dwt_cycles() - cs_t0) < cs_wait) { __NOP(); }

    /* AS5048A read angle command 0xFFFF (parity=1, RW=1, addr=0x3FFF); MT6701 ignores MOSI */
    uint32_t tout = 1000U;
    while ((spi_i2s_flag_get(SPI0, SPI_FLAG_TBE) == RESET) && (--tout > 0U)) {}
    if (tout == 0U) {
        gpio_bit_set(SPI_CS1_PORT, cs_pin);
        ++g_spi_enc_diag[axis_idx].fail;
        return false;
    }
    spi_i2s_data_transmit(SPI0, 0xFFFFU);

    tout = 1000U;
    while ((spi_i2s_flag_get(SPI0, SPI_FLAG_RBNE) == RESET) && (--tout > 0U)) {}
    const uint16_t word = (tout > 0U) ? spi_i2s_data_receive(SPI0) : 0xFFFFU;

    gpio_bit_set(SPI_CS1_PORT, cs_pin);

    if ((tout == 0U) || (word == 0xFFFFU) || (word == 0x0000U)) {
        ++g_spi_enc_diag[axis_idx].fail;
        return false;
    }

    /* Validate AS5048A even parity & error bit (bit 14); accept valid 14-bit payload */
    if (((word & 0x4000U) != 0U) || !even_parity_16(word)) {
        ++g_spi_enc_diag[axis_idx].fail;
        return false;
    }

    const uint16_t raw14 = word & 0x3FFFU;
    g_spi_enc_diag[axis_idx].raw_14b = raw14;
    ++g_spi_enc_diag[axis_idx].ok;
    *raw_12b_out = (uint16_t)(raw14 >> 2U);
    return true;
}
