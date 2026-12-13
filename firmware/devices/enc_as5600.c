#include "enc_as5600.h"

#include <stddef.h>
#include "bsp_board.h"

#define AS5600_ADDR         0x36U
#define AS5600_REG_CONF_H   0x07U
#define AS5600_REG_CONF_L   0x08U
#define AS5600_REG_STATUS   0x0BU
#define AS5600_REG_RAW_H    0x0CU
#define AS5600_REG_AGC      0x1AU
#define AS5600_REG_MAG_H    0x1BU
#define AS5600_REG_MAG_L    0x1CU

/* AS5600 CONF: SF=11 (2x slow filter, ~0.286 ms settling, ~0.04 deg rms), FTH=000 */
#define AS5600_CONF_HI      0x03U
#define AS5600_CONF_LO      0x00U
#define AS5600_I2C_KHZ      200U
#define I2C_ERR_FLAGS       (I2C_STAT0_BERR | I2C_STAT0_LOSTARB | I2C_STAT0_AERR | I2C_STAT0_OUERR)

typedef struct {
    uint32_t              i2c;
    rcu_periph_enum       clk;
    rcu_periph_reset_enum rst;
    uint32_t              scl;
    uint32_t              sda;
} i2c_hw_t;

static const i2c_hw_t g_hw[2] = {
    { I2C0, RCU_I2C0, RCU_I2C0RST, GPIO_PIN_6,  GPIO_PIN_7  }, /* M1 / J5 */
    { I2C1, RCU_I2C1, RCU_I2C1RST, GPIO_PIN_10, GPIO_PIN_11 }  /* M2 / J6 */
};

volatile as5600_diag_t g_as5600_diag[2];
static uint8_t         g_fail_streak[2];

static inline uint32_t us_to_cycles(uint32_t us)
{
    return us * (BSP_CORE_HZ / 1000000U);
}

static void hold_5us(void)
{
    const uint32_t start = bsp_dwt_cycles();
    while ((uint32_t)(bsp_dwt_cycles() - start) < us_to_cycles(5U)) { __NOP(); }
}

static void configure_bus(const i2c_hw_t *b)
{
    const uint32_t clock = rcu_clock_freq_get(CK_APB1);
    const uint32_t mhz   = clock / 1000000U;
    const uint32_t div   = 3U * AS5600_I2C_KHZ * 1000U;
    I2C_CTL0(b->i2c)  = 0U;
    I2C_CTL1(b->i2c)  = mhz;
    I2C_RT(b->i2c)    = (3U * mhz) / 10U + 1U;
    I2C_CKCFG(b->i2c) = I2C_CKCFG_FAST | ((clock + div - 1U) / div);
    I2C_CTL0(b->i2c)  = I2C_CTL0_I2CEN | I2C_CTL0_ACKEN;
}

static void restart_bus(unsigned idx)
{
    const i2c_hw_t *b = &g_hw[idx];
    const uint32_t pins = b->scl | b->sda;
    ++g_as5600_diag[idx].restarts;

    rcu_periph_reset_enable(b->rst);
    rcu_periph_reset_disable(b->rst);

    gpio_bit_set(GPIOB, pins);
    gpio_mode_set(GPIOB, GPIO_MODE_OUTPUT, GPIO_PUPD_NONE, pins);
    hold_5us();

    /* UM10204 9-clock bus clear if slave holds SDA low */
    if ((GPIO_ISTAT(GPIOB) & pins) == b->scl) {
        ++g_as5600_diag[idx].bus_clears;
        for (unsigned k = 0U; k < 9U; ++k) {
            gpio_bit_reset(GPIOB, b->scl); hold_5us();
            gpio_bit_set(GPIOB, b->scl);   hold_5us();
            if ((GPIO_ISTAT(GPIOB) & pins) != b->scl) { break; }
        }
        gpio_bit_reset(GPIOB, pins); hold_5us();
        gpio_bit_set(GPIOB, b->scl); hold_5us();
        gpio_bit_set(GPIOB, b->sda); hold_5us();
    }

    gpio_mode_set(GPIOB, GPIO_MODE_AF, GPIO_PUPD_NONE, pins);
    configure_bus(b);
}

static bool wait_stat0(uint32_t i2c, uint32_t mask, uint32_t start, uint32_t budget)
{
    do {
        const uint32_t s = I2C_STAT0(i2c);
        if ((s & I2C_ERR_FLAGS) != 0U) { return false; }
        if ((s & mask) == mask)        { return true; }
    } while ((uint32_t)(bsp_dwt_cycles() - start) < budget);
    return false;
}

static bool wait_idle(uint32_t i2c, uint32_t start, uint32_t budget)
{
    while ((I2C_STAT1(i2c) & I2C_STAT1_I2CBSY) != 0U) {
        if ((uint32_t)(bsp_dwt_cycles() - start) >= budget) { return false; }
    }
    return true;
}

static bool send_address(uint32_t i2c, uint8_t addr8, uint32_t start, uint32_t budget)
{
    I2C_CTL0(i2c) |= I2C_CTL0_START;
    if (!wait_stat0(i2c, I2C_STAT0_SBSEND, start, budget)) { return false; }
    I2C_DATA(i2c) = addr8;
    return wait_stat0(i2c, I2C_STAT0_ADDSEND, start, budget);
}

static void clear_addsend(uint32_t i2c)
{
    (void)I2C_STAT0(i2c);
    (void)I2C_STAT1(i2c);
}

static bool write_regs(unsigned idx, uint8_t reg, const uint8_t *data, unsigned n)
{
    const uint32_t i2c = g_hw[idx].i2c;
    const uint32_t start = bsp_dwt_cycles();
    const uint32_t budget = us_to_cycles(2000U);
    if (!wait_idle(i2c, start, budget)) { return false; }
    I2C_CTL0(i2c) = (I2C_CTL0(i2c) & ~I2C_CTL0_POAP) | I2C_CTL0_ACKEN;
    if (!send_address(i2c, (uint8_t)(AS5600_ADDR << 1), start, budget)) { return false; }
    clear_addsend(i2c);
    I2C_DATA(i2c) = reg;
    for (unsigned k = 0U; k < n; ++k) {
        if (!wait_stat0(i2c, I2C_STAT0_TBE, start, budget)) { return false; }
        I2C_DATA(i2c) = data[k];
    }
    if (!wait_stat0(i2c, I2C_STAT0_BTC, start, budget)) { return false; }
    I2C_CTL0(i2c) |= I2C_CTL0_STOP;
    return true;
}

static bool read_reg(unsigned idx, uint8_t reg, uint8_t *value)
{
    const uint32_t i2c = g_hw[idx].i2c;
    const uint32_t start = bsp_dwt_cycles();
    const uint32_t budget = us_to_cycles(2000U);
    if (!wait_idle(i2c, start, budget)) { return false; }
    I2C_CTL0(i2c) = (I2C_CTL0(i2c) & ~I2C_CTL0_POAP) | I2C_CTL0_ACKEN;
    if (!send_address(i2c, (uint8_t)(AS5600_ADDR << 1), start, budget)) { return false; }
    clear_addsend(i2c);
    I2C_DATA(i2c) = reg;
    if (!wait_stat0(i2c, I2C_STAT0_BTC, start, budget) ||
        !send_address(i2c, (uint8_t)((AS5600_ADDR << 1) | 1U), start, budget)) {
        return false;
    }
    const uint32_t pm = __get_PRIMASK();
    __disable_irq();
    I2C_CTL0(i2c) &= ~I2C_CTL0_ACKEN;
    clear_addsend(i2c);
    I2C_CTL0(i2c) |= I2C_CTL0_STOP;
    __set_PRIMASK(pm);
    if (!wait_stat0(i2c, I2C_STAT0_RBNE, start, budget)) { return false; }
    *value = (uint8_t)I2C_DATA(i2c);
    I2C_CTL0(i2c) |= I2C_CTL0_ACKEN;
    return true;
}

bool enc_as5600_read_diag(unsigned idx)
{
    if (idx >= 2U) { return false; }
    uint8_t st = 0U, agc = 0U, mh = 0U, ml = 0U;
    const bool ok = read_reg(idx, AS5600_REG_STATUS, &st) &&
                    read_reg(idx, AS5600_REG_AGC, &agc) &&
                    read_reg(idx, AS5600_REG_MAG_H, &mh) &&
                    read_reg(idx, AS5600_REG_MAG_L, &ml);
    if (ok) {
        g_as5600_diag[idx].status    = st;
        g_as5600_diag[idx].agc       = agc;
        g_as5600_diag[idx].magnitude = (uint16_t)(((uint16_t)(mh & 0x0FU) << 8) | ml);
    } else {
        restart_bus(idx);
    }
    return ok;
}

unsigned enc_as5600_scan_bus(unsigned idx, uint8_t *idle_pins, uint8_t *addrs, unsigned max_addrs)
{
    if (idx >= 2U) { return 0U; }
    const i2c_hw_t *b = &g_hw[idx];
    restart_bus(idx);
    if (idle_pins != NULL) {
        *idle_pins = (uint8_t)(((GPIO_ISTAT(GPIOB) & b->scl) ? 2U : 0U) |
                               ((GPIO_ISTAT(GPIOB) & b->sda) ? 1U : 0U));
    }
    unsigned count = 0U;
    for (uint8_t a = 0x08U; a <= 0x77U; ++a) {
        const uint32_t i2c = b->i2c;
        const uint32_t start = bsp_dwt_cycles();
        const uint32_t budget = us_to_cycles(1000U);
        if (!wait_idle(i2c, start, budget)) { restart_bus(idx); continue; }
        I2C_CTL0(i2c) = (I2C_CTL0(i2c) & ~I2C_CTL0_POAP) | I2C_CTL0_ACKEN;
        if (send_address(i2c, (uint8_t)(a << 1), start, budget)) {
            clear_addsend(i2c);
            I2C_CTL0(i2c) |= I2C_CTL0_STOP;
            if ((addrs != NULL) && (count < max_addrs)) { addrs[count] = a; }
            ++count;
        } else {
            I2C_CTL0(i2c) |= I2C_CTL0_STOP;
            I2C_STAT0(i2c) &= ~I2C_ERR_FLAGS;
        }
    }
    restart_bus(idx);
    return count;
}

void enc_as5600_init(void)
{
    for (unsigned idx = 0U; idx < 2U; ++idx) {
        const i2c_hw_t *b = &g_hw[idx];
        rcu_periph_clock_enable(b->clk);
        gpio_af_set(GPIOB, GPIO_AF_4, b->scl | b->sda);
        gpio_output_options_set(GPIOB, GPIO_OTYPE_OD, GPIO_OSPEED_50MHZ, b->scl | b->sda);
        restart_bus(idx);
        g_as5600_diag[idx].restarts = 0U;

        const uint8_t conf[2] = { AS5600_CONF_HI, AS5600_CONF_LO };
        uint8_t ch = 0U, cl = 0U;
        bool ok = write_regs(idx, AS5600_REG_CONF_H, conf, 2U);
        ok = ok && read_reg(idx, AS5600_REG_CONF_H, &ch) && read_reg(idx, AS5600_REG_CONF_L, &cl);
        g_as5600_diag[idx].conf    = (uint16_t)(((uint16_t)ch << 8) | cl);
        g_as5600_diag[idx].present = ok ? 1U : 0U;
        if (!ok) { restart_bus(idx); }
        (void)enc_as5600_read_diag(idx);
    }
}

/* Concurrent non-blocking-style dual-bus read:
 * Explicit Write(0x0C) + Repeated-START + 2-byte POAP Read on enabled buses (bus_mask bit0=I2C0, bit1=I2C1).
 * Skipped buses incur zero I2C traffic and zero restart_bus() overhead (critical for pure sensorless mode). */
enum { RS_WSTART, RS_WADDR, RS_WREG, RS_RSTART, RS_RADDR, RS_DATA, RS_DONE, RS_ERR, RS_SKIP };

void enc_as5600_read_mask(uint8_t bus_mask, uint16_t raw[2], bool ok[2])
{
    uint8_t st[2];
    const uint32_t start  = bsp_dwt_cycles();
    const uint32_t budget = us_to_cycles(600U);

    for (unsigned k = 0U; k < 2U; ++k) {
        const uint32_t i2c = g_hw[k].i2c;
        ok[k]  = false;
        raw[k] = 0U;
        if ((bus_mask & (1U << k)) == 0U) {
            st[k] = RS_SKIP;
            continue;
        }
        if ((I2C_STAT1(i2c) & I2C_STAT1_I2CBSY) != 0U) {
            st[k] = RS_ERR;
            continue;
        }
        I2C_CTL0(i2c) = (I2C_CTL0(i2c) & ~I2C_CTL0_POAP) | I2C_CTL0_ACKEN;
        I2C_CTL0(i2c) |= I2C_CTL0_START;
        st[k] = RS_WSTART;
    }

    for (;;) {
        unsigned busy = 0U;
        for (unsigned k = 0U; k < 2U; ++k) {
            if ((st[k] == RS_DONE) || (st[k] == RS_ERR) || (st[k] == RS_SKIP)) { continue; }
            const uint32_t i2c = g_hw[k].i2c;
            const uint32_t s   = I2C_STAT0(i2c);
            if ((s & I2C_ERR_FLAGS) != 0U) { st[k] = RS_ERR; continue; }
            ++busy;
            switch (st[k]) {
            case RS_WSTART:
                if ((s & I2C_STAT0_SBSEND) != 0U) {
                    I2C_DATA(i2c) = (uint8_t)(AS5600_ADDR << 1);
                    st[k] = RS_WADDR;
                }
                break;
            case RS_WADDR:
                if ((s & I2C_STAT0_ADDSEND) != 0U) {
                    clear_addsend(i2c);
                    I2C_DATA(i2c) = AS5600_REG_RAW_H;
                    st[k] = RS_WREG;
                }
                break;
            case RS_WREG:
                if ((s & I2C_STAT0_BTC) != 0U) {
                    I2C_CTL0(i2c) |= (I2C_CTL0_POAP | I2C_CTL0_ACKEN);
                    I2C_CTL0(i2c) |= I2C_CTL0_START;
                    st[k] = RS_RSTART;
                }
                break;
            case RS_RSTART:
                if ((s & I2C_STAT0_SBSEND) != 0U) {
                    I2C_DATA(i2c) = (uint8_t)((AS5600_ADDR << 1) | 1U);
                    st[k] = RS_RADDR;
                }
                break;
            case RS_RADDR:
                if ((s & I2C_STAT0_ADDSEND) != 0U) {
                    const uint32_t pm = __get_PRIMASK();
                    __disable_irq();
                    I2C_CTL0(i2c) &= ~I2C_CTL0_ACKEN;
                    clear_addsend(i2c);
                    __set_PRIMASK(pm);
                    st[k] = RS_DATA;
                }
                break;
            case RS_DATA:
                if ((s & I2C_STAT0_BTC) != 0U) {
                    const uint32_t pm = __get_PRIMASK();
                    __disable_irq();
                    I2C_CTL0(i2c) |= I2C_CTL0_STOP;
                    const uint8_t hi = (uint8_t)I2C_DATA(i2c);
                    __set_PRIMASK(pm);
                    uint32_t wait = 0U;
                    while (((I2C_STAT0(i2c) & I2C_STAT0_BTC) != 0U) && (++wait < 64U)) { __NOP(); }
                    wait = 0U;
                    while (((I2C_STAT0(i2c) & I2C_STAT0_RBNE) == 0U) && (++wait < 64U)) { __NOP(); }
                    const uint8_t lo = (uint8_t)I2C_DATA(i2c);
                    raw[k] = (uint16_t)(((uint16_t)(hi & 0x0FU) << 8) | lo);
                    st[k] = RS_DONE;
                }
                break;
            default:
                break;
            }
        }
        if (busy == 0U) { break; }
        if ((uint32_t)(bsp_dwt_cycles() - start) >= budget) {
            for (unsigned k = 0U; k < 2U; ++k) {
                if ((st[k] != RS_DONE) && (st[k] != RS_SKIP)) { st[k] = RS_ERR; }
            }
            break;
        }
    }

    for (unsigned k = 0U; k < 2U; ++k) {
        if (st[k] == RS_SKIP) {
            continue;
        }
        if (st[k] == RS_DONE) {
            ok[k] = true;
            ++g_as5600_diag[k].ok;
            g_as5600_diag[k].present = 1U;
            g_fail_streak[k]         = 0U;
        } else {
            const i2c_hw_t *b = &g_hw[k];
            g_as5600_diag[k].last_stat0 = I2C_STAT0(b->i2c);
            g_as5600_diag[k].last_stat1 = I2C_STAT1(b->i2c);
            g_as5600_diag[k].last_pins  = ((GPIO_ISTAT(GPIOB) & b->scl) ? 2U : 0U) |
                                          ((GPIO_ISTAT(GPIOB) & b->sda) ? 1U : 0U);
            ++g_as5600_diag[k].fail;
            if (g_fail_streak[k] < 25U) { ++g_fail_streak[k]; }
            if (g_fail_streak[k] >= 20U) { g_as5600_diag[k].present = 0U; }
            restart_bus(k);
        }
    }
}

void enc_as5600_read_both(uint16_t raw[2], bool ok[2])
{
    enc_as5600_read_mask(0x03U, raw, ok);
}
