#include "flash_store.h"

#include <string.h>

#include "bsp_board.h"
#include "cmfoc_version.h"

#define FLASH_STORE_MAGIC   0x434D4631U /* "CMF1" */
#define FMC_ERR_FLAGS       (FMC_STAT_END | FMC_STAT_OPERR | FMC_STAT_WPERR | \
                             FMC_STAT_PGAERR | FMC_STAT_PGMERR | FMC_STAT_PGSERR | FMC_STAT_RDCERR)

typedef struct {
    foc_config_t cfg;
    uint8_t      enc_calibrated;
    int8_t       enc_dir;
    uint8_t      reserved[2];
    float        elec_zero;
    float        cal_err_deg;
} flash_axis_rec_t;

typedef struct {
    uint32_t         magic;
    uint16_t         proto_ver;
    uint16_t         hw_rev;
    uint32_t         size;
    uint32_t         save_count;
    uint32_t         crc32;
    uint32_t         pad;
    flash_axis_rec_t ax[2];
    can_proto_cfg_t  can;
} flash_blob_t;

/* Ensure 8-byte alignment for GD32F527 64-bit doubleword ECC programming */
typedef union {
    flash_blob_t blob;
    uint64_t     words[(sizeof(flash_blob_t) + 7U) / 8U];
} flash_aligned_t;

_Static_assert(sizeof(flash_aligned_t) <= 4096U, "flash_aligned_t must fit in 4 KB page");

static flash_aligned_t g_stage;
static uint32_t g_save_count = 0U;

static uint32_t calc_crc32(const uint8_t *data, uint32_t len)
{
    uint32_t crc = 0xFFFFFFFFU;
    for (uint32_t i = 0U; i < len; ++i) {
        crc ^= (uint32_t)data[i];
        for (unsigned b = 0U; b < 8U; ++b) {
            const uint32_t mask = (uint32_t)(-(int32_t)(crc & 1U));
            crc = (crc >> 1) ^ (0xEDB88320U & mask);
        }
    }
    return ~crc;
}

static uint32_t wait_fmc_ready(void)
{
    uint32_t timeout = 0x00400000U;
    while ((FMC_STAT & FMC_STAT_BUSY) != 0U) {
        bsp_board_watchdog_feed();
        if (--timeout == 0U) { return 0xFFU; }
    }
    const uint32_t st  = FMC_STAT;
    const uint32_t err = st & (FMC_STAT_OPERR | FMC_STAT_WPERR | FMC_STAT_PGAERR |
                               FMC_STAT_PGMERR | FMC_STAT_PGSERR | FMC_STAT_RDCERR);
    FMC_STAT = FMC_ERR_FLAGS;
    return err;
}

static void unlock_fmc(void)
{
    if ((FMC_CTL & FMC_CTL_LK) != 0U) {
        FMC_KEY = UNLOCK_KEY0;
        FMC_KEY = UNLOCK_KEY1;
    }
}

static void lock_fmc(void)
{
    FMC_CTL |= FMC_CTL_LK;
}

static bool validate_flash_blob(const flash_blob_t *fb)
{
    if ((fb->magic != FLASH_STORE_MAGIC) ||
        (fb->proto_ver != CMFOC_PROTO_VER_U16) ||
        (fb->size != sizeof(flash_blob_t))) {
        return false;
    }
    const uint32_t payload_offset = (uint32_t)((uintptr_t)&fb->ax[0] - (uintptr_t)fb);
    const uint32_t payload_len    = (uint32_t)sizeof(flash_blob_t) - payload_offset;
    const uint32_t expected       = calc_crc32((const uint8_t *)&fb->ax[0], payload_len);
    return (expected == fb->crc32);
}

static void apply_axis_record(const flash_axis_rec_t *r, foc_axis_t *ax, volatile axis_telem_t *t)
{
    if ((r->cfg.pole_pairs >= 1U) && (r->cfg.pole_pairs <= 64U) &&
        (r->cfg.rs_ohm > 0.01f) && (r->cfg.ls_h > 1e-6f)) {
        ax->cfg = r->cfg;
        if (!sensor_type_supported_now(ax->cfg.sensor_type)) {
            ax->cfg.sensor_type = (uint8_t)SENSOR_AS5600_I2C;
        }
    }
    if (r->enc_calibrated && ((r->enc_dir == 1) || (r->enc_dir == -1))) {
        ax->obs.calibrated  = 1U;
        ax->obs.dir         = r->enc_dir;
        ax->obs.elec_zero   = r->elec_zero;
        ax->obs.cal_err_deg = r->cal_err_deg;
        ax->fast.calibrated = 1U;
        ax->fast.dir        = r->enc_dir;
        ax->fast.elec_zero  = r->elec_zero;
        t->enc_cal          = 1U;
        t->enc_dir          = r->enc_dir;
        t->enc_zero_mrad    = (int32_t)(r->elec_zero * 1000.0f + 0.5f);
        t->cal_err_cdeg     = (int32_t)(r->cal_err_deg * 100.0f + 0.5f);
    }
}

bool flash_store_load(foc_axis_t *ax0, volatile axis_telem_t *t0,
                      foc_axis_t *ax1, volatile axis_telem_t *t1,
                      can_proto_cfg_t *can_cfg)
{
    const flash_blob_t *fb = (const flash_blob_t *)(uintptr_t)FLASH_STORE_CFG_ADDR;
    if (!validate_flash_blob(fb)) {
        return false;
    }
    g_save_count = fb->save_count;
    apply_axis_record(&fb->ax[0], ax0, t0);
    apply_axis_record(&fb->ax[1], ax1, t1);
    if (can_cfg != NULL) {
        *can_cfg = fb->can;
    }
    return true;
}

bool flash_store_erase(uint32_t *err_out)
{
    unlock_fmc();
    FMC_STAT = FMC_ERR_FLAGS;
    uint32_t err = wait_fmc_ready();
    if (err == 0U) {
        FMC_PEKEY = UNLOCK_PE_KEY;
        FMC_PECFG = FMC_PECFG_PE_EN | FLASH_STORE_CFG_ADDR;
        FMC_CTL  |= FMC_CTL_SER;
        FMC_CTL  |= FMC_CTL_START;
        err = wait_fmc_ready();
        FMC_PECFG &= ~FMC_PECFG_PE_EN;
        FMC_CTL   &= ~FMC_CTL_SER;
    }
    lock_fmc();
    if (err_out != NULL) { *err_out = err; }
    return (err == 0U);
}

static void capture_axis(const foc_axis_t *ax, flash_axis_rec_t *r)
{
    memset(r, 0, sizeof(*r));
    r->cfg            = ax->cfg;
    r->enc_calibrated = ax->obs.calibrated;
    r->enc_dir        = ax->obs.dir;
    r->elec_zero      = ax->obs.elec_zero;
    r->cal_err_deg    = ax->obs.cal_err_deg;
}

bool flash_store_save(const foc_axis_t *ax0, const foc_axis_t *ax1,
                      const can_proto_cfg_t *can_cfg, uint32_t *err_out)
{
    memset(&g_stage, 0, sizeof(g_stage));
    g_stage.blob.magic      = FLASH_STORE_MAGIC;
    g_stage.blob.proto_ver  = CMFOC_PROTO_VER_U16;
    g_stage.blob.hw_rev     = (uint16_t)CMFOC_HW_REV_CODE;
    g_stage.blob.size       = sizeof(flash_blob_t);
    g_stage.blob.save_count = ++g_save_count;
    capture_axis(ax0, &g_stage.blob.ax[0]);
    capture_axis(ax1, &g_stage.blob.ax[1]);
    if (can_cfg != NULL) {
        g_stage.blob.can = *can_cfg;
    }
    const uint32_t payload_offset = (uint32_t)((uintptr_t)&g_stage.blob.ax[0] - (uintptr_t)&g_stage.blob);
    const uint32_t payload_len    = (uint32_t)sizeof(flash_blob_t) - payload_offset;
    g_stage.blob.crc32 = calc_crc32((const uint8_t *)&g_stage.blob.ax[0], payload_len);

    uint32_t err = 0U;
    if (!flash_store_erase(&err)) {
        if (err_out != NULL) { *err_out = err; }
        return false;
    }

    unlock_fmc();
    FMC_STAT = FMC_ERR_FLAGS;
    const uint32_t *words  = (const uint32_t *)&g_stage;
    const uint32_t n_words = sizeof(flash_aligned_t) / 4U;

    for (uint32_t i = 0U; i < n_words; i += 2U) {
        FMC_CTL |= (FMC_CTL_DWPGE | FMC_CTL_PG);
        REG32(FLASH_STORE_CFG_ADDR + i * 4U)        = words[i];
        REG32(FLASH_STORE_CFG_ADDR + (i + 1U) * 4U) = words[i + 1U];
        __DSB();
        err = wait_fmc_ready();
        FMC_CTL &= ~(FMC_CTL_PG | FMC_CTL_DWPGE);
        if (err != 0U) { break; }
    }
    lock_fmc();

    if (err == 0U) {
        if (memcmp((const void *)(uintptr_t)FLASH_STORE_CFG_ADDR, &g_stage, sizeof(flash_aligned_t)) != 0) {
            err = 0xFEU;
        }
    }
    if (err_out != NULL) { *err_out = err; }
    return (err == 0U);
}

void flash_store_get_info(flash_store_info_t *out)
{
    if (out == NULL) { return; }
    const flash_blob_t *fb = (const flash_blob_t *)(uintptr_t)FLASH_STORE_CFG_ADDR;
    out->valid      = validate_flash_blob(fb);
    out->magic      = fb->magic;
    out->proto_ver  = fb->proto_ver;
    out->hw_rev     = fb->hw_rev;
    out->save_count = out->valid ? fb->save_count : 0U;
}
