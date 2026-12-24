#include "flash_store.h"

#include <math.h>
#include <string.h>

#include "bsp_board.h"
#include "cmfoc_version.h"
#include "foc_comp.h"
#include "foc_feedback.h"

#define FLASH_STORE_MAGIC     0x434D4636U /* "CMF6" (Built-in Six-Step + user fb_param[8]) */
#define FLASH_STORE_MAGIC_V5  0x434D4635U /* "CMF5" (Phase 6 legacy auto-migration) */
#define FLASH_STORE_MAGIC_V4  0x434D4634U /* "CMF4" (Phase 5 legacy auto-migration) */
#define FLASH_STORE_MAGIC_V3  0x434D4633U /* "CMF3" (Phase 4 legacy auto-migration) */
#define FLASH_STORE_MAGIC_V2  0x434D4632U /* "CMF2" (Phase 3 legacy auto-migration) */
#define FLASH_COG_MAGIC       0x434D4331U /* "CMC1" (Bank 1 Page 1: 2x 256-bin LUTs) */
#define FMC_ERR_FLAGS         (FMC_STAT_END | FMC_STAT_OPERR | FMC_STAT_WPERR | \
                               FMC_STAT_PGAERR | FMC_STAT_PGMERR | FMC_STAT_PGSERR | FMC_STAT_RDCERR)

/* Legacy Phase 3 ("CMF2") layout for seamless in-place Bank 1 upgrade */
typedef struct {
    uint8_t  pole_pairs;
    uint8_t  sensor_type;
    uint8_t  cur_loop_mode;
    uint8_t  ff_enable;
    float    rs_ohm;
    float    ls_h;
    float    flux_wb;
    float    cur_bw_hz;
    float    cur_kp;
    float    cur_ki;
    float    spd_kp;
    float    spd_ki;
    float    pos_kp;
    float    pos_kd;
    float    pos_max_rpm;
    float    accel_rpm_s;
    float    pll_bw_hz;
    float    spd_lpf_hz;
    float    enc_lag_us;
    float    cal_current_a;
    float    iq_limit_a;
    float    vlim_v;
    uint32_t ocp_ma;
    float    cog_gain;
    uint8_t  fric_en;
    uint8_t  dt_en;
    uint8_t  reserved_comp[2];
    float    fric_ic_a;
    float    fric_bv_a_per_rpm;
    float    fric_vtrans_rpm;
    float    fric_rms_a;
    float    fric_bias_a;
    float    dt_comp_ns;
    float    dt_blend_a;
    float    dt_rs_meas_ohm;
} foc_config_v2_t;

typedef struct {
    foc_config_v2_t cfg;
    uint8_t         enc_calibrated;
    int8_t          enc_dir;
    uint8_t         reserved[2];
    float           elec_zero;
    float           cal_err_deg;
} flash_axis_rec_v2_t;

typedef struct {
    uint32_t            magic;
    uint16_t            proto_ver;
    uint16_t            hw_rev;
    uint32_t            size;
    uint32_t            save_count;
    uint32_t            crc32;
    uint32_t            pad;
    flash_axis_rec_v2_t ax[2];
    can_proto_cfg_t     can;
} flash_blob_v2_t;

/* Legacy Phase 4 ("CMF3") layout for seamless in-place Bank 1 upgrade */
typedef struct {
    uint8_t  pole_pairs;
    uint8_t  sensor_type;
    uint8_t  cur_loop_mode;
    uint8_t  ff_enable;
    float    rs_ohm;
    float    ls_h;
    float    flux_wb;
    float    cur_bw_hz;
    float    cur_kp;
    float    cur_ki;
    float    spd_kp;
    float    spd_ki;
    float    pos_kp;
    float    pos_kd;
    float    pos_max_rpm;
    float    accel_rpm_s;
    float    pll_bw_hz;
    float    spd_lpf_hz;
    float    enc_lag_us;
    float    cal_current_a;
    float    iq_limit_a;
    float    vlim_v;
    uint32_t ocp_ma;
    float    cog_gain;
    uint8_t  fric_en;
    uint8_t  dt_en;
    uint16_t max_rpm;
    float    fric_ic_a;
    float    fric_bv_a_per_rpm;
    float    fric_vtrans_rpm;
    float    fric_rms_a;
    float    fric_bias_a;
    float    dt_comp_ns;
    float    dt_blend_a;
    float    dt_rs_meas_ohm;
    uint32_t abz_cpr;
    float    smo_gain_v;
    float    smo_i_start_a;
    float    smo_handoff_rpm;
    float    smo_pll_bw_hz;
} foc_config_v3_t;

typedef struct {
    foc_config_v3_t cfg;
    uint8_t         enc_calibrated;
    int8_t          enc_dir;
    uint8_t         reserved[2];
    float           elec_zero;
    float           cal_err_deg;
} flash_axis_rec_v3_t;

typedef struct {
    uint32_t            magic;
    uint16_t            proto_ver;
    uint16_t            hw_rev;
    uint32_t            size;
    uint32_t            save_count;
    uint32_t            crc32;
    uint16_t            pwm_hz;
    uint16_t            deadtime_ns;
    flash_axis_rec_v3_t ax[2];
    can_proto_cfg_t     can;
} flash_blob_v3_t;

/* Legacy Phase 5 ("CMF4") layout for seamless in-place Bank 1 upgrade */
typedef struct {
    uint8_t  pole_pairs;
    uint8_t  sensor_type;
    uint8_t  cur_loop_mode;
    uint8_t  ff_enable;
    float    rs_ohm;
    float    ls_h;
    float    flux_wb;
    float    cur_bw_hz;
    float    cur_kp;
    float    cur_ki;
    float    spd_kp;
    float    spd_ki;
    float    pos_kp;
    float    pos_kd;
    float    pos_max_rpm;
    float    accel_rpm_s;
    float    pll_bw_hz;
    float    spd_lpf_hz;
    float    enc_lag_us;
    float    cal_current_a;
    float    iq_limit_a;
    float    vlim_v;
    uint32_t ocp_ma;
    float    cog_gain;
    uint8_t  fric_en;
    uint8_t  dt_en;
    uint16_t max_rpm;
    float    fric_ic_a;
    float    fric_bv_a_per_rpm;
    float    fric_vtrans_rpm;
    float    fric_rms_a;
    float    fric_bias_a;
    float    dt_comp_ns;
    float    dt_blend_a;
    float    dt_rs_meas_ohm;
    uint32_t abz_cpr;
    float    smo_gain_v;
    float    smo_i_start_a;
    float    smo_handoff_rpm;
    float    smo_pll_bw_hz;
    float    flux_gain;
    float    flux_i_start_a;
    float    flux_handoff_rpm;
    float    flux_pll_bw_hz;
    float    flux_gain_slow;
} foc_config_v4_t;

typedef struct {
    foc_config_v4_t cfg;
    uint8_t         enc_calibrated;
    int8_t          enc_dir;
    uint8_t         reserved[2];
    float           elec_zero;
    float           cal_err_deg;
} flash_axis_rec_v4_t;

typedef struct {
    uint32_t            magic;
    uint16_t            proto_ver;
    uint16_t            hw_rev;
    uint32_t            size;
    uint32_t            save_count;
    uint32_t            crc32;
    uint16_t            pwm_hz;
    uint16_t            deadtime_ns;
    flash_axis_rec_v4_t ax[2];
    can_proto_cfg_t     can;
} flash_blob_v4_t;

typedef struct {
    foc_config_v4_t cfg;
    float           fb_param[FOC_FB_USER_PARAM_COUNT];
} foc_config_v5_t;

typedef struct {
    foc_config_v5_t cfg;
    uint8_t         enc_calibrated;
    int8_t          enc_dir;
    uint8_t         reserved[2];
    float           elec_zero;
    float           cal_err_deg;
} flash_axis_rec_v5_t;

typedef struct {
    uint32_t            magic;
    uint16_t            proto_ver;
    uint16_t            hw_rev;
    uint32_t            size;
    uint32_t            save_count;
    uint32_t            crc32;
    uint16_t            pwm_hz;
    uint16_t            deadtime_ns;
    flash_axis_rec_v5_t ax[2];
    can_proto_cfg_t     can;
} flash_blob_v5_t;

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
    uint16_t         pwm_hz;       /* 0 = legacy default (BSP_PWM_DEFAULT_HZ) */
    uint16_t         deadtime_ns;  /* 0 = legacy default (BSP_DEADTIME_DEFAULT_NS) */
    flash_axis_rec_t ax[2];
    can_proto_cfg_t  can;
} flash_blob_t;

typedef struct {
    uint8_t valid;
    uint8_t ilc_passes;
    uint8_t reserved[2];
    float   rms_ma;
    float   peak_ma;
    float   fric_ma;
    float   lut[FOC_COG_BINS];
} flash_cog_axis_t;

typedef struct {
    uint32_t         magic;
    uint16_t         proto_ver;
    uint16_t         hw_rev;
    uint32_t         size;
    uint32_t         crc32;
    flash_cog_axis_t ax[2];
} flash_cog_blob_t;

/* Ensure 8-byte alignment for GD32F527 64-bit doubleword ECC programming */
typedef union {
    flash_blob_t blob;
    uint64_t     words[(sizeof(flash_blob_t) + 7U) / 8U];
} flash_aligned_t;

typedef union {
    flash_cog_blob_t blob;
    uint64_t         words[(sizeof(flash_cog_blob_t) + 7U) / 8U];
} flash_cog_aligned_t;

_Static_assert(sizeof(flash_aligned_t)     <= 4096U, "flash_aligned_t must fit in 4 KB Page 0");
_Static_assert(sizeof(flash_cog_aligned_t) <= 4096U, "flash_cog_aligned_t must fit in 4 KB Page 1");

static flash_aligned_t     g_stage;
static flash_cog_aligned_t g_cog_stage;
static uint32_t            g_save_count = 0U;
static flash_store_info_t  g_cached_info = { 0 };

static void refresh_cached_info(void);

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

static uint32_t erase_page(uint32_t page_addr)
{
    bsp_board_watchdog_feed();
    unlock_fmc();
    FMC_STAT = FMC_ERR_FLAGS;
    uint32_t err = wait_fmc_ready();
    if (err == 0U) {
        bsp_board_watchdog_feed();
        FMC_PEKEY = UNLOCK_PE_KEY;
        FMC_PECFG = FMC_PECFG_PE_EN | page_addr;
        FMC_CTL  |= FMC_CTL_SER;
        FMC_CTL  |= FMC_CTL_START;
        err = wait_fmc_ready();
        FMC_PECFG &= ~FMC_PECFG_PE_EN;
        FMC_CTL   &= ~FMC_CTL_SER;
    }
    lock_fmc();
    bsp_board_watchdog_feed();
    return err;
}

static uint32_t program_page(uint32_t page_addr, const void *src, uint32_t byte_len)
{
    uint32_t err = erase_page(page_addr);
    if (err != 0U) { return err; }

    unlock_fmc();
    FMC_STAT = FMC_ERR_FLAGS;
    const uint32_t *words  = (const uint32_t *)src;
    const uint32_t n_words = byte_len / 4U;

    for (uint32_t i = 0U; i < n_words; i += 2U) {
        FMC_CTL |= (FMC_CTL_DWPGE | FMC_CTL_PG);
        REG32(page_addr + i * 4U)        = words[i];
        REG32(page_addr + (i + 1U) * 4U) = words[i + 1U];
        __DSB();
        err = wait_fmc_ready();
        FMC_CTL &= ~(FMC_CTL_PG | FMC_CTL_DWPGE);
        if (err != 0U) { break; }
    }
    lock_fmc();

    if ((err == 0U) && (memcmp((const void *)(uintptr_t)page_addr, src, byte_len) != 0)) {
        err = 0xFEU;
    }
    return err;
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

static bool validate_flash_blob_v5(const flash_blob_v5_t *fb)
{
    if ((fb->magic != FLASH_STORE_MAGIC_V5) ||
        (fb->proto_ver != CMFOC_PROTO_VER_U16) ||
        (fb->size != sizeof(flash_blob_v5_t))) {
        return false;
    }
    const uint32_t payload_offset = (uint32_t)((uintptr_t)&fb->ax[0] - (uintptr_t)fb);
    const uint32_t payload_len    = (uint32_t)sizeof(flash_blob_v5_t) - payload_offset;
    const uint32_t expected       = calc_crc32((const uint8_t *)&fb->ax[0], payload_len);
    return (expected == fb->crc32);
}

static bool validate_flash_blob_v4(const flash_blob_v4_t *fb)
{
    if ((fb->magic != FLASH_STORE_MAGIC_V4) ||
        (fb->proto_ver != CMFOC_PROTO_VER_U16) ||
        (fb->size != sizeof(flash_blob_v4_t))) {
        return false;
    }
    const uint32_t payload_offset = (uint32_t)((uintptr_t)&fb->ax[0] - (uintptr_t)fb);
    const uint32_t payload_len    = (uint32_t)sizeof(flash_blob_v4_t) - payload_offset;
    const uint32_t expected       = calc_crc32((const uint8_t *)&fb->ax[0], payload_len);
    return (expected == fb->crc32);
}

static bool validate_flash_blob_v3(const flash_blob_v3_t *fb)
{
    if ((fb->magic != FLASH_STORE_MAGIC_V3) ||
        (fb->proto_ver != CMFOC_PROTO_VER_U16) ||
        (fb->size != sizeof(flash_blob_v3_t))) {
        return false;
    }
    const uint32_t payload_offset = (uint32_t)((uintptr_t)&fb->ax[0] - (uintptr_t)fb);
    const uint32_t payload_len    = (uint32_t)sizeof(flash_blob_v3_t) - payload_offset;
    const uint32_t expected       = calc_crc32((const uint8_t *)&fb->ax[0], payload_len);
    return (expected == fb->crc32);
}

static bool validate_flash_blob_v2(const flash_blob_v2_t *fb)
{
    if ((fb->magic != FLASH_STORE_MAGIC_V2) ||
        (fb->proto_ver != CMFOC_PROTO_VER_U16) ||
        (fb->size != sizeof(flash_blob_v2_t))) {
        return false;
    }
    const uint32_t payload_offset = (uint32_t)((uintptr_t)&fb->ax[0] - (uintptr_t)fb);
    const uint32_t payload_len    = (uint32_t)sizeof(flash_blob_v2_t) - payload_offset;
    const uint32_t expected       = calc_crc32((const uint8_t *)&fb->ax[0], payload_len);
    return (expected == fb->crc32);
}

static bool validate_cog_blob(const flash_cog_blob_t *cb)
{
    if ((cb->magic != FLASH_COG_MAGIC) ||
        (cb->proto_ver != CMFOC_PROTO_VER_U16) ||
        (cb->size != sizeof(flash_cog_blob_t))) {
        return false;
    }
    const uint32_t payload_offset = (uint32_t)((uintptr_t)&cb->ax[0] - (uintptr_t)cb);
    const uint32_t payload_len    = (uint32_t)sizeof(flash_cog_blob_t) - payload_offset;
    const uint32_t expected       = calc_crc32((const uint8_t *)&cb->ax[0], payload_len);
    return (expected == cb->crc32);
}

static void apply_axis_record(const flash_axis_rec_t *r, foc_axis_t *ax, volatile axis_telem_t *t)
{
    if ((r->cfg.pole_pairs >= 1U) && (r->cfg.pole_pairs <= 64U) &&
        (r->cfg.rs_ohm > 0.01f) && (r->cfg.ls_h > 1e-6f)) {
        ax->cfg = r->cfg;
        if (!sensor_type_supported_now(ax->cfg.sensor_type)) {
            ax->cfg.sensor_type = (uint8_t)SENSOR_AS5600_I2C;
        }
        if (!isfinite(ax->cfg.cog_gain) || (ax->cfg.cog_gain < 0.0f) || (ax->cfg.cog_gain > 1.5f)) {
            ax->cfg.cog_gain = FOC_DEF_COG_GAIN;
        }
        if (!isfinite(ax->cfg.fric_vtrans_rpm) || (ax->cfg.fric_vtrans_rpm < 1.0f)) {
            ax->cfg.fric_vtrans_rpm = FOC_DEF_FRIC_VTRANS_RPM;
        }
        if (!isfinite(ax->cfg.dt_blend_a) || (ax->cfg.dt_blend_a < 0.005f)) {
            ax->cfg.dt_blend_a = FOC_DEF_DT_BLEND_A;
        }
        if ((ax->cfg.abz_cpr < 64U) || (ax->cfg.abz_cpr > 65536U)) {
            ax->cfg.abz_cpr = FOC_DEF_ABZ_CPR;
        }
        if (!isfinite(ax->cfg.smo_gain_v) || (ax->cfg.smo_gain_v < 0.8f) || (ax->cfg.smo_gain_v > 24.0f)) {
            ax->cfg.smo_gain_v = FOC_DEF_SMO_GAIN_V;
        }
        if (!isfinite(ax->cfg.smo_i_start_a) || (ax->cfg.smo_i_start_a < 0.10f) || (ax->cfg.smo_i_start_a > BSP_HP_HARD_CAL_A)) {
            ax->cfg.smo_i_start_a = FOC_DEF_SMO_ISTART_A;
        }
        if (!isfinite(ax->cfg.smo_handoff_rpm) || (ax->cfg.smo_handoff_rpm < 60.0f) || (ax->cfg.smo_handoff_rpm > 1500.0f)) {
            ax->cfg.smo_handoff_rpm = FOC_DEF_SMO_HANDOFF_RPM;
        }
        if (!isfinite(ax->cfg.smo_pll_bw_hz) || (ax->cfg.smo_pll_bw_hz < 10.0f) || (ax->cfg.smo_pll_bw_hz > 200.0f)) {
            ax->cfg.smo_pll_bw_hz = FOC_DEF_SMO_PLL_BW_HZ;
        }
        if (!isfinite(ax->cfg.flux_gain) || (ax->cfg.flux_gain < 0.10f) || (ax->cfg.flux_gain > 10.0f)) {
            ax->cfg.flux_gain = FOC_DEF_FLUX_GAIN;
        }
        if (!isfinite(ax->cfg.flux_i_start_a) || (ax->cfg.flux_i_start_a < 0.10f) || (ax->cfg.flux_i_start_a > BSP_HP_HARD_CAL_A)) {
            ax->cfg.flux_i_start_a = FOC_DEF_FLUX_ISTART_A;
        }
        if (!isfinite(ax->cfg.flux_handoff_rpm) || (ax->cfg.flux_handoff_rpm < 30.0f) || (ax->cfg.flux_handoff_rpm > 1500.0f)) {
            ax->cfg.flux_handoff_rpm = FOC_DEF_FLUX_HANDOFF_RPM;
        }
        if (!isfinite(ax->cfg.flux_pll_bw_hz) || (ax->cfg.flux_pll_bw_hz < 10.0f) || (ax->cfg.flux_pll_bw_hz > 300.0f)) {
            ax->cfg.flux_pll_bw_hz = FOC_DEF_FLUX_PLL_BW_HZ;
        }
        if (!isfinite(ax->cfg.flux_gain_slow) || (ax->cfg.flux_gain_slow < 0.05f) || (ax->cfg.flux_gain_slow > 1.0f)) {
            ax->cfg.flux_gain_slow = FOC_DEF_FLUX_GAIN_SLOW;
        }
        if (!isfinite(ax->cfg.ss_gain) || (ax->cfg.ss_gain < 0.10f) || (ax->cfg.ss_gain > 10.0f)) {
            ax->cfg.ss_gain = FOC_DEF_SS_GAIN;
        }
        if (!isfinite(ax->cfg.ss_i_start_a) || (ax->cfg.ss_i_start_a < 0.10f) || (ax->cfg.ss_i_start_a > BSP_HP_HARD_CAL_A)) {
            ax->cfg.ss_i_start_a = FOC_DEF_SS_ISTART_A;
        }
        if (!isfinite(ax->cfg.ss_handoff_rpm) || (ax->cfg.ss_handoff_rpm < 60.0f) || (ax->cfg.ss_handoff_rpm > 3000.0f)) {
            ax->cfg.ss_handoff_rpm = FOC_DEF_SS_HANDOFF_RPM;
        }
        if (!isfinite(ax->cfg.ss_adv_deg) || (ax->cfg.ss_adv_deg < 0.0f) || (ax->cfg.ss_adv_deg > 25.0f)) {
            ax->cfg.ss_adv_deg = FOC_DEF_SS_ADV_DEG;
        }
        if (!isfinite(ax->cfg.ss_pll_bw_hz) || (ax->cfg.ss_pll_bw_hz < 15.0f) || (ax->cfg.ss_pll_bw_hz > 350.0f)) {
            ax->cfg.ss_pll_bw_hz = FOC_DEF_SS_PLL_BW_HZ;
        }
        if (!isfinite(ax->cfg.ss_spd_scale) || (ax->cfg.ss_spd_scale < 0.05f) || (ax->cfg.ss_spd_scale > 2.00f)) {
            ax->cfg.ss_spd_scale = FOC_DEF_SS_SPD_SCALE;
        }
        if ((ax->cfg.ss_ramp_ms < 150U) || (ax->cfg.ss_ramp_ms > 3000U)) {
            ax->cfg.ss_ramp_ms = FOC_DEF_SS_RAMP_MS;
        }
        if (ax->cfg.ss_mod_mode > 1U) {
            ax->cfg.ss_mod_mode = FOC_DEF_SS_MOD_MODE;
        }
        if (!foc_fb_validate_params(ax->cfg.sensor_type, ax->cfg.fb_param)) {
            foc_fb_apply_default_params(ax->cfg.sensor_type, ax->cfg.fb_param);
        }
    }
    if (r->enc_calibrated && ((r->enc_dir == 1) || (r->enc_dir == -1))) {
        /* Incremental encoders (e.g. ABZ) lose mechanical origin on MCU reset; keep dir but require fresh ALIGN/CAL */
        const bool is_incremental = sensor_type_is_incremental(ax->cfg.sensor_type);
        ax->obs.calibrated  = is_incremental ? 0U : 1U;
        ax->obs.dir         = r->enc_dir;
        ax->obs.elec_zero   = is_incremental ? 0.0f : r->elec_zero;
        ax->obs.cal_err_deg = is_incremental ? 0.0f : r->cal_err_deg;
        ax->fast.calibrated = ax->obs.calibrated;
        ax->fast.dir        = r->enc_dir;
        ax->fast.elec_zero  = ax->obs.elec_zero;
        t->enc_cal          = ax->obs.calibrated;
        t->enc_dir          = r->enc_dir;
        t->enc_zero_mrad    = (int32_t)(ax->obs.elec_zero * 1000.0f + 0.5f);
        t->cal_err_cdeg     = (int32_t)(ax->obs.cal_err_deg * 100.0f + 0.5f);
    }
}

static void apply_cog_record(const flash_cog_axis_t *c, foc_axis_t *ax, volatile axis_telem_t *t)
{
    if (!c->valid) { return; }
    for (unsigned i = 0U; i < FOC_COG_BINS; ++i) {
        if (!isfinite(c->lut[i]) || (fabsf(c->lut[i]) > 0.5f)) {
            return;
        }
    }
    memcpy(ax->cog.lut, c->lut, sizeof(ax->cog.lut));
    ax->cog.valid      = 1U;
    ax->cog.ilc_passes = c->ilc_passes;
    ax->cog.rms_ma     = c->rms_ma;
    ax->cog.peak_ma    = c->peak_ma;
    ax->cog.fric_ma    = c->fric_ma;
    foc_cog_sync_telem(ax, t);
}

bool flash_store_load(foc_axis_t *ax0, volatile axis_telem_t *t0,
                      foc_axis_t *ax1, volatile axis_telem_t *t1,
                      can_proto_cfg_t *can_cfg, flash_board_cfg_t *board_cfg)
{
    if (board_cfg != NULL) {
        board_cfg->pwm_hz      = (uint16_t)BSP_PWM_DEFAULT_HZ;
        board_cfg->deadtime_ns = (uint16_t)BSP_DEADTIME_DEFAULT_NS;
    }
    refresh_cached_info();
    const flash_blob_t    *fb  = (const flash_blob_t *)(uintptr_t)FLASH_STORE_CFG_ADDR;
    const flash_blob_v5_t *fb5 = (const flash_blob_v5_t *)(uintptr_t)FLASH_STORE_CFG_ADDR;
    const flash_blob_v4_t *fb4 = (const flash_blob_v4_t *)(uintptr_t)FLASH_STORE_CFG_ADDR;
    const flash_blob_v3_t *fb3 = (const flash_blob_v3_t *)(uintptr_t)FLASH_STORE_CFG_ADDR;
    const flash_blob_v2_t *fb2 = (const flash_blob_v2_t *)(uintptr_t)FLASH_STORE_CFG_ADDR;
    if (!g_cached_info.valid) {
        return false;
    }
    if (fb->magic == FLASH_STORE_MAGIC) {
        g_save_count = fb->save_count;
        apply_axis_record(&fb->ax[0], ax0, t0);
        apply_axis_record(&fb->ax[1], ax1, t1);
        if (can_cfg != NULL) {
            *can_cfg = fb->can;
        }
        if (board_cfg != NULL) {
            if ((fb->pwm_hz >= BSP_PWM_MIN_HZ) && (fb->pwm_hz <= BSP_PWM_MAX_HZ)) {
                board_cfg->pwm_hz = fb->pwm_hz;
            }
            if ((fb->deadtime_ns >= BSP_DEADTIME_MIN_NS) && (fb->deadtime_ns <= BSP_DEADTIME_MAX_NS)) {
                board_cfg->deadtime_ns = fb->deadtime_ns;
            }
        }
    } else if (fb5->magic == FLASH_STORE_MAGIC_V5) {
        /* Seamless migration from Phase 6 ("CMF5") Bank 1 Page 0 */
        g_save_count = fb5->save_count;
        flash_axis_rec_t tmp[2];
        for (unsigned i = 0U; i < 2U; ++i) {
            memset(&tmp[i], 0, sizeof(tmp[i]));
            foc_config_set_defaults(&tmp[i].cfg);
            memcpy(&tmp[i].cfg, &fb5->ax[i].cfg, sizeof(foc_config_v5_t));
            tmp[i].enc_calibrated = fb5->ax[i].enc_calibrated;
            tmp[i].enc_dir        = fb5->ax[i].enc_dir;
            tmp[i].elec_zero      = fb5->ax[i].elec_zero;
            tmp[i].cal_err_deg    = fb5->ax[i].cal_err_deg;
        }
        apply_axis_record(&tmp[0], ax0, t0);
        apply_axis_record(&tmp[1], ax1, t1);
        if (can_cfg != NULL) {
            *can_cfg = fb5->can;
        }
        if (board_cfg != NULL) {
            if ((fb5->pwm_hz >= BSP_PWM_MIN_HZ) && (fb5->pwm_hz <= BSP_PWM_MAX_HZ)) {
                board_cfg->pwm_hz = fb5->pwm_hz;
            }
            if ((fb5->deadtime_ns >= BSP_DEADTIME_MIN_NS) && (fb5->deadtime_ns <= BSP_DEADTIME_MAX_NS)) {
                board_cfg->deadtime_ns = fb5->deadtime_ns;
            }
        }
    } else if (fb4->magic == FLASH_STORE_MAGIC_V4) {
        /* Seamless migration from Phase 5 ("CMF4") Bank 1 Page 0 */
        g_save_count = fb4->save_count;
        flash_axis_rec_t tmp[2];
        for (unsigned i = 0U; i < 2U; ++i) {
            memset(&tmp[i], 0, sizeof(tmp[i]));
            foc_config_set_defaults(&tmp[i].cfg);
            memcpy(&tmp[i].cfg, &fb4->ax[i].cfg, sizeof(foc_config_v4_t));
            tmp[i].enc_calibrated = fb4->ax[i].enc_calibrated;
            tmp[i].enc_dir        = fb4->ax[i].enc_dir;
            tmp[i].elec_zero      = fb4->ax[i].elec_zero;
            tmp[i].cal_err_deg    = fb4->ax[i].cal_err_deg;
        }
        apply_axis_record(&tmp[0], ax0, t0);
        apply_axis_record(&tmp[1], ax1, t1);
        if (can_cfg != NULL) {
            *can_cfg = fb4->can;
        }
        if (board_cfg != NULL) {
            if ((fb4->pwm_hz >= BSP_PWM_MIN_HZ) && (fb4->pwm_hz <= BSP_PWM_MAX_HZ)) {
                board_cfg->pwm_hz = fb4->pwm_hz;
            }
            if ((fb4->deadtime_ns >= BSP_DEADTIME_MIN_NS) && (fb4->deadtime_ns <= BSP_DEADTIME_MAX_NS)) {
                board_cfg->deadtime_ns = fb4->deadtime_ns;
            }
        }
    } else if (fb3->magic == FLASH_STORE_MAGIC_V3) {
        /* Seamless migration from Phase 4 ("CMF3") Bank 1 Page 0 */
        g_save_count = fb3->save_count;
        flash_axis_rec_t tmp[2];
        for (unsigned i = 0U; i < 2U; ++i) {
            memset(&tmp[i], 0, sizeof(tmp[i]));
            foc_config_set_defaults(&tmp[i].cfg);
            memcpy(&tmp[i].cfg, &fb3->ax[i].cfg, sizeof(foc_config_v3_t));
            tmp[i].enc_calibrated = fb3->ax[i].enc_calibrated;
            tmp[i].enc_dir        = fb3->ax[i].enc_dir;
            tmp[i].elec_zero      = fb3->ax[i].elec_zero;
            tmp[i].cal_err_deg    = fb3->ax[i].cal_err_deg;
        }
        apply_axis_record(&tmp[0], ax0, t0);
        apply_axis_record(&tmp[1], ax1, t1);
        if (can_cfg != NULL) {
            *can_cfg = fb3->can;
        }
        if (board_cfg != NULL) {
            if ((fb3->pwm_hz >= BSP_PWM_MIN_HZ) && (fb3->pwm_hz <= BSP_PWM_MAX_HZ)) {
                board_cfg->pwm_hz = fb3->pwm_hz;
            }
            if ((fb3->deadtime_ns >= BSP_DEADTIME_MIN_NS) && (fb3->deadtime_ns <= BSP_DEADTIME_MAX_NS)) {
                board_cfg->deadtime_ns = fb3->deadtime_ns;
            }
        }
    } else {
        /* Seamless migration from Phase 3 ("CMF2") Bank 1 Page 0 */
        g_save_count = fb2->save_count;
        flash_axis_rec_t tmp[2];
        for (unsigned i = 0U; i < 2U; ++i) {
            memset(&tmp[i], 0, sizeof(tmp[i]));
            foc_config_set_defaults(&tmp[i].cfg);
            memcpy(&tmp[i].cfg, &fb2->ax[i].cfg, sizeof(foc_config_v2_t));
            tmp[i].enc_calibrated = fb2->ax[i].enc_calibrated;
            tmp[i].enc_dir        = fb2->ax[i].enc_dir;
            tmp[i].elec_zero      = fb2->ax[i].elec_zero;
            tmp[i].cal_err_deg    = fb2->ax[i].cal_err_deg;
        }
        apply_axis_record(&tmp[0], ax0, t0);
        apply_axis_record(&tmp[1], ax1, t1);
        if (can_cfg != NULL) {
            *can_cfg = fb2->can;
        }
    }

    /* Optional Bank 1 Page 1 Anti-Cogging LUTs */
    if (g_cached_info.cog_valid) {
        const flash_cog_blob_t *cb = (const flash_cog_blob_t *)(uintptr_t)FLASH_STORE_COG_ADDR;
        apply_cog_record(&cb->ax[0], ax0, t0);
        apply_cog_record(&cb->ax[1], ax1, t1);
    }
    return true;
}

bool flash_store_erase(uint32_t *err_out)
{
    uint32_t err = erase_page(FLASH_STORE_CFG_ADDR);
    if (err == 0U) {
        err = erase_page(FLASH_STORE_COG_ADDR);
    }
    refresh_cached_info();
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

static void capture_cog(const foc_axis_t *ax, flash_cog_axis_t *c)
{
    memset(c, 0, sizeof(*c));
    if (!ax->cog.valid) { return; }
    c->valid      = 1U;
    c->ilc_passes = ax->cog.ilc_passes;
    c->rms_ma     = ax->cog.rms_ma;
    c->peak_ma    = ax->cog.peak_ma;
    c->fric_ma    = ax->cog.fric_ma;
    memcpy(c->lut, ax->cog.lut, sizeof(c->lut));
}

bool flash_store_save(const foc_axis_t *ax0, const foc_axis_t *ax1,
                      const can_proto_cfg_t *can_cfg, const flash_board_cfg_t *board_cfg,
                      uint32_t *err_out)
{
    memset(&g_stage, 0, sizeof(g_stage));
    g_stage.blob.magic       = FLASH_STORE_MAGIC;
    g_stage.blob.proto_ver   = CMFOC_PROTO_VER_U16;
    g_stage.blob.hw_rev      = (uint16_t)CMFOC_HW_REV_CODE;
    g_stage.blob.size        = sizeof(flash_blob_t);
    g_stage.blob.save_count  = ++g_save_count;
    g_stage.blob.pwm_hz      = (board_cfg != NULL) ? board_cfg->pwm_hz      : (uint16_t)BSP_PWM_DEFAULT_HZ;
    g_stage.blob.deadtime_ns = (board_cfg != NULL) ? board_cfg->deadtime_ns : (uint16_t)BSP_DEADTIME_DEFAULT_NS;
    capture_axis(ax0, &g_stage.blob.ax[0]);
    capture_axis(ax1, &g_stage.blob.ax[1]);
    if (can_cfg != NULL) {
        g_stage.blob.can = *can_cfg;
    }
    const uint32_t payload_offset = (uint32_t)((uintptr_t)&g_stage.blob.ax[0] - (uintptr_t)&g_stage.blob);
    const uint32_t payload_len    = (uint32_t)sizeof(flash_blob_t) - payload_offset;
    g_stage.blob.crc32 = calc_crc32((const uint8_t *)&g_stage.blob.ax[0], payload_len);

    uint32_t err = program_page(FLASH_STORE_CFG_ADDR, &g_stage, sizeof(g_stage));
    if (err == 0U) {
        if (ax0->cog.valid || ax1->cog.valid) {
            memset(&g_cog_stage, 0, sizeof(g_cog_stage));
            g_cog_stage.blob.magic     = FLASH_COG_MAGIC;
            g_cog_stage.blob.proto_ver = CMFOC_PROTO_VER_U16;
            g_cog_stage.blob.hw_rev    = (uint16_t)CMFOC_HW_REV_CODE;
            g_cog_stage.blob.size      = sizeof(flash_cog_blob_t);
            capture_cog(ax0, &g_cog_stage.blob.ax[0]);
            capture_cog(ax1, &g_cog_stage.blob.ax[1]);
            const uint32_t cog_off = (uint32_t)((uintptr_t)&g_cog_stage.blob.ax[0] - (uintptr_t)&g_cog_stage.blob);
            const uint32_t cog_len = (uint32_t)sizeof(flash_cog_blob_t) - cog_off;
            g_cog_stage.blob.crc32 = calc_crc32((const uint8_t *)&g_cog_stage.blob.ax[0], cog_len);
            err = program_page(FLASH_STORE_COG_ADDR, &g_cog_stage, sizeof(g_cog_stage));
        } else {
            /* Keep Page 1 clean if user cleared both LUTs and saved */
            err = erase_page(FLASH_STORE_COG_ADDR);
        }
    }

    refresh_cached_info();
    if (err_out != NULL) { *err_out = err; }
    return (err == 0U);
}

static void refresh_cached_info(void)
{
    const flash_blob_t     *fb  = (const flash_blob_t *)(uintptr_t)FLASH_STORE_CFG_ADDR;
    const flash_blob_v5_t  *fb5 = (const flash_blob_v5_t *)(uintptr_t)FLASH_STORE_CFG_ADDR;
    const flash_blob_v4_t  *fb4 = (const flash_blob_v4_t *)(uintptr_t)FLASH_STORE_CFG_ADDR;
    const flash_blob_v3_t  *fb3 = (const flash_blob_v3_t *)(uintptr_t)FLASH_STORE_CFG_ADDR;
    const flash_blob_v2_t  *fb2 = (const flash_blob_v2_t *)(uintptr_t)FLASH_STORE_CFG_ADDR;
    const flash_cog_blob_t *cb  = (const flash_cog_blob_t *)(uintptr_t)FLASH_STORE_COG_ADDR;
    const bool v6_ok = validate_flash_blob(fb);
    const bool v5_ok = (!v6_ok) && validate_flash_blob_v5(fb5);
    const bool v4_ok = (!v6_ok) && (!v5_ok) && validate_flash_blob_v4(fb4);
    const bool v3_ok = (!v6_ok) && (!v5_ok) && (!v4_ok) && validate_flash_blob_v3(fb3);
    const bool v2_ok = (!v6_ok) && (!v5_ok) && (!v4_ok) && (!v3_ok) && validate_flash_blob_v2(fb2);
    g_cached_info.valid      = v6_ok || v5_ok || v4_ok || v3_ok || v2_ok;
    g_cached_info.cog_valid  = validate_cog_blob(cb);
    g_cached_info.magic      = fb->magic;
    g_cached_info.proto_ver  = fb->proto_ver;
    g_cached_info.hw_rev     = fb->hw_rev;
    g_cached_info.save_count = v6_ok ? fb->save_count
                             : (v5_ok ? fb5->save_count
                             : (v4_ok ? fb4->save_count
                             : (v3_ok ? fb3->save_count
                             : (v2_ok ? fb2->save_count : 0U))));
}

void flash_store_get_info(flash_store_info_t *out)
{
    if (out == NULL) { return; }
    *out = g_cached_info;
}
