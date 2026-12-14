#ifndef FLASH_STORE_H
#define FLASH_STORE_H

#include <stdbool.h>
#include <stdint.h>

#include "foc_axis.h"
#include "proto_can.h"

/* GD32F527 Bank 1 (completely isolated from Bank 0 firmware):
 *   Page 0 (0x08200000, 4 KB): Axis config, ALIGN calibration, friction/deadtime, CAN cfg
 *   Page 1 (0x08201000, 4 KB): 2x 256-bin Anti-Cogging ILC LUTs
 * Uses 64-bit ECC-safe doubleword programming + CRC32 verification. */
#define FLASH_STORE_CFG_ADDR    0x08200000U
#define FLASH_STORE_COG_ADDR    0x08201000U

typedef struct {
    bool     valid;
    bool     cog_valid;
    uint32_t magic;
    uint16_t proto_ver;
    uint16_t hw_rev;
    uint32_t save_count;
} flash_store_info_t;

typedef struct {
    uint16_t pwm_hz;
    uint16_t deadtime_ns;
} flash_board_cfg_t;

bool flash_store_load(foc_axis_t *ax0, volatile axis_telem_t *t0,
                      foc_axis_t *ax1, volatile axis_telem_t *t1,
                      can_proto_cfg_t *can_cfg, flash_board_cfg_t *board_cfg);

bool flash_store_save(const foc_axis_t *ax0, const foc_axis_t *ax1,
                      const can_proto_cfg_t *can_cfg, const flash_board_cfg_t *board_cfg,
                      uint32_t *err_out);

bool flash_store_erase(uint32_t *err_out);

void flash_store_get_info(flash_store_info_t *out);

#endif /* FLASH_STORE_H */
