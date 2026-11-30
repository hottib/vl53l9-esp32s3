/*
 * SPDX-FileCopyrightText: 2026 LUMI Systems GmbH
 * SPDX-License-Identifier: LicenseRef-LUMI-Proprietary
 */

/* BMP580 / BMP581 register map (private to the component). */

#pragma once

#define BMP580_REG_CHIP_ID          0x01U
#define BMP580_REG_REV_ID           0x02U
#define BMP580_REG_INT_CONFIG       0x14U
#define BMP580_REG_INT_SOURCE       0x15U
#define BMP580_REG_TEMP_DATA_XLSB   0x1DU   /* 0x1D..0x1F temperature, 0x20..0x22 pressure */
#define BMP580_REG_INT_STATUS       0x27U   /* clear-on-read */
#define BMP580_REG_STATUS           0x28U
#define BMP580_REG_DSP_CONFIG       0x30U
#define BMP580_REG_DSP_IIR          0x31U
#define BMP580_REG_OSR_CONFIG       0x36U
#define BMP580_REG_ODR_CONFIG       0x37U
#define BMP580_REG_OSR_EFF          0x38U
#define BMP580_REG_CMD              0x7EU

#define BMP580_CMD_SOFT_RESET       0xB6U

/* INT_CONFIG (0x14) */
#define BMP580_INT_CFG_LATCHED      (1U << 0)   /* 0 = pulsed */
#define BMP580_INT_CFG_ACTIVE_HIGH  (1U << 1)
#define BMP580_INT_CFG_OPEN_DRAIN   (1U << 2)
#define BMP580_INT_CFG_EN           (1U << 3)
#define BMP580_INT_CFG_MSK          0x0FU

/* INT_SOURCE (0x15) / INT_STATUS (0x27) */
#define BMP580_INT_DRDY             (1U << 0)
#define BMP580_INT_STATUS_POR       (1U << 4)   /* INT_STATUS only */

/* STATUS (0x28) */
#define BMP580_STATUS_NVM_RDY       (1U << 1)
#define BMP580_STATUS_NVM_ERR       (1U << 2)

/* DSP_CONFIG (0x30) */
#define BMP580_DSP_IIR_FLUSH_FORCED (1U << 2)
#define BMP580_DSP_SHDW_SEL_IIR_T   (1U << 3)
#define BMP580_DSP_SHDW_SEL_IIR_P   (1U << 5)
#define BMP580_DSP_MSK              (BMP580_DSP_IIR_FLUSH_FORCED | BMP580_DSP_SHDW_SEL_IIR_T | \
                                     BMP580_DSP_SHDW_SEL_IIR_P)

/* DSP_IIR (0x31) */
#define BMP580_IIR_T_POS            0U
#define BMP580_IIR_P_POS            3U
#define BMP580_IIR_MSK              0x3FU

/* OSR_CONFIG (0x36) */
#define BMP580_OSR_T_POS            0U
#define BMP580_OSR_P_POS            3U
#define BMP580_OSR_PRESS_EN         (1U << 6)
#define BMP580_OSR_MSK              0x7FU

/* ODR_CONFIG (0x37) */
#define BMP580_PWR_MODE_MSK         0x03U
#define BMP580_ODR_POS              2U
#define BMP580_ODR_MSK              (0x1FU << BMP580_ODR_POS)
#define BMP580_DEEP_DIS             (1U << 7)   /* 1 = deep standby disabled */

/* OSR_EFF (0x38) */
#define BMP580_OSR_EFF_ODR_VALID    (1U << 7)

/* Timing */
#define BMP580_SOFT_RESET_MS        2U
#define BMP580_STANDBY_MS           3U          /* datasheet: 2.5 ms */
