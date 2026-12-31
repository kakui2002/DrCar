/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Provenance: Clean-room pure-C11 MCP2518FD driver written from scratch by
 *             郭知秋, Grok Bot per Microchip MCP2518FD Datasheet (DS20006027B)
 *             and MCP25XXFD Family Reference Manual (DS20005678).
 *
 * Board V2.2 hardware:
 *   - U22 = MCP2518FDT-E/QBB, 40 MHz crystal Y1, CLKO/GPIO0/GPIO1 NC
 *   - Shared SPI2 (MOSI=IO11, SCK=IO12, MISO=IO13), CS=IO6, INT=IO7 (active LOW, RTC_GPIO7)
 *   - SPI mode 0, SCK = 16 MHz (80 MHz / 5 <= 0.85 * 40 MHz / 2 = 17 MHz)
 */

#ifndef OPENDIAG_DRV_MCP2518FD_H
#define OPENDIAG_DRV_MCP2518FD_H

#include "esp_err.h"
#include "drv_twai.h"
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

/* --- SPI Instruction Opcodes (bits 15..12 of 16-bit big-endian command) --- */
#define MCP_SPI_CMD_RESET       0x0U
#define MCP_SPI_CMD_WRITE       0x2U
#define MCP_SPI_CMD_READ        0x3U
#define MCP_SPI_CMD_WRITE_CRC   0xAU
#define MCP_SPI_CMD_READ_CRC    0xBU
#define MCP_SPI_CMD_WRITE_SAFE  0xCU

/* --- MCP2518FD System SFR Addresses --- */
#define MCP_REG_OSC             0xE00U
#define MCP_REG_IOCON           0xE04U
#define MCP_REG_CRC             0xE08U
#define MCP_REG_ECCCON          0xE0CU
#define MCP_REG_ECCSTAT         0xE10U
#define MCP_REG_DEVID           0xE14U

/* --- CAN FD Controller SFR Addresses --- */
#define MCP_REG_C1CON           0x000U
#define MCP_REG_C1NBTCFG        0x004U
#define MCP_REG_C1DBTCFG        0x008U
#define MCP_REG_C1TDC           0x00CU
#define MCP_REG_C1TBC           0x010U
#define MCP_REG_C1TSCON         0x014U
#define MCP_REG_C1VEC           0x018U
#define MCP_REG_C1INT           0x01CU
#define MCP_REG_C1RXIF          0x020U
#define MCP_REG_C1TXIF          0x024U
#define MCP_REG_C1RXOVIF        0x028U
#define MCP_REG_C1TXATIF        0x02CU
#define MCP_REG_C1TREC          0x034U
#define MCP_REG_C1BDIAG0        0x038U
#define MCP_REG_C1BDIAG1        0x03CU

/* FIFO 1 (TX) and FIFO 2 (RX) */
#define MCP_TX_FIFO_CH          1U
#define MCP_RX_FIFO_CH          2U
#define MCP_REG_C1FIFOCON(ch)   (0x05CU + ((uint32_t)((ch) - 1U) * 12U))
#define MCP_REG_C1FIFOSTA(ch)   (0x060U + ((uint32_t)((ch) - 1U) * 12U))
#define MCP_REG_C1FIFOUA(ch)    (0x064U + ((uint32_t)((ch) - 1U) * 12U))

/* Acceptance Filters (0..31) */
#define MCP_REG_C1FLTCON(n)     (0x1D0U + ((uint32_t)(n) * 4U))
#define MCP_REG_C1FLTOBJ(k)     (0x1F0U + ((uint32_t)(k) * 8U))
#define MCP_REG_C1MASK(k)       (0x1F4U + ((uint32_t)(k) * 8U))

/* 2 KB Message RAM (0x400 .. 0xBFF) */
#define MCP_RAM_START           0x400U
#define MCP_RAM_SIZE            2048U

/* --- OSC Register Bits --- */
#define MCP_OSC_PLLEN           (1UL << 0)
#define MCP_OSC_OSCDIS          (1UL << 2)
#define MCP_OSC_LPMEN           (1UL << 3)
#define MCP_OSC_SCLKDIV         (1UL << 4)
#define MCP_OSC_CLKODIV_SHIFT   5U
#define MCP_OSC_CLKODIV_10      (3UL << 5)
#define MCP_OSC_PLLRDY          (1UL << 8)
#define MCP_OSC_OSCRDY          (1UL << 10)
#define MCP_OSC_SCLKRDY         (1UL << 12)

/* --- IOCON Register Bits --- */
#define MCP_IOCON_TRIS0         (1UL << 0)
#define MCP_IOCON_TRIS1         (1UL << 1)
#define MCP_IOCON_LAT0          (1UL << 8)
#define MCP_IOCON_LAT1          (1UL << 9)
#define MCP_IOCON_PM0           (1UL << 24)
#define MCP_IOCON_PM1           (1UL << 25)
#define MCP_IOCON_TXCANOD       (1UL << 28)
#define MCP_IOCON_SOF           (1UL << 29)
#define MCP_IOCON_INTOD         (1UL << 30)

/* --- ECCCON Bits --- */
#define MCP_ECCCON_ECCEN        (1UL << 0)

/* --- C1CON Bits & Operation Modes --- */
#define MCP_C1CON_ISOCRCEN      (1UL << 4)
#define MCP_C1CON_PXEDIS        (1UL << 5)
#define MCP_C1CON_WAKFIL        (1UL << 6)
#define MCP_C1CON_WFT_T11       (3UL << 8)
#define MCP_C1CON_STEF          (1UL << 18)
#define MCP_C1CON_TXQEN         (1UL << 19)
#define MCP_C1CON_OPMOD_SHIFT   21U
#define MCP_C1CON_OPMOD_MASK    (7UL << 21)
#define MCP_C1CON_REQOP_SHIFT   24U
#define MCP_C1CON_REQOP_MASK    (7UL << 24)
#define MCP_C1CON_ABAT          (1UL << 27)

typedef enum {
    MCP_MODE_NORMAL_FD    = 0U,
    MCP_MODE_SLEEP        = 1U,
    MCP_MODE_INT_LOOPBACK = 2U,
    MCP_MODE_LISTEN_ONLY  = 3U,
    MCP_MODE_CONFIG       = 4U,
    MCP_MODE_EXT_LOOPBACK = 5U,
    MCP_MODE_NORMAL_20    = 6U,
    MCP_MODE_RESTRICTED   = 7U,
} mcp_opmode_t;

/* --- C1INT Bits --- */
#define MCP_INT_TXIF            (1UL << 0)
#define MCP_INT_RXIF            (1UL << 1)
#define MCP_INT_MODIF           (1UL << 3)
#define MCP_INT_ECCIF           (1UL << 8)
#define MCP_INT_SPICRCIF        (1UL << 9)
#define MCP_INT_RXOVIF          (1UL << 11)
#define MCP_INT_SERRIF          (1UL << 12)
#define MCP_INT_CERRIF          (1UL << 13)
#define MCP_INT_WAKIF           (1UL << 14)
#define MCP_INT_IVMIF           (1UL << 15)
#define MCP_INT_TXIE            (1UL << 16)
#define MCP_INT_RXIE            (1UL << 17)
#define MCP_INT_RXOVIE          (1UL << 27)
#define MCP_INT_CERRIE          (1UL << 29)
#define MCP_INT_WAKIE           (1UL << 30)

/* --- C1TREC Bits --- */
#define MCP_TREC_REC_MASK       0x000000FFUL
#define MCP_TREC_TEC_SHIFT      8U
#define MCP_TREC_TEC_MASK       0x0000FF00UL
#define MCP_TREC_EWARN          (1UL << 16)
#define MCP_TREC_RXWARN         (1UL << 17)
#define MCP_TREC_TXWARN         (1UL << 18)
#define MCP_TREC_RXBP           (1UL << 19)
#define MCP_TREC_TXBP           (1UL << 20)
#define MCP_TREC_TXBO           (1UL << 21)

/* --- C1FIFOCON / C1FIFOSTA Bits --- */
#define MCP_FIFOCON_TFNRFNIE    (1UL << 0)
#define MCP_FIFOCON_RXOVIE      (1UL << 3)
#define MCP_FIFOCON_RXTSEN      (1UL << 5)
#define MCP_FIFOCON_TXEN        (1UL << 7)
#define MCP_FIFOCON_UINC        (1UL << 8)
#define MCP_FIFOCON_TXREQ       (1UL << 9)
#define MCP_FIFOCON_FRESET      (1UL << 10)
#define MCP_FIFOCON_TXPRI_SHIFT 16U
#define MCP_FIFOCON_TXAT_UNLIM  (3UL << 21)
#define MCP_FIFOCON_FSIZE_SHIFT 24U
#define MCP_FIFOCON_PLSIZE_SHIFT 29U
#define MCP_FIFOSTA_TFNRFNIF    (1UL << 0)
#define MCP_FIFOSTA_RXOVIF      (1UL << 3)

/* --- CAN FD Data Phase Bitrates --- */
typedef enum {
    DRV_MCP_DATA_BITRATE_NONE = 0,
    DRV_MCP_DATA_BITRATE_2M   = 2000000,
    DRV_MCP_DATA_BITRATE_5M   = 5000000,
} drv_mcp2518fd_data_bitrate_t;

typedef struct {
    uint8_t  brp;
    uint8_t  tseg1;
    uint8_t  tseg2;
    uint8_t  sjw;
    uint32_t reg_val;
} drv_mcp2518fd_timing_t;

typedef struct {
    uint32_t fltobj;
    uint32_t mask;
} drv_mcp2518fd_hw_filter_t;

typedef struct {
    uint8_t  tec;
    uint8_t  rec;
    bool     bus_off;
    bool     fd_enabled;
    uint32_t rx_overflows;
    uint32_t tx_count;
    uint32_t rx_count;
    uint32_t crc_errors;
    uint32_t bus_off_recoveries;
    uint32_t devid;
} drv_mcp2518fd_diag_t;

/* Pure calculation helpers (also directly unit-testable on host) */
uint16_t drv_mcp2518fd_crc16(const uint8_t *data, size_t len);
bool     drv_mcp2518fd_calc_nbt(drv_twai_bitrate_t bitrate, drv_mcp2518fd_timing_t *out);
bool     drv_mcp2518fd_calc_dbt(drv_mcp2518fd_data_bitrate_t data_br,
                                drv_mcp2518fd_timing_t *out, uint32_t *tdc_reg);
void     drv_mcp2518fd_map_twai_filter(const drv_twai_filter_t *twai_flt,
                                       drv_mcp2518fd_hw_filter_t *out_std,
                                       drv_mcp2518fd_hw_filter_t *out_ext,
                                       bool *out_dual);

/* Mode & diagnostics API */
esp_err_t drv_mcp2518fd_set_fd_mode(bool fd_enable, drv_mcp2518fd_data_bitrate_t data_br);
bool      drv_mcp2518fd_is_fd_mode(void);
esp_err_t drv_mcp2518fd_set_filter(uint8_t filter_idx, uint32_t id, uint32_t mask,
                                   bool extd, bool match_ide);
esp_err_t drv_mcp2518fd_get_diag(drv_mcp2518fd_diag_t *out_diag);
esp_err_t drv_mcp2518fd_enter_sleep(void);

#ifndef ESP_PLATFORM
/* Host-simulation SPI mock hook (compiled out on ESP32-S3 target) */
typedef esp_err_t (*drv_mcp_mock_spi_fn_t)(const uint8_t *tx, uint8_t *rx, size_t len, void *ctx);
void      drv_mcp2518fd_set_mock_spi(drv_mcp_mock_spi_fn_t fn, void *ctx);
esp_err_t drv_mcp2518fd_poll_rx_once(void);
#endif

#endif /* OPENDIAG_DRV_MCP2518FD_H */
