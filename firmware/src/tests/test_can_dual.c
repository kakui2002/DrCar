/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Host-simulation unit tests for OpenDIAG v0.6:
 *   - Register-level MCP2518FD mock (SPI CRC-16, reset, OSC, ECC/RAM init,
 *     bit timing, TDC, FIFO TX/RX, standard & extended IDs, filters, overflow,
 *     TEC/REC, Bus-Off recovery, Listen-Only, Sleep/Wake)
 *   - Simultaneous Dual-Bus CAN0 (TWAI) + CAN1 (MCP2518FD) manager & proto_manager
 * Authors: 郭知秋, Grok Bot.
 */

#include "mock_all.h"
#include "board_pins.h"
#include "drv_sr595.h"
#include "drv_twai.h"
#include "drv_mcp2518fd.h"
#include "can_backend.h"
#include "proto_manager.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

/* =========================================================================
 * Mock 74HC595, TWAI, Timer & GPIO
 * ========================================================================= */
static uint16_t s_sr_shadow = (uint16_t)((1U << SR_BIT_CAN0_S) | (1U << SR_BIT_CAN1_S));
static int64_t  s_fake_time_us = 100000;
static bool     s_twai_started = false;
static twai_message_t s_twai_tx_last;
static int      s_twai_tx_count = 0;
static twai_message_t s_twai_rx_q[8];
static int      s_twai_rx_head = 0, s_twai_rx_tail = 0;

esp_err_t drv_sr595_set_bit(uint8_t bit, bool level)
{
    uint16_t m = (uint16_t)(1U << bit);
    if (level) s_sr_shadow |= m;
    else       s_sr_shadow &= (uint16_t)~m;
    return ESP_OK;
}
esp_err_t drv_sr595_write_mask(uint16_t mask, uint16_t value)
{
    s_sr_shadow = (uint16_t)((s_sr_shadow & (uint16_t)~mask) | (value & mask));
    return ESP_OK;
}
bool drv_sr595_is_ready(void) { return true; }
uint16_t drv_sr595_get_shadow(void) { return s_sr_shadow; }

int64_t esp_timer_get_time(void) { s_fake_time_us += 100; return s_fake_time_us; }
void esp_rom_delay_us(uint32_t us) { (void)us; }

esp_err_t twai_driver_install(const twai_general_config_t *g, const twai_timing_config_t *t, const twai_filter_config_t *f)
{
    (void)g; (void)t; (void)f;
    assert(g->tx_io == PIN_CAN_TX && g->rx_io == PIN_CAN_RX);
    return ESP_OK;
}
esp_err_t twai_driver_uninstall(void) { s_twai_started = false; return ESP_OK; }
esp_err_t twai_start(void) { s_twai_started = true; return ESP_OK; }
esp_err_t twai_stop(void) { s_twai_started = false; return ESP_OK; }
esp_err_t twai_transmit(const twai_message_t *m, TickType_t to)
{
    (void)to;
    if (!s_twai_started) return ESP_ERR_INVALID_STATE;
    s_twai_tx_last = *m;
    s_twai_tx_count++;
    return ESP_OK;
}
esp_err_t twai_receive(twai_message_t *m, TickType_t to)
{
    (void)to;
    if (!s_twai_started || s_twai_rx_head == s_twai_rx_tail) return ESP_ERR_TIMEOUT;
    *m = s_twai_rx_q[s_twai_rx_tail];
    s_twai_rx_tail = (s_twai_rx_tail + 1) % 8;
    return ESP_OK;
}
esp_err_t twai_clear_receive_queue(void) { s_twai_rx_head = s_twai_rx_tail = 0; return ESP_OK; }

static void mock_twai_push_rx(uint32_t id, bool extd, uint8_t dlc, const uint8_t *data)
{
    twai_message_t m;
    memset(&m, 0, sizeof(m));
    m.identifier = id;
    m.extd = extd ? 1 : 0;
    m.data_length_code = dlc;
    memcpy(m.data, data, dlc);
    s_twai_rx_q[s_twai_rx_head] = m;
    s_twai_rx_head = (s_twai_rx_head + 1) % 8;
}

/* Stubs for K-Line & J1850 used by proto_manager.c */
esp_err_t drv_j1850_init(int mode) { (void)mode; return ESP_ERR_NOT_SUPPORTED; }
bool drv_j1850_is_ready(void) { return false; }
esp_err_t drv_j1850_set_mode(int mode) { (void)mode; return ESP_ERR_NOT_SUPPORTED; }
esp_err_t drv_kline_init(uint32_t baud) { (void)baud; return ESP_ERR_NOT_SUPPORTED; }
esp_err_t drv_j1850_send(const uint8_t *d, size_t n) { (void)d; (void)n; return ESP_ERR_NOT_SUPPORTED; }
esp_err_t drv_j1850_receive(uint8_t *d, size_t m, size_t *o, uint32_t t) { (void)d; (void)m; (void)o; (void)t; return ESP_ERR_TIMEOUT; }
od_err_t kwp_hw_init_5baud(uint8_t a, od_protocol_t *p, uint8_t *k1, uint8_t *k2) { (void)a; (void)p; (void)k1; (void)k2; return OD_ERR_NO_HW; }
od_err_t kwp_hw_init_fast(void) { return OD_ERR_NO_HW; }
od_err_t kwp_hw_exchange(od_protocol_t p, const uint8_t *q, size_t ql, uint8_t *r, size_t mr, size_t *rl, uint32_t t)
{ (void)p; (void)q; (void)ql; (void)r; (void)mr; (void)rl; (void)t; return OD_ERR_NO_HW; }

/* =========================================================================
 * Register-Level MCP2518FD Hardware Mock
 * ========================================================================= */
typedef struct {
    uint8_t  mem[0x1000];      /* 4 KB address space covering SFRs + 2 KB RAM */
    uint32_t reset_count;
    uint32_t tx_triggers;
    uint32_t rx_uinc_count;
    int      osc_ready_delay;  /* polls before OSCRDY goes 1; -1 = never ready */
    bool     block_mode_change;
    int      corrupt_crc_once; /* number of READ_CRC responses to corrupt */
    bool     tx_fifo_full;
    bool     ram_zeroed_ok;
    uint32_t tx_ua;
    uint32_t rx_ua;
} mcp_mock_t;

static mcp_mock_t s_mcp;

static uint32_t rd32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static void wr32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8) & 0xFFU);
    p[2] = (uint8_t)((v >> 16) & 0xFFU);
    p[3] = (uint8_t)((v >> 24) & 0xFFU);
}

static void mcp_mock_reset_hw(void)
{
    memset(s_mcp.mem, 0, sizeof(s_mcp.mem));
    /* Default power-on register state per DS20006027B */
    wr32(&s_mcp.mem[MCP_REG_DEVID], 0x00000001UL); /* ID=0, REV=1 */
    wr32(&s_mcp.mem[MCP_REG_C1CON], ((uint32_t)MCP_MODE_CONFIG << MCP_C1CON_OPMOD_SHIFT) |
                                    ((uint32_t)MCP_MODE_CONFIG << MCP_C1CON_REQOP_SHIFT));
    wr32(&s_mcp.mem[MCP_REG_C1FIFOSTA(MCP_TX_FIFO_CH)], MCP_FIFOSTA_TFNRFNIF); /* TX not full */
    s_mcp.tx_ua = 0x000U;
    s_mcp.rx_ua = 0x100U;
    wr32(&s_mcp.mem[MCP_REG_C1FIFOUA(MCP_TX_FIFO_CH)], s_mcp.tx_ua);
    wr32(&s_mcp.mem[MCP_REG_C1FIFOUA(MCP_RX_FIFO_CH)], s_mcp.rx_ua);
    /* Fill RAM with 0xAA so we can prove driver zero-inits all 2048 bytes */
    memset(&s_mcp.mem[MCP_RAM_START], 0xAA, MCP_RAM_SIZE);
}

static void mcp_mock_write_reg_effect(uint16_t addr, const uint8_t *data, size_t len)
{
    if (addr + len > sizeof(s_mcp.mem)) return;
    memcpy(&s_mcp.mem[addr], data, len);

    /* C1CON REQOP -> OPMOD update */
    if (addr <= MCP_REG_C1CON + 3U && addr + len > MCP_REG_C1CON) {
        if (!s_mcp.block_mode_change) {
            uint32_t c1 = rd32(&s_mcp.mem[MCP_REG_C1CON]);
            uint32_t req = (c1 & MCP_C1CON_REQOP_MASK) >> MCP_C1CON_REQOP_SHIFT;
            c1 = (c1 & ~MCP_C1CON_OPMOD_MASK) | (req << MCP_C1CON_OPMOD_SHIFT);
            wr32(&s_mcp.mem[MCP_REG_C1CON], c1);
        }
    }
    /* TX FIFO 1 UINC|TXREQ trigger (byte 1 of C1FIFOCON1) */
    if (addr == MCP_REG_C1FIFOCON(MCP_TX_FIFO_CH) + 1U && len == 1U && (data[0] & 0x03U) == 0x03U) {
        s_mcp.tx_triggers++;
    }
    /* RX FIFO 2 UINC (byte 1 of C1FIFOCON2) */
    if (addr == MCP_REG_C1FIFOCON(MCP_RX_FIFO_CH) + 1U && len == 1U && (data[0] & 0x01U) == 0x01U) {
        s_mcp.rx_uinc_count++;
        /* Clear RX-not-empty after popping 1 frame */
        uint32_t sta = rd32(&s_mcp.mem[MCP_REG_C1FIFOSTA(MCP_RX_FIFO_CH)]);
        wr32(&s_mcp.mem[MCP_REG_C1FIFOSTA(MCP_RX_FIFO_CH)], sta & ~MCP_FIFOSTA_TFNRFNIF);
    }
    /* Verify ECC RAM zeroing completion */
    if (addr == MCP_RAM_START + MCP_RAM_SIZE - 256U) {
        bool all_zero = true;
        for (size_t i = 0; i < MCP_RAM_SIZE; i++) {
            if (s_mcp.mem[MCP_RAM_START + i] != 0U) { all_zero = false; break; }
        }
        s_mcp.ram_zeroed_ok = all_zero;
    }
}

static void mcp_mock_prepare_read(uint16_t addr)
{
    if (addr == MCP_REG_OSC) {
        uint32_t osc = rd32(&s_mcp.mem[MCP_REG_OSC]);
        if (s_mcp.osc_ready_delay >= 0) {
            if (s_mcp.osc_ready_delay == 0) osc |= (MCP_OSC_OSCRDY | MCP_OSC_SCLKRDY);
            else s_mcp.osc_ready_delay--;
        }
        wr32(&s_mcp.mem[MCP_REG_OSC], osc);
    }
    if (addr == MCP_REG_C1FIFOSTA(MCP_TX_FIFO_CH)) {
        wr32(&s_mcp.mem[addr], s_mcp.tx_fifo_full ? 0UL : MCP_FIFOSTA_TFNRFNIF);
    }
}

static esp_err_t mcp_mock_spi(const uint8_t *tx, uint8_t *rx, size_t len, void *ctx)
{
    (void)ctx;
    if (len < 2U) return ESP_ERR_INVALID_ARG;
    uint8_t  op   = (uint8_t)((tx[0] >> 4) & 0x0FU);
    uint16_t addr = (uint16_t)(((uint16_t)(tx[0] & 0x0FU) << 8) | tx[1]);

    if (op == MCP_SPI_CMD_RESET) {
        s_mcp.reset_count++;
        mcp_mock_reset_hw();
        return ESP_OK;
    }
    if (op == MCP_SPI_CMD_WRITE) {
        mcp_mock_write_reg_effect(addr, &tx[2], len - 2U);
        return ESP_OK;
    }
    if (op == MCP_SPI_CMD_READ) {
        mcp_mock_prepare_read(addr);
        if (rx) {
            rx[0] = 0; rx[1] = 0;
            memcpy(&rx[2], &s_mcp.mem[addr], len - 2U);
        }
        return ESP_OK;
    }
    if (op == MCP_SPI_CMD_WRITE_CRC) {
        assert(len >= 5U);
        uint8_t n = tx[2];
        assert(len == (size_t)(3U + n + 2U));
        uint16_t calc = drv_mcp2518fd_crc16(tx, 3U + n);
        uint16_t got  = (uint16_t)(((uint16_t)tx[3U + n] << 8) | tx[4U + n]);
        assert(calc == got);
        mcp_mock_write_reg_effect(addr, &tx[3], n);
        return ESP_OK;
    }
    if (op == MCP_SPI_CMD_READ_CRC) {
        assert(len >= 5U);
        uint8_t n = tx[2];
        assert(len == (size_t)(3U + n + 2U));
        mcp_mock_prepare_read(addr);
        if (rx) {
            rx[0] = 0; rx[1] = 0; rx[2] = 0;
            memcpy(&rx[3], &s_mcp.mem[addr], n);
            uint8_t crc_in[3 + 16];
            crc_in[0] = tx[0]; crc_in[1] = tx[1]; crc_in[2] = n;
            memcpy(&crc_in[3], &rx[3], n);
            uint16_t crc = drv_mcp2518fd_crc16(crc_in, 3U + n);
            if (s_mcp.corrupt_crc_once > 0) {
                crc ^= 0x00FFU;
                s_mcp.corrupt_crc_once--;
            }
            rx[3U + n] = (uint8_t)((crc >> 8) & 0xFFU);
            rx[4U + n] = (uint8_t)(crc & 0xFFU);
        }
        return ESP_OK;
    }
    return ESP_ERR_NOT_SUPPORTED;
}

static void mcp_mock_inject_rx(uint32_t id, bool extd, bool rtr, uint8_t dlc, const uint8_t *data, uint32_t ts)
{
    uint8_t *slot = &s_mcp.mem[MCP_RAM_START + s_mcp.rx_ua];
    uint32_t w0 = extd ? (((id >> 18) & 0x7FFUL) | ((id & 0x3FFFFUL) << 11)) : (id & 0x7FFUL);
    uint32_t w1 = (uint32_t)(dlc & 0x0FU) | (extd ? (1UL << 4) : 0UL) | (rtr ? (1UL << 5) : 0UL);
    wr32(&slot[0], w0);
    wr32(&slot[4], w1);
    wr32(&slot[8], ts);
    memset(&slot[12], 0, 8);
    memcpy(&slot[12], data, dlc);
    uint32_t sta = rd32(&s_mcp.mem[MCP_REG_C1FIFOSTA(MCP_RX_FIFO_CH)]);
    wr32(&s_mcp.mem[MCP_REG_C1FIFOSTA(MCP_RX_FIFO_CH)], sta | MCP_FIFOSTA_TFNRFNIF);
}

/* =========================================================================
 * Test Cases
 * ========================================================================= */

static void test_bit_timing_and_crc(void)
{
    drv_mcp2518fd_timing_t t;
    const drv_twai_bitrate_t rates[] = {
        DRV_TWAI_BITRATE_125K, DRV_TWAI_BITRATE_250K, DRV_TWAI_BITRATE_500K, DRV_TWAI_BITRATE_1M
    };
    for (size_t i = 0; i < 4; i++) {
        assert(drv_mcp2518fd_calc_nbt(rates[i], &t));
        uint32_t tq = 1U + (t.tseg1 + 1U) + (t.tseg2 + 1U);
        uint32_t actual = 40000000U / ((t.brp + 1U) * tq);
        assert(actual == (uint32_t)rates[i]);
        /* Sample point = 80.0% exact */
        assert((1U + (t.tseg1 + 1U)) * 100U / tq == 80U);
    }
    assert(!drv_mcp2518fd_calc_nbt((drv_twai_bitrate_t)33333, &t));

    uint32_t tdc = 0;
    assert(drv_mcp2518fd_calc_dbt(DRV_MCP_DATA_BITRATE_2M, &t, &tdc));
    assert(40000000U / ((t.brp + 1U) * (1U + (t.tseg1 + 1U) + (t.tseg2 + 1U))) == 2000000U);
    assert(((tdc >> 16) & 3U) == 2U && ((tdc >> 8) & 0x7FU) == 16U);

    assert(drv_mcp2518fd_calc_dbt(DRV_MCP_DATA_BITRATE_5M, &t, &tdc));
    assert(40000000U / ((t.brp + 1U) * (1U + (t.tseg1 + 1U) + (t.tseg2 + 1U))) == 5000000U);
    assert(((tdc >> 16) & 3U) == 2U && ((tdc >> 8) & 0x7FU) == 6U);
    assert(!drv_mcp2518fd_calc_dbt(DRV_MCP_DATA_BITRATE_NONE, &t, &tdc));

    /* CRC-16 determinism */
    const uint8_t sample[7] = { 0xAE, 0x00, 0x04, 0x60, 0x00, 0x00, 0x00 };
    uint16_t c1 = drv_mcp2518fd_crc16(sample, sizeof(sample));
    uint16_t c2 = drv_mcp2518fd_crc16(sample, sizeof(sample));
    assert(c1 == c2 && c1 != 0U);
}

static void test_filter_mapping(void)
{
    drv_mcp2518fd_hw_filter_t f0, f1;
    bool dual = false;

    /* Accept-all */
    drv_twai_filter_t all = { .acceptance_code = 0, .acceptance_mask = 0xFFFFFFFFU, .single_filter = true };
    drv_mcp2518fd_map_twai_filter(&all, &f0, &f1, &dual);
    assert(f0.fltobj == 0U && f0.mask == 0U && !dual);

    /* Standard 11-bit: 0x7E8 mask 0x7F8 */
    drv_twai_filter_t std = {
        .acceptance_code = (0x7E8UL << 21),
        .acceptance_mask = (uint32_t)~(0x7F8U << 21),
        .single_filter   = true,
    };
    drv_mcp2518fd_map_twai_filter(&std, &f0, &f1, &dual);
    assert(f0.fltobj == 0x7E8UL);
    assert(f0.mask == (0x7F8UL | (1UL << 30)));

    /* Extended 29-bit: 0x18DAF110 mask 0x1FFFFF00 */
    drv_twai_filter_t ext = {
        .acceptance_code = (0x18DAF110UL << 3),
        .acceptance_mask = (uint32_t)~(0x1FFFFF00U << 3),
        .single_filter   = true,
    };
    drv_mcp2518fd_map_twai_filter(&ext, &f0, &f1, &dual);
    uint32_t exp_sid = (0x18DAF110UL >> 18) & 0x7FFUL;
    uint32_t exp_eid = 0x18DAF110UL & 0x3FFFFUL;
    assert(f0.fltobj == (exp_sid | (exp_eid << 11) | (1UL << 30)));
}

static void test_mcp2518fd_init_tx_rx_errors_sleep(void)
{
    memset(&s_mcp, 0, sizeof(s_mcp));
    s_mcp.osc_ready_delay = 2; /* becomes ready on 3rd poll */
    drv_mcp2518fd_set_mock_spi(mcp_mock_spi, &s_mcp);

    assert(drv_twai_lock_init() == ESP_OK);

    /* Boot shadow: both CAN0_S & CAN1_S HIGH (0x0600) */
    assert(s_sr_shadow == 0x0600U);

    /* Start CAN1 (MCP2518FD) at 500k Classic */
    assert(drv_twai_bus_init(OD_CAN_BUS1, DRV_TWAI_BITRATE_500K, true) == ESP_OK);
    assert(s_mcp.reset_count == 1U);
    assert(s_mcp.ram_zeroed_ok);
    /* CAN1_S cleared (bit 10 = 0), CAN0_S untouched (bit 9 = 1) */
    assert((s_sr_shadow & (1U << SR_BIT_CAN1_S)) == 0U);
    assert((s_sr_shadow & (1U << SR_BIT_CAN0_S)) != 0U);
    /* Verify ECC enabled, IOCON SOF+PM0+PM1, Normal 2.0 mode */
    assert((rd32(&s_mcp.mem[MCP_REG_ECCCON]) & MCP_ECCCON_ECCEN) != 0U);
    assert((rd32(&s_mcp.mem[MCP_REG_IOCON]) & (MCP_IOCON_SOF | MCP_IOCON_PM0 | MCP_IOCON_PM1)) ==
           (MCP_IOCON_SOF | MCP_IOCON_PM0 | MCP_IOCON_PM1));
    assert(((rd32(&s_mcp.mem[MCP_REG_C1CON]) & MCP_C1CON_OPMOD_MASK) >> MCP_C1CON_OPMOD_SHIFT) == MCP_MODE_NORMAL_20);

    /* TX standard 11-bit frame */
    drv_twai_frame_t tx = { .id = 0x7DF, .extd = false, .rtr = false, .dlc = 8, .data = {2, 1, 0, 0, 0, 0, 0, 0} };
    assert(drv_twai_bus_send(OD_CAN_BUS1, &tx, 10) == ESP_OK);
    assert(s_mcp.tx_triggers == 1U);
    assert(rd32(&s_mcp.mem[MCP_RAM_START + s_mcp.tx_ua + 0]) == 0x7DFUL);
    assert(rd32(&s_mcp.mem[MCP_RAM_START + s_mcp.tx_ua + 4]) == 8UL);
    assert(s_mcp.mem[MCP_RAM_START + s_mcp.tx_ua + 8] == 2U);

    /* TX extended 29-bit frame */
    drv_twai_frame_t tx_ext = { .id = 0x18DB33F1UL, .extd = true, .rtr = false, .dlc = 3, .data = {0x02, 0x01, 0x0C} };
    assert(drv_twai_bus_send(OD_CAN_BUS1, &tx_ext, 10) == ESP_OK);
    uint32_t w0 = rd32(&s_mcp.mem[MCP_RAM_START + s_mcp.tx_ua + 0]);
    assert((w0 & 0x7FFUL) == ((0x18DB33F1UL >> 18) & 0x7FFUL));
    assert(((w0 >> 11) & 0x3FFFFUL) == (0x18DB33F1UL & 0x3FFFFUL));

    /* TX FIFO full -> timeout */
    s_mcp.tx_fifo_full = true;
    assert(drv_twai_bus_send(OD_CAN_BUS1, &tx, 2) == ESP_ERR_TIMEOUT);
    s_mcp.tx_fifo_full = false;

    /* RX extended 29-bit frame */
    const uint8_t rx_payload[8] = { 0x04, 0x41, 0x0C, 0x1A, 0xF8, 0, 0, 0 };
    mcp_mock_inject_rx(0x18DAF110UL, true, false, 8, rx_payload, 123456UL);
    drv_twai_frame_t rx;
    assert(drv_twai_bus_receive(OD_CAN_BUS1, &rx, 10) == ESP_OK);
    assert(rx.id == 0x18DAF110UL && rx.extd && !rx.rtr && rx.dlc == 8 && rx.data[3] == 0x1AU);
    assert(s_mcp.rx_uinc_count == 1U);
    assert(drv_twai_get_last_rx_us() > 0);

    /* CRC corruption retry (1 corrupted read succeeds on retry and increments crc_errors) */
    s_mcp.corrupt_crc_once = 1;
    drv_mcp2518fd_diag_t diag;
    assert(drv_mcp2518fd_get_diag(&diag) == ESP_OK);
    assert(diag.crc_errors == 1U && diag.tx_count == 2U && diag.rx_count == 1U);

    /* RX Overflow + Bus-Off recovery */
    wr32(&s_mcp.mem[MCP_REG_C1FIFOSTA(MCP_RX_FIFO_CH)], MCP_FIFOSTA_RXOVIF);
    wr32(&s_mcp.mem[MCP_REG_C1TREC], MCP_TREC_TXBO | (255UL << MCP_TREC_TEC_SHIFT) | 12UL);
    assert(drv_mcp2518fd_poll_rx_once() == ESP_OK);
    wr32(&s_mcp.mem[MCP_REG_C1TREC], 0UL);
    assert(drv_mcp2518fd_get_diag(&diag) == ESP_OK);
    assert(diag.rx_overflows == 1U);
    assert(diag.bus_off_recoveries == 1U);

    /* Listen-only mode blocks TX */
    assert(drv_twai_bus_set_listen_only(OD_CAN_BUS1, true) == ESP_OK);
    assert(((rd32(&s_mcp.mem[MCP_REG_C1CON]) & MCP_C1CON_OPMOD_MASK) >> MCP_C1CON_OPMOD_SHIFT) == MCP_MODE_LISTEN_ONLY);
    assert(drv_twai_bus_send(OD_CAN_BUS1, &tx, 10) == ESP_ERR_NOT_ALLOWED);
    assert(drv_twai_bus_set_listen_only(OD_CAN_BUS1, false) == ESP_OK);

    /* Direct filter write */
    assert(drv_mcp2518fd_set_filter(3, 0x7E8, 0x7FF, false, true) == ESP_OK);
    assert(rd32(&s_mcp.mem[MCP_REG_C1FLTOBJ(3)]) == 0x7E8UL);

    /* CAN FD mode (2M data phase) */
    assert(drv_mcp2518fd_set_fd_mode(true, DRV_MCP_DATA_BITRATE_2M) == ESP_OK);
    assert(drv_twai_bus_init(OD_CAN_BUS1, DRV_TWAI_BITRATE_500K, true) == ESP_OK);
    assert(((rd32(&s_mcp.mem[MCP_REG_C1CON]) & MCP_C1CON_OPMOD_MASK) >> MCP_C1CON_OPMOD_SHIFT) == MCP_MODE_NORMAL_FD);
    assert(drv_mcp2518fd_set_fd_mode(false, DRV_MCP_DATA_BITRATE_NONE) == ESP_OK);

    /* Sleep mode (sets CAN1_S HIGH, WAKFIL=1, WAKIE=1, REQOP=SLEEP) */
    assert(drv_twai_bus_enter_sleep(OD_CAN_BUS1) == ESP_OK);
    assert((s_sr_shadow & (1U << SR_BIT_CAN1_S)) != 0U);
    assert((rd32(&s_mcp.mem[MCP_REG_C1INT]) & MCP_INT_WAKIE) != 0U);
    assert(((rd32(&s_mcp.mem[MCP_REG_C1CON]) & MCP_C1CON_OPMOD_MASK) >> MCP_C1CON_OPMOD_SHIFT) == MCP_MODE_SLEEP);

    /* Failure path: oscillator never ready -> ESP_ERR_TIMEOUT */
    s_mcp.osc_ready_delay = -1;
    assert(drv_twai_bus_init(OD_CAN_BUS1, DRV_TWAI_BITRATE_500K, true) == ESP_ERR_TIMEOUT);
    s_mcp.osc_ready_delay = 0;

    /* Failure path: mode change stuck -> ESP_ERR_TIMEOUT */
    s_mcp.block_mode_change = true;
    assert(drv_twai_bus_init(OD_CAN_BUS1, DRV_TWAI_BITRATE_500K, true) == ESP_ERR_TIMEOUT);
    s_mcp.block_mode_change = false;
}

static void test_simultaneous_dual_bus(void)
{
    memset(&s_mcp, 0, sizeof(s_mcp));
    drv_mcp2518fd_set_mock_spi(mcp_mock_spi, &s_mcp);
    s_sr_shadow = 0x0600U;

    /* Start CAN0 (TWAI) at 500k and CAN1 (MCP2518FD) at 250k SIMULTANEOUSLY */
    assert(drv_twai_bus_init(OD_CAN_BUS0, DRV_TWAI_BITRATE_500K, true) == ESP_OK);
    assert(drv_twai_bus_init(OD_CAN_BUS1, DRV_TWAI_BITRATE_250K, true) == ESP_OK);

    drv_twai_status_t st0, st1;
    assert(drv_twai_bus_get_status(OD_CAN_BUS0, &st0) == ESP_OK);
    assert(drv_twai_bus_get_status(OD_CAN_BUS1, &st1) == ESP_OK);
    assert(st0.ready && st0.bitrate == DRV_TWAI_BITRATE_500K && strcmp(st0.backend, "TWAI") == 0);
    assert(st1.ready && st1.bitrate == DRV_TWAI_BITRATE_250K && strcmp(st1.backend, "MCP2518FD") == 0);
    /* Both transceivers un-silenced simultaneously */
    assert((s_sr_shadow & 0x0600U) == 0U);

    /* Independent TX & RX on both buses */
    drv_twai_frame_t f0 = { .id = 0x100, .dlc = 2, .data = {0xAA, 0xBB} };
    drv_twai_frame_t f1 = { .id = 0x200, .dlc = 2, .data = {0xCC, 0xDD} };
    assert(drv_twai_bus_send(OD_CAN_BUS0, &f0, 10) == ESP_OK);
    assert(drv_twai_bus_send(OD_CAN_BUS1, &f1, 10) == ESP_OK);
    assert(s_twai_tx_last.identifier == 0x100U);
    assert(rd32(&s_mcp.mem[MCP_RAM_START + s_mcp.tx_ua + 0]) == 0x200UL);

    const uint8_t d0[4] = { 1, 2, 3, 4 };
    const uint8_t d1[4] = { 5, 6, 7, 8 };
    mock_twai_push_rx(0x301, false, 4, d0);
    mcp_mock_inject_rx(0x302, false, false, 4, d1, 5555U);

    drv_twai_frame_t r0, r1;
    assert(drv_twai_bus_receive(OD_CAN_BUS0, &r0, 10) == ESP_OK && r0.id == 0x301U && r0.data[0] == 1U);
    assert(drv_twai_bus_receive(OD_CAN_BUS1, &r1, 10) == ESP_OK && r1.id == 0x302U && r1.data[0] == 5U);

    /* Selecting CAN1 in proto_manager does NOT tear down CAN0 */
    proto_manager_init();
    assert(proto_manager_select_can(OD_CAN_BUS1, DRV_TWAI_BITRATE_500K) == OD_OK);
    assert(drv_twai_bus_is_ready(OD_CAN_BUS0));
    assert(drv_twai_bus_is_ready(OD_CAN_BUS1));

    /* Stopping CAN1 silences ONLY CAN1_S; CAN0 stays active */
    assert(drv_twai_bus_deinit(OD_CAN_BUS1) == ESP_OK);
    assert((s_sr_shadow & (1U << SR_BIT_CAN1_S)) != 0U);
    assert((s_sr_shadow & (1U << SR_BIT_CAN0_S)) == 0U);
    assert(drv_twai_bus_is_ready(OD_CAN_BUS0));
    assert(!drv_twai_bus_is_ready(OD_CAN_BUS1));

    assert(drv_twai_deinit() == ESP_OK);
    assert((s_sr_shadow & 0x0600U) == 0x0600U);
}

static void test_mcp2518fd_canfd_64byte_payloads(void)
{
    mcp_mock_reset_hw();
    drv_mcp2518fd_set_mock_spi(mcp_mock_spi, &s_mcp);
    assert(drv_mcp2518fd_set_fd_mode(true, DRV_MCP_DATA_BITRATE_2M) == ESP_OK);
    assert(drv_twai_bus_init(OD_CAN_BUS1, DRV_TWAI_BITRATE_500K, true) == ESP_OK);

    /* TX 64-byte FD frame with BRS */
    drv_twai_frame_t tx;
    memset(&tx, 0, sizeof(tx));
    tx.id = 0x7E0U; tx.fd = true; tx.brs = true; tx.len = 64U; tx.dlc = 15U;
    for (uint8_t i = 0; i < 64U; i++) tx.data[i] = (uint8_t)(0xA0U + i);
    assert(drv_twai_bus_send(OD_CAN_BUS1, &tx, 10) == ESP_OK);
    uint32_t w1 = rd32(&s_mcp.mem[MCP_RAM_START + s_mcp.tx_ua + 4]);
    assert((w1 & 0x0FU) == 15U && (w1 & (1UL << 6)) && (w1 & (1UL << 7)));
    assert(s_mcp.mem[MCP_RAM_START + s_mcp.tx_ua + 8] == 0xA0U);
    assert(s_mcp.mem[MCP_RAM_START + s_mcp.tx_ua + 8 + 63] == (uint8_t)(0xA0U + 63U));

    /* TX FD frame with non-DLC length 30 -> DLC 13 (32 bytes), padded with 0xCC */
    memset(&tx, 0, sizeof(tx));
    tx.id = 0x7E1U; tx.fd = true; tx.len = 30U;
    for (uint8_t i = 0; i < 30U; i++) tx.data[i] = i;
    assert(drv_twai_bus_send(OD_CAN_BUS1, &tx, 10) == ESP_OK);
    w1 = rd32(&s_mcp.mem[MCP_RAM_START + s_mcp.tx_ua + 4]);
    assert((w1 & 0x0FU) == 13U && (w1 & (1UL << 7)) && !(w1 & (1UL << 6)));
    assert(s_mcp.mem[MCP_RAM_START + s_mcp.tx_ua + 8 + 29] == 29U);
    assert(s_mcp.mem[MCP_RAM_START + s_mcp.tx_ua + 8 + 30] == 0xCCU);

    /* Classic frame still encoded as before (no FDF) */
    drv_twai_frame_t tc = { .id = 0x7DF, .dlc = 8, .data = {2, 1, 0, 0, 0, 0, 0, 0} };
    assert(drv_twai_bus_send(OD_CAN_BUS1, &tc, 10) == ESP_OK);
    w1 = rd32(&s_mcp.mem[MCP_RAM_START + s_mcp.tx_ua + 4]);
    assert(w1 == 8UL);

    /* RX 64-byte FD frame: DLC 15, FDF, BRS, ESI */
    uint8_t *slot = &s_mcp.mem[MCP_RAM_START + s_mcp.rx_ua];
    wr32(&slot[0], 0x321UL);
    wr32(&slot[4], 15UL | (1UL << 6) | (1UL << 7) | (1UL << 8));
    wr32(&slot[8], 42UL);
    for (uint8_t i = 0; i < 64U; i++) slot[12 + i] = (uint8_t)(0x10U + i);
    wr32(&s_mcp.mem[MCP_REG_C1FIFOSTA(MCP_RX_FIFO_CH)],
         rd32(&s_mcp.mem[MCP_REG_C1FIFOSTA(MCP_RX_FIFO_CH)]) | MCP_FIFOSTA_TFNRFNIF);
    assert(drv_mcp2518fd_poll_rx_once() == ESP_OK);
    drv_twai_frame_t rx;
    assert(drv_twai_bus_receive(OD_CAN_BUS1, &rx, 10) == ESP_OK);
    assert(rx.id == 0x321U && rx.fd && rx.brs && rx.esi && rx.dlc == 15U && rx.len == 64U);
    assert(rx.data[0] == 0x10U && rx.data[63] == (uint8_t)(0x10U + 63U));

    /* RX classic frame in FD mode keeps 8-byte semantics */
    const uint8_t pl[8] = { 1, 2, 3, 4, 5, 6, 7, 8 };
    mcp_mock_inject_rx(0x123U, false, false, 8, pl, 1UL);
    assert(drv_mcp2518fd_poll_rx_once() == ESP_OK);
    assert(drv_twai_bus_receive(OD_CAN_BUS1, &rx, 10) == ESP_OK);
    assert(!rx.fd && rx.dlc == 8U && rx.len == 8U && rx.data[7] == 8U);

    assert(drv_mcp2518fd_set_fd_mode(false, DRV_MCP_DATA_BITRATE_NONE) == ESP_OK);
    assert(drv_twai_bus_init(OD_CAN_BUS1, DRV_TWAI_BITRATE_500K, true) == ESP_OK);
    /* FD TX refused when CAN1 is in classic mode */
    assert(drv_twai_bus_send(OD_CAN_BUS1, &tx, 10) == ESP_ERR_NOT_SUPPORTED);
    printf("PASS: MCP2518FD CAN FD 64-byte TX/RX payloads\n");
}

int main(void)
{
    test_bit_timing_and_crc();
    test_filter_mapping();
    test_mcp2518fd_init_tx_rx_errors_sleep();
    test_simultaneous_dual_bus();
    test_mcp2518fd_canfd_64byte_payloads();
    printf("PASS: MCP2518FD register-level & simultaneous dual-bus CAN tests\n");
    return 0;
}
