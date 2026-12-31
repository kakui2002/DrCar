/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Provenance: Clean-room pure-C11 MCP2518FD driver written from scratch by
 *             郭知秋, Grok Bot per Microchip MCP2518FD Datasheet (DS20006027B)
 *             and MCP25XXFD Family Reference Manual (DS20005678).
 */

#include "sdkconfig.h"

#if CONFIG_OPENDIAG_CAN1_MCP2518FD

#include "drv_mcp2518fd.h"
#include "can_backend.h"
#include "board_pins.h"
#include "drv_sr595.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#ifdef ESP_PLATFORM
#include "driver/spi_master.h"
#include "freertos/queue.h"
#endif
#include <string.h>

static const char *TAG = "drv_mcp2518fd";

#ifndef CONFIG_OPENDIAG_MCP2518FD_SPI_CRC
#define CONFIG_OPENDIAG_MCP2518FD_SPI_CRC 1
#endif

#define MCP_SPI_CRC_RETRIES     3U
#define MCP_MODE_TIMEOUT_MS     25U
#define MCP_OSC_TIMEOUT_MS      20U
#define MCP_RX_QUEUE_DEPTH      64U

/* --- Driver state --- */
static bool                         s_bus_added    = false;
static bool                         s_started      = false;
static bool                         s_listen_only  = false;
static bool                         s_fd_mode      = false;
static drv_mcp2518fd_data_bitrate_t s_data_bitrate = DRV_MCP_DATA_BITRATE_2M;
static drv_twai_bitrate_t           s_nom_bitrate  = DRV_TWAI_BITRATE_500K;
static drv_mcp2518fd_diag_t         s_diag;

#ifdef ESP_PLATFORM
static spi_device_handle_t          s_spi          = NULL;
static SemaphoreHandle_t            s_mcp_lock     = NULL;
static QueueHandle_t                s_rx_queue     = NULL;
static TaskHandle_t                 s_rx_task      = NULL;
static volatile bool                s_task_run     = false;
static bool                         s_isr_hooked   = false;
#else
static drv_mcp_mock_spi_fn_t        s_mock_spi     = NULL;
static void                        *s_mock_ctx     = NULL;
static drv_twai_frame_t             s_host_q[MCP_RX_QUEUE_DEPTH];
static size_t                       s_host_q_head  = 0U;
static size_t                       s_host_q_tail  = 0U;
static size_t                       s_host_q_used  = 0U;
#endif

/* =========================================================================
 * Pure Helpers: CRC-16 (MCP2518FD poly 0x8005, init 0xFFFF, MSB-first),
 *               40 MHz Bit Timing, and SJA1000 -> MCP2518FD Filter Mapping
 * ========================================================================= */

uint16_t drv_mcp2518fd_crc16(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFFU;
    for (size_t i = 0U; i < len; i++) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);
        for (int b = 0; b < 8; b++) {
            if ((crc & 0x8000U) != 0U) {
                crc = (uint16_t)((crc << 1) ^ 0x8005U);
            } else {
                crc = (uint16_t)(crc << 1);
            }
        }
    }
    return crc;
}

bool drv_mcp2518fd_calc_nbt(drv_twai_bitrate_t bitrate, drv_mcp2518fd_timing_t *out)
{
    if (!out) return false;
    /* 40 MHz SYSCLK (PLLEN=0, SCLKDIV=0). All 4 bitrates: 0.00% error, 80.0% SP. */
    switch (bitrate) {
        case DRV_TWAI_BITRATE_125K: /* BRP=4, 80 TQ (1+63+16), SP=80.0% */
            out->brp = 3U; out->tseg1 = 62U; out->tseg2 = 15U; out->sjw = 15U;
            break;
        case DRV_TWAI_BITRATE_250K: /* BRP=2, 80 TQ (1+63+16), SP=80.0% */
            out->brp = 1U; out->tseg1 = 62U; out->tseg2 = 15U; out->sjw = 15U;
            break;
        case DRV_TWAI_BITRATE_500K: /* BRP=1, 80 TQ (1+63+16), SP=80.0% */
            out->brp = 0U; out->tseg1 = 62U; out->tseg2 = 15U; out->sjw = 15U;
            break;
        case DRV_TWAI_BITRATE_1M:   /* BRP=1, 40 TQ (1+31+8), SP=80.0% */
            out->brp = 0U; out->tseg1 = 30U; out->tseg2 = 7U; out->sjw = 7U;
            break;
        default:
            return false;
    }
    out->reg_val = ((uint32_t)out->brp   << 24) |
                   ((uint32_t)out->tseg1 << 16) |
                   ((uint32_t)out->tseg2 << 8)  |
                   ((uint32_t)out->sjw);
    return true;
}

bool drv_mcp2518fd_calc_dbt(drv_mcp2518fd_data_bitrate_t data_br,
                            drv_mcp2518fd_timing_t *out, uint32_t *tdc_reg)
{
    if (!out) return false;
    uint32_t tdco = 0U;
    switch (data_br) {
        case DRV_MCP_DATA_BITRATE_2M: /* BRP=1, 20 TQ (1+15+4), SP=80.0%, TDCO=16 */
            out->brp = 0U; out->tseg1 = 14U; out->tseg2 = 3U; out->sjw = 3U;
            tdco = 16U;
            break;
        case DRV_MCP_DATA_BITRATE_5M: /* BRP=1, 8 TQ (1+5+2), SP=75.0%, TDCO=6 */
            out->brp = 0U; out->tseg1 = 4U; out->tseg2 = 1U; out->sjw = 1U;
            tdco = 6U;
            break;
        default:
            return false;
    }
    out->reg_val = ((uint32_t)out->brp   << 24) |
                   ((uint32_t)out->tseg1 << 16) |
                   ((uint32_t)out->tseg2 << 8)  |
                   ((uint32_t)out->sjw);
    if (tdc_reg) {
        /* TDCMOD = 2 (Auto), TDCO in bits 14..8 */
        *tdc_reg = (2UL << 16) | ((tdco & 0x7FUL) << 8);
    }
    return true;
}

static uint32_t encode_id_word(uint32_t id, bool extd)
{
    if (!extd) {
        return id & 0x7FFUL;
    }
    uint32_t sid = (id >> 18) & 0x7FFUL;
    uint32_t eid = id & 0x3FFFFUL;
    return sid | (eid << 11);
}

static uint32_t decode_id_word(uint32_t word0, bool extd)
{
    if (!extd) {
        return word0 & 0x7FFUL;
    }
    uint32_t sid = word0 & 0x7FFUL;
    uint32_t eid = (word0 >> 11) & 0x3FFFFUL;
    return (sid << 18) | eid;
}

void drv_mcp2518fd_map_twai_filter(const drv_twai_filter_t *twai_flt,
                                   drv_mcp2518fd_hw_filter_t *out_std,
                                   drv_mcp2518fd_hw_filter_t *out_ext,
                                   bool *out_dual)
{
    if (!out_std) return;
    if (out_dual) *out_dual = false;

    /* Accept-all (default OBD/sniffer case): MIDE=0, MSID=0, MEID=0 accepts std & ext */
    if (!twai_flt || twai_flt->acceptance_mask == 0xFFFFFFFFUL) {
        out_std->fltobj = 0UL;
        out_std->mask   = 0UL;
        if (out_ext) { out_ext->fltobj = 0UL; out_ext->mask = 0UL; }
        return;
    }

    /* SJA1000 single-filter convention: mask bit 0 = must match, 1 = don't care.
     * Standard 11-bit ID occupies bits 31..21; Extended 29-bit ID occupies bits 31..3.
     * Invert mask bits to obtain MCP2518FD mask (1 = must match, 0 = don't care). */
    uint32_t code = twai_flt->acceptance_code;
    uint32_t care = ~twai_flt->acceptance_mask;

    uint32_t std_id   = (code >> 21) & 0x7FFUL;
    uint32_t std_mask = (care >> 21) & 0x7FFUL;
    out_std->fltobj = std_id; /* EXIDE = 0 */
    out_std->mask   = std_mask | (1UL << 30); /* MIDE = 1 (match std only) */

    if (out_ext && out_dual) {
        uint32_t ext_id   = (code >> 3) & 0x1FFFFFFFUL;
        uint32_t ext_mask = (care >> 3) & 0x1FFFFFFFUL;
        out_ext->fltobj = encode_id_word(ext_id, true) | (1UL << 30); /* EXIDE = 1 */
        out_ext->mask   = encode_id_word(ext_mask, true) | (1UL << 30); /* MIDE = 1 */
        /* Enable extended filter as well if lower bits (20..3) are constrained */
        *out_dual = ((care & 0x001FFFF8UL) != 0UL);
        if (*out_dual) {
            /* If extended bits are actively masked, std filter is irrelevant; keep both or ext only */
            out_std->fltobj = out_ext->fltobj;
            out_std->mask   = out_ext->mask;
            *out_dual = false;
        }
    }
}

/* =========================================================================
 * Low-Level SPI Transport (ESP-IDF SPI2 Master / Host Mock)
 * ========================================================================= */

static void mcp_lock(void)
{
#ifdef ESP_PLATFORM
    if (s_mcp_lock) xSemaphoreTake(s_mcp_lock, portMAX_DELAY);
#endif
}

static void mcp_unlock(void)
{
#ifdef ESP_PLATFORM
    if (s_mcp_lock) xSemaphoreGive(s_mcp_lock);
#endif
}

static esp_err_t mcp_spi_xfer(const uint8_t *tx, uint8_t *rx, size_t len)
{
    if (len == 0U) return ESP_OK;
#ifdef ESP_PLATFORM
    if (!s_spi) return ESP_ERR_INVALID_STATE;
    spi_transaction_t t;
    memset(&t, 0, sizeof(t));
    t.length    = len * 8U;
    t.tx_buffer = tx;
    t.rx_buffer = rx;
    return spi_device_transmit(s_spi, &t);
#else
    if (!s_mock_spi) return ESP_ERR_NOT_SUPPORTED;
    return s_mock_spi(tx, rx, len, s_mock_ctx);
#endif
}

static void put_le32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8) & 0xFFU);
    p[2] = (uint8_t)((v >> 16) & 0xFFU);
    p[3] = (uint8_t)((v >> 24) & 0xFFU);
}

static uint32_t get_le32(const uint8_t *p)
{
    return (uint32_t)p[0] |
           ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) |
           ((uint32_t)p[3] << 24);
}

static esp_err_t mcp_cmd_reset(void)
{
    uint8_t tx[2] = { 0x00U, 0x00U };
    return mcp_spi_xfer(tx, NULL, sizeof(tx));
}

static esp_err_t mcp_read_bytes_raw(uint16_t addr, uint8_t *buf, size_t len)
{
    uint8_t tx[2 + 128];
    uint8_t rx[2 + 128];
    if (len > 128U) return ESP_ERR_INVALID_ARG;
    memset(tx, 0, 2U + len);
    tx[0] = (uint8_t)((MCP_SPI_CMD_READ << 4) | ((addr >> 8) & 0x0FU));
    tx[1] = (uint8_t)(addr & 0xFFU);
    esp_err_t err = mcp_spi_xfer(tx, rx, 2U + len);
    if (err == ESP_OK) memcpy(buf, &rx[2], len);
    return err;
}

static esp_err_t mcp_write_bytes_raw(uint16_t addr, const uint8_t *buf, size_t len)
{
    uint8_t tx[2 + 256];
    if (len > 256U) return ESP_ERR_INVALID_ARG;
    tx[0] = (uint8_t)((MCP_SPI_CMD_WRITE << 4) | ((addr >> 8) & 0x0FU));
    tx[1] = (uint8_t)(addr & 0xFFU);
    memcpy(&tx[2], buf, len);
    return mcp_spi_xfer(tx, NULL, 2U + len);
}

static esp_err_t mcp_read_reg_crc(uint16_t addr, uint32_t *val)
{
    uint8_t tx[3 + 4 + 2];
    uint8_t rx[3 + 4 + 2];
    for (uint8_t attempt = 0U; attempt < MCP_SPI_CRC_RETRIES; attempt++) {
        memset(tx, 0, sizeof(tx));
        tx[0] = (uint8_t)((MCP_SPI_CMD_READ_CRC << 4) | ((addr >> 8) & 0x0FU));
        tx[1] = (uint8_t)(addr & 0xFFU);
        tx[2] = 4U; /* 4 bytes for 32-bit SFR */
        esp_err_t err = mcp_spi_xfer(tx, rx, sizeof(tx));
        if (err != ESP_OK) return err;

        uint8_t crc_buf[7] = { tx[0], tx[1], tx[2], rx[3], rx[4], rx[5], rx[6] };
        uint16_t calc = drv_mcp2518fd_crc16(crc_buf, sizeof(crc_buf));
        uint16_t got  = (uint16_t)(((uint16_t)rx[7] << 8) | rx[8]);
        if (calc == got) {
            if (val) *val = get_le32(&rx[3]);
            return ESP_OK;
        }
        s_diag.crc_errors++;
    }
    return ESP_ERR_INVALID_CRC;
}

static esp_err_t mcp_write_reg_crc(uint16_t addr, uint32_t val)
{
    uint8_t tx[3 + 4 + 2];
    tx[0] = (uint8_t)((MCP_SPI_CMD_WRITE_CRC << 4) | ((addr >> 8) & 0x0FU));
    tx[1] = (uint8_t)(addr & 0xFFU);
    tx[2] = 4U;
    put_le32(&tx[3], val);
    uint16_t crc = drv_mcp2518fd_crc16(tx, 7U);
    tx[7] = (uint8_t)((crc >> 8) & 0xFFU);
    tx[8] = (uint8_t)(crc & 0xFFU);
    return mcp_spi_xfer(tx, NULL, sizeof(tx));
}

static esp_err_t mcp_read_reg(uint16_t addr, uint32_t *val)
{
#if CONFIG_OPENDIAG_MCP2518FD_SPI_CRC
    return mcp_read_reg_crc(addr, val);
#else
    uint8_t b[4] = { 0 };
    esp_err_t err = mcp_read_bytes_raw(addr, b, 4U);
    if (err == ESP_OK && val) *val = get_le32(b);
    return err;
#endif
}

static esp_err_t mcp_write_reg(uint16_t addr, uint32_t val)
{
#if CONFIG_OPENDIAG_MCP2518FD_SPI_CRC
    return mcp_write_reg_crc(addr, val);
#else
    uint8_t b[4];
    put_le32(b, val);
    return mcp_write_bytes_raw(addr, b, 4U);
#endif
}

static esp_err_t mcp_write_reg_verify(uint16_t addr, uint32_t val, uint32_t verify_mask)
{
    esp_err_t err = mcp_write_reg(addr, val);
    if (err != ESP_OK) return err;
    uint32_t rb = 0U;
    err = mcp_read_reg(addr, &rb);
    if (err != ESP_OK) return err;
    if ((rb & verify_mask) != (val & verify_mask)) {
        ESP_LOGE(TAG, "Reg 0x%03x verify failed: wrote 0x%08lx read 0x%08lx (mask 0x%08lx)",
                 (unsigned)addr, (unsigned long)val, (unsigned long)rb, (unsigned long)verify_mask);
        return ESP_ERR_INVALID_RESPONSE;
    }
    return ESP_OK;
}

/* =========================================================================
 * Mode Switching, ECC RAM Init, FIFO & Filter Configuration
 * ========================================================================= */

static esp_err_t mcp_request_mode(mcp_opmode_t mode, uint32_t timeout_ms)
{
    uint32_t c1con = 0U;
    esp_err_t err = mcp_read_reg(MCP_REG_C1CON, &c1con);
    if (err != ESP_OK) return err;

    c1con = (c1con & ~MCP_C1CON_REQOP_MASK) | (((uint32_t)mode << MCP_C1CON_REQOP_SHIFT) & MCP_C1CON_REQOP_MASK);
    err = mcp_write_reg(MCP_REG_C1CON, c1con);
    if (err != ESP_OK) return err;

    if (mode == MCP_MODE_SLEEP) {
        /* Once the oscillator stops in Sleep mode, SPI reads wake the chip; do not poll. */
        esp_rom_delay_us(500);
        return ESP_OK;
    }

    uint32_t steps = (timeout_ms == 0U) ? 1U : (timeout_ms * 5U);
    for (uint32_t i = 0U; i < steps; i++) {
        uint32_t cur = 0U;
        err = mcp_read_reg(MCP_REG_C1CON, &cur);
        if (err != ESP_OK) return err;
        if (((cur & MCP_C1CON_OPMOD_MASK) >> MCP_C1CON_OPMOD_SHIFT) == (uint32_t)mode) {
            return ESP_OK;
        }
        esp_rom_delay_us(200);
    }
    ESP_LOGE(TAG, "Mode change to %u timed out", (unsigned)mode);
    return ESP_ERR_TIMEOUT;
}

static esp_err_t mcp_wait_osc_ready(void)
{
    /* Configure 40 MHz XTAL directly: PLLEN=0, OSCDIS=0, SCLKDIV=0, CLKODIV=/10 */
    esp_err_t err = mcp_write_reg(MCP_REG_OSC, MCP_OSC_CLKODIV_10);
    if (err != ESP_OK) return err;

    for (uint32_t i = 0U; i < MCP_OSC_TIMEOUT_MS * 5U; i++) {
        uint32_t osc = 0U;
        err = mcp_read_reg(MCP_REG_OSC, &osc);
        if (err != ESP_OK) return err;
        if ((osc & MCP_OSC_OSCRDY) != 0U && (osc & MCP_OSC_OSCDIS) == 0U) {
            return ESP_OK;
        }
        esp_rom_delay_us(200);
    }
    ESP_LOGE(TAG, "40 MHz oscillator did not become ready (OSCRDY=0)");
    return ESP_ERR_TIMEOUT;
}

static esp_err_t mcp_init_ram_ecc(void)
{
    /* Enable ECC before zeroing all 2048 bytes of Message RAM (0x400..0xBFF) */
    esp_err_t err = mcp_write_reg_verify(MCP_REG_ECCCON, MCP_ECCCON_ECCEN, MCP_ECCCON_ECCEN);
    if (err != ESP_OK) return err;

    uint8_t zeros[256];
    memset(zeros, 0, sizeof(zeros));
    for (uint16_t off = 0U; off < MCP_RAM_SIZE; off += (uint16_t)sizeof(zeros)) {
        err = mcp_write_bytes_raw((uint16_t)(MCP_RAM_START + off), zeros, sizeof(zeros));
        if (err != ESP_OK) return err;
    }
    /* Clear any power-on ECC status flags */
    return mcp_write_reg(MCP_REG_ECCSTAT, 0UL);
}

static esp_err_t mcp_configure_fifos_locked(void)
{
    /* Classic CAN (PLSIZE=0, 8B):  TX FIFO1 = 8 msgs (128B), RX FIFO2 = 32 msgs (640B) -> 768B / 2048B
     * CAN FD      (PLSIZE=7, 64B): TX FIFO1 = 8 msgs (576B), RX FIFO2 = 18 msgs (1368B) -> 1944B / 2048B */
    uint32_t plsize   = s_fd_mode ? 7UL : 0UL;
    uint32_t tx_fsize = 7UL;                      /* 8 messages (FSIZE = depth - 1) */
    uint32_t rx_fsize = s_fd_mode ? 17UL : 31UL;  /* 18 (FD) or 32 (Classic) messages */

    uint32_t tx_con = (plsize << MCP_FIFOCON_PLSIZE_SHIFT) |
                      (tx_fsize << MCP_FIFOCON_FSIZE_SHIFT) |
                      MCP_FIFOCON_TXAT_UNLIM |
                      MCP_FIFOCON_TXEN;

    uint32_t rx_con = (plsize << MCP_FIFOCON_PLSIZE_SHIFT) |
                      (rx_fsize << MCP_FIFOCON_FSIZE_SHIFT) |
                      MCP_FIFOCON_RXTSEN |
                      MCP_FIFOCON_RXOVIE |
                      MCP_FIFOCON_TFNRFNIE;

    esp_err_t err = mcp_write_reg_verify(MCP_REG_C1FIFOCON(MCP_TX_FIFO_CH), tx_con, 0xFF7F0080UL);
    if (err != ESP_OK) return err;
    return mcp_write_reg_verify(MCP_REG_C1FIFOCON(MCP_RX_FIFO_CH), rx_con, 0xFF0000A9UL);
}

static esp_err_t mcp_apply_filter_locked(const drv_twai_filter_t *filter)
{
    drv_mcp2518fd_hw_filter_t f0, f1;
    bool dual = false;
    drv_mcp2518fd_map_twai_filter(filter, &f0, &f1, &dual);

    /* Disable filters 0..3 first (must disable before modifying FLTOBJ/MASK) */
    esp_err_t err = mcp_write_reg(MCP_REG_C1FLTCON(0), 0UL);
    if (err != ESP_OK) return err;

    err = mcp_write_reg_verify(MCP_REG_C1FLTOBJ(0), f0.fltobj, 0x7FFFFFFFUL);
    if (err != ESP_OK) return err;
    err = mcp_write_reg_verify(MCP_REG_C1MASK(0), f0.mask, 0x7FFFFFFFUL);
    if (err != ESP_OK) return err;

    uint32_t fltcon0 = (0x80UL | (uint32_t)MCP_RX_FIFO_CH); /* Filter 0 -> RX FIFO 2, enabled */
    if (dual) {
        err = mcp_write_reg_verify(MCP_REG_C1FLTOBJ(1), f1.fltobj, 0x7FFFFFFFUL);
        if (err != ESP_OK) return err;
        err = mcp_write_reg_verify(MCP_REG_C1MASK(1), f1.mask, 0x7FFFFFFFUL);
        if (err != ESP_OK) return err;
        fltcon0 |= ((0x80UL | (uint32_t)MCP_RX_FIFO_CH) << 8);
    }
    return mcp_write_reg_verify(MCP_REG_C1FLTCON(0), fltcon0, 0x0000FFFFUL);
}

/* =========================================================================
 * RX Queue, RX FIFO Draining, Overflow & Bus-Off Recovery
 * ========================================================================= */

static void rx_queue_push(const drv_twai_frame_t *frame)
{
#ifdef ESP_PLATFORM
    if (s_rx_queue) {
        if (xQueueSend(s_rx_queue, frame, 0) != pdTRUE) {
            s_diag.rx_overflows++;
        }
    }
#else
    if (s_host_q_used >= MCP_RX_QUEUE_DEPTH) {
        s_diag.rx_overflows++;
        return;
    }
    s_host_q[s_host_q_head] = *frame;
    s_host_q_head = (s_host_q_head + 1U) % MCP_RX_QUEUE_DEPTH;
    s_host_q_used++;
#endif
}

static void rx_queue_clear(void)
{
#ifdef ESP_PLATFORM
    if (s_rx_queue) xQueueReset(s_rx_queue);
#else
    s_host_q_head = 0U;
    s_host_q_tail = 0U;
    s_host_q_used = 0U;
#endif
}

static esp_err_t mcp_drain_rx_and_errors_locked(void)
{
    if (!s_started) return ESP_OK;

    /* Check error counters & bus-off status */
    uint32_t trec = 0U;
    if (mcp_read_reg(MCP_REG_C1TREC, &trec) == ESP_OK) {
        s_diag.rec     = (uint8_t)(trec & MCP_TREC_REC_MASK);
        s_diag.tec     = (uint8_t)((trec & MCP_TREC_TEC_MASK) >> MCP_TREC_TEC_SHIFT);
        s_diag.bus_off = (trec & MCP_TREC_TXBO) != 0U;
        if (s_diag.bus_off) {
            /* Automatic bus-off recovery: Config -> Normal mode */
            ESP_LOGW(TAG, "CAN1 bus-off detected (TEC=%u), recovering...", (unsigned)s_diag.tec);
            if (mcp_request_mode(MCP_MODE_CONFIG, MCP_MODE_TIMEOUT_MS) == ESP_OK) {
                mcp_opmode_t target = s_listen_only ? MCP_MODE_LISTEN_ONLY
                                                    : (s_fd_mode ? MCP_MODE_NORMAL_FD : MCP_MODE_NORMAL_20);
                if (mcp_request_mode(target, MCP_MODE_TIMEOUT_MS) == ESP_OK) {
                    s_diag.bus_off = false;
                    s_diag.bus_off_recoveries++;
                }
            }
        }
    }

    /* Drain up to 32 pending frames from RX FIFO 2 */
    for (uint32_t n = 0U; n < 32U; n++) {
        uint32_t sta = 0U;
        esp_err_t err = mcp_read_reg(MCP_REG_C1FIFOSTA(MCP_RX_FIFO_CH), &sta);
        if (err != ESP_OK) return err;

        if ((sta & MCP_FIFOSTA_RXOVIF) != 0U) {
            s_diag.rx_overflows++;
            (void)mcp_write_reg(MCP_REG_C1FIFOSTA(MCP_RX_FIFO_CH), sta & ~MCP_FIFOSTA_RXOVIF);
        }
        if ((sta & MCP_FIFOSTA_TFNRFNIF) == 0U) {
            break; /* RX FIFO empty */
        }

        uint32_t ua = 0U;
        err = mcp_read_reg(MCP_REG_C1FIFOUA(MCP_RX_FIFO_CH), &ua);
        if (err != ESP_OK) return err;

        /* Word0(ID) + Word1(CTRL) + Word2(TS) + payload: 20 bytes classic, 76 bytes CAN FD (64 B) */
        uint8_t raw[12 + 64] = { 0 };
        size_t obj_len = s_fd_mode ? sizeof(raw) : 20U;
        err = mcp_read_bytes_raw((uint16_t)(MCP_RAM_START + (ua & 0x0FFFU)), raw, obj_len);
        if (err != ESP_OK) return err;

        /* Advance RX FIFO tail (write UINC bit in byte 1 of C1FIFOCON2) */
        uint8_t uinc = 0x01U; /* bit 8 = UINC */
        (void)mcp_write_bytes_raw((uint16_t)(MCP_REG_C1FIFOCON(MCP_RX_FIFO_CH) + 1U), &uinc, 1U);

        uint32_t w0 = get_le32(&raw[0]);
        uint32_t w1 = get_le32(&raw[4]);
        bool extd = ((w1 & (1UL << 4)) != 0U);
        bool rtr  = ((w1 & (1UL << 5)) != 0U);
        uint8_t dlc = (uint8_t)(w1 & 0x0FU);
        /* R1: bit 6 = BRS, bit 7 = FDF, bit 8 = ESI */
        bool fdf = s_fd_mode && ((w1 & (1UL << 7)) != 0U);
        uint8_t plen = drv_can_dlc_to_len(dlc, fdf);

        drv_twai_frame_t frame;
        memset(&frame, 0, sizeof(frame));
        frame.id   = decode_id_word(w0, extd);
        frame.extd = extd;
        frame.rtr  = fdf ? false : rtr;
        frame.dlc  = fdf ? dlc : ((dlc > 8U) ? 8U : dlc);
        frame.len  = plen;
        frame.fd   = fdf;
        frame.brs  = fdf && ((w1 & (1UL << 6)) != 0U);
        frame.esi  = fdf && ((w1 & (1UL << 8)) != 0U);
        memcpy(frame.data, &raw[12], plen);

        s_diag.rx_count++;
        drv_twai_note_rx_timestamp(esp_timer_get_time());
        rx_queue_push(&frame);
    }

    /* Clear latched RXOVIF / CERRIF in C1INT (flags are in lower 16 bits, write 0 to clear) */
    uint32_t c1int = 0U;
    if (mcp_read_reg(MCP_REG_C1INT, &c1int) == ESP_OK) {
        uint32_t clear_mask = MCP_INT_RXOVIF | MCP_INT_CERRIF | MCP_INT_SERRIF | MCP_INT_IVMIF | MCP_INT_WAKIF;
        if ((c1int & clear_mask) != 0U) {
            (void)mcp_write_reg(MCP_REG_C1INT, c1int & ~clear_mask);
        }
    }
    return ESP_OK;
}

#ifdef ESP_PLATFORM
static void IRAM_ATTR mcp_int_isr(void *arg)
{
    (void)arg;
    BaseType_t hpw = pdFALSE;
    if (s_rx_task) {
        vTaskNotifyGiveFromISR(s_rx_task, &hpw);
        if (hpw == pdTRUE) portYIELD_FROM_ISR();
    }
}

static void mcp_rx_task_fn(void *arg)
{
    (void)arg;
    while (s_task_run) {
        /* Wait for GPIO ISR notification (no SPI in ISR) or 20 ms housekeeping tick */
        (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(20));
        if (!s_task_run) break;
        mcp_lock();
        if (s_started) {
            (void)mcp_drain_rx_and_errors_locked();
        }
        mcp_unlock();
    }
    s_rx_task = NULL;
    vTaskDelete(NULL);
}
#endif

/* =========================================================================
 * Backend Implementation (od_can_backend_mcp2518fd)
 * ========================================================================= */

static esp_err_t mcp_check(od_can_bus_t bus, drv_twai_bitrate_t bitrate)
{
    if (bus != OD_CAN_BUS1) return ESP_ERR_INVALID_ARG;
    drv_mcp2518fd_timing_t nbt;
    if (!drv_mcp2518fd_calc_nbt(bitrate, &nbt)) return ESP_ERR_INVALID_ARG;
    if (!OPENDIAG_PIN_VALID(PIN_MCP2518FD_CS) || !OPENDIAG_PIN_VALID(PIN_MCP2518FD_INT)) {
        return ESP_ERR_NOT_SUPPORTED;
    }
    return ESP_OK;
}

static esp_err_t mcp_silence(od_can_bus_t bus)
{
    if (bus != OD_CAN_BUS1) return ESP_ERR_INVALID_ARG;
    return drv_sr595_set_bit(SR_BIT_CAN1_S, true);
}

static esp_err_t mcp_enable(od_can_bus_t bus)
{
    if (bus != OD_CAN_BUS1) return ESP_ERR_INVALID_ARG;
    esp_err_t err = drv_sr595_set_bit(SR_BIT_CAN1_S, false);
    if (err == ESP_OK) esp_rom_delay_us(100);
    return err;
}

static esp_err_t mcp_prepare(od_can_bus_t bus)
{
    if (bus != OD_CAN_BUS1) return ESP_ERR_INVALID_ARG;

#ifdef ESP_PLATFORM
    if (!s_mcp_lock) {
        s_mcp_lock = xSemaphoreCreateMutex();
        if (!s_mcp_lock) return ESP_ERR_NO_MEM;
    }
    if (!s_rx_queue) {
        s_rx_queue = xQueueCreate(MCP_RX_QUEUE_DEPTH, sizeof(drv_twai_frame_t));
        if (!s_rx_queue) return ESP_ERR_NO_MEM;
    }
    if (!s_bus_added) {
        spi_bus_config_t buscfg = {
            .mosi_io_num     = PIN_SPI2_MOSI,
            .miso_io_num     = PIN_SPI2_MISO,
            .sclk_io_num     = PIN_SPI2_SCK,
            .quadwp_io_num   = -1,
            .quadhd_io_num   = -1,
            .max_transfer_sz = 512,
        };
        /* Tolerate ESP_ERR_INVALID_STATE: SPI2 is shared with 74HC595 and CC1101 */
        esp_err_t err = spi_bus_initialize(BOARD_MCP2518FD_SPI_HOST, &buscfg, SPI_DMA_CH_AUTO);
        if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) return err;

        spi_device_interface_config_t devcfg = {
            .clock_speed_hz = BOARD_MCP2518FD_SPI_HZ, /* 16 MHz <= 17 MHz limit at 40 MHz XTAL */
            .mode           = 0,                      /* SPI Mode 0 */
            .spics_io_num   = PIN_MCP2518FD_CS,
            .queue_size     = 4,
        };
        err = spi_bus_add_device(BOARD_MCP2518FD_SPI_HOST, &devcfg, &s_spi);
        if (err != ESP_OK) return err;

        gpio_config_t int_cfg = {
            .pin_bit_mask = opendiag_pin_bit(PIN_MCP2518FD_INT),
            .mode         = GPIO_MODE_INPUT,
            .pull_up_en   = GPIO_PULLUP_DISABLE, /* R67 10k external pull-up on V2.6 */
            .intr_type    = GPIO_INTR_NEGEDGE,
        };
        err = gpio_config(&int_cfg);
        if (err != ESP_OK) return err;

        err = gpio_install_isr_service(0);
        if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) return err;

        if (!s_isr_hooked) {
            err = gpio_isr_handler_add(PIN_MCP2518FD_INT, mcp_int_isr, NULL);
            if (err != ESP_OK) return err;
            s_isr_hooked = true;
        }
        s_bus_added = true;
    }
#else
    s_bus_added = true;
#endif
    return ESP_OK;
}

static esp_err_t mcp_stop(void)
{
#ifdef ESP_PLATFORM
    if (s_isr_hooked) {
        (void)gpio_intr_disable(PIN_MCP2518FD_INT);
    }
    s_task_run = false;
    if (s_rx_task) {
        xTaskNotifyGive(s_rx_task);
        for (int i = 0; i < 20 && s_rx_task != NULL; i++) {
            vTaskDelay(pdMS_TO_TICKS(5));
        }
    }
#endif
    mcp_lock();
    if (s_started) {
        (void)mcp_request_mode(MCP_MODE_CONFIG, MCP_MODE_TIMEOUT_MS);
        s_started = false;
    }
    rx_queue_clear();
    mcp_unlock();
    return ESP_OK;
}

static esp_err_t mcp_start(od_can_bus_t bus, drv_twai_bitrate_t bitrate, const drv_twai_filter_t *filter)
{
    if (bus != OD_CAN_BUS1) return ESP_ERR_INVALID_ARG;

    drv_mcp2518fd_timing_t nbt;
    if (!drv_mcp2518fd_calc_nbt(bitrate, &nbt)) return ESP_ERR_INVALID_ARG;

    drv_mcp2518fd_timing_t dbt;
    uint32_t tdc_reg = 0U;
    drv_mcp2518fd_data_bitrate_t dbr = (s_data_bitrate == DRV_MCP_DATA_BITRATE_5M)
                                       ? DRV_MCP_DATA_BITRATE_5M : DRV_MCP_DATA_BITRATE_2M;
    (void)drv_mcp2518fd_calc_dbt(dbr, &dbt, &tdc_reg);

    mcp_lock();
    esp_err_t err = mcp_cmd_reset();
    if (err != ESP_OK) goto fail;
    esp_rom_delay_us(3000); /* Wait >= 2 ms for oscillator startup after reset */

    /* 1. Verify 40 MHz oscillator ready (PLLEN=0, SCLKDIV=0) */
    err = mcp_wait_osc_ready();
    if (err != ESP_OK) goto fail;

    /* 2. Ensure Configuration Mode */
    err = mcp_request_mode(MCP_MODE_CONFIG, MCP_MODE_TIMEOUT_MS);
    if (err != ESP_OK) goto fail;

    /* 3. Read DEVID (sanity check) */
    (void)mcp_read_reg(MCP_REG_DEVID, &s_diag.devid);

    /* 4. Configure IOCON: NC GPIO0/GPIO1 as output LOW (PM0=1, PM1=1, TRIS=0, LAT=0),
     *    SOF=1 on NC CLKO pin to avoid continuous clock EMI, active-low push-pull INT. */
    uint32_t iocon = MCP_IOCON_PM0 | MCP_IOCON_PM1 | MCP_IOCON_SOF;
    err = mcp_write_reg_verify(MCP_REG_IOCON, iocon, MCP_IOCON_PM0 | MCP_IOCON_PM1 | MCP_IOCON_SOF | MCP_IOCON_TRIS0 | MCP_IOCON_TRIS1);
    if (err != ESP_OK) goto fail;

    /* 5. Enable RAM ECC and zero-initialize all 2 KB of Message RAM */
    err = mcp_init_ram_ecc();
    if (err != ESP_OK) goto fail;

    /* 6. Nominal & Data Bit Timing + Auto TDC */
    err = mcp_write_reg_verify(MCP_REG_C1NBTCFG, nbt.reg_val, 0xFFFF7F7FUL);
    if (err != ESP_OK) goto fail;
    err = mcp_write_reg_verify(MCP_REG_C1DBTCFG, dbt.reg_val, 0xFF1F0F0FUL);
    if (err != ESP_OK) goto fail;
    err = mcp_write_reg_verify(MCP_REG_C1TDC, tdc_reg, 0x00037F00UL);
    if (err != ESP_OK) goto fail;

    /* 7. Time Base Counter: 40 MHz / (39 + 1) = 1 MHz (1 us resolution) */
    err = mcp_write_reg_verify(MCP_REG_C1TSCON, (1UL << 16) | 39UL, 0x000103FFUL);
    if (err != ESP_OK) goto fail;

    /* 8. Configure TX FIFO 1 & RX FIFO 2 + Acceptance Filter */
    err = mcp_configure_fifos_locked();
    if (err != ESP_OK) goto fail;
    err = mcp_apply_filter_locked(filter);
    if (err != ESP_OK) goto fail;

    /* 9. Configure C1CON base flags (ISO CRC, wake-up filter, no TXQ/TEF) */
    uint32_t c1con = ((uint32_t)MCP_MODE_CONFIG << MCP_C1CON_REQOP_SHIFT) |
                     MCP_C1CON_ISOCRCEN | MCP_C1CON_WAKFIL | MCP_C1CON_WFT_T11;
    err = mcp_write_reg(MCP_REG_C1CON, c1con);
    if (err != ESP_OK) goto fail;

    /* 10. Enable RX, RXOV, and CERR interrupts on INT pin */
    err = mcp_write_reg(MCP_REG_C1INT, MCP_INT_RXIE | MCP_INT_RXOVIE | MCP_INT_CERRIE);
    if (err != ESP_OK) goto fail;

    /* 11. Transition to Normal (Classic 2.0 / CAN FD) or Listen-Only mode */
    mcp_opmode_t target = s_listen_only ? MCP_MODE_LISTEN_ONLY
                                        : (s_fd_mode ? MCP_MODE_NORMAL_FD : MCP_MODE_NORMAL_20);
    err = mcp_request_mode(target, MCP_MODE_TIMEOUT_MS);
    if (err != ESP_OK) goto fail;

    s_nom_bitrate     = bitrate;
    s_diag.fd_enabled = s_fd_mode;
    s_started         = true;
    rx_queue_clear();
    mcp_unlock();

#ifdef ESP_PLATFORM
    if (!s_rx_task) {
        s_task_run = true;
        BaseType_t ok = xTaskCreate(mcp_rx_task_fn, "mcp2518_rx", 3072, NULL, 6, &s_rx_task);
        if (ok != pdPASS) {
            s_task_run = false;
            return ESP_ERR_NO_MEM;
        }
    }
    (void)gpio_intr_enable(PIN_MCP2518FD_INT);
#endif

    ESP_LOGI(TAG, "MCP2518FD CAN1 ready (%s %lu bps, SPI=%u MHz, DEVID=0x%02lx, listen=%d)",
             s_fd_mode ? "CAN-FD" : "Classic", (unsigned long)bitrate,
             (unsigned)(BOARD_MCP2518FD_SPI_HZ / 1000000U),
             (unsigned long)(s_diag.devid & 0xFFUL), (int)s_listen_only);
    return ESP_OK;

fail:
    s_started = false;
    mcp_unlock();
    return err;
}

static esp_err_t mcp_send(const drv_twai_frame_t *frame, uint32_t timeout_ms)
{
    if (!frame) return ESP_ERR_INVALID_ARG;
    if (!s_started) return ESP_ERR_INVALID_STATE;
    if (s_listen_only) return ESP_ERR_NOT_ALLOWED;

    mcp_lock();
    /* Poll TX FIFO 1 not-full (TFNRFNIF) up to timeout_ms */
    uint32_t sta = 0U;
    uint32_t loops = (timeout_ms == 0U) ? 1U : timeout_ms;
    bool space = false;
    for (uint32_t i = 0U; i < loops; i++) {
        esp_err_t err = mcp_read_reg(MCP_REG_C1FIFOSTA(MCP_TX_FIFO_CH), &sta);
        if (err != ESP_OK) { mcp_unlock(); return err; }
        if ((sta & MCP_FIFOSTA_TFNRFNIF) != 0U) {
            space = true;
            break;
        }
        esp_rom_delay_us(1000);
    }
    if (!space) {
        mcp_unlock();
        return ESP_ERR_TIMEOUT;
    }

    uint32_t ua = 0U;
    esp_err_t err = mcp_read_reg(MCP_REG_C1FIFOUA(MCP_TX_FIFO_CH), &ua);
    if (err != ESP_OK) { mcp_unlock(); return err; }

    bool fd = frame->fd;
    if (fd && !s_fd_mode) {
        mcp_unlock();
        return ESP_ERR_NOT_SUPPORTED; /* CAN1 not in FD mode */
    }
    uint8_t plen = drv_can_frame_len(frame);
    uint8_t dlc;
    if (fd) {
        /* Round up to a legal FD length and pad with 0xCC (ISO 15765-2 padding convention is not implied) */
        dlc = drv_can_len_to_dlc(plen);
        plen = drv_can_dlc_to_len(dlc, true);
    } else {
        dlc = plen;
    }
    uint8_t obj[8 + 64];
    memset(obj, 0, sizeof(obj));
    if (fd) {
        for (size_t i = 0U; i < sizeof(obj) - 8U; i++) obj[8U + i] = 0xCCU;
    }
    uint32_t w0 = encode_id_word(frame->id, frame->extd);
    uint32_t w1 = (uint32_t)dlc |
                  (frame->extd ? (1UL << 4) : 0UL) |
                  ((frame->rtr && !fd) ? (1UL << 5) : 0UL) |
                  ((fd && frame->brs) ? (1UL << 6) : 0UL) |
                  (fd ? (1UL << 7) : 0UL);
    put_le32(&obj[0], w0);
    put_le32(&obj[4], w1);
    memcpy(&obj[8], frame->data, fd ? drv_can_frame_len(frame) : plen);

    size_t obj_len = fd ? (8U + plen) : 16U;
    obj_len = (obj_len + 3U) & ~(size_t)3U; /* RAM writes in 32-bit words */
    err = mcp_write_bytes_raw((uint16_t)(MCP_RAM_START + (ua & 0x0FFFU)), obj, obj_len);
    if (err == ESP_OK) {
        /* Set UINC (bit 8) and TXREQ (bit 9) in byte 1 of C1FIFOCON1 */
        uint8_t trig = 0x03U;
        err = mcp_write_bytes_raw((uint16_t)(MCP_REG_C1FIFOCON(MCP_TX_FIFO_CH) + 1U), &trig, 1U);
    }
    if (err == ESP_OK) s_diag.tx_count++;
    mcp_unlock();
    return err;
}

static esp_err_t mcp_receive(drv_twai_frame_t *frame, uint32_t timeout_ms)
{
    if (!frame) return ESP_ERR_INVALID_ARG;
    if (!s_started) return ESP_ERR_INVALID_STATE;
#ifdef ESP_PLATFORM
    if (!s_rx_queue) return ESP_ERR_INVALID_STATE;
    return (xQueueReceive(s_rx_queue, frame, pdMS_TO_TICKS(timeout_ms)) == pdTRUE)
           ? ESP_OK : ESP_ERR_TIMEOUT;
#else
    (void)timeout_ms;
    if (s_host_q_used == 0U) {
        mcp_lock();
        (void)mcp_drain_rx_and_errors_locked();
        mcp_unlock();
    }
    if (s_host_q_used == 0U) return ESP_ERR_TIMEOUT;
    *frame = s_host_q[s_host_q_tail];
    s_host_q_tail = (s_host_q_tail + 1U) % MCP_RX_QUEUE_DEPTH;
    s_host_q_used--;
    return ESP_OK;
#endif
}

static esp_err_t mcp_clear_rx(void)
{
    mcp_lock();
    rx_queue_clear();
    if (s_started) {
        /* Drain any frames sitting in hardware RX FIFO 2 */
        (void)mcp_drain_rx_and_errors_locked();
        rx_queue_clear();
    }
    mcp_unlock();
    return ESP_OK;
}

static esp_err_t mcp_set_listen_only(bool listen_only)
{
    s_listen_only = listen_only;
    if (!s_started) return ESP_OK;
    mcp_lock();
    mcp_opmode_t target = s_listen_only ? MCP_MODE_LISTEN_ONLY
                                        : (s_fd_mode ? MCP_MODE_NORMAL_FD : MCP_MODE_NORMAL_20);
    esp_err_t err = mcp_request_mode(target, MCP_MODE_TIMEOUT_MS);
    mcp_unlock();
    return err;
}

/* =========================================================================
 * Public Extra APIs (FD Mode, Direct Filters, Diagnostics, Sleep)
 * ========================================================================= */

esp_err_t drv_mcp2518fd_set_fd_mode(bool fd_enable, drv_mcp2518fd_data_bitrate_t data_br)
{
    if (fd_enable && data_br != DRV_MCP_DATA_BITRATE_2M && data_br != DRV_MCP_DATA_BITRATE_5M) {
        return ESP_ERR_INVALID_ARG;
    }
    s_fd_mode = fd_enable;
    if (fd_enable) s_data_bitrate = data_br;
    return ESP_OK;
}

bool drv_mcp2518fd_is_fd_mode(void)
{
    return s_fd_mode;
}

esp_err_t drv_mcp2518fd_set_filter(uint8_t filter_idx, uint32_t id, uint32_t mask,
                                   bool extd, bool match_ide)
{
    if (filter_idx >= 32U) return ESP_ERR_INVALID_ARG;
    if (!s_started) return ESP_ERR_INVALID_STATE;

    uint16_t fltcon_reg = (uint16_t)MCP_REG_C1FLTCON(filter_idx / 4U);
    uint32_t shift      = (uint32_t)(filter_idx % 4U) * 8U;

    mcp_lock();
    uint32_t fltcon = 0U;
    esp_err_t err = mcp_read_reg(fltcon_reg, &fltcon);
    if (err == ESP_OK) {
        /* Disable target filter before updating FLTOBJ/MASK */
        err = mcp_write_reg(fltcon_reg, fltcon & ~(0xFFUL << shift));
    }
    if (err == ESP_OK) {
        uint32_t obj = encode_id_word(id, extd) | (extd ? (1UL << 30) : 0UL);
        uint32_t msk = encode_id_word(mask, extd) | (match_ide ? (1UL << 30) : 0UL);
        err = mcp_write_reg(MCP_REG_C1FLTOBJ(filter_idx), obj);
        if (err == ESP_OK) err = mcp_write_reg(MCP_REG_C1MASK(filter_idx), msk);
    }
    if (err == ESP_OK) {
        uint32_t en = (0x80UL | (uint32_t)MCP_RX_FIFO_CH) << shift;
        err = mcp_write_reg(fltcon_reg, (fltcon & ~(0xFFUL << shift)) | en);
    }
    mcp_unlock();
    return err;
}

esp_err_t drv_mcp2518fd_get_diag(drv_mcp2518fd_diag_t *out_diag)
{
    if (!out_diag) return ESP_ERR_INVALID_ARG;
    mcp_lock();
    if (s_started) {
        uint32_t trec = 0U;
        if (mcp_read_reg(MCP_REG_C1TREC, &trec) == ESP_OK) {
            s_diag.rec     = (uint8_t)(trec & MCP_TREC_REC_MASK);
            s_diag.tec     = (uint8_t)((trec & MCP_TREC_TEC_MASK) >> MCP_TREC_TEC_SHIFT);
            s_diag.bus_off = (trec & MCP_TREC_TXBO) != 0U;
        }
    }
    *out_diag = s_diag;
    mcp_unlock();
    return ESP_OK;
}

esp_err_t drv_mcp2518fd_enter_sleep(void)
{
    /* Silence CAN1 transceiver first (TXD disabled, RXD still active for wake!) */
    (void)drv_sr595_set_bit(SR_BIT_CAN1_S, true);
    if (!s_bus_added) return ESP_OK;

    mcp_lock();
    /* Enable wake-up filter + WAKIE so dominant CAN1 activity pulls INT (IO7) LOW */
    uint32_t c1con = 0U;
    if (mcp_read_reg(MCP_REG_C1CON, &c1con) == ESP_OK) {
        c1con |= (MCP_C1CON_WAKFIL | MCP_C1CON_WFT_T11);
        (void)mcp_write_reg(MCP_REG_C1CON, c1con);
    }
    (void)mcp_write_reg(MCP_REG_C1INT, MCP_INT_WAKIE);
    esp_err_t err = mcp_request_mode(MCP_MODE_SLEEP, MCP_MODE_TIMEOUT_MS);
    s_started = false;
    mcp_unlock();
    return err;
}

#ifndef ESP_PLATFORM
void drv_mcp2518fd_set_mock_spi(drv_mcp_mock_spi_fn_t fn, void *ctx)
{
    s_mock_spi    = fn;
    s_mock_ctx    = ctx;
    s_bus_added   = false;
    s_started     = false;
    s_listen_only = false;
    s_fd_mode     = false;
    s_data_bitrate = DRV_MCP_DATA_BITRATE_2M;
    memset(&s_diag, 0, sizeof(s_diag));
    rx_queue_clear();
}

esp_err_t drv_mcp2518fd_poll_rx_once(void)
{
    return mcp_drain_rx_and_errors_locked();
}
#endif

const od_can_backend_t od_can_backend_mcp2518fd = {
    .name            = "MCP2518FD",
    .check           = mcp_check,
    .silence         = mcp_silence,
    .stop            = mcp_stop,
    .prepare         = mcp_prepare,
    .start           = mcp_start,
    .enable          = mcp_enable,
    .send            = mcp_send,
    .receive         = mcp_receive,
    .clear_rx        = mcp_clear_rx,
    .set_listen_only = mcp_set_listen_only,
    .enter_sleep     = drv_mcp2518fd_enter_sleep,
};

#endif /* CONFIG_OPENDIAG_CAN1_MCP2518FD */
