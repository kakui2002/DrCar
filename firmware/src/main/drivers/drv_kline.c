/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Provenance: Clean-room ESP-IDF UART/GPIO implementation by 郭知秋, Grok Bot.
 *             5-baud init & KWP Fast Init sequences follow muki01/OBD2_K-line_Reader (GPL-3.0).
 *
 * V2.6 K-Line TX path: IO17 K_LINE_TX -> SN74LVC2G14 (U9, channel 2) inverter -> N-MOS Q14
 * pulls K_LINE_BUS low. Net polarity is NOT inverted: IO17 LOW = bus dominant, IO17 HIGH =
 * bus recessive (R74 10k pulls IO17 high while it is an input, R75 100k keeps Q14 off).
 * U16 TLIN1029A is receive-only (TXD tied to 3V3). The path has no dominant time-out, so this
 * driver keeps IO17 HIGH at boot and in sleep and releases a stuck-dominant TX.
 */

#include "drv_kline.h"
#include "drv_sr595.h"
#include "board_pins.h"
#include "opendiag.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "drv_kline";
static bool s_ready = false;
static bool s_boot_done = false;

/* Drive IO17 HIGH (recessive) as a GPIO output. */
static void kline_tx_recessive_gpio(void)
{
    gpio_set_level(PIN_KLINE_TX, 1);
    gpio_config_t cfg = {
        .pin_bit_mask = opendiag_pin_bit(PIN_KLINE_TX),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE, /* R74 10k external pull-up; internal is a harmless backup */
    };
    (void)gpio_config(&cfg);
    gpio_set_level(PIN_KLINE_TX, 1);
}

void drv_kline_boot_idle(void)
{
    if (!OPENDIAG_PIN_VALID(PIN_KLINE_TX)) return;
    /* Release a hold left over from deep sleep, then drive recessive. */
    (void)gpio_hold_dis(PIN_KLINE_TX);
    (void)gpio_deep_sleep_hold_dis();
    kline_tx_recessive_gpio();
    s_boot_done = true;
}

void drv_kline_release_hold(void)
{
    if (!OPENDIAG_PIN_VALID(PIN_KLINE_TX)) return;
    (void)gpio_hold_dis(PIN_KLINE_TX);
    (void)gpio_deep_sleep_hold_dis();
}

void drv_kline_prepare_sleep(void)
{
    if (!OPENDIAG_PIN_VALID(PIN_KLINE_TX)) return;
    if (s_ready) {
        /* UART idle level is HIGH (recessive); keep the driver so K-Line still works after wake. */
        (void)uart_wait_tx_done(BOARD_KLINE_UART_NUM, pdMS_TO_TICKS(100));
    } else {
        kline_tx_recessive_gpio();
    }
    /* Deep sleep powers down the digital GPIO domain; hold IO17 HIGH through it
     * (otherwise the pad relies on the R74 pull-up only). Light sleep keeps the pad driven. */
    if (drv_sr595_is_ready()) {
        (void)drv_sr595_set_bit(SR_BIT_K_LINE_NS, false); /* TLIN1029A receiver sleep */
    }
}

static esp_err_t kline_uart_start(uint32_t baud)
{
    uart_config_t cfg = {
        .baud_rate = (int)baud,
        .data_bits = UART_DATA_8_BITS,
        .parity    = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    esp_err_t err = uart_driver_install(BOARD_KLINE_UART_NUM, 512, 256, 0, NULL, 0);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) return err;
    uart_param_config(BOARD_KLINE_UART_NUM, &cfg);
    /* Pre-set the pad HIGH so attaching the UART cannot glitch the bus dominant. */
    gpio_set_level(PIN_KLINE_TX, 1);
    uart_set_pin(BOARD_KLINE_UART_NUM, PIN_KLINE_TX, PIN_KLINE_RX, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
#if !BOARD_KLINE_TX_INVERTED
    /* V2.6: two inversions (U9 + Q14) => normal UART polarity on TX and RX. */
    uart_set_line_inverse(BOARD_KLINE_UART_NUM, UART_SIGNAL_INV_DISABLE);
#else
    uart_set_line_inverse(BOARD_KLINE_UART_NUM, UART_SIGNAL_TXD_INV | UART_SIGNAL_RXD_INV);
#endif
    /* R73 10k external pull-up on K_LINE_RX (IO18); leave the internal pulls off. */
    gpio_pullup_dis(PIN_KLINE_RX);
    gpio_pulldown_dis(PIN_KLINE_RX);
    return ESP_OK;
}

esp_err_t drv_kline_init(uint32_t baud_rate)
{
    if (!OPENDIAG_PIN_VALID(PIN_KLINE_TX) || !OPENDIAG_PIN_VALID(PIN_KLINE_RX)) {
        ESP_LOGW(TAG, "K-Line pins are GPIO_NUM_NC (placeholder); driver disabled");
        return ESP_ERR_NOT_SUPPORTED;
    }
    if (!s_boot_done) drv_kline_boot_idle();
    (void)gpio_hold_dis(PIN_KLINE_TX);
    /* Enable K-Line transceiver via 74HC595D (K_LINE_NS = HIGH -> active) */
    if (drv_sr595_is_ready()) {
        drv_sr595_set_bit(SR_BIT_K_LINE_NS, true);
    }
    uint32_t baud = (baud_rate == 0U) ? DRV_KLINE_DEFAULT_BAUD : baud_rate;
    esp_err_t err = kline_uart_start(baud);
    if (err == ESP_OK) {
        s_ready = true;
        ESP_LOGI(TAG, "K-Line UART%d (TX=IO%d RX=IO%d) @ %lu bps, normal polarity (V2.6 U9+Q14)",
                 (int)BOARD_KLINE_UART_NUM, (int)PIN_KLINE_TX, (int)PIN_KLINE_RX, (unsigned long)baud);
    }
    return err;
}

esp_err_t drv_kline_deinit(void)
{
    if (!s_ready) return ESP_OK;
    (void)uart_wait_tx_done(BOARD_KLINE_UART_NUM, pdMS_TO_TICKS(100));
    uart_driver_delete(BOARD_KLINE_UART_NUM);
    kline_tx_recessive_gpio();
    if (drv_sr595_is_ready()) {
        drv_sr595_set_bit(SR_BIT_K_LINE_NS, false); /* Sleep */
    }
    s_ready = false;
    return ESP_OK;
}

bool drv_kline_is_ready(void) { return s_ready; }

/* Take IO17 over from the UART for bit-banging, starting recessive. */
static void kline_begin_bitbang(void)
{
    if (s_ready) {
        (void)uart_wait_tx_done(BOARD_KLINE_UART_NUM, pdMS_TO_TICKS(100));
        uart_driver_delete(BOARD_KLINE_UART_NUM);
        s_ready = false;
    }
    gpio_reset_pin(PIN_KLINE_TX);
    kline_tx_recessive_gpio();
    if (drv_sr595_is_ready()) {
        drv_sr595_set_bit(SR_BIT_K_LINE_NS, true);
    }
}

esp_err_t drv_kline_fast_init_pulse(void)
{
    if (!OPENDIAG_PIN_VALID(PIN_KLINE_TX) || !OPENDIAG_PIN_VALID(PIN_KLINE_RX)) {
        return ESP_ERR_NOT_SUPPORTED;
    }
    kline_begin_bitbang();
    vTaskDelay(pdMS_TO_TICKS(300));
    gpio_set_level(PIN_KLINE_TX, 0);
    vTaskDelay(pdMS_TO_TICKS(25));
    gpio_set_level(PIN_KLINE_TX, 1);
    vTaskDelay(pdMS_TO_TICKS(25));

    esp_err_t err = drv_kline_init(DRV_KLINE_DEFAULT_BAUD);
    gpio_set_level(PIN_KLINE_TX, 1); /* harmless if UART owns the pad; keeps recessive otherwise */
    return err;
}

esp_err_t drv_kline_send_5baud(uint8_t address)
{
    if (!OPENDIAG_PIN_VALID(PIN_KLINE_TX) || !OPENDIAG_PIN_VALID(PIN_KLINE_RX)) {
        return ESP_ERR_NOT_SUPPORTED;
    }
    uint8_t bits[10];
    od_kline_5baud_bits(address, bits);

    /* V2.6: 5-baud init is bit-banged directly on IO17 (normal polarity). */
    kline_begin_bitbang();
    vTaskDelay(pdMS_TO_TICKS(300));

    for (int i = 0; i < 10; ++i) {
        gpio_set_level(PIN_KLINE_TX, bits[i] ? 1 : 0);
        vTaskDelay(pdMS_TO_TICKS(200));
    }
    gpio_set_level(PIN_KLINE_TX, 1); /* stop bit is recessive; make sure it is */

    esp_err_t err = drv_kline_init(DRV_KLINE_DEFAULT_BAUD);
    gpio_set_level(PIN_KLINE_TX, 1);
    return err;
}

/* Local echo: K-Line is a single wire, so U16 RXD reproduces every byte we transmit.
 * Read back exactly the transmitted byte and compare; a mismatch means the bus was
 * disturbed (or the ECU answered inside our echo window), which is reported. */
static esp_err_t kline_consume_echo(uint8_t sent)
{
    uint8_t echo = 0;
    int n = uart_read_bytes(BOARD_KLINE_UART_NUM, &echo, 1, pdMS_TO_TICKS(20));
    if (n != 1) {
        ESP_LOGW(TAG, "K-Line echo missing for 0x%02X", sent);
        return ESP_ERR_TIMEOUT;
    }
    if (echo != sent) {
        /* Logged only: some ECUs may answer inside the echo window. */
        ESP_LOGW(TAG, "K-Line echo mismatch: sent 0x%02X, read 0x%02X", sent, echo);
    }
    return ESP_OK;
}

esp_err_t drv_kline_write(const uint8_t *data, size_t len, uint32_t p4_interbyte_ms, bool discard_echo)
{
    if (!s_ready || !data || len == 0U) return ESP_ERR_INVALID_STATE;
    esp_err_t result = ESP_OK;
    for (size_t i = 0; i < len; ++i) {
        int w = uart_write_bytes(BOARD_KLINE_UART_NUM, (const char *)&data[i], 1);
        if (w != 1) {
            gpio_set_level(PIN_KLINE_TX, 1);
            return ESP_FAIL;
        }
        uart_wait_tx_done(BOARD_KLINE_UART_NUM, pdMS_TO_TICKS(50));
        if (discard_echo) {
            esp_err_t e = kline_consume_echo(data[i]);
            if (e != ESP_OK && result == ESP_OK) result = e;
        }
        if (p4_interbyte_ms > 0U && (i + 1U) < len) {
            vTaskDelay(pdMS_TO_TICKS(p4_interbyte_ms));
        }
    }
    return result;
}

int drv_kline_read(uint8_t *buf, size_t max_len, uint32_t timeout_ms)
{
    if (!s_ready || !buf || max_len == 0U) return -1;
    return uart_read_bytes(BOARD_KLINE_UART_NUM, buf, max_len, pdMS_TO_TICKS(timeout_ms));
}

esp_err_t drv_kline_flush_rx(void)
{
    if (!s_ready) return ESP_ERR_INVALID_STATE;
    return uart_flush_input(BOARD_KLINE_UART_NUM);
}

void drv_kline_dominant_watchdog(uint32_t elapsed_ms)
{
    static uint32_t low_ms = 0;
    if (!OPENDIAG_PIN_VALID(PIN_KLINE_TX)) return;
    if (gpio_get_level(PIN_KLINE_TX) != 0) {
        low_ms = 0;
        return;
    }
    low_ms += elapsed_ms;
    if (low_ms < BOARD_KLINE_MAX_DOMINANT_MS) return;

    /* IO17 has been LOW (bus dominant) longer than any legal K-Line symbol sequence. */
    ESP_LOGE(TAG, "K_LINE_TX IO%d dominant for %lu ms -> forcing recessive", (int)PIN_KLINE_TX,
             (unsigned long)low_ms);
    if (s_ready) {
        (void)uart_driver_delete(BOARD_KLINE_UART_NUM);
        s_ready = false;
    }
    kline_tx_recessive_gpio();
    low_ms = 0;
    if (drv_kline_init(DRV_KLINE_DEFAULT_BAUD) != ESP_OK) {
        kline_tx_recessive_gpio();
    }
}

void drv_kline_hold_recessive_for_deep_sleep(void)
{
    if (!OPENDIAG_PIN_VALID(PIN_KLINE_TX)) return;
    drv_kline_prepare_sleep();
    (void)gpio_hold_en(PIN_KLINE_TX);
    (void)gpio_deep_sleep_hold_en();
}
