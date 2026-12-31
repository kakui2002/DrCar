/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * OpenDIAG Firmware v0.8 — Pure C (C11) on ESP-IDF v5.5.7 (ESP32-S3-WROOM-1-N16R8)
 * Board V3.0 pinout (opendiag_v30.kicad_pcb; GPIO map identical to V2.6)
 * Authors: 郭知秋, Grok Bot
 */

#include <stdio.h>
#include "esp_log.h"
#include "esp_sleep.h"
#include "esp_timer.h"
#include "nvs_flash.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "opendiag.h"
#include "board_pins.h"
#include "drivers/drv_power.h"
#include "drivers/drv_sr595.h"
#include "drivers/drv_led.h"
#include "drivers/drv_twai.h"
#include "drivers/drv_kline.h"
#include "drivers/drv_j1850.h"
#include "drivers/drv_atecc608b.h"
#include "drivers/drv_cc1101.h"
#include "drivers/drv_vario.h"
#include "protocols/proto_manager.h"
#include "services/uds_service.h"
#include "services/can_sniffer.h"
#include "services/pack_manager.h"
#include "security/feature_flags.h"
#include "security/ota_manager.h"
#include "ble/ble_server.h"
#include "usb/usb_cdc.h"

static const char *TAG = "opendiag";

static void log_init(const char *name, esp_err_t err)
{
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "%s init OK", name);
    } else {
        ESP_LOGE(TAG, "%s init failed: %s", name, esp_err_to_name(err));
    }
}

static void power_monitor_task(void *arg)
{
    (void)arg;
    uint32_t btn_hold_ms  = 0;
    uint32_t low_vbat_sec = 0;
    uint32_t ign_off_sec  = 0;
    int64_t  last_can_rx  = drv_twai_get_last_rx_us();

    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(100));
        drv_kline_dominant_watchdog(100U);

        if (drv_power_button_pressed()) {
            btn_hold_ms += 100;
            ign_off_sec = 0;
            if (btn_hold_ms >= BOARD_PWR_LONG_PRESS_MS) {
                ESP_LOGW(TAG, "Long press detected -> soft power off");
                drv_power_shutdown();
                drv_power_enter_deep_sleep(0);
            }
        } else {
            btn_hold_ms = 0;
        }

        static uint32_t tick_div = 0;
        if (++tick_div >= 10) {
            tick_div = 0;
            drv_power_sleep_cfg_t cfg;
            drv_power_get_sleep_cfg(&cfg);
            uint32_t vbat = drv_power_read_vbat_mv();

            /* 1. Existing low-VBAT hard cutoff protection (soft power off via PWR_HOLD low) */
            if (vbat > 5000U && vbat < cfg.cutoff_vbat_mv) {
                if (++low_vbat_sec >= 60U) {
                    ESP_LOGW(TAG, "VBAT=%lu mV < %u mV for 60s -> soft power off",
                             (unsigned long)vbat, (unsigned)cfg.cutoff_vbat_mv);
                    ble_server_stop();
                    can_sniffer_stop();
                    uds_on_disconnect();
                    drv_power_shutdown();
                    drv_power_enter_deep_sleep(300);
                }
            } else {
                low_vbat_sec = 0;
            }

            /* 2. Anti-drain ignition-off sleep detection:
             *    No CAN traffic for ign_off_idle_sec AND VBAT < ign_off_vbat_mv (~13.0V)
             *    AND neither BLE nor USB host is actively connected. */
            int64_t cur_can_rx = drv_twai_get_last_rx_us();
            bool can_active = (cur_can_rx != last_can_rx);
            last_can_rx = cur_can_rx;

            if (cfg.sleep_mode != DRV_POWER_SLEEP_DISABLED &&
                !can_active && !ble_server_is_connected() && !usb_cdc_is_connected() &&
                vbat > 5000U && vbat < cfg.ign_off_vbat_mv) {
                if (++ign_off_sec >= cfg.ign_off_idle_sec) {
                    ESP_LOGW(TAG, "Ignition-off idle (%lu s, VBAT=%lu mV) -> anti-drain sleep (mode=%u)",
                             (unsigned long)ign_off_sec, (unsigned long)vbat, (unsigned)cfg.sleep_mode);
                    ble_server_stop();
                    can_sniffer_stop();
                    uds_on_disconnect();
                    drv_twai_deinit();
                    bool is_light = (cfg.sleep_mode == DRV_POWER_SLEEP_LIGHT);
                    drv_power_enter_anti_drain_sleep(is_light, cfg.wake_poll_sec);
                    /* Light sleep returns here upon wake (CAN0 RX / button / timer) */
                    ign_off_sec = 0;
                    drv_kline_release_hold();
                    drv_twai_init(DRV_TWAI_BITRATE_500K, true);
                    ble_server_resume();
                }
            } else {
                ign_off_sec = 0;
            }
        }
    }
}

void app_main(void)
{
    /* 0. CRITICAL REQUIREMENT: Self-latch PWR_HOLD HIGH as the very first operation. */
    drv_power_latch_boot();
    /* V2.6: K_LINE_TX (IO17) recessive (HIGH) as early as possible; no dominant time-out in HW. */
    drv_kline_boot_idle();

    /* Latch 74HC595 with CAN0_S (bit 9) = 1 and CAN1_S (bit 10) = 1 (0x0600) while OE_N is HIGH,
     * so both TJA1051 transceivers start SILENT and all other outputs stay 0; only then enable OE_N. */
    esp_err_t sr_err = drv_sr595_init();
    ESP_ERROR_CHECK(drv_twai_lock_init());

    /* 1. Initialize NVS & load anti-drain sleep thresholds */
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);
    drv_power_load_sleep_cfg();

    /* 2. Early power ADC init; if woken from deep sleep by timer, check VBAT >= wake_vbat_mv */
    esp_err_t pwr_err = drv_power_init();
    if (esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_TIMER) {
        drv_power_sleep_cfg_t cfg;
        drv_power_get_sleep_cfg(&cfg);
        uint32_t vbat = drv_power_read_vbat_mv();
        if (!drv_power_button_pressed() && vbat > 5000U && vbat < cfg.wake_vbat_mv) {
            if (vbat < cfg.cutoff_vbat_mv) {
                drv_power_shutdown();
                drv_power_enter_deep_sleep(300);
            }
            drv_power_enter_anti_drain_sleep(false, cfg.wake_poll_sec);
        }
    }

    ESP_LOGI(TAG, "=== OpenDIAG Firmware v0.8 (Pure C11, %s) ===",
             OPENDIAG_PINS_ARE_PLACEHOLDERS ? "Placeholder Pins" : "OpenDIAG V3.0 Pins (Dual CAN)");
    ESP_LOGI(TAG, "Authors: 郭知秋, Grok Bot | libopendiag API: 0x%06lx",
             (unsigned long)od_api_version());

    log_init("74HC595", sr_err);
    log_init("power ADC", pwr_err);
    log_init("WS2812B", drv_led_init());
    drv_led_set_state(DRV_LED_STATE_BOOT);

    /* 3. Confirm OTA rollback status & mount SPIFFS /storage for vehicle packs & CAN logs */
    ota_mgr_confirm_boot_valid();
    log_init("SPIFFS/pack_mgr", pack_mgr_init());

    /* 4. Initialize security & optional peripherals */
    log_init("ATECC608B I2C", drv_atecc608b_init());
    feature_flags_init();
    log_init("CC1101", drv_cc1101_init());
    log_init("VARIO", drv_vario_init());

    /* 5. Initialize vehicle bus drivers with final V2.2 board pins */
    log_init("CAN0 (TWAI)", drv_twai_bus_init(OD_CAN_BUS0, DRV_TWAI_BITRATE_500K, true));
    log_init("CAN1 (MCP2518FD)", drv_twai_bus_init(OD_CAN_BUS1, DRV_TWAI_BITRATE_500K, true));
    log_init("K-Line", drv_kline_init(10400));
    log_init("J1850", drv_j1850_init(DRV_J1850_MODE_PWM));
    proto_manager_init();
    uds_service_init();
    log_init("CAN sniffer", can_sniffer_init());

    /* 6. Start native USB CDC (IO19/20) & NimBLE BLE-only server */
    log_init("USB CDC", usb_cdc_init());
    ESP_ERROR_CHECK(ble_server_init());

    /* 7. Start background power / anti-drain sleep monitor */
    xTaskCreate(power_monitor_task, "pwr_mon", 3584, NULL, 3, NULL);

    ESP_LOGI(TAG, "OpenDIAG v0.8 ready. BLE Passkey = %06lu",
             (unsigned long)ble_server_get_passkey());
}
