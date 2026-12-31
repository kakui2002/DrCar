/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Provenance: Clean-room pure-C implementation by 郭知秋, Grok Bot.
 *             Low-voltage sleep threshold pattern inspired by meatpiHQ/wican-fw (GPL-3.0).
 */

#ifndef OPENDIAG_DRV_POWER_H
#define OPENDIAG_DRV_POWER_H

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

typedef enum {
    DRV_POWER_SLEEP_DISABLED = 0,
    DRV_POWER_SLEEP_DEEP     = 1, /* Deep sleep: wakes on CAN0 RX (IO5), CAN1 INT (IO7), button (IO14) ext1 + timer VBAT poll */
    DRV_POWER_SLEEP_LIGHT    = 2, /* Light sleep: wakes on CAN0 RX (IO5), CAN1 INT (IO7), button (IO14), timer */
} drv_power_sleep_mode_t;

typedef struct {
    uint16_t ign_off_idle_sec; /* Seconds with no CAN RX before ignition-off sleep (default 300) */
    uint16_t ign_off_vbat_mv;  /* VBAT below this + no CAN RX = engine off (default 13000 mV) */
    uint16_t wake_vbat_mv;     /* VBAT above this = alternator running / wake (default 13200 mV) */
    uint16_t cutoff_vbat_mv;   /* Low-VBAT hard cutoff (default 11800 mV) */
    uint16_t wake_poll_sec;    /* Periodic timer wake interval during sleep (default 30 s) */
    uint8_t  sleep_mode;       /* drv_power_sleep_mode_t */
} drv_power_sleep_cfg_t;

/* MUST be called as the very first operation in app_main() to self-latch PWR_HOLD (IO40) HIGH */
void      drv_power_latch_boot(void);

esp_err_t drv_power_init(void);
/* Returns 0 if the ADC is unavailable or the read fails. */
uint32_t  drv_power_read_vbat_mv(void);
esp_err_t drv_power_read_hs_v_mv(uint32_t *mv);
bool      drv_power_button_pressed(void);
void      drv_power_shutdown(void);
void      drv_power_enter_deep_sleep(uint32_t wake_timer_sec);

/* Anti-drain sleep configuration (persisted in NVS "opendiag_pwr") */
void      drv_power_load_sleep_cfg(void);
void      drv_power_get_sleep_cfg(drv_power_sleep_cfg_t *out_cfg);
esp_err_t drv_power_save_sleep_cfg(const drv_power_sleep_cfg_t *cfg);

/* Enter anti-drain sleep with outputs off, transceivers silent, and CAN/VBAT/button wake.
 * For light sleep, returns ESP_OK after wake. For deep sleep, does not return. */
esp_err_t drv_power_enter_anti_drain_sleep(bool light_sleep, uint32_t wake_poll_sec);

#endif /* OPENDIAG_DRV_POWER_H */
