/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * OpenDIAG Firmware v0.8 — Dual-Bus Raw CAN Sniffer & PSRAM Ring Buffer Logger
 * Authors: 郭知秋, Grok Bot
 */

#include "can_sniffer.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>

static const char *TAG = "can_sniff";

#define SNIFF_RING_PSRAM_CAP    4096U
#define SNIFF_RING_INT_CAP      128U

static SemaphoreHandle_t   s_lock;
static od_sniff_frame_t   *s_ring;
static uint32_t            s_ring_cap;
static uint32_t            s_ring_head; /* write index */
static uint32_t            s_ring_tail; /* read index */
static uint32_t            s_ring_used;

static can_sniff_filter_t  s_filters[CAN_SNIFFER_MAX_FILTERS];
static uint8_t             s_filter_cnt;

static volatile bool       s_running;
static bool                s_listen_only = true;
static bool                s_log_to_file;
static bool                s_stream_ble;
static bool                s_stream_usb;
static od_can_bus_t        s_bus = OD_CAN_BUS0;
static uint8_t             s_bus_mask = CAN_SNIFFER_BUS_MASK_CAN0;
static drv_twai_bitrate_t  s_bitrate = DRV_TWAI_BITRATE_500K;
static drv_twai_bitrate_t  s_bitrate1 = DRV_TWAI_BITRATE_500K;
static bool                s_listen0 = true;
static bool                s_listen1 = true;
static uint32_t            s_rx_count;
static uint32_t            s_dropped_count;
static uint32_t            s_log_bytes;
static FILE               *s_log_fp;
static TaskHandle_t        s_task;

static can_sniffer_cb_t    s_ble_cb;
static void               *s_ble_ctx;
static can_sniffer_cb_t    s_usb_cb;
static void               *s_usb_ctx;

static bool filter_match(const od_sniff_frame_t *f)
{
    if (s_filter_cnt == 0U) return true;
    for (uint8_t i = 0U; i < s_filter_cnt; i++) {
        if (s_filters[i].extd != f->extd) continue;
        if ((f->id & s_filters[i].mask) == (s_filters[i].id & s_filters[i].mask)) {
            return true;
        }
    }
    return false;
}

static void ring_push_locked(const od_sniff_frame_t *f)
{
    if (!s_ring || s_ring_cap == 0U) return;
    if (s_ring_used >= s_ring_cap) {
        /* Overwrite oldest frame */
        s_ring_tail = (s_ring_tail + 1U) % s_ring_cap;
        s_ring_used--;
        s_dropped_count++;
    }
    s_ring[s_ring_head] = *f;
    s_ring_head = (s_ring_head + 1U) % s_ring_cap;
    s_ring_used++;
}

static void dispatch_sniff_frame(uint8_t bus_idx, const drv_twai_frame_t *tf, uint32_t *flush_ctr)
{
        od_sniff_frame_t sf = {
            .ts_us = (uint64_t)esp_timer_get_time(),
            .id    = tf->id,
            .bus   = bus_idx,
            .extd  = tf->extd,
            .rtr   = tf->rtr,
            .dlc   = tf->dlc,
            .len   = tf->len,
            .fd    = tf->fd,
            .brs   = tf->brs,
            .esi   = tf->esi,
        };
        if (!sf.fd && sf.dlc > 8U) sf.dlc = 8U;
        memcpy(sf.data, tf->data, tf->fd ? sizeof(sf.data) : 8U);

        bool matched = false;
        bool do_ble = false;
        bool do_usb = false;
        can_sniffer_cb_t ble_cb = NULL;
        void *ble_ctx = NULL;
        can_sniffer_cb_t usb_cb = NULL;
        void *usb_ctx = NULL;

        if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(10)) == pdTRUE) {
            matched = filter_match(&sf);
            if (matched) {
                s_rx_count++;
                ring_push_locked(&sf);
                if (s_log_to_file && s_log_fp && s_log_bytes < CAN_SNIFFER_LOG_MAX_BYTES) {
                    char line[200]; /* candump FD: up to 64 data bytes */
                    size_t n = od_candump_format_frame(&sf, line, sizeof(line));
                    if (n > 0U && s_log_bytes + n <= CAN_SNIFFER_LOG_MAX_BYTES) {
                        size_t w = fwrite(line, 1, n, s_log_fp);
                        s_log_bytes += (uint32_t)w;
                        if (++(*flush_ctr) >= 32U) {
                            fflush(s_log_fp);
                            *flush_ctr = 0U;
                        }
                    }
                }
                do_ble = s_stream_ble; ble_cb = s_ble_cb; ble_ctx = s_ble_ctx;
                do_usb = s_stream_usb; usb_cb = s_usb_cb; usb_ctx = s_usb_ctx;
            }
            xSemaphoreGive(s_lock);
        }

        if (matched) {
            if (do_ble && ble_cb) ble_cb(&sf, ble_ctx);
            if (do_usb && usb_cb) usb_cb(&sf, usb_ctx);
        }
}

static void sniffer_task_fn(void *arg)
{
    (void)arg;
    uint32_t flush_ctr = 0U;
    for (;;) {
        if (!s_running) {
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }
        uint8_t mask = s_bus_mask;
        bool got_any = false;
        uint32_t wait_ms = (mask == CAN_SNIFFER_BUS_MASK_BOTH) ? 2U : 20U;
        if (mask & CAN_SNIFFER_BUS_MASK_CAN0) {
            drv_twai_frame_t tf;
            if (drv_twai_bus_receive(OD_CAN_BUS0, &tf, wait_ms) == ESP_OK) {
                dispatch_sniff_frame(0U, &tf, &flush_ctr);
                got_any = true;
            }
        }
        if (mask & CAN_SNIFFER_BUS_MASK_CAN1) {
            drv_twai_frame_t tf;
            if (drv_twai_bus_receive(OD_CAN_BUS1, &tf, wait_ms) == ESP_OK) {
                dispatch_sniff_frame(1U, &tf, &flush_ctr);
                got_any = true;
            }
        }
        if (!got_any && mask == CAN_SNIFFER_BUS_MASK_BOTH) {
            vTaskDelay(pdMS_TO_TICKS(2));
        }
    }
}

esp_err_t can_sniffer_init(void)
{
    if (s_lock) return ESP_OK;
    s_lock = xSemaphoreCreateMutex();
    if (!s_lock) return ESP_ERR_NO_MEM;

    s_ring = heap_caps_calloc(SNIFF_RING_PSRAM_CAP, sizeof(od_sniff_frame_t),
                              MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (s_ring) {
        s_ring_cap = SNIFF_RING_PSRAM_CAP;
    } else {
        s_ring = calloc(SNIFF_RING_INT_CAP, sizeof(od_sniff_frame_t));
        s_ring_cap = s_ring ? SNIFF_RING_INT_CAP : 0U;
    }
    if (!s_ring) return ESP_ERR_NO_MEM;

    BaseType_t ok = xTaskCreate(sniffer_task_fn, "can_sniff", 3584, NULL, 5, &s_task);
    if (ok != pdPASS) return ESP_ERR_NO_MEM;

    ESP_LOGI(TAG, "CAN sniffer ready (ring=%lu frames, %lu KB)",
             (unsigned long)s_ring_cap,
             (unsigned long)((s_ring_cap * sizeof(od_sniff_frame_t)) / 1024U));
    return ESP_OK;
}

esp_err_t can_sniffer_set_ble_cb(can_sniffer_cb_t cb, void *ctx)
{
    if (!s_lock) return ESP_ERR_INVALID_STATE;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_ble_cb = cb; s_ble_ctx = ctx;
    xSemaphoreGive(s_lock);
    return ESP_OK;
}

esp_err_t can_sniffer_set_usb_cb(can_sniffer_cb_t cb, void *ctx)
{
    if (!s_lock) return ESP_ERR_INVALID_STATE;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_usb_cb = cb; s_usb_ctx = ctx;
    xSemaphoreGive(s_lock);
    return ESP_OK;
}

esp_err_t can_sniffer_clear_filters(void)
{
    if (!s_lock) return ESP_ERR_INVALID_STATE;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_filter_cnt = 0U;
    xSemaphoreGive(s_lock);
    return ESP_OK;
}

esp_err_t can_sniffer_add_filter(uint32_t id, uint32_t mask, bool extd)
{
    if (!s_lock) return ESP_ERR_INVALID_STATE;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (s_filter_cnt >= CAN_SNIFFER_MAX_FILTERS) {
        xSemaphoreGive(s_lock);
        return ESP_ERR_NO_MEM;
    }
    s_filters[s_filter_cnt].id   = id;
    s_filters[s_filter_cnt].mask = mask;
    s_filters[s_filter_cnt].extd = extd;
    s_filter_cnt++;
    xSemaphoreGive(s_lock);
    return ESP_OK;
}

esp_err_t can_sniffer_start(od_can_bus_t bus, drv_twai_bitrate_t bitrate,
                            bool listen_only, bool log_to_file,
                            bool stream_ble, bool stream_usb)
{
    uint8_t mask = (bus == OD_CAN_BUS1) ? CAN_SNIFFER_BUS_MASK_CAN1 : CAN_SNIFFER_BUS_MASK_CAN0;
    return can_sniffer_start_mask(mask, bitrate, bitrate, listen_only, listen_only,
                                  log_to_file, stream_ble, stream_usb);
}

esp_err_t can_sniffer_start_mask(uint8_t bus_mask,
                                 drv_twai_bitrate_t br0, drv_twai_bitrate_t br1,
                                 bool listen0, bool listen1,
                                 bool log_to_file, bool stream_ble, bool stream_usb)
{
    if (!s_lock) return ESP_ERR_INVALID_STATE;
    if ((bus_mask & CAN_SNIFFER_BUS_MASK_BOTH) == 0U) return ESP_ERR_INVALID_ARG;
    if (s_running) (void)can_sniffer_stop();

    if (br0 == DRV_TWAI_BITRATE_KEEP) br0 = DRV_TWAI_BITRATE_500K;
    if (br1 == DRV_TWAI_BITRATE_KEEP) br1 = DRV_TWAI_BITRATE_500K;

    uint8_t active_mask = 0U;
    esp_err_t last_err = ESP_OK;
    if (bus_mask & CAN_SNIFFER_BUS_MASK_CAN0) {
        (void)drv_twai_bus_set_listen_only(OD_CAN_BUS0, listen0);
        esp_err_t e0 = drv_twai_bus_init(OD_CAN_BUS0, br0, true);
        if (e0 == ESP_OK) active_mask |= CAN_SNIFFER_BUS_MASK_CAN0;
        else last_err = e0;
    }
    if (bus_mask & CAN_SNIFFER_BUS_MASK_CAN1) {
        (void)drv_twai_bus_set_listen_only(OD_CAN_BUS1, listen1);
        esp_err_t e1 = drv_twai_bus_init(OD_CAN_BUS1, br1, true);
        if (e1 == ESP_OK) active_mask |= CAN_SNIFFER_BUS_MASK_CAN1;
        else last_err = e1;
    }
    if (active_mask == 0U) {
        (void)drv_twai_bus_set_listen_only(OD_CAN_BUS0, false);
        (void)drv_twai_bus_set_listen_only(OD_CAN_BUS1, false);
        return (last_err != ESP_OK) ? last_err : ESP_FAIL;
    }

    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_bus_mask    = active_mask;
    s_bus         = (active_mask == CAN_SNIFFER_BUS_MASK_CAN1) ? OD_CAN_BUS1 : OD_CAN_BUS0;
    s_bitrate     = br0;
    s_bitrate1    = br1;
    s_listen0     = listen0;
    s_listen1     = listen1;
    s_listen_only = (active_mask == CAN_SNIFFER_BUS_MASK_CAN1) ? listen1 : listen0;
    s_log_to_file = log_to_file;
    s_stream_ble  = stream_ble;
    s_stream_usb  = stream_usb;
    s_rx_count    = 0U;
    s_dropped_count = 0U;
    if (log_to_file) {
        s_log_fp = fopen(CAN_SNIFFER_LOG_PATH, "a");
        if (s_log_fp) {
            struct stat st;
            s_log_bytes = (stat(CAN_SNIFFER_LOG_PATH, &st) == 0) ? (uint32_t)st.st_size : 0U;
        } else {
            s_log_to_file = false;
            ESP_LOGW(TAG, "Could not open %s for logging", CAN_SNIFFER_LOG_PATH);
        }
    }
    s_running = true;
    xSemaphoreGive(s_lock);

    ESP_LOGI(TAG, "Sniffer started: mask=0x%x CAN0=%lu CAN1=%lu log=%d ble=%d usb=%d",
             (unsigned)active_mask, (unsigned long)br0, (unsigned long)br1,
             (int)s_log_to_file, (int)stream_ble, (int)stream_usb);
    return ESP_OK;
}

esp_err_t can_sniffer_stop(void)
{
    if (!s_lock) return ESP_OK;
    s_running = false;
    vTaskDelay(pdMS_TO_TICKS(30));

    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (s_log_fp) {
        fflush(s_log_fp);
        fclose(s_log_fp);
        s_log_fp = NULL;
    }
    xSemaphoreGive(s_lock);

    if ((s_bus_mask & CAN_SNIFFER_BUS_MASK_CAN0) && s_listen0) {
        (void)drv_twai_bus_set_listen_only(OD_CAN_BUS0, false);
    }
    if ((s_bus_mask & CAN_SNIFFER_BUS_MASK_CAN1) && s_listen1) {
        (void)drv_twai_bus_set_listen_only(OD_CAN_BUS1, false);
    }
    ESP_LOGI(TAG, "Sniffer stopped (rx=%lu, dropped=%lu)",
             (unsigned long)s_rx_count, (unsigned long)s_dropped_count);
    return ESP_OK;
}

bool can_sniffer_is_running(void)
{
    return s_running;
}

void can_sniffer_get_status(can_sniffer_status_t *out_status)
{
    if (!out_status || !s_lock) return;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    out_status->running       = s_running;
    out_status->listen_only   = s_listen_only;
    out_status->log_to_file   = s_log_to_file;
    out_status->stream_ble    = s_stream_ble;
    out_status->stream_usb    = s_stream_usb;
    out_status->bus           = s_bus;
    out_status->bus_mask      = s_bus_mask;
    out_status->bitrate       = s_bitrate;
    out_status->bitrate1      = s_bitrate1;
    out_status->rx_count      = s_rx_count;
    out_status->dropped_count = s_dropped_count;
    out_status->ring_capacity = s_ring_cap;
    out_status->ring_used     = s_ring_used;
    out_status->log_bytes     = s_log_bytes;
    out_status->filter_count  = s_filter_cnt;
    xSemaphoreGive(s_lock);
}

size_t can_sniffer_pop_frames(od_sniff_frame_t *out_frames, size_t max_frames)
{
    if (!out_frames || max_frames == 0U || !s_lock) return 0U;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    size_t n = 0U;
    while (n < max_frames && s_ring_used > 0U) {
        out_frames[n++] = s_ring[s_ring_tail];
        s_ring_tail = (s_ring_tail + 1U) % s_ring_cap;
        s_ring_used--;
    }
    xSemaphoreGive(s_lock);
    return n;
}

/* Pop oldest frames whose encoded records fit in budget bytes; the rest stay queued. */
size_t can_sniffer_pop_frames_fit(od_sniff_frame_t *out_frames, size_t max_frames, size_t budget)
{
    if (!out_frames || max_frames == 0U || !s_lock) return 0U;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    size_t n = 0U;
    while (n < max_frames && s_ring_used > 0U) {
        const od_sniff_frame_t *f = &s_ring[s_ring_tail];
        size_t need = f->fd ? (11U + od_sniff_frame_len(f)) : 17U;
        if (need > budget) break;
        budget -= need;
        out_frames[n++] = *f;
        s_ring_tail = (s_ring_tail + 1U) % s_ring_cap;
        s_ring_used--;
    }
    xSemaphoreGive(s_lock);
    return n;
}

void can_sniffer_clear_ring(void)
{
    if (!s_lock) return;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_ring_head = 0U;
    s_ring_tail = 0U;
    s_ring_used = 0U;
    s_dropped_count = 0U;
    xSemaphoreGive(s_lock);
}

esp_err_t can_sniffer_read_log(uint32_t offset, uint8_t *out_buf, size_t max_len, size_t *out_len)
{
    if (!out_buf || !out_len) return ESP_ERR_INVALID_ARG;
    *out_len = 0U;
    FILE *fp = fopen(CAN_SNIFFER_LOG_PATH, "rb");
    if (!fp) return ESP_ERR_NOT_FOUND;
    if (fseek(fp, (long)offset, SEEK_SET) != 0) {
        fclose(fp);
        return ESP_ERR_INVALID_ARG;
    }
    *out_len = fread(out_buf, 1, max_len, fp);
    fclose(fp);
    return ESP_OK;
}

esp_err_t can_sniffer_clear_log(void)
{
    if (s_running) return ESP_ERR_INVALID_STATE;
    remove(CAN_SNIFFER_LOG_PATH);
    s_log_bytes = 0U;
    return ESP_OK;
}
