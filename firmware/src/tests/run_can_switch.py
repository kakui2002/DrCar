#!/usr/bin/env python3
"""Host-simulation test runner for OpenDIAG v0.7 MCP2518FD & Dual-Bus CAN."""
import os
import subprocess
import tempfile
from pathlib import Path

root = Path(__file__).resolve().parent.parent

MOCK = r'''
#ifndef OPENDIAG_MOCK_ALL_H
#define OPENDIAG_MOCK_ALL_H
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <string.h>

typedef int esp_err_t;
#define ESP_OK                    0
#define ESP_FAIL                  -1
#define ESP_ERR_NO_MEM            0x101
#define ESP_ERR_INVALID_ARG       0x102
#define ESP_ERR_INVALID_STATE     0x103
#define ESP_ERR_INVALID_SIZE      0x104
#define ESP_ERR_NOT_FOUND         0x105
#define ESP_ERR_NOT_SUPPORTED     0x106
#define ESP_ERR_TIMEOUT           0x107
#define ESP_ERR_INVALID_RESPONSE  0x108
#define ESP_ERR_INVALID_CRC       0x109
#define ESP_ERR_NOT_ALLOWED       0x10A
static inline const char *esp_err_to_name(esp_err_t e) { (void)e; return "ERR"; }

#define ESP_LOGI(t, ...) ((void)(t))
#define ESP_LOGW(t, ...) ((void)(t))
#define ESP_LOGE(t, ...) ((void)(t))

typedef int gpio_num_t;
#define GPIO_NUM_NC -1
#define GPIO_NUM_4   4
#define GPIO_NUM_5   5
#define GPIO_NUM_6   6
#define GPIO_NUM_7   7

typedef uint32_t TickType_t;
typedef int BaseType_t;
#define pdTRUE 1
#define pdFALSE 0
#define portMAX_DELAY 0xFFFFFFFFU
#define pdMS_TO_TICKS(ms) (ms)

typedef int portMUX_TYPE;
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(m) ((void)(m))
#define portEXIT_CRITICAL(m)  ((void)(m))

typedef struct { int depth; } StaticSemaphore_t;
typedef StaticSemaphore_t *SemaphoreHandle_t;
static inline SemaphoreHandle_t xSemaphoreCreateRecursiveMutexStatic(StaticSemaphore_t *s) { s->depth = 0; return s; }
static inline BaseType_t xSemaphoreTakeRecursive(SemaphoreHandle_t s, TickType_t t) { (void)t; s->depth++; return pdTRUE; }
static inline BaseType_t xSemaphoreGiveRecursive(SemaphoreHandle_t s) { if (s->depth > 0) s->depth--; return pdTRUE; }

typedef enum { TWAI_MODE_NORMAL = 0, TWAI_MODE_LISTEN_ONLY = 1 } twai_mode_t;
typedef struct {
    twai_mode_t mode;
    gpio_num_t tx_io;
    gpio_num_t rx_io;
    uint32_t rx_queue_len;
    uint32_t tx_queue_len;
} twai_general_config_t;
#define TWAI_GENERAL_CONFIG_DEFAULT(tx, rx, m) { .mode = (m), .tx_io = (tx), .rx_io = (rx), .rx_queue_len = 5, .tx_queue_len = 5 }

typedef struct { uint32_t br; } twai_timing_config_t;
#define TWAI_TIMING_CONFIG_125KBITS() { .br = 125000 }
#define TWAI_TIMING_CONFIG_250KBITS() { .br = 250000 }
#define TWAI_TIMING_CONFIG_500KBITS() { .br = 500000 }
#define TWAI_TIMING_CONFIG_1MBITS()   { .br = 1000000 }

typedef struct { uint32_t acceptance_code; uint32_t acceptance_mask; bool single_filter; } twai_filter_config_t;
typedef struct {
    uint32_t identifier;
    uint32_t extd : 1;
    uint32_t rtr  : 1;
    uint8_t  data_length_code;
    uint8_t  data[8];
} twai_message_t;

esp_err_t twai_driver_install(const twai_general_config_t *, const twai_timing_config_t *, const twai_filter_config_t *);
esp_err_t twai_driver_uninstall(void);
esp_err_t twai_start(void);
esp_err_t twai_stop(void);
esp_err_t twai_transmit(const twai_message_t *, TickType_t);
esp_err_t twai_receive(twai_message_t *, TickType_t);
esp_err_t twai_clear_receive_queue(void);
int64_t   esp_timer_get_time(void);
void      esp_rom_delay_us(uint32_t us);
#endif
'''

BOARD = r'''
#ifndef OPENDIAG_BOARD_PINS_H
#define OPENDIAG_BOARD_PINS_H
#include "mock_all.h"
#define PIN_CAN_TX               GPIO_NUM_4
#define PIN_CAN_RX               GPIO_NUM_5
#define PIN_MCP2518FD_CS         GPIO_NUM_6
#define PIN_MCP2518FD_INT        GPIO_NUM_7
#define BOARD_MCP2518FD_XTAL_HZ  40000000U
#define BOARD_MCP2518FD_SPI_HZ   16000000U
#define SR_BIT_CAN0_S            9U
#define SR_BIT_CAN1_S            10U
#define OPENDIAG_PIN_VALID(p)    ((p) != GPIO_NUM_NC)
static inline uint64_t opendiag_pin_bit(gpio_num_t p) { return (p >= 0) ? (1ULL << (uint32_t)p) : 0ULL; }
#endif
'''

headers = [
    "esp_err.h", "driver/gpio.h", "driver/twai.h", "esp_log.h",
    "esp_rom_sys.h", "freertos/FreeRTOS.h", "freertos/semphr.h",
    "freertos/task.h", "sdkconfig.h", "esp_timer.h",
]

with tempfile.TemporaryDirectory(prefix="opendiag-dual-") as tmp:
    t = Path(tmp)
    (t / "mock_all.h").write_text(MOCK)
    (t / "board_pins.h").write_text(BOARD)
    for h in headers:
        p = t / h
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text('#include "mock_all.h"\n')
    lib = root / "components/libopendiag"

    configs = [
        ("normal", []),
        ("asan_ubsan", ["-fsanitize=address,undefined", "-fno-omit-frame-pointer", "-g"]),
    ]
    for name, extra in configs:
        exe = t / f"test_dual_{name}"
        cmd = [
            os.environ.get("CC", "cc"), "-std=gnu11", "-Wall", "-Wextra", "-Werror",
            "-Wno-unused-parameter",
            "-DCONFIG_OPENDIAG_CAN1_MCP2518FD=1",
            "-DCONFIG_OPENDIAG_MCP2518FD_SPI_CRC=1",
            "-include", str(t / "mock_all.h"),
            "-I", str(t), "-I", str(root / "main"), "-I", str(root / "main/drivers"),
            "-I", str(root / "main/protocols"), "-I", str(lib / "include"),
            str(root / "tests/test_can_dual.c"),
            str(root / "main/drivers/drv_twai.c"),
            str(root / "main/drivers/drv_mcp2518fd.c"),
            str(root / "main/protocols/proto_manager.c"),
        ] + [str(p) for p in sorted((lib / "src").glob("*.c"))] + extra + ["-o", str(exe)]
        subprocess.run(cmd, check=True)
        print(f"Running {name}...")
        subprocess.run([str(exe)], check=True)
