/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Provenance: OpenDIAG ESP32-S3 board pin configuration (V3.0 hardware, firmware v0.8).
 *             V3.0 (verified against the KiCad netlists of the V2.6 hardware package and
 *             the V3.0 hardware package, schematic and PCB): every ESP32-S3 GPIO, the
 *             74HC595 chain/bit map, transceiver polarities and ADC dividers are identical
 *             to V2.6. Changes since V2.6 that touch firmware-visible nets:
 *               - V2.7/V2.8: U16 TLIN1029A supply/LIN protection (Q15, D31, DZ31, DZ32 36 V,
 *                 R76, R77 5.1k). U16 stays receive-only; no MCU pin involved.
 *               - V2.9: R78 10k pull-up from RF_CSN (IO41) to 3V3; R22 10k -> 2.2M; C39.
 *               - V3.0: D8/D9 LCSC C3706373 -> C85381 (same PESD36VS2UT); TP13 (ESP_BOOT)
 *                 and TP14 (ESP_EN) test pads. No net change.
 *             V2.2 added U22 (MCP2518FDT-E/QBB, 40 MHz XTAL Y1) on shared SPI2
 *             for dedicated CAN1 (CS=IO6, INT=IO7); TWAI drives CAN0 (IO4/IO5) only.
 *             V2.6 (verified against the V2.6 hardware package netlist):
 *               - PWR_BTN_SENSE = IO14 (RTC_GPIO14, ext1 deep-sleep wake, active LOW,
 *                 external 10k pull-up R65); CC1101 RF_CSN = IO41.
 *               - VBAT divider R_VB1 150k / R_VB2 10k => x16.
 *               - K_LINE_TX IO17 -> SN74LVC2G14 (U9 ch.2) inverter -> Q14 N-MOS;
 *                 net polarity non-inverted (LOW = dominant). U16 TLIN1029A RX only.
 *               - J1850_MODE (U21 QA): 0 = PWM, 1 = VPW.
 *             Authors: 郭知秋, Grok Bot.
 *
 * Target: ESP32-S3-WROOM-1-N16R8 (16MB Flash + 8MB Octal PSRAM)
 *
 * Every driver checks OPENDIAG_PIN_VALID(pin) at init time.
 *
 * Forbidden GPIOs (enforced at compile time via _Static_assert below):
 *   - IO35, IO36, IO37: Octal PSRAM internal bus (N16R8)
 *   - IO45, IO46:       Strapping pins
 *   - IO19, IO20:       Native USB D-/D+ (USB Serial/JTAG console)
 */

#ifndef OPENDIAG_BOARD_PINS_H
#define OPENDIAG_BOARD_PINS_H

#include "driver/gpio.h"
#include "hal/adc_types.h"
#include <stdint.h>

#define OPENDIAG_PINS_ARE_PLACEHOLDERS 0
#define OPENDIAG_PIN_VALID(pin)        ((pin) != GPIO_NUM_NC)

static inline uint64_t opendiag_pin_bit(gpio_num_t pin)
{
    return (pin >= 0) ? (1ULL << (uint32_t)pin) : 0ULL;
}

/* --- CAN0 (ESP32-S3 TWAI -> U5 TJA1051T/3) --- */
#define PIN_CAN_TX               GPIO_NUM_4    /* CAN0_TX */
#define PIN_CAN_RX               GPIO_NUM_5    /* CAN0_RX (RTC_GPIO5, deep-sleep wake) */
/* CAN0_S & CAN1_S standby pins are controlled via 74HC595 shift register (bits 9 & 10) */

/* --- CAN1 (U22 MCP2518FDT-E/QBB on SPI2 -> U6 TJA1051T/3) ---
 * V2.2 final: U6 TXD/RXD connect to U22 TXCAN/RXCAN (not ESP32).
 * 40 MHz crystal Y1; CLKO/GPIO0/GPIO1 are NC.
 * Max SPI clock per DS20006027B: min(20 MHz, 0.85 * SYSCLK / 2) = 17 MHz at 40 MHz.
 * 16 MHz = 80 MHz APB / 5 (exact integer divider, <= 17 MHz). */
#define BOARD_MCP2518FD_SPI_HOST BOARD_SPI2_HOST
#define PIN_MCP2518FD_CS         GPIO_NUM_6    /* U22 nCS (R66 10k pull-up on board) */
#define PIN_MCP2518FD_INT        GPIO_NUM_7    /* U22 nINT (active LOW, R67 10k pull-up, RTC_GPIO7, deep-sleep wake) */
#define BOARD_MCP2518FD_XTAL_HZ  40000000U
#define BOARD_MCP2518FD_SPI_HZ   16000000U

/* --- K-Line / L-Line (ISO 9141-2, KWP2000, JOBD) --- */
#define PIN_KLINE_TX             GPIO_NUM_17   /* K_LINE_TX */
#define PIN_KLINE_RX             GPIO_NUM_18   /* K_LINE_RX (R73 10k pull-up to 3V3) */
#define BOARD_KLINE_UART_NUM     UART_NUM_1
/* K_LINE_NS is routed via 74HC595; L-Line uses the LS1 bit (no dedicated L_LINE_TX).
 * V2.6 K-Line TX path: IO17 -> R74 10k pull-up to 3V3 -> U9 SN74LVC2G14 inverter ->
 * Q14 gate (R75 100k pull-down) -> Q14 pulls K_LINE_BUS low. Two inversions: IO17 LOW =
 * bus LOW (dominant), IO17 HIGH = bus recessive. UART uses normal (non-inverted) polarity.
 * No dominant time-out exists on this path: firmware must never leave IO17 LOW. */
#define BOARD_KLINE_TX_INVERTED  0
#define BOARD_KLINE_MAX_DOMINANT_MS 2500U  /* longest legal dominant run: 5-baud start+8 zero bits = 1800 ms */

/* --- SAE J1850 PWM / VPW (RMT TX/RX) --- */
#define PIN_J1850_TX_P           GPIO_NUM_15   /* J1850_TX_P */
#define PIN_J1850_TX_N           GPIO_NUM_16   /* J1850_TX_N */
#define PIN_J1850_VPW_RX         GPIO_NUM_8    /* J1850_VPW_RX */
#define PIN_J1850_PWM_RX         GPIO_NUM_21   /* J1850_PWM_RX */
#define PIN_J1850_TX             PIN_J1850_TX_P
/* J1850_MODE select bit is controlled via 74HC595 shift register (V2.6: 0 = PWM 6.07 V, 1 = VPW 8.03 V) */

/* --- I2C Bus: ATECC608B Secure Element (0x60) + Expansion --- */
#define PIN_I2C_SDA              GPIO_NUM_9    /* I2C_SDA */
#define PIN_I2C_SCL              GPIO_NUM_10   /* I2C_SCL */
#define BOARD_I2C_PORT           I2C_NUM_0
#define BOARD_ATECC608B_ADDR     0x60

/* --- SPI2 Shared Bus: MCP2518FD (CAN1) + CC1101 RF + 2x 74HC595D Chain --- */
#define BOARD_SPI2_HOST          SPI2_HOST
#define BOARD_CC1101_SPI_HOST    BOARD_SPI2_HOST
#define PIN_SPI2_MOSI            GPIO_NUM_11   /* RF_MOSI -> U20 SER / U22 SI */
#define PIN_SPI2_SCK             GPIO_NUM_12   /* RF_SCK  -> U20/21 SRCLK / U22 SCK */
#define PIN_SPI2_MISO            GPIO_NUM_13   /* RF_MISO <- U22 SO / CC1101 SO */
#define PIN_CC1101_MOSI          PIN_SPI2_MOSI
#define PIN_CC1101_SCK           PIN_SPI2_SCK
#define PIN_CC1101_MISO          PIN_SPI2_MISO
#define PIN_CC1101_CS            GPIO_NUM_41   /* RF_CSN (V2.6: moved from IO14; V2.9+: R78 10k pull-up to 3V3) */
#define PIN_CC1101_GDO0          GPIO_NUM_38   /* RF_GDO0 */
#define PIN_CC1101_GDO2          GPIO_NUM_39   /* RF_GDO2 */

/* --- 74HC595D Shift Register Control --- */
#define PIN_SR_LATCH             GPIO_NUM_42   /* SR_LATCH (RCLK) */
#define PIN_SR_OE_N              GPIO_NUM_3    /* SR_OE_N (active LOW, 10k pull-up) */

/* --- VARIO Adjustable High-Side Voltage --- */
#define PIN_VARIO_PWM            GPIO_NUM_47   /* HS_VADJ (PWM) */
#define PIN_VARIO_V_ADC          GPIO_NUM_2    /* HS_V, ADC1_CH1 */
#define BOARD_VARIO_ADC_UNIT     ADC_UNIT_1
#define BOARD_VARIO_ADC_CHANNEL  ADC_CHANNEL_1
#define BOARD_VARIO_MIN_MV       3300U
#define BOARD_VARIO_MAX_MV       16000U
#define BOARD_VARIO_DIV_R1_OHM   68000U        /* R23 */
#define BOARD_VARIO_DIV_R2_OHM   10000U        /* R24 */
/* HS_EN enable bit is controlled via 74HC595 shift register */

/* --- Soft Power & Battery Voltage Sensing --- */
#define PIN_PWR_HOLD             GPIO_NUM_40   /* PWR_HOLD (latched HIGH first at boot) */
#define PIN_PWR_BTN_SENSE        GPIO_NUM_14   /* PWR_BTN_SENSE (V2.6: active LOW, RTC_GPIO14, ext1 wake; R65 10k pull-up) */
#define BOARD_PWR_BTN_ACTIVE_LOW 1
#define BOARD_PWR_LONG_PRESS_MS  2500U
#define BOARD_SLEEP_VBAT_MV      12200U

#define PIN_VBAT_ADC             GPIO_NUM_1    /* VBAT_ADC, ADC1_CH0 */
#define BOARD_VBAT_ADC_UNIT      ADC_UNIT_1
#define BOARD_VBAT_ADC_CHANNEL   ADC_CHANNEL_0
#define BOARD_VBAT_DIV_R1_OHM    150000U       /* R_VB1 (V2.6) */
#define BOARD_VBAT_DIV_R2_OHM    10000U        /* R_VB2 */
#define BOARD_VBAT_DIV_RATIO     ((BOARD_VBAT_DIV_R1_OHM + BOARD_VBAT_DIV_R2_OHM) / BOARD_VBAT_DIV_R2_OHM)

/* --- Status RGB LED & System Pins --- */
#define PIN_STATUS_LED           GPIO_NUM_48   /* LED_RGB (WS2812B) */
#define PIN_BOOT_BTN             GPIO_NUM_0    /* ESP32-S3 standard BOOT strapping button */
#define PIN_UART0_TX             GPIO_NUM_43   /* ESP32-S3 default UART0 TX */
#define PIN_UART0_RX             GPIO_NUM_44   /* ESP32-S3 default UART0 RX */
/* Reserved for native USB; must not be assigned to other peripherals. */
#define PIN_USB_DM               GPIO_NUM_19
#define PIN_USB_DP               GPIO_NUM_20

/* =========================================================================
 * 74HC595D Daisy Chain (16-bit shadow register), verified from the schematic
 *   RF_MOSI (IO11) -> U20 SER (pin 14)
 *   U20 QH' (pin 9) -> SR_CHAIN -> U21 SER (pin 14)
 *   U21 QH' (pin 9) -> NC
 *   - Low byte  (bits  0..7 ) -> U20, shifted SECOND
 *   - High byte (bits  8..15) -> U21, shifted FIRST
 *
 * Boot latch value = 0x0600 (CAN0_S=1, CAN1_S=1, all others 0).
 * ========================================================================= */
#define SR_BIT_HS1               0U    /* U20 Q0 (QA, chip pin 15) */
#define SR_BIT_HS2               1U    /* U20 Q1 (QB, chip pin 1) */
#define SR_BIT_HS3               2U    /* U20 Q2 (QC, chip pin 2) */
#define SR_BIT_HS4               3U    /* U20 Q3 (QD, chip pin 3) */
#define SR_BIT_HS5               4U    /* U20 Q4 (QE, chip pin 4) */
#define SR_BIT_HS6               5U    /* U20 Q5 (QF, chip pin 5) */
#define SR_BIT_LS1               6U    /* U20 Q6 (QG, chip pin 6) */
#define SR_BIT_HS_EN             7U    /* U20 Q7 (QH, chip pin 7) */
#define SR_BIT_J1850_MODE        8U    /* U21 Q0 (QA, chip pin 15) */
#define SR_BIT_CAN0_S            9U    /* U21 Q1 (QB, chip pin 1) */
#define SR_BIT_CAN1_S            10U   /* U21 Q2 (QC, chip pin 2) */
#define SR_BIT_K_LINE_NS         11U   /* U21 Q3 (QD, chip pin 3) */
#define SR_BIT_GPA0              12U   /* U21 Q4 (QE, chip pin 4) */
#define SR_BIT_GPA1              13U   /* U21 Q5 (QF, chip pin 5) */
#define SR_BIT_GPA2              14U   /* U21 Q6 (QG, chip pin 6) */
#define SR_BIT_GPA3              15U   /* U21 Q7 (QH, chip pin 7) */
_Static_assert((SR_BIT_HS1)==0 && (SR_BIT_HS_EN)==7 && (SR_BIT_J1850_MODE)==8 && (SR_BIT_GPA3)==15,
               "74HC595 bit layout mismatch");
/* Boot latch value: both CAN transceivers silent (S = 1), every other output off (0). */
#define BOARD_SR_BOOT_LATCH      ((uint16_t)((1U << SR_BIT_CAN0_S) | (1U << SR_BIT_CAN1_S)))
_Static_assert(BOARD_SR_BOOT_LATCH == 0x0600U, "V3.0 boot latch must be 0x0600 (CAN0_S bit9, CAN1_S bit10)");
_Static_assert(SR_BIT_CAN0_S == 9U && SR_BIT_CAN1_S == 10U && SR_BIT_LS1 == 6U && SR_BIT_K_LINE_NS == 11U,
               "V3.0 74HC595 bit positions changed");

/* =========================================================================
 * Compile-Time Guard: Forbidden ESP32-S3 GPIOs
 *   - IO35, IO36, IO37: Octal PSRAM
 *   - IO45, IO46:       Strapping pins
 *   - IO19, IO20:       Native USB D-/D+
 * ========================================================================= */
#define OPENDIAG_IS_FORBIDDEN_GPIO(p) \
    ((p) == 35 || (p) == 36 || (p) == 37 || (p) == 45 || (p) == 46 || (p) == 19 || (p) == 20)

#define OPENDIAG_ASSERT_PIN_SAFE(p) \
    _Static_assert(!OPENDIAG_IS_FORBIDDEN_GPIO(p), "Forbidden ESP32-S3 GPIO (PSRAM/Strapping/USB) assigned: " #p)

OPENDIAG_ASSERT_PIN_SAFE(PIN_CAN_TX);
OPENDIAG_ASSERT_PIN_SAFE(PIN_CAN_RX);
OPENDIAG_ASSERT_PIN_SAFE(PIN_MCP2518FD_CS);
OPENDIAG_ASSERT_PIN_SAFE(PIN_MCP2518FD_INT);
OPENDIAG_ASSERT_PIN_SAFE(PIN_KLINE_TX);
OPENDIAG_ASSERT_PIN_SAFE(PIN_KLINE_RX);
OPENDIAG_ASSERT_PIN_SAFE(PIN_J1850_TX_P);
OPENDIAG_ASSERT_PIN_SAFE(PIN_J1850_TX_N);
OPENDIAG_ASSERT_PIN_SAFE(PIN_J1850_VPW_RX);
OPENDIAG_ASSERT_PIN_SAFE(PIN_J1850_PWM_RX);
OPENDIAG_ASSERT_PIN_SAFE(PIN_I2C_SDA);
OPENDIAG_ASSERT_PIN_SAFE(PIN_I2C_SCL);
OPENDIAG_ASSERT_PIN_SAFE(PIN_SPI2_MOSI);
OPENDIAG_ASSERT_PIN_SAFE(PIN_SPI2_SCK);
OPENDIAG_ASSERT_PIN_SAFE(PIN_SPI2_MISO);
OPENDIAG_ASSERT_PIN_SAFE(PIN_CC1101_CS);
OPENDIAG_ASSERT_PIN_SAFE(PIN_CC1101_GDO0);
OPENDIAG_ASSERT_PIN_SAFE(PIN_CC1101_GDO2);
OPENDIAG_ASSERT_PIN_SAFE(PIN_SR_LATCH);
OPENDIAG_ASSERT_PIN_SAFE(PIN_SR_OE_N);
OPENDIAG_ASSERT_PIN_SAFE(PIN_VARIO_PWM);
OPENDIAG_ASSERT_PIN_SAFE(PIN_VARIO_V_ADC);
OPENDIAG_ASSERT_PIN_SAFE(PIN_PWR_HOLD);
OPENDIAG_ASSERT_PIN_SAFE(PIN_PWR_BTN_SENSE);
OPENDIAG_ASSERT_PIN_SAFE(PIN_VBAT_ADC);
OPENDIAG_ASSERT_PIN_SAFE(PIN_STATUS_LED);
OPENDIAG_ASSERT_PIN_SAFE(PIN_BOOT_BTN);
OPENDIAG_ASSERT_PIN_SAFE(PIN_UART0_TX);
OPENDIAG_ASSERT_PIN_SAFE(PIN_UART0_RX);

/* V3.0 board (pin map unchanged since V2.6): every pin is assigned and no GPIO is used twice. */
_Static_assert(OPENDIAG_PINS_ARE_PLACEHOLDERS == 0, "Final board pins required");
_Static_assert((PIN_VBAT_ADC) == (BOARD_VBAT_ADC_CHANNEL) + 1 && BOARD_VBAT_ADC_UNIT == ADC_UNIT_1, "VBAT ADC channel mismatch");
_Static_assert((PIN_VARIO_V_ADC) == (BOARD_VARIO_ADC_CHANNEL) + 1 && BOARD_VARIO_ADC_UNIT == ADC_UNIT_1, "HS_V ADC channel mismatch");
_Static_assert(PIN_USB_DM == GPIO_NUM_19 && PIN_USB_DP == GPIO_NUM_20, "Native USB pins changed");
/* V2.6 pin moves (still valid on V3.0) */
_Static_assert(PIN_PWR_BTN_SENSE == GPIO_NUM_14, "V2.6: PWR_BTN_SENSE must be IO14");
_Static_assert(PIN_CC1101_CS == GPIO_NUM_41, "V2.6: RF_CSN must be IO41");
/* ESP32-S3 RTC GPIOs are IO0..IO21: the power button must be able to wake deep sleep via ext1. */
_Static_assert(PIN_PWR_BTN_SENSE <= 21 && PIN_CAN_RX <= 21 && PIN_MCP2518FD_INT <= 21,
               "Deep-sleep ext1 wake source is not an RTC GPIO");
_Static_assert(BOARD_PWR_BTN_ACTIVE_LOW == 1, "V2.6 power button is active LOW (D29 to GND via SW2)");
_Static_assert(BOARD_VBAT_DIV_R1_OHM == 150000U && BOARD_VBAT_DIV_R2_OHM == 10000U, "V2.6 VBAT divider must be 150k/10k (x16)");
_Static_assert(BOARD_KLINE_TX_INVERTED == 0, "V2.6 K-Line TX net polarity is non-inverted");

_Static_assert(OPENDIAG_PIN_VALID(PIN_CAN_TX), "Unassigned board pin: PIN_CAN_TX");
_Static_assert(OPENDIAG_PIN_VALID(PIN_CAN_RX), "Unassigned board pin: PIN_CAN_RX");
_Static_assert(OPENDIAG_PIN_VALID(PIN_MCP2518FD_CS), "Unassigned board pin: PIN_MCP2518FD_CS");
_Static_assert(OPENDIAG_PIN_VALID(PIN_MCP2518FD_INT), "Unassigned board pin: PIN_MCP2518FD_INT");
_Static_assert(OPENDIAG_PIN_VALID(PIN_KLINE_TX), "Unassigned board pin: PIN_KLINE_TX");
_Static_assert(OPENDIAG_PIN_VALID(PIN_KLINE_RX), "Unassigned board pin: PIN_KLINE_RX");
_Static_assert(OPENDIAG_PIN_VALID(PIN_J1850_TX_P), "Unassigned board pin: PIN_J1850_TX_P");
_Static_assert(OPENDIAG_PIN_VALID(PIN_J1850_TX_N), "Unassigned board pin: PIN_J1850_TX_N");
_Static_assert(OPENDIAG_PIN_VALID(PIN_J1850_VPW_RX), "Unassigned board pin: PIN_J1850_VPW_RX");
_Static_assert(OPENDIAG_PIN_VALID(PIN_J1850_PWM_RX), "Unassigned board pin: PIN_J1850_PWM_RX");
_Static_assert(OPENDIAG_PIN_VALID(PIN_I2C_SDA), "Unassigned board pin: PIN_I2C_SDA");
_Static_assert(OPENDIAG_PIN_VALID(PIN_I2C_SCL), "Unassigned board pin: PIN_I2C_SCL");
_Static_assert(OPENDIAG_PIN_VALID(PIN_SPI2_MOSI), "Unassigned board pin: PIN_SPI2_MOSI");
_Static_assert(OPENDIAG_PIN_VALID(PIN_SPI2_SCK), "Unassigned board pin: PIN_SPI2_SCK");
_Static_assert(OPENDIAG_PIN_VALID(PIN_SPI2_MISO), "Unassigned board pin: PIN_SPI2_MISO");
_Static_assert(OPENDIAG_PIN_VALID(PIN_CC1101_CS), "Unassigned board pin: PIN_CC1101_CS");
_Static_assert(OPENDIAG_PIN_VALID(PIN_CC1101_GDO0), "Unassigned board pin: PIN_CC1101_GDO0");
_Static_assert(OPENDIAG_PIN_VALID(PIN_CC1101_GDO2), "Unassigned board pin: PIN_CC1101_GDO2");
_Static_assert(OPENDIAG_PIN_VALID(PIN_SR_LATCH), "Unassigned board pin: PIN_SR_LATCH");
_Static_assert(OPENDIAG_PIN_VALID(PIN_SR_OE_N), "Unassigned board pin: PIN_SR_OE_N");
_Static_assert(OPENDIAG_PIN_VALID(PIN_VARIO_PWM), "Unassigned board pin: PIN_VARIO_PWM");
_Static_assert(OPENDIAG_PIN_VALID(PIN_VARIO_V_ADC), "Unassigned board pin: PIN_VARIO_V_ADC");
_Static_assert(OPENDIAG_PIN_VALID(PIN_PWR_HOLD), "Unassigned board pin: PIN_PWR_HOLD");
_Static_assert(OPENDIAG_PIN_VALID(PIN_PWR_BTN_SENSE), "Unassigned board pin: PIN_PWR_BTN_SENSE");
_Static_assert(OPENDIAG_PIN_VALID(PIN_VBAT_ADC), "Unassigned board pin: PIN_VBAT_ADC");
_Static_assert(OPENDIAG_PIN_VALID(PIN_STATUS_LED), "Unassigned board pin: PIN_STATUS_LED");
_Static_assert(OPENDIAG_PIN_VALID(PIN_BOOT_BTN), "Unassigned board pin: PIN_BOOT_BTN");
_Static_assert(OPENDIAG_PIN_VALID(PIN_UART0_TX), "Unassigned board pin: PIN_UART0_TX");
_Static_assert(OPENDIAG_PIN_VALID(PIN_UART0_RX), "Unassigned board pin: PIN_UART0_RX");

/* Uniqueness check via bitmask popcount (29 distinct pins assigned). */
#define OPENDIAG_ALL_PINS_MASK ( \
    (1ULL << PIN_CAN_TX) | (1ULL << PIN_CAN_RX) | \
    (1ULL << PIN_MCP2518FD_CS) | (1ULL << PIN_MCP2518FD_INT) | \
    (1ULL << PIN_KLINE_TX) | (1ULL << PIN_KLINE_RX) | \
    (1ULL << PIN_J1850_TX_P) | (1ULL << PIN_J1850_TX_N) | \
    (1ULL << PIN_J1850_VPW_RX) | (1ULL << PIN_J1850_PWM_RX) | \
    (1ULL << PIN_I2C_SDA) | (1ULL << PIN_I2C_SCL) | \
    (1ULL << PIN_SPI2_MOSI) | (1ULL << PIN_SPI2_SCK) | (1ULL << PIN_SPI2_MISO) | \
    (1ULL << PIN_CC1101_CS) | (1ULL << PIN_CC1101_GDO0) | (1ULL << PIN_CC1101_GDO2) | \
    (1ULL << PIN_SR_LATCH) | (1ULL << PIN_SR_OE_N) | \
    (1ULL << PIN_VARIO_PWM) | (1ULL << PIN_VARIO_V_ADC) | \
    (1ULL << PIN_PWR_HOLD) | (1ULL << PIN_PWR_BTN_SENSE) | \
    (1ULL << PIN_VBAT_ADC) | (1ULL << PIN_STATUS_LED) | \
    (1ULL << PIN_BOOT_BTN) | (1ULL << PIN_UART0_TX) | (1ULL << PIN_UART0_RX))
_Static_assert(__builtin_popcountll(OPENDIAG_ALL_PINS_MASK) == 29, "Duplicate GPIO detected in board_pins.h");

#endif /* OPENDIAG_BOARD_PINS_H */
