# Pin map — board V3.0 / firmware v0.8

Authoritative sources: the [schematic](../hardware/schematic/DrCar_V3.0_schematic.pdf), the KiCad PCB and [firmware/src/main/board_pins.h](../firmware/src/main/board_pins.h).

## ESP32-S3 (U3)

| Signal | GPIO | Notes |
|---|---|---|
| BOOT | 0 | Active low |
| VBAT_ADC | 1 | 150 kΩ / 10 kΩ divider; multiply ADC voltage by 16 |
| HS_V | 2 | 68 kΩ / 10 kΩ divider |
| SR_OE_N | 3 | Active-low shift-register output enable; 10 kΩ pull-up |
| CAN0 TX / RX | 4 / 5 | ESP32-S3 TWAI, classic CAN |
| CAN1 CS / INT | 6 / 7 | MCP2518FD |
| J1850 VPW RX | 8 | |
| I2C SDA / SCL | 9 / 10 | ATECC608B at 0x60 and J7 |
| SPI2 MOSI / SCK / MISO | 11 / 12 / 13 | Shared by MCP2518FD, CC1101 and shift registers (MOSI/SCK) |
| PWR_BTN_SENSE | 14 | Active low; deep-sleep wake |
| J1850 TX P / N | 15 / 16 | |
| K-Line TX / RX | 17 / 18 | TX passes through an inverter and MOSFET; overall polarity is unchanged |
| USB D− / D+ | 19 / 20 | Native USB Serial/JTAG |
| J1850 PWM RX | 21 | |
| RF GDO0 / GDO2 | 38 / 39 | CC1101 |
| PWR_HOLD | 40 | High keeps power on |
| RF CSN | 41 | CC1101; R78 10 kΩ pull-up |
| SR_LATCH | 42 | |
| UART0 TX / RX | 43 / 44 | Debug logs, 115200 baud |
| HS_VADJ | 47 | VARIO adjustment PWM |
| LED_RGB | 48 | WS2812B |
| Unused / reserved | 35, 36, 37, 45, 46 | Octal PSRAM and strapping pins |

## Shift registers

U20 and U21 are cascaded 74HC595 devices. At startup, firmware latches `0x0600` before enabling the outputs.

| Bit | Device | Output | Signal |
|---:|---|---|---|
| 0 | U20 | Q0 | HS1 |
| 1 | U20 | Q1 | HS2 |
| 2 | U20 | Q2 | HS3 |
| 3 | U20 | Q3 | HS4 |
| 4 | U20 | Q4 | HS5 |
| 5 | U20 | Q5 | HS6 |
| 6 | U20 | Q6 | LS1 (also L-Line low-side driver) |
| 7 | U20 | Q7 | HS_EN |
| 8 | U21 | Q0 | J1850_MODE |
| 9 | U21 | Q1 | CAN0_S |
| 10 | U21 | Q2 | CAN1_S |
| 11 | U21 | Q3 | K_LINE_NS |
| 12 | U21 | Q4 | GPA0 |
| 13 | U21 | Q5 | GPA1 |
| 14 | U21 | Q6 | GPA2 |
| 15 | U21 | Q7 | GPA3 |

- J1850_MODE: **0 = PWM, 1 = VPW**.
- CAN0_S / CAN1_S: **high = silent mode**.

## J5 — detachable OBD cable

The table shows the corresponding standard OBD pins. Verify the wiring of the extension cable before connecting it to a vehicle.

| OBD pin | Net |
|---:|---|
| 1 | Not connected |
| 2 | J1850 bus + |
| 3 | HS_OUT_1 |
| 4 | Ground |
| 5 | Signal ground |
| 6 | CAN0 H |
| 7 | K-Line |
| 8 | Not connected |
| 9 | HS_OUT_2 |
| 10 | J1850 bus − |
| 11 | HS_OUT_3 |
| 12 | HS_OUT_4 |
| 13 | HS_OUT_5 |
| 14 | CAN0 L |
| 15 | LS_OUT_1 / L-Line |
| 16 | Vehicle battery supply (12 V or 24 V) |

## Expansion connectors

| Connector | Pin assignments |
|---|---|
| J1 | USB-C |
| J2 UART/GPS | 1: +3V3; 2: UART_TX; 3: UART_RX; 4: GND |
| J3 auxiliary CAN1 | 1: CAN1 H; 2: CAN1 L; 3: GND |
| J6 GPIO | 1: +3V3; 2: GPA0; 3: GPA1; 4: GPA2; 5: GPA3; 6: GND |
| J7 I2C | 1: +3V3; 2: I2C SDA; 3: I2C SCL; 4: GND |
| J8 | U.FL antenna connector for the 433 MHz radio |

## Test points

| Test point | Signal | Test point | Signal |
|---|---|---|---|
| TP1 | +3V3 | TP8 | PWR_HOLD |
| TP2 | GND | TP9 | +BATT |
| TP3 | CAN0 H | TP10 | +5V |
| TP4 | CAN0 L | TP11 | CAN1 H |
| TP5 | K-Line | TP12 | CAN1 L |
| TP6 | UART TX | TP13 | ESP_BOOT |
| TP7 | UART RX | TP14 | ESP_EN |
