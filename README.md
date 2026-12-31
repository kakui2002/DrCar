# 車博士 / Dr.Car / くるまはかせ

**English** | [简体中文](README.zh-CN.md) | [日本語](README.ja.md)

[https://github.com/kakui2002/DrCar](https://github.com/kakui2002/DrCar)

**Designed by GUO ZHIQIU (郭知秋) & Grok Bot**

**Public release v1.0 — hardware board V3.0 — firmware v0.8**

> **Prototype status:** This release has passed design checks and independent design reviews, but **neither the hardware nor the firmware has been tested on a manufactured board or a real vehicle**. All electrical figures below are design calculations. Start with a small prototype order and validate the board on a bench before connecting it to a vehicle.

![Dr.Car top view](hardware/renders/top.png)

## What it is

Dr.Car is an open-source vehicle diagnostic module built around the ESP32-S3-WROOM-1-N16R8 (16 MB flash, 8 MB PSRAM).
It is designed to read engine, transmission and other ECU data, and to read and clear diagnostic trouble codes.
It communicates with phones and computers through USB-C and Bluetooth Low Energy, using an ELM327-compatible interface or raw CAN formats.

The 82 × 74 mm board connects to the vehicle through a detachable OBD extension cable.
All components are mounted on the top side, so the board can be factory-assembled by JLCPCB / 嘉立创 without hand soldering.
The full hardware is designed once; additional software features can be delivered later through BLE firmware updates.
A board STEP model and DXF outline are included for designing a 3D-printed enclosure.

The hardware is derived from [OpenDIAG Hardware](https://github.com/maximus64/opendiag-hardware). See [Credits and license](#credits-and-license).

## Protocols and features

| Protocol / interface | Implementation |
|---|---|
| OBD-II over CAN, ISO 15765 (ISO-TP) | 11-bit and 29-bit identifiers, 125/250/500 kbit/s and 1 Mbit/s CAN; standard OBD uses 250 or 500 kbit/s |
| ISO 9141-2 | K-Line with 5-baud initialization |
| ISO 14230 KWP2000 | K-Line, slow 5-baud and fast initialization; L-Line drive circuit |
| SAE J1850 VPW / PWM | Both modulation modes |
| Japanese JOBD | Standard JOBD diagnostics over K-Line and CAN |
| China VI (国六) | Standard emissions diagnostics over CAN / ISO 15765 and UDS |
| UDS, ISO 14229 | Read data and fault codes; write and reset services are gated |
| VARIO | Switchable high-side outputs and a low-side output for manufacturer-specific OBD pins |

- **Dual CAN:** CAN0 uses the ESP32-S3 TWAI controller (classic CAN). CAN1 uses a dedicated **Microchip MCP2518FD**, which supports classic CAN and **CAN FD** with payloads up to 64 bytes and data rates of 2 or 5 Mbit/s. Both buses can operate concurrently.
- **Host interfaces:** USB-C ELM327 (default), binary, SLCAN and SavvyCAN GVRET; BLE diagnostics and logging.
- **BLE OTA:** Signed firmware updates over Bluetooth Low Energy, with A/B partitions and rollback.
- **Expansion:** I2C, UART/GPS and GPIO connectors, an ATECC608B security chip and a 433 MHz CC1101 radio module. The radio driver currently supports device detection only.
- **libopendiag:** Portable C diagnostic library for integration into Android, iOS, Windows, macOS and Linux software.

Proprietary protocols used by some older Japanese vehicles, and manufacturer-specific decoding for individual vehicles, are not fully implemented.
See [known limitations](firmware/src/docs/已知限制.md) (Chinese).

## Power design

- Power comes from the vehicle through OBD pin 16. There is no on-board battery.
- Designed for **12 V passenger vehicles and 24 V commercial vehicles**, with a resettable fuse, reverse-polarity protection and an SMBJ30A surge suppressor.
- An electronic power switch turns the board off when it is not in use. Calculated off-state current is **at most about 11 µA on 12 V and about 18 µA on 24 V systems**.
- Buck conversion supplies 5 V and 3.3 V logic. The board can also be powered from USB-C for flashing; diodes prevent the vehicle supply from feeding back into the USB host.
- Firmware supports low-voltage sleep and wake-up from CAN activity or the power button.

## Repository layout

| Path | Contents |
|---|---|
| [hardware/](hardware/README.md) | KiCad 9 project, schematic PDF, BOM, CPL, Gerbers, STEP and renders |
| [production/](production/README.md) | Complete JLCPCB production bundle |
| [firmware/](firmware/FLASHING.md) | Firmware v0.8 source and prebuilt binaries |
| [docs/](docs/hardware-history.md) | [Hardware history](docs/hardware-history.md), [pin map](docs/pinout.md), [review summary](docs/reviews.md) |

## Ordering from JLCPCB / 嘉立创

1. **Download the files** from this same release. Verify them with [SHA256SUMS](SHA256SUMS) if desired.
2. **Check component availability** in the JLCPCB parts library using the LCSC numbers in [hardware/assembly/BOM_JLCPCB.csv](hardware/assembly/BOM_JLCPCB.csv).
   **U17, the DL-RTC1101-433M radio module (LCSC C381169), had only 28 pieces in stock on 2026-12-31.** This is a historical count; check current stock before ordering.
3. **Upload the PCB files** at [JLCPCB](https://jlcpcb.com/) or [嘉立创](https://www.jlc.com/): upload **[hardware/gerbers/DrCar_V3.0_gerber_JLCPCB.zip](hardware/gerbers/DrCar_V3.0_gerber_JLCPCB.zip)**.
   If you use the full [production bundle](production/OpenDIAG_V3.0_cable_JLCPCB.zip), extract it first and upload the inner `OpenDIAG_V3.0_gerber_JLCPCB.zip`. The outer bundle also contains documentation and source files.
4. **Set the PCB options:**

   | Option | Value |
   |---|---|
   | Layers | 4 |
   | Dimensions | 82 × 74 mm |
   | Thickness | 1.6 mm |
   | Stackup | **JLC04161H-7628** |
   | Material / finish | FR-4, 1 oz outer copper; green solder mask and white silkscreen as designed |

   Confirm that the Gerber viewer shows all four copper layers: `.gtl`, `.g1`, `.g2`, `.gbl`, plus the board outline and both plated and non-plated drill files.
   The board contains 11 vias with a 0.20 mm drill, which may increase the fabrication price.
5. **Enable PCB assembly** and select **top side only**. No components are mounted on the bottom.
6. **Upload assembly data:** [BOM_JLCPCB.csv](hardware/assembly/BOM_JLCPCB.csv) as the BOM and [CPL_JLCPCB.csv](hardware/assembly/CPL_JLCPCB.csv) as the placement file. The current BOM contains 196 assembled parts.
   Use these files as supplied. The CPL includes rotations and position corrections specific to JLCPCB.
7. **Inspect the assembly 3D preview before paying:**
   - **U3 (ESP32-S3 module):** aligned with its pads, including the center ground pad.
   - **J8 (U.FL antenna socket):** aligned with its pads.
   - **D6, D7, D8 and D9:** with the board viewed from the top in the same orientation as the top render, the single pin of each device (pin 3) must face **right**.
   - If anything is displaced or reversed, resolve it with JLCPCB before production. D6 and D7 orientation was inferred from related-family data because JLCPCB did not provide a footprint drawing for that exact part.
8. A suggested first prototype order is **5 bare boards, with 2 assembled**.

## Flashing firmware

1. Install esptool: `python3 -m pip install esptool` (Windows: `py -m pip install esptool`).
2. Disconnect the board from the vehicle. Hold **BOOT**, connect USB-C, then release **BOOT**.
3. Go to `firmware/prebuilt/v0.8` and run the following command, replacing the serial port:

```
python3 -m esptool --chip esp32s3 -p /dev/ttyACM0 -b 460800 --before default_reset --after hard_reset write_flash --flash_mode dio --flash_freq 80m --flash_size 16MB 0x0 bootloader.bin 0x8000 partition-table.bin 0xf000 ota_data_initial.bin 0x20000 opendiag_fw.bin
```

On Windows, use `py -m esptool` and a port such as `COM5`.

| File | Flash offset |
|---|---|
| `bootloader.bin` | `0x0` |
| `partition-table.bin` | `0x8000` |
| `ota_data_initial.bin` | `0xF000` |
| `opendiag_fw.bin` | `0x20000` |

See [firmware/FLASHING.md](firmware/FLASHING.md) for checksum verification, Windows instructions, BLE OTA and troubleshooting.

## Building from source

Install ESP-IDF v5.5.x (v5.5.7 was used for this release), load its environment, then:

```
cd firmware/src
. "$HOME/esp/esp-idf/export.sh"
idf.py set-target esp32s3
idf.py build
```

For the portable library:

```
cd firmware/src
cmake -S components/libopendiag -B build-host
cmake --build build-host
ctest --test-dir build-host --output-on-failure
```

## Safety and permitted use

Use Dr.Car **only on vehicles you own or are explicitly authorized to diagnose**.
Do not use this project to crack immobilizers, clone keys, or bypass immobilizer, anti-theft or other vehicle security systems.

Perform diagnostics with the vehicle parked safely. Clearing trouble codes can erase emissions-readiness data and conceal faults that still need repair.
Verify cable wiring before connecting the board, and comply with local radio and vehicle regulations.
The project is provided without warranty.

## Credits and license

Designed by GUO ZHIQIU (郭知秋) & Grok Bot.

- Hardware: [CERN-OHL-S-2.0](hardware/LICENSE), derived from [maximus64/opendiag-hardware](https://github.com/maximus64/opendiag-hardware).
- Firmware: [GPL-3.0](firmware/LICENSE), with portions and references from [OpenDIAG Arduino](https://github.com/maximus64/opendiag-arduino), [OBD2 K-Line Reader](https://github.com/muki01/OBD2_K-line_Reader), [WiCAN](https://github.com/meatpiHQ/wican-fw) and [AndrOBD](https://github.com/fr3ts0n/AndrOBD).

See [LICENSE.md](LICENSE.md) for details.
