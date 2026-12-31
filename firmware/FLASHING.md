# Flashing firmware v0.8

These binaries are for **Dr.Car board V3.0**, with an **ESP32-S3-WROOM-1-N16R8** (16 MB flash, 8 MB octal PSRAM).
The firmware has not yet been tested on a real board or vehicle.

| File | Offset |
|---|---|
| `bootloader.bin` | `0x0` |
| `partition-table.bin` | `0x8000` |
| `ota_data_initial.bin` | `0xF000` |
| `opendiag_fw.bin` | `0x20000` |

## 1. Prepare

From the repository root, install esptool and verify the binaries.

Linux/macOS:
~~~
python3 -m pip install esptool
cd firmware/prebuilt/v0.8
sha256sum -c SHA256SUMS
~~~

On macOS, use `shasum -a 256 -c SHA256SUMS`.
On Windows PowerShell, from the repository root:
~~~
py -m pip install esptool
cd firmware/prebuilt/v0.8
Get-FileHash .\*.bin -Algorithm SHA256
Get-Content .\SHA256SUMS
~~~

Use a USB data cable. If the board does not appear as a serial port, hold **BOOT** (SW1), connect USB-C or press **RESET**, then release **BOOT**.
TP13 (BOOT) and TP14 (EN) are available for testing; holding TP13 at GND while resetting or powering the board enters download mode.
Disconnect the vehicle during initial bench flashing.

Ports are typically `COM5` on Windows, `/dev/ttyACM0` on Linux and `/dev/cu.usbmodem*` on macOS.

## 2. Flash all four files

Run from `firmware/prebuilt/v0.8` and replace the port with your own.

Linux/macOS:
~~~
python3 -m esptool --chip esp32s3 -p /dev/ttyACM0 -b 460800 --before default_reset --after hard_reset write_flash --flash_mode dio --flash_freq 80m --flash_size 16MB 0x0 bootloader.bin 0x8000 partition-table.bin 0xf000 ota_data_initial.bin 0x20000 opendiag_fw.bin
~~~

Windows:
~~~
py -m esptool --chip esp32s3 -p COM5 -b 460800 --before default_reset --after hard_reset write_flash --flash_mode dio --flash_freq 80m --flash_size 16MB 0x0 bootloader.bin 0x8000 partition-table.bin 0xf000 ota_data_initial.bin 0x20000 opendiag_fw.bin
~~~

If flashing fails at 460800 baud, retry with `-b 115200`.
USB Serial/JTAG may disconnect and reappear after reset.

## 3. Update only the application

Use this only when the existing partition table is the same:
~~~
python3 -m esptool --chip esp32s3 -p /dev/ttyACM0 -b 460800 write_flash 0x20000 opendiag_fw.bin
~~~

## 4. After flashing

- USB-C provides the ELM327-compatible command interface by default. `ATUSB ELM`, `ATUSB BIN`, `ATUSB GVRET` and `ATUSB SLCAN` switch USB modes.
- Debug logs: **TP6 = TX (GPIO43)**, **TP7 = RX (GPIO44)**, **TP2 = GND**, 3.3 V logic, 115200 baud.
- Each device generates and stores its own BLE pairing passkey. Read it from the UART0 boot log.

## 5. BLE OTA

BLE OTA uses ECDSA P-256 signatures and A/B partitions with rollback.
The supplied `opendiag_fw.bin` is the application image for initial USB flashing.
For OTA, sign an application with [src/scripts/sign_firmware.py](src/scripts/sign_firmware.py) using the private key corresponding to the public key in the installed firmware.
The included public key is a development key. For your own deployment, generate a new key pair with `src/scripts/gen_signing_key.sh`, rebuild, and flash that build over USB first.
Never publish the private key.
See [BLE protocol documentation](src/docs/BLE协议说明.md).
