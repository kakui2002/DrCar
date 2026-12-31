> **Dr.Car v1.0 public release:** this is firmware v0.8 for board V3.0. Prebuilt binaries and flashing instructions are in [../FLASHING.md](../FLASHING.md). The internal project name remains OpenDIAG.

# OpenDIAG ESP32-S3 Firmware & libopendiag

- **作者 / Authors**：郭知秋、Grok Bot（郭知秋, Grok Bot）
- **许可证 / License**：GPL-3.0-or-later（详见 `LICENSE` 与 `THIRD_PARTY.md`）
- **目标平台**：ESP32-S3-WROOM-1-N16R8（16 MB Flash + 8 MB Octal PSRAM），ESP-IDF v5.5.x
- **实现语言**：100% 纯 C（C99/C11，无 C++、无 Arduino、无汇编；仅主机端签名脚本使用 Python）

> **v0.3（CAN 运行时切换）**：支持 CAN0/CAN1 分时切换和双路自动探测。`main/board_pins.h` 已填入 OpenDIAG V2.0 正式引脚（V2.2 仅改走线，引脚相同），`OPENDIAG_PINS_ARE_PLACEHOLDERS` 为 0，各驱动启动时初始化实际硬件。尚未在真实电路板或车辆上测试。

## 板级引脚（V2.6 最终版）

### GPIO

| 信号 | ESP32-S3 GPIO | 说明 |
|---|---|---|
| CAN0_TX / CAN0_RX | IO4 / IO5 | CAN0 |
| CAN1_CS / CAN1_INT | IO6 / IO7 | MCP2518FD（V2.2 起），CAN1 收发器接 MCP2518FD |
| K_LINE_TX / K_LINE_RX | IO17 / IO18 | UART1 |
| J1850_TX_P / J1850_TX_N | IO15 / IO16 | PWM 模式下 TX_N 同步镜像 TX_P；VPW 模式下 TX_N 保持低电平 |
| J1850_VPW_RX / J1850_PWM_RX | IO8 / IO21 | RMT 接收 |
| I2C_SDA / I2C_SCL | IO9 / IO10 | ATECC608B 地址 0x60，J7 扩展 |
| RF_MOSI / RF_SCK / RF_MISO / RF_CSN | IO11 / IO12 / IO13 / IO41 | SPI2；MOSI、SCK 与 74HC595 共用 |
| RF_GDO0 / RF_GDO2 | IO38 / IO39 | CC1101 |
| SR_LATCH / SR_OE_N | IO42 / IO3 | SR_OE_N 低有效，板上 10k 上拉 |
| HS_V / HS_VADJ | IO2 / IO47 | ADC1_CH1（68k/10k，×7.8）/ PWM |
| PWR_HOLD / PWR_BTN_SENSE | IO40 / IO14 | PWR_HOLD 高电平自锁；按键低有效（V2.6 改到 IO14，可唤醒深度睡眠） |
| VBAT_ADC | IO1 | ADC1_CH0，150k/10k 分压，读数 ×16（V2.6） |
| LED_RGB | IO48 | WS2812B |
| USB D- / D+ | IO19 / IO20 | 原生 USB，固件不另作他用 |
| UART0 TX / RX | IO43 / IO44 | 默认 UART0 |
| BOOT | IO0 | 下载按键 |
| 禁用 | IO35 / IO36 / IO37 / IO45 / IO46 | PSRAM 与 Strapping，编译期检查 |

### 74HC595D

两片 74HC595D 级联：IO11（RF_MOSI）→ U20 SER（引脚 14）；U20 QH'（引脚 9）→ SR_CHAIN → U21 SER（引脚 14）；U21 QH' 悬空。SPI 高位在先，先发送 U21 字节（bit 15..8），再发送 U20 字节（bit 7..0）。

| 位序号 | 芯片 | Q 输出 | 芯片引脚 | 网络 |
|---:|---|---|---:|---|
| 0 | U20 | Q0 (QA) | 15 | HS1 |
| 1 | U20 | Q1 (QB) | 1 | HS2 |
| 2 | U20 | Q2 (QC) | 2 | HS3 |
| 3 | U20 | Q3 (QD) | 3 | HS4 |
| 4 | U20 | Q4 (QE) | 4 | HS5 |
| 5 | U20 | Q5 (QF) | 5 | HS6 |
| 6 | U20 | Q6 (QG) | 6 | LS1（同时用作 L-Line 低边驱动） |
| 7 | U20 | Q7 (QH) | 7 | HS_EN |
| 8 | U21 | Q0 (QA) | 15 | J1850_MODE |
| 9 | U21 | Q1 (QB) | 1 | CAN0_S |
| 10 | U21 | Q2 (QC) | 2 | CAN1_S |
| 11 | U21 | Q3 (QD) | 3 | K_LINE_NS |
| 12 | U21 | Q4 (QE) | 4 | GPA0（J6 扩展） |
| 13 | U21 | Q5 (QF) | 5 | GPA1（J6 扩展） |
| 14 | U21 | Q6 (QG) | 6 | GPA2（J6 扩展） |
| 15 | U21 | Q7 (QH) | 7 | GPA3（J6 扩展） |

提供的 13 路顺序中，前 12 路（bit 0..11）与原理图一致。第 13 项 L_LINE_TX 不一致：原理图上没有独立的 L_LINE_TX 网络。bit 12 实际是 U21 Q4 → GPA0（J6 引脚 2），bit 13..15 依次为 GPA1..GPA3。L-Line（OBD 15 脚）由 LS1（U20 Q6，bit 6）经 Q1/Q3、F2 驱动；固件未定义独立的 L-Line 位。以上结果与 V2.1 包内《版本说明_V2.1.md》的 Q 位表及 V2.1 PCB 网表一致。

上电顺序：首先拉高 PWR_HOLD（IO40）；保持 SR_OE_N（IO3）为高，移入并锁存 16 位全 0；锁存成功后才拉低 SR_OE_N。初始化失败时保持输出禁用。

## 目录结构

- `components/libopendiag/`：零依赖可移植纯 C 诊断协议核心库（ISO-TP、OBD-II PID/DTC/VIN、UDS、ISO 9141-2/KWP2000/JOBD、J1850、ELM327 解析器、BLE 二进制帧编解码），含 CMake、单元测试与 CLI 示例
- `main/board_pins.h`：统一引脚定义（V2.0/V2.2 正式引脚）及禁用 GPIO（IO35/36/37/45/46/19/20）编译期检查
- `main/drivers/`：ESP-IDF v5 驱动层（TWAI、K-Line UART、J1850 RMT、74HC595D 移位寄存器、VARIO、CC1101、ATECC608B、WS2812B、软电源/VBAT）
- `main/protocols/`：协议适配与自动探测层（ISO 15765-4、ISO 9141-2、KWP2000、JOBD、J1850 PWM/VPW）
- `main/services/`：OBD-II（Mode 01/03/04/07/0A/09）与 UDS（0x22/0x19/0x14）服务层
- `main/security/`：OTA A/B 分区与回滚、ECDSA P-256 验签、ATECC608B 挑战-应答鉴权、NVS 功能标志
- `main/ble/`：NimBLE GATT 服务（FFF0 ELM327 兼容、自定义 128-bit 二进制高速通道、OTA 服务，LESC Passkey + Bonding）
- `scripts/`：主机端 ECDSA P-256 密钥生成与固件签名脚本
- `docs/`：合并方案、架构说明、BLE 协议说明、烧录说明、已知限制

## 快速构建

### 1. 主机端编译与单元测试（libopendiag）
```bash
cmake -S components/libopendiag -B components/libopendiag/build-host -G Ninja
cmake --build components/libopendiag/build-host
ctest --test-dir components/libopendiag/build-host --output-on-failure
./components/libopendiag/build-host/opendiag_cli
python3 tests/run_can_switch.py
```

### 2. ESP32-S3 固件编译（ESP-IDF v5.5.x）
```bash
# 将路径替换为本地 ESP-IDF v5.5.x 的安装位置
source "$HOME/esp/esp-idf/export.sh"
# 首次配置新工程时执行：idf.py set-target esp32s3
idf.py build
```

更多说明请参阅 `docs/烧录说明.md`、`docs/架构说明.md`、`docs/BLE协议说明.md` 与 `docs/已知限制.md`。
