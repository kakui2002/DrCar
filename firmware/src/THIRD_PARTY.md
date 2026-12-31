# 第三方开源代码溯源与许可声明（THIRD_PARTY）

- **本项目作者**：郭知秋、Grok Bot（郭知秋, Grok Bot）
- **本项目许可证**：GNU General Public License v3.0 or later（GPL-3.0-or-later）

本项目在遵守上游开源协议与保留原作者版权声明的前提下，合并、移植并重构了以下 4 个 GPL-3.0 开源项目的算法、协议时序或兼容设计，所有 C++/Arduino/Java 上游逻辑均已以纯 C（C99/C11）重新实现或移植。

## 一、上游项目清单

| 上游项目 | 仓库地址 | 参考 Commit | 许可证 | 本项目借鉴/移植内容 |
|---|---|---|---|---|
| **maximus64/opendiag-arduino** | https://github.com/maximus64/opendiag-arduino | `8ed3f619690ce23b8ba43cc160090a7e98176e58` | GPL-3.0-only | J1850 PWM 编解码与 RMT 脉冲时序、CRC-8（poly 0x1D）算法、OpenDIAG 硬件分层思路 |
| **muki01/OBD2_K-line_Reader** | https://github.com/muki01/OBD2_K-line_Reader | `1d9f5695cf2904f36dcc0f58918bc3e35b4805c4` | GPL-3.0 | K-Line 5-baud（7E1 奇偶校验）初始化位序列、KW1/KW2 区分 ISO 9141-2 与 KWP2000 Slow、KWP Fast Init 25ms/25ms 唤醒时序 |
| **meatpiHQ/wican-fw** | https://github.com/meatpiHQ/wican-fw | `b44b3998f4ebf7c4b4eeb8ad12df75738de67c10` | GPL-3.0 | ELM327 AT 命令行为习惯、低电压睡眠阈值监控思路、BLE/OTA 分区布局参考（仅借鉴 GPL 兼容设计，未拷贝专有/非兼容文件） |
| **fr3ts0n/AndrOBD** | https://github.com/fr3ts0n/AndrOBD | `5c1ebc28fa454e6111f6a3a6fe1b28a7d5272532` | GPL-3.0 | OBD-II Mode 01 常用 PID 换算公式、DTC 4 位故障码（P/C/B/U）解码规则、Car Scanner / AndrOBD 的 ELM327 交互兼容性 |

## 二、逐文件溯源表（Per-File Provenance）

### 1. 可移植核心库 `components/libopendiag/`

| 文件路径 | 溯源分类 | 上游对应来源 | 许可证与作者声明 |
|---|---|---|---|
| `include/opendiag.h` | 原创 | 郭知秋、Grok Bot 设计稳定 C ABI | GPL-3.0-or-later |
| `src/od_isotp.c` | 原创（按 ISO 15765-2 规范） | 独立纯 C 状态机实现（SF/FF/CF/FC、BS/STmin、N_As/N_Bs/N_Cr 超时） | GPL-3.0-or-later |
| `src/od_obd.c` | 算法参考 + 纯 C 实现 | PID 换算与 DTC 解码参考 `fr3ts0n/AndrOBD`（`5c1ebc28`） | GPL-3.0-or-later |
| `src/od_uds.c` | 原创（按 ISO 14229-1 规范） | UDS 0x22 / 0x19 / 0x14 编解码与 NRC 7F 处理 | GPL-3.0-or-later |
| `src/od_kwp.c` | 移植 + 重构 | `od_kline_5baud_bits` 与 `od_kline_classify_keywords` 移植自 `muki01/OBD2_K-line_Reader`（`Basic_Code/K_Line.ino`，`1d9f5695`）；ISO 9141-2 / KWP2000 组帧由 郭知秋、Grok Bot 编写 | GPL-3.0-or-later |
| `src/od_j1850.c` | 移植 + 重构 | CRC-8（poly 0x1D）与帧结构参考 `maximus64/opendiag-arduino`（`8ed3f619`） | GPL-3.0-or-later |
| `src/od_elm327.c` | 原创（兼容设计） | 兼容 `fr3ts0n/AndrOBD` 与 `meatpiHQ/wican-fw` 的 ELM327 AT 命令集与输出格式 | GPL-3.0-or-later |
| `src/od_ble_frame.c` | 原创 | 自定义二进制协议帧（`len+type+seq+payload+CRC16-CCITT-FALSE`） | GPL-3.0-or-later |
| `tests/test_libopendiag.c` | 原创 | 郭知秋、Grok Bot 编写 7 组单元测试（70 项断言） | GPL-3.0-or-later |
| `examples/opendiag_cli.c` | 原创 | 郭知秋、Grok Bot 编写主机端 CLI 示例 | GPL-3.0-or-later |
| `include/od_decode.h`, `src/od_decode.c` | 原创（格式思路参考） | 车型解码包引擎：郭知秋、Grok Bot 编写。记录字段的划分思路（服务、PID、字节偏移、长度、位偏移/位长、线性系数、枚举表）参考了 `fr3ts0n/AndrOBD` 的自定义 PID 格式（`customisation/templates/cust_pids.csv`、`cust_conversions.csv`，GPL-3.0）；语法、二进制格式与代码均为新写，未复制 AndrOBD 的任何数据 | GPL-3.0-or-later |
| `packs/example_generic_uds.odp/.odpb`, `packs/changan_eado_plus_template.odp/.odpb` | 原创 | 示例/模板数据，非真实厂商数值；仅标准 SAE J1979 PID 与 ISO 15765-4 法定地址为标准值 | GPL-3.0-or-later |
| `tests/test_decode.c`, `examples/opendiag_decode_cli.c` | 原创 | 郭知秋、Grok Bot 编写的解码引擎单元测试与命令行演示 | GPL-3.0-or-later |
| `scripts/od_pack_convert.py` | 原创 | 主机端车型包校验、编译（.odp → .odpb）与反编译工具 | GPL-3.0-or-later |
| `docs/车型解码包格式.md` | 原创 | 车型解码包格式说明 | GPL-3.0-or-later |

### 2. ESP32-S3 固件层 `main/`

| 文件路径 | 溯源分类 | 上游对应来源 | 许可证 |
|---|---|---|---|
| `main/board_pins.h` | 原创 | 郭知秋、Grok Bot（V2.0/V2.2 正式引脚，含编译期禁用 GPIO 检查） | GPL-3.0-or-later |
| `main/app_main.c` | 原创 | 郭知秋、Grok Bot（启动自锁、安全初始化、任务编排） | GPL-3.0-or-later |
| `main/drivers/drv_twai.{c,h}` | 原创 | ESP-IDF v5 TWAI 驱动封装 | GPL-3.0-or-later |
| `main/drivers/can_backend.h`, `main/drivers/drv_mcp2518fd.c`, `main/Kconfig.projbuild` | 原创 | 郭知秋、Grok Bot；CAN 后端接口及默认关闭的 MCP2518FD 预留桩 | GPL-3.0-or-later |
| `tests/test_can_switch.c`, `tests/run_can_switch.py` | 原创 | 郭知秋、Grok Bot；主机端 CAN 切换模拟测试 | GPL-3.0-or-later |
| `main/drivers/drv_kline.{c,h}` | 移植 + 封装 | 5-baud 与 Fast Init 时序参考 `muki01/OBD2_K-line_Reader`（`1d9f5695`），以 ESP-IDF v5 UART/GPIO 重写 | GPL-3.0-or-later |
| `main/drivers/drv_j1850.{c,h}` | 移植 + 封装 | 脉冲时序参考 `maximus64/opendiag-arduino`（`8ed3f619`），以 ESP-IDF v5 RMT v2 重写 | GPL-3.0-or-later |
| `main/protocols/j1850_common.{c,h}` | 移植 | 移植自 `maximus64/opendiag-arduino`（`8ed3f619`），保留原作者版权声明 | GPL-3.0-only / GPL-3.0-or-later |
| `main/protocols/j1850_pwm_codec.{c,h}` | 移植 | 移植自 `maximus64/opendiag-arduino`（`8ed3f619`），保留原作者版权声明 | GPL-3.0-only / GPL-3.0-or-later |
| `main/protocols/kwp_hw.{c,h}` | 移植 + 适配 | 握手流程移植自 `muki01/OBD2_K-line_Reader`（`1d9f5695`） | GPL-3.0-or-later |
| `main/protocols/proto_manager.{c,h}` | 原创 | 郭知秋、Grok Bot（多协议路由与自动探测） | GPL-3.0-or-later |
| `main/drivers/drv_sr595.{c,h}` | 原创 | 74HC595D 级联移位寄存器安全驱动（影子寄存器、先清零锁存再使能 OE） | GPL-3.0-or-later |
| `main/drivers/drv_vario.{c,h}` | 原创 | VARIO 可调高边电压 PWM/控制封装 | GPL-3.0-or-later |
| `main/drivers/drv_cc1101.{c,h}` | 原创 | CC1101 SPI 探测驱动（读取 PARTNUM/VERSION） | GPL-3.0-or-later |
| `main/drivers/drv_atecc608b.{c,h}` | 原创 | ATECC608B I2C 探测与挑战验签驱动 | GPL-3.0-or-later |
| `main/drivers/drv_led.{c,h}` | 原创 | WS2812B RMT 状态灯驱动 | GPL-3.0-or-later |
| `main/drivers/drv_power.{c,h}` | 原创（思路参考） | 软电源自锁与低电压睡眠监控，低电压睡眠思路参考 `meatpiHQ/wican-fw`（`b44b3998`） | GPL-3.0-or-later |
| `main/services/obd_service.{c,h}` | 原创 | OBD-II Mode 01/03/04（含确认标志）/07/0A/09 服务封装 | GPL-3.0-or-later |
| `main/services/uds_service.{c,h}` | 原创 | UDS 0x22/0x19/0x14 服务封装 | GPL-3.0-or-later |
| `main/security/auth_challenge.{c,h}` | 原创 | 单次有效挑战-应答鉴权（ATECC608B 优先 + 无硬件时开发桩） | GPL-3.0-or-later |
| `main/security/feature_flags.{c,h}` | 原创 | NVS 持久化功能标志解锁 | GPL-3.0-or-later |
| `main/security/ota_manager.{c,h}` | 原创 | ESP-IDF A/B 分区 OTA 与启动自检取消回滚 | GPL-3.0-or-later |
| `main/security/ota_verify.{c,h}` | 原创 | mbedTLS ECDSA P-256 + SHA-256 分区验签 | GPL-3.0-or-later |
| `main/ble/ble_server.{c,h}`, `ble_uuids.h` | 原创 | NimBLE GATT 三服务实现，ELM327 行为兼容 `meatpiHQ/wican-fw` 与 `fr3ts0n/AndrOBD` | GPL-3.0-or-later |

## 三、闭源商业应用提示（GPL-3.0 传染性说明）

1. 本固件及 `libopendiag` 整体遵循 **GPL-3.0** 许可证（因包含来源于 `maximus64/opendiag-arduino`（GPL-3.0-only）与 `muki01/OBD2_K-line_Reader`（GPL-3.0）的移植代码）。
2. 若未来计划将 `libopendiag` 静态链接或嵌入到 **闭源移动端 App（iOS/Android）或商业闭源桌面软件** 中发布，**不能直接使用当前 GPL-3.0 版本的源码**，必须：
   - 要么将 App 同样以 GPL-3.0 开源；
   - 要么对涉及 GPL 上游的协议模块进行 **净室重写（Clean-Room Rewrite）**，仅基于公开标准文档（ISO 15765-2/4、ISO 14229-1、ISO 9141-2、ISO 14230-4、SAE J1850、SAE J1979）重新实现后以宽松协议（如 MIT/Apache-2.0）或自研商业许可发布。
3. 移动端 App 若仅通过蓝牙 BLE（标准 GATT 协议）与运行本固件的硬件设备通信，属于独立进程/独立设备的标准接口通信，不构成衍生作品。
