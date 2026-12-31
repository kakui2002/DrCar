# 車博士 / Dr.Car / くるまはかせ

[English](README.md) | **简体中文** | [日本語](README.ja.md)

[https://github.com/kakui2002/DrCar](https://github.com/kakui2002/DrCar)

**Designed by GUO ZHIQIU (郭知秋) & Grok Bot**

**公开发布版 v1.0 — 硬件电路板 V3.0 — 固件 v0.8**

> **原型版本：** 本版本已通过设计检查和独立设计复核，但**硬件和固件尚未在实际制造的电路板或真实车辆上测试**。下文电气参数均为设计计算值。建议先少量打样，在台架上验证后再连接车辆。

![Dr.Car 顶视图](hardware/renders/top.png)

## 项目简介

車博士 Dr.Car 是一款开源汽车诊断模块，主控为 ESP32-S3-WROOM-1-N16R8（16 MB Flash、8 MB PSRAM）。
设计用途是读取发动机、变速箱及其他 ECU 的数据，并读取和清除故障码。
模块通过 USB-C 和低功耗蓝牙连接手机或电脑，支持 ELM327 兼容接口和原始 CAN 数据格式。

电路板尺寸为 82 × 74 mm，通过可拆卸的 OBD 延长线连接车辆。
所有元件都位于顶层，可由嘉立创 / JLCPCB 整体贴片生产，无需手工焊接。
硬件只设计一次，后续软件功能可通过蓝牙 OTA 更新。
项目附带电路板 STEP 模型和 DXF 板框，可用于设计 3D 打印外壳。

本硬件基于 [OpenDIAG Hardware](https://github.com/maximus64/opendiag-hardware) 开发，详见[致谢与许可证](#致谢与许可证)。

## 支持的协议与功能

| 协议 / 接口 | 实现方式 |
|---|---|
| OBD-II CAN、ISO 15765（ISO-TP） | 11 位和 29 位标识符；CAN 速率 125/250/500 kbit/s 和 1 Mbit/s；标准 OBD 使用 250 或 500 kbit/s |
| ISO 9141-2 | K 线，支持 5 波特初始化 |
| ISO 14230 KWP2000 | K 线 5 波特慢速初始化和快速初始化；带 L 线驱动电路 |
| SAE J1850 VPW / PWM | 支持两种调制方式 |
| 日本 JOBD | 通过 K 线和 CAN 进行标准 JOBD 诊断 |
| 中国国六 | 通过 CAN / ISO 15765 和 UDS 进行标准排放诊断 |
| UDS，ISO 14229 | 读取数据和故障码；写入及复位服务受权限控制 |
| VARIO | 可切换的高边输出和低边输出，用于连接厂家自定义 OBD 引脚 |

- **双路 CAN：** CAN0 使用 ESP32-S3 内置 TWAI，支持经典 CAN。CAN1 使用独立的 **Microchip MCP2518FD**，支持经典 CAN 和 **CAN FD**，单帧最多 64 字节，数据段速率为 2 或 5 Mbit/s。两路总线可同时工作。
- **上位机接口：** USB-C 默认提供 ELM327 接口，也可切换二进制、SLCAN 和 SavvyCAN GVRET；支持蓝牙诊断和日志记录。
- **蓝牙 OTA：** 通过低功耗蓝牙更新带签名的固件，采用 A/B 分区并支持回滚。
- **扩展接口：** I2C、UART/GPS 和 GPIO 接口，板载 ATECC608B 安全芯片和 433 MHz CC1101 射频模块。当前射频驱动仅支持器件探测。
- **libopendiag：** 可移植的纯 C 诊断库，可集成到 Android、iOS、Windows、macOS 和 Linux 软件中。

部分老款日本车的专用协议，以及特定车型的厂家自定义数据解码，尚未完整实现。详见[已知限制](firmware/src/docs/已知限制.md)。

## 电源设计

- 通过 OBD 第 16 脚从车辆取电，板上没有电池。
- 同时面向 **12 V 乘用车和 24 V 商用车**，具有自恢复保险丝、反接保护和 SMBJ30A 浪涌抑制器件。
- 电子电源开关可在不使用时关闭电路板。计算得出的关机电流为：**12 V 系统最多约 11 µA，24 V 系统约 18 µA**。
- 降压电路提供 5 V 和 3.3 V。烧录时也可由 USB-C 供电，二极管防止车载电源反灌到 USB 主机。
- 固件支持低电压休眠，以及通过 CAN 总线活动或电源键唤醒。

## 仓库目录

| 路径 | 内容 |
|---|---|
| [hardware/](hardware/README.md) | KiCad 9 工程、原理图 PDF、BOM、CPL、Gerber、STEP 和渲染图 |
| [production/](production/README.md) | 完整的嘉立创生产包 |
| [firmware/](firmware/FLASHING.md) | v0.8 固件源码和预编译文件 |
| [docs/](docs/hardware-history.md) | [硬件版本记录](docs/hardware-history.md)、[引脚表](docs/pinout.md)、[复核摘要](docs/reviews.md) |

## 在嘉立创 / JLCPCB 下单

1. **下载同一版本的文件**。如需校验，可使用 [SHA256SUMS](SHA256SUMS)。
2. **查询库存**：根据 [hardware/assembly/BOM_JLCPCB.csv](hardware/assembly/BOM_JLCPCB.csv) 中的立创编号查询。
   **U17（DL-RTC1101-433M 射频模块，立创编号 C381169）在 2026-12-31 只剩 28 片。** 这是当时的记录，下单前请重新确认库存。
3. **上传 PCB 文件**：在[嘉立创](https://www.jlc.com/)或 [JLCPCB](https://jlcpcb.com/)上传 **[hardware/gerbers/DrCar_V3.0_gerber_JLCPCB.zip](hardware/gerbers/DrCar_V3.0_gerber_JLCPCB.zip)**。
   如果使用完整的[生产包](production/OpenDIAG_V3.0_cable_JLCPCB.zip)，请先解压，再上传其中的 `OpenDIAG_V3.0_gerber_JLCPCB.zip`。外层压缩包还包含文档和源文件。
4. **设置 PCB 参数：**

   | 参数 | 值 |
   |---|---|
   | 层数 | 4 层 |
   | 尺寸 | 82 × 74 mm |
   | 板厚 | 1.6 mm |
   | 叠层 | **JLC04161H-7628** |
   | 材料与外观 | FR-4，外层 1 oz 铜；设计采用绿色阻焊、白色丝印 |

   确认 Gerber 预览中包含四层铜：`.gtl`、`.g1`、`.g2`、`.gbl`，以及板框、金属化孔和非金属化孔钻孔文件。
   板上有 11 个孔径为 0.20 mm 的过孔，可能增加制板费用。
5. **选择 SMT 贴片服务**，只贴**顶层**。底层没有元件。
6. **上传贴片文件：** BOM 上传 [BOM_JLCPCB.csv](hardware/assembly/BOM_JLCPCB.csv)，坐标文件上传 [CPL_JLCPCB.csv](hardware/assembly/CPL_JLCPCB.csv)。当前 BOM 共 196 颗贴片元件。
   请直接使用提供的文件。CPL 中的部分旋转角度和坐标已针对嘉立创修正。
7. **付款前检查贴装 3D 预览：**
   - **U3（ESP32-S3 模块）：** 与所有焊盘对齐，包括中间的接地焊盘。
   - **J8（U.FL 天线座）：** 与焊盘对齐。
   - **D6、D7、D8、D9：** 按顶视图、与本文顶部渲染图相同的方向查看，每颗元件单独的一只引脚（第 3 脚）应朝向**右侧**。
   - 如有偏移或装反，请在生产前与嘉立创确认。嘉立创没有 D6、D7 该具体料号的封装图，其方向是参考同系列资料确定的。
8. 建议首批订单为 **5 块电路板，其中 2 块贴片**。

## 烧录固件

1. 安装 esptool：`python3 -m pip install esptool`（Windows：`py -m pip install esptool`）。
2. 断开电路板与车辆的连接。按住 **BOOT**，连接 USB-C，然后松开 **BOOT**。
3. 进入 `firmware/prebuilt/v0.8`，将下面命令中的串口替换为实际串口后执行：

```
python3 -m esptool --chip esp32s3 -p /dev/ttyACM0 -b 460800 --before default_reset --after hard_reset write_flash --flash_mode dio --flash_freq 80m --flash_size 16MB 0x0 bootloader.bin 0x8000 partition-table.bin 0xf000 ota_data_initial.bin 0x20000 opendiag_fw.bin
```

Windows 请使用 `py -m esptool`，串口例如 `COM5`。

| 文件 | 烧录地址 |
|---|---|
| `bootloader.bin` | `0x0` |
| `partition-table.bin` | `0x8000` |
| `ota_data_initial.bin` | `0xF000` |
| `opendiag_fw.bin` | `0x20000` |

校验文件、Windows 操作、蓝牙 OTA 和故障排查见 [firmware/FLASHING.md](firmware/FLASHING.md)。

## 从源码编译

安装 ESP-IDF v5.5.x（本版本使用 v5.5.7），加载环境后执行：

```
cd firmware/src
. "$HOME/esp/esp-idf/export.sh"
idf.py set-target esp32s3
idf.py build
```

编译可移植库：

```
cd firmware/src
cmake -S components/libopendiag -B build-host
cmake --build build-host
ctest --test-dir build-host --output-on-failure
```

## 安全与使用范围

車博士**仅可用于你自己的车辆，或你已获得明确授权进行诊断的车辆**。
不得将本项目用于破解发动机防盗锁、复制钥匙，或绕过防盗锁及其他车辆安全系统。

请在车辆安全停放时进行诊断。清除故障码可能删除排放就绪状态，并掩盖仍需维修的故障。
连接前请核对线缆接线，并遵守当地无线电及车辆相关法规。
本项目不提供任何担保。

## 致谢与许可证

Designed by GUO ZHIQIU (郭知秋) & Grok Bot.

- 硬件：[CERN-OHL-S-2.0](hardware/LICENSE)，基于 [maximus64/opendiag-hardware](https://github.com/maximus64/opendiag-hardware)。
- 固件：[GPL-3.0](firmware/LICENSE)，移植或参考了 [OpenDIAG Arduino](https://github.com/maximus64/opendiag-arduino)、[OBD2 K-Line Reader](https://github.com/muki01/OBD2_K-line_Reader)、[WiCAN](https://github.com/meatpiHQ/wican-fw) 和 [AndrOBD](https://github.com/fr3ts0n/AndrOBD)。

详见 [LICENSE.md](LICENSE.md)。
