# OpenDIAG v0.5 BLE 与 USB 通信协议说明

- **版本**：v0.5
- **作者**：郭知秋、Grok Bot
- **传输通道**：
  - **BLE（NimBLE，ESP32-S3）**：LESC 6 位 Passkey 配对绑定、MTU 256（≥247）、支持 2M PHY
  - **原生 USB CDC（IO19/IO20）**：虚拟串口，默认 ELM327 模式，支持 `ATUSB ELM|BIN|GVRET|SLCAN` 切换，或由 SavvyCAN 发送 `0xE7 0xE7` 自动切入 GVRET 模式

---

## 一、BLE GATT 服务总览（向后兼容 v0.1~v0.3）

1. **ELM327 兼容服务（UUID `0xFFF0`）**：兼容 Car Scanner、AndrOBD
   - `0xFFF1`（Notify）：设备 → 手机/电脑
   - `0xFFF2`（Write / Write Without Response，需加密认证）：手机/电脑 → 设备
2. **自定义高速二进制服务（128-bit UUID）**
   - Service: `4FAFC201-1FB5-459E-8FCC-C5C9C331914B`
   - TX (Write): `4FAFC202-1FB5-459E-8FCC-C5C9C331914B`
   - RX (Notify): `4FAFC203-1FB5-459E-8FCC-C5C9C331914B`
3. **固件 OTA 服务（128-bit UUID）**
   - Service: `4FAFC301-1FB5-459E-8FCC-C5C9C331914B`
   - Control: `4FAFC302-...`, Data: `4FAFC303-...`, Progress (Notify): `4FAFC304-...`

---

## 二、ELM327 扩展 AT 命令（BLE `FFF0` 与 USB ELM 模式通用）

标准 ELM327 命令（`ATZ/ATE0/ATL0/ATS0/ATH0/ATRV/ATSP0..9/ATDP/AT@1` 及 `01/02/03/06/07/09/0A` 十六进制 OBD 请求）完全保持兼容，另新增以下 OpenDIAG 扩展命令：

| 命令 | 说明 |
|---|---|
| `ATCANBUS ?` / `ATCANBUS A` / `ATCANBUS 0[:baud]` / `ATCANBUS 1[:baud]` | 查询 / 自动 / 手动切换 CAN0 或 CAN1（支持 125000/250000/500000/1000000） |
| `ATSNIFF ?` / `START` / `STOP` / `CLEAR` | 查询抓包状态 / 开始静默抓包 / 停止 / 清空缓冲与日志 |
| `ATPACK LIST` | 列出 `/storage` 中已存 `.odpb` 车型包（`*` 表示已加载到 PSRAM） |
| `ATPACK AUTO` | 读取 Mode 09 PID 02 VIN 并自动加载匹配的车型包 |
| `ATPACK LOAD <name>` / `ATPACK UNLOAD <name>` | 手动加载 / 卸载指定车型包 |
| `ATPACK DEC <key>` | 使用已加载车型包请求并解码指定信号 |
| `ATPACK DTC <code>` | 查询已加载车型包中的厂家故障码说明 |
| `ATSLEEP ?` / `ATSLEEP MODE <0|1|2>` | 查询防亏电休眠参数 / 切换休眠模式（0=禁用, 1=Deep, 2=Light） |
| `ATUSB ELM|BIN|GVRET|SLCAN` | （仅 USB 串口）切换原生 USB CDC 工作模式 |

---

## 三、高速二进制帧格式（BLE 高速服务与 USB Binary 模式共用）

帧结构（小端序，总长 `6 + len` 字节，`len <= 236`）：
`[len_lo][len_hi][type][seq][payload ... (len B)][crc16_lo][crc16_hi]`
- **CRC-16**：CCITT-FALSE（初值 `0xFFFF`，多项式 `0x1021`），覆盖 `len(2) + type(1) + seq(1) + payload(len)`。
- **应答帧**：`type = 0x80 | req_type`，`payload[0] = status`（`0x00` 成功，`0x09` 未授权，`0xFF` CRC/帧错误），其后为应答数据。

### 命令表（v0.5 完整列表）

| Type | 名称 | 请求 Payload | 说明 |
|---|---|---|---|
| `0x01` | `PING` | 空 | 返回 API 版本、当前协议、VBAT(mV)、功能位掩码 |
| `0x02` | `SET_PROTOCOL` | `[proto]` | 切换或自动检测协议（`0`=AUTO, `1..9`） |
| `0x03` | `OBD_REQ` | `[mode ...]` | 发送原始 OBD 请求（禁止直接发 Mode 04） |
| `0x04` | `UDS_SET_ADDR` | `[tx_id(4)][rx_id(4)][extd(1)]` | 设置 UDS ECU 收发 CAN ID |
| `0x05` | `UDS_REQ` | `[sid ...]` | 发送 UDS 报文（写/执行 SID 需先通过 `0x11` 鉴权；禁止直接发 `0x14`） |
| `0x06` | `CLEAR_DTC_AUTH` | `[mode][0xA5][group?][auth_resp...]` | 带 `0xA5` 确认标志 + ATECC608B 鉴权的清码 |
| `0x07` | `AUTH_GET_CHALLENGE` | 空 | 生成 32 字节一次性挑战随机数（30s 有效） |
| `0x08` | `FEATURE_UNLOCK` | `[mask(8)][auth_resp...]` | 解锁功能位 |
| `0x0A` | `HW_PROBE` | 空 | 探测 CC1101 与 ATECC608B 硬件状态 |
| `0x0B` | `CAN_BUS` | 空 / `[0xFF]` / `[bus(1), baud?(4)]` | 查询或切换 CAN0 / CAN1 |
| `0x0C` | `SNIFFER` | `[sub ...]` | `00`状态 `01`启动(`bus,baud4,flags`) `02`停止 `03`清过滤 `04`加过滤(`id4,mask4,extd`) `05`读缓冲(最多8帧) `06`读日志(`off4`) `07`清日志 |
| `0x0D` | `PACK_MGR` | `[sub ...]` | `00`列表 `01`上传开始(`sz4,crc4,name`) `02`上传块(`off4,data`) `03`上传完成 `04`加载 `05`删除 `06`VIN自动选包 `07`解码信号(`lang,key`) `08`查DTC(`lang,code`) |
| `0x0E` | `OBD_EXT` | `[02 pid frame]` 或 `[06 mid]` | OBD Mode 02 冻结帧 / Mode 06 监控结果结构化查询 |
| `0x0F` | `UDS_CTRL` | `[10 sess]` / `[3E spr]` / `[27 act lvl ...]` / `[11 rst]` | UDS 会话控制（自动启停保活）、TesterPresent、SecurityAccess、ECUReset |
| `0x10` | `SLEEP_CFG` | 空（查询）或 11 字节配置 | 读写 NVS 防亏电休眠参数（idle_s, ign_mv, wake_mv, cut_mv, poll_s, mode） |
| `0x11` | `WRITE_AUTH` | 空（查询）/`[00]`撤销/`[ttl4,resp32+]` | 通过 ATECC608B 挑战-应答开启/查询/撤销 UDS 写/执行权限 |
| `0xF1` | `EVT_SNIFF_FRAME` | （设备主动推送）经典帧 `[ts4][id4][flags_dlc1][data8]`（17 字节）；v0.7 CAN FD 帧 `[ts4][id4][flags_dlc1][len1][fdflags1][data len]` | 实时 CAN 抓包通知帧 |


---

## v0.6 协议增量说明（V2.2 双路 CAN / MCP2518FD）

- **ELM327 扩展命令**：
  - `ATCANBUS0` / `ATCANBUS1` / `ATCANBUS?`：切换/查询当前诊断总线；返回格式新增后端标识，如 `CAN1(MCP2518FD) 500000 MANUAL READY`。切换选中总线**不再关闭另一路 CAN**。
  - `ATCANFD?` / `ATCANFD 0` / `ATCANFD 2M` / `ATCANFD 5M`：查询或设置 CAN1（MCP2518FD）工作在 Classic CAN 2.0（默认）或 CAN FD（2M / 5M 数据段 + Auto TDC）。
  - `ATSNIFF START0` / `ATSNIFF START1` / `ATSNIFF STARTBOTH`：分别启动 CAN0、CAN1 或 **CAN0+CAN1 双路并发** 抓包。
- **二进制命令 `0x0C`（CAN Sniffer）子命令 `0x01`（START）**：
  - `payload[1]`（bus 字段）现支持：`0` = CAN0（TWAI）、`1` = CAN1（MCP2518FD）、`2` = **双路同时抓包**（上报帧 flags bit4 自动标记 `bus=0/1`）。
- **USB SavvyCAN GVRET**：
  - `GET_CANBUS` 独立回报 CAN0 与 CAN1 的开启状态、波特率与监听标志；
  - `SETUP_CANBUS` 同时解析 `c0_cfg` 与 `c1_cfg`，可独立或同时开启两路总线；
  - `BUILD_CAN` 按帧内 `bus` 字段（0 或 1）向对应总线发帧。

## v0.7 协议增量说明（CAN FD 64 字节）
- 经典 CAN 帧的 `0xF1` 事件与 `0x0C/05` 读缓冲记录格式不变（17 字节）。
- CAN FD 帧：`flags_dlc1` 的 bit5（0x20）置 1 表示 FD，低 4 位为 DLC 码（0～15）；随后 1 字节 `len`（实际字节数 0～64）、1 字节 `fdflags`（bit0=BRS，bit1=ESI），再跟 `len` 字节数据。
- `0x0C/05` 读缓冲：一个响应最多 235 字节记录区，放不下的帧保留在环形缓冲中，响应第 1 字节为本次实际返回的帧数。
