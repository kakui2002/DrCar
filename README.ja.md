# 車博士 / Dr.Car / くるまはかせ

[English](README.md) | [简体中文](README.zh-CN.md) | **日本語**

[https://github.com/kakui2002/DrCar](https://github.com/kakui2002/DrCar)

**Designed by GUO ZHIQIU (郭知秋) & Grok Bot**

**公開版 v1.0 — 基板 V3.0 — ファームウェア v0.8**

> **試作版です。** 設計チェックと独立した設計レビューは実施済みですが、**ハードウェアもファームウェアも、実物の基板や実車ではまだテストされていません**。以下の電気的な値は設計上の計算値です。最初は少量を発注し、車両に接続する前にベンチで動作を確認してください。

![Dr.Car 上面図](hardware/renders/top.png)

## 概要

車博士 Dr.Car（くるまはかせ）は、ESP32-S3-WROOM-1-N16R8（16 MB Flash、8 MB PSRAM）を搭載したオープンソースの車両診断モジュールです。
エンジン、トランスミッション、その他の ECU のデータ読み取りと、故障コードの読み取り・消去を目的としています。
USB-C および Bluetooth Low Energy でスマートフォンや PC に接続でき、ELM327 互換インターフェースと生の CAN 通信に対応しています。

基板サイズは 82 × 74 mm で、取り外し可能な OBD 延長ケーブルで車両に接続します。
すべての部品が表面に配置されているため、JLCPCB（嘉立創）に実装を一括発注でき、手はんだ付けは不要です。
ハードウェアは全機能を備えた構成で固定し、今後のソフトウェア機能は BLE 経由のファームウェア更新で追加できます。
3D プリント製ケースを設計できるよう、基板の STEP モデルと DXF 外形データを同梱しています。

ハードウェアは [OpenDIAG Hardware](https://github.com/maximus64/opendiag-hardware) を基にしています。詳しくは[クレジットとライセンス](#クレジットとライセンス)をご覧ください。

## 対応プロトコルと機能

| プロトコル / インターフェース | 内容 |
|---|---|
| OBD-II CAN、ISO 15765（ISO-TP） | 11 ビット / 29 ビット ID。CAN 通信速度 125/250/500 kbit/s、1 Mbit/s。標準 OBD は 250 または 500 kbit/s |
| ISO 9141-2 | K-Line、5 baud 初期化 |
| ISO 14230 KWP2000 | K-Line の 5 baud 低速初期化と高速初期化。L-Line 駆動回路あり |
| SAE J1850 VPW / PWM | 両方の変調方式に対応 |
| 日本の JOBD | K-Line と CAN による標準的な JOBD 診断 |
| 中国6（国六） | CAN / ISO 15765 と UDS による標準的な排出ガス診断 |
| UDS、ISO 14229 | データと故障コードの読み取り。書き込み・リセットはアクセス制限付き |
| VARIO | メーカー独自の OBD ピンに使用する、切り替え可能なハイサイド出力とローサイド出力 |

- **デュアル CAN：** CAN0 は ESP32-S3 内蔵の TWAI を使用し、クラシック CAN に対応します。CAN1 は専用の **Microchip MCP2518FD** を使用し、クラシック CAN と **CAN FD** に対応します。CAN FD は最大 64 バイト、データ部 2 または 5 Mbit/s で通信できます。両バスは同時に動作できます。
- **ホスト接続：** USB-C は標準で ELM327 として動作し、バイナリ、SLCAN、SavvyCAN GVRET に切り替えられます。BLE による診断とログ記録にも対応します。
- **BLE OTA：** Bluetooth Low Energy で署名付きファームウェアを更新します。A/B パーティションとロールバックに対応します。
- **拡張機能：** I2C、UART/GPS、GPIO コネクター、ATECC608B セキュリティチップ、433 MHz CC1101 無線モジュールを搭載しています。現在の無線ドライバーはデバイス検出のみに対応します。
- **libopendiag：** Android、iOS、Windows、macOS、Linux 向けソフトウェアに組み込める、移植性の高い C 言語の診断ライブラリです。

古い日本車の一部で使われている独自プロトコルや、車種ごとのメーカー独自データのデコードは、すべてには対応していません。詳しくは[既知の制限](firmware/src/docs/已知限制.md)（中国語）をご覧ください。

## 電源設計

- OBD の 16 番ピンから車両の電源を取得します。基板にバッテリーはありません。
- **12 V 乗用車と 24 V 商用車**の両方に対応する設計で、リセッタブルヒューズ、逆接保護、SMBJ30A サージ保護素子を備えています。
- 電子式電源スイッチにより、使用しないときは基板をオフにできます。オフ時の消費電流の計算値は、**12 V 系で最大約 11 µA、24 V 系で約 18 µA**です。
- 降圧回路が 5 V と 3.3 V を供給します。書き込み時は USB-C からも給電でき、ダイオードによって車両電源が USB ホストへ逆流するのを防ぎます。
- ファームウェアは低電圧時のスリープと、CAN 通信または電源ボタンによる復帰に対応します。

## リポジトリ構成

| パス | 内容 |
|---|---|
| [hardware/](hardware/README.md) | KiCad 9 プロジェクト、回路図 PDF、BOM、CPL、Gerber、STEP、レンダリング画像 |
| [production/](production/README.md) | JLCPCB 用の一式の製造パッケージ |
| [firmware/](firmware/FLASHING.md) | ファームウェア v0.8 のソースとビルド済みバイナリ |
| [docs/](docs/hardware-history.md) | [ハードウェア変更履歴](docs/hardware-history.md)、[ピン配置](docs/pinout.md)、[レビュー概要](docs/reviews.md) |

## JLCPCB / 嘉立創での注文方法

1. **同じリリースのファイルをダウンロードします。** 必要に応じて [SHA256SUMS](SHA256SUMS) で検証してください。
2. **部品の在庫を確認します。** [hardware/assembly/BOM_JLCPCB.csv](hardware/assembly/BOM_JLCPCB.csv) に記載された LCSC 番号で検索してください。
   **U17（DL-RTC1101-433M 無線モジュール、LCSC C381169）は、2026-12-31 時点で在庫が 28 個でした。** これは過去の記録なので、注文前に最新の在庫を確認してください。
3. **基板データをアップロードします。** [JLCPCB](https://jlcpcb.com/) または[嘉立創](https://www.jlc.com/)に **[hardware/gerbers/DrCar_V3.0_gerber_JLCPCB.zip](hardware/gerbers/DrCar_V3.0_gerber_JLCPCB.zip)** をアップロードします。
   一式の[製造パッケージ](production/OpenDIAG_V3.0_cable_JLCPCB.zip)を使う場合は、先に展開し、中にある `OpenDIAG_V3.0_gerber_JLCPCB.zip` をアップロードしてください。外側の ZIP にはドキュメントとソースも含まれています。
4. **基板の条件を設定します。**

   | 項目 | 設定値 |
   |---|---|
   | 層数 | 4 層 |
   | サイズ | 82 × 74 mm |
   | 厚さ | 1.6 mm |
   | 積層構成 | **JLC04161H-7628** |
   | 材質・外観 | FR-4、外層銅箔 1 oz。設計時の指定は緑色レジスト、白色シルク |

   Gerber ビューアーで 4 層の銅箔 `.gtl`、`.g1`、`.g2`、`.gbl`、基板外形、めっきあり / なし両方のドリルファイルが表示されることを確認してください。
   穴径 0.20 mm のビアが 11 個あり、追加料金が発生する場合があります。
5. **部品実装を有効にし、表面のみ（Top side）を選択します。** 裏面に実装部品はありません。
6. **実装データをアップロードします。** BOM として [BOM_JLCPCB.csv](hardware/assembly/BOM_JLCPCB.csv)、実装座標として [CPL_JLCPCB.csv](hardware/assembly/CPL_JLCPCB.csv) を使用します。現在の BOM では実装部品は 196 点です。
   これらのファイルはそのまま使用してください。CPL には JLCPCB 向けに補正した回転角と座標が含まれています。
7. **支払い前に実装 3D プレビューを確認します。**
   - **U3（ESP32-S3 モジュール）：** 中央のグランドパッドを含め、各パッドに合っていること。
   - **J8（U.FL アンテナコネクター）：** パッドに合っていること。
   - **D6、D7、D8、D9：** このページ上部の画像と同じ向きで表面から見て、各部品の単独側のピン（3 番ピン）が**右側**を向いていること。
   - ずれや逆向きがある場合は、製造前に JLCPCB に確認してください。D6、D7 の部品番号には JLCPCB のフットプリント図がなかったため、同シリーズの資料から向きを判断しています。
8. 初回は **基板 5 枚、そのうち 2 枚を実装**する注文をおすすめします。

## ファームウェアの書き込み

1. esptool をインストールします：`python3 -m pip install esptool`（Windows：`py -m pip install esptool`）。
2. 基板を車両から切り離し、**BOOT** を押しながら USB-C を接続して、**BOOT** を離します。
3. `firmware/prebuilt/v0.8` に移動し、シリアルポートを実際のポートに置き換えて実行します。

```
python3 -m esptool --chip esp32s3 -p /dev/ttyACM0 -b 460800 --before default_reset --after hard_reset write_flash --flash_mode dio --flash_freq 80m --flash_size 16MB 0x0 bootloader.bin 0x8000 partition-table.bin 0xf000 ota_data_initial.bin 0x20000 opendiag_fw.bin
```

Windows では `py -m esptool` と、`COM5` などのポートを使用してください。

| ファイル | 書き込みアドレス |
|---|---|
| `bootloader.bin` | `0x0` |
| `partition-table.bin` | `0x8000` |
| `ota_data_initial.bin` | `0xF000` |
| `opendiag_fw.bin` | `0x20000` |

チェックサムの確認、Windows での手順、BLE OTA、トラブルシューティングについては [firmware/FLASHING.md](firmware/FLASHING.md) をご覧ください。

## ソースからのビルド

ESP-IDF v5.5.x（このリリースでは v5.5.7 を使用）をインストールし、環境を読み込んでから実行します。

```
cd firmware/src
. "$HOME/esp/esp-idf/export.sh"
idf.py set-target esp32s3
idf.py build
```

移植用ライブラリのビルド：

```
cd firmware/src
cmake -S components/libopendiag -B build-host
cmake --build build-host
ctest --test-dir build-host --output-on-failure
```

## 安全上の注意と利用範囲

Dr.Car は、**自分で所有する車両、または診断の明確な許可を得た車両にのみ**使用してください。
イモビライザーの解析・突破、鍵の複製、盗難防止装置やその他の車両セキュリティ機能の回避に使用しないでください。

診断は車両を安全な場所に停車させて行ってください。故障コードを消去すると排出ガス診断の準備状態がリセットされ、修理が必要な故障を見逃すおそれがあります。
接続前に配線を確認し、お住まいの地域の電波法および車両関連法規を守ってください。
本プロジェクトは無保証で提供されます。

## クレジットとライセンス

Designed by GUO ZHIQIU (郭知秋) & Grok Bot.

- ハードウェア：[CERN-OHL-S-2.0](hardware/LICENSE)。[maximus64/opendiag-hardware](https://github.com/maximus64/opendiag-hardware) を基にしています。
- ファームウェア：[GPL-3.0](firmware/LICENSE)。[OpenDIAG Arduino](https://github.com/maximus64/opendiag-arduino)、[OBD2 K-Line Reader](https://github.com/muki01/OBD2_K-line_Reader)、[WiCAN](https://github.com/meatpiHQ/wican-fw)、[AndrOBD](https://github.com/fr3ts0n/AndrOBD) の一部を移植、または参考にしています。

詳しくは [LICENSE.md](LICENSE.md) をご覧ください。
