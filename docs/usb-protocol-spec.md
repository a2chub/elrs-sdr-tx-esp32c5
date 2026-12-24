> **言語 / Language**: **日本語 (Primary)** | [English](en/usb-protocol-spec.md)

# USB 制御プロトコルおよび IMU テレメトリ仕様

本プロジェクトの USB-Serial/JTAG インターフェースは、`fpvbot-txbridge` の安全制御プロトコル（`FX` フレーム）および `fpvbotDigital` の高頻度 CRSF IMU テレメトリ仕様（Type `0x13` + 受信時刻 Type `0x77`）に準拠し、さらに開発・保守用のテキスト CLI モードを併設します。

---

## 1. モード切替（テキスト CLI / バイナリブリッジ）

起動時はバイナリ `FX` フレームおよびテキスト CLI コマンドの両方を自動判別して受け付けます。

- 先頭 2 バイトが `0x46 0x58` (`"FX"`) の場合 → **`fpvbot-txbridge` バイナリプロトコル** として処理（自動でバイナリモードへ遷移し、テキストログ出力を抑止）。
- ASCII 行コマンド（改行 `\n` 終端）の場合 → **CLI モード** として応答。

---

## 2. 制御プロトコル（`fpvbot-txbridge` 互換 `FX` フレーム）

`fpvbot-txbridge/pc/txbridge/protocol.py` と同一のバイトレイアウト・CRC・安全ステートマシンを実装します。

### 2.1 フレーム形式

- **PC → ESP32-C5**: 固定 **20 バイト**
  `[0..1] "FX" | [2] ver=1 | [3] type | [4..5] session (u16 LE) | [6..7] seq (u16 LE) | [8..17] body (10B) | [18..19] CRC-16/CCITT-FALSE`
- **ESP32-C5 → PC**: 固定 **40 バイト**
  `[0..1] "FX" | [2] ver=1 | [3] type | [4..37] body (34B) | [38..39] CRC-16/CCITT-FALSE`
- CRC 範囲: `ver`（index 2）から CRC 直前まで。多項式 `0x1021`、初期値 `0xFFFF`。

### 2.2 フレーム種別

| 向き | Type | 名称 | 内容 |
|---|---|---|---|
| PC→MCU | `0x01` | `T_CONTROL` | `roll, pitch, yaw, throttle` (各 `i16` `-512..+512`), `beat_echo` (`u16`) |
| PC→MCU | `0x02` | `T_COMMAND` | `CMD_HELLO (1)`, `CMD_START_REQUEST (2)`, `CMD_STOP (4)`, `CMD_INFO (5)`, 拡張 `CMD_ARM (16)` |
| MCU→PC | `0x81` | `T_STATUS` | 状態 (`IDLE/WAIT/ACTIVE/SAFE`)、理由、session、beat、連番、時刻 (`t_now/t_rx/t_frame`)、出力値、統計 |
| MCU→PC | `0x82` | `T_INFO` | FW 版、プロトコル版、`output_kind=3 (ELRS_SDR_F1000)`、ch=8、周期 1000 µs、`T1=100ms`、`fresh=50ms`、build_id、boot_id |
| MCU→PC | `0x83` | `T_HELLO_ACK` | nonce、新規 session、boot_id、proto_ver |
| MCU→PC | `0x85` | `T_CRSF_TLM`（本機拡張） | 受信した CRSF テレメトリフレーム（IMU `0x13`, LinkStats `0x14`, Battery `0x08`, FlightMode `0x21` 等）＋無線受信時刻 `radio_rx_us` (`u32 LE`) ＋ USB 送出時刻 `usb_tx_us` (`u32 LE`) |

### 2.3 拡張フレーム `T_CRSF_TLM (0x85)` の 34-byte ボディ配置

既存の `FX` 40 バイト固定枠内にそのまま収めることで、`fpvbot-txbridge` の `StreamParser` 同期方式と完全に共存できます。

| オフセット (body 内) | 型 | 内容 |
|---|---|---|
| `0..3` | `u32 LE` | `radio_rx_us`: 無線テレメトリパケット受信完了時刻（マイコン 32-bit µs 時計） |
| `4..7` | `u32 LE` | `usb_tx_us`: USB 送出直前時刻（マイコン 32-bit µs 時計） |
| `8` | `u8` | `crsf_len`: 格納された CRSF フレーム長（最大 24 bytes、IMU `0x13` は 15 bytes） |
| `9` | `u8` | `flags`: `bit 0`=CRC8 検証済み、`bit 1`=IMU フレーム (`0x13`) |
| `10..33` | `u8[24]` | CRSF フレーム生バイト列（`[sync, len, type, payload..., crc8]`、余白 0 埋め） |

※さらに **Raw CRSF 出力モード**（`USBMODE CRSF`）も備え、`fpvbotDigital` の `SuperG` 互換（CRSF 生フレーム `0x13` 15B に続けて時刻フレーム `0xC8 0x0C 0x77 ...` 14B を出力）にも対応します。

---

## 3. CRSF 圧縮 IMU テレメトリ仕様（Type `0x13` / 15 バイト）

`fpvbotDigital/docs/design/link.md` 7 章および `src/fpvbot/link/crsf.py` と完全同一のフォーマットを扱います。

| バイト | 内容 |
|---|---|
| `0` | Sync / Address (`0xEA` または `0xC8`) |
| `1` | Frame Length (`13` = Type 1B + Payload 11B + CRC8 1B) |
| `2` | Type = **`0x13`** (`FRAME_IMU`) |
| `3..13` | 11 バイト (88 bits) ビッグエンディアン・ビットパック:<br>- `sequence`: 8 bits (unsigned, 0..255)<br>- `gyro[0..2]`: 各 14 bits (signed 2の補数, フルスケール ±2000 deg/s)<br>- `accel[0..2]`: 各 12 bits (signed 2の補数, フルスケール ±16 g)<br>- `padding`: 2 bits (`00`) |
| `14` | CRSF CRC-8（多項式 `0xD5`, 範囲 `byte[2..13]`） |

### 受信時刻フレーム（`SuperG` 互換 Type `0x77`, 14 バイト）

Raw CRSF モード時、有効な IMU `0x13` フレームの直後に連続送出します：

| バイト | 内容 |
|---|---|
| `0..2` | `0xC8`, `0x0C`, `0x77` |
| `3` | 直前 IMU フレームの `sequence` |
| `4` | 直前 IMU フレームの `crc8` |
| `5..8` | `radio_rx_us` (`u32 LE`, 無線パケット受信完了時刻) |
| `9..12` | `usb_tx_us` (`u32 LE`, USB 送出直前時刻) |
| `13` | CRSF CRC-8 (`0xD5`, 範囲 `byte[2..12]`) |

---

## 4. テキスト CLI コマンド一覧

USB シリアル端末（115200 bps / 改行終端）から設定・診断・ベンチ計測を実行できます。

| コマンド | 動作 |
|---|---|
| `HELP` | コマンド一覧表示 |
| `STATUS` | 現在の状態、UID、FHSS チャネル、出力設定、TX/RX 統計、IMU 受信統計を表示 |
| `ELRSPHRASE <phrase>` | バインドフレーズを設定し MD5 から UID を生成・NVS へ保存 |
| `ELRSUID <6-byte hex>` | UID を直接指定して NVS へ保存 |
| `ELRSUID?` | 現在の UID / SyncWord / CRC Seed を表示 |
| `TLM <ratio>` | テレメトリ比を設定 (`OFF`, `1:128`, `1:64`, `1:32`, `1:16`, `1:8`, `1:4`, `1:2`) |
| `POWER <0..max>` | TX ゲインステップを設定（コンパイル時上限 `CONFIG_ELRS_TX_POWER_MAX` でクリップ） |
| `PREAMBLE <16\|20\|24>` | FLRC AGC Preamble 長 (bits) を設定（既定 `24`） |
| `BENCH` | ESP32-C5 実機の LO リチューン時間・TX↔RX 切替時間・I/Q レンダリング時間・ダンプ実行時間を計測して表示 |
| `TXSTART` / `TXSTOP` | スタンドアロン F1000 送信（中立/安全値）の開始・停止 |
| `RXPROBE <freq_mhz> <samples>` | 指定周波数で 4 MS/s RX キャプチャを実行し信号レベル・FLRC 同期検出テストを実施 |
| `USBMODE <FX\|CRSF\|CLI>` | USB 出力モード切替 |
