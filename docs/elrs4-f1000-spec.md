> **言語 / Language**: **日本語 (Primary)** | [English](en/elrs4-f1000-spec.md)

# ExpressLRS 4.x F1000 物理層・OTA4・FHSS・双方向テレメトリ仕様

本ドキュメントは、ExpressLRS `4.x-maint` ソースコードおよび Semtech SX1280 / LR2021 仕様に基づき、本プロジェクトが実装するビット単位のプロトコル仕様を定義します。

---

## 1. 変調・物理層（FLRC 650 kbps / CR 1/2）

ExpressLRS 4.x の `RATE_FLRC_2G4_1000HZ`（`rfRateEnum = 33`）の設定値：

| パラメータ | ExpressLRS 4.x 定義値 | 物理値 |
|---|---|---|
| モード | `RATE_FLRC_2G4_1000HZ` (`33`) | FLRC 2.4 GHz |
| ビットレート・帯域 | `SX1280_FLRC_BR_0_650_BW_0_6` | **650,000 bps** / 帯域 0.6 MHz |
| ガウスフィルタ | `SX1280_FLRC_BT_1` | **BT = 1.0** |
| 変調指数 | MSK（FLRC 固定） | **h = 0.5**（周波数偏移 ±162.5 kHz） |
| 誤り訂正 (FEC) | `SX1280_FLRC_CR_1_2` | **CR = 1/2**（K=7 畳み込み符号） |
| パケット形式 | `SX1280_FLRC_PACKET_FIXED_LENGTH` | 固定長（16-bit 可変ヘッダなし） |
| ペイロード長 | `OTA4_PACKET_SIZE` | **8 bytes** (64 bits) |
| ハードウェア CRC | `SX1280_FLRC_CRC_3_BYTE` | **24-bit CRC** (3 bytes) |
| ホワイトニング | 無効 (`0x08`) | なし |
| パケット周期 | `interval = 1000` | **1,000 µs (1000 Hz)** |
| FHSS ホップ間隔 | `FHSShopInterval = 2` | **2 パケットごと（2 ms）** |

### 1.1 フレームビット列（MSB First）

1. **AGC Preamble**（未符号化）: `1, 0, 1, 0, ...`（24 bits 既定、最大 32 bits）
2. **FLRC Preamble**（未符号化）: 21 bits 固定 `111100100110100100101` (`0x1E4D25`)
3. **Sync Word**（未符号化）: 32 bits（後述 2.2 節）
4. **符号化ボディ**（CR = 1/2 畳み込み符号、計 188 bits）:
   - 入力データ列（計 88 bits + 6 tail bits = 94 bits）:
     - OTA4 ペイロード: 8 bytes (64 bits), MSB first
     - FLRC 24-bit CRC: 3 bytes (24 bits), MSB first
     - テールビット: `0, 0, 0, 0, 0, 0` (6 bits)
   - 畳み込み符号器: 拘束長 $K = 7$、生成多項式 $g_1 = 133_8$ (`0b1011011`), $g_2 = 171_8$ (`0b1111001`)、出力順 `(g1, g2)`。シフトレジスタ初期値 0。

### 1.2 FLRC 24-bit CRC 仕様

- 多項式: `0x5D6DCB` ($x^{24} + x^{22} + x^{20} + x^{19} + x^{18} + x^{16} + x^{14} + x^{13} + x^{11} + x^{10} + x^8 + x^7 + x^6 + x^3 + x + 1$)
- ビット順: MSB first、ビット反転なし、最終 XOR なし
- 初期値（Seed）: `0xFF0000 | OtaCrcInitializer`（SX1280 レジスタ `0x09C8..0x09C9` の 16-bit シードに上位 8-bit 既定値 `0xFF` を結合）
- 対象範囲: **Sync Word (4 bytes) + Payload (8 bytes)** の計 12 bytes（SX1280 FLRC ハードウェア仕様）

### 1.3 MSK プリコーディング

FLRC は送信データビット列 $d(k) \in \{0, 1\}$ を直接 FSK 周波数符号にするのではなく、以下の MSK プリコーディングを全フレーム（AGC Preamble 先頭 $k = 0$ から末尾まで）に適用します（`d(-1) = 0`, `alt = 1`）：

$$f(k) = d(k) \oplus d(k - 1) \oplus ((k + 1) \bmod 2)$$

- $f(k) = 1 \Rightarrow +\Delta f = +162.5\text{ kHz}$
- $f(k) = 0 \Rightarrow -\Delta f = -162.5\text{ kHz}$

さらに BT = 1.0 のガウスパルス整形フィルタを通して連続位相変調（GMSK）I/Q 波形を生成します。

---

## 2. UID・Sync Word・CRC シード・FHSS（ExpressLRS 4.x）

### 2.1 バインドフレーズから UID への変換

```text
input = "-DMY_BINDING_PHRASE=\"" + phrase + "\""
UID[0..5] = MD5(input)[0..5]
```

### 2.2 `OTA_VERSION_ID = 4` に基づく各種シード

```c
#define OTA_VERSION_ID 4

uint16_t OtaCrcInitializer = ((uint16_t)UID[4] << 8) | UID[5];
OtaCrcInitializer ^= ((uint16_t)OTA_VERSION_ID << 8);

uint32_t flrcSyncWord = ((uint32_t)UID[2] << 24) | ((uint32_t)UID[3] << 16) |
                        ((uint32_t)UID[4] << 8)  | (UID[5] ^ OTA_VERSION_ID);
```

**SX1280 Errata 16.4 補正（CR 1/2・CR 3/4 必須）**:
`flrcSyncWord` の上位 2 バイト `(b0, b1)` が `(0x8C, 0x38)` または `(0x63, 0x0E)` の場合、`b0` と `b1` をスワップします。

### 2.3 FHSS 周波数ホッピング（`ISM2G4`）

- 周波数帯: `2400.4 MHz` 〜 `2479.4 MHz`（`freq_count = 80`, 1.0 MHz ステップ）
- `sync_channel = 40`（`2440.4 MHz`）
- `FHSS_SEQUENCE_LEN = 256`、`sequenceCount = (256 / 80) * 80 = 240`
- 疑似乱数生成器（ELRS `random.cpp`）:
  - 初期シード: `OtaGetUidSeed()`（=`flrcSyncWord`、Errata スワップ前）
  - `seed = (214013 * seed + 2531011) % 2147483648`、`rng() = seed >> 16`
- ブロックサイズ 80 ごとに先頭を `sync_channel (40)` に固定し、残り 79 エントリを `rngN(79) + 1` で Fisher-Yates 風スワップ。
- ホッピングタイミング: `OtaNonce` を 1 ms ごとにインクリメントし、`(OtaNonce + 1) % 2 == 0` の送信完了後に `FHSSptr = (FHSSptr + 1) % 240` へ進める。

---

## 3. OTA4 パケット構造（8 bytes）

### 3.1 共通レイアウトと 14-bit OTA CRC

| Byte | ビット配置 | 内容 |
|---|---|---|
| Byte 0 | `[1:0]` = `type`, `[7:2]` = `crcHigh` (6 bits) | `0b00`=RCDATA/LINKSTATS, `0b01`=DATA, `0b10`=SYNC |
| Byte 1..6 | 6 bytes | パケット種別ごとのペイロード |
| Byte 7 | `[7:0]` = `crcLow` (8 bits) | 14-bit CRC 下位 8 bits |

- **14-bit OTA CRC**: 多項式 `ELRS_CRC14_POLY = 0x2E57`、対象 Byte 0..6（計算時 `crcHigh = 0`）。
- 初期値: `PACKET_TYPE_SYNC` のとき `OtaCrcInitializer`、それ以外のとき `OtaCrcInitializer ^ OtaNonce`。

### 3.2 Uplink: `PACKET_TYPE_RCDATA` (`0b00`, HybridWide モード)

- Byte 1..5: `ch[0..3]`（Roll, Pitch, Throttle, Yaw）を各 10-bit（計 40 bits、リトルエンディアンパック）で格納。CRSF 11-bit（172..1811）から 10-bit（0..1023）へ変換。
- Byte 6:
  - `bit 0`: `isArmed` (CH5 / AUX1)
  - `bit 7` (`switches` bit 6): `stubbornAck`（ダウンリンクテレメトリ確認応答トグル）
  - `bits [6:1]` (`switches` bits 5:0): `HybridWideNonceToSwitchIndex(OtaNonce)` に従う AUX2..AUX8 の 6-bit 値（Index 7 は TX パワー通知）

### 3.3 Uplink: `PACKET_TYPE_SYNC` (`0b10`)

Sync チャネル（`FHSSsequence[FHSSptr] == 40`）上で定期的に送信し、受信機と `fhssIndex`, `OtaNonce`, `rfRateEnum`, `newTlmRatio`, `switchEncMode`, `UID4`, `UID5` を同期します。

### 3.4 Downlink: テレメトリスロットと `StubbornReceiver`

- `ExpressLRS_currTlmDenom != 1` かつ `(OtaNonce + 1) % ExpressLRS_currTlmDenom == 0` の次スロットがテレメトリ受信スロット。
- 受信パケット（8 bytes, OTA4 CRC14 検証済み）:
  - `type == PACKET_TYPE_LINKSTATS (0b00)`:
    - Byte 1: `packageIndex` (7-bit) + `stubbornAck` (1-bit)
    - Byte 2..5: `OTA_LinkStats_s` (Uplink RSSI1/2, LQ, SNR, Antenna, ModelMatch)
    - Byte 6: テレメトリペイロード 1 バイト
  - `type == PACKET_TYPE_DATA (0b01)`:
    - Byte 1: `packageIndex` (7-bit) + `stubbornAck` (1-bit)
    - Byte 2..6: CRSF テレメトリペイロード 5 バイト (`ELRS4_DATA_DL_BYTES_PER_CALL = 5`)
- `StubbornReceiver` が `packageIndex`（`1, 2, ..., 0`）を順に連結し、受信成功ごとに Uplink 側 `stubbornAck` を反転して次チャンクを要求します。再構成された CRSF フレーム（例: `0x13` 15-byte 圧縮 IMU、`0x08` Battery、`0x14` LinkStats、`0x21` FlightMode）を検証して USB 側へ送出します。
