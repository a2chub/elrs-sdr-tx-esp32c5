> **言語 / Language**: **日本語 (Primary)** | [English](en/architecture.md)

# システムアーキテクチャ・ESP32-C5 SDR ハードウェア設計

本ドキュメントは、ESP32-C5 単体チップで ExpressLRS 4.x F1000（FLRC 650 kbps）送信機および双方向 IMU テレメトリを実現するためのソフトウェア・ハードウェア設計を定義します。

---

## 1. 全体構成

```mermaid
flowchart LR
    PC["ホスト PC\n(fpvbot / elrs_sdr_tool)"]
    USB["USB-Serial/JTAG\nFX バイナリ + CRSF IMU + CLI"]
    CORE["制御・安全コア\n(txbridge_core)\nT1=100ms 監視 / SAFE 遷移"]
    ELRS["ELRS 4.x プロトコル\n(elrs4_ota)\nFHSS / OTA4 / StubbornRX"]
    FLRC["FLRC 変復調器\n(flrc_codec + flrc_modem)\nCR1/2 + CRC24 + MSK/GFSK"]
    HAL["ESP32-C5 SDR HAL\n(c5_sdr)\nSRAM Bank1 + DAC/ADC エンジン"]
    RF["ESP32-C5 内蔵 2.4GHz RF\n40 MS/s TX / 4 MS/s RX"]
    RX["ExpressLRS 4.x 受信機\n(SX128x / Air65 II 等)"]

    PC <--> USB
    USB <--> CORE
    CORE --> ELRS
    ELRS <--> FLRC
    FLRC <--> HAL
    HAL <--> RF
    RF <== "2.4GHz FLRC F1000\nUplink RC / Downlink TLM" ==> RX
```

---

## 2. ESP32-C5 SDR ハードウェア機構

ESP32-C5 は 240 MHz RISC-V シングルコア（HP Core）および 384 KiB 内部 SRAM を備えており、外部 PSRAM なしで内蔵モデムのダンプエンジンを TX（DAC 再生）および RX（ADC 捕捉）の双方に使用できます。

### 2.1 SRAM メモリマップとバンク保護

ESP32-C5 のモデムダンプエンジンは、128 KiB 単位の SRAM ブロック（Block 1: `0x40820000`–`0x4083FFFF`）を排他占有します。ダンプ実行中に CPU が同ブロックへアクセスするとバス競合・クラッシュを起こすため、以下の 2 重保護を行います。

1. **ランタイムヒープ除外**: `SOC_RESERVE_MEMORY_REGION(0x40820000, 0x40840000, c5_rf_dump)` によりヒープアロケータから完全除外。
2. **リンク時静的ガード**: `sram_guard.ld` で `_iram_end`, `_data_end`, `_bss_end` がすべて `<= 0x40820000` であることをリンク時に強制検証。

```text
0x40800000 ┌────────────────────────────────────┐
           │ SRAM Block 0 (128 KiB)             │ IRAM / .data / .bss / Wi-Fi・PHY 静的領域
0x40820000 ├────────────────────────────────────┤  <-- sram_guard.ld 上限アサート
           │ SRAM Block 1 前半 (64 KiB)         │ モデム占有領域（予約・未使用）
0x40830000 ├────────────────────────────────────┤  <-- IQ_BUFFER (MAC_DUMP_ALLOC)
           │ SRAM Block 1 後半 (64 KiB)         │ I/Q バッファ: 最大 16,383 ワード (32-bit/word)
0x40840000 ├────────────────────────────────────┤
           │ SRAM Block 2 (128 KiB)             │ ヒープ / タスクスタック / ROM データ
0x40860000 └────────────────────────────────────┘
```

### 2.2 I/Q ワードフォーマット

ダンプエンジンの各 32-bit ワードは以下のビット配置を持ちます（符号付き 10-bit、2 の補数、範囲 `-512..+511`）：

| ビット範囲 | フィールド | 備考 |
|---|---|---|
| `bits [9:0]` | `I` (In-phase) | 符号付き 10-bit (`int16_t` 下位 10-bit) |
| `bits [19:10]` | `Q` (Quadrature) | 符号付き 10-bit (`int16_t` 下位 10-bit) |
| `bits [31:20]` | 予約 (0) | 送信時は 0 を格納 |

### 2.3 主要ハードウェアレジスタ（ESP32-C5）

| レジスタ | アドレス | 用途・主要ビット |
|---|---|---|
| `HP_SYSTEM_SRAM_USAGE_CONF_REG` | `0x60095004` | SRAM Block 1 所有権ビットおよび `MAC_DUMP_ALLOC` |
| `DUMP_CTRL_REG` | `0x600a9004` | RX キャプチャ制御 (`RUN`=31, `TRIGGER`=19, `DONE`=18, `COUNT`=16:0) |
| `DUMP_MODE_REG` | `0x600a9008` | RX ソース選択 (`SOURCE`=20:17 → `15` = IQ), レート (`RATE`=23:21) |
| `DAC_TRIG_REG` | `0x600a900c` | TX リプレイ制御 (`RUN`=31, `REPEAT`=27:20, `LOOP`=19, `DONE`=18, `HALF`=17 [40 MS/s], `COUNT`=13:0 [最大 16,383]) |
| `DUMP_CONFIG_REG` | `0x600a9018` | レーン構成 (`24 \| (25<<6) \| (26<<12) \| (27<<18) \| BIT(24)`) |
| `DUMP_CLK_FORCE_REG` | `0x600a9c04` | ダンプクロック強制有効化 (`0xFFFFFFFF`) |
| `DUMP_CLK_EN_REG` | `0x600a0800` | ダンプクロックイネーブル (`BIT(2)`) |
| `DAC_SCALE_REG` | `0x600a0c04` | I/Q デジタルスケーリング (`I`=23:16, `Q`=15:8, 既定 `15` でクリッピング防止) |

### 2.4 PHY 制御と TX / RX / LO チューニング手順

1. **初期化**: `esp_wifi_init` → `esp_wifi_start`（省電力無効）＋`esp_wifi_set_promiscuous(true)`＋`esp_wifi_set_channel(1)`＋PBUS RX 有効化により RF アナログ部・PLL キャリブレーションおよび RX ADC クロックを起動。
2. **初回 TX チェーン有効化**:
   - 初回のみ `esp_phy_wifi_tx_tone(1, lo_mhz, backoff)` により TX PA/DAC/PLL を起動し、直後に `phy_stop_tx_tone(1)` で CW トーンを停止してダンプエンジンへ引き渡す。
3. **高速 LO 周波数移動（FHSS ホッピング）**:
   - TX チェーンを維持したまま `phy_set_rf_freq_offset(phy_param[49], target_mhz, offset_khz)` により平均 **`379 µs`** で PLL を移動する。
   - 40 MS/s DAC の複素デジタル IF（`+1.4 MHz` / 低端 `-1.6 MHz`）により LO リークからチャネルを分離し、SX1280 実機と安定ロックを実現。
4. **超高速半二重 TX ↔ RX 切替（`TLM 1:2` ゼロオーバーラン）**:
   - **TX → RX (`c5_sdr_tx_to_rx_fast`, `452 µs`)**: `phy_start_tx_tone_step(0)` → `phy_txcal_work_mode()` → PBUS RX 有効化 → `phy_set_rf_freq_offset()`。
   - **RX → TX (`c5_sdr_rx_to_tx_fast`, `39 µs`)**: `FHSShopInterval=2` により直前 RX と同一周波数のため PLL 変更を省略し、`phy_txcal_debuge_mode_new()` + `phy_set_chan_interp()` + `phy_start_tx_tone_step(1)` + `phy_stop_tx_tone(1)` のみで 39 µs 復帰。
   - 2.4 GHz RX ベースバンドはハードウェア I/Q 反転のため `-IF` でダウンコンバートする。

---

## 3. F1000 タイミング予算と 1 バンク収容設計

### 3.1 オンエア長（ToA）と 16,383 ワード制約

ExpressLRS 4.x F1000（`RATE_FLRC_2G4_1000HZ`）の 1 パケット構成：

| フィールド | ビット数 | 備考 |
|---|---|---|
| AGC Preamble | 32 bits（標準） / **16 bits（既定・実機実証済み）** / 24 bits | `1010...` 交互列 |
| FLRC Preamble | 21 bits | 固定 `0x1E4D25` |
| Sync Word | 32 bits | UID 由来 32-bit（SX1280 Errata 16.4 対応） |
| 符号化ペイロード＋CRC24＋Tail | 188 bits | CR 1/2: `2 × (64 + 24 + 6)` |
| **合計（AGC 24 bits）** | **265 bits** | **407.69 µs** @ 650 kbps → 40 MS/s で **16,308 samples**（1 バンク収容可） |
| **合計（AGC 16 bits, 既定）** | **257 bits** | **395.38 µs** @ 650 kbps → 40 MS/s で **15,816 samples**（**半二重マージン最大・Air65 II 実機ロック確認済み**） |

> [!IMPORTANT]
> **1 バンク（16,383 ワード）ワンショット送信のための設計判断**
> ESP32-C5 ダンプエンジンの 40 MS/s 最大長は `16,383 / 40 MHz = 409.575 µs` です。AGC Preamble を既定 **16 bits**（CLI で `16` / `20` / `24` 切替可）とすることで、オンエア長は **395.38 µs（15,816 samples）** となり、単一バンクでギャップ 0 µs 送信しつつ半二重 TX→RX 切替マージンを最大化できます。BetaFPV Air65 II（SX1280, ELRS 4.1）実機で `lq=97` の安定ロックを確認済みです。

### 3.2 実測タイミング予算（`TLM 1:2` ゼロオーバーラン動作）

| フェーズ | 実測所要時間 | 高速化手法 |
|---|---|---|
| ① TX パケット符号化＋5 MS/s 計画 (`plan_tail`) | `110 µs` | 7-tap 128-entry `dphi_lut` (IRAM) + プレフィックス再利用 |
| ② 40 MS/s LUT 展開 (`expand_tail`) | `328 µs` | SRAM Block 2 定数プレフィックスキャッシュ (`memcpy 15 µs`) + 256-LUT |
| ③ ダンプエンジン 40 MS/s ワンショット送信 | `397 µs` | ハードウェア非同期実行（裏で CPU が並行稼働） |
| ④ 半二重 TX → RX 切替 (`tx_to_rx_fast`) | `452 µs` | `phy_txcal_work_mode` + PBUS + `phy_set_rf_freq_offset` |
| ⑤ 4 MS/s RX 捕捉 (1,920 samples) | `482 µs` | Air65 II 返信バースト (`sync=279..520`) 全包含 |
| ⑥ 半二重 RX → TX 復帰 (`rx_to_tx_fast`) | **`39 µs`** | 同一チャネル PLL 無変更復帰 (`phy_txcal_debuge_mode_new`) |
| ⑦ 4 MS/s FLRC 復調 (`flrc_rx_demod_step`) | `789 µs`（空振り）/ `1,490 µs`（ヒット） | 遅延 `atan2` + LUT POPCNT + 32-butterfly IRAM Viterbi + デッドライン厳守タイムスライス |

上記により、`TLM 1:2` で **500 Hz TX ロック・オーバーラン 0.00% (`0 / 5,153 slots`)・250 Hz 連続テレメトリ捕捉復調** を単一コア ESP32-C5 上で達成しています。詳細は [docs/hardware-bench-log.md](hardware-bench-log.md) を参照してください。
