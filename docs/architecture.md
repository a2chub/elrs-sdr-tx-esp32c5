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

1. **初期化**: `esp_wifi_init` → `esp_wifi_start`（省電力無効）で RF アナログ部・PLL キャリブレーションを完了後、スキャン/接続を行わずモデムを専有。
2. **TX チェーン有効化**:
   - `esp_phy_wifi_tx_tone(1, lo_mhz, backoff)` により PBUS デバッグモード・TX PA/DAC/PLL を起動。
   - 直後に `phy_stop_tx_tone(1)` を呼び、CW トーン発生器のみを停止して DAC 入力をデータパス（ダンプエンジン）へ引き渡す。
3. **高速 LO 周波数移動（FHSS ホッピング）**:
   - TX チェーンを維持したまま `phy_set_rf_freq_offset(phy_param[49], target_mhz, offset_khz)` により PLL を移動する。
   - さらに 40 MS/s DAC の複素デジタル IF（既定 `+1.4 MHz` または `+2.4 MHz`）を組み合わせることで、LO リークおよび鏡像スプリアスからチャネルを明確に分離する。
4. **半二重 TX ↔ RX 切替（双方向テレメトリ）**:
   - 送信完了後、テレメトリ受信スロットでは `esp_phy_wifi_tx_tone(0, ...)` または PBUS 高速切替（`phy_pbus_xpd_tx_off` / `phy_pbus_xpd_rx_on(1)` / `phy_set_rxclk_en(1)`）により受信側へ遷移し、`4 MS/s`（`RATE` インデックス 5）で RX キャプチャを実行する。

---

## 3. F1000 タイミング予算と 1 バンク収容設計

### 3.1 オンエア長（ToA）と 16,383 ワード制約

ExpressLRS 4.x F1000（`RATE_FLRC_2G4_1000HZ`）の 1 パケット構成：

| フィールド | ビット数 | 備考 |
|---|---|---|
| AGC Preamble | 32 bits（標準） / **24 bits（1 バンク収容モード）** | `1010...` 交互列 |
| FLRC Preamble | 21 bits | 固定 `0x1E4D25` |
| Sync Word | 32 bits | UID 由来 32-bit（SX1280 Errata 16.4 対応） |
| 符号化ペイロード＋CRC24＋Tail | 188 bits | CR 1/2: `2 × (64 + 24 + 6)` |
| **合計（AGC 32 bits）** | **273 bits** | **420.00 µs** @ 650 kbps → 40 MS/s で **16,800 samples**（16,383 超過） |
| **合計（AGC 24 bits）** | **265 bits** | **407.69 µs** @ 650 kbps → 40 MS/s で **16,308 samples**（**1 バンク収容可**） |

> [!IMPORTANT]
> **1 バンク（16,383 ワード）ワンショット送信のための設計判断**
> ESP32-C5 ダンプエンジンの 40 MS/s 最大長は `16,383 / 40 MHz = 409.575 µs` です。標準の AGC Preamble 32 bits そのままでは 10.4 µs はみ出しますが、AGC Preamble を **24 bits**（設定変更可能: 16/20/24 bits）とすることで、オンエア長は **407.69 µs（16,308 samples）** となり、ランプアップ/ダウンを含めて単一バンクでシームレス（ギャップ 0 µs）に 1 ショット送信可能です。`zsdr` の SX1280 実機検証でも 16 bits 以上で高い同期率が確認されています。

### 3.2 1 ms スロット（1000 Hz）内の処理予算

| フェーズ | 想定所要時間 | 備考 |
|---|---|---|
| ① パケット生成＋40 MS/s I/Q レンダリング | ~150–250 µs | 固定小数点 LUT + 位相アキュムレータで高速化 |
| ② FHSS PLL リチューン（2 パケットに 1 回） | 実測確認中 | `phy_set_rf_freq_offset()` の実測時間を `hardware-bench-log.md` に記録 |
| ③ ダンプエンジン 40 MS/s ワンショット送信 | 408 µs | ハードウェア自律実行（CPU は次パケット準備に並行利用可能） |
| ④ 余裕時間 | ~340 µs | USB 処理・ジッタ吸収・テレメトリスロット準備 |

※テレメトリ受信スロット（例: `TLM_RATIO` `1:2` / `1:4` / `1:8`）では、送信をスキップして受信ウィンドウを開きます。実機計測結果に基づき、TX↔RX 切替＋4 MS/s 捕捉＋Viterbi 復調が 1 ms 枠に収まる最適タイミングと推奨 `TLM_RATIO` を決定・記録します。
