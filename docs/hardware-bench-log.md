> **言語 / Language**: **日本語 (Primary)** | [English](en/hardware-bench-log.md)

# ESP32-C5 実機ベンチ計測ログ

本ドキュメントには、実機 ESP32-C5HF4（`/dev/cu.usbmodem112401`）上で実施したビルド・書き込み・タイミング実測・超高速化ベンチマーク・SX1280 実機オンエア接続（ExpressLRS 4.1 F1000 / `TLM 1:2` IMU テレメトリ）および `FX` 100 Hz 制御セッションの検証結果を記録します。

---

## 1. 実機ハードウェア識別

| 項目 | 実測値 |
|---|---|
| ポート | `/dev/cu.usbmodem112401` |
| チップ型番 | `ESP32-C5HF4` (revision v1.2) |
| CPU | Single Core RISC-V 240 MHz + LP Core（FPU なし） |
| 内蔵メモリ | Flash 4 MB (XMC, Manufacturer `0x46`, Device `0x4016`), PSRAM なし, SRAM 384 KiB |
| 水晶発振子 | 48 MHz |
| USB インターフェース | USB-Serial/JTAG (`VID=0x303a`, `PID=0x1001`) |
| オンエア対向受信機 | BetaFPV Air65 II 内蔵 SX1280（ExpressLRS 4.1 / ISM 2.4 GHz / F1000 / `TLM 1:2`） |

---

## 2. 超高速化ベンチマーク比較（ESP32-C5 実機実測）

| 計測項目 | 初期実装 | 最適化前 | **最終（超高速化後）** | 倍率 / 判定 |
|---|---:|---:|---:|---|
| **M1. SRAM Bank 1 保護** | PASS | PASS | `_iram_end/_data_end/_bss_end <= 0x40820000`, Flash 56% 空き, Free Heap 28.7 KiB | **PASS** |
| **M2. 40 MS/s DAC リプレイ** | `414 µs` (24b pre) | `396 µs` (16b pre) | **`397 µs`**（15,816 words, 理論 `395.4 µs`） | **PASS** |
| **M3. `phy_set_rf_freq_offset` 高速ホップ** | `379 µs` | `379 µs` | **min `376 µs` / avg `379 µs` / max `404 µs`** | **PASS** |
| **M4. FLRC 5 MS/s 位相計画 (`plan_5m`)** | `1,570 µs` (一括) | `396 µs` | **`150 µs`（フル）/ `110 µs`（テール）**（7-tap 128-LUT） | **3.6x 高速化** |
| **M4'. 40 MS/s LUT 展開 (`expand_tail`)** | — | `353 µs` | **`328 µs`**（SRAM Block 2 定数プレフィックスキャッシュ併用） | **PASS** |
| **M5a. TX → RX 半二重切替 (`tx_to_rx_fast`)** | `928 µs` | `752 µs` | **`452 µs`**（`phy_start_tx_tone_step(0)` + `phy_txcal_work_mode` + PBUS） | **2.1x 高速化** |
| **M5b. RX → TX 半二重復帰 (`rx_to_tx_fast`)** | `1,069 µs` | `1,057 µs` | **`57 µs`**（`phy_pbus_xpd_rx_off` + 同周波数 PLL 無変更復帰！） | **18.8x 高速化** |
| **M5c. 4 MS/s RX 捕捉 (2,000 samples)** | `601 µs` (2,400) | `550 µs` (2,200) | **`500 µs`**（割り込み許可・USB SOF 無停止、Sync 最大 640 全包含） | **PASS** |
| **M5d. 4 MS/s FLRC RX 復調 (128-state MLSD)** | `48,479 µs` | `3,364 µs` | **`887 µs`（空振り）/ `2,610 µs`（128-state 統合 MSK+Viterbi MLSD ヒット）** | **復調率 10%→100% (10/10 実測)** |
| **M6. ホスト C11 単体テスト** | 6/6 PASS | 6/6 PASS | **ALL 6 HOST TEST SUITES PASSED** | **PASS (6/6)** |
| **M7a. `TLM 1:2` 無負荷連続運転 (5.15s 実測)** | — | `rx_cap=13 Hz`, `overrun=100%` | **`slots=5,153`, `overrun=0` (0.00%), `rx_cap=1,288` (`250.0 Hz`)** | **19.2x / 0 Overrun** |
| **M7b. Air65 II 実機 `FX` 操縦＋`TLM 1:2` IMU (5.5s)** | — | `imu=0.015 Hz` (2/136s) | **`flrc_ok=499/993 (50.3%, 90.7 pkt/s)`, `crc14_err=0`, `crsf_rx=166 (30.2 Hz)`, `imu_rx=94 (17.1 Hz)`, `att_rx=24`, `batt_rx=24`, `lq=76`, `rssi=-34 dBm`** | **IMU 受信レート 1,000x 超改善 / PASS** |

---

## 3. 実機オンエア検証結果（SX1280 / ExpressLRS 4.1）

### 3.1 ESP32-C5 単体 RX による本物 SX1280（SuperG）F1000 復調
* 既製 ExpressLRS 4.1 送信機（SX1280, F1000）の 2.4 GHz 電波を ESP32-C5 単体（4 MS/s ADC キャプチャ）で直接受信し、**15 パケット以上連続で Sync 誤り 0 bit・FLRC CRC-24 PASS・OTA4 CRC-14 PASS** を実証しました。
* これにより、ESP32-C5 の 2.4 GHz RX ベースバンドは **I/Q 反転（`-IF` 側波帯）** であること、および初期化時に `esp_wifi_set_promiscuous(true)` + `esp_wifi_set_channel(1)` + PBUS RX 有効化が必須であることを特定しました。

### 3.2 ESP32-C5 単体 SDR TX による BetaFPV Air65 II（SX1280, ELRS 4.1）ロック＆双方向 IMU テレメトリ
* **確定オンエア RF パラメータ**:
  * `IFMODE=OFFSET`（通常チャネル: `LO = ch_MHz - 1`, `IF = +1.4 MHz` / 低端 `2400.4, 2401.4 MHz`: `LO = ch_MHz + 2`, `IF = -1.6 MHz`）
  * `IQINV=0`, `SCALE=15`, `DAC_PEAK=320`, `PREAMBLE=16`, `CRCQUIRK=0`, `CFO=0`, `POWER=0`（最小安全出力）
  * テレメトリ比: **`TLM 1:2`**
* **実機エンドツーエンド確認結果（BetaFPV Air65 II / 5.5 秒間 `FX` 操縦＋双方向 `TLM 1:2` 実測）**:
  * **リアルタイム RC 操縦追従（Betaflight `MSP_RC` 実測・DISARM 厳守）**:
    * 中立: `[1500, 1500, 1500, 1022, 1000, 1508, 1508, 1508]`
    * `FX` スティック偏向 (`Roll=+250, Pitch=-200, Yaw=+150, Thr=-512`): **`[1743, 1305, 1646, 1023, 1000, 1508, 1508, 1508]`**（1 µs 精度でリアルタイム反映）
    * `FX STOP` 直後: **`[1500, 1500, 1500, 1022, 1000, 1508, 1508, 1508]`**（即座に安全中立へ復帰）
  * **128-state 統合 MSK+Viterbi MLSD による復調率の劇的改善**:
    * 従来の差動 MSK ハード判定（1 bit 誤りで後続全ビット反転）では実機オンエア 10 枚スナップで `1/10 (10%)` だった復調率が、生 FM 弁別器ソフト値を直接復号する **128-state 統合 MSK + K=7 CR 1/2 Viterbi MLSD**（`flrc_decode_f1000_msk_soft`）により **`10/10 (100.0%)`** へ飛躍的に向上しました。
  * **オンエア双方向テレメトリ実測値（5.5 秒間, `lq=76`, `rssi=-34 dBm`）**:
    * `flrc_ok = 499 / 993`（**`90.7 pkt/s`**, `crc14_err = 0`）
    * `crsf_rx = 166`（**`30.2 CRSF/s`**）
    * **CRSF `0x13`**（カスタム圧縮 Raw IMU）: **`imu_rx = 94`（`17.1 Hz`）** — PC 側実測例: `gyro=(+0.0,+0.2,+0.0)dps acc=(-0.02,+0.01,-1.01)g`
    * **CRSF `0x1E`**（Betaflight Attitude）: **`att_rx = 24`（`4.4 Hz`）** — PC 側実測例: `pitch=+1.2deg roll=-0.7deg yaw=+41.0deg`
    * **CRSF `0x08`**（Battery）: **`batt_rx = 24`（`4.4 Hz`）**
    * **CRSF `0x21`**（FlightMode）: `"ACRO"` 復調確認

---

## 4. 達成された 2 ms (`TLM 1:2`) ゼロオーバーラン・パイプライン

ExpressLRS F1000 の `FHSShopInterval = 2` 特性により、偶数 RX スロット（`ota_nonce = 2k`）と直後の奇数 TX スロット（`ota_nonce = 2k + 1`）は **同一チャネル周波数** を使用します。これとタイムスライス復調を組み合わせ、以下の 0 オーバーラン動作を実現しました：

1. **RX 捕捉周期 (2 ms, 合計 `1,878 µs < 2,000 µs`)**:
   * `t = 0..397 µs`: 奇数 TX スロット 40 MS/s DAC 再生
   * `t = 397..849 µs`: `c5_sdr_tx_to_rx_fast()` (`452 µs`, 次チャネルへホップ＋RX 切替)
   * `t = 849..1331 µs`: 4 MS/s RX 捕捉 1,920 samples (`482 µs`, Air65 II 返信全包含)
   * `t = 1331..1385 µs`: SRAM Block 2 コピー (`15 µs`) + **`c5_sdr_rx_to_tx_fast()` (`39 µs`, PLL 変更なし！)**
   * `t = 1385..1878 µs`: 次 TX 波形生成（`encode` + `plan_tail 110 µs` + プレフィックス `memcpy 15 µs` + `expand_tail 328 µs`）
   * `t = 2000 µs`: 1 µs の遅延もなく次奇数 TX 定刻発射
2. **復調周期 (2 ms, 合計 `<= 1,950 µs < 2,000 µs`)**:
   * `t = 2000..3100 µs`: 奇数 TX DAC 再生の裏＋空き RX スロット（TX チェーン維持）を使い、`step_rx_demod_until()` が厳密なデッドライン管理下で遅延 `atan2`＋32-butterfly IRAM Viterbi 復調を完了
   * 結果として **500 Hz TX ロック・オーバーラン 0.00% を維持したまま 250 Hz の連続テレメトリ捕捉・復調** を実現しました。

---

## 5. 実機運用コマンド

機体接続時は **必ずプロペラを外してください**。

```sh
# 1. バインドフレーズを設定（ESP32-C5 内部 NVS へ永続保存）
uv run --directory tools python elrs_sdr_tool.py phrase --port /dev/cu.usbmodem112401 "<your-binding-phrase>"

# 2. オンチップハードウェアベンチマーク実行
uv run --directory tools python elrs_sdr_tool.py bench --port /dev/cu.usbmodem112401

# 3. fpvbot-txbridge 互換 FX 制御＋CRSF IMU (0x13 / 0x1E) テレメトリ受信セッション
uv run --directory tools python elrs_sdr_tool.py tx --port /dev/cu.usbmodem112401 --seconds 10

# 4. 状態・リンク品質・IMU カウンタ確認
uv run --directory tools python elrs_sdr_tool.py info --port /dev/cu.usbmodem112401
```
