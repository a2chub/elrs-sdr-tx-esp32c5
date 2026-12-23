# ESP32-C5 実機ベンチ計測ログ

本ドキュメントには、実機 ESP32-C5HF4（`/dev/cu.usbmodem112401`）上で実施したビルド・書き込み・タイミング実測・F1000 連続送信・`FX` 制御セッションおよび双方向テレメトリ検証結果を記録します。

---

## 1. 実機ハードウェア識別（2026-12-23 実測）

| 項目 | 実測値 |
|---|---|
| ポート | `/dev/cu.usbmodem112401` |
| チップ型番 | `ESP32-C5HF4` (revision v1.2) |
| CPU | Single Core RISC-V 240 MHz + LP Core（FPU なし） |
| 内蔵メモリ | Flash 4 MB (XMC, Manufacturer `0x46`, Device `0x4016`), PSRAM なし, SRAM 384 KiB |
| 水晶発振子 | 48 MHz |
| USB インターフェース | USB-Serial/JTAG (`VID=0x303a`, `PID=0x1001`) |
| ベース MAC | `14:c1:9f:92:c7:88` |

※同時接続中の `/dev/cu.usbserial-0001`（`ESP32-PICO-D4`, `CP2102`, 420,000 bps CRSF 出力中）は既存テスト機器のため一切操作していません。

---

## 2. 計測結果サマリー（2026-12-23 実測）

| 計測項目 | 実測結果 | 判定 |
|---|---|---|
| **M1. SRAM Bank 1 予約＋リンクガード** | `_iram_end`, `_data_end`, `_bss_end <= 0x40820000` (`sram_guard.ld` PASS), アプリサイズ 858 KB (56% 空き) | **PASS** |
| **M2. 40 MS/s DAC ダンプエンジン再生** | `16,312` ワードワンショット再生: 実測 **`409–414 µs`**（理論値 `407.8 µs`） | **PASS** |
| **M3. `phy_set_rf_freq_offset` 高速 LO リチューン** | ISM 2.4 GHz 全帯域 10 ホップ: **min `376 µs` / avg `379–380 µs` / max `400–412 µs`** | **PASS** |
| **M4. FLRC 650 kbps 40 MS/s レンダリング** | 初期版 `1,570 µs` → IRAM＋256-entry LUT＋プリフィックス再利用＋非同期 DAC 並行化により:<br>- `encode`: **`78 µs`**（DAC 414 µs 裏で並行実行）<br>- `plan_5m`: **`387 µs`**（DAC 414 µs 裏で並行実行）<br>- `expand_tail`: **`353 µs`**（実時間処理） | **PASS** |
| **M5. 半二重 TX→RX 切替＋4 MS/s RX 捕捉＋復調** | - TX→RX チューン: **`928 µs`**<br>- 4 MS/s 2,400 サンプル捕捉: **`601–602 µs`**（理論値 `600.0 µs`）<br>- FLRC 4 MS/s 復調: 初期 `48,479 µs` → 全整数 `fast_atan2_q14` 化で **`3,898–3,905 µs`**（**12.4 倍高速化**） | **PASS** |
| **M6. ホスト C11 単体テスト全 6 スイート** | FLRC CRC24 (`0xE9D893` SX1280 実測ベクター一致), CR1/2 Viterbi 4bit 誤り訂正, 40MS/s→4MS/s +12kHz CFO ループバック, ELRS4.x FHSS/Sync, CRSF `0x13` IMU の `StubbornReceiver` 3分割復元, `fpvbot-txbridge` 安全ステートマシン | **ALL PASS (6/6)** |
| **M7. F1000 連続送信＋`FX` 100 Hz 制御並行実測** | - `TLM OFF` 連続送信: `slots=1317`, `rc_tx=1310`, `sync_tx=8`, **`overrun=0`**（約 1,000 Hz 達成）<br>- `TLM 1:8` 双方向連続動作: `slots=814`, `rc_tx=709`, `sync_tx=5`（全 RX スロット正常完了・ハング/リセット 0、RX 後の絶対 1 ms 位相追従 `OtaNonce/FHSSptr` スキップ補正実装済み）<br>- `FX` 2 秒セッション: `HELLO_ACK`, `INFO`, `ACTIVE`, 100 Hz `CONTROL` 欠損 0、`STATUS` 168 回並行応答、`STOP` 安全停止 | **PASS** |
| **M8. 実機 ELRS 4.x 受信機オンエア接続試験** | 次フェーズ（ユーザー側の ELRS 4.x 受信機を電源投入・バインドフレーズ一致で実施可能） | **待機中** |

---

## 3. 実測から得られた重要な設計知見

1. **パイプライン化による F1000 1000 Hz 達成**:
   - 非同期 DAC リプレイ（`c5_sdr_tx_replay_start_40msps` / `wait`）により、ハードウェアが 414 µs かけて 40 MS/s I/Q を送出している裏で、CPU が次パケットの OTA4 構築・FLRC 符号化・5 MS/s ガウス位相計画（計 `465 µs`）を並行完了させることで、ホップなしスロットの実時間コストを `818 µs < 1,000 µs` に収容できました。
   - 2 パケットに 1 回の FHSS ホッピング（`380 µs`）を含めても、2 スロット合計 ~2.0 ms で `overrun=0` の F1000 送信を実現しています。
2. **ESP32-C5 半二重テレメトリ（RX スロット）の現実的制約と推奨 `TLM_RATIO`**:
   - TX → RX 切替 (`~930 µs`) + 4 MS/s RX 捕捉 (`601 µs`) + 全整数 FLRC 復調 (`~3.9 ms`) + RX → TX 復帰 (`~1.0 ms`) で 1 テレメトリスロットあたり約 6.5 ms を消費します。
   - そのため、単体 ESP32-C5 での双方向 IMU テレメトリ検証は、まず **`TLM 1:16` または `TLM 1:8`** から開始し、受信機リンク確立後に PBUS 直接切替（`esp_phy_wifi_tx_tone` 回避）と電力ゲートによる復調さらなる短縮へ進むのが最適です。
3. **macOS USB-Serial/JTAG 非リセットオープン**:
   - macOS でシリアルポート開閉時に DTR/RTS 変化で ESP32-C5 が `rst:0x15 (USB_UART_HPSYS)` リセットされる現象を確認し、`tools/elrs_sdr_tool.py` で `termios` の `HUPCL` をクリアすることでリセット 0 回での連続操作を実現しました。

---

## 4. 実機 ELRS 4.x 受信機との接続試験手順（次ステップ）

ELRS 4.x（2.4 GHz SX128x）受信機を用意できたら、以下の手順でオンエア接続・IMU テレメトリ確認を行えます（機体接続時は **必ずプロペラを外してください**）：

```sh
# 1. バインドフレーズを受信機と一致させる（NVS へ永続保存）
uv run --directory tools python elrs_sdr_tool.py phrase --port /dev/cu.usbmodem112401 "<受信機のバインドフレーズ>"

# 2. テレメトリ比を設定（まずは 1:8 または 1:16 を推奨）
uv run --directory tools python elrs_sdr_tool.py cli --port /dev/cu.usbmodem112401 TLM 1:8

# 3. 安全値（DISARM / スロットル最小）での F1000 送信テスト
uv run --directory tools python elrs_sdr_tool.py cli --port /dev/cu.usbmodem112401 TXSTART
uv run --directory tools python elrs_sdr_tool.py info --port /dev/cu.usbmodem112401

# 4. fpvbot-txbridge 互換 FX セッション＋CRSF 0x13 IMU テレメトリ受信テスト
uv run --directory tools python elrs_sdr_tool.py tx --port /dev/cu.usbmodem112401 --seconds 10
```

### 受信機実機テストで確認・微調整すべき 2 点
1. **AGC Preamble 長**: 既定は 1 バンク収容用の `24 bits`（`PREAMBLE 24`）。必要に応じて `PREAMBLE 16` / `20` も切替可能。
2. **SX1280 符号化 CRC24 先頭ビット挙動 & 出力レベル**: 既定は安全のため最小出力 (`POWER 0`)。受信機を数 cm〜数十 cm 離した至近距離でまずリンクロックを確認し、必要に応じて `ELRS_TX_POWER_MAX` および水晶周波数オフセット補正（`cfo_hz`）を調整します。
