> **言語 / Language**: **日本語 (Primary)** | [English](README.en.md)

# elrs-sdr-tx-esp32c5

**ESP32-C5 単体チップ（SX1280 なし）** の内蔵 2.4 GHz 無線フロントエンドをソフトウェア無線（SDR）として駆動し、**ExpressLRS 4.x F1000（FLRC 650 kbps / 1000 Hz）送信機** および **IMU テレメトリ受信・転送機能** を実現するファームウェアおよびホストツール群です。

> [!WARNING]
> **電波法および安全に関する注意**
> 本プロジェクトは ESP32-C5 の未公開 PHY/ダンプエンジン制御（SDR TX）を用いて任意 I/Q 波形を送信します。技適の想定する標準 Wi-Fi/BLE 変調とは異なる波形を出力するため、送信出力は既定で**最小ゲインステップ（0）にハードキャップ**しています。実機試験はシールド環境・アッテネータ直結・実験試験局等の法令および安全基準を満たす環境でのみ行ってください。詳細は [docs/safety-and-rf.md](docs/safety-and-rf.md) を参照してください。

---

## ブランチ構成（テレメトリ頻度バリエーション）

| ブランチ | 既定テレメトリ比 | 用途 |
|---|---|---|
| **`main`**（標準版） | **`TLM 1:128`**（ExpressLRS 4.x F1000 公式標準・約 992 Hz RC 送信＋標準テレメトリ） | 最大の操縦パケットレート（~992 Hz）と標準テレメトリ（LinkStats / Battery / Attitude 等）を両立する標準 F1000 送信機。 |
| **`custom/tlm-1-2-imu`**（高頻度テレメトリ カスタム版） | **`TLM 1:2`**（500 Hz RC 送信＋250 Hz テレメトリ受信スロット） | カスタム CRSF `0x13` Raw IMU の高頻度リアルタイム受信向けカスタマイズ版（BetaFPV Air65 II 実機で ~17 Hz 連続受信実証済み）。 |

> [!TIP]
> 実行時 CLI コマンド（`TLM 1:128`, `TLM 1:8`, `TLM 1:2`, `TLM OFF` 等）またはビルド時マクロ `-DELRS_DEFAULT_TLM_RATIO=...` でもテレメトリ比を自由に切り替えられます。

---

## プロジェクト構成

```text
.
├── LICENSE                      # GNU General Public License v3.0 (GPL-3.0-only)
├── NOTICE                       # 著作権表示 (Copyright (C) 2026 a2c / a2chub)
├── README.md                    # 本ドキュメント（日本語・主）
├── README.en.md                 # 英語版 README
├── docs/                        # 設計仕様・計測記録（日本語・主）
│   ├── architecture.md          # システム構成・ESP32-C5 SDR ハードウェア設計・SRAM 配置
│   ├── elrs4-f1000-spec.md      # ExpressLRS 4.x F1000 (FLRC 650kbps CR1/2) / OTA4 / FHSS 仕様
│   ├── usb-protocol-spec.md     # USB 制御プロトコル (fpvbot-txbridge 準拠) および CRSF IMU テレメトリ仕様
│   ├── safety-and-rf.md         # 電波法配慮・出力キャップ・フェイルセーフ設計
│   ├── hardware-bench-log.md    # ESP32-C5 実機計測ログ・検証結果
│   └── en/                      # 英語版ドキュメント一式
├── firmware/                    # ESP-IDF v5.5.4 (ESP32-C5) ファームウェア
│   └── main/
│       ├── core/                # ハードウェア非依存プロトコル・変復調コア (C11)
│       ├── hal/                 # ESP32-C5 SDR ダンプエンジン・PHY 制御層
│       └── app_main.c           # F1000 スケジューラ・USB CDC 処理・CLI
├── tests/host/                  # PC 上 C11 単体テスト（変復調ループバック・プロトコル検証）
└── tools/                       # ホスト側検証・モニターツール (Python / uv)
```

---

## 主な達成実績（実機検証済み）

* **ExpressLRS 4.1 F1000 オンエアロック＆リアルタイム操縦実証**: BetaFPV Air65 II（内蔵 SX1280, ELRS 4.1）に対し、外部 RF チップなしの ESP32-C5 単体で安定ロック（`lq=76–97`, `rssi=-31..-34 dBm`）および `FX` 100 Hz 操縦（Roll/Pitch/Yaw の `MSP_RC` リアルタイム追従と `STOP` 即時中立復帰）を確認。
* **128-state 統合 MSK+Viterbi MLSD による双方向 `TLM 1:2` IMU テレメトリ**:
  * 差動 MSK のエラー伝播を数学的に根絶する 128-state 統合 MLSD（`flrc_decode_f1000_msk_soft`）を実装し、実機オンエアスナップ復調率を **10% → 100% (10/10)** へ向上。
  * 実機 5.5 秒連続 `FX` セッションで **`90.7 pkt/s` (`crc14_err=0`)・`30.2 CRSF/s`・カスタム Raw IMU (`0x13`) `17.1 Hz`・Attitude (`0x1E`) `4.4 Hz`・Battery (`0x08`) `4.4 Hz`** のリアルタイム PC 受信を達成。
* **超高速半二重 SDR パイプライン**:
  * RX → TX 復帰: **`57 µs`**（`phy_pbus_xpd_rx_off` + 同一チャネル PLL 無変更復帰、`1,062 µs` から **18.8 倍高速化**）
  * TX 5 MS/s 位相計画: **`110 µs`**（7-tap 128-LUT + SRAM Block 2 プレフィックスキャッシュ）
  * 4 MS/s RX 復調: **`887 µs`**（空振り・遅延 `atan2` + LUT POPCNT、初期比 **54 倍高速化**）

---

## 対象ハードウェア

| 項目 | 仕様 |
|---|---|
| 対象チップ | **ESP32-C5HF4** (rev v1.2, RISC-V 240 MHz, 4 MB Flash, PSRAM なし, 48 MHz XTAL) |
| 接続インターフェース | 内蔵 USB-Serial/JTAG（例: `/dev/cu.usbmodem112401`） |
| 外部 RF チップ | **不要**（内蔵 2.4 GHz RF フロントエンド＋ダンプエンジン `0x600a900c` を使用） |
| 対向受信機 | ExpressLRS 4.x 対応 2.4 GHz SX128x 受信機（F1000 / 1000 Hz モード） |

---

## ドキュメント一覧

1. [システムアーキテクチャ・ESP32-C5 SDR 設計](docs/architecture.md)
2. [ExpressLRS 4.x F1000 物理層・OTA4・FHSS・双方向テレメトリ仕様](docs/elrs4-f1000-spec.md)
3. [USB 制御プロトコル（fpvbot-txbridge 準拠）および IMU テレメトリ仕様](docs/usb-protocol-spec.md)
4. [安全設計・RF 出力管理・フェイルセーフ](docs/safety-and-rf.md)
5. [ESP32-C5 実機ベンチ計測ログ](docs/hardware-bench-log.md)

---

## クイックスタート

### 1. ホスト単体テスト（変復調・ELRS 4.x プロトコル・CRC・Viterbi・IMU）

```sh
./tests/host/run_tests.sh
```

### 2. ESP32-C5 ファームウェアのビルドと書き込み

ESP-IDF v5.5.4（または PlatformIO の `framework-espidf`）を使用してビルドします。

```sh
./tools/build_flash.sh --port /dev/cu.usbmodem112401
```

### 3. ホストツールでの接続・バインドフレーズ設定・IMU モニター

```sh
uv sync --directory tools
uv run --directory tools python elrs_sdr_tool.py info --port /dev/cu.usbmodem112401
uv run --directory tools python elrs_sdr_tool.py phrase --port /dev/cu.usbmodem112401 "your-binding-phrase"
uv run --directory tools python elrs_sdr_tool.py bench --port /dev/cu.usbmodem112401
```

---

## ライセンスと著作権

Copyright (C) 2026 **a2c (a2chub)**. All rights reserved under the license terms below.

本プロジェクトは **GNU General Public License v3.0 (`GPL-3.0-only`)** のもとで公開されます（詳細は [LICENSE](LICENSE) および [NOTICE](NOTICE) を参照）。
ExpressLRS・ChiplessLRS・zsdr と同一の GPL-3.0 ライセンスを採用しており、**著作権は著作者に帰属し放棄されません**。再配布や改変物の配布には著作権表示の保持および同一ライセンス（GPL-3.0）でのソースコード公開が必要です。

---

## 参考・謝辞

- [ESPARGOS/esp-sdr](https://github.com/ESPARGOS/esp-sdr) — ESP32 ファミリの未公開 I/Q ダンプパス
- [HoarderSam/ChiplessLRS](https://github.com/HoarderSam/ChiplessLRS) — ESP-SDR を用いた ExpressLRS 受信機の先行実証
- [cyber-murmel/zsdr](https://github.com/cyber-murmel/zsdr) — ESP32-C5 ダンプエンジン送信および SX1280 FLRC ビット完全一致変復調の研究知見
- [ExpressLRS](https://github.com/ExpressLRS/ExpressLRS) (4.x) — OTA4 / FHSS / FLRC プロトコル仕様
- `fpvbot-txbridge` / `fpvbotDigital` — PC ⇔ 送信機安全制御プロトコルおよび CRSF `0x13` 圧縮 IMU テレメトリ仕様
