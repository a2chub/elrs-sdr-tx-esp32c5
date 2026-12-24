> **Language**: [日本語 (Primary)](README.md) | **English**

# elrs-sdr-tx-esp32c5

A firmware and host tool suite that turns a **standalone ESP32-C5 chip (no SX1280 or external RF transceiver)** into a software-defined radio (SDR) **ExpressLRS 4.x F1000 (FLRC 650 kbps / 1000 Hz) transmitter** with **bidirectional IMU telemetry**.

> [!WARNING]
> **Regulatory and RF Safety Notice**
> This project transmits arbitrary I/Q waveforms using undocumented ESP32-C5 PHY/modem dump-engine registers. Because these waveforms differ from standard certified Wi-Fi/BLE modulations, TX output power is **hard-capped at the minimum gain step (`0`) by default**. Perform experiments only in legally compliant environments (RF shielded enclosures, coax + attenuators, or licensed experimental setups). See [docs/en/safety-and-rf.md](docs/en/safety-and-rf.md) for details.

---

## Branch Lineup (Telemetry Rate Variants)

| Branch | Default Telemetry Ratio | Use Case |
|---|---|---|
| **`main`** (Standard) | **`TLM 1:128`** (ExpressLRS 4.x F1000 official default, ~992 Hz RC uplink + standard telemetry) | Standard F1000 RC transmitter with maximum control packet rate and standard LinkStats / Battery / Attitude telemetry. |
| **`custom/tlm-1-2-imu`** (Customized High-Rate Telemetry) | **`TLM 1:2`** (500 Hz RC uplink + 250 Hz RX demodulation slots) | High-rate bidirectional telemetry for real-time custom CRSF `0x13` Raw IMU streaming (~17 Hz verified on air against BetaFPV Air65 II). |

> [!TIP]
> The telemetry ratio can also be changed at runtime via CLI (`TLM 1:128`, `TLM 1:8`, `TLM 1:2`, `TLM OFF`, etc.) or overridden at build time via `-DELRS_DEFAULT_TLM_RATIO=...`.

---

## Project Structure

```text
.
├── LICENSE                         # GNU General Public License v3.0 (GPL-3.0-only)
├── NOTICE                          # Copyright notice (Copyright (C) 2026 a2c / a2chub)
├── README.md                       # Primary documentation (Japanese)
├── README.en.md                    # English documentation (this file)
├── docs/                           # Japanese design specifications & bench logs (primary)
│   ├── architecture.md             # System architecture, ESP32-C5 SDR HAL & SRAM layout
│   ├── elrs4-f1000-spec.md         # ExpressLRS 4.x F1000 (FLRC 650kbps CR1/2) / OTA4 / FHSS spec
│   ├── usb-protocol-spec.md        # USB control protocol (fpvbot-txbridge) & CRSF IMU telemetry
│   ├── safety-and-rf.md            # Regulatory compliance, TX power cap & failsafe design
│   ├── hardware-bench-log.md       # ESP32-C5 real hardware benchmarks & on-air verification
│   └── en/                         # English mirror of all docs/
├── firmware/                       # ESP-IDF v5.5.4 (ESP32-C5) firmware
│   └── main/
│       ├── core/                   # Hardware-independent FLRC/ELRS4/TXBridge core (C11)
│       ├── hal/                    # ESP32-C5 SDR dump engine & PHY control HAL
│       └── app_main.c              # F1000 real-time scheduler, USB-Serial/JTAG & CLI
├── tests/host/                     # Host C11 unit test suites (6 suites)
└── tools/                          # Host CLI, FX controller & IMU monitor (Python / uv)
```

---

## Key Verified Achievements (Real Hardware)

* **ExpressLRS 4.1 F1000 On-Air Lock & Real-Time RC Control**: Verified standalone ESP32-C5 SDR lock (`lq=76–97`, `rssi=-31..-34 dBm`) against a real **BetaFPV Air65 II (integrated SX1280, ExpressLRS 4.1)** with 100 Hz `FX` stick control (`MSP_RC` live tracking and instant `STOP` neutral recovery).
* **128-State Joint MSK + Viterbi MLSD Bidirectional Telemetry**:
  * Implemented a 128-state Joint MSK + K=7 CR 1/2 Viterbi MLSD decoder (`flrc_decode_f1000_msk_soft`) that eliminates differential MSK error propagation, lifting real-air snap demodulation rate from **10% (1/10) to 100% (10/10)**.
  * Verified in a 5.5 s live `FX` + `TLM 1:2` session: **`90.7 pkt/s` (`crc14_err=0`), `30.2 CRSF/s`, custom Raw IMU (`0x13`) `17.1 Hz`, Attitude (`0x1E`) `4.4 Hz`, Battery (`0x08`) `4.4 Hz`**.
* **Ultra-Fast Half-Duplex SDR Pipeline**:
  * RX → TX turnaround: **`57 µs`** (`phy_pbus_xpd_rx_off` + zero-PLL-retune same-channel return; **18.8× faster** than `1,062 µs`).
  * TX 5 MS/s Gaussian phase plan: **`110 µs`** tail (`7-tap 128-LUT` + SRAM Block 2 prefix cache).
  * 4 MS/s RX demodulation: **`887 µs`** (idle noise scan via deferred `atan2` + LUT POPCNT; **54× faster** than initial implementation).

---

## Target Hardware

| Item | Specification |
|---|---|
| Target MCU | **ESP32-C5HF4** (rev v1.2, Single-Core RISC-V 240 MHz, 4 MB Flash, no PSRAM, 48 MHz XTAL) |
| Host Interface | Built-in USB-Serial/JTAG (e.g. `/dev/cu.usbmodem112401`) |
| External RF Chip | **None** (uses internal 2.4 GHz RF front-end + modem dump engine `0x600a900c`) |
| Peer Receiver | ExpressLRS 4.x 2.4 GHz SX128x receiver (F1000 / 1000 Hz mode) |

---

## Documentation Index (English)

1. [System Architecture & ESP32-C5 SDR Hardware Design](docs/en/architecture.md)
2. [ExpressLRS 4.x F1000 PHY, OTA4, FHSS & Bidirectional Telemetry Specification](docs/en/elrs4-f1000-spec.md)
3. [USB Control Protocol (fpvbot-txbridge) & CRSF IMU Telemetry Specification](docs/en/usb-protocol-spec.md)
4. [Safety Design, RF Output Control & Failsafe](docs/en/safety-and-rf.md)
5. [ESP32-C5 Hardware Benchmark & On-Air Verification Log](docs/en/hardware-bench-log.md)

---

## Quick Start

### 1. Run Host C11 Unit Tests (Modem Loopback, ELRS 4.x, CRC, Viterbi, IMU, TXBridge)

```sh
./tests/host/run_tests.sh
```

### 2. Build & Flash ESP32-C5 Firmware

Build using ESP-IDF v5.5.4 (or PlatformIO's `framework-espidf`):

```sh
./tools/build_flash.sh --port /dev/cu.usbmodem112401
```

### 3. Host CLI, Binding Phrase Setup & Live Telemetry Monitor

```sh
uv sync --directory tools
uv run --directory tools python elrs_sdr_tool.py info --port /dev/cu.usbmodem112401
uv run --directory tools python elrs_sdr_tool.py phrase --port /dev/cu.usbmodem112401 "your-binding-phrase"
uv run --directory tools python elrs_sdr_tool.py bench --port /dev/cu.usbmodem112401
uv run --directory tools python elrs_sdr_tool.py tx --port /dev/cu.usbmodem112401 --seconds 10
```

---

## License & Copyright

Copyright (C) 2026 **a2c (a2chub)**. All rights reserved under the license terms below.

This project is licensed under the **GNU General Public License v3.0 (`GPL-3.0-only`)**. See [LICENSE](LICENSE) and [NOTICE](NOTICE) for full details.
Copyright is explicitly retained by the author; redistribution and derivative works must preserve copyright notices and disclose source code under GPL-3.0.

---

## References & Acknowledgements

- [ESPARGOS/esp-sdr](https://github.com/ESPARGOS/esp-sdr) — Undocumented ESP32-family I/Q dump path
- [HoarderSam/ChiplessLRS](https://github.com/HoarderSam/ChiplessLRS) — Prior work demonstrating ExpressLRS reception on ESP-SDR
- [cyber-murmel/zsdr](https://github.com/cyber-murmel/zsdr) — Research on ESP32-C5 dump-engine transmission and bit-exact SX1280 FLRC modulation
- [ExpressLRS](https://github.com/ExpressLRS/ExpressLRS) (4.x) — OTA4 / FHSS / FLRC protocol specifications
- `fpvbot-txbridge` / `fpvbotDigital` — Safe PC ↔ TX binary control protocol and CRSF `0x13` packed IMU telemetry format
