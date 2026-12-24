> **Language**: [日本語 (Primary)](../hardware-bench-log.md) | **English**

# ESP32-C5 Hardware Benchmark & On-Air Verification Log

This log records build verification, microsecond timing benchmarks, half-duplex turnaround optimizations, real on-air ExpressLRS 4.1 F1000 verification against SX1280 hardware (BetaFPV Air65 II), and `FX` 100 Hz control + IMU telemetry end-to-end test results on **ESP32-C5HF4** (`/dev/cu.usbmodem112401`).

---

## 1. Test Hardware Identification

| Item | Measured Value |
|---|---|
| Serial Port | `/dev/cu.usbmodem112401` |
| Chip | `ESP32-C5HF4` (revision v1.2) |
| CPU | Single-Core RISC-V 240 MHz + LP Core (no FPU) |
| Memory | 4 MB Embedded Flash (XMC `0x46`/`0x4016`), no PSRAM, 384 KiB SRAM |
| Crystal | 48 MHz |
| USB Interface | USB-Serial/JTAG (`VID=0x303a`, `PID=0x1001`) |
| On-Air Peer Receiver | BetaFPV Air65 II integrated SX1280 (ExpressLRS 4.1 / ISM 2.4 GHz / F1000) |

---

## 2. Optimization Benchmark Comparison (Real ESP32-C5 Measurements)

| Metric | Initial | Pre-Opt | **Final (Optimized)** | Speedup / Result |
|---|---:|---:|---:|---|
| **M1. SRAM Bank 1 Guard** | PASS | PASS | `_iram_end/_data_end/_bss_end <= 0x40820000`, Flash 56% free, Free Heap 29.3 KiB | **PASS** |
| **M2. 40 MS/s DAC Replay** | `414 µs` (24b pre) | `396 µs` (16b pre) | **`397 µs`** (15,816 words, ideal `395.4 µs`) | **PASS** |
| **M3. Fast LO Retune (`phy_set_rf_freq_offset`)** | `379 µs` | `379 µs` | **min `376 µs` / avg `379 µs` / max `406 µs`** | **PASS** |
| **M4. TX 5 MS/s Phase Plan (`plan_5m`)** | `1,570 µs` (combined) | `396 µs` | **`149 µs` (full) / `109 µs` (tail)** (7-tap 128-LUT) | **3.6× faster** |
| **M4'. 40 MS/s LUT Expand (`expand_tail`)** | — | `353 µs` | **`326 µs`** (with SRAM Block 2 prefix cache) | **PASS** |
| **M5a. TX → RX Fast Switch (`tx_to_rx_fast`)** | `928 µs` | `752 µs` | **`447 µs`** (`phy_start_tx_tone_step(0)` + `phy_txcal_work_mode` + PBUS) | **2.1× faster** |
| **M5b. RX → TX Fast Return (`rx_to_tx_fast`)** | `1,069 µs` | `1,057 µs` | **`57 µs`** (`phy_pbus_xpd_rx_off` + same-channel zero-PLL-retune!) | **18.8× faster** |
| **M5c. 4 MS/s RX Capture (2,000 samples)** | `601 µs` (2,400) | `550 µs` (2,200) | **`500 µs`** (IRQ-enabled polling; USB SOF uninterrupted) | **PASS** |
| **M5d. 4 MS/s FLRC RX Demod (128-state MLSD)** | `48,479 µs` | `3,364 µs` | **`887 µs` (noise) / `2,610 µs` (128-state Joint MSK+Viterbi MLSD hit)** | **On-air decode rate 10% → 100% (10/10)** |
| **M6. Host C11 Unit Tests** | 6/6 PASS | 6/6 PASS | **ALL 6 HOST TEST SUITES PASSED** | **PASS (6/6)** |
| **M7a. `TLM 1:2` Unloaded Run (5.15 s)** | — | `rx_cap=13 Hz`, `overrun=100%` | **`slots=5,153`, `overrun=0` (0.00%), `rx_cap=1,288` (`250.0 Hz`)** | **19.2× / 0 Overrun** |
| **M7b. Live Air65 II `FX` + `TLM 1:2` IMU (5.5 s)** | — | `imu=0.015 Hz` (2/136 s) | **`flrc_ok=499/993 (50.3%, 90.7 pkt/s)`, `crc14_err=0`, `crsf_rx=166 (30.2 Hz)`, `imu_rx=94 (17.1 Hz)`, `att_rx=24`, `batt_rx=24`, `lq=76`, `rssi=-34 dBm`** | **>1,000× IMU throughput gain / PASS** |

---

## 3. On-Air Verification Against Real SX1280 Hardware (ExpressLRS 4.1)

### 3.1 Standalone ESP32-C5 RX Demodulating Commercial SX1280 (SuperG) F1000
* Captured 2.4 GHz FLRC F1000 packets from a commercial ExpressLRS 4.1 SX1280 transmitter at 4 MS/s on ESP32-C5 and verified **15+ consecutive packets with 0 sync bit errors, FLRC CRC-24 PASS, and OTA4 CRC-14 PASS**.
* Confirmed two essential hardware characteristics: ESP32-C5 2.4 GHz RX baseband is **I/Q swapped (`-IF` sideband)**, and `esp_wifi_set_promiscuous(true)` + `esp_wifi_set_channel(1)` + PBUS RX enable are required to wake the RX ADC.

### 3.2 Standalone ESP32-C5 SDR TX Locking BetaFPV Air65 II (SX1280, ELRS 4.1)
* **Verified On-Air RF Configuration**:
  * `IFMODE=OFFSET` (nominal channels: `LO = ch_MHz - 1`, `IF = +1.4 MHz`; low edge `2400.4 / 2401.4 MHz`: `LO = ch_MHz + 2`, `IF = -1.6 MHz`)
  * `IQINV=0`, `SCALE=15`, `DAC_PEAK=320`, `PREAMBLE=16`, `CRCQUIRK=0`, `CFO=0`, `POWER=0` (minimum safety cap)
* **Live End-to-End Results (BetaFPV Air65 II / 5.5 s `FX` Stick Control + `TLM 1:2` Custom Branch)**:
  * **Real-Time RC Tracking (Betaflight `MSP_RC`, DISARM strictly enforced)**:
    * Neutral: `[1500, 1500, 1500, 1022, 1000, 1508, 1508, 1508]`
    * `FX` Deflected (`Roll=+250, Pitch=-200, Yaw=+150, Thr=-512`): **`[1743, 1305, 1646, 1023, 1000, 1508, 1508, 1508]`**
    * After `FX STOP`: **`[1500, 1500, 1500, 1022, 1000, 1508, 1508, 1508]`** (instant safe neutral recovery)
  * **128-State Joint MSK + Viterbi MLSD Breakthrough**:
    * Differential MSK hard decoding suffered error propagation on single symbol flips (`1/10 = 10%` on live air snaps). Replacing it with `flrc_decode_f1000_msk_soft()` raised live snap decode rate to **`10/10 (100.0%)`**.
  * **Decoded Bidirectional Telemetry (`lq=76`, `rssi=-34 dBm`, `crc14_err=0`)**:
    * `flrc_ok = 499 / 993` (**`90.7 pkt/s`**), `crsf_rx = 166` (**`30.2 CRSF/s`**)
    * **CRSF `0x13`** (Custom Packed Raw IMU): **`imu_rx = 94` (`17.1 Hz`)** — e.g. `gyro=(+0.0,+0.2,+0.0)dps acc=(-0.02,+0.01,-1.01)g`
    * **CRSF `0x1E`** (Betaflight Attitude): **`att_rx = 24` (`4.4 Hz`)** — e.g. `pitch=+1.2deg roll=-0.7deg yaw=+41.0deg`
    * **CRSF `0x08`** (Battery): **`batt_rx = 24` (`4.4 Hz`)**
    * **CRSF `0x21`** (FlightMode): `"ACRO"`

---

## 4. Telemetry Ratio Modes (`main` vs. `custom/tlm-1-2-imu`)

* **`main` Branch (Default `TLM 1:128`)**:
  * Matches ExpressLRS 4.x F1000 official default (`TLM_RATIO_STD = 1:128`).
  * Dedicates 127 of every 128 slots (~992 Hz) to RC control packets with near-zero overruns while still receiving standard LinkStats / Battery / Attitude telemetry (~7.8 Hz telemetry slots).
* **`custom/tlm-1-2-imu` Branch (Default `TLM 1:2`)**:
  * Dedicates every even slot to half-duplex RX telemetry capture for maximum CRSF `0x13` IMU streaming throughput (`~17 Hz` verified on air).

---

## 5. Bench Operation Commands

Always **remove propellers** before testing with a live flight controller.

```sh
# 1. Configure binding phrase (persisted in ESP32-C5 NVS)
uv run --directory tools python elrs_sdr_tool.py phrase --port /dev/cu.usbmodem112401 "<your-binding-phrase>"

# 2. Run on-chip SDR timing benchmark
uv run --directory tools python elrs_sdr_tool.py bench --port /dev/cu.usbmodem112401

# 3. Start fpvbot-txbridge FX control + live CRSF IMU (0x13 / 0x1E) monitor
uv run --directory tools python elrs_sdr_tool.py tx --port /dev/cu.usbmodem112401 --seconds 10

# 4. Query live status, link quality, and telemetry counters
uv run --directory tools python elrs_sdr_tool.py info --port /dev/cu.usbmodem112401
```
