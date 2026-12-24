> **Language**: [日本語 (Primary)](../architecture.md) | **English**

# System Architecture & ESP32-C5 SDR Hardware Design

This document defines the software and hardware architecture that implements an ExpressLRS 4.x F1000 (FLRC 650 kbps) transmitter and bidirectional IMU telemetry receiver on a standalone ESP32-C5 chip.

---

## 1. System Overview

```mermaid
flowchart LR
    PC["Host PC\n(fpvbot / elrs_sdr_tool)"]
    USB["USB-Serial/JTAG\nFX Binary + CRSF IMU + CLI"]
    CORE["Safety & Control Core\n(txbridge_core)\nT1=100ms Watchdog / SAFE"]
    ELRS["ELRS 4.x Protocol\n(elrs4_ota)\nFHSS / OTA4 / StubbornRX"]
    FLRC["FLRC Modem\n(flrc_codec + flrc_modem)\nCR1/2 + CRC24 + 128-state MLSD"]
    HAL["ESP32-C5 SDR HAL\n(c5_sdr)\nSRAM Bank1 + DAC/ADC Engine"]
    RF["ESP32-C5 Internal 2.4GHz RF\n40 MS/s TX / 4 MS/s RX"]
    RX["ExpressLRS 4.x Receiver\n(SX128x / Air65 II etc.)"]

    PC <--> USB
    USB <--> CORE
    CORE --> ELRS
    ELRS <--> FLRC
    FLRC <--> HAL
    HAL <--> RF
    RF <== "2.4GHz FLRC F1000\nUplink RC / Downlink TLM" ==> RX
```

---

## 2. ESP32-C5 SDR Hardware Mechanism

The ESP32-C5 features a 240 MHz single-core RISC-V HP CPU (no FPU) and 384 KiB of internal SRAM. Without external PSRAM, its internal modem dump engine can drive both TX (40 MS/s DAC replay) and RX (4 MS/s ADC capture).

### 2.1 SRAM Memory Map & Bank Protection

The ESP32-C5 modem dump engine takes exclusive ownership of SRAM Block 1 (128 KiB: `0x40820000`–`0x4083FFFF`). CPU access to Block 1 while the dump engine is armed causes bus faults, so two independent guards are enforced:

1. **Runtime Heap Exclusion**: `SOC_RESERVE_MEMORY_REGION(0x40820000, 0x40840000, c5_rf_dump)` removes Block 1 from the heap allocator.
2. **Link-Time Static Guard**: `sram_guard.ld` asserts `_iram_end`, `_data_end`, and `_bss_end` are all `<= 0x40820000`.

```text
0x40800000 ┌────────────────────────────────────┐
           │ SRAM Block 0 (128 KiB)             │ IRAM / .data / .bss / Wi-Fi & PHY static
0x40820000 ├────────────────────────────────────┤  <-- sram_guard.ld upper-bound assert
           │ SRAM Block 1 lower (64 KiB)        │ Modem-reserved area (unused by CPU)
0x40830000 ├────────────────────────────────────┤  <-- IQ_BUFFER (MAC_DUMP_ALLOC)
           │ SRAM Block 1 upper (64 KiB)        │ I/Q buffer: up to 16,383 words (32-bit/word)
0x40840000 ├────────────────────────────────────┤
           │ SRAM Block 2 (128 KiB)             │ Heap / task stacks / TX prefix cache / RX scratch
0x40860000 └────────────────────────────────────┘
```

### 2.2 I/Q Word Format

Each 32-bit word in the dump buffer packs signed 10-bit two's-complement I/Q samples (`-512..+511`):

| Bit Range | Field | Notes |
|---|---|---|
| `bits [9:0]` | `I` (In-phase) | Signed 10-bit (`int16_t` lower 10 bits) |
| `bits [19:10]` | `Q` (Quadrature) | Signed 10-bit (`int16_t` lower 10 bits) |
| `bits [31:20]` | Reserved (`0`) | Zeroed for TX |

### 2.3 Key Hardware Registers (ESP32-C5)

| Register | Address | Purpose / Key Bits |
|---|---|---|
| `HP_SYSTEM_SRAM_USAGE_CONF_REG` | `0x60095004` | SRAM Block 1 ownership bit & `MAC_DUMP_ALLOC` |
| `DUMP_CTRL_REG` | `0x600a9004` | RX capture control (`RUN`=31, `TRIGGER`=19, `DONE`=18, `COUNT`=16:0) |
| `DUMP_MODE_REG` | `0x600a9008` | RX source (`SOURCE`=20:17 → `15` = IQ), sample rate (`RATE`=23:21) |
| `DAC_TRIG_REG` | `0x600a900c` | TX replay control (`RUN`=31, `REPEAT`=27:20, `LOOP`=19, `DONE`=18, `HALF`=17 [40 MS/s], `COUNT`=13:0 [max 16,383]) |
| `DUMP_CONFIG_REG` | `0x600a9018` | Lane config (`24 \| (25<<6) \| (26<<12) \| (27<<18) \| BIT(24)`) |
| `DUMP_CLK_FORCE_REG` | `0x600a9c04` | Force dump clock enable (`0xFFFFFFFF`) |
| `DUMP_CLK_EN_REG` | `0x600a0800` | Dump clock enable (`BIT(2)`) |
| `DAC_SCALE_REG` | `0x600a0c04` | Digital I/Q scaling (`I`=23:16, `Q`=15:8, default `15` verified on air) |

### 2.4 PHY Control & Fast TX / RX / LO Tuning

1. **Initialization**: `esp_wifi_init` → `esp_wifi_start` (power save disabled) + `esp_wifi_set_promiscuous(true)` + `esp_wifi_set_channel(1)` + PBUS RX enable initializes RF analog calibration and wakes the RX ADC clock.
2. **Initial TX Chain Bring-up**:
   - On the first TX slot only, `esp_phy_wifi_tx_tone(1, lo_mhz, backoff)` brings up TX PA/DAC/PLL, immediately followed by `phy_stop_tx_tone(1)` so the DAC reads from the dump engine instead of the CW tone generator.
3. **Fast LO Retuning (FHSS Hopping)**:
   - While TX stays active, `phy_set_rf_freq_offset(phy_param[49], target_mhz, offset_khz)` retunes the PLL in **`379 µs`** average.
   - Complex digital IF on the 40 MS/s DAC (`+1.4 MHz` nominal, `-1.6 MHz` at low band edge `2400.4 / 2401.4 MHz`) separates the FLRC signal cleanly from the LO DC leak.
4. **Ultra-Fast Half-Duplex TX ↔ RX Turnaround**:
   - **TX → RX (`c5_sdr_tx_to_rx_fast`, `452 µs`)**: `phy_start_tx_tone_step(0)` → `phy_txcal_work_mode()` → PBUS RX enable → `phy_set_rf_freq_offset()`.
   - **RX → TX (`c5_sdr_rx_to_tx_fast`, `57 µs`)**: Because ExpressLRS F1000 uses `FHSShopInterval=2`, an even RX slot and the immediately following odd TX slot share the exact same channel frequency. Skipping PLL retuning and running `phy_pbus_xpd_rx_off()` + `phy_set_rxclk_en(0)` + `phy_txcal_debuge_mode_new()` + `phy_set_chan_interp()` + `phy_start_tx_tone_step(1)` + `phy_stop_tx_tone(1)` restores TX in **57 µs**.
   - On 2.4 GHz RX, ESP32-C5 hardware swaps I/Q, so baseband downconversion uses `-IF`.

---

## 3. F1000 Timing Budget & Single-Bank Frame Fit

### 3.1 On-Air Time (ToA) & 16,383-Word Constraint

ExpressLRS 4.x F1000 (`RATE_FLRC_2G4_1000HZ`) packet bit layout:

| Field | Bits | Notes |
|---|---|---|
| AGC Preamble | 32 bits (std) / **16 bits (default, verified on air)** / 24 bits | Alternating `1010...` |
| FLRC Preamble | 21 bits | Fixed `0x1E4D25` |
| Sync Word | 32 bits | UID-derived 32-bit (with SX1280 Errata 16.4) |
| Coded Payload + CRC24 + Tail | 188 bits | CR 1/2: `2 × (64 + 24 + 6)` |
| **Total (AGC 24 bits)** | **265 bits** | **407.69 µs** @ 650 kbps → **16,308 samples** @ 40 MS/s (fits 1 bank) |
| **Total (AGC 16 bits, default)** | **257 bits** | **395.38 µs** @ 650 kbps → **15,816 samples** @ 40 MS/s (**maximizes half-duplex margin; verified on Air65 II**) |

> [!IMPORTANT]
> **Single-Bank (16,383-Word) One-Shot Design Decision**
> The maximum 40 MS/s one-shot burst length of the ESP32-C5 dump engine is `16,383 / 40 MHz = 409.575 µs`. Using a 16-bit AGC preamble (CLI configurable: `16` / `20` / `24`) yields **395.38 µs (15,816 samples)**, fitting cleanly in one SRAM bank with zero inter-bank gaps while giving maximum half-duplex TX→RX turnaround headroom.

### 3.2 Measured Timing Budget

| Phase | Measured Time | Optimization Technique |
|---|---|---|
| ① TX Encode + 5 MS/s Phase Plan (`plan_tail`) | `109–110 µs` | 7-tap 128-entry `dphi_lut` (IRAM) + constant prefix reuse |
| ② 40 MS/s LUT Expansion (`expand_tail`) | `326–328 µs` | SRAM Block 2 constant prefix cache (`memcpy 15 µs`) + 256-entry LUT |
| ③ Dump Engine 40 MS/s One-Shot TX | `397 µs` | Hardware-autonomous DMA replay (CPU runs in parallel) |
| ④ Half-Duplex TX → RX (`tx_to_rx_fast`) | `447–456 µs` | `phy_txcal_work_mode` + PBUS + `phy_set_rf_freq_offset` |
| ⑤ 4 MS/s RX Capture (2,000 samples) | `500 µs` | Interrupt-enabled polling (USB SOF unaffected), captures full reply burst |
| ⑥ Half-Duplex RX → TX (`rx_to_tx_fast`) | **`57 µs`** | Same-channel zero-PLL-retune return (`phy_pbus_xpd_rx_off` + `phy_txcal_debuge_mode_new`) |
| ⑦ 4 MS/s FLRC Demod (`flrc_rx_demod_step`) | `887 µs` (noise) / `2,610 µs` (MLSD hit) | Deferred `atan2` + LUT POPCNT + 128-state Joint MSK+Viterbi MLSD + time-sliced scheduling |

See [docs/en/hardware-bench-log.md](hardware-bench-log.md) for full real-hardware measurements on both standard (`TLM 1:128`) and high-rate (`TLM 1:2`) modes.
