> **Language**: [日本語 (Primary)](../elrs4-f1000-spec.md) | **English**

# ExpressLRS 4.x F1000 PHY, OTA4, FHSS & Bidirectional Telemetry Specification

This document specifies the bit-exact protocol implemented in this project, verified against the official ExpressLRS `4.x-maint` source code and Semtech SX1280 / LR2021 datasheets.

---

## 1. Modulation & Physical Layer (FLRC 650 kbps / CR 1/2)

ExpressLRS 4.x `RATE_FLRC_2G4_1000HZ` (`rfRateEnum = 33`) parameters:

| Parameter | ExpressLRS 4.x Constant | Physical Value |
|---|---|---|
| Mode | `RATE_FLRC_2G4_1000HZ` (`33`) | FLRC 2.4 GHz |
| Bitrate / Bandwidth | `SX1280_FLRC_BR_0_650_BW_0_6` | **650,000 bps** / 0.6 MHz BW |
| Gaussian Filter | `SX1280_FLRC_BT_1` | **BT = 1.0** |
| Modulation Index | MSK (FLRC fixed) | **h = 0.5** (deviation ±162.5 kHz) |
| Forward Error Correction | `SX1280_FLRC_CR_1_2` | **CR = 1/2** (K=7 convolutional code) |
| Packet Mode | `SX1280_FLRC_PACKET_FIXED_LENGTH` | Fixed length (no 16-bit variable header) |
| Payload Size | `OTA4_PACKET_SIZE` | **8 bytes** (64 bits) |
| Hardware CRC | `SX1280_FLRC_CRC_3_BYTE` | **24-bit CRC** (3 bytes) |
| Whitening | Disabled (`0x08`) | None |
| Packet Interval | `interval = 1000` | **1,000 µs (1000 Hz)** |
| FHSS Hop Interval | `FHSShopInterval = 2` | **Every 2 packets (2 ms)** |
| Standard Telemetry Ratio | `TLM_RATIO_STD` (`F1000`) | **`1:128`** (`main` branch default; customizable down to `1:2`) |

### 1.1 Frame Bit Stream (MSB First)

1. **AGC Preamble** (uncoded): `1, 0, 1, 0, ...` (16 bits default; 16/20/24 bits selectable)
2. **FLRC Preamble** (uncoded): Fixed 21 bits `111100100110100100101` (`0x1E4D25`)
3. **Sync Word** (uncoded): 32 bits (see Section 2.2)
4. **Coded Body** (CR = 1/2 convolutional code, 188 bits total):
   - Input bit sequence (88 info bits + 6 tail bits = 94 bits):
     - OTA4 Payload: 8 bytes (64 bits), MSB first
     - FLRC 24-bit CRC: 3 bytes (24 bits), MSB first
     - Zero tail bits: `0, 0, 0, 0, 0, 0` (6 bits)
   - Convolutional encoder: constraint length $K = 7$, polynomials $g_1 = 133_8$ (`0b1011011`), $g_2 = 171_8$ (`0b1111001`), output order `(g1, g2)`, initial shift register = 0.

### 1.2 FLRC 24-bit CRC

- Polynomial: `0x5D6DCB` ($x^{24} + x^{22} + x^{20} + x^{19} + x^{18} + x^{16} + x^{14} + x^{13} + x^{11} + x^{10} + x^8 + x^7 + x^6 + x^3 + x + 1$)
- Bit order: MSB first, no input/output reflection, no final XOR
- Initial Seed: `0xFF0000 | OtaCrcInitializer` (SX1280 registers `0x09C8..0x09C9` combined with default top byte `0xFF`)
- Coverage: **Sync Word (4 bytes) + Payload (8 bytes)** = 12 bytes total

### 1.3 MSK Precoding & 128-State Joint MLSD Decoding

FLRC applies differential MSK precoding across the entire air frame ($k = 0$ at AGC preamble start, `d(-1) = 0`, `alt = 1`):

$$f(k) = d(k) \oplus d(k - 1) \oplus ((k + 1) \bmod 2)$$

- $f(k) = 1 \Rightarrow +\Delta f = +162.5\text{ kHz}$
- $f(k) = 0 \Rightarrow -\Delta f = -162.5\text{ kHz}$

On RX, naive recursive differential hard decoding suffers infinite error propagation from a single flipped symbol. This project implements a **128-state Joint MSK + K=7 CR 1/2 Viterbi MLSD** (`flrc_decode_f1000_msk_soft`), combining `(conv_state[6b], prev_d[1b])` directly against raw signed FM discriminator soft values. Because `CONV_G2` has LSB=1, each state has exact in-degree 2, yielding full MLSD optimality with zero error propagation.

---

## 2. UID, Sync Word, CRC Seed & FHSS (ExpressLRS 4.x)

### 2.1 Binding Phrase to UID

```text
input = "-DMY_BINDING_PHRASE=\"" + phrase + "\""
UID[0..5] = MD5(input)[0..5]
```

### 2.2 `OTA_VERSION_ID = 4` Seeds

```c
#define OTA_VERSION_ID 4

uint16_t OtaCrcInitializer = ((uint16_t)UID[4] << 8) | UID[5];
OtaCrcInitializer ^= ((uint16_t)OTA_VERSION_ID << 8);

uint32_t flrcSyncWord = ((uint32_t)UID[2] << 24) | ((uint32_t)UID[3] << 16) |
                        ((uint32_t)UID[4] << 8)  | (UID[5] ^ OTA_VERSION_ID);
```

**SX1280 Errata 16.4 (mandatory for CR 1/2 and CR 3/4)**:
If the top two bytes `(b0, b1)` of `flrcSyncWord` equal `(0x8C, 0x38)` or `(0x63, 0x0E)`, swap `b0` and `b1`.

### 2.3 FHSS Frequency Hopping (`ISM2G4`)

- Band: `2400.4 MHz` – `2479.4 MHz` (`freq_count = 80`, 1.0 MHz spacing)
- `sync_channel = 40` (`2440.4 MHz`)
- `FHSS_SEQUENCE_LEN = 256`, `sequenceCount = (256 / 80) * 80 = 240`
- PRNG (`random.cpp`): seeded with `OtaGetUidSeed()` (pre-errata `flrcSyncWord`), `seed = (214013 * seed + 2531011) % 2147483648`, `rng() = seed >> 16`.
- Each 80-channel block fixes index 0 to `sync_channel (40)` and shuffles the remaining 79 entries with `rngN(79) + 1`.
- Hopping cadence: `OtaNonce` increments every 1 ms slot; `FHSSptr` advances `(FHSSptr + 1) % 240` whenever `OtaNonce % 2 == 0`.

---

## 3. OTA4 Packet Layout (8 bytes)

### 3.1 Common Format & 14-bit OTA CRC

| Byte | Bit Layout | Description |
|---|---|---|
| Byte 0 | `[1:0]` = `type`, `[7:2]` = `crcHigh` (6 bits) | `0b00`=RCDATA/LINKSTATS, `0b01`=DATA, `0b10`=SYNC |
| Byte 1..6 | 6 bytes | Type-specific payload |
| Byte 7 | `[7:0]` = `crcLow` (8 bits) | Lower 8 bits of 14-bit CRC |

- **14-bit OTA CRC**: polynomial `ELRS_CRC14_POLY = 0x2E57` over Bytes 0..6 (with `crcHigh = 0`).
- Initializer: `OtaCrcInitializer` for `PACKET_TYPE_SYNC`, otherwise `OtaCrcInitializer ^ OtaNonce`.

### 3.2 Uplink: `PACKET_TYPE_RCDATA` (`0b00`, HybridWide)

- Bytes 1..5: `ch[0..3]` (Roll, Pitch, Throttle, Yaw) packed as 4×10-bit little-endian values (mapped from CRSF 11-bit `172..1811` to `0..1023`).
- Byte 6:
  - `bit 7`: `isArmed` (CH5 / AUX1)
  - `bit 6`: `stubbornAck` (downlink telemetry confirmation toggle)
  - `bits [5:0]`: 6-bit value for AUX2..AUX8 selected by `HybridWideNonceToSwitchIndex(OtaNonce)` (index 7 reports TX power)

### 3.3 Uplink: `PACKET_TYPE_SYNC` (`0b10`)

Transmitted periodically on the Sync channel (`FHSSsequence[FHSSptr] == 40`) to synchronize `fhssIndex`, `OtaNonce`, `rfRateEnum`, `newTlmRatio`, `switchEncMode`, `UID4`, and `UID5` with the receiver.

### 3.4 Downlink: Telemetry Slot & `StubbornReceiver`

- Whenever `tlm_denom > 1` and `(OtaNonce % tlm_denom) == 0`, the slot switches to RX for downlink telemetry.
- Received 8-byte packets (verified by both FLRC CRC-24 and OTA4 CRC-14):
  - `PACKET_TYPE_LINKSTATS (0b00)`: Byte 1 = `packageIndex (7b)` + `ack (1b)`, Bytes 2..5 = `OTA_LinkStats_s` (RSSI1/2, LQ, SNR, Antenna, ModelMatch), Byte 6 = 1 telemetry byte.
  - `PACKET_TYPE_DATA (0b01)`: Byte 1 = `packageIndex (7b)` + `ack (1b)`, Bytes 2..6 = 5 telemetry bytes (`ELRS4_DATA_DL_BYTES_PER_CALL = 5`).
- `StubbornReceiver` reassembles multi-chunk CRSF frames (`packageIndex = 1, 2, ..., 0`), toggles uplink `stubbornAck` on each accepted chunk, verifies CRSF CRC-8 (`0xD5`), and forwards the completed frame (e.g., `0x13` packed IMU, `0x1E` Attitude, `0x08` Battery, `0x21` FlightMode) over USB.
