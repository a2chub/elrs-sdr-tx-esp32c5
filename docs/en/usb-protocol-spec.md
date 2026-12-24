> **Language**: [日本語 (Primary)](../usb-protocol-spec.md) | **English**

# USB Control Protocol & CRSF IMU Telemetry Specification

The USB-Serial/JTAG interface supports both the `fpvbot-txbridge` safety control protocol (`FX` binary frames) and `fpvbotDigital` high-rate CRSF IMU telemetry (Type `0x13` + RX timestamp Type `0x77`), alongside an interactive text CLI mode for diagnostics and configuration.

---

## 1. Automatic Mode Detection (Text CLI vs. Binary Bridge)

At startup, the firmware automatically detects incoming `FX` binary frames and ASCII CLI commands:

- First two bytes equal `0x46 0x58` (`"FX"`) → switches automatically to **`fpvbot-txbridge` binary FX mode** (suppressing text logs).
- ASCII newline-terminated line (`\n`) → processed in **CLI mode**.
- Sending `USBMODE CLI\n` while not `ACTIVE` cleanly returns to CLI mode.

---

## 2. Control Protocol (`fpvbot-txbridge` Compatible `FX` Frames)

Implements the exact byte layout, CRC-16, and safety state machine of `fpvbot-txbridge/pc/txbridge/protocol.py`.

### 2.1 Frame Format

- **PC → ESP32-C5**: fixed **20 bytes**
  `[0..1] "FX" | [2] ver=1 | [3] type | [4..5] session (u16 LE) | [6..7] seq (u16 LE) | [8..17] body (10B) | [18..19] CRC-16/CCITT-FALSE`
- **ESP32-C5 → PC**: fixed **40 bytes**
  `[0..1] "FX" | [2] ver=1 | [3] type | [4..37] body (34B) | [38..39] CRC-16/CCITT-FALSE`
- CRC coverage: from `ver` (index 2) to the byte before CRC. Polynomial `0x1021`, init `0xFFFF`.

### 2.2 Frame Types

| Direction | Type | Name | Description |
|---|---|---|---|
| PC→MCU | `0x01` | `T_CONTROL` | `roll, pitch, yaw, throttle` (each `i16` `-512..+512`), `beat_echo` (`u16`) |
| PC→MCU | `0x02` | `T_COMMAND` | `CMD_HELLO (1)`, `CMD_START_REQUEST (2)`, `CMD_STOP (4)`, `CMD_INFO (5)`, extended `CMD_ARM (16)` |
| MCU→PC | `0x81` | `T_STATUS` | State (`IDLE/WAIT/ACTIVE/SAFE`), reason, session, beat, seq, timestamps (`t_now/t_rx/t_frame`), outputs, stats |
| MCU→PC | `0x82` | `T_INFO` | FW version, proto version, `output_kind=3 (ELRS_SDR_F1000)`, ch=8, frame_us=1000, `T1=100ms`, `fresh=50ms`, build_id, boot_id |
| MCU→PC | `0x83` | `T_HELLO_ACK` | nonce, new session, boot_id, proto_ver |
| MCU→PC | `0x85` | `T_CRSF_TLM` (extended) | Decoded CRSF telemetry frame (IMU `0x13`, Attitude `0x1E`, LinkStats `0x14`, Battery `0x08`, FlightMode `0x21`, etc.) + `radio_rx_us` (`u32 LE`) + `usb_tx_us` (`u32 LE`) |

### 2.3 Extended `T_CRSF_TLM (0x85)` 34-Byte Body Layout

Fits natively inside the standard 40-byte `FX` frame so `fpvbot-txbridge`'s `StreamParser` handles it seamlessly.

| Body Offset | Type | Field |
|---|---|---|
| `0..3` | `u32 LE` | `radio_rx_us`: MCU 32-bit µs timestamp when RF telemetry burst was captured |
| `4..7` | `u32 LE` | `usb_tx_us`: MCU 32-bit µs timestamp immediately prior to USB transmit |
| `8` | `u8` | `crsf_len`: CRSF frame byte length (up to 24 bytes; IMU `0x13` is 15 bytes) |
| `9` | `u8` | `flags`: `bit 0` = CRC-8 verified, `bit 1` = IMU `0x13` frame |
| `10..33` | `u8[24]` | Raw CRSF frame bytes (`[sync, len, type, payload..., crc8]`, zero-padded) |

A **Raw CRSF output mode** (`USBMODE CRSF`) is also supported for `SuperG`-compatible tooling (forwards raw CRSF `0x13` 15B immediately followed by timestamp frame `0xC8 0x0C 0x77 ...` 14B).

---

## 3. Packed CRSF IMU Telemetry Specification (Type `0x13` / 15 Bytes)

Matches `fpvbotDigital/docs/design/link.md` Section 7 and `src/fpvbot/link/crsf.py`:

| Byte | Field |
|---|---|
| `0` | Sync / Address (`0xEA` or `0xC8`) |
| `1` | Frame Length (`13` = Type 1B + Payload 11B + CRC8 1B) |
| `2` | Type = **`0x13`** (`FRAME_IMU`) |
| `3..13` | 11 bytes (88 bits) big-endian bit-packed:<br>- `sequence`: 8 bits (unsigned, 0..255)<br>- `gyro[0..2]`: 3×14 bits (signed two's complement, full-scale ±2000 deg/s)<br>- `accel[0..2]`: 3×12 bits (signed two's complement, full-scale ±16 g)<br>- `padding`: 2 bits (`00`) |
| `14` | CRSF CRC-8 (polynomial `0xD5` over `byte[2..13]`) |

### RX Timestamp Frame (`SuperG`-Compatible Type `0x77`, 14 Bytes)

Emitted immediately after each valid IMU `0x13` frame in `USBMODE CRSF`:

| Byte | Field |
|---|---|
| `0..2` | `0xC8`, `0x0C`, `0x77` |
| `3` | Preceding IMU frame `sequence` |
| `4` | Preceding IMU frame `crc8` |
| `5..8` | `radio_rx_us` (`u32 LE`) |
| `9..12` | `usb_tx_us` (`u32 LE`) |
| `13` | CRSF CRC-8 (`0xD5` over `byte[2..12]`) |

---

## 4. Text CLI Commands

Available over USB-Serial/JTAG (115200 bps, newline terminated):

| Command | Behavior |
|---|---|
| `HELP` | Print command summary |
| `STATUS` | Show TX/RX state, UID, SyncWord, telemetry ratio, slot/overrun/CRSF/IMU/Attitude/Battery stats, LQ/RSSI |
| `ELRSPHRASE <phrase>` | Derive UID from MD5 binding phrase and persist to NVS |
| `ELRSUID?` | Display current UID, SyncWord, and CRC seed |
| `TLM <ratio>` | Set telemetry ratio (`OFF`, `1:128`, `1:64`, `1:32`, `1:16`, `1:8`, `1:4`, `1:2`) |
| `POWER <0..max>` | Set TX gain step (clipped to compile-time `ELRS_TX_POWER_MAX`) |
| `PREAMBLE <16\|20\|24>` | Set FLRC AGC preamble length in bits (default `16`) |
| `BENCH` | Run on-chip ESP32-C5 SDR timing benchmark (render, DAC replay, LO retune, TX↔RX switch, RX demod) |
| `TXSTART` / `TXSTOP` | Start/stop standalone F1000 transmission (safe neutral/DISARM channels only) |
| `RXPROBE <freq_mhz> <n>` | Capture 4 MS/s RX samples at given frequency and test FLRC sync detection |
| `USBMODE <FX\|CRSF\|CLI>` | Switch USB transport mode |
