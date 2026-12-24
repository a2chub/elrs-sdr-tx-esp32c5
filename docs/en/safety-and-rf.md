> **Language**: [日本語 (Primary)](../safety-and-rf.md) | **English**

# Safety Design, RF Output Control & Failsafe

Because this project involves both **software-defined RF transmission (SDR TX)** and **real-time RC drone control (ExpressLRS)**, strict RF safety limits and failsafe interlocks are enforced by design.

---

## 1. Regulatory & RF Output Safeguards

1. **Compile-Time TX Power Hard Cap**:
   - In the ESP32-C5 HAL (`c5_sdr.c`), any power step exceeding `ELRS_TX_POWER_MAX` (default `0` = minimum TX output) is unconditionally rejected.
   - On power-up, **RF transmission is OFF** (idle RX state). No RF energy is emitted until explicitly commanded (`TXSTART` or a valid `FX` handshake + `START_REQUEST`).
2. **In-Band Frequency Fence (2400.0–2483.5 MHz)**:
   - Every LO frequency and offset is validated prior to tuning so that the carrier, IF offset, and signal bandwidth stay strictly inside the 2.4 GHz ISM band. Out-of-band requests return `-ERANGE`.
3. **Recommended Test Environment**:
   - Prefer cabled bench tests (coax + 30–60 dB attenuator) or RF shielded enclosures whenever possible.
   - Do not radiate non-certified experimental SDR waveforms unrestrictedly in public spaces.
4. **Board Marking (Tainted Board Precaution)**:
   - Development boards used with undocumented PHY debug registers should be marked as lab-only experimental hardware and never reused in certified commercial products (following `zsdr` safety guidance).

---

## 2. Drone Control Failsafe (`fpvbot-txbridge` Compliant)

| Fault Condition | Trigger | Action |
|---|---|---|
| **PC Control Timeout (`T1`)** | No valid `T_CONTROL` frame for **100 ms** | Immediately enter `SAFE` (Roll/Pitch/Yaw centered, Throttle minimum, **ARM=OFF**) |
| **Stale Heartbeat** | `beat_echo` lags current `beat` by > 5 beats (50 ms) | Enter `SAFE` |
| **Excessive RX Framing Errors** | > 10 malformed/CRC-error frames within 1 s | Enter `SAFE` |
| **USB Disconnect** | USB-Serial/JTAG disconnected continuously for >= 50 ms | Invalidate session, enter `SAFE` |
| **STOP Command** | `CMD_STOP` received from host | Immediately enter `SAFE` |
| **Anti-Unintended Re-ARM** | Entering or recovering `ACTIVE` | Force `isArmed = 0` until an explicit `ARM=OFF` state is observed |

### Mandatory Bench Testing Rules
- **Always remove propellers** before powering a flight controller or drone during bench tests.
- Standalone `TXSTART` transmits **DISARM (CH5 minimum), minimum throttle, and centered sticks** only.
