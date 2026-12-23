#!/usr/bin/env python3
"""Host CLI, benchmark runner, fpvbot-txbridge FX controller, and CRSF 0x13 IMU monitor
for elrs-sdr-tx-esp32c5.
"""

from __future__ import annotations

import argparse
import math
import os
import statistics
import struct
import sys
import termios
import time
from dataclasses import dataclass

import serial

MAGIC = b"FX"
PROTO_VER = 1
PC_LEN = 20
MCU_LEN = 40

T_CONTROL = 0x01
T_COMMAND = 0x02
T_STATUS = 0x81
T_INFO = 0x82
T_HELLO_ACK = 0x83
T_CRSF_TLM = 0x85

CMD_HELLO = 1
CMD_START_REQUEST = 2
CMD_STOP = 4
CMD_INFO = 5
CMD_ARM = 16

FRAME_IMU = 0x13
FRAME_LINK_STATS = 0x14
FRAME_BATTERY = 0x08
FRAME_ATTITUDE = 0x1E
FRAME_FLIGHT_MODE = 0x21
FRAME_IMU_TIME = 0x77


def crc16_ccitt(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def crc8_dvb_s2(data: bytes) -> int:
    crc = 0
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ 0xD5) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


def build_pc_frame(ftype: int, session: int, seq: int, body: bytes) -> bytes:
    assert len(body) == 10
    head = MAGIC + struct.pack("<BBHH", PROTO_VER, ftype, session & 0xFFFF, seq & 0xFFFF) + body
    return head + struct.pack("<H", crc16_ccitt(head[2:]))


def build_cmd(cmd: int, session: int = 0, seq: int = 0, arg: int = 0) -> bytes:
    return build_pc_frame(T_COMMAND, session, seq, struct.pack("<BBII", cmd, 0, arg & 0xFFFFFFFF, 0))


def build_ctrl(session: int, seq: int, r: int, p: int, y: int, t: int, beat: int) -> bytes:
    return build_pc_frame(T_CONTROL, session, seq, struct.pack("<hhhhH", r, p, y, t, beat & 0xFFFF))


@dataclass
class ImuSample:
    seq: int
    gyro_dps: tuple[float, float, float]
    accel_g: tuple[float, float, float]


def parse_imu_0x13(frame: bytes, gyro_fs_dps: float = 2000.0, accel_fs_g: float = 16.0) -> ImuSample | None:
    if len(frame) != 15 or frame[1] != 13 or frame[2] != FRAME_IMU:
        return None
    if crc8_dvb_s2(frame[2:-1]) != frame[-1]:
        return None
    bits = int.from_bytes(frame[3:14], "big")
    pos = 88

    def take(width: int, signed: bool) -> int:
        nonlocal pos
        pos -= width
        val = (bits >> pos) & ((1 << width) - 1)
        if signed and (val & (1 << (width - 1))):
            val -= 1 << width
        return val

    seq = take(8, False)
    gyro_raw = [take(14, True) for _ in range(3)]
    accel_raw = [take(12, True) for _ in range(3)]
    gyro_dps = tuple(v * gyro_fs_dps / 8191.0 for v in gyro_raw)
    accel_g = tuple(v * accel_fs_g / 2047.0 for v in accel_raw)
    return ImuSample(seq, gyro_dps, accel_g)


def parse_attitude_0x1e(frame: bytes) -> tuple[float, float, float] | None:
    if len(frame) != 10 or frame[1] != 8 or frame[2] != FRAME_ATTITUDE:
        return None
    if crc8_dvb_s2(frame[2:-1]) != frame[-1]:
        return None
    pitch_e4, roll_e4, yaw_e4 = struct.unpack_from(">hhh", frame, 3)
    k = 180.0 / (math.pi * 10000.0)
    return (pitch_e4 * k, roll_e4 * k, yaw_e4 * k)


def parse_battery_0x08(frame: bytes) -> tuple[float, float] | None:
    if len(frame) < 12 or frame[2] != FRAME_BATTERY:
        return None
    if crc8_dvb_s2(frame[2:-1]) != frame[-1]:
        return None
    v_dv, i_da = struct.unpack_from(">HH", frame, 3)
    return (v_dv * 0.1, i_da * 0.1)


def open_serial(port: str, timeout: float = 0.2) -> serial.Serial:
    """Open ESP32-C5 USB-Serial/JTAG without triggering DTR/RTS auto-reset (HUPCL cleared)."""
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        attrs = termios.tcgetattr(fd)
        attrs[2] &= ~termios.HUPCL
        termios.tcsetattr(fd, termios.TCSANOW, attrs)
    finally:
        os.close(fd)

    ser = serial.Serial()
    ser.port = port
    ser.baudrate = 115200
    ser.timeout = timeout
    ser.open()
    # Keep HUPCL cleared so closing does not drop DTR and reset ESP32-C5
    attrs = termios.tcgetattr(ser.fileno())
    attrs[2] &= ~termios.HUPCL
    termios.tcsetattr(ser.fileno(), termios.TCSANOW, attrs)
    return ser


def send_cli(port: str, command: str, wait_s: float = 1.0) -> str:
    with open_serial(port, timeout=0.1) as ser:
        ser.reset_input_buffer()
        ser.write(("\n" + command.strip() + "\n").encode("ascii"))
        ser.flush()
        out = bytearray()
        deadline = time.monotonic() + wait_s
        while time.monotonic() < deadline:
            chunk = ser.read(512)
            if chunk:
                out.extend(chunk)
                if b"=== ESP32-C5 SDR BENCHMARK END ===" in out:
                    break
            elif out and "BENCH" not in command.upper():
                break
        return out.decode("utf-8", errors="replace")


def run_fx_session(port: str, duration_s: float, roll: int, pitch: int, yaw: int, thr: int) -> None:
    buf = bytearray()
    session = 0
    beat = 0
    seq = 1
    status_cnt = 0
    tlm_cnt = 0
    imu_cnt = 0
    att_cnt = 0
    t_start = time.monotonic()

    with open_serial(port, timeout=0.005) as ser:
        ser.reset_input_buffer()
        nonce = int.from_bytes(os.urandom(4), "little") or 1
        ser.write(build_cmd(CMD_HELLO, 0, 0, nonce))
        ser.write(build_cmd(CMD_INFO, 0, 0, 0))
        ser.flush()

        started = False
        next_tx = time.monotonic()

        try:
            while time.monotonic() - t_start < duration_s:
                now = time.monotonic()
                data = ser.read(512)
                if data:
                    buf.extend(data)
                    while len(buf) >= 2:
                        if buf[0:2] != MAGIC:
                            del buf[0]
                            continue
                        if len(buf) < MCU_LEN:
                            break
                        raw = bytes(buf[:MCU_LEN])
                        if raw[2] == PROTO_VER and crc16_ccitt(raw[2:38]) == struct.unpack_from("<H", raw, 38)[0]:
                            del buf[:MCU_LEN]
                            ftype = raw[3]
                            body = raw[4:38]
                            if ftype == T_HELLO_ACK:
                                ack_nonce, ack_ses, boot_id, pv = struct.unpack_from("<IHIB", body)
                                if ack_nonce == nonce and ack_ses != 0:
                                    session = ack_ses
                                    print(f"[FX] HELLO_ACK session={session} boot_id=0x{boot_id:08X} pv={pv}")
                            elif ftype == T_INFO:
                                ma, mi, pa, pv, kind, ch, _, _, fus = struct.unpack_from("<BBBBBBBBH", body)
                                print(f"[FX] INFO fw={ma}.{mi}.{pa} kind={kind} ch={ch} frame_us={fus}")
                            elif ftype == T_STATUS:
                                st, rs, ses, bt, lseq, fseq = struct.unpack_from("<BBHHHH", body)
                                beat = bt
                                status_cnt += 1
                                if status_cnt % 50 == 0:
                                    print(f"[FX] STATUS state={st} reason={rs} ses={ses} beat={bt} lseq={lseq} fseq={fseq}")
                            elif ftype == T_CRSF_TLM:
                                rx_us, tx_us, clen, flags = struct.unpack_from("<IIBB", body)
                                crsf = body[10 : 10 + clen]
                                tlm_cnt += 1
                                imu = parse_imu_0x13(crsf)
                                if imu is not None:
                                    imu_cnt += 1
                                    if imu_cnt % 10 == 1:
                                        print(
                                            f"[IMU 0x13] seq={imu.seq} rx_us={rx_us} "
                                            f"gyro=({imu.gyro_dps[0]:+.1f},{imu.gyro_dps[1]:+.1f},{imu.gyro_dps[2]:+.1f})dps "
                                            f"acc=({imu.accel_g[0]:+.2f},{imu.accel_g[1]:+.2f},{imu.accel_g[2]:+.2f})g"
                                        )
                                else:
                                    att = parse_attitude_0x1e(crsf)
                                    if att is not None:
                                        att_cnt += 1
                                        if att_cnt % 5 == 1:
                                            print(
                                                f"[ATT 0x1E] rx_us={rx_us} "
                                                f"pitch={att[0]:+.1f}deg roll={att[1]:+.1f}deg yaw={att[2]:+.1f}deg"
                                            )
                                    else:
                                        batt = parse_battery_0x08(crsf)
                                        if batt is not None and tlm_cnt <= 20:
                                            print(f"[BATT 0x08] {batt[0]:.1f}V {batt[1]:.1f}A")
                        else:
                            del buf[0]

                if session != 0 and now >= next_tx:
                    # Wait for first heartbeat from MCU before sending START_REQUEST
                    if not started:
                        ser.write(build_ctrl(session, seq, 0, 0, 0, -512, beat))
                        seq = (seq + 1) & 0xFFFF
                        if beat != 0:
                            ser.write(build_cmd(CMD_START_REQUEST, session, seq, beat))
                            seq = (seq + 1) & 0xFFFF
                            started = True
                    else:
                        ser.write(build_ctrl(session, seq, roll, pitch, yaw, thr, beat))
                        seq = (seq + 1) & 0xFFFF
                    ser.flush()
                    next_tx = now + 0.010  # 100 Hz control feed
        finally:
            if session != 0:
                ser.write(build_cmd(CMD_STOP, session, seq, 0))
                ser.flush()
                time.sleep(0.05)
            ser.write(b"USBMODE CLI\n")
            ser.flush()
            print(f"[FX] DONE status={status_cnt} tlm={tlm_cnt} imu={imu_cnt} att={att_cnt}")


def main() -> int:
    ap = argparse.ArgumentParser(description="ESP32-C5 ExpressLRS 4.x F1000 SDR TX host tool")
    sub = ap.add_subparsers(dest="cmd", required=True)

    p_info = sub.add_parser("info", help="Query STATUS via CLI")
    p_info.add_argument("--port", default="/dev/cu.usbmodem112401")

    p_bench = sub.add_parser("bench", help="Run on-chip ESP32-C5 SDR hardware benchmark")
    p_bench.add_argument("--port", default="/dev/cu.usbmodem112401")

    p_phrase = sub.add_parser("phrase", help="Set ELRS 4.x binding phrase (persisted in NVS)")
    p_phrase.add_argument("--port", default="/dev/cu.usbmodem112401")
    p_phrase.add_argument("phrase", help="Binding phrase string")

    p_cli = sub.add_parser("cli", help="Send arbitrary CLI command")
    p_cli.add_argument("--port", default="/dev/cu.usbmodem112401")
    p_cli.add_argument("text", nargs="+")

    p_fx = sub.add_parser("tx", help="Run fpvbot-txbridge FX control + CRSF IMU telemetry session")
    p_fx.add_argument("--port", default="/dev/cu.usbmodem112401")
    p_fx.add_argument("--seconds", type=float, default=5.0)
    p_fx.add_argument("--roll", type=int, default=0)
    p_fx.add_argument("--pitch", type=int, default=0)
    p_fx.add_argument("--yaw", type=int, default=0)
    p_fx.add_argument("--throttle", type=int, default=-512)

    args = ap.parse_args()
    if args.cmd == "info":
        print(send_cli(args.port, "STATUS", wait_s=0.6))
    elif args.cmd == "bench":
        print(send_cli(args.port, "BENCH", wait_s=3.0))
    elif args.cmd == "phrase":
        print(send_cli(args.port, f"ELRSPHRASE {args.phrase}", wait_s=0.8))
    elif args.cmd == "cli":
        print(send_cli(args.port, " ".join(args.text), wait_s=1.0))
    elif args.cmd == "tx":
        run_fx_session(args.port, args.seconds, args.roll, args.pitch, args.yaw, args.throttle)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
