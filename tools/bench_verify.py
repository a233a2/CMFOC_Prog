#!/usr/bin/env python3
"""
CMFOC_Prog1.0 Automated Hardware Bench Verification Suite
=========================================================
Tests live CMFOC 3.0 hardware over:
  - UART (COM10 @ 1,500,000 bps): ASCII CLI + 0xAA 0xBB CRC16 binary telemetry
  - CAN0 (COM13 CANable 2.0 SLCAN @ 1 Mbps): CMFOC v1.0 version/status queries + MIT feedback

Modes:
  --mode static : Non-moving verification (PING, VERSION, STATUS, 500 Hz binary stream, CAN loopback & SLCAN query)
  --mode motion : Safe low-current ALIGN, Flash SAVE, Dual-Axis SPEED & POS verification (respects 24V 1A PSU!)
"""

from __future__ import annotations

import argparse
import struct
import sys
import time
from typing import List, Optional, Tuple

import serial

SYNC_0 = 0xAA
SYNC_1 = 0xBB
PROTO_VER = 0x10
TYPE_TELEM_DUAL = 0x01
TELEM_PAYLOAD_LEN = 96

HDR_FMT = "<IIHhhH"
AXIS_FMT = "<BBBBHHhhhhhHiiiiHh"
TELEM_STRUCT = struct.Struct(HDR_FMT + AXIS_FMT[1:] + AXIS_FMT[1:])
assert TELEM_STRUCT.size == TELEM_PAYLOAD_LEN


def crc16_ccitt(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


class HybridStreamParser:
    def __init__(self) -> None:
        self.buf = bytearray()
        self.lines: List[str] = []
        self.frames: List[tuple] = []
        self.crc_errors = 0

    def feed(self, chunk: bytes) -> None:
        self.buf.extend(chunk)
        while self.buf:
            b0 = self.buf[0]
            if b0 == SYNC_0:
                if len(self.buf) < 2:
                    break
                if self.buf[1] != SYNC_1:
                    del self.buf[0]
                    continue
                if len(self.buf) < 5:
                    break
                ver = self.buf[2]
                ptype = self.buf[3]
                plen = self.buf[4]
                total = 5 + plen + 2
                if len(self.buf) < total:
                    break
                raw = bytes(self.buf[:total])
                del self.buf[:total]
                rx_crc = raw[-2] | (raw[-1] << 8)
                calc_crc = crc16_ccitt(raw[2:-2])
                if rx_crc == calc_crc and ver == PROTO_VER and ptype == TYPE_TELEM_DUAL and plen == TELEM_PAYLOAD_LEN:
                    self.frames.append(TELEM_STRUCT.unpack(raw[5:-2]))
                else:
                    self.crc_errors += 1
            else:
                # Scan up to newline or next SYNC_0
                nl_idx = self.buf.find(b"\n")
                sync_idx = self.buf.find(bytes([SYNC_0]))
                if nl_idx != -1 and (sync_idx == -1 or nl_idx < sync_idx):
                    line = bytes(self.buf[:nl_idx]).decode("ascii", errors="ignore").strip()
                    del self.buf[:nl_idx + 1]
                    if line:
                        self.lines.append(line)
                elif sync_idx != -1 and sync_idx > 0:
                    partial = bytes(self.buf[:sync_idx]).decode("ascii", errors="ignore").strip()
                    del self.buf[:sync_idx]
                    if partial:
                        self.lines.append(partial)
                else:
                    break


def send_cmd(ser: serial.Serial, parser: HybridStreamParser, cmd: str, wait_s: float = 0.15) -> List[str]:
    parser.lines.clear()
    ser.write((cmd + "\r\n").encode("ascii"))
    t_end = time.perf_counter() + wait_s
    while time.perf_counter() < t_end:
        n = ser.in_waiting
        if n:
            parser.feed(ser.read(n))
        else:
            time.sleep(0.005)
    return list(parser.lines)


def test_slcan_live(can_port: str) -> bool:
    print(f"\n=== Live CAN0 Bus Test via CANable ({can_port}) ===")
    try:
        ser = serial.Serial(can_port, 115200, timeout=0.05)
    except Exception as e:
        print(f"  [SKIP] Could not open {can_port}: {e}")
        return False
    try:
        time.sleep(0.05)
        ser.write(b"C\r")
        time.sleep(0.03)
        ser.reset_input_buffer()
        ser.write(b"S8\r")  # 1 Mbps
        time.sleep(0.03)
        ser.write(b"O\r")
        time.sleep(0.05)
        ser.reset_input_buffer()

        def xfer(std_id: int, data: bytes) -> Optional[Tuple[int, bytes]]:
            frame = f"t{std_id:03X}{len(data):X}{data.hex().upper()}\r"
            ser.write(frame.encode("ascii"))
            buf = bytearray()
            t_end = time.perf_counter() + 0.15
            while time.perf_counter() < t_end:
                c = ser.read(64)
                if c:
                    buf.extend(c)
                while b"\r" in buf:
                    idx = buf.index(b"\r")
                    line = bytes(buf[:idx]).decode("ascii", errors="ignore").strip()
                    del buf[:idx + 1]
                    if line.startswith("t") and len(line) >= 5:
                        cid = int(line[1:4], 16)
                        dlc = int(line[4], 16)
                        pl = bytes.fromhex(line[5:5 + dlc * 2])
                        return cid, pl
            return None

        ok_all = True
        for ax, rx_id in [(1, 0x01), (2, 0x02)]:
            rsp = xfer(0x100 + rx_id, bytes([0x01, 0, 0, 0, 0, 0, 0, 0]))
            if rsp and rsp[0] == (0x200 + rx_id):
                d = rsp[1]
                print(f"  [PASS] M{ax} CAN Version Query (0x{0x100+rx_id:03X}->0x{rsp[0]:03X}): "
                      f"fw={d[1]}.{d[2]}.{d[3]} proto=0x{d[4]:02X} hw=CMFOC{d[5]/10:.1f} axes={d[6]} ax={d[7]}")
            else:
                print(f"  [FAIL] M{ax} CAN Version Query: rsp={rsp}")
                ok_all = False

            rsp2 = xfer(0x100 + rx_id, bytes([0x02, 0, 0, 0, 0, 0, 0, 0]))
            if rsp2 and rsp2[0] == (0x200 + rx_id):
                d = rsp2[1]
                print(f"  [PASS] M{ax} CAN Status Query: state={d[1]} fault={d[2]} mode={d[3]} "
                      f"flags=0x{d[4]:02X} vbus={d[5]/10:.1f}V T={struct.unpack('b', bytes([d[6]]))[0]}C auth={d[7]}")
            else:
                print(f"  [FAIL] M{ax} CAN Status Query: rsp={rsp2}")
                ok_all = False

            # Zero-DLC MIT ping -> expects feedback on master_id 0x00
            rsp3 = xfer(rx_id, b"")
            if rsp3 and rsp3[0] == 0x00 and len(rsp3[1]) == 8:
                print(f"  [PASS] M{ax} MIT Feedback Ping (0x{rx_id:03X}->0x000): {rsp3[1].hex(' ').upper()}")
            else:
                print(f"  [FAIL] M{ax} MIT Feedback Ping: rsp={rsp3}")
                ok_all = False
        return ok_all
    finally:
        try:
            ser.write(b"C\r")
            time.sleep(0.02)
            ser.close()
        except Exception:
            pass


def run_static(ser: serial.Serial, can_port: str) -> bool:
    p = HybridStreamParser()
    ok = True

    print("=== 1. ASCII CLI & Version/Board Verification @ 1,500,000 bps ===")
    for cmd in ["TELEM OFF", "PING", "VERSION", "BOARD", "STATUS", "PARAMS ALL", "ENCDIAG", "CAN SHOW", "CAN LOOPBACK"]:
        lines = send_cmd(ser, p, cmd, wait_s=0.18)
        print(f"> {cmd}")
        for ln in lines:
            print(f"  {ln}")
        if not lines:
            print(f"  [FAIL] No response to {cmd}")
            ok = False

    print("\n=== 2. High-Speed 500 Hz Binary Telemetry Stress Test (3.0 s @ 1.5 Mbps) ===")
    p.frames.clear()
    p.crc_errors = 0
    lines = send_cmd(ser, p, "TELEM BIN 500", wait_s=0.05)
    print("  Start:", lines)
    t0 = time.perf_counter()
    while time.perf_counter() - t0 < 3.0:
        n = ser.in_waiting
        if n:
            p.feed(ser.read(n))
        else:
            time.sleep(0.001)
    send_cmd(ser, p, "TELEM OFF", wait_s=0.08)

    n_frames = len(p.frames)
    seqs = [f[0] for f in p.frames]
    gaps = sum(max(0, seqs[i] - seqs[i - 1] - 1) for i in range(1, len(seqs))) if len(seqs) > 1 else 0
    rate = n_frames / 3.0
    print(f"  Frames received : {n_frames} ({rate:.1f} Hz)")
    print(f"  CRC errors      : {p.crc_errors}")
    print(f"  Sequence gaps   : {gaps}")
    if n_frames > 0:
        last = p.frames[-1]
        print(f"  Last sample     : seq={last[0]} up={last[1]}ms vbus={last[2]/1000:.3f}V "
              f"T1={last[3]/10:.1f}C T2={last[4]/10:.1f}C "
              f"M1(st={last[6]},enc={last[10]},isr={last[22]/10:.1f}us) "
              f"M2(st={last[24]},enc={last[28]},isr={last[40]/10:.1f}us)")
    if n_frames < 1200 or p.crc_errors > 0 or gaps > 2:
        print("  [FAIL] Binary stream integrity check failed!")
        ok = False
    else:
        print("  [PASS] 500 Hz CRC16 binary telemetry @ 1.5 Mbps lossless!")

    if can_port:
        if not test_slcan_live(can_port):
            ok = False

    return ok


def run_motion(ser: serial.Serial) -> bool:
    p = HybridStreamParser()
    print("\n=== 3. Safe Dual-Axis ALIGN, Closed-Loop SPEED, POS & Flash SAVE Test ===")
    # Ensure safe limits for 24V 1A PSU
    print("  Setting conservative bench limits (0.45 A Iq, 0.35 A Cal)...")
    for cmd in ["STOP ALL", "LIMIT ALL 0.45 10.0 1500 0.35"]:
        print(" ", send_cmd(ser, p, cmd, 0.1))

    # Calibrate M1 then M2 sequentially (keeps PSU peak current < 0.4 A!)
    for ax in (1, 2):
        print(f"\n  Running ALIGN on M{ax}...")
        p.lines.clear()
        ser.write(f"CAL {ax}\r\n".encode("ascii"))
        done = False
        t0 = time.perf_counter()
        while time.perf_counter() - t0 < 10.0:
            n = ser.in_waiting
            if n:
                p.feed(ser.read(n))
            for ln in p.lines:
                print(f"    {ln}")
                if f"CAL_DONE M{ax}" in ln:
                    done = True
            p.lines.clear()
            if done:
                break
            time.sleep(0.05)
        if not done:
            print(f"  [FAIL] M{ax} ALIGN did not complete!")
            send_cmd(ser, p, "STOP ALL", 0.1)
            return False

    print("\n  Saving calibration & config to Bank 1 Flash...")
    save_lines = send_cmd(ser, p, "SAVE", 0.4)
    print(" ", save_lines)
    if not any("OK SAVED" in l for l in save_lines):
        print("  [FAIL] Flash SAVE failed!")
        return False

    # Dual-axis closed-loop SPEED test: M1=+60 RPM, M2=-60 RPM for 2.5s while streaming 200Hz binary
    print("\n  Testing Dual-Axis Closed-Loop SPEED (M1=+60 RPM, M2=-60 RPM)...")
    for cmd in ["MODE ALL SPEED", "RPM 1 60", "RPM 2 -60", "TELEM BIN 200", "START ALL"]:
        send_cmd(ser, p, cmd, 0.08)

    p.frames.clear()
    t0 = time.perf_counter()
    while time.perf_counter() - t0 < 2.5:
        n = ser.in_waiting
        if n:
            p.feed(ser.read(n))
        time.sleep(0.005)

    # Check steady-state tail (last 0.8s)
    tail = p.frames[-160:] if len(p.frames) >= 160 else p.frames
    m1_rpms = [f[18] / 10.0 for f in tail]
    m2_rpms = [f[36] / 10.0 for f in tail]
    m1_avg = sum(m1_rpms) / max(1, len(m1_rpms))
    m2_avg = sum(m2_rpms) / max(1, len(m2_rpms))
    m1_iq = sum(f[13] for f in tail) / max(1, len(tail))
    m2_iq = sum(f[31] for f in tail) / max(1, len(tail))
    print(f"  SPEED steady-state: M1={m1_avg:+.2f} RPM (Iq={m1_iq:+.1f} mA) | M2={m2_avg:+.2f} RPM (Iq={m2_iq:+.1f} mA)")

    # Transition smoothly to POS mode (+180 deg / -180 deg)
    print("\n  Testing Dual-Axis Closed-Loop POSITION (ZERO -> M1=+180 deg, M2=-180 deg)...")
    send_cmd(ser, p, "RPM ALL 0", 0.3)
    send_cmd(ser, p, "STOP ALL", 0.2)
    send_cmd(ser, p, "ZERO ALL", 0.1)
    send_cmd(ser, p, "MODE ALL POS", 0.1)
    send_cmd(ser, p, "POS 1 180", 0.05)
    send_cmd(ser, p, "POS 2 -180", 0.05)
    send_cmd(ser, p, "START ALL", 0.05)

    p.frames.clear()
    t0 = time.perf_counter()
    while time.perf_counter() - t0 < 1.8:
        n = ser.in_waiting
        if n:
            p.feed(ser.read(n))
        time.sleep(0.005)

    pos_tail = p.frames[-60:] if len(p.frames) >= 60 else p.frames
    m1_pos = sum(f[20] / 100.0 for f in pos_tail) / max(1, len(pos_tail))
    m2_pos = sum(f[38] / 100.0 for f in pos_tail) / max(1, len(pos_tail))
    print(f"  POS settled      : M1={m1_pos:+.2f} deg (ref +180) | M2={m2_pos:+.2f} deg (ref -180)")

    # Safe stop!
    send_cmd(ser, p, "STOP ALL", 0.1)
    send_cmd(ser, p, "TELEM OFF", 0.1)
    print("  Final STATUS:")
    for ln in send_cmd(ser, p, "STATUS", 0.15):
        print("   ", ln)

    ok_spd = abs(m1_avg - 60.0) < 3.0 and abs(m2_avg + 60.0) < 3.0
    ok_pos = abs(m1_pos - 180.0) < 2.0 and abs(m2_pos + 180.0) < 2.0
    print(f"\n  Motion Summary: SPEED={'PASS' if ok_spd else 'FAIL'} | POS={'PASS' if ok_pos else 'FAIL'} | CRC_ERR={p.crc_errors}")
    return ok_spd and ok_pos and (p.crc_errors == 0)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM10")
    ap.add_argument("--baud", type=int, default=1500000)
    ap.add_argument("--can-port", default="COM13")
    ap.add_argument("--mode", choices=["static", "motion", "all"], default="static")
    args = ap.parse_args()

    ser = serial.Serial(args.port, args.baud, timeout=0.05)
    try:
        time.sleep(0.15)
        ser.reset_input_buffer()
        ok = True
        if args.mode in ("static", "all"):
            ok = run_static(ser, args.can_port) and ok
        if args.mode in ("motion", "all"):
            ok = run_motion(ser) and ok
        return 0 if ok else 1
    finally:
        try:
            ser.write(b"STOP ALL\r\nTELEM OFF\r\n")
            time.sleep(0.05)
            ser.close()
        except Exception:
            pass


if __name__ == "__main__":
    sys.exit(main())
