"""Comprehensive Live Hardware Bench Verification for CMFOC_Prog1.0 Phase 3 (v1.0.0-rc.1).

Exercises on real CMFOC 3.0 (COM10 @ 1.5 Mbps + CANable COM13 @ 1 Mbps):
  1. ALIGN calibration (M1 & M2)
  2. M1 60 RPM baseline speed ripple (before anti-cogging)
  3. Locked-rotor 6-point Deadtime + Rs identification (M1 & M2)
  4. 256-bin Bidirectional ILC Anti-Cogging (M1 2-pass ILC + M2 1-pass) + COGDUMP
  5. M1 60 RPM speed ripple AFTER anti-cogging (A/B comparison!)
  6. 10-point Bidirectional Friction ID (M1 & M2) + FRICDATA
  7. Bank 1 Page 0 + Page 1 Flash SAVE & LOAD persistence
  8. 20 kHz Current Step & 1 kHz Speed Step Capture + Bandwidth Analysis
  9. Live CANable 2.0 structured target (0x03) + dual-axis MIT feedback
"""

from __future__ import annotations

import argparse
import math
import statistics
import struct
import sys
import time
from pathlib import Path
from typing import List, Optional, Tuple

import serial

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "host"))

from cmfoc_studio.protocol.can_link import (  # noqa: E402
    CMD_DISABLE,
    CMD_ENABLE,
    CMD_MODE_MIT,
    CMD_MODE_SPEED,
    MIT_PRESETS,
    pack_can_target_cmd,
    pack_mit_cmd,
    unpack_mit_fb,
)
from cmfoc_studio.protocol.constants import analyze_step_response  # noqa: E402
from cmfoc_studio.protocol.uart_link import HybridParser  # noqa: E402


class BoardRunner:
    def __init__(self, port: str, baud: int) -> None:
        self.ser = serial.Serial(port, baud, timeout=0.05)
        time.sleep(0.15)
        self.ser.reset_input_buffer()
        self.parser = HybridParser()

    def close(self) -> None:
        try:
            self.cmd("TELEM OFF", 0.05)
            self.cmd("STOP ALL", 0.05)
            self.cmd("CAN MODE DISABLE", 0.05)
        except Exception:
            pass
        self.ser.close()

    def cmd(self, s: str, wait: float = 0.08) -> List[str]:
        self.ser.reset_input_buffer()
        self.parser.reset()
        self.ser.write((s.strip() + "\r\n").encode("ascii"))
        time.sleep(wait)
        raw = self.ser.read(self.ser.in_waiting or 4096)
        lines, _ = self.parser.feed(raw, time.perf_counter())
        return lines

    def wait_event(self, prefix: str, timeout_s: float) -> Tuple[Optional[str], List[str]]:
        t0 = time.perf_counter()
        all_lines: List[str] = []
        while (time.perf_counter() - t0) < timeout_s:
            chunk = self.ser.read(self.ser.in_waiting or 1)
            if chunk:
                lines, _ = self.parser.feed(chunk, time.perf_counter())
                for ln in lines:
                    all_lines.append(ln)
                    if ln.startswith(prefix):
                        return ln, all_lines
                    if ln.startswith(("EVENT FRIC_FAIL", "EVENT DT_FAIL", "ERR ")):
                        return ln, all_lines
        return None, all_lines

    def measure_speed_ripple(self, axis: int, rpm: float, duration_s: float = 2.5) -> Tuple[float, float, int]:
        self.cmd(f"MODE {axis} SPEED")
        self.cmd(f"RPM {axis} {rpm:.1f}")
        self.cmd(f"START {axis}")
        time.sleep(0.9)  # settle
        self.cmd("TELEM BIN 500", 0.05)
        self.parser.reset()
        rpms: List[float] = []
        t0 = time.perf_counter()
        while (time.perf_counter() - t0) < duration_s:
            chunk = self.ser.read(self.ser.in_waiting or 256)
            if chunk:
                _, frames = self.parser.feed(chunk, time.perf_counter())
                for fr in frames:
                    rpms.append(fr.axes[axis - 1].rpm)
        self.cmd("TELEM OFF", 0.05)
        self.cmd(f"STOP {axis}", 0.08)
        mean_r = statistics.mean(rpms) if rpms else 0.0
        std_r = statistics.pstdev(rpms) if len(rpms) > 1 else 0.0
        return mean_r, std_r, len(rpms)


def slcan_tx_rx(cser: serial.Serial, cid: int, payload: bytes, wait_s: float = 0.08) -> List[Tuple[int, bytes]]:
    cser.reset_input_buffer()
    frame = f"t{cid & 0x7FF:03X}{len(payload):X}{payload.hex().upper()}\r".encode("ascii")
    cser.write(frame)
    time.sleep(wait_s)
    raw = cser.read(cser.in_waiting or 512).decode("ascii", errors="ignore")
    out: List[Tuple[int, bytes]] = []
    for tok in raw.split("\r"):
        tok = tok.strip()
        if tok.startswith("t") and len(tok) >= 5:
            try:
                rx_id = int(tok[1:4], 16)
                dlc = int(tok[4], 16)
                pl = bytes.fromhex(tok[5 : 5 + dlc * 2])
                out.append((rx_id, pl))
            except ValueError:
                pass
    return out


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM10")
    ap.add_argument("--baud", type=int, default=1500000)
    ap.add_argument("--can-port", default="COM13")
    args = ap.parse_args()

    br = BoardRunner(args.port, args.baud)
    try:
        br.cmd("TELEM OFF", 0.1)
        br.cmd("STOP ALL", 0.1)
        for _ in range(3):
            br.cmd("CLEAR ALL", 0.1)
            time.sleep(0.55)
            st_lines = br.cmd("STATUS", 0.1)
            if all("st=READY" in l for l in st_lines if l.startswith(("M1 ", "M2 "))):
                break

        print("=== 1. Version & Board Check ===")
        for ln in br.cmd("VERSION") + br.cmd("BOARD"):
            print(" ", ln)

        print("\n=== 2. Dual Encoder ALIGN (M1 then M2) ===")
        for ax in (1, 2):
            print(f"  Starting CAL {ax}:", br.cmd(f"CAL {ax}", 0.05))
            evt, _ = br.wait_event(f"EVENT CAL_DONE M{ax}", 15.0)
            print(f"  Result M{ax}: {evt}")
            assert evt and evt.startswith("EVENT CAL_DONE"), f"CAL {ax} failed: {evt}"
            time.sleep(0.25)

        print("\n=== 3. M1 60 RPM Baseline Ripple (BEFORE Anti-Cogging) ===")
        m_pre, std_pre, n_pre = br.measure_speed_ripple(1, 60.0, 2.5)
        print(f"  M1 60 RPM (OFF): mean={m_pre:.2f} RPM, std={std_pre:.2f} RPM ({n_pre} samples)")

        print("\n=== 4. Locked-Rotor Deadtime + Rs Identification (M1 & M2) ===")
        for ax in (1, 2):
            print(f"  DTCAL {ax}:", br.cmd(f"DTCAL {ax}", 0.05))
            evt, _ = br.wait_event(f"EVENT DT_DONE M{ax}", 6.0)
            print(f"  Result M{ax}: {evt}")
            assert evt and evt.startswith("EVENT DT_DONE"), f"DTCAL {ax} failed: {evt}"
            time.sleep(0.2)

        print("\n=== 5. 256-bin Bidirectional ILC Anti-Cogging (M1 x2 ILC + M2 x1) ===")
        for ax, passes in ((1, 2), (2, 1)):
            for p in range(1, passes + 1):
                print(f"  COGCAL {ax} (pass {p}):", br.cmd(f"COGCAL {ax}", 0.05))
                evt, _ = br.wait_event(f"EVENT COG_DONE M{ax}", 22.0)
                print(f"  Result M{ax} pass {p}: {evt}")
                assert evt and evt.startswith("EVENT COG_DONE"), f"COGCAL {ax} failed: {evt}"
                time.sleep(0.25)

        print("\n=== 5b. Verify COGDUMP 1 & 2 (256 bins lossless) ===")
        for ax in (1, 2):
            br.ser.reset_input_buffer()
            br.parser.reset()
            br.ser.write(f"COGDUMP {ax}\r\n".encode("ascii"))
            done_ln, lines = br.wait_event(f"COGDONE M{ax}", 3.0)
            lut_lines = [l for l in lines if l.startswith(f"COGLUT M{ax} ")]
            print(f"  M{ax}: {len(lut_lines)} rows (256 bins), {done_ln}")
            assert len(lut_lines) == 16 and done_ln, f"COGDUMP {ax} incomplete!"

        print("\n=== 6. M1 60 RPM Ripple AFTER 2-pass ILC Anti-Cogging ===")
        m_post, std_post, n_post = br.measure_speed_ripple(1, 60.0, 2.5)
        reduction = (1.0 - std_post / max(std_pre, 1e-6)) * 100.0
        print(f"  M1 60 RPM (ILC ON): mean={m_post:.2f} RPM, std={std_post:.2f} RPM ({n_post} samples)")
        print(f"  >>> Anti-Cogging Ripple Reduction on M1: {std_pre:.2f} -> {std_post:.2f} RPM ({reduction:+.1f}%) <<<")

        print("\n=== 7. 10-Point Bidirectional Friction Identification (M1 & M2) ===")
        for ax in (1, 2):
            print(f"  FRICCAL {ax}:", br.cmd(f"FRICCAL {ax}", 0.05))
            evt, _ = br.wait_event(f"EVENT FRIC_DONE M{ax}", 35.0)
            print(f"  Result M{ax}: {evt}")
            assert evt and evt.startswith("EVENT FRIC_DONE"), f"FRICCAL {ax} failed: {evt}"
            pts = br.cmd(f"FRICDATA {ax}", 0.12)
            for pl in pts:
                if pl.startswith("FRICPT "):
                    print("   ", pl)
            time.sleep(0.25)

        print("\n=== 8. Unified COMP Status & Bank 1 Page 0+1 Flash SAVE/LOAD ===")
        for ln in br.cmd("COMP ALL", 0.1):
            print(" ", ln)
        print("  SAVE:", br.cmd("SAVE", 0.35))
        print("  LOAD:", br.cmd("LOAD", 0.15))
        for ln in br.cmd("BOARD", 0.1):
            print(" ", ln)
            if ln.startswith("BOARD "):
                assert "flash=1(" in ln and "cog=1" in ln, f"Flash cog persistence missing: {ln}"

        print("\n=== 9. Onboard 20 kHz Current Step & 1 kHz Speed Step + Bandwidth ===")
        for label, cmd_str, wait_s in [
            ("M1 20kHz Current Step (+0.25A d-axis)", "STEP 1 CUR 0.25 400", 3.0),
            ("M2 20kHz Current Step (+0.25A d-axis)", "STEP 2 CUR 0.25 400", 3.0),
            ("M1 1kHz Speed Step (0 -> 200 RPM)", "STEP 1 SPD 0 200 500", 5.0),
        ]:
            ack = br.cmd(cmd_str, 0.05)
            print(f"  {label}:", ack)
            evt = next((l for l in ack if l.startswith("EVENT STEP_DONE")), None)
            if evt is None:
                evt, _ = br.wait_event("EVENT STEP_DONE", wait_s)
            print("   ", evt)
            assert evt and evt.startswith("EVENT STEP_DONE"), f"STEP failed: {evt}"
            br.ser.reset_input_buffer()
            br.parser.reset()
            br.ser.write(b"STEP DUMP\r\n")
            done_ln, lines = br.wait_event("STEPDONE", 3.0)
            assert done_ln == "STEPDONE", f"STEP DUMP incomplete: {done_ln}"
            info = [l for l in lines if l.startswith("STEPINFO ")][0]
            rows = [
                [int(x) for x in l[9:].split(",")]
                for l in lines
                if l.startswith("STEPDATA ")
            ]
            is_spd = "kind=SPD" in info
            rate = 1000.0 if is_spd else 20000.0
            pre = 50 if is_spd else 32
            scale = 0.1 if is_spd else 1e-3
            ref = [r[1] * scale for r in rows]
            meas = [r[2] * scale for r in rows]
            m = analyze_step_response(ref, meas, rate, pre)
            print(
                f"    [{info}] rows={len(rows)} -> tr={m.tr_ms:.2f}ms, BW={m.bw_hz:.1f}Hz, "
                f"OS={m.overshoot_pct:.1f}%, ts={m.ts_ms:.2f}ms, ss_err={m.ss_err:+.4f}"
            )
            time.sleep(0.3)

        print("\n=== 10. Live CANable 2.0 (COM13) Motion + 0x03 Target + Dual MIT FB ===")
        print(" ", br.cmd("CAN MODE ENABLE", 0.08))
        cser = serial.Serial(args.can_port, 115200, timeout=0.05)
        try:
            cser.write(b"C\r"); time.sleep(0.03)
            cser.write(b"S8\r"); time.sleep(0.03)
            cser.write(b"O\r"); time.sleep(0.05)
            cser.reset_input_buffer()

            r_mode = slcan_tx_rx(cser, 0x001, CMD_MODE_SPEED)
            r_en = slcan_tx_rx(cser, 0x001, CMD_ENABLE)
            r_t = slcan_tx_rx(cser, 0x101, pack_can_target_cmd(3, 90.0))
            time.sleep(0.8)
            r_stat = slcan_tx_rx(cser, 0x101, bytes([0x02, 0, 0, 0, 0, 0, 0, 0]))
            r_dis = slcan_tx_rx(cser, 0x001, CMD_DISABLE)
            print(f"  CAN M1 SPEED 90RPM -> target_ack={[ (hex(i), d.hex()) for i,d in r_t ]}, stat={[ (hex(i), d.hex()) for i,d in r_stat ]}")
            assert any(i == 0x201 and d[0] == 0x03 and d[1] == 0x00 for i, d in r_t), f"CAN 0x03 target failed: {r_t}"

            # Dual MIT zero-stiffness feedback check (simulating bilateral loop)
            z = pack_mit_cmd(MIT_PRESETS["2208"], 0.0, 0.0, 0.0, 0.0, 0.0)
            fb1 = slcan_tx_rx(cser, 0x001, z)
            fb2 = slcan_tx_rx(cser, 0x002, z)
            d1 = unpack_mit_fb(MIT_PRESETS["2208"], fb1[0][1]) if fb1 else None
            d2 = unpack_mit_fb(MIT_PRESETS["2208"], fb2[0][1]) if fb2 else None
            print(f"  CAN Dual MIT FB: M1={d1} | M2={d2}")
            assert d1 and d1["motor_id"] == 1 and d2 and d2["motor_id"] == 2
        finally:
            cser.write(b"C\r")
            cser.close()

        br.cmd("CAN MODE DISABLE", 0.05)
        br.cmd("STOP ALL", 0.05)
        print("\n=== Final Board Health (rxerr / txdrop / faults) ===")
        for ln in br.cmd("STATUS", 0.1):
            print(" ", ln)
        print("\n[ALL PHASE 3 LIVE BENCH CHECKS PASSED!]")
        return 0
    finally:
        br.close()


if __name__ == "__main__":
    raise SystemExit(main())
