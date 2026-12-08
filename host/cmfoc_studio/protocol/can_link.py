"""Direct USB-to-CAN (CANable SLCAN) adapter interface & CMFOC CAN v1.0 codec."""

from __future__ import annotations

import math
import struct
import threading
import time
from dataclasses import dataclass
from typing import List, Optional, Tuple

import serial
import serial.tools.list_ports
from PySide6.QtCore import QObject, Signal

CMD_ENABLE = bytes([0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC])
CMD_DISABLE = bytes([0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFD])
CMD_ZERO_POS = bytes([0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFE])
CMD_CLEAR_FAULT = bytes([0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFB])
CMD_MODE_TORQUE = bytes([0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xF9])
CMD_MODE_SPEED = bytes([0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFA])
CMD_MODE_POS = bytes([0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xF8])
CMD_MODE_MIT = bytes([0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xF7])


@dataclass(frozen=True)
class MitRange:
    p_max: float = 12.5
    v_max: float = 45.0
    kp_max: float = 1.0
    kd_max: float = 0.02
    t_max: float = 0.10


MIT_PRESETS = {
    "2208": MitRange(12.5, 45.0, 1.0, 0.02, 0.10),
    "STD": MitRange(12.5, 45.0, 500.0, 5.0, 18.0),
}


def float_to_uint(x: float, x_min: float, x_max: float, bits: int) -> int:
    x = max(x_min, min(x_max, float(x)))
    span = x_max - x_min
    max_int = (1 << bits) - 1
    if span <= 0.0:
        return 0
    val = int((x - x_min) * max_int / span + 0.5)
    return max(0, min(max_int, val))


def uint_to_float(x_int: int, x_min: float, x_max: float, bits: int) -> float:
    return (float(x_int) * (x_max - x_min)) / float((1 << bits) - 1) + x_min


def pack_mit_cmd(r: MitRange, p: float, v: float, kp: float, kd: float, t_ff: float) -> bytes:
    p_u = float_to_uint(p, -r.p_max, r.p_max, 16)
    v_u = float_to_uint(v, -r.v_max, r.v_max, 12)
    kp_u = float_to_uint(kp, 0.0, r.kp_max, 12)
    kd_u = float_to_uint(kd, 0.0, r.kd_max, 12)
    t_u = float_to_uint(t_ff, -r.t_max, r.t_max, 12)
    return bytes([
        (p_u >> 8) & 0xFF,
        p_u & 0xFF,
        (v_u >> 4) & 0xFF,
        ((v_u & 0x0F) << 4) | ((kp_u >> 8) & 0x0F),
        kp_u & 0xFF,
        (kd_u >> 4) & 0xFF,
        ((kd_u & 0x0F) << 4) | ((t_u >> 8) & 0x0F),
        t_u & 0xFF,
    ])


def pack_can_target_cmd(mode_id: int, value: float) -> bytes:
    """Pack CMFOC CAN v1.0 structured target command (0x100+node): [0x03, mode, f32_le, 0, 0]."""
    return struct.pack("<BBfBB", 0x03, mode_id & 0xFF, float(value), 0, 0)


def pack_can_upload_cmd(period_ms: int, pos_multi: bool = True) -> bytes:
    """Pack CMFOC CAN v1.0 periodic upload config (0x100+node): [0x04, per_lo, per_hi, multi, ...]."""
    return struct.pack("<BHBBBBB", 0x04, max(0, min(5000, int(period_ms))), 1 if pos_multi else 0, 0, 0, 0, 0)


def unpack_mit_fb(r: MitRange, data: bytes) -> Optional[dict]:
    if len(data) < 6:
        return None
    motor_id = data[0] & 0x0F
    fault = (data[0] >> 4) & 0x0F
    p_u = (data[1] << 8) | data[2]
    v_u = (data[3] << 4) | (data[4] >> 4)
    t_u = ((data[4] & 0x0F) << 8) | data[5]
    t_mos = struct.unpack("b", bytes([data[6]]))[0] if len(data) >= 7 else 0
    meta = data[7] if len(data) >= 8 else 0
    return {
        "motor_id": motor_id,
        "fault": fault,
        "pos_rad": uint_to_float(p_u, -r.p_max, r.p_max, 16),
        "vel_rads": uint_to_float(v_u, -r.v_max, r.v_max, 12),
        "tau_nm": uint_to_float(t_u, -r.t_max, r.t_max, 12),
        "t_mos_c": t_mos,
        "mode": (meta >> 5) & 0x07,
        "state": (meta >> 2) & 0x07,
    }


def list_slcan_ports() -> List[Tuple[str, str, bool]]:
    out: List[Tuple[str, str, bool]] = []
    for p in serial.tools.list_ports.comports():
        is_canable = (p.vid == 0x16D0 and p.pid == 0x117E) or ("CAN" in (p.description or "").upper())
        tag = " [CANable 推荐]" if is_canable else ""
        out.append((p.device, f"{p.device} — {p.description}{tag}", is_canable))
    out.sort(key=lambda item: (0 if item[2] else 1, item[0]))
    return out


class SlcanLink(QObject):
    """Background SLCAN (Lawicel / CANable 2.0) bus worker with 200 Hz passive bilateral teleop."""

    connected_changed = Signal(bool, str)
    frame_received = Signal(int, bytes)

    BAUD_CMD = {125: "S4", 250: "S5", 500: "S6", 1000: "S8"}

    def __init__(self, parent: Optional[QObject] = None) -> None:
        super().__init__(parent)
        self._ser: Optional[serial.Serial] = None
        self._thread: Optional[threading.Thread] = None
        self._tele_thread: Optional[threading.Thread] = None
        self._stop = threading.Event()
        self._tele_stop = threading.Event()
        self._lock = threading.Lock()
        self._fb_lock = threading.Lock()
        self._fb_latest: dict[int, dict] = {}
        self._tele_cfg: dict = {
            "m1_id": 1,
            "m2_id": 2,
            "master_id": 0,
            "range": MIT_PRESETS["2208"],
            "kp": 0.04,
            "kd": 0.0007,
            "rate_hz": 250.0,
            "vc_fc_hz": 20.0,
        }

    @property
    def is_connected(self) -> bool:
        return self._ser is not None and self._ser.is_open and not self._stop.is_set()

    @property
    def bilateral_active(self) -> bool:
        return self._tele_thread is not None and self._tele_thread.is_alive() and not self._tele_stop.is_set()

    def connect_slcan(self, port: str, baud_kbps: int = 1000) -> None:
        self.disconnect_slcan()
        bcmd = self.BAUD_CMD.get(baud_kbps, "S8")
        try:
            ser = serial.Serial(port, 115200, timeout=0.003)
            time.sleep(0.05)
            ser.write(b"C\r")
            time.sleep(0.03)
            ser.reset_input_buffer()
            ser.write(f"{bcmd}\r".encode("ascii"))
            time.sleep(0.03)
            ser.write(b"O\r")
            time.sleep(0.04)
            ser.reset_input_buffer()
        except Exception as exc:
            self.connected_changed.emit(False, f"SLCAN 连接失败: {exc}")
            return

        self._ser = ser
        self._stop.clear()
        with self._fb_lock:
            self._fb_latest.clear()
        self._thread = threading.Thread(target=self._rx_loop, name="cmfoc-slcan", daemon=True)
        self._thread.start()
        self.connected_changed.emit(True, f"SLCAN {port} @ {baud_kbps} kbps")

    def disconnect_slcan(self) -> None:
        self.stop_bilateral()
        self._stop.set()
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=0.5)
        self._thread = None
        if self._ser is not None:
            try:
                self._ser.write(b"C\r")
                time.sleep(0.02)
                self._ser.close()
            except Exception:
                pass
            self._ser = None
            self.connected_changed.emit(False, "SLCAN 已断开")

    def send_std(self, std_id: int, data: bytes) -> bool:
        if not self.is_connected or self._ser is None:
            return False
        dlc = min(len(data), 8)
        frame = f"t{std_id & 0x7FF:03X}{dlc:X}{data[:dlc].hex().upper()}\r".encode("ascii")
        with self._lock:
            try:
                self._ser.write(frame)
                return True
            except Exception:
                return False

    def send_std_pair(self, id1: int, data1: bytes, id2: int, data2: bytes) -> bool:
        """Write two standard CAN frames in one atomic USB-CDC transfer for lowest latency."""
        if not self.is_connected or self._ser is None:
            return False
        d1 = min(len(data1), 8)
        d2 = min(len(data2), 8)
        payload = (
            f"t{id1 & 0x7FF:03X}{d1:X}{data1[:d1].hex().upper()}\r"
            f"t{id2 & 0x7FF:03X}{d2:X}{data2[:d2].hex().upper()}\r"
        ).encode("ascii")
        with self._lock:
            try:
                self._ser.write(payload)
                return True
            except Exception:
                return False

    def start_bilateral(
        self,
        m1_id: int,
        m2_id: int,
        master_id: int,
        mit_range: MitRange,
        kp: float,
        kd: float,
        rate_hz: float = 250.0,
        vc_fc_hz: float = 20.0,
    ) -> bool:
        if not self.is_connected:
            return False
        self.stop_bilateral()
        with self._fb_lock:
            self._fb_latest.clear()
            self._tele_cfg = {
                "m1_id": m1_id,
                "m2_id": m2_id,
                "master_id": master_id,
                "range": mit_range,
                "kp": float(kp),
                "kd": float(kd),
                "rate_hz": max(50.0, min(333.0, float(rate_hz))),
                "vc_fc_hz": max(5.0, min(40.0, float(vc_fc_hz))),
            }
        self._tele_stop.clear()
        self._tele_thread = threading.Thread(target=self._bilateral_loop, name="cmfoc-teleop", daemon=True)
        self._tele_thread.start()
        return True

    def update_bilateral(self, kp: float, kd: float) -> None:
        with self._fb_lock:
            self._tele_cfg["kp"] = float(kp)
            self._tele_cfg["kd"] = float(kd)

    def stop_bilateral(self) -> None:
        self._tele_stop.set()
        if self._tele_thread is not None and self._tele_thread.is_alive():
            self._tele_thread.join(timeout=0.3)
        self._tele_thread = None
        if self.is_connected:
            with self._fb_lock:
                r = self._tele_cfg["range"]
                m1_id = self._tele_cfg["m1_id"]
                m2_id = self._tele_cfg["m2_id"]
            z = pack_mit_cmd(r, 0.0, 0.0, 0.0, 0.0, 0.0)
            self.send_std_pair(m1_id, z, m2_id, z)

    def _bilateral_loop(self) -> None:
        """250 Hz Colgate Virtual-Coupling-Shaft passive bilateral teleop.

        Both motors couple to a shared virtual shaft theta_c tracking 0.5*(p1 + p2)
        through a passive 1st-order virtual damper (fc ~ 20 Hz), with v_des = 0 so
        each MCU damps locally at 2 kHz using low-lag omega_fast. Because theta_c
        depends only on the midpoint, anti-phase (p1 - p2) vibration cancels to zero
        in the delayed CAN feedback path, eliminating delay-induced oscillation.
        Each motor receives kp_cmd = 2*Kp so the net inter-motor spring stiffness is
        exactly Kp [N*m/rad]: tau_1 = -tau_2 = Kp * (p2 - p1).
        """
        theta_c: Optional[float] = None
        t_coupled: Optional[float] = None
        next_t = time.perf_counter()

        while not self._tele_stop.is_set() and self.is_connected:
            with self._fb_lock:
                cfg = dict(self._tele_cfg)
                fb1 = self._fb_latest.get(1)
                fb2 = self._fb_latest.get(2)
            r: MitRange = cfg["range"]
            m1_id: int = cfg["m1_id"]
            m2_id: int = cfg["m2_id"]
            kp: float = cfg["kp"]
            kd: float = cfg["kd"]
            dt = 1.0 / cfg["rate_hz"]
            fc = cfg["vc_fc_hz"]

            if fb1 is None or fb2 is None:
                z = pack_mit_cmd(r, 0.0, 0.0, 0.0, 0.0, 0.0)
                self.send_std_pair(m1_id, z, m2_id, z)
            else:
                now = time.perf_counter()
                p_mid = 0.5 * (fb1["pos_rad"] + fb2["pos_rad"])
                if theta_c is None or t_coupled is None:
                    theta_c = p_mid
                    t_coupled = now
                else:
                    alpha_c = 1.0 - math.exp(-2.0 * math.pi * fc * dt)
                    theta_c += alpha_c * (p_mid - theta_c)
                ramp = min(1.0, (now - t_coupled) / 0.25)
                kp_cmd = min(2.0 * kp * ramp, r.kp_max)
                cmd = pack_mit_cmd(r, theta_c, 0.0, kp_cmd, kd, 0.0)
                self.send_std_pair(m1_id, cmd, m2_id, cmd)

            next_t += dt
            rem = next_t - time.perf_counter()
            if rem > 0.0:
                time.sleep(rem)
            elif rem < -0.05:
                next_t = time.perf_counter()

    def _rx_loop(self) -> None:
        ser = self._ser
        assert ser is not None
        buf = bytearray()
        ui_emit_by_motor: dict[int, float] = {}
        while not self._stop.is_set():
            try:
                n = ser.in_waiting
                chunk = ser.read(n if n > 0 else 1)
            except Exception as exc:
                self._stop.set()
                self.connected_changed.emit(False, f"SLCAN 异常: {exc}")
                return
            if not chunk:
                continue
            buf.extend(chunk)
            while b"\r" in buf:
                idx = buf.index(b"\r")
                line = bytes(buf[:idx]).decode("ascii", errors="ignore").strip()
                del buf[: idx + 1]
                if line.startswith("t") and len(line) >= 5:
                    try:
                        cid = int(line[1:4], 16)
                        dlc = int(line[4], 16)
                        pl = bytes.fromhex(line[5 : 5 + dlc * 2])
                        if self.bilateral_active:
                            with self._fb_lock:
                                mid = self._tele_cfg["master_id"]
                                r = self._tele_cfg["range"]
                            if cid == mid and len(pl) >= 6:
                                fb = unpack_mit_fb(r, pl)
                                if fb:
                                    motor_id = fb["motor_id"]
                                    with self._fb_lock:
                                        self._fb_latest[motor_id] = fb
                                    now = time.perf_counter()
                                    if (now - ui_emit_by_motor.get(motor_id, 0.0)) < 0.05:
                                        continue  # Throttle per-motor Qt emit to 20 Hz during 200 Hz teleop
                                    ui_emit_by_motor[motor_id] = now
                        self.frame_received.emit(cid, pl)
                    except ValueError:
                        pass
