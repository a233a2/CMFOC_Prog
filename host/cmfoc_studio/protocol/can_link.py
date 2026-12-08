"""Direct USB-to-CAN (CANable SLCAN) adapter interface & CMFOC CAN v1.0 codec."""

from __future__ import annotations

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
    """Background SLCAN (Lawicel / CANable 2.0) bus worker."""

    connected_changed = Signal(bool, str)
    frame_received = Signal(int, bytes)

    BAUD_CMD = {125: "S4", 250: "S5", 500: "S6", 1000: "S8"}

    def __init__(self, parent: Optional[QObject] = None) -> None:
        super().__init__(parent)
        self._ser: Optional[serial.Serial] = None
        self._thread: Optional[threading.Thread] = None
        self._stop = threading.Event()
        self._lock = threading.Lock()

    @property
    def is_connected(self) -> bool:
        return self._ser is not None and self._ser.is_open and not self._stop.is_set()

    def connect_slcan(self, port: str, baud_kbps: int = 1000) -> None:
        self.disconnect_slcan()
        bcmd = self.BAUD_CMD.get(baud_kbps, "S8")
        try:
            ser = serial.Serial(port, 115200, timeout=0.02)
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
        self._thread = threading.Thread(target=self._rx_loop, name="cmfoc-slcan", daemon=True)
        self._thread.start()
        self.connected_changed.emit(True, f"SLCAN {port} @ {baud_kbps} kbps")

    def disconnect_slcan(self) -> None:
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

    def _rx_loop(self) -> None:
        ser = self._ser
        assert ser is not None
        buf = bytearray()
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
                        self.frame_received.emit(cid, pl)
                    except ValueError:
                        pass
