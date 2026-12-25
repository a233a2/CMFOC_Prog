"""High-speed hybrid UART worker (1.5 Mbps ASCII CLI + CRC16 binary telemetry)."""

from __future__ import annotations

import queue
import threading
import time
from typing import List, Optional, Tuple

import serial
import serial.tools.list_ports
from PySide6.QtCore import QObject, Signal

from .constants import (
    AUDIO_STAT_PAYLOAD_LEN,
    AudioStatusFrame,
    BoardTelemetry,
    PROTO_VER_BYTE,
    SYNC_0,
    SYNC_1,
    TELEM_PAYLOAD_LEN,
    TYPE_AUDIO_STAT,
    TYPE_TELEM_DUAL,
    crc16_ccitt,
    pack_bin_frame,
    unpack_audio_stat,
    unpack_telem_payload,
)


def list_uart_ports() -> List[Tuple[str, str, bool]]:
    """Return [(device, label, is_preferred_ch343), ...]."""
    out: List[Tuple[str, str, bool]] = []
    for p in serial.tools.list_ports.comports():
        vid = p.vid or 0
        pid = p.pid or 0
        desc = p.description or ""
        is_ch343 = (vid == 0x1A86 and pid in (0x55D3, 0x7523)) or ("CH343" in desc.upper())
        tag = " (CH343)" if is_ch343 else ""
        if vid == 0x16D0 and pid == 0x117E:
            tag = " (CANable)"
        elif vid == 0xC251 and pid == 0xF001:
            tag = " (DAPLink)"
        out.append((p.device, f"{p.device}{tag}", is_ch343))
    out.sort(key=lambda item: (0 if item[2] else 1, item[0]))
    return out


class HybridParser:
    """Zero-allocation-churn stateful parser for interleaved ASCII & 0xAA 0xBB CRC16 binary frames."""

    def __init__(self) -> None:
        self._buf = bytearray()
        self.crc_errors = 0
        self.seq_gaps = 0
        self._last_seq: Optional[int] = None
        self.audio_stats: List[AudioStatusFrame] = []

    def reset(self) -> None:
        self._buf.clear()
        self.crc_errors = 0
        self.seq_gaps = 0
        self._last_seq = None
        self.audio_stats.clear()

    def pop_audio_stats(self) -> List[AudioStatusFrame]:
        out = list(self.audio_stats)
        self.audio_stats.clear()
        return out

    def feed(self, data: bytes, now: float) -> Tuple[List[str], List[BoardTelemetry]]:
        self._buf.extend(data)
        lines: List[str] = []
        frames: List[BoardTelemetry] = []

        while self._buf:
            if self._buf[0] == SYNC_0:
                if len(self._buf) < 2:
                    break
                if self._buf[1] != SYNC_1:
                    del self._buf[0]
                    continue
                if len(self._buf) < 5:
                    break
                ver = self._buf[2]
                ptype = self._buf[3]
                plen = self._buf[4]
                if plen > 240:
                    del self._buf[:2]
                    self.crc_errors += 1
                    continue
                total = 5 + plen + 2
                if len(self._buf) < total:
                    break
                raw = bytes(self._buf[:total])
                del self._buf[:total]
                rx_crc = raw[-2] | (raw[-1] << 8)
                calc_crc = crc16_ccitt(raw[2:-2])
                if rx_crc == calc_crc and ver == PROTO_VER_BYTE:
                    if ptype == TYPE_TELEM_DUAL and plen == TELEM_PAYLOAD_LEN:
                        t = unpack_telem_payload(raw[5:-2], now)
                        if self._last_seq is not None:
                            diff = (t.seq - self._last_seq) & 0xFFFFFFFF
                            if diff > 1:
                                self.seq_gaps += diff - 1
                        self._last_seq = t.seq
                        frames.append(t)
                    elif ptype == TYPE_AUDIO_STAT and plen == AUDIO_STAT_PAYLOAD_LEN:
                        self.audio_stats.append(unpack_audio_stat(raw[5:-2], now))
                    else:
                        self.crc_errors += 1
                else:
                    self.crc_errors += 1
            else:
                nl = self._buf.find(b"\n")
                sy = self._buf.find(bytes([SYNC_0]))
                if nl != -1 and (sy == -1 or nl < sy):
                    line = bytes(self._buf[:nl]).decode("ascii", errors="ignore").strip()
                    del self._buf[: nl + 1]
                    if line:
                        lines.append(line)
                elif sy != -1 and sy > 0:
                    partial = bytes(self._buf[:sy]).decode("ascii", errors="ignore").strip()
                    del self._buf[:sy]
                    if partial:
                        lines.append(partial)
                else:
                    if len(self._buf) > 512:
                        self._buf.clear()
                    break

        return lines, frames


class UartLink(QObject):
    """Dedicated background serial I/O thread emitting batched telemetry & ASCII lines to Qt UI."""

    connected_changed = Signal(bool, str)
    line_received = Signal(str)
    telem_batch = Signal(list)
    audio_stat_received = Signal(object)
    stats_updated = Signal(float, int, int, int)  # fps, crc_err, seq_gaps, rx_kbps

    def __init__(self, parent: Optional[QObject] = None) -> None:
        super().__init__(parent)
        self._ser: Optional[serial.Serial] = None
        self._thread: Optional[threading.Thread] = None
        self._stop_evt = threading.Event()
        self._tx_q: queue.Queue[bytes] = queue.Queue(maxsize=1024)
        self._parser = HybridParser()
        self._port = ""
        self._baud = 1500000

    @property
    def is_connected(self) -> bool:
        return self._ser is not None and self._ser.is_open and not self._stop_evt.is_set()

    def connect_port(self, port: str, baud: int = 1500000) -> None:
        self.disconnect_port()
        try:
            ser = serial.Serial(
                port=port,
                baudrate=baud,
                timeout=0.01,
                write_timeout=0.2,
            )
            try:
                ser.set_buffer_size(rx_size=65536, tx_size=16384)
            except Exception:
                pass
            ser.reset_input_buffer()
        except Exception as exc:
            self.connected_changed.emit(False, f"打开串口失败: {exc}")
            return

        self._ser = ser
        self._port = port
        self._baud = baud
        self._parser.reset()
        while not self._tx_q.empty():
            try:
                self._tx_q.get_nowait()
            except queue.Empty:
                break
        self._stop_evt.clear()
        self._thread = threading.Thread(target=self._io_loop, name="cmfoc-uart", daemon=True)
        self._thread.start()
        self.connected_changed.emit(True, f"{port} @ {baud:,} bps")

    def disconnect_port(self) -> None:
        if self._ser is not None:
            try:
                self._ser.write(b"TELEM OFF\r\n")
                time.sleep(0.02)
            except Exception:
                pass
        self._stop_evt.set()
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=0.6)
        self._thread = None
        if self._ser is not None:
            try:
                self._ser.close()
            except Exception:
                pass
            self._ser = None
            self.connected_changed.emit(False, "已断开")

    def send_command(self, cmd: str) -> None:
        if not self.is_connected:
            return
        payload = (cmd.strip() + "\r\n").encode("ascii", errors="ignore")
        try:
            self._tx_q.put_nowait(payload)
        except queue.Full:
            pass

    def send_raw_bytes(self, data: bytes) -> bool:
        if not self.is_connected or not data:
            return False
        try:
            self._tx_q.put_nowait(data)
            return True
        except queue.Full:
            return False

    def send_binary_frame(self, ptype: int, payload: bytes) -> bool:
        return self.send_raw_bytes(pack_bin_frame(ptype, payload))

    def _io_loop(self) -> None:
        ser = self._ser
        assert ser is not None
        t0 = time.perf_counter()
        stat_t = t0
        stat_frames = 0
        stat_bytes = 0
        pending_frames: List[BoardTelemetry] = []
        last_emit = t0

        while not self._stop_evt.is_set():
            # Drain TX queue
            while not self._tx_q.empty():
                try:
                    data = self._tx_q.get_nowait()
                    ser.write(data)
                except queue.Empty:
                    break
                except Exception as exc:
                    self._stop_evt.set()
                    self.connected_changed.emit(False, f"串口写入异常: {exc}")
                    return

            # Read available bytes in bulk
            try:
                avail = ser.in_waiting
                chunk = ser.read(avail if avail > 0 else 1)
            except Exception as exc:
                self._stop_evt.set()
                self.connected_changed.emit(False, f"串口读取异常: {exc}")
                return

            now = time.perf_counter()
            if chunk:
                stat_bytes += len(chunk)
                lines, frames = self._parser.feed(chunk, now)
                for ln in lines:
                    self.line_received.emit(ln)
                for ast in self._parser.pop_audio_stats():
                    self.audio_stat_received.emit(ast)
                if frames:
                    pending_frames.extend(frames)
                    stat_frames += len(frames)

            # Batch-emit telemetry at ~60 Hz so Qt UI stays silky smooth even at 1000 Hz link rate
            if pending_frames and ((now - last_emit) >= 0.016 or len(pending_frames) >= 40):
                self.telem_batch.emit(pending_frames)
                pending_frames = []
                last_emit = now

            if (now - stat_t) >= 0.5:
                dt = now - stat_t
                fps = stat_frames / dt
                kbps = int((stat_bytes * 8.0 / 1000.0) / dt)
                self.stats_updated.emit(fps, self._parser.crc_errors, self._parser.seq_gaps, kbps)
                stat_t = now
                stat_frames = 0
                stat_bytes = 0
