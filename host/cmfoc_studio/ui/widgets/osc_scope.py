"""High-performance 60 FPS PyQtGraph multi-channel oscilloscope with ring buffers & streaming CSV."""

from __future__ import annotations

import csv
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import numpy as np
import pyqtgraph as pg
from PySide6.QtCore import Qt, QTimer
from PySide6.QtWidgets import (
    QCheckBox,
    QComboBox,
    QFileDialog,
    QFrame,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QVBoxLayout,
    QWidget,
)

from ...protocol.constants import BoardTelemetry
from ..theme import M1_BLUE, M1_CYAN, M1_CYAN_DIM, M2_AMBER, M2_AMBER_DIM, M2_ORANGE

pg.setConfigOptions(antialias=False, useOpenGL=False)

# Constant-memory ring buffer: 65,536 samples = 65.5 s @ 1000 Hz (zero memory growth over 24h+ runs!)
MAX_SAMPLES = 65536

PRESET_MIN_SPAN: Dict[str, float] = {
    "RPM":  20.0,
    "CUR":  0.20,
    "POS":  10.0,
    "VOLT": 1.0,
}

CHANNEL_DEFS: List[Tuple[str, str, str, Qt.PenStyle]] = [
    # key, label, color, line style
    ("m1_rpm",     "M1 转速 (RPM)",    M1_CYAN,      Qt.PenStyle.SolidLine),
    ("m1_rpm_ref", "M1 目标转速",       M1_CYAN_DIM,  Qt.PenStyle.DashLine),
    ("m2_rpm",     "M2 转速 (RPM)",    M2_AMBER,     Qt.PenStyle.SolidLine),
    ("m2_rpm_ref", "M2 目标转速",       M2_AMBER_DIM, Qt.PenStyle.DashLine),
    ("m1_iq",      "M1 Iq (A)",        M1_CYAN,      Qt.PenStyle.SolidLine),
    ("m1_iq_ref",  "M1 Iq 目标",        M1_CYAN_DIM,  Qt.PenStyle.DashLine),
    ("m1_id",      "M1 Id (A)",        M1_BLUE,      Qt.PenStyle.DotLine),
    ("m2_iq",      "M2 Iq (A)",        M2_AMBER,     Qt.PenStyle.SolidLine),
    ("m2_iq_ref",  "M2 Iq 目标",        M2_AMBER_DIM, Qt.PenStyle.DashLine),
    ("m2_id",      "M2 Id (A)",        M2_ORANGE,    Qt.PenStyle.DotLine),
    ("m1_pos",     "M1 位置 (deg)",     M1_CYAN,      Qt.PenStyle.SolidLine),
    ("m1_pos_ref", "M1 目标位置",       M1_CYAN_DIM,  Qt.PenStyle.DashLine),
    ("m2_pos",     "M2 位置 (deg)",     M2_AMBER,     Qt.PenStyle.SolidLine),
    ("m2_pos_ref", "M2 目标位置",       M2_AMBER_DIM, Qt.PenStyle.DashLine),
    ("m1_vq",      "M1 Vq (V)",        M1_CYAN,      Qt.PenStyle.SolidLine),
    ("m1_vd",      "M1 Vd (V)",        M1_BLUE,      Qt.PenStyle.DashLine),
    ("m2_vq",      "M2 Vq (V)",        M2_AMBER,     Qt.PenStyle.SolidLine),
    ("m2_vd",      "M2 Vd (V)",        M2_ORANGE,    Qt.PenStyle.DashLine),
]

PRESETS: Dict[str, Tuple[str, str, List[str]]] = {
    "RPM":  ("转速环", "RPM", ["m1_rpm", "m1_rpm_ref", "m2_rpm", "m2_rpm_ref"]),
    "CUR":  ("电流环", "A",   ["m1_iq", "m1_iq_ref", "m1_id", "m2_iq", "m2_iq_ref", "m2_id"]),
    "POS":  ("位置环", "deg", ["m1_pos", "m1_pos_ref", "m2_pos", "m2_pos_ref"]),
    "VOLT": ("dq电压", "V",   ["m1_vq", "m1_vd", "m2_vq", "m2_vd"]),
}


class OscilloscopeWidget(QFrame):
    """Dual-axis real-time oscilloscope with fixed-memory NumPy buffers and streaming CSV export."""

    def __init__(self, parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self.setProperty("class", "Card")

        self._t_buf = np.zeros(MAX_SAMPLES, dtype=np.float64)
        self._ch_bufs: Dict[str, np.ndarray] = {
            k: np.zeros(MAX_SAMPLES, dtype=np.float32) for k, _, _, _ in CHANNEL_DEFS
        }
        self._head = 0
        self._count = 0
        self._t0: Optional[float] = None
        self._paused = False
        self._auto_y = True
        self._window_s = 10.0
        self._active_preset = "RPM"

        # Streaming CSV writer (zero RAM growth during multi-hour capture)
        self._csv_fp = None
        self._csv_writer = None
        self._csv_rows = 0

        self._curves: Dict[str, pg.PlotDataItem] = {}
        self._ch_checks: Dict[str, QCheckBox] = {}
        self._preset_btns: Dict[str, QPushButton] = {}

        self._build_ui()
        self._apply_preset("RPM")

        # Fixed 30 FPS render timer decouples plotting from incoming 500–1000 Hz telemetry rate
        self._render_timer = QTimer(self)
        self._render_timer.setInterval(33)
        self._render_timer.timeout.connect(self._refresh_plot)
        self._render_timer.start()

    def _build_ui(self) -> None:
        lay = QVBoxLayout(self)
        lay.setContentsMargins(12, 10, 12, 10)
        lay.setSpacing(8)

        # Toolbar row 1: presets + timebase + controls
        bar = QHBoxLayout()
        bar.setSpacing(6)

        title = QLabel("实时示波器")
        title.setProperty("class", "SectionTitle")
        bar.addWidget(title)
        bar.addSpacing(8)

        for key, (label, _unit, _chs) in PRESETS.items():
            btn = QPushButton(label)
            btn.setCheckable(True)
            btn.setProperty("class", "PresetBtn")
            btn.clicked.connect(lambda _checked, k=key: self._apply_preset(k))
            self._preset_btns[key] = btn
            bar.addWidget(btn)

        bar.addStretch(1)

        bar.addWidget(QLabel("时基:"))
        self._cmb_win = QComboBox()
        for sec in (2, 5, 10, 30, 60):
            self._cmb_win.addItem(f"{sec} s", float(sec))
        self._cmb_win.setCurrentIndex(2)  # 10 s
        self._cmb_win.currentIndexChanged.connect(self._on_window_changed)
        bar.addWidget(self._cmb_win)

        self._btn_pause = QPushButton("暂停")
        self._btn_pause.setCheckable(True)
        self._btn_pause.clicked.connect(self._on_pause_toggled)
        bar.addWidget(self._btn_pause)

        self._btn_auto = QPushButton("自动缩放: 开")
        self._btn_auto.setCheckable(True)
        self._btn_auto.setChecked(True)
        self._btn_auto.clicked.connect(self._on_auto_scale_toggled)
        bar.addWidget(self._btn_auto)

        self._btn_clear = QPushButton("清屏")
        self._btn_clear.clicked.connect(self.clear_buffers)
        bar.addWidget(self._btn_clear)

        self._btn_rec = QPushButton("● 录波 CSV")
        self._btn_rec.setCheckable(True)
        self._btn_rec.clicked.connect(self._on_toggle_csv)
        bar.addWidget(self._btn_rec)

        lay.addLayout(bar)

        # Channel checkboxes row
        self._ch_bar = QHBoxLayout()
        self._ch_bar.setSpacing(12)
        for key, label, color, _style in CHANNEL_DEFS:
            cb = QCheckBox(label)
            cb.setStyleSheet(f"QCheckBox {{ color: {color}; font-weight: 600; font-size: 12px; }}")
            cb.toggled.connect(self._update_curve_visibility)
            self._ch_checks[key] = cb
            self._ch_bar.addWidget(cb)
        self._ch_bar.addStretch(1)

        self._lbl_cursor = QLabel("光标: --")
        self._lbl_cursor.setProperty("class", "Muted")
        self._ch_bar.addWidget(self._lbl_cursor)
        lay.addLayout(self._ch_bar)

        # Plot widget
        self._plot = pg.PlotWidget()
        self._plot.setBackground("#070B12")
        self._plot.showGrid(x=True, y=True, alpha=0.18)
        self._plot.setMenuEnabled(False)
        self._plot.setClipToView(True)
        self._plot.setDownsampling(auto=True, mode="peak")
        self._plot.getAxis("bottom").setPen(pg.mkPen("#334155"))
        self._plot.getAxis("left").setPen(pg.mkPen("#334155"))
        self._plot.getAxis("bottom").setTextPen(pg.mkPen("#94A3B8"))
        self._plot.getAxis("left").setTextPen(pg.mkPen("#94A3B8"))
        self._plot.getAxis("bottom").enableAutoSIPrefix(False)
        self._plot.setLabel("bottom", "Time (s)", color="#94A3B8")
        self._plot.plotItem.vb.sigRangeChangedManually.connect(self._on_manual_range)

        # Crosshair lines
        self._vline = pg.InfiniteLine(angle=90, movable=False, pen=pg.mkPen("#475569", style=Qt.PenStyle.DashLine))
        self._hline = pg.InfiniteLine(angle=0, movable=False, pen=pg.mkPen("#475569", style=Qt.PenStyle.DashLine))
        self._plot.addItem(self._vline, ignoreBounds=True)
        self._plot.addItem(self._hline, ignoreBounds=True)
        self._plot.scene().sigMouseMoved.connect(self._on_mouse_moved)

        for key, _label, color, style in CHANNEL_DEFS:
            width = 2.0 if style == Qt.PenStyle.SolidLine else 1.5
            pen = pg.mkPen(color=color, width=width, style=style)
            item = self._plot.plot([], [], pen=pen)
            item.setVisible(False)
            self._curves[key] = item

        lay.addWidget(self._plot, 1)

    def _apply_preset(self, preset_key: str) -> None:
        self._active_preset = preset_key
        _title, unit, visible_keys = PRESETS[preset_key]
        self._preset_keys = set(visible_keys)
        for k, btn in self._preset_btns.items():
            btn.setChecked(k == preset_key)
        for k, cb in self._ch_checks.items():
            in_preset = k in self._preset_keys
            cb.setVisible(in_preset)
            cb.blockSignals(True)
            cb.setChecked(in_preset)
            cb.blockSignals(False)
        self._plot.setLabel("left", _title, units=unit, color="#CBD5E1")
        self._update_curve_visibility()
        self._set_auto_y(True)

    def _update_curve_visibility(self) -> None:
        for k, cb in self._ch_checks.items():
            self._curves[k].setVisible((k in self._preset_keys) and cb.isChecked())

    def _on_window_changed(self) -> None:
        self._window_s = float(self._cmb_win.currentData())

    def _on_pause_toggled(self, checked: bool) -> None:
        self._paused = checked
        self._btn_pause.setText("继续" if checked else "暂停")

    def _set_auto_y(self, enabled: bool) -> None:
        self._auto_y = enabled
        self._btn_auto.blockSignals(True)
        self._btn_auto.setChecked(enabled)
        self._btn_auto.setText("自动缩放: 开" if enabled else "自动缩放: 关")
        self._btn_auto.blockSignals(False)

    def _on_auto_scale_toggled(self, checked: bool) -> None:
        self._set_auto_y(checked)

    def _on_manual_range(self, _mask=None) -> None:
        if self._auto_y:
            self._set_auto_y(False)

    def _on_mouse_moved(self, pos) -> None:
        vb = self._plot.plotItem.vb
        if self._plot.sceneBoundingRect().contains(pos):
            pt = vb.mapSceneToView(pos)
            self._vline.setPos(pt.x())
            self._hline.setPos(pt.y())
            self._lbl_cursor.setText(f"t={pt.x():.2f}s  y={pt.y():.3f}")

    def _on_toggle_csv(self, checked: bool) -> None:
        if checked:
            default_dir = Path.cwd() / "logs"
            default_dir.mkdir(parents=True, exist_ok=True)
            path, _ = QFileDialog.getSaveFileName(
                self, "保存实时录波 CSV", str(default_dir / "cmfoc_capture.csv"), "CSV Files (*.csv)"
            )
            if not path:
                self._btn_rec.setChecked(False)
                return
            try:
                self._csv_fp = open(path, "w", newline="", encoding="utf-8")
                self._csv_writer = csv.writer(self._csv_fp)
                self._csv_writer.writerow([
                    "t_s", "seq", "uptime_ms", "vbus_V", "t1_C", "t2_C",
                    "m1_rpm", "m1_rpm_ref", "m1_iq_A", "m1_iq_ref_A", "m1_id_A", "m1_pos_deg", "m1_pos_ref_deg", "m1_vq_V", "m1_vd_V",
                    "m2_rpm", "m2_rpm_ref", "m2_iq_A", "m2_iq_ref_A", "m2_id_A", "m2_pos_deg", "m2_pos_ref_deg", "m2_vq_V", "m2_vd_V",
                ])
                self._csv_rows = 0
                self._btn_rec.setText("■ 停止录波")
                self._btn_rec.setStyleSheet("background-color: #7F1D1D; border-color: #EF4444; color: #FFF;")
            except Exception:
                self.stop_csv()
        else:
            self.stop_csv()

    def stop_csv(self) -> None:
        if self._csv_fp is not None:
            try:
                self._csv_fp.flush()
                self._csv_fp.close()
            except Exception:
                pass
            self._csv_fp = None
            self._csv_writer = None
        self._btn_rec.setChecked(False)
        self._btn_rec.setText("● 录波 CSV")
        self._btn_rec.setStyleSheet("")

    def clear_buffers(self) -> None:
        self._head = 0
        self._count = 0
        self._t0 = None
        for item in self._curves.values():
            item.setData([], [])

    def append_batch(self, batch: List[BoardTelemetry]) -> None:
        if not batch:
            return
        for pkt in batch:
            t_sec = pkt.uptime_ms * 1e-3
            if self._t0 is None:
                self._t0 = t_sec
            rel_t = t_sec - self._t0
            if rel_t < 0.0:
                # Board rebooted -> restart time axis cleanly
                self.clear_buffers()
                self._t0 = t_sec
                rel_t = 0.0

            m1, m2 = pkt.axes
            idx = self._head
            self._t_buf[idx] = rel_t
            self._ch_bufs["m1_rpm"][idx] = m1.rpm
            self._ch_bufs["m1_rpm_ref"][idx] = m1.rpm_ref
            self._ch_bufs["m2_rpm"][idx] = m2.rpm
            self._ch_bufs["m2_rpm_ref"][idx] = m2.rpm_ref
            self._ch_bufs["m1_iq"][idx] = m1.iq_a
            self._ch_bufs["m1_iq_ref"][idx] = m1.iq_ref_a
            self._ch_bufs["m1_id"][idx] = m1.id_a
            self._ch_bufs["m2_iq"][idx] = m2.iq_a
            self._ch_bufs["m2_iq_ref"][idx] = m2.iq_ref_a
            self._ch_bufs["m2_id"][idx] = m2.id_a
            self._ch_bufs["m1_pos"][idx] = m1.pos_deg
            self._ch_bufs["m1_pos_ref"][idx] = m1.pos_ref_deg
            self._ch_bufs["m2_pos"][idx] = m2.pos_deg
            self._ch_bufs["m2_pos_ref"][idx] = m2.pos_ref_deg
            self._ch_bufs["m1_vq"][idx] = m1.vq_v
            self._ch_bufs["m1_vd"][idx] = m1.vd_v
            self._ch_bufs["m2_vq"][idx] = m2.vq_v
            self._ch_bufs["m2_vd"][idx] = m2.vd_v

            self._head = (idx + 1) % MAX_SAMPLES
            if self._count < MAX_SAMPLES:
                self._count += 1

            if self._csv_writer is not None:
                self._csv_writer.writerow([
                    f"{rel_t:.4f}", pkt.seq, pkt.uptime_ms, f"{pkt.vbus_v:.3f}", f"{pkt.t1_c:.1f}", f"{pkt.t2_c:.1f}",
                    f"{m1.rpm:.2f}", f"{m1.rpm_ref:.2f}", f"{m1.iq_a:.4f}", f"{m1.iq_ref_a:.4f}", f"{m1.id_a:.4f}",
                    f"{m1.pos_deg:.2f}", f"{m1.pos_ref_deg:.2f}", f"{m1.vq_v:.3f}", f"{m1.vd_v:.3f}",
                    f"{m2.rpm:.2f}", f"{m2.rpm_ref:.2f}", f"{m2.iq_a:.4f}", f"{m2.iq_ref_a:.4f}", f"{m2.id_a:.4f}",
                    f"{m2.pos_deg:.2f}", f"{m2.pos_ref_deg:.2f}", f"{m2.vq_v:.3f}", f"{m2.vd_v:.3f}",
                ])
                self._csv_rows += 1
                if (self._csv_rows % 200) == 0 and self._csv_fp is not None:
                    self._csv_fp.flush()

    def _tail_slice(self, arr: np.ndarray, n: int) -> np.ndarray:
        """Return only the latest n chronological samples without copying the full 30k buffer."""
        n = min(n, self._count)
        if n <= 0:
            return arr[:0]
        if self._count < MAX_SAMPLES:
            return arr[self._count - n : self._count]
        start = self._head - n
        if start >= 0:
            return arr[start : self._head]
        return np.concatenate((arr[MAX_SAMPLES + start :], arr[: self._head]))

    def _refresh_plot(self) -> None:
        if self._paused or self._count < 2:
            return
        t_last_idx = (self._head - 1) % MAX_SAMPLES
        t_end = float(self._t_buf[t_last_idx])
        t_start = max(0.0, t_end - self._window_s)
        # Look back up to ~1150 Hz * window_s samples so 1000 Hz telemetry fills 100% of the window
        est_n = min(self._count, max(512, int(self._window_s * 1150.0) + 256))
        t = self._tail_slice(self._t_buf, est_n)
        if len(t) > 0 and t[0] > t_start and est_n < self._count:
            t = self._tail_slice(self._t_buf, self._count)
        lo = int(np.searchsorted(t, t_start))
        if lo > 0:
            # Include 1 anchor sample just left of t_start so the trace reaches the exact left border
            lo -= 1
        t_view = t[lo:]
        n_view = len(t_view)
        if n_view < 2:
            return

        y_min = float("inf")
        y_max = float("-inf")
        for key, item in self._curves.items():
            if not item.isVisible():
                continue
            y = self._tail_slice(self._ch_bufs[key], n_view)
            item.setData(t_view, y)
            if self._auto_y and len(y) > 0:
                c_min = float(np.min(y))
                c_max = float(np.max(y))
                if c_min < y_min:
                    y_min = c_min
                if c_max > y_max:
                    y_max = c_max

        x_lo = t_start if t_end >= self._window_s else 0.0
        x_hi = max(x_lo + self._window_s, t_end)
        self._plot.setXRange(x_lo, x_hi, padding=0.0)

        if self._auto_y and y_min <= y_max:
            min_span = PRESET_MIN_SPAN.get(self._active_preset, 1.0)
            span = y_max - y_min
            if span < min_span:
                mid = 0.5 * (y_min + y_max)
                y_lo = mid - 0.5 * min_span
                y_hi = mid + 0.5 * min_span
            else:
                pad = span * 0.12
                y_lo = y_min - pad
                y_hi = y_max + pad
            self._plot.setYRange(y_lo, y_hi, padding=0.0)
