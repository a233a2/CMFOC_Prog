"""Dashboard Tab — Dual-axis live control cards + 60 FPS oscilloscope."""

from __future__ import annotations

import time
from typing import Callable, List, Optional

from PySide6.QtCore import Qt, QTimer
from PySide6.QtWidgets import (
    QComboBox,
    QDoubleSpinBox,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QSlider,
    QSplitter,
    QVBoxLayout,
    QWidget,
)

from ...protocol.constants import BoardTelemetry, FAULT_NAMES, MODE_NAMES, SENSOR_NAMES, STATE_NAMES
from ..theme import M1_CYAN, M2_AMBER
from ..widgets.dial_gauge import RotorDialGauge
from ..widgets.osc_scope import OscilloscopeWidget


class AxisControlCard(QFrame):
    """Compact, high-information control card for M1 or M2."""

    def __init__(
        self,
        axis_num: int,
        send_cmd: Callable[[str], None],
        parent: Optional[QWidget] = None,
    ) -> None:
        super().__init__(parent)
        self._ax = axis_num
        self._send = send_cmd
        self._accent = M1_CYAN if axis_num == 1 else M2_AMBER
        self.setProperty("class", "CardM1" if axis_num == 1 else "CardM2")
        self._syncing = False
        self._last_stype: int = -1
        self._max_rpm: int = 0  # 0 = unlimited
        self._hp_mode: bool = False
        self._build_ui()
        self._apply_speed_ui_range()

    def _build_ui(self) -> None:
        root = QVBoxLayout(self)
        root.setContentsMargins(12, 10, 12, 10)
        root.setSpacing(8)

        # Header row: Axis title + state / fault / cal badges
        hdr = QHBoxLayout()
        title = QLabel(f"MOTOR {self._ax} (M{self._ax})")
        title.setStyleSheet(f"font-size: 14px; font-weight: 800; color: {self._accent};")
        hdr.addWidget(title)
        hdr.addStretch(1)

        self._lbl_state = QLabel("OFFLINE")
        self._lbl_state.setProperty("class", "Pill")
        hdr.addWidget(self._lbl_state)

        self._lbl_cal = QLabel("未校准")
        self._lbl_cal.setProperty("class", "PillWarn")
        hdr.addWidget(self._lbl_cal)

        self._btn_to_smo = QPushButton("⚡ 切无感")
        self._btn_to_smo.setToolTip("当前未检测到编码器：一键切换为无感 SMO 模式并清错")
        self._btn_to_smo.setProperty("class", "PresetBtn")
        self._btn_to_smo.setVisible(False)
        self._btn_to_smo.clicked.connect(self._switch_to_sensorless)
        hdr.addWidget(self._btn_to_smo)
        root.addLayout(hdr)

        # Body: Dial Gauge + Live Metrics Grid
        mid = QHBoxLayout()
        mid.setSpacing(10)
        self._dial = RotorDialGauge(self._accent)
        mid.addWidget(self._dial)

        grid = QGridLayout()
        grid.setHorizontalSpacing(10)
        grid.setVerticalSpacing(4)
        self._m_iq = self._metric(grid, 0, 0, "Iq (A)")
        self._m_pos = self._metric(grid, 0, 1, "多圈位置 (°)")
        self._m_vq = self._metric(grid, 1, 0, "Vq / 电功率")
        self._m_isr = self._metric(grid, 1, 1, "ISR / Duty")
        self._m_fault = self._metric(grid, 2, 0, "故障状态", span=2)
        mid.addLayout(grid, 1)
        root.addLayout(mid)

        # Control mode + Target
        ctl = QHBoxLayout()
        ctl.setSpacing(6)
        self._cmb_mode = QComboBox()
        for m in ("SPEED", "POS", "TORQUE", "OPEN", "MIT", "OFF"):
            self._cmb_mode.addItem(m)
        self._cmb_mode.currentTextChanged.connect(self._on_mode_changed)
        ctl.addWidget(self._cmb_mode)

        self._spn_target = QDoubleSpinBox()
        self._spn_target.setDecimals(1)
        self._spn_target.setRange(-50000.0, 50000.0)
        self._spn_target.setSingleStep(50.0)
        self._spn_target.setSuffix(" RPM")
        ctl.addWidget(self._spn_target, 1)

        self._btn_apply = QPushButton("下发")
        self._btn_apply.setObjectName("PrimaryBtn")
        self._btn_apply.clicked.connect(self._send_target)
        ctl.addWidget(self._btn_apply)
        root.addLayout(ctl)

        # Slider + Quick preset chips
        self._slider = QSlider(Qt.Orientation.Horizontal)
        self._slider.setRange(-300, 300)
        self._slider.setValue(0)
        self._slider.sliderReleased.connect(self._on_slider_released)
        self._slider.valueChanged.connect(self._on_slider_moved)
        root.addWidget(self._slider)

        presets = QHBoxLayout()
        presets.setSpacing(4)
        self._quick_vals = [-120.0, -60.0, 0.0, 60.0, 120.0]
        self._quick_btns: List[QPushButton] = []
        for val in self._quick_vals:
            b = QPushButton(f"{val:+.0f}" if val != 0 else "0")
            b.setProperty("class", "PresetBtn")
            b.clicked.connect(lambda _c, idx=len(self._quick_btns): self._on_quick(idx))
            self._quick_btns.append(b)
            presets.addWidget(b)
        root.addLayout(presets)

        # Action buttons: START / STOP / ZERO / CLEAR
        acts = QHBoxLayout()
        acts.setSpacing(6)
        btn_start = QPushButton("启动 START")
        btn_start.setObjectName("SuccessBtn")
        btn_start.clicked.connect(self._on_start)
        acts.addWidget(btn_start, 2)

        btn_stop = QPushButton("停止")
        btn_stop.setObjectName("WarnBtn")
        btn_stop.clicked.connect(lambda: self._send(f"STOP {self._ax}"))
        acts.addWidget(btn_stop, 1)

        btn_zero = QPushButton("归零")
        btn_zero.clicked.connect(lambda: self._send(f"ZERO {self._ax}"))
        acts.addWidget(btn_zero, 1)

        btn_clr = QPushButton("清错")
        btn_clr.clicked.connect(lambda: self._send(f"CLEAR {self._ax}"))
        acts.addWidget(btn_clr, 1)
        root.addLayout(acts)

    def _metric(self, grid: QGridLayout, row: int, col: int, label: str, span: int = 1) -> QLabel:
        box = QVBoxLayout()
        box.setSpacing(0)
        k = QLabel(label)
        k.setProperty("class", "Muted")
        v = QLabel("--")
        v.setProperty("class", "MonoValue")
        box.addWidget(k)
        box.addWidget(v)
        grid.addLayout(box, row, col, 1, span)
        return v

    def set_hp_mode(self, enabled: bool) -> None:
        enabled = bool(enabled)
        if enabled == self._hp_mode:
            return
        self._hp_mode = enabled
        if self._cmb_mode.currentText() == "TORQUE":
            self._apply_torque_ui_range()

    def _apply_torque_ui_range(self) -> None:
        self._syncing = True
        if self._hp_mode:
            self._spn_target.setRange(-7.0, 7.0)
            self._spn_target.setDecimals(2)
            self._spn_target.setSingleStep(0.25)
            self._spn_target.setSuffix(" A")
            self._slider.setRange(-650, 650)  # * 0.01 A -> +/-6.50 A
            self._quick_vals = [-5.0, -2.0, 0.0, 2.0, 5.0]
        else:
            self._spn_target.setRange(-2.0, 2.0)
            self._spn_target.setDecimals(3)
            self._spn_target.setSingleStep(0.05)
            self._spn_target.setSuffix(" A")
            self._slider.setRange(-50, 50)  # * 0.01 A
            self._quick_vals = [-0.25, -0.10, 0.0, 0.10, 0.25]
        for b, v in zip(self._quick_btns, self._quick_vals):
            b.setText("0" if v == 0 else (f"{v:+.1f}" if abs(v) >= 1.0 else f"{v:+.2f}"))
        self._syncing = False

    def set_max_rpm(self, max_rpm: int) -> None:
        max_rpm = max(0, int(max_rpm))
        if max_rpm == self._max_rpm:
            return
        self._max_rpm = max_rpm
        if self._cmb_mode.currentText() == "SPEED":
            self._apply_speed_ui_range()

    def _apply_speed_ui_range(self) -> None:
        self._syncing = True
        if self._max_rpm > 0:
            spn_lim = float(self._max_rpm)
            sld_lim = min(self._max_rpm, 10000)
            q_hi = max(60, int(round(sld_lim * 0.8 / 10.0) * 10))
            q_lo = max(30, int(round(sld_lim * 0.4 / 10.0) * 10))
            self._quick_vals = [float(-q_hi), float(-q_lo), 0.0, float(q_lo), float(q_hi)]
        else:
            spn_lim = 50000.0
            if self._last_stype in (3, 4):
                sld_lim = 6000
                self._quick_vals = [-3000.0, -1200.0, 0.0, 1200.0, 3000.0]
            else:
                sld_lim = 2000
                self._quick_vals = [-600.0, -120.0, 0.0, 120.0, 600.0]
        self._spn_target.setRange(-spn_lim, spn_lim)
        self._spn_target.setDecimals(1)
        self._spn_target.setSingleStep(50.0 if spn_lim >= 2000.0 else 10.0)
        self._spn_target.setSuffix(" RPM")
        self._slider.setRange(-sld_lim, sld_lim)
        for b, v in zip(self._quick_btns, self._quick_vals):
            b.setText("0" if v == 0 else f"{v:+.0f}")
        self._syncing = False

    def _on_mode_changed(self, mode: str) -> None:
        if mode == "SPEED":
            self._apply_speed_ui_range()
            self._syncing = True
            self._spn_target.setValue(0.0)
            self._slider.setValue(0)
            self._syncing = False
            self._send(f"MODE {self._ax} {mode}")
            return
        self._syncing = True
        if mode == "POS":
            self._spn_target.setRange(-36000.0, 36000.0)
            self._spn_target.setDecimals(1)
            self._spn_target.setSingleStep(30.0)
            self._spn_target.setSuffix(" °")
            self._slider.setRange(-360, 360)
            self._quick_vals = [-360.0, -180.0, 0.0, 180.0, 360.0]
        elif mode == "TORQUE":
            self._syncing = False
            self._apply_torque_ui_range()
            self._syncing = True
            self._spn_target.setValue(0.0)
            self._slider.setValue(0)
            self._syncing = False
            self._send(f"MODE {self._ax} {mode}")
            return
        elif mode == "OPEN":
            self._spn_target.setRange(-200.0, 200.0)
            self._spn_target.setDecimals(1)
            self._spn_target.setSingleStep(10.0)
            self._spn_target.setSuffix(" RPM")
            self._slider.setRange(-120, 120)
            self._quick_vals = [-60.0, -30.0, 0.0, 30.0, 60.0]
        else:
            self._spn_target.setRange(-12.5, 12.5)
            self._spn_target.setDecimals(2)
            self._spn_target.setSingleStep(0.5)
            self._spn_target.setSuffix(" rad")
            self._slider.setRange(-628, 628)
            self._quick_vals = [-3.14, -1.57, 0.0, 1.57, 3.14]

        for b, v in zip(self._quick_btns, self._quick_vals):
            b.setText("0" if v == 0 else (f"{v:+.2f}" if abs(v) < 10 else f"{v:+.0f}"))
        self._spn_target.setValue(0.0)
        self._slider.setValue(0)
        self._syncing = False
        self._send(f"MODE {self._ax} {mode}")

    def _on_slider_moved(self, val: int) -> None:
        if self._syncing:
            return
        mode = self._cmb_mode.currentText()
        real = val * 0.01 if mode in ("TORQUE", "MIT") else float(val)
        self._spn_target.blockSignals(True)
        self._spn_target.setValue(real)
        self._spn_target.blockSignals(False)

    def _on_slider_released(self) -> None:
        self._send_target()

    def _on_quick(self, idx: int) -> None:
        val = self._quick_vals[idx]
        self._spn_target.setValue(val)
        self._send_target()

    def _send_target(self) -> None:
        mode = self._cmb_mode.currentText()
        val = self._spn_target.value()
        if mode == "SPEED":
            self._send(f"RPM {self._ax} {val:.2f}")
        elif mode == "POS":
            self._send(f"POS {self._ax} {val:.2f}")
        elif mode == "TORQUE":
            self._send(f"IQ {self._ax} {val:.3f}")
        elif mode == "OPEN":
            self._send(f"OPEN {self._ax} 1.50 {val:.2f}")
        elif mode == "MIT":
            self._send(f"MIT {self._ax} {val:.3f} 0.0 0.04 0.0006 0.0")

    def _switch_to_sensorless(self) -> None:
        self._send(f"STOP {self._ax}")
        self._send(f"CLEAR {self._ax}")
        self._send(f"SENSOR {self._ax} SENSORLESS")
        self._send("PARAMS ALL")

    def _on_start(self) -> None:
        mode = self._cmb_mode.currentText()
        if self._last_stype in (3, 4) and mode in ("POS", "MIT", "OFF"):
            self._cmb_mode.setCurrentText("SPEED")
            mode = "SPEED"
        self._send(f"MODE {self._ax} {mode}")
        self._send_target()
        self._send(f"START {self._ax}")

    def update_telemetry(self, pkt: BoardTelemetry) -> None:
        a = pkt.axes[self._ax - 1]
        self._dial.feed_sample(a.mech_deg, a.rpm, a.bridge_on, a.fault != 0)

    def refresh_text_10hz(self, pkt: BoardTelemetry) -> None:
        a = pkt.axes[self._ax - 1]
        st_name = STATE_NAMES.get(a.state, "?")
        flt_name = FAULT_NAMES.get(a.fault, f"F{a.fault}")
        mode_name = MODE_NAMES.get(a.mode, "?")

        self._lbl_state.setText(f"{st_name} · {mode_name}")
        cls = "PillFault" if a.fault != 0 else ("PillOk" if a.bridge_on else "Pill")
        if self._lbl_state.property("class") != cls:
            self._lbl_state.setProperty("class", cls)
            self._lbl_state.style().unpolish(self._lbl_state)
            self._lbl_state.style().polish(self._lbl_state)

        stype = a.sensor_type
        if stype != self._last_stype:
            self._last_stype = stype
            if self._cmb_mode.currentText() == "SPEED":
                self._apply_speed_ui_range()
        sname = SENSOR_NAMES.get(stype, "?")
        if stype == 3:
            cal_txt = "无感 SMO"
            cal_cls = "PillOk"
            self._btn_to_smo.setVisible(False)
        elif stype == 4:
            cal_txt = "无感 磁链 (VESC)"
            cal_cls = "PillOk"
            self._btn_to_smo.setVisible(False)
        elif stype == 5:
            cal_txt = "自定义无感算法"
            cal_cls = "PillOk"
            self._btn_to_smo.setVisible(False)
        else:
            if not a.enc_ok:
                st_tag = "无编码器"
                cal_cls = "PillWarn"
                self._btn_to_smo.setVisible(not a.bridge_on)
            elif a.enc_cal:
                st_tag = "已校准"
                cal_cls = "PillOk"
                self._btn_to_smo.setVisible(False)
            else:
                st_tag = "待校准"
                cal_cls = "PillWarn"
                self._btn_to_smo.setVisible(False)
            cal_txt = f"{sname} · {st_tag}"
        self._lbl_cal.setText(cal_txt)
        if self._lbl_cal.property("class") != cal_cls:
            self._lbl_cal.setProperty("class", cal_cls)
            self._lbl_cal.style().unpolish(self._lbl_cal)
            self._lbl_cal.style().polish(self._lbl_cal)

        self._m_iq.setText(f"{a.iq_a:+.3f} / {a.iq_ref_a:+.2f}")
        self._m_pos.setText(f"{a.pos_deg:+.1f}°")
        self._m_vq.setText(f"{a.vq_v:+.2f}V · {a.elec_power_w:+.1f}W")
        self._m_isr.setText(f"{a.isr_us:.1f}µs · {a.duty_pm/10.0:.0f}%")
        self._m_fault.setText("正常 (NONE)" if a.fault == 0 else f"⚠ {flt_name}")
        self._m_fault.setStyleSheet(
            "color: #34D399;" if a.fault == 0 else "color: #FCA5A5; font-weight: 800;"
        )


class DashboardTab(QWidget):
    """Main operational workspace: dual-axis cards on left, spacious oscilloscope on right."""

    def __init__(self, send_cmd: Callable[[str], None], parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self._send = send_cmd
        self._latest_pkt: Optional[BoardTelemetry] = None
        self._build_ui()

        # 60 FPS GPU-accelerated smooth kinematic animation timer for both rotor dials
        self._last_anim_t = time.perf_counter()
        self._anim_timer = QTimer(self)
        self._anim_timer.setTimerType(Qt.TimerType.PreciseTimer)
        self._anim_timer.setInterval(16)
        self._anim_timer.timeout.connect(self._on_anim_tick)
        self._anim_timer.start()

        # 10 Hz text readout timer (cuts Qt label repaint CPU by >80%)
        self._text_timer = QTimer(self)
        self._text_timer.setInterval(100)
        self._text_timer.timeout.connect(self._on_text_tick)
        self._text_timer.start()

    def _build_ui(self) -> None:
        lay = QHBoxLayout(self)
        lay.setContentsMargins(10, 10, 10, 10)
        lay.setSpacing(10)

        splitter = QSplitter(Qt.Orientation.Horizontal)

        # Left column: M1 + M2 cards + dual sync bar
        left = QWidget()
        left.setMinimumWidth(370)
        left.setMaximumWidth(450)
        l_lay = QVBoxLayout(left)
        l_lay.setContentsMargins(0, 0, 0, 0)
        l_lay.setSpacing(10)

        self.card_m1 = AxisControlCard(1, self._send)
        self.card_m2 = AxisControlCard(2, self._send)
        l_lay.addWidget(self.card_m1)
        l_lay.addWidget(self.card_m2)

        sync_bar = QHBoxLayout()
        sync_bar.setSpacing(8)
        b_start_all = QPushButton("双路同时启动 (START ALL)")
        b_start_all.setObjectName("SuccessBtn")
        b_start_all.clicked.connect(lambda: self._send("START ALL"))
        sync_bar.addWidget(b_start_all, 2)

        b_zero_all = QPushButton("双路归零")
        b_zero_all.clicked.connect(lambda: self._send("ZERO ALL"))
        sync_bar.addWidget(b_zero_all, 1)

        b_clr_all = QPushButton("双路清错")
        b_clr_all.clicked.connect(lambda: self._send("CLEAR ALL"))
        sync_bar.addWidget(b_clr_all, 1)
        l_lay.addLayout(sync_bar)
        l_lay.addStretch(1)

        # Right pane: Oscilloscope
        self.scope = OscilloscopeWidget()

        splitter.addWidget(left)
        splitter.addWidget(self.scope)
        splitter.setStretchFactor(0, 0)
        splitter.setStretchFactor(1, 1)
        lay.addWidget(splitter)

    def _on_anim_tick(self) -> None:
        now = time.perf_counter()
        dt = now - self._last_anim_t
        self._last_anim_t = now
        self.card_m1._dial.tick_animation(dt)
        self.card_m2._dial.tick_animation(dt)

    def _on_text_tick(self) -> None:
        if self._latest_pkt is None:
            return
        self.card_m1.refresh_text_10hz(self._latest_pkt)
        self.card_m2.refresh_text_10hz(self._latest_pkt)

    def set_hp_mode(self, enabled: bool) -> None:
        self.card_m1.set_hp_mode(enabled)
        self.card_m2.set_hp_mode(enabled)

    def handle_ascii_line(self, line: str) -> None:
        if not line.startswith("PARAMS "):
            return
        parts = line.split()
        if len(parts) < 3:
            return
        card = self.card_m1 if parts[1] == "M1" else (self.card_m2 if parts[1] == "M2" else None)
        if card is None:
            return
        for tok in parts[2:]:
            if tok.startswith("maxrpm="):
                try:
                    card.set_max_rpm(int(tok.split("=", 1)[1]))
                except ValueError:
                    pass
                break

    def on_telemetry_batch(self, batch: List[BoardTelemetry]) -> None:
        if not batch:
            return
        self.scope.append_batch(batch)
        latest = batch[-1]
        self._latest_pkt = latest
        self.card_m1.update_telemetry(latest)
        self.card_m2.update_telemetry(latest)
