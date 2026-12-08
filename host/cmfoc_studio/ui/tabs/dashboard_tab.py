"""Dashboard Tab — Dual-axis live control cards + 60 FPS oscilloscope."""

from __future__ import annotations

from typing import Callable, List, Optional

from PySide6.QtCore import Qt, QTimer
from PySide6.QtWidgets import (
    QCheckBox,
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
        self._build_ui()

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
        self._m_vq = self._metric(grid, 1, 0, "Vq (V)")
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
        self._spn_target.setDecimals(2)
        self._spn_target.setRange(-1000.0, 1000.0)
        self._spn_target.setSingleStep(10.0)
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

    def _on_mode_changed(self, mode: str) -> None:
        self._syncing = True
        if mode == "SPEED":
            self._spn_target.setRange(-1000.0, 1000.0)
            self._spn_target.setDecimals(1)
            self._spn_target.setSingleStep(10.0)
            self._spn_target.setSuffix(" RPM")
            self._slider.setRange(-300, 300)
            self._quick_vals = [-120.0, -60.0, 0.0, 60.0, 120.0]
        elif mode == "POS":
            self._spn_target.setRange(-36000.0, 36000.0)
            self._spn_target.setDecimals(1)
            self._spn_target.setSingleStep(30.0)
            self._spn_target.setSuffix(" °")
            self._slider.setRange(-360, 360)
            self._quick_vals = [-360.0, -180.0, 0.0, 180.0, 360.0]
        elif mode == "TORQUE":
            self._spn_target.setRange(-1.5, 1.5)
            self._spn_target.setDecimals(3)
            self._spn_target.setSingleStep(0.05)
            self._spn_target.setSuffix(" A")
            self._slider.setRange(-50, 50)  # * 0.01 A
            self._quick_vals = [-0.25, -0.10, 0.0, 0.10, 0.25]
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

    def _on_start(self) -> None:
        mode = self._cmb_mode.currentText()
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
        sname = SENSOR_NAMES.get(stype, "?")
        if stype == 3:
            cal_txt = "无感 SMO"
            cal_cls = "PillOk"
        else:
            st_tag = "已校准" if a.enc_cal else ("无编码器" if not a.enc_ok else "待校准")
            cal_txt = f"{sname} · {st_tag}"
            cal_cls = "PillOk" if a.enc_cal else ("PillFault" if not a.enc_ok else "PillWarn")
        self._lbl_cal.setText(cal_txt)
        if self._lbl_cal.property("class") != cal_cls:
            self._lbl_cal.setProperty("class", cal_cls)
            self._lbl_cal.style().unpolish(self._lbl_cal)
            self._lbl_cal.style().polish(self._lbl_cal)

        self._m_iq.setText(f"{a.iq_a:+.3f} / {a.iq_ref_a:+.2f}")
        self._m_pos.setText(f"{a.pos_deg:+.1f}°")
        self._m_vq.setText(f"{a.vq_v:+.2f} V")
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

        # 25 FPS smooth kinematic animation timer for both vector rotor dials
        self._anim_timer = QTimer(self)
        self._anim_timer.setInterval(40)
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

        opt_bar = QHBoxLayout()
        self._chk_sim_dial = QCheckBox("角度盘采用丝滑模拟动画（运行时不跟随高频抖动）")
        self._chk_sim_dial.setChecked(True)
        self._chk_sim_dial.toggled.connect(self._on_sim_dial_toggled)
        opt_bar.addWidget(self._chk_sim_dial)
        opt_bar.addStretch(1)
        l_lay.addLayout(opt_bar)
        l_lay.addStretch(1)

        # Right pane: Oscilloscope
        self.scope = OscilloscopeWidget()

        splitter.addWidget(left)
        splitter.addWidget(self.scope)
        splitter.setStretchFactor(0, 0)
        splitter.setStretchFactor(1, 1)
        lay.addWidget(splitter)

    def _on_sim_dial_toggled(self, checked: bool) -> None:
        self.card_m1._dial.set_sim_mode(checked)
        self.card_m2._dial.set_sim_mode(checked)

    def _on_anim_tick(self) -> None:
        self.card_m1._dial.tick_animation(0.04)
        self.card_m2._dial.tick_animation(0.04)

    def _on_text_tick(self) -> None:
        if self._latest_pkt is None:
            return
        self.card_m1.refresh_text_10hz(self._latest_pkt)
        self.card_m2.refresh_text_10hz(self._latest_pkt)

    def on_telemetry_batch(self, batch: List[BoardTelemetry]) -> None:
        if not batch:
            return
        self.scope.append_batch(batch)
        latest = batch[-1]
        self._latest_pkt = latest
        self.card_m1.update_telemetry(latest)
        self.card_m2.update_telemetry(latest)
