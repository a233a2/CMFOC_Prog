"""Calibration & Compensation Tab — Phase 3 Full Workbench.

Sub-tabs:
  1. Encoder ALIGN & 256-bin Bidirectional ILC Anti-Cogging (+ Harmonic FFT)
  2. 10-point Bidirectional Friction ID & 6-point Locked-Rotor Deadtime (+ Rs) ID
  3. 20 kHz Current / 1 kHz Speed Onboard Step Response & Bandwidth Analyzer
"""

from __future__ import annotations

import csv
import math
import re
from typing import Callable, Dict, List, Optional

import numpy as np
import pyqtgraph as pg
from PySide6.QtCore import Qt
from PySide6.QtWidgets import (
    QCheckBox,
    QComboBox,
    QDoubleSpinBox,
    QFileDialog,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QSplitter,
    QTabWidget,
    QVBoxLayout,
    QWidget,
)

from ...protocol.constants import StepMetrics, analyze_step_response
from ..theme import M1_BLUE, M1_CYAN, M2_AMBER, OK_GREEN, TEXT_MAIN

_KV_RE = re.compile(r"([A-Za-z0-9_]+)=([^\s]+)")


def _make_plot(title: str, y_label: str, x_label: str) -> pg.PlotWidget:
    pw = pg.PlotWidget()
    pw.setBackground("#090D16")
    pw.showGrid(x=True, y=True, alpha=0.18)
    pw.setTitle(title, color="#CBD5E1", size="10pt")
    pw.setLabel("left", y_label, color="#94A3B8")
    pw.setLabel("bottom", x_label, color="#94A3B8")
    pw.getAxis("bottom").setPen(pg.mkPen("#334155"))
    pw.getAxis("left").setPen(pg.mkPen("#334155"))
    pw.getAxis("bottom").setTextPen(pg.mkPen("#94A3B8"))
    pw.getAxis("left").setTextPen(pg.mkPen("#94A3B8"))
    return pw


class CalibrationTab(QWidget):
    """Full Phase 3 calibration, compensation, and step-bandwidth workbench."""

    def __init__(self, send_cmd: Callable[[str], None], parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self._send = send_cmd

        # Anti-cogging buffers (256 bins in mA per axis)
        self._cog_lut: Dict[int, np.ndarray] = {
            1: np.zeros(256, dtype=np.float64),
            2: np.zeros(256, dtype=np.float64),
        }
        self._cog_has: Dict[int, bool] = {1: False, 2: False}
        self._cog_valid_hw: Dict[int, bool] = {1: False, 2: False}
        self._cog_dump_busy = False
        self._cog_tmp: Dict[int, np.ndarray] = {
            1: np.zeros(256, dtype=np.float64),
            2: np.zeros(256, dtype=np.float64),
        }

        # Friction measured points per axis: list of (speed, pos_iq_ma, neg_iq_ma, pos_rpm, neg_rpm)
        self._fric_pts: Dict[int, Dict[int, tuple[float, float, float, float, float]]] = {1: {}, 2: {}}
        self._fric_fit: Dict[int, tuple[float, float]] = {1: (0.0, 0.0), 2: (0.0, 0.0)}  # (ic_ma, bv_ua)

        # Step capture state
        self._step_meta: Dict[str, object] = {
            "axis": 1,
            "kind": "CUR_D",
            "rate": 20000.0,
            "pre": 32,
            "n": 0,
            "base": 0.0,
            "step": 0.0,
        }
        self._step_rows: List[tuple[int, int, int, int, int]] = []
        self._last_step_t: List[float] = []
        self._last_step_ref: List[float] = []
        self._last_step_meas: List[float] = []
        self._last_step_aux1: List[float] = []
        self._last_step_aux2: List[float] = []
        self._last_step_metrics: Optional[StepMetrics] = None

        self._build_ui()

    def _build_ui(self) -> None:
        root = QVBoxLayout(self)
        root.setContentsMargins(8, 8, 8, 8)
        root.setSpacing(6)

        # Top shared status / event banner
        bar = QHBoxLayout()
        bar.setSpacing(8)
        self._lbl_event = QLabel("最近标定事件: 等待操作...")
        self._lbl_event.setProperty("class", "Pill")
        bar.addWidget(self._lbl_event, 1)

        b_comp = QPushButton("↻ 刷新全部补偿状态")
        b_comp.clicked.connect(lambda: (self._send("STATUS"), self._send("COMP ALL")))
        bar.addWidget(b_comp)

        b_save = QPushButton("💾 保存全部到 Flash")
        b_save.setObjectName("SuccessBtn")
        b_save.clicked.connect(lambda: self._send("SAVE"))
        bar.addWidget(b_save)

        b_load = QPushButton("加载 Flash")
        b_load.clicked.connect(lambda: (self._send("LOAD"), self._send("COMP ALL")))
        bar.addWidget(b_load)

        b_erase = QPushButton("擦除 Flash")
        b_erase.setObjectName("WarnBtn")
        b_erase.clicked.connect(lambda: self._send("ERASE"))
        bar.addWidget(b_erase)
        root.addLayout(bar)

        # Sub-tabs for clean, spacious layout
        self._subtabs = QTabWidget()
        self._subtabs.setDocumentMode(True)
        self._subtabs.addTab(self._build_align_cog_page(), "🧲 编码器 ALIGN & 抗齿槽 ILC")
        self._subtabs.addTab(self._build_fric_dt_page(),   "⚙ 摩擦辨识 & 死区电压补偿")
        self._subtabs.addTab(self._build_step_page(),      "📈 20kHz/1kHz 阶跃带宽分析")
        root.addWidget(self._subtabs, 1)

    # ------------------------------------------------------------------
    # Sub-tab 1: ALIGN & 256-bin Anti-Cogging ILC
    # ------------------------------------------------------------------
    def _build_align_cog_page(self) -> QWidget:
        page = QWidget()
        lay = QVBoxLayout(page)
        lay.setContentsMargins(6, 8, 6, 6)
        lay.setSpacing(8)

        # Compact Encoder ALIGN bar
        c1 = QFrame()
        c1.setProperty("class", "Card")
        v1 = QVBoxLayout(c1)
        v1.setContentsMargins(12, 10, 12, 10)
        v1.setSpacing(6)

        r_top = QHBoxLayout()
        t1 = QLabel("1. 编码器双向极性与电角度零位校准 (ALIGN)")
        t1.setProperty("class", "SectionTitle")
        r_top.addWidget(t1)
        r_top.addStretch(1)
        for lbl, cmd, obj in [
            ("校准 M1", "CAL 1", "PrimaryBtn"),
            ("校准 M2", "CAL 2", "PrimaryBtn"),
            ("双路校准", "CAL ALL", ""),
        ]:
            b = QPushButton(lbl)
            if obj:
                b.setObjectName(obj)
            b.clicked.connect(lambda _=False, c=cmd: self._send(c))
            r_top.addWidget(b)
        v1.addLayout(r_top)

        r_res = QHBoxLayout()
        self._lbl_m1_res = QLabel("M1: 等待状态读取...")
        self._lbl_m1_res.setStyleSheet(f"color: {M1_CYAN}; font-family: 'Cascadia Mono', Consolas; font-size: 12px;")
        self._lbl_m2_res = QLabel("M2: 等待状态读取...")
        self._lbl_m2_res.setStyleSheet(f"color: {M2_AMBER}; font-family: 'Cascadia Mono', Consolas; font-size: 12px;")
        r_res.addWidget(self._lbl_m1_res, 1)
        r_res.addWidget(self._lbl_m2_res, 1)
        v1.addLayout(r_res)
        lay.addWidget(c1)

        # Anti-Cogging Control + Live Plots
        c2 = QFrame()
        c2.setProperty("class", "Card")
        v2 = QVBoxLayout(c2)
        v2.setContentsMargins(12, 10, 12, 10)
        v2.setSpacing(8)

        r_c = QHBoxLayout()
        t2 = QLabel("2. 256-bin 双向 ILC 抗齿槽标定（重复点击可执行迭代精修，存入 Bank 1 Page 1）")
        t2.setProperty("class", "SectionTitle")
        r_c.addWidget(t2)
        r_c.addStretch(1)
        v2.addLayout(r_c)

        ctrl = QHBoxLayout()
        ctrl.setSpacing(6)
        b_c1 = QPushButton("标定/精修 M1")
        b_c1.setObjectName("PrimaryBtn")
        b_c1.clicked.connect(lambda: self._send("COGCAL 1"))
        b_c2 = QPushButton("标定/精修 M2")
        b_c2.setObjectName("PrimaryBtn")
        b_c2.clicked.connect(lambda: self._send("COGCAL 2"))
        b_d1 = QPushButton("读 M1 曲线")
        b_d1.clicked.connect(lambda: self._send("COGDUMP 1"))
        b_d2 = QPushButton("读 M2 曲线")
        b_d2.clicked.connect(lambda: self._send("COGDUMP 2"))
        b_clr = QPushButton("清空 LUT")
        b_clr.setObjectName("WarnBtn")
        b_clr.clicked.connect(self._clear_cog)

        self._spn_cog_g1 = self._dspin(0.0, 1.5, 1.0, 2, "")
        self._spn_cog_g1.setSingleStep(0.1)
        self._spn_cog_g1.setFixedWidth(96)
        self._spn_cog_g2 = self._dspin(0.0, 1.5, 1.0, 2, "")
        self._spn_cog_g2.setSingleStep(0.1)
        self._spn_cog_g2.setFixedWidth(96)
        b_ga = QPushButton("应用增益")
        b_ga.clicked.connect(self._apply_cog_gains)

        for w in (
            b_c1, b_c2, b_d1, b_d2, b_clr,
            QLabel("  M1增益:"), self._spn_cog_g1,
            QLabel("M2增益:"), self._spn_cog_g2, b_ga,
        ):
            ctrl.addWidget(w)
        ctrl.addStretch(1)
        v2.addLayout(ctrl)

        # KPI Summary
        kpi = QHBoxLayout()
        self._lbl_cog_m1 = QLabel("M1 LUT: 未标定")
        self._lbl_cog_m1.setStyleSheet(f"color: {M1_CYAN}; font-family: 'Cascadia Mono', Consolas; font-size: 12px;")
        self._lbl_cog_m2 = QLabel("M2 LUT: 未标定")
        self._lbl_cog_m2.setStyleSheet(f"color: {M2_AMBER}; font-family: 'Cascadia Mono', Consolas; font-size: 12px;")
        kpi.addWidget(self._lbl_cog_m1, 1)
        kpi.addWidget(self._lbl_cog_m2, 1)
        v2.addLayout(kpi)

        # Dual Plots: 360 deg LUT + Harmonic Order Spectrum
        plots = QSplitter(Qt.Orientation.Horizontal)
        self._pw_cog_lut = _make_plot("360° 抗齿槽前馈电流波形 (Iq_ff)", "补偿电流 (mA)", "机械角度 (°)")
        self._pw_cog_lut.addLegend(offset=(10, 10))
        self._cur_cog_m1 = self._pw_cog_lut.plot([], [], pen=pg.mkPen(M1_CYAN, width=2), name="M1 LUT")
        self._cur_cog_m2 = self._pw_cog_lut.plot([], [], pen=pg.mkPen(M2_AMBER, width=2), name="M2 LUT")

        self._pw_cog_fft = _make_plot("齿槽空间谐波阶次谱 (1× ~ 48× /rev)", "谐波幅值 (mA)", "谐波阶次 (cycles/rev)")
        self._pw_cog_fft.addLegend(offset=(10, 10))
        self._cur_fft_m1 = self._pw_cog_fft.plot([], [], pen=pg.mkPen(M1_CYAN, width=2), name="M1 谐波")
        self._cur_fft_m2 = self._pw_cog_fft.plot([], [], pen=pg.mkPen(M2_AMBER, width=2), name="M2 谐波")

        plots.addWidget(self._pw_cog_lut)
        plots.addWidget(self._pw_cog_fft)
        plots.setStretchFactor(0, 3)
        plots.setStretchFactor(1, 2)
        v2.addWidget(plots, 1)

        lay.addWidget(c2, 1)
        return page

    # ------------------------------------------------------------------
    # Sub-tab 2: Friction ID & Deadtime Voltage Compensation
    # ------------------------------------------------------------------
    def _build_fric_dt_page(self) -> QWidget:
        page = QWidget()
        lay = QHBoxLayout(page)
        lay.setContentsMargins(6, 8, 6, 6)
        lay.setSpacing(10)

        splitter = QSplitter(Qt.Orientation.Horizontal)

        # Left: Friction ID & Plot
        f_card = QFrame()
        f_card.setProperty("class", "Card")
        fv = QVBoxLayout(f_card)
        fv.setContentsMargins(12, 10, 12, 10)
        fv.setSpacing(8)

        ft = QLabel("1. 10点双向摩擦模型辨识与前馈 (Ic + Bv·|ω|)")
        ft.setProperty("class", "SectionTitle")
        fv.addWidget(ft)

        f_btns = QHBoxLayout()
        for lbl, cmd, obj in [
            ("辨识 M1 (FRICCAL 1)", "FRICCAL 1", "PrimaryBtn"),
            ("辨识 M2 (FRICCAL 2)", "FRICCAL 2", "PrimaryBtn"),
            ("读 M1 点", "FRICDATA 1", ""),
            ("读 M2 点", "FRICDATA 2", ""),
        ]:
            b = QPushButton(lbl)
            if obj:
                b.setObjectName(obj)
            b.clicked.connect(lambda _=False, c=cmd: self._send(c))
            f_btns.addWidget(b)
        f_btns.addStretch(1)
        fv.addLayout(f_btns)

        fg = QGridLayout()
        fg.setHorizontalSpacing(8)
        fg.setVerticalSpacing(6)
        self._fric_widgets: Dict[int, dict] = {}
        for row, ax in enumerate((1, 2)):
            chk = QCheckBox(f"M{ax} 启用摩擦前馈")
            chk.toggled.connect(lambda st, a=ax: self._send(f"FRIC {a} {'ON' if st else 'OFF'}"))
            ic = self._dspin(0.0, 250.0, 0.0, 2, " mA")
            bv = self._dspin(0.0, 5000.0, 0.0, 1, " µA/rpm")
            vt = self._dspin(1.0, 50.0, 8.0, 1, " rpm")
            b_ap = QPushButton("应用")
            b_ap.clicked.connect(lambda _=False, a=ax: self._apply_fric(a))
            self._fric_widgets[ax] = {"en": chk, "ic": ic, "bv": bv, "vt": vt}
            fg.addWidget(chk, row, 0)
            fg.addWidget(QLabel("Ic:"), row, 1)
            fg.addWidget(ic, row, 2)
            fg.addWidget(QLabel("Bv:"), row, 3)
            fg.addWidget(bv, row, 4)
            fg.addWidget(QLabel("Vt:"), row, 5)
            fg.addWidget(vt, row, 6)
            fg.addWidget(b_ap, row, 7)
        fv.addLayout(fg)

        self._lbl_fric_stat = QLabel("摩擦模型状态: 等待 COMP 查询...")
        self._lbl_fric_stat.setStyleSheet("font-family: 'Cascadia Mono', Consolas; font-size: 12px; color: #CBD5E1;")
        fv.addWidget(self._lbl_fric_stat)

        self._pw_fric = _make_plot("正反稳态摩擦电流辨识曲线", "等效摩擦电流 (mA)", "转速 |ω| (RPM)")
        self._pw_fric.addLegend(offset=(10, 10))
        self._sc_fric_m1 = self._pw_fric.plot([], [], pen=None, symbol="o", symbolBrush=M1_CYAN, symbolSize=8, name="M1 实测")
        self._ln_fric_m1 = self._pw_fric.plot([], [], pen=pg.mkPen(M1_CYAN, width=2), name="M1 OLS拟合")
        self._sc_fric_m2 = self._pw_fric.plot([], [], pen=None, symbol="s", symbolBrush=M2_AMBER, symbolSize=8, name="M2 实测")
        self._ln_fric_m2 = self._pw_fric.plot([], [], pen=pg.mkPen(M2_AMBER, width=2), name="M2 OLS拟合")
        fv.addWidget(self._pw_fric, 1)

        # Right: Deadtime Voltage ID & Compensation
        d_card = QFrame()
        d_card.setProperty("class", "Card")
        dv = QVBoxLayout(d_card)
        dv.setContentsMargins(12, 10, 12, 10)
        dv.setSpacing(10)

        dt = QLabel("2. 锁轴死区电压 (+ 相电阻 Rs) 自动辨识与 20 kHz 补偿")
        dt.setProperty("class", "SectionTitle")
        dv.addWidget(dt)

        ddesc = QLabel(
            "在闭环 d 轴零转矩条件下自动扫过 6 个对称电流点（±0.10 ~ ±0.32 A，仅需 ~1.8 秒，转子不转动），"
            "通过二元最小二乘精确分离等效死区时间 T_eff (ns) 与真实热态相电阻 Rs (Ω)，并在 20 kHz SVPWM 前执行平滑三相电压前馈。"
        )
        ddesc.setWordWrap(True)
        ddesc.setProperty("class", "Muted")
        dv.addWidget(ddesc)

        d_btns = QHBoxLayout()
        b_dt1 = QPushButton("辨识 M1 死区 (DTCAL 1)")
        b_dt1.setObjectName("PrimaryBtn")
        b_dt1.clicked.connect(lambda: self._send("DTCAL 1"))
        b_dt2 = QPushButton("辨识 M2 死区 (DTCAL 2)")
        b_dt2.setObjectName("PrimaryBtn")
        b_dt2.clicked.connect(lambda: self._send("DTCAL 2"))
        d_btns.addWidget(b_dt1)
        d_btns.addWidget(b_dt2)
        d_btns.addStretch(1)
        dv.addLayout(d_btns)

        dg = QGridLayout()
        dg.setHorizontalSpacing(8)
        dg.setVerticalSpacing(8)
        self._dt_widgets: Dict[int, dict] = {}
        for row, ax in enumerate((1, 2)):
            chk = QCheckBox(f"M{ax} 启用死区补偿")
            chk.toggled.connect(lambda st, a=ax: self._send(f"DT {a} {'ON' if st else 'OFF'}"))
            ns = self._dspin(0.0, 1500.0, 0.0, 1, " ns")
            bl = self._dspin(5.0, 300.0, 40.0, 1, " mA")
            b_ap = QPushButton("应用")
            b_ap.clicked.connect(lambda _=False, a=ax: self._apply_dt(a))
            self._dt_widgets[ax] = {"en": chk, "ns": ns, "blend": bl}
            dg.addWidget(chk, row, 0)
            dg.addWidget(QLabel("T_eff:"), row, 1)
            dg.addWidget(ns, row, 2)
            dg.addWidget(QLabel("平滑区:"), row, 3)
            dg.addWidget(bl, row, 4)
            dg.addWidget(b_ap, row, 5)
        dv.addLayout(dg)

        self._lbl_dt_m1 = QLabel("M1 死区: 等待读取...")
        self._lbl_dt_m1.setStyleSheet(
            f"background-color: #090D16; border: 1px solid #263147; border-radius: 8px; padding: 12px; "
            f"font-family: 'Cascadia Mono', Consolas; font-size: 13px; color: {M1_CYAN};"
        )
        self._lbl_dt_m2 = QLabel("M2 死区: 等待读取...")
        self._lbl_dt_m2.setStyleSheet(
            f"background-color: #090D16; border: 1px solid #263147; border-radius: 8px; padding: 12px; "
            f"font-family: 'Cascadia Mono', Consolas; font-size: 13px; color: {M2_AMBER};"
        )
        dv.addWidget(self._lbl_dt_m1)
        dv.addWidget(self._lbl_dt_m2)
        dv.addStretch(1)

        splitter.addWidget(f_card)
        splitter.addWidget(d_card)
        splitter.setStretchFactor(0, 3)
        splitter.setStretchFactor(1, 2)
        lay.addWidget(splitter)
        return page

    # ------------------------------------------------------------------
    # Sub-tab 3: 20 kHz Current / 1 kHz Speed Step Bandwidth Analyzer
    # ------------------------------------------------------------------
    def _build_step_page(self) -> QWidget:
        page = QWidget()
        lay = QVBoxLayout(page)
        lay.setContentsMargins(6, 8, 6, 6)
        lay.setSpacing(8)

        # Control bar
        c = QFrame()
        c.setProperty("class", "Card")
        ch = QHBoxLayout(c)
        ch.setContentsMargins(12, 10, 12, 10)
        ch.setSpacing(8)

        self._cmb_step_ax = QComboBox()
        self._cmb_step_ax.addItem("M1", 1)
        self._cmb_step_ax.addItem("M2", 2)

        self._cmb_step_kind = QComboBox()
        self._cmb_step_kind.addItem("电流环 20kHz d-轴阶跃 (零转矩)", "CUR")
        self._cmb_step_kind.addItem("电流环 20kHz q-轴阶跃", "CURQ")
        self._cmb_step_kind.addItem("速度环 1kHz 阶跃", "SPD")
        self._cmb_step_kind.currentIndexChanged.connect(self._on_step_kind_changed)

        self._lbl_step_p1 = QLabel("阶跃电流:")
        self._spn_step_p1 = self._dspin(0.05, 0.45, 0.25, 2, " A")
        self._lbl_step_p2 = QLabel("目标转速:")
        self._spn_step_p2 = self._dspin(-600.0, 600.0, 200.0, 1, " RPM")
        self._lbl_step_p2.setVisible(False)
        self._spn_step_p2.setVisible(False)

        b_run = QPushButton("🚀 启动片上阶跃采集")
        b_run.setObjectName("PrimaryBtn")
        b_run.clicked.connect(self._run_step)

        b_dump = QPushButton("↻ 读取上次波形")
        b_dump.clicked.connect(lambda: self._send("STEP DUMP"))

        b_csv = QPushButton("💾 导出 CSV")
        b_csv.clicked.connect(self._export_step_csv)

        for w in (
            QLabel("轴:"), self._cmb_step_ax,
            QLabel("模式:"), self._cmb_step_kind,
            self._lbl_step_p1, self._spn_step_p1,
            self._lbl_step_p2, self._spn_step_p2,
            b_run, b_dump, b_csv,
        ):
            ch.addWidget(w)
        ch.addStretch(1)
        lay.addWidget(c)

        # KPI metric pills
        kbar = QHBoxLayout()
        kbar.setSpacing(8)
        self._kpi_labels: Dict[str, QLabel] = {}
        for key, title, color in [
            ("tr",   "上升时间 tr (10-90%)", M1_CYAN),
            ("bw",   "估算闭环带宽 BW≈0.35/tr", OK_GREEN),
            ("os",   "超调量 Overshoot", M2_AMBER),
            ("ts",   "±5% 调节时间 ts", M1_BLUE),
            ("err",  "稳态误差 SS Err", TEXT_MAIN),
        ]:
            box = QFrame()
            box.setProperty("class", "Card")
            bv = QVBoxLayout(box)
            bv.setContentsMargins(10, 6, 10, 6)
            bv.setSpacing(2)
            lt = QLabel(title)
            lt.setProperty("class", "Muted")
            lt.setStyleSheet("font-size: 11px;")
            lv = QLabel("--")
            lv.setStyleSheet(f"color: {color}; font-family: 'Cascadia Mono', Consolas; font-size: 16px; font-weight: 700;")
            bv.addWidget(lt)
            bv.addWidget(lv)
            kbar.addWidget(box, 1)
            self._kpi_labels[key] = lv
        lay.addLayout(kbar)

        # Step response + control effort plots
        sp = QSplitter(Qt.Orientation.Vertical)
        self._pw_step_main = _make_plot("片上高速阶跃响应 (Ref vs Meas)", "幅值", "时间 (ms)")
        self._pw_step_main.addLegend(offset=(10, 10))
        self._cur_step_ref = self._pw_step_main.plot(
            [], [], pen=pg.mkPen("#94A3B8", width=1.6, style=Qt.PenStyle.DashLine), name="参考 Ref"
        )
        self._cur_step_meas = self._pw_step_main.plot([], [], pen=pg.mkPen(M1_CYAN, width=2.2), name="实测 Meas")
        self._line_y10 = pg.InfiniteLine(angle=0, pen=pg.mkPen("#38BDF8", style=Qt.PenStyle.DotLine))
        self._line_y90 = pg.InfiniteLine(angle=0, pen=pg.mkPen("#22C55E", style=Qt.PenStyle.DotLine))
        self._line_t0 = pg.InfiniteLine(angle=90, pos=0.0, pen=pg.mkPen("#64748B", style=Qt.PenStyle.DashLine))
        self._pw_step_main.addItem(self._line_y10)
        self._pw_step_main.addItem(self._line_y90)
        self._pw_step_main.addItem(self._line_t0)

        self._pw_step_aux = _make_plot("控制输出量 (Vd/Vq 或 Iq)", "输出", "时间 (ms)")
        self._step_aux_leg = self._pw_step_aux.addLegend(offset=(10, 10))
        self._cur_step_aux1 = self._pw_step_aux.plot([], [], pen=pg.mkPen(M2_AMBER, width=1.8), name="Vd (V)")
        self._cur_step_aux2 = self._pw_step_aux.plot([], [], pen=pg.mkPen("#A78BFA", width=1.5), name="Iq (A)")
        self._pw_step_aux.setXLink(self._pw_step_main)

        sp.addWidget(self._pw_step_main)
        sp.addWidget(self._pw_step_aux)
        sp.setStretchFactor(0, 3)
        sp.setStretchFactor(1, 2)
        lay.addWidget(sp, 1)
        return page

    # ------------------------------------------------------------------
    # Helper UI Actions
    # ------------------------------------------------------------------
    def _dspin(self, lo: float, hi: float, val: float, dec: int, suf: str) -> QDoubleSpinBox:
        s = QDoubleSpinBox()
        s.setRange(lo, hi)
        s.setDecimals(dec)
        s.setValue(val)
        if suf:
            s.setSuffix(suf)
        return s

    def _clear_cog(self) -> None:
        self._send("COGCLEAR ALL")
        self._cog_has = {1: False, 2: False}
        self._cog_lut[1].fill(0.0)
        self._cog_lut[2].fill(0.0)
        self._redraw_cog_plots()
        self._send("COMP ALL")

    def _apply_cog_gains(self) -> None:
        self._send(f"COGGAIN 1 {self._spn_cog_g1.value():.2f}")
        self._send(f"COGGAIN 2 {self._spn_cog_g2.value():.2f}")
        self._send("COMP ALL")

    def _apply_fric(self, ax: int) -> None:
        w = self._fric_widgets[ax]
        self._send(f"FRICSET {ax} {w['ic'].value():.2f} {w['bv'].value():.1f} {w['vt'].value():.1f}")
        self._send("COMP ALL")

    def _apply_dt(self, ax: int) -> None:
        w = self._dt_widgets[ax]
        self._send(f"DTSET {ax} {w['ns'].value():.1f} {w['blend'].value():.1f}")
        self._send("COMP ALL")

    def _on_step_kind_changed(self) -> None:
        kind = self._cmb_step_kind.currentData()
        if kind == "SPD":
            self._lbl_step_p1.setText("起始转速:")
            self._spn_step_p1.setRange(-600.0, 600.0)
            self._spn_step_p1.setDecimals(1)
            self._spn_step_p1.setSuffix(" RPM")
            self._spn_step_p1.setValue(0.0)
            self._lbl_step_p2.setVisible(True)
            self._spn_step_p2.setVisible(True)
        else:
            self._lbl_step_p1.setText("阶跃电流:")
            self._spn_step_p1.setRange(0.05, 0.45)
            self._spn_step_p1.setDecimals(2)
            self._spn_step_p1.setSuffix(" A")
            self._spn_step_p1.setValue(0.25)
            self._lbl_step_p2.setVisible(False)
            self._spn_step_p2.setVisible(False)

    def _run_step(self) -> None:
        ax = int(self._cmb_step_ax.currentData())
        kind = str(self._cmb_step_kind.currentData())
        if kind == "SPD":
            self._send(f"STEP {ax} SPD {self._spn_step_p1.value():.1f} {self._spn_step_p2.value():.1f} 500")
        else:
            self._send(f"STEP {ax} {kind} {self._spn_step_p1.value():.3f} 400")

    def _export_step_csv(self) -> None:
        if not self._last_step_t:
            return
        path, _ = QFileDialog.getSaveFileName(self, "导出阶跃波形 CSV", "cmfoc_step.csv", "CSV (*.csv)")
        if not path:
            return
        with open(path, "w", newline="", encoding="utf-8") as fp:
            w = csv.writer(fp)
            w.writerow(["time_ms", "ref", "meas", "aux1", "aux2"])
            for i in range(len(self._last_step_t)):
                w.writerow([
                    f"{self._last_step_t[i]:.4f}",
                    f"{self._last_step_ref[i]:.4f}",
                    f"{self._last_step_meas[i]:.4f}",
                    f"{self._last_step_aux1[i]:.4f}",
                    f"{self._last_step_aux2[i]:.4f}",
                ])
        self._lbl_event.setText(f"已导出阶跃 CSV: {path}")

    # ------------------------------------------------------------------
    # Plotting helpers
    # ------------------------------------------------------------------
    def _redraw_cog_plots(self) -> None:
        ang = np.linspace(0.0, 360.0, 256, endpoint=False)
        orders = np.arange(1, 49, dtype=np.float64)
        for ax, c_lut, c_fft in (
            (1, self._cur_cog_m1, self._cur_fft_m1),
            (2, self._cur_cog_m2, self._cur_fft_m2),
        ):
            if self._cog_has[ax]:
                y = self._cog_lut[ax]
                c_lut.setData(ang, y)
                mag = np.abs(np.fft.rfft(y)) * (2.0 / 256.0)
                c_fft.setData(orders, mag[1:49])
            else:
                c_lut.setData([], [])
                c_fft.setData([], [])

    def _redraw_fric_plot(self) -> None:
        for ax, sc, ln in (
            (1, self._sc_fric_m1, self._ln_fric_m1),
            (2, self._sc_fric_m2, self._ln_fric_m2),
        ):
            pts = self._fric_pts[ax]
            if pts:
                xs = []
                ys = []
                for idx in sorted(pts.keys()):
                    _sp, piq, niq, prpm, nrpm = pts[idx]
                    xs.append(0.5 * (abs(prpm) + abs(nrpm)))
                    ys.append(0.5 * (piq - niq))
                sc.setData(xs, ys)
            else:
                sc.setData([], [])
            ic_ma, bv_ua = self._fric_fit[ax]
            if ic_ma > 0.01 or bv_ua > 0.01:
                xf = np.linspace(0.0, 240.0, 60)
                yf = ic_ma + (bv_ua * 1e-3) * xf
                ln.setData(xf, yf)
            else:
                ln.setData([], [])

    def _render_step_results(self) -> None:
        if not self._step_rows:
            return
        self._step_rows.sort(key=lambda r: r[0])
        kind = str(self._step_meta["kind"])
        rate = float(self._step_meta["rate"])
        pre = int(self._step_meta["pre"])
        ax = int(self._step_meta["axis"])
        dt_ms = 1000.0 / max(rate, 1.0)

        t_ms = [(r[0] - pre) * dt_ms for r in self._step_rows]
        if kind == "SPD":
            ref = [r[1] * 0.1 for r in self._step_rows]
            meas = [r[2] * 0.1 for r in self._step_rows]
            aux1 = [r[3] * 1e-3 for r in self._step_rows]  # Iq [A]
            aux2 = [r[4] * 1e-3 for r in self._step_rows]  # Vq [V]
            unit = "RPM"
            self._pw_step_main.setLabel("left", "转速 (RPM)", color="#94A3B8")
            self._pw_step_aux.setLabel("left", "Iq (A) / Vq (V)", color="#94A3B8")
            l1, l2 = "Iq (A)", "Vq (V)"
        else:
            ref = [r[1] * 1e-3 for r in self._step_rows]
            meas = [r[2] * 1e-3 for r in self._step_rows]
            aux1 = [r[3] * 1e-3 for r in self._step_rows]  # Vd/Vq [V]
            aux2 = [r[4] * 1e-3 for r in self._step_rows]  # Cross current [A]
            unit = "A"
            self._pw_step_main.setLabel("left", "电流 (A)", color="#94A3B8")
            self._pw_step_aux.setLabel("left", "电压 (V) / 耦合电流 (A)", color="#94A3B8")
            l1, l2 = ("Vd (V)", "Iq (A)") if kind == "CUR_D" else ("Vq (V)", "Id (A)")
        self._step_aux_leg.clear()
        self._step_aux_leg.addItem(self._cur_step_aux1, l1)
        self._step_aux_leg.addItem(self._cur_step_aux2, l2)

        self._last_step_t = t_ms
        self._last_step_ref = ref
        self._last_step_meas = meas
        self._last_step_aux1 = aux1
        self._last_step_aux2 = aux2

        m = analyze_step_response(ref, meas, rate, pre)
        self._last_step_metrics = m

        pen_col = M1_CYAN if ax == 1 else M2_AMBER
        self._cur_step_ref.setData(t_ms, ref)
        self._cur_step_meas.setPen(pg.mkPen(pen_col, width=2.2))
        self._cur_step_meas.setData(t_ms, meas)
        self._cur_step_aux1.setData(t_ms, aux1)
        self._cur_step_aux2.setData(t_ms, aux2)
        self._line_y10.setValue(m.y10)
        self._line_y90.setValue(m.y90)

        self._kpi_labels["tr"].setText(f"{m.tr_ms:.2f} ms")
        self._kpi_labels["bw"].setText(f"{m.bw_hz:.1f} Hz")
        self._kpi_labels["os"].setText(f"{m.overshoot_pct:.1f} %")
        self._kpi_labels["ts"].setText(f"{m.ts_ms:.2f} ms")
        self._kpi_labels["err"].setText(f"{m.ss_err:+.4f} {unit}")

    # ------------------------------------------------------------------
    # Incoming ASCII Line Parser
    # ------------------------------------------------------------------
    def handle_ascii_line(self, line: str) -> None:
        if line.startswith("EVENT "):
            self._lbl_event.setText(f"最近事件: {line}")
            if line.startswith("EVENT CAL_DONE"):
                self._send("STATUS")
            elif line.startswith("EVENT COG_DONE M"):
                ax = 1 if "M1" in line else 2
                self._send("COMP ALL")
                self._send(f"COGDUMP {ax}")
            elif line.startswith("EVENT FRIC_DONE M"):
                ax = 1 if "M1" in line else 2
                self._send("COMP ALL")
                self._send(f"FRICDATA {ax}")
            elif line.startswith("EVENT DT_DONE"):
                self._send("COMP ALL")
            elif line.startswith("EVENT STEP_DONE"):
                self._send("STEP DUMP")
            return

        if line.startswith(("OK SAVED", "OK FLASH", "OK LOADED", "OK COGCAL", "OK FRICCAL", "OK DTCAL", "OK STEP")):
            self._lbl_event.setText(f"最近状态: {line}")
            return

        if line.startswith(("M1 ", "M2 ")):
            m = re.search(r"enc=(\d+)\(ok=(\d),cal=(\d),dir=(-?\d),z0=(-?\d+),err=([0-9.]+)\)", line)
            if m:
                raw, ok, cal, d, z0, err = m.groups()
                txt = (
                    f"{line[:2]}: {'已校准' if cal == '1' else '未校准'} | "
                    f"dir={d} | zero={int(z0)/1000.0:.4f} rad | err={err}° | raw={raw}"
                )
                (self._lbl_m1_res if line.startswith("M1 ") else self._lbl_m2_res).setText(txt)
            return

        if line.startswith("COMP M"):
            ax = 1 if line.startswith("COMP M1") else 2
            kv = dict(_KV_RE.findall(line))
            try:
                cog_v = int(kv.get("cog_valid", "0"))
                cog_p = int(kv.get("cog_pass", "0"))
                cog_g = float(kv.get("cog_gain", "1.0"))
                cog_rms = float(kv.get("cog_rms", "0.0"))
                cog_pk = float(kv.get("cog_pk", "0.0"))
                cog_fr = float(kv.get("cog_fric", "0.0"))

                spn_g = self._spn_cog_g1 if ax == 1 else self._spn_cog_g2
                spn_g.blockSignals(True)
                spn_g.setValue(cog_g)
                spn_g.blockSignals(False)

                lbl_c = self._lbl_cog_m1 if ax == 1 else self._lbl_cog_m2
                self._cog_valid_hw[ax] = bool(cog_v)
                if cog_v:
                    lbl_c.setText(
                        f"M{ax} LUT: 有效 (ILC×{cog_p}) | gain={cog_g:.2f} | RMS={cog_rms:.2f} mA | Peak={cog_pk:.2f} mA | Fric={cog_fr:.2f} mA"
                    )
                    if not self._cog_has[ax] and not self._cog_dump_busy:
                        self._cog_dump_busy = True
                        self._send(f"COGDUMP {ax}")
                else:
                    lbl_c.setText(f"M{ax} LUT: 未标定 (gain={cog_g:.2f})")

                # Friction controls sync
                f_en = int(kv.get("fric_en", "0")) != 0
                ic_ma = float(kv.get("ic_ma", "0.0"))
                bv_ua = float(kv.get("bv_ua", "0.0"))
                vt = float(kv.get("vtrans", "8.0"))
                f_rms = float(kv.get("fric_rms", "0.0"))
                f_bias = float(kv.get("fric_bias", "0.0"))
                fw = self._fric_widgets[ax]
                fw["en"].blockSignals(True)
                fw["en"].setChecked(f_en)
                fw["en"].blockSignals(False)
                fw["ic"].setValue(ic_ma)
                fw["bv"].setValue(bv_ua)
                fw["vt"].setValue(vt)
                self._fric_fit[ax] = (ic_ma, bv_ua)
                self._redraw_fric_plot()
                self._lbl_fric_stat.setText(
                    f"M{ax} 摩擦: {'ON' if f_en else 'OFF'} | Ic={ic_ma:.2f} mA | Bv={bv_ua:.1f} µA/RPM | RMS={f_rms:.2f} mA | Bias={f_bias:.2f} mA"
                )

                # Deadtime controls sync
                d_en = int(kv.get("dt_en", "0")) != 0
                d_ns = float(kv.get("dt_ns", "0.0"))
                d_bl = float(kv.get("dt_blend", "40.0"))
                d_rs = float(kv.get("dt_rs", "0.0"))
                dw = self._dt_widgets[ax]
                dw["en"].blockSignals(True)
                dw["en"].setChecked(d_en)
                dw["en"].blockSignals(False)
                dw["ns"].setValue(d_ns)
                dw["blend"].setValue(d_bl)
                vdt_mv = 24.0 * 20000.0 * d_ns * 1e-6
                lbl_d = self._lbl_dt_m1 if ax == 1 else self._lbl_dt_m2
                lbl_d.setText(
                    f"M{ax} 死区补偿: {'已启用 (ON)' if d_en else '已关闭 (OFF)'}\n"
                    f"等效死区 T_eff = {d_ns:.1f} ns  (24V @ 20kHz 约 {vdt_mv:.1f} mV)\n"
                    f"过零平滑区 = {d_bl:.1f} mA  |  锁轴实测相电阻 Rs = {d_rs:.3f} Ω"
                )
            except ValueError:
                pass
            return

        if line.startswith("COGLUT M"):
            parts = line.split()
            if len(parts) >= 4:
                try:
                    ax = 1 if parts[1] == "M1" else 2
                    base = int(parts[2])
                    vals = [int(x) * 0.1 for x in parts[3].split(",")]
                    if 0 <= base <= 240 and len(vals) == 16:
                        self._cog_tmp[ax][base : base + 16] = vals
                except ValueError:
                    pass
            return

        if line.startswith("COGDONE M"):
            ax = 1 if "M1" in line else 2
            self._cog_lut[ax] = self._cog_tmp[ax].copy()
            self._cog_has[ax] = True
            self._cog_dump_busy = False
            self._redraw_cog_plots()
            other = 2 if ax == 1 else 1
            if self._cog_valid_hw[other] and not self._cog_has[other]:
                self._cog_dump_busy = True
                self._send(f"COGDUMP {other}")
            return

        if line.startswith("FRICPT M"):
            ax = 1 if line.startswith("FRICPT M1") else 2
            kv = dict(_KV_RE.findall(line))
            try:
                idx = int(kv["i"])
                self._fric_pts[ax][idx] = (
                    float(kv["sp"]),
                    float(kv["piq"]),
                    float(kv["niq"]),
                    float(kv["prpm"]),
                    float(kv["nrpm"]),
                )
                self._redraw_fric_plot()
            except (KeyError, ValueError):
                pass
            return

        if line.startswith("STEPINFO M"):
            kv = dict(_KV_RE.findall(line))
            try:
                self._step_meta = {
                    "axis": 1 if line.startswith("STEPINFO M1") else 2,
                    "kind": kv.get("kind", "CUR_D"),
                    "rate": float(kv.get("rate", "20000")),
                    "pre": int(kv.get("pre", "32")),
                    "n": int(kv.get("n", "0")),
                    "base": float(kv.get("base", "0")),
                    "step": float(kv.get("step", "0")),
                }
                self._step_rows = []
            except ValueError:
                pass
            return

        if line.startswith("STEPDATA "):
            try:
                vals = [int(x) for x in line[9:].strip().split(",")]
                if len(vals) == 5:
                    self._step_rows.append((vals[0], vals[1], vals[2], vals[3], vals[4]))
            except ValueError:
                pass
            return

        if line.strip() == "STEPDONE":
            self._render_step_results()
            self._lbl_event.setText(
                f"阶跃分析完成: M{self._step_meta['axis']} {self._step_meta['kind']} ({len(self._step_rows)} pts)"
            )
