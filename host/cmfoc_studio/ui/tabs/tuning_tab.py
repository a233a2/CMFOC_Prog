"""Tuning & Motor Config Tab — Interactive FOC Block Diagram, Two-Level Sensored/Sensorless
Feedback Selector, Context-Aware Observer Settings, Cascaded Loops & Safety Limits."""

from __future__ import annotations

import re
from typing import Callable, Dict, List, Optional, Tuple

from PySide6.QtCore import Qt
from PySide6.QtWidgets import (
    QButtonGroup,
    QCheckBox,
    QComboBox,
    QDoubleSpinBox,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QMessageBox,
    QPushButton,
    QScrollArea,
    QSpinBox,
    QVBoxLayout,
    QWidget,
)

from ..theme import M1_CYAN, M2_AMBER
from ..widgets.foc_diagram import FocDiagramWidget
from ..widgets.motor_id_dialog import MotorIdDialog


def _parse_kv(line: str) -> Dict[str, str]:
    return dict(re.findall(r"([A-Za-z0-9_]+)=([^\s]+)", line))


# Built-in two-level feedback catalogs: (display_label, cli_token, short_badge)
_BUILTIN_SENSORED: List[Tuple[str, str, str]] = [
    ("AS5600 — I2C 12-bit 磁编码器 (CMFOC 3.0 / 3.1)", "AS5600", "AS5600"),
    ("SPI0 — 14-bit 磁编码器 (MT6701 / AS5048A)", "SPI", "SPI0"),
    ("ABZ — 32-bit 硬件正交伺服编码器 (仅 CMFOC 3.1)", "ABZ", "ABZ"),
]

_BUILTIN_SENSORLESS: List[Tuple[str, str, str]] = [
    ("SMO — 滑模反电动势观测器 + PLL（双向自启动）", "SENSORLESS", "SMO"),
    ("FLUX — 非线性磁链观测器 (VESC Ortega + PLL)", "FLUX", "VESC 磁链"),
    ("SIXSTEP — 高速六步换相（无感虚拟磁链观测器 + 六边形过调制）", "SIXSTEP", "六步·磁链观测"),
]

_BUILTIN_TOKENS = {tok for _, tok, _ in (_BUILTIN_SENSORED + _BUILTIN_SENSORLESS)}
_SENSORED_TOKENS = {tok for _, tok, _ in _BUILTIN_SENSORED}
_SENSORLESS_TOKENS = {tok for _, tok, _ in _BUILTIN_SENSORLESS}


class TuningTab(QWidget):
    """Interactive FOC-diagram-driven Motor, Feedback/Observer, Loop Tuning & Safety Workbench."""

    def __init__(
        self,
        send_cmd: Callable[[str], None],
        on_toggle_hp: Optional[Callable[[], None]] = None,
        parent: Optional[QWidget] = None,
    ) -> None:
        super().__init__(parent)
        self._send = send_cmd
        self._on_toggle_hp = on_toggle_hp
        self._hp_mode = False
        self._hard_iq_a = 2.0
        self._hard_v_v = 12.0
        self._hard_ocp_ma = 3500
        self._hard_cal_a = 0.80
        self._vbus_max_v = 28.0
        self._t_derate_c = 85.0
        self._t_trip_c = 85.0
        self._p_axis_w = 45.0
        self._p_total_w = 75.0
        self._id_dialog: Optional[MotorIdDialog] = None

        # Two-level feedback catalog (populated with built-ins + runtime FBSOURCES plugins)
        self._sensored_items: List[Tuple[str, str, str]] = list(_BUILTIN_SENSORED)
        self._sensorless_items: List[Tuple[str, str, str]] = list(_BUILTIN_SENSORLESS)
        self._fb_category: str = "SENSORED"  # "SENSORED" | "SENSORLESS"
        self._active_module: str = "fb"      # "fb" | "pos" | "spd" | "cur" | "pwm" | "motor"
        self._show_all_modules: bool = False
        self._suppress_fb_signals: bool = False

        self._build_ui()

    def _build_ui(self) -> None:
        outer = QVBoxLayout(self)
        outer.setContentsMargins(10, 10, 10, 10)
        outer.setSpacing(8)

        # ---- Top action bar -------------------------------------------------
        bar = QHBoxLayout()
        bar.setSpacing(8)
        bar.addWidget(QLabel("目标轴:"))
        self._cmb_axis = QComboBox()
        self._cmb_axis.addItems(["M1 (Motor 1)", "M2 (Motor 2)", "ALL (双路同步)"])
        self._cmb_axis.currentIndexChanged.connect(lambda: self._send("PARAMS ALL"))
        bar.addWidget(self._cmb_axis)

        btn_read = QPushButton("↻ 读取 RAM 参数")
        btn_read.clicked.connect(self._read_all_ram)
        bar.addWidget(btn_read)

        btn_apply_all = QPushButton("应用全部参数 (RAM)")
        btn_apply_all.setObjectName("PrimaryBtn")
        btn_apply_all.clicked.connect(self._apply_all)
        bar.addWidget(btn_apply_all)

        btn_save = QPushButton("💾 保存到 Flash")
        btn_save.setObjectName("SuccessBtn")
        btn_save.clicked.connect(lambda: self._send("SAVE"))
        bar.addWidget(btn_save)

        btn_def = QPushButton("恢复默认")
        btn_def.setObjectName("WarnBtn")
        btn_def.clicked.connect(self._restore_defaults)
        bar.addWidget(btn_def)

        bar.addStretch(1)
        self._lbl_hard = QLabel("固件安全上限: Iq ≤ 2.00A · Vdq ≤ 12.0V · OCP ≤ 3500mA")
        self._lbl_hard.setProperty("class", "Pill")
        bar.addWidget(self._lbl_hard)
        outer.addLayout(bar)

        # ---- Interactive Minimalist FOC Block Diagram -----------------------
        diag_frame = QFrame()
        diag_frame.setProperty("class", "Card")
        diag_lay = QVBoxLayout(diag_frame)
        diag_lay.setContentsMargins(12, 8, 12, 10)
        diag_lay.setSpacing(6)

        diag_hdr = QHBoxLayout()
        diag_hdr.setSpacing(8)
        lbl_diag_title = QLabel("FOC 控制架构框图")
        lbl_diag_title.setProperty("class", "SectionTitle")
        self._lbl_diag_hint = QLabel("点击任意模块在下方展开对应参数（无关观测器自动隐藏）")
        self._lbl_diag_hint.setProperty("class", "Muted")
        diag_hdr.addWidget(lbl_diag_title)
        diag_hdr.addWidget(self._lbl_diag_hint)
        diag_hdr.addStretch(1)

        self._btn_view_focus = QPushButton("🎯 单模块视图")
        self._btn_view_focus.setProperty("class", "PresetBtn")
        self._btn_view_focus.setCheckable(True)
        self._btn_view_focus.setChecked(True)
        self._btn_view_all = QPushButton("📋 全部展开")
        self._btn_view_all.setProperty("class", "PresetBtn")
        self._btn_view_all.setCheckable(True)

        view_grp = QButtonGroup(self)
        view_grp.setExclusive(True)
        view_grp.addButton(self._btn_view_focus, 0)
        view_grp.addButton(self._btn_view_all, 1)
        self._btn_view_focus.clicked.connect(lambda: self._set_view_mode(False))
        self._btn_view_all.clicked.connect(lambda: self._set_view_mode(True))

        diag_hdr.addWidget(self._btn_view_focus)
        diag_hdr.addWidget(self._btn_view_all)
        diag_lay.addLayout(diag_hdr)

        self._foc_diagram = FocDiagramWidget(self)
        self._foc_diagram.module_selected.connect(self._on_diagram_module_selected)
        diag_lay.addWidget(self._foc_diagram)
        outer.addWidget(diag_frame)

        # ---- Scrollable module detail area ----------------------------------
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        content = QWidget()
        body = QVBoxLayout(content)
        body.setSpacing(12)
        body.setContentsMargins(2, 2, 2, 2)

        # Build each logical FOC module container
        self._sec_fb = self._build_fb_section()
        self._sec_pos = self._build_pos_card()
        self._sec_spd = self._build_speed_card()
        self._sec_cur = self._build_current_card()
        self._sec_pwm = self._build_pwm_hw_card()
        self._sec_motor = self._build_motor_safety_section()

        self._module_sections: Dict[str, QWidget] = {
            "fb": self._sec_fb,
            "pos": self._sec_pos,
            "spd": self._sec_spd,
            "cur": self._sec_cur,
            "pwm": self._sec_pwm,
            "motor": self._sec_motor,
        }

        for w in (
            self._sec_fb,
            self._sec_pos,
            self._sec_spd,
            self._sec_cur,
            self._sec_pwm,
            self._sec_motor,
        ):
            body.addWidget(w)
        body.addStretch(1)

        scroll.setWidget(content)
        outer.addWidget(scroll, 1)

        # Initialize two-level dropdown, context-aware visibility & diagram badges
        self._populate_sensor_combo("SENSORED", preferred_token="AS5600")
        self._sync_visibility()
        self._refresh_diagram_badges()

    def _axis_token(self) -> str:
        idx = self._cmb_axis.currentIndex()
        return "1" if idx == 0 else ("2" if idx == 1 else "ALL")

    def _card(self, title: str, subtitle: str) -> Tuple[QFrame, QVBoxLayout]:
        f = QFrame()
        f.setProperty("class", "Card")
        v = QVBoxLayout(f)
        v.setContentsMargins(14, 12, 14, 12)
        v.setSpacing(8)
        t = QLabel(title)
        t.setProperty("class", "SectionTitle")
        s = QLabel(subtitle)
        s.setProperty("class", "Muted")
        s.setWordWrap(True)
        v.addWidget(t)
        v.addWidget(s)
        return f, v

    # =========================================================================
    # Module 1: Feedback Source & Observer (Two-Level + Context-Aware Cards)
    # =========================================================================
    def _build_fb_section(self) -> QWidget:
        wrap = QWidget()
        lay = QVBoxLayout(wrap)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(10)

        # Card A: Two-Level Feedback Selector
        sel_card, slay = self._card(
            "反馈源架构选择（两级联动：先选有感 / 无感，再选编码器或观测器）",
            "切换反馈源需电机处于停机状态；选择对应方案后，下方仅展示该方案专属参数，隐藏其他无关观测器",
        )

        # Level 1: Sensored vs Sensorless segmented toggle
        row_cat = QHBoxLayout()
        row_cat.setSpacing(8)
        lbl_cat = QLabel("1. 控制类型:")
        lbl_cat.setMinimumWidth(86)
        row_cat.addWidget(lbl_cat)

        self._btn_fb_sensored = QPushButton("🧲 有感控制 (Sensored · 编码器)")
        self._btn_fb_sensored.setProperty("class", "PresetBtn")
        self._btn_fb_sensored.setCheckable(True)
        self._btn_fb_sensored.setChecked(True)

        self._btn_fb_sensorless = QPushButton("⚡ 无感控制 (Sensorless · 观测器)")
        self._btn_fb_sensorless.setProperty("class", "PresetBtn")
        self._btn_fb_sensorless.setCheckable(True)

        cat_grp = QButtonGroup(self)
        cat_grp.setExclusive(True)
        cat_grp.addButton(self._btn_fb_sensored, 0)
        cat_grp.addButton(self._btn_fb_sensorless, 1)
        self._btn_fb_sensored.clicked.connect(lambda: self._on_fb_category_clicked("SENSORED"))
        self._btn_fb_sensorless.clicked.connect(lambda: self._on_fb_category_clicked("SENSORLESS"))

        row_cat.addWidget(self._btn_fb_sensored)
        row_cat.addWidget(self._btn_fb_sensorless)
        row_cat.addStretch(1)
        slay.addLayout(row_cat)

        # Level 2: Concrete encoder or sensorless observer dropdown
        row_sub = QHBoxLayout()
        row_sub.setSpacing(8)
        self._lbl_fb_sub = QLabel("2. 编码器类型:")
        self._lbl_fb_sub.setMinimumWidth(86)
        row_sub.addWidget(self._lbl_fb_sub)

        self._cmb_sensor = QComboBox()
        self._cmb_sensor.setMinimumWidth(360)
        self._cmb_sensor.currentIndexChanged.connect(self._on_sensor_changed)
        row_sub.addWidget(self._cmb_sensor, 1)

        btn_sensor = QPushButton("应用并切换反馈源")
        btn_sensor.setObjectName("PrimaryBtn")
        btn_sensor.clicked.connect(self._apply_sensor)
        row_sub.addWidget(btn_sensor)
        slay.addLayout(row_sub)

        self._lbl_fb_arch_hint = QLabel("")
        self._lbl_fb_arch_hint.setProperty("class", "Pill")
        self._lbl_fb_arch_hint.setWordWrap(True)
        slay.addWidget(self._lbl_fb_arch_hint)

        lay.addWidget(sel_card)

        # Context-aware observer / encoder sub-cards (ONLY the active one is shown!)
        self._card_enc_obs = self._build_encoder_observer_card()
        self._card_smo = self._build_smo_card()
        self._card_flux = self._build_flux_obs_card()
        self._card_sixstep = self._build_sixstep_card()
        self._card_user_fb = self._build_user_fb_card()

        lay.addWidget(self._card_enc_obs)
        lay.addWidget(self._card_smo)
        lay.addWidget(self._card_flux)
        lay.addWidget(self._card_sixstep)
        lay.addWidget(self._card_user_fb)
        return wrap

    def _build_encoder_observer_card(self) -> QFrame:
        f, lay = self._card(
            "有感编码器观测器与接口设置（Luenberger PLL）",
            "仅在有感模式下生效：角度锁相带宽、速度低通滤波、采样延时补偿；选择 ABZ 时额外显示 4× 计数线数配置",
        )
        g = QGridLayout()
        g.setHorizontalSpacing(10)
        g.setVerticalSpacing(8)

        self._spn_pllbw = QDoubleSpinBox()
        self._spn_pllbw.setRange(5.0, 250.0)
        self._spn_pllbw.setDecimals(1)
        self._spn_pllbw.setSuffix(" Hz")
        self._spn_pllbw.setValue(120.0)

        self._spn_lpf = QDoubleSpinBox()
        self._spn_lpf.setRange(5.0, 350.0)
        self._spn_lpf.setDecimals(1)
        self._spn_lpf.setSuffix(" Hz")
        self._spn_lpf.setValue(200.0)

        self._spn_lag = QDoubleSpinBox()
        self._spn_lag.setRange(0.0, 1500.0)
        self._spn_lag.setDecimals(0)
        self._spn_lag.setSuffix(" µs")
        self._spn_lag.setValue(250.0)

        g.addWidget(QLabel("观测器 PLL 带宽:"), 0, 0)
        g.addWidget(self._spn_pllbw, 0, 1)
        g.addWidget(QLabel("速度 LPF 滤波:"), 0, 2)
        g.addWidget(self._spn_lpf, 0, 3)
        g.addWidget(QLabel("采样延时补偿:"), 1, 0)
        g.addWidget(self._spn_lag, 1, 1)
        lay.addLayout(g)

        # ABZ-only parameter strip (hidden automatically for AS5600 / SPI)
        self._row_abz_widget = QWidget()
        abz_lay = QHBoxLayout(self._row_abz_widget)
        abz_lay.setContentsMargins(0, 4, 0, 0)
        abz_lay.setSpacing(10)
        self._lbl_abz_cpr = QLabel("ABZ 4× 计数 (CPR):")
        self._lbl_abz_cpr.setStyleSheet(f"color: {M1_CYAN}; font-weight: 700;")
        self._spn_abz_cpr = QSpinBox()
        self._spn_abz_cpr.setRange(64, 65536)
        self._spn_abz_cpr.setSingleStep(1000)
        self._spn_abz_cpr.setSuffix(" CPR")
        self._spn_abz_cpr.setValue(4000)
        self._spn_abz_cpr.setToolTip("4 倍频计数（如 2500 线伺服编码器填 10000 CPR），仅 ABZ 模式生效")
        self._spn_abz_cpr.valueChanged.connect(self._refresh_diagram_badges)
        self._btn_abz = QPushButton("应用 ABZ CPR")
        self._btn_abz.clicked.connect(self._apply_abz)
        abz_lay.addWidget(self._lbl_abz_cpr)
        abz_lay.addWidget(self._spn_abz_cpr)
        abz_lay.addWidget(self._btn_abz)
        abz_lay.addStretch(1)
        lay.addWidget(self._row_abz_widget)

        row = QHBoxLayout()
        btn_o = QPushButton("应用有感观测器")
        btn_o.setObjectName("PrimaryBtn")
        btn_o.clicked.connect(self._apply_obs)
        lbl_ext = QLabel("未来有感算法扩展（如 ADRC / MFPCC）将自动接入本架构")
        lbl_ext.setProperty("class", "Muted")
        row.addWidget(btn_o)
        row.addStretch(1)
        row.addWidget(lbl_ext)
        lay.addLayout(row)
        return f

    def _build_smo_card(self) -> QFrame:
        f, lay = self._card(
            "无感 SMO 滑模观测器设置",
            "基于精确指数电流模型 + 滑模反电动势观测器 + 正交 PLL，支持 SPEED / TORQUE 双向自动过零换向",
        )
        g = QGridLayout()
        g.setHorizontalSpacing(10)
        g.setVerticalSpacing(8)

        self._spn_smo_g = QDoubleSpinBox()
        self._spn_smo_g.setRange(0.8, 24.0)
        self._spn_smo_g.setDecimals(1)
        self._spn_smo_g.setSingleStep(0.5)
        self._spn_smo_g.setSuffix(" V")
        self._spn_smo_g.setValue(6.0)

        self._spn_smo_i = QDoubleSpinBox()
        self._spn_smo_i.setRange(0.10, 0.80)
        self._spn_smo_i.setDecimals(2)
        self._spn_smo_i.setSingleStep(0.02)
        self._spn_smo_i.setSuffix(" A")
        self._spn_smo_i.setValue(0.28)

        self._spn_smo_rpm = QDoubleSpinBox()
        self._spn_smo_rpm.setRange(60.0, 1500.0)
        self._spn_smo_rpm.setDecimals(0)
        self._spn_smo_rpm.setSingleStep(20.0)
        self._spn_smo_rpm.setSuffix(" RPM")
        self._spn_smo_rpm.setValue(280.0)

        self._spn_smo_pll = QDoubleSpinBox()
        self._spn_smo_pll.setRange(10.0, 200.0)
        self._spn_smo_pll.setDecimals(0)
        self._spn_smo_pll.setSingleStep(2.0)
        self._spn_smo_pll.setSuffix(" Hz")
        self._spn_smo_pll.setValue(22.0)

        g.addWidget(QLabel("SMO 滑模增益:"), 0, 0)
        g.addWidget(self._spn_smo_g, 0, 1)
        g.addWidget(QLabel("SMO 启动电流:"), 0, 2)
        g.addWidget(self._spn_smo_i, 0, 3)
        g.addWidget(QLabel("SMO 切入转速:"), 1, 0)
        g.addWidget(self._spn_smo_rpm, 1, 1)
        g.addWidget(QLabel("SMO 锁相带宽:"), 1, 2)
        g.addWidget(self._spn_smo_pll, 1, 3)
        lay.addLayout(g)

        row = QHBoxLayout()
        btn_smo = QPushButton("应用 SMO 参数")
        btn_smo.setObjectName("PrimaryBtn")
        btn_smo.clicked.connect(self._apply_smo)
        row.addWidget(btn_smo)
        row.addStretch(1)
        lay.addLayout(row)
        return f

    def _build_flux_obs_card(self) -> QFrame:
        f, lay = self._card(
            "无感非线性磁链观测器设置（VESC Ortega + PLL）",
            "参考 VESC Ortega 磁链观测器（Bernard-Praly 全局收敛限幅 + 低速自适应增益缩放 + 双向角度 PLL），零反电势滤波相移、支持更低切入转速",
        )
        g = QGridLayout()
        g.setHorizontalSpacing(10)
        g.setVerticalSpacing(8)

        self._spn_flux_g = QDoubleSpinBox()
        self._spn_flux_g.setRange(0.10, 10.00)
        self._spn_flux_g.setDecimals(2)
        self._spn_flux_g.setSingleStep(0.10)
        self._spn_flux_g.setValue(1.00)
        self._spn_flux_g.setToolTip("归一化 Ortega 增益（自动按 1/λ² 缩放，对应 VESC γ = 2000·g / λ²，默认 1.00 适配绝大多数电机）")
        self._spn_flux_g.valueChanged.connect(self._update_flux_gamma_hint)

        self._spn_flux_i = QDoubleSpinBox()
        self._spn_flux_i.setRange(0.10, 0.80)
        self._spn_flux_i.setDecimals(2)
        self._spn_flux_i.setSingleStep(0.02)
        self._spn_flux_i.setSuffix(" A")
        self._spn_flux_i.setValue(0.28)
        self._spn_flux_i.setToolTip("预定位 + I/f 启动拉起电流（高功率模式下最高可调至 2.50 A）")

        self._spn_flux_rpm = QDoubleSpinBox()
        self._spn_flux_rpm.setRange(30.0, 1500.0)
        self._spn_flux_rpm.setDecimals(0)
        self._spn_flux_rpm.setSingleStep(10.0)
        self._spn_flux_rpm.setSuffix(" RPM")
        self._spn_flux_rpm.setValue(120.0)
        self._spn_flux_rpm.setToolTip("I/f 切入磁链观测器闭环的转速阈值（磁链不随转速归零，可远低于 SMO 切入转速）")

        self._spn_flux_pll = QDoubleSpinBox()
        self._spn_flux_pll.setRange(10.0, 300.0)
        self._spn_flux_pll.setDecimals(0)
        self._spn_flux_pll.setSingleStep(5.0)
        self._spn_flux_pll.setSuffix(" Hz")
        self._spn_flux_pll.setValue(40.0)
        self._spn_flux_pll.setToolTip("双向二阶角度跟踪 PLL 带宽（用于平滑转速反馈；换相角采用零相移瞬时磁链角）")

        self._spn_flux_slow = QDoubleSpinBox()
        self._spn_flux_slow.setRange(0.05, 1.00)
        self._spn_flux_slow.setDecimals(2)
        self._spn_flux_slow.setSingleStep(0.05)
        self._spn_flux_slow.setValue(0.20)
        self._spn_flux_slow.setToolTip("对应 VESC foc_observer_gain_slow：低占空比/低速时增益下限比例，抑制 ADC 采样与死区噪声")
        self._spn_flux_slow.valueChanged.connect(self._update_flux_gamma_hint)

        g.addWidget(QLabel("归一化增益 Gain:"), 0, 0)
        g.addWidget(self._spn_flux_g, 0, 1)
        g.addWidget(QLabel("启动电流 I_start:"), 0, 2)
        g.addWidget(self._spn_flux_i, 0, 3)
        g.addWidget(QLabel("切入转速 Handoff:"), 0, 4)
        g.addWidget(self._spn_flux_rpm, 0, 5)
        g.addWidget(QLabel("锁相环带宽 PLL:"), 1, 0)
        g.addWidget(self._spn_flux_pll, 1, 1)
        g.addWidget(QLabel("低速增益下限 Slow:"), 1, 2)
        g.addWidget(self._spn_flux_slow, 1, 3)
        lay.addLayout(g)

        row = QHBoxLayout()
        btn_flux = QPushButton("应用磁链观测器参数")
        btn_flux.setObjectName("PrimaryBtn")
        btn_flux.clicked.connect(self._apply_flux_obs)
        self._lbl_flux_gamma = QLabel("VESC 等效 γ = 6.61e+07 · 低速下限 20%")
        self._lbl_flux_gamma.setProperty("class", "Pill")
        row.addWidget(btn_flux)
        row.addStretch(1)
        row.addWidget(self._lbl_flux_gamma)
        lay.addLayout(row)
        return f

    def _build_sixstep_card(self) -> QFrame:
        f, lay = self._card(
            "无感高速方波六步换相设置（基于无感虚拟磁链观测器 + 六边形过调制）",
            "仍采用无感精确径向虚拟磁链观测器实时估算转子电角度（无需霍尔），在闭环段结合自动 Id=0 进角伺服、伏秒精确子拍六步换相与峰值电流折返保护直驱高转速",
        )
        g = QGridLayout()
        g.setHorizontalSpacing(10)
        g.setVerticalSpacing(8)

        self._spn_ss_g = QDoubleSpinBox()
        self._spn_ss_g.setRange(0.10, 10.00)
        self._spn_ss_g.setDecimals(2)
        self._spn_ss_g.setSingleStep(0.10)
        self._spn_ss_g.setValue(1.00)

        self._spn_ss_i = QDoubleSpinBox()
        self._spn_ss_i.setRange(0.10, 0.80)
        self._spn_ss_i.setDecimals(2)
        self._spn_ss_i.setSingleStep(0.05)
        self._spn_ss_i.setSuffix(" A")
        self._spn_ss_i.setValue(0.60)

        self._spn_ss_rpm = QDoubleSpinBox()
        self._spn_ss_rpm.setRange(60.0, 3000.0)
        self._spn_ss_rpm.setDecimals(0)
        self._spn_ss_rpm.setSingleStep(50.0)
        self._spn_ss_rpm.setSuffix(" RPM")
        self._spn_ss_rpm.setValue(500.0)

        self._spn_ss_adv = QDoubleSpinBox()
        self._spn_ss_adv.setRange(0.0, 25.0)
        self._spn_ss_adv.setDecimals(1)
        self._spn_ss_adv.setSingleStep(1.0)
        self._spn_ss_adv.setSuffix(" °")
        self._spn_ss_adv.setValue(0.0)
        self._spn_ss_adv.setToolTip("0° = 自动 MTPA (Id=0) 进角伺服；正值额外叠加强弱磁超前角")

        self._cmb_ss_mod = QComboBox()
        self._cmb_ss_mod.addItem("0: 纯六步方波 (Forced 180° 6-Step)", 0)
        self._cmb_ss_mod.addItem("1: 平滑高速六边形过调制 (推荐)", 1)
        self._cmb_ss_mod.setCurrentIndex(1)
        self._cmb_ss_mod.currentIndexChanged.connect(self._refresh_diagram_badges)

        self._spn_ss_ramp = QSpinBox()
        self._spn_ss_ramp.setRange(150, 3000)
        self._spn_ss_ramp.setSingleStep(50)
        self._spn_ss_ramp.setSuffix(" ms")
        self._spn_ss_ramp.setValue(600)

        self._spn_ss_pll = QDoubleSpinBox()
        self._spn_ss_pll.setRange(15.0, 350.0)
        self._spn_ss_pll.setDecimals(0)
        self._spn_ss_pll.setSingleStep(5.0)
        self._spn_ss_pll.setSuffix(" Hz")
        self._spn_ss_pll.setValue(65.0)

        self._spn_ss_spd = QDoubleSpinBox()
        self._spn_ss_spd.setRange(0.05, 2.00)
        self._spn_ss_spd.setDecimals(2)
        self._spn_ss_spd.setSingleStep(0.05)
        self._spn_ss_spd.setValue(0.50)

        g.addWidget(QLabel("观测器增益 Gain:"), 0, 0)
        g.addWidget(self._spn_ss_g, 0, 1)
        g.addWidget(QLabel("启动电流 I_start:"), 0, 2)
        g.addWidget(self._spn_ss_i, 0, 3)
        g.addWidget(QLabel("切入转速 Handoff:"), 0, 4)
        g.addWidget(self._spn_ss_rpm, 0, 5)
        g.addWidget(QLabel("额外进角 Adv:"), 1, 0)
        g.addWidget(self._spn_ss_adv, 1, 1)
        g.addWidget(QLabel("调制模式:"), 1, 2)
        g.addWidget(self._cmb_ss_mod, 1, 3)
        g.addWidget(QLabel("斜坡时间 Ramp:"), 1, 4)
        g.addWidget(self._spn_ss_ramp, 1, 5)
        g.addWidget(QLabel("高速 PLL 带宽:"), 2, 0)
        g.addWidget(self._spn_ss_pll, 2, 1)
        g.addWidget(QLabel("速度环缩放:"), 2, 2)
        g.addWidget(self._spn_ss_spd, 2, 3)
        lay.addLayout(g)

        row = QHBoxLayout()
        btn_ss = QPushButton("应用六步换相参数")
        btn_ss.setObjectName("PrimaryBtn")
        btn_ss.clicked.connect(self._apply_sixstep)
        row.addWidget(btn_ss)
        row.addStretch(1)
        lay.addLayout(row)
        return f

    def _build_user_fb_card(self) -> QFrame:
        f, lay = self._card(
            "自定义反馈源插件参数（FBPARAM）",
            "该反馈源由 firmware/user_algos/ 动态注册，支持 8 路 Bank 1 Flash 掉电保存浮点参数",
        )
        self._lbl_user_fb_info = QLabel("点击下方按钮读取当前自定义插件的 fb_param[0..7] 参数（亦可在 CLI 终端使用 FBPARAM 命令调整）")
        self._lbl_user_fb_info.setProperty("class", "Pill")
        self._lbl_user_fb_info.setWordWrap(True)
        lay.addWidget(self._lbl_user_fb_info)

        row = QHBoxLayout()
        btn_show = QPushButton("↻ 读取插件参数 (FBPARAM SHOW)")
        btn_show.setObjectName("PrimaryBtn")
        btn_show.clicked.connect(lambda: self._send(f"FBPARAM {self._axis_token()} SHOW"))
        btn_rst = QPushButton("恢复插件默认参数")
        btn_rst.clicked.connect(lambda: self._send(f"FBPARAM {self._axis_token()} RESET"))
        row.addWidget(btn_show)
        row.addWidget(btn_rst)
        row.addStretch(1)
        lay.addLayout(row)
        return f

    # =========================================================================
    # Module 2: Position Loop / MIT
    # =========================================================================
    def _build_pos_card(self) -> QFrame:
        f, lay = self._card(
            "位置环 PD 与 MIT 阻抗控制",
            "级联位置环（位置误差比例 Kp + 实测速度阻尼 Kd + 输出限速）；MIT 模式的 Kp / Kd / 前馈力矩可在控制台实时下发",
        )
        g = QGridLayout()
        g.setHorizontalSpacing(10)
        g.setVerticalSpacing(8)

        self._spn_poskp = QDoubleSpinBox()
        self._spn_poskp.setRange(0.0, 500.0)
        self._spn_poskp.setDecimals(2)
        self._spn_poskp.setValue(12.0)
        self._spn_poskp.valueChanged.connect(self._refresh_diagram_badges)

        self._spn_poskd = QDoubleSpinBox()
        self._spn_poskd.setRange(0.0, 50.0)
        self._spn_poskd.setDecimals(4)
        self._spn_poskd.setSingleStep(0.01)
        self._spn_poskd.setValue(0.0)

        self._spn_posmax = QDoubleSpinBox()
        self._spn_posmax.setRange(5.0, 30000.0)
        self._spn_posmax.setDecimals(1)
        self._spn_posmax.setSuffix(" RPM")
        self._spn_posmax.setValue(300.0)

        g.addWidget(QLabel("位置 Kp (1/s):"), 0, 0)
        g.addWidget(self._spn_poskp, 0, 1)
        g.addWidget(QLabel("位置 Kd (阻尼):"), 0, 2)
        g.addWidget(self._spn_poskd, 0, 3)
        g.addWidget(QLabel("位置输出限速:"), 1, 0)
        g.addWidget(self._spn_posmax, 1, 1)
        lay.addLayout(g)

        row = QHBoxLayout()
        btn_p = QPushButton("应用位置环参数")
        btn_p.setObjectName("PrimaryBtn")
        btn_p.clicked.connect(self._apply_pos)
        row.addWidget(btn_p)
        row.addStretch(1)
        lay.addLayout(row)
        return f

    # =========================================================================
    # Module 3: Speed Loop (with future algorithm selector slot!)
    # =========================================================================
    def _build_speed_card(self) -> QFrame:
        f, lay = self._card(
            "2 kHz 速度环控制（支持算法扩展槽位）",
            "配置速度环控制律、比例/积分增益与加速度斜坡限制；后续新增 ADRC / MFPCC 等速度环算法将直接在此切换",
        )
        g = QGridLayout()
        g.setHorizontalSpacing(10)
        g.setVerticalSpacing(8)

        self._cmb_spd_algo = QComboBox()
        self._cmb_spd_algo.addItem("经典 PI 速度环 + 加速度斜坡（当前内置）", "PI")
        self._cmb_spd_algo.setToolTip("预留速度环算法切换槽位：后续固件新增 ADRC / MFPCC 等速度环算法时可在此直接切换")

        self._spn_spdkp = QDoubleSpinBox()
        self._spn_spdkp.setRange(0.0, 5.0)
        self._spn_spdkp.setDecimals(5)
        self._spn_spdkp.setSingleStep(0.001)
        self._spn_spdkp.setValue(0.008)

        self._spn_spdki = QDoubleSpinBox()
        self._spn_spdki.setRange(0.0, 500.0)
        self._spn_spdki.setDecimals(4)
        self._spn_spdki.setSingleStep(0.05)
        self._spn_spdki.setValue(0.65)

        self._spn_accel = QDoubleSpinBox()
        self._spn_accel.setRange(10.0, 50000.0)
        self._spn_accel.setDecimals(0)
        self._spn_accel.setSuffix(" RPM/s")
        self._spn_accel.setValue(2500.0)
        self._spn_accel.valueChanged.connect(self._refresh_diagram_badges)

        g.addWidget(QLabel("速度环算法:"), 0, 0)
        g.addWidget(self._cmb_spd_algo, 0, 1, 1, 3)
        g.addWidget(QLabel("速度 Kp (A·s/rad):"), 1, 0)
        g.addWidget(self._spn_spdkp, 1, 1)
        g.addWidget(QLabel("速度 Ki (A/rad):"), 1, 2)
        g.addWidget(self._spn_spdki, 1, 3)
        g.addWidget(QLabel("加速度斜坡:"), 2, 0)
        g.addWidget(self._spn_accel, 2, 1)
        lay.addLayout(g)

        row = QHBoxLayout()
        btn_s = QPushButton("应用速度环参数")
        btn_s.setObjectName("PrimaryBtn")
        btn_s.clicked.connect(self._apply_speed)
        lbl_future = QLabel("已为 ADRC / MFPCC 等先进速度环算法预留模块化扩展位")
        lbl_future.setProperty("class", "Muted")
        row.addWidget(btn_s)
        row.addStretch(1)
        row.addWidget(lbl_future)
        lay.addLayout(row)
        return f

    # =========================================================================
    # Module 4: dq Current Loop
    # =========================================================================
    def _build_current_card(self) -> QFrame:
        f, lay = self._card(
            "dq 电流环整定（20–30 kHz 内环）",
            "支持 IMC 按带宽自动整定（自动适配当前 PWM 频率与电机 Rs/Ls）或显式 Kp/Ki 手动整定 + 交叉耦合解耦前馈",
        )
        g = QGridLayout()
        g.setHorizontalSpacing(10)
        g.setVerticalSpacing(8)

        self._cmb_curmode = QComboBox()
        self._cmb_curmode.addItem("IMC 模型带宽整定 (Kp=ωc·Ls, Ki=ωc·Rs)", "IMC")
        self._cmb_curmode.addItem("手动显式 PI 整定 (Kp / Ki)", "PI")
        self._cmb_curmode.currentIndexChanged.connect(self._refresh_diagram_badges)

        self._spn_curbw = QDoubleSpinBox()
        self._spn_curbw.setRange(20.0, 1000.0)
        self._spn_curbw.setDecimals(1)
        self._spn_curbw.setSuffix(" Hz")
        self._spn_curbw.setValue(250.0)
        self._spn_curbw.valueChanged.connect(self._refresh_diagram_badges)

        self._spn_curkp = QDoubleSpinBox()
        self._spn_curkp.setRange(0.01, 100.0)
        self._spn_curkp.setDecimals(4)
        self._spn_curkp.setSuffix(" V/A")
        self._spn_curkp.setValue(6.6759)
        self._spn_curkp.valueChanged.connect(self._refresh_diagram_badges)

        self._spn_curki = QDoubleSpinBox()
        self._spn_curki.setRange(0.0, 50000.0)
        self._spn_curki.setDecimals(1)
        self._spn_curki.setSuffix(" V/(A·s)")
        self._spn_curki.setValue(12252.2)

        self._chk_ff = QCheckBox("启用交叉耦合解耦 + 反电动势前馈 (FF)")
        self._chk_ff.setChecked(True)

        g.addWidget(QLabel("整定模式:"), 0, 0)
        g.addWidget(self._cmb_curmode, 0, 1, 1, 3)
        g.addWidget(QLabel("IMC 带宽:"), 1, 0)
        g.addWidget(self._spn_curbw, 1, 1)
        g.addWidget(QLabel("显式 Kp:"), 2, 0)
        g.addWidget(self._spn_curkp, 2, 1)
        g.addWidget(QLabel("显式 Ki:"), 2, 2)
        g.addWidget(self._spn_curki, 2, 3)
        g.addWidget(self._chk_ff, 3, 0, 1, 4)
        lay.addLayout(g)

        row = QHBoxLayout()
        btn = QPushButton("应用电流环参数")
        btn.setObjectName("PrimaryBtn")
        btn.clicked.connect(self._apply_current)
        row.addWidget(btn)
        row.addStretch(1)
        lay.addLayout(row)
        return f

    # =========================================================================
    # Module 5: PWM / Power Stage
    # =========================================================================
    def _build_pwm_hw_card(self) -> QFrame:
        f, lay = self._card(
            "PWM 载波频率 & 硬件死区配置（板级全局 · 需停机修改）",
            "双路 180° 错相中心对齐 PWM（10–30 kHz）与硬件互补死区（100–1500 ns，4 段 DTCFG 向上安全取整）；改后点击「保存到 Flash」可掉电记忆",
        )
        g = QGridLayout()
        g.setHorizontalSpacing(10)
        g.setVerticalSpacing(8)

        self._spn_pwm_hz = QSpinBox()
        self._spn_pwm_hz.setRange(10000, 30000)
        self._spn_pwm_hz.setSingleStep(1000)
        self._spn_pwm_hz.setSuffix(" Hz")
        self._spn_pwm_hz.setValue(20000)
        self._spn_pwm_hz.valueChanged.connect(self._refresh_diagram_badges)

        self._spn_hw_dt = QSpinBox()
        self._spn_hw_dt.setRange(100, 1500)
        self._spn_hw_dt.setSingleStep(10)
        self._spn_hw_dt.setSuffix(" ns")
        self._spn_hw_dt.setValue(500)
        self._spn_hw_dt.valueChanged.connect(self._refresh_diagram_badges)

        g.addWidget(QLabel("PWM 载波频率:"), 0, 0)
        g.addWidget(self._spn_pwm_hz, 0, 1)

        freq_row = QHBoxLayout()
        freq_row.setSpacing(6)
        for khz in (10, 15, 20, 25, 30):
            b = QPushButton(f"{khz} kHz")
            b.clicked.connect(lambda _=False, hz=khz * 1000: self._spn_pwm_hz.setValue(hz))
            freq_row.addWidget(b)
        freq_row.addStretch(1)
        g.addLayout(freq_row, 0, 2, 1, 4)

        g.addWidget(QLabel("硬件死区时间:"), 1, 0)
        g.addWidget(self._spn_hw_dt, 1, 1)

        dt_row = QHBoxLayout()
        dt_row.setSpacing(6)
        for ns in (150, 300, 500, 800, 1000):
            b = QPushButton(f"{ns} ns")
            b.clicked.connect(lambda _=False, v=ns: self._spn_hw_dt.setValue(v))
            dt_row.addWidget(b)
        dt_row.addStretch(1)
        g.addLayout(dt_row, 1, 2, 1, 4)

        lay.addLayout(g)

        row = QHBoxLayout()
        btn_apply_pwm = QPushButton("应用 PWM / 死区 (RAM)")
        btn_apply_pwm.setObjectName("PrimaryBtn")
        btn_apply_pwm.clicked.connect(self._apply_pwmcfg)
        btn_def_pwm = QPushButton("恢复默认 (20k / 500ns)")
        btn_def_pwm.clicked.connect(self._reset_pwmcfg)
        self._lbl_pwm_info = QLabel("当前硬件: 20000 Hz (TOP=5000) · 死区 500 ns · ADC 33.3 MHz")
        self._lbl_pwm_info.setProperty("class", "Pill")
        row.addWidget(btn_apply_pwm)
        row.addWidget(btn_def_pwm)
        row.addStretch(1)
        row.addWidget(self._lbl_pwm_info)
        lay.addLayout(row)
        return f

    # =========================================================================
    # Module 6: Motor Model + Safety Limits
    # =========================================================================
    def _build_motor_safety_section(self) -> QWidget:
        wrap = QWidget()
        grid = QGridLayout(wrap)
        grid.setContentsMargins(0, 0, 0, 0)
        grid.setSpacing(12)
        grid.addWidget(self._build_motor_card(), 0, 0)
        grid.addWidget(self._build_safety_limit_card(), 0, 1)
        return wrap

    def _build_motor_card(self) -> QFrame:
        f, lay = self._card(
            "电机本体参数模型",
            "配置电机极对数 PP、相电阻 Rs、相电感 Ls 与永磁磁链 Flux，或使用一键自动辨识",
        )
        g = QGridLayout()
        g.setHorizontalSpacing(10)
        g.setVerticalSpacing(8)

        self._spn_pp = QSpinBox()
        self._spn_pp.setRange(1, 64)
        self._spn_pp.setValue(7)
        self._spn_pp.valueChanged.connect(self._refresh_diagram_badges)

        self._spn_rs = QDoubleSpinBox()
        self._spn_rs.setRange(0.02, 200.0)
        self._spn_rs.setDecimals(3)
        self._spn_rs.setSuffix(" Ω")
        self._spn_rs.setValue(7.80)

        self._spn_ls = QDoubleSpinBox()
        self._spn_ls.setRange(0.005, 500.0)
        self._spn_ls.setDecimals(3)
        self._spn_ls.setSuffix(" mH")
        self._spn_ls.setValue(4.25)

        self._spn_flux = QDoubleSpinBox()
        self._spn_flux.setRange(0.1, 500.0)
        self._spn_flux.setDecimals(3)
        self._spn_flux.setSuffix(" mWb")
        self._spn_flux.setValue(5.50)
        self._spn_flux.valueChanged.connect(self._update_flux_gamma_hint)

        g.addWidget(QLabel("极对数 PP:"), 0, 0)
        g.addWidget(self._spn_pp, 0, 1)
        g.addWidget(QLabel("相电阻 Rs:"), 0, 2)
        g.addWidget(self._spn_rs, 0, 3)
        g.addWidget(QLabel("相电感 Ls:"), 1, 0)
        g.addWidget(self._spn_ls, 1, 1)
        g.addWidget(QLabel("磁链 Flux:"), 1, 2)
        g.addWidget(self._spn_flux, 1, 3)
        lay.addLayout(g)

        row = QHBoxLayout()
        btn_motor = QPushButton("应用电机模型")
        btn_motor.clicked.connect(self._apply_motor)
        btn_autoid = QPushButton("🔍 自动辨识电机")
        btn_autoid.setObjectName("PrimaryBtn")
        btn_autoid.setToolTip("一键全自动/静止辨识陌生电机的 Rs、Ls、极对数 PP、磁链 Flux 与推荐控制参数")
        btn_autoid.clicked.connect(self._open_motor_id_wizard)
        row.addWidget(btn_motor)
        row.addWidget(btn_autoid)
        row.addStretch(1)
        lay.addLayout(row)
        return f

    def _build_safety_limit_card(self) -> QFrame:
        f, lay = self._card(
            "安全保护与运行限幅",
            "软件电流/电压矢量边界、过流保护 OCP、软限速、ALIGN 校准电流与高功率模式解锁",
        )
        g = QGridLayout()
        g.setHorizontalSpacing(10)
        g.setVerticalSpacing(8)

        self._spn_ilim = QDoubleSpinBox()
        self._spn_ilim.setRange(0.05, 2.00)
        self._spn_ilim.setDecimals(2)
        self._spn_ilim.setSingleStep(0.05)
        self._spn_ilim.setSuffix(" A")
        self._spn_ilim.setValue(0.50)
        self._spn_ilim.valueChanged.connect(self._refresh_diagram_badges)

        self._spn_vlim = QDoubleSpinBox()
        self._spn_vlim.setRange(1.0, 12.0)
        self._spn_vlim.setDecimals(1)
        self._spn_vlim.setSuffix(" V")
        self._spn_vlim.setValue(10.0)

        self._spn_ocp = QSpinBox()
        self._spn_ocp.setRange(300, 3500)
        self._spn_ocp.setSingleStep(100)
        self._spn_ocp.setSuffix(" mA")
        self._spn_ocp.setValue(1500)

        self._spn_maxrpm = QSpinBox()
        self._spn_maxrpm.setRange(0, 60000)
        self._spn_maxrpm.setSingleStep(100)
        self._spn_maxrpm.setSuffix(" RPM")
        self._spn_maxrpm.setSpecialValueText("不限速 (0)")
        self._spn_maxrpm.setValue(0)
        self._spn_maxrpm.setToolTip(
            "0 = 不限速（关闭软件转速限幅与超速保护，仅由母线电压/Vlim 决定极速）；"
            "填入 60..60000 可开启软限速"
        )

        self._spn_cala = QDoubleSpinBox()
        self._spn_cala.setRange(0.15, 0.80)
        self._spn_cala.setDecimals(2)
        self._spn_cala.setSingleStep(0.05)
        self._spn_cala.setSuffix(" A")
        self._spn_cala.setValue(0.35)

        g.addWidget(QLabel("运行 Iq 限幅:"), 0, 0)
        g.addWidget(self._spn_ilim, 0, 1)
        g.addWidget(QLabel("电压矢量限幅:"), 0, 2)
        g.addWidget(self._spn_vlim, 0, 3)
        g.addWidget(QLabel("过流保护 OCP:"), 1, 0)
        g.addWidget(self._spn_ocp, 1, 1)
        g.addWidget(QLabel("最大转速 (0=不限):"), 1, 2)
        g.addWidget(self._spn_maxrpm, 1, 3)
        g.addWidget(QLabel("ALIGN 校准电流:"), 2, 0)
        g.addWidget(self._spn_cala, 2, 1)
        lay.addLayout(g)

        row = QHBoxLayout()
        btn_l = QPushButton("应用安全限幅")
        btn_l.setObjectName("PrimaryBtn")
        btn_l.clicked.connect(self._apply_limits)
        row.addWidget(btn_l)

        self._btn_hp_card = QPushButton("⚡ 解锁高功率模式")
        self._btn_hp_card.setObjectName("HpBtnOff")
        self._btn_hp_card.setToolTip("弹出安全边界确认对话框，解锁至 Iq≤7.0A / OCP≤7800mA / 单轴135W / 95°C停机")
        if self._on_toggle_hp is not None:
            self._btn_hp_card.clicked.connect(self._on_toggle_hp)
        row.addWidget(self._btn_hp_card)
        row.addStretch(1)
        lay.addLayout(row)

        self._lbl_env_detail = QLabel(
            "当前包络 [标准]: Iq≤2.00A · OCP≤3500mA · 功率≤45W/轴(净75W) · Vbus≤28.0V · 过温 85.0°C"
        )
        self._lbl_env_detail.setProperty("class", "Muted")
        self._lbl_env_detail.setWordWrap(True)
        lay.addWidget(self._lbl_env_detail)
        return f

    # =========================================================================
    # Two-Level Feedback & Diagram Visibility Logic
    # =========================================================================
    def _current_sensor_token(self) -> str:
        data = self._cmb_sensor.currentData()
        return str(data) if data else "AS5600"

    def _category_for_token(self, token: str) -> str:
        if token in _SENSORED_TOKENS or any(tok == token for _, tok, _ in self._sensored_items):
            return "SENSORED"
        if token in _SENSORLESS_TOKENS or any(tok == token for _, tok, _ in self._sensorless_items):
            return "SENSORLESS"
        return "SENSORLESS"

    def _populate_sensor_combo(self, category: str, preferred_token: Optional[str] = None) -> None:
        self._suppress_fb_signals = True
        try:
            self._fb_category = category
            self._btn_fb_sensored.setChecked(category == "SENSORED")
            self._btn_fb_sensorless.setChecked(category == "SENSORLESS")
            self._lbl_fb_sub.setText("2. 编码器类型:" if category == "SENSORED" else "2. 无感观测器:")

            items = self._sensored_items if category == "SENSORED" else self._sensorless_items
            self._cmb_sensor.clear()
            for label, tok, _short in items:
                self._cmb_sensor.addItem(label, tok)

            if preferred_token:
                idx = self._cmb_sensor.findData(preferred_token)
                if idx >= 0:
                    self._cmb_sensor.setCurrentIndex(idx)
        finally:
            self._suppress_fb_signals = False

    def _on_fb_category_clicked(self, category: str) -> None:
        if category == self._fb_category:
            return
        self._populate_sensor_combo(category)
        self._sync_visibility()
        self._refresh_diagram_badges()

    def _on_sensor_changed(self) -> None:
        if self._suppress_fb_signals:
            return
        self._sync_visibility()
        self._refresh_diagram_badges()

    def _on_diagram_module_selected(self, key: str) -> None:
        self._active_module = key
        if self._show_all_modules:
            # Clicking a block in All-View switches cleanly into Focus View for that block
            self._show_all_modules = False
            self._btn_view_focus.setChecked(True)
            self._btn_view_all.setChecked(False)
        self._sync_visibility()

    def _set_view_mode(self, show_all: bool) -> None:
        self._show_all_modules = show_all
        self._sync_visibility()

    def _sync_visibility(self) -> None:
        # 1. Top-level FOC module visibility
        for key, widget in self._module_sections.items():
            widget.setVisible(self._show_all_modules or (key == self._active_module))

        # 2. Strict context-aware observer/encoder card visibility inside Feedback section
        token = self._current_sensor_token()
        is_sensored = self._fb_category == "SENSORED"
        is_custom = token not in _BUILTIN_TOKENS

        self._card_enc_obs.setVisible(is_sensored)
        self._row_abz_widget.setVisible(is_sensored and (token == "ABZ"))
        self._card_smo.setVisible((not is_sensored) and (token == "SENSORLESS"))
        self._card_flux.setVisible((not is_sensored) and (token == "FLUX"))
        self._card_sixstep.setVisible((not is_sensored) and (token == "SIXSTEP"))
        self._card_user_fb.setVisible(is_custom)

        # 3. Clear architectural hint explaining the active feedback/observer pipeline
        if is_sensored:
            if token == "ABZ":
                hint = "有感架构 · 硬件 32-bit ABZ 编码器直读（20 kHz 零延时采样）+ Luenberger PLL 速度估算"
            elif token == "SPI":
                hint = "有感架构 · SPI0 14-bit 磁编码器（MT6701 / AS5048A）+ Luenberger PLL 观测器"
            elif token == "AS5600":
                hint = "有感架构 · I2C 12-bit AS5600 磁编码器 + Luenberger PLL 观测器与采样延时补偿"
            else:
                hint = f"有感架构 · 自定义有感反馈源 ({token}) + Luenberger PLL 观测器"
        else:
            if token == "SENSORLESS":
                hint = "无感观测器架构 · 滑模反电动势观测器 (SMO) + 正交锁相环估算转子角度与转速，无需编码器"
            elif token == "FLUX":
                hint = "无感观测器架构 · VESC Ortega 非线性磁链观测器 + 双向角度 PLL（零滤波相移，更低切入转速）"
            elif token == "SIXSTEP":
                hint = (
                    "无感观测器 + 六步换相架构 · 依然使用无感精确径向虚拟磁链观测器估算转子位置（无需霍尔），"
                    "闭环段采用 180° 六边形过调制 / 方波换相直驱冲极速"
                )
            else:
                hint = f"无感观测器架构 · 自定义无感观测器插件 ({token})，通过 FBPARAM 调节内部参数"
        self._lbl_fb_arch_hint.setText(hint)

        self._update_flux_gamma_hint()

    def _refresh_diagram_badges(self) -> None:
        if not hasattr(self, "_foc_diagram"):
            return
        # Position
        self._foc_diagram.set_badge("pos", f"PD · Kp={self._spn_poskp.value():.1f}")
        # Speed
        algo = str(self._cmb_spd_algo.currentData() or "PI")
        self._foc_diagram.set_badge("spd", f"{algo} · {self._spn_accel.value():.0f}/s")
        # Current
        if self._cmb_curmode.currentData() == "PI":
            self._foc_diagram.set_badge("cur", f"PI · Kp={self._spn_curkp.value():.2f}")
        else:
            self._foc_diagram.set_badge("cur", f"IMC · {self._spn_curbw.value():.0f}Hz")
        # PWM
        khz = self._spn_pwm_hz.value() / 1000.0
        hp_tag = "🔥 " if self._hp_mode else ""
        self._foc_diagram.set_badge("pwm", f"{hp_tag}{khz:g}kHz · {self._spn_hw_dt.value()}ns")
        # Motor & Safety
        self._foc_diagram.set_badge("motor", f"{self._spn_pp.value()}PP · Iq≤{self._spn_ilim.value():.2f}A")
        # Feedback & Observer
        tok = self._current_sensor_token()
        if self._fb_category == "SENSORED":
            short = next((s for _, t, s in self._sensored_items if t == tok), tok)
            if tok == "ABZ":
                short = f"ABZ {self._spn_abz_cpr.value()}"
            self._foc_diagram.set_badge("fb", f"有感 · {short}", accent=M1_CYAN)
        else:
            short = next((s for _, t, s in self._sensorless_items if t == tok), tok)
            if tok == "SIXSTEP":
                m = "六边形过调制" if int(self._cmb_ss_mod.currentData() or 0) == 1 else "纯180°方波"
                short = f"六步({m} · 磁链观测)"
            self._foc_diagram.set_badge("fb", f"无感 · {short}", accent=M2_AMBER)

    def _update_flux_gamma_hint(self) -> None:
        if not hasattr(self, "_lbl_flux_gamma") or not hasattr(self, "_spn_flux_g") or not hasattr(self, "_spn_flux"):
            return
        lam_wb = max(self._spn_flux.value() * 1e-3, 1e-4)
        g = self._spn_flux_g.value()
        slow = self._spn_flux_slow.value()
        gamma_vesc = (2000.0 * g) / (lam_wb * lam_wb)
        self._lbl_flux_gamma.setText(
            f"VESC 等效 γ = {gamma_vesc:.2e} · 径向极点 {1000.0 * g:.0f} rad/s · 低速下限 {slow * 100.0:.0f}%"
        )

    # =========================================================================
    # Commands & Envelope Handling
    # =========================================================================
    def _read_all_ram(self) -> None:
        self._send("BOARD")
        self._send("HPMODE")
        self._send("FBSOURCES")
        self._send("PARAMS ALL")
        self._send("PWMCFG")

    def set_hp_mode_visual(self, enabled: bool) -> None:
        self._hp_mode = bool(enabled)
        if self._hp_mode:
            self._btn_hp_card.setText("🔥 关闭高功率模式（回标准）")
            self._btn_hp_card.setObjectName("HpBtnOn")
        else:
            self._btn_hp_card.setText("⚡ 解锁高功率模式")
            self._btn_hp_card.setObjectName("HpBtnOff")
        self._btn_hp_card.style().unpolish(self._btn_hp_card)
        self._btn_hp_card.style().polish(self._btn_hp_card)
        self._refresh_envelope_labels()
        self._refresh_diagram_badges()

    def _refresh_envelope_labels(self) -> None:
        self._spn_ilim.setMaximum(self._hard_iq_a)
        self._spn_vlim.setMaximum(self._hard_v_v)
        self._spn_ocp.setMaximum(self._hard_ocp_ma)
        self._spn_cala.setMaximum(self._hard_cal_a)
        self._spn_smo_i.setMaximum(self._hard_cal_a)
        self._spn_flux_i.setMaximum(self._hard_cal_a)
        self._spn_ss_i.setMaximum(self._hard_cal_a)
        tag = "🔥 高功率" if self._hp_mode else "标准"
        self._lbl_hard.setText(
            f"[{tag}] Iq≤{self._hard_iq_a:.2f}A · OCP≤{self._hard_ocp_ma}mA · "
            f"P≤{self._p_axis_w:.0f}W/{self._p_total_w:.0f}W · T≤{self._t_trip_c:.0f}°C"
        )
        cls = "PillHpOn" if self._hp_mode else "Pill"
        if self._lbl_hard.property("class") != cls:
            self._lbl_hard.setProperty("class", cls)
            self._lbl_hard.style().unpolish(self._lbl_hard)
            self._lbl_hard.style().polish(self._lbl_hard)
        derate_txt = f"{self._t_derate_c:.0f}°C软降额 / " if self._hp_mode else ""
        self._lbl_env_detail.setText(
            f"当前包络 [{tag}]: Iq≤{self._hard_iq_a:.2f}A · Vdq≤{self._hard_v_v:.1f}V · "
            f"OCP≤{self._hard_ocp_ma}mA · 功率≤{self._p_axis_w:.0f}W/轴(净{self._p_total_w:.0f}W) · "
            f"Vbus≤{self._vbus_max_v:.1f}V · {derate_txt}{self._t_trip_c:.0f}°C硬停机"
        )

    def _apply_envelope_kv(self, kv: Dict[str, str]) -> None:
        try:
            if "en" in kv:
                self._hp_mode = kv["en"] == "1"
            elif "hp" in kv:
                self._hp_mode = kv["hp"] == "1"
            if "hard_iq" in kv:
                self._hard_iq_a = float(kv["hard_iq"].rstrip("A"))
            if "hard_v" in kv:
                self._hard_v_v = float(kv["hard_v"].rstrip("V"))
            if "hard_ocp" in kv:
                self._hard_ocp_ma = int(kv["hard_ocp"].rstrip("mA"))
            if "hard_cal" in kv:
                self._hard_cal_a = float(kv["hard_cal"].rstrip("A"))
            if "vbus_max" in kv:
                self._vbus_max_v = float(kv["vbus_max"].rstrip("V"))
            if "t_derate" in kv:
                self._t_derate_c = float(kv["t_derate"].rstrip("C"))
            if "t_trip" in kv:
                self._t_trip_c = float(kv["t_trip"].rstrip("C"))
            if "p_axis" in kv:
                self._p_axis_w = float(kv["p_axis"].rstrip("W"))
            if "p_total" in kv:
                self._p_total_w = float(kv["p_total"].rstrip("W"))
            self.set_hp_mode_visual(self._hp_mode)
        except ValueError:
            pass

    def _apply_pwmcfg(self) -> None:
        self._send(f"PWMCFG {self._spn_pwm_hz.value()} {self._spn_hw_dt.value()}")
        self._send("VERSION")

    def _reset_pwmcfg(self) -> None:
        self._spn_pwm_hz.setValue(20000)
        self._spn_hw_dt.setValue(500)
        self._apply_pwmcfg()

    def _apply_motor(self) -> None:
        ax = self._axis_token()
        self._send(
            f"MOTOR {ax} {self._spn_pp.value()} {self._spn_rs.value():.3f} "
            f"{self._spn_ls.value():.3f} {self._spn_flux.value():.3f}"
        )

    def _apply_sensor(self) -> None:
        ax = self._axis_token()
        self._send(f"SENSOR {ax} {self._current_sensor_token()}")
        self._send("PARAMS ALL")

    def _apply_smo(self) -> None:
        ax = self._axis_token()
        self._send(
            f"SMO {ax} {self._spn_smo_g.value():.1f} {self._spn_smo_i.value():.2f} "
            f"{self._spn_smo_rpm.value():.0f} {self._spn_smo_pll.value():.0f}"
        )

    def _apply_flux_obs(self) -> None:
        ax = self._axis_token()
        self._send(
            f"FLUX {ax} {self._spn_flux_g.value():.2f} {self._spn_flux_i.value():.2f} "
            f"{self._spn_flux_rpm.value():.0f} {self._spn_flux_pll.value():.0f} {self._spn_flux_slow.value():.2f}"
        )
        self._send("PARAMS ALL")

    def _apply_sixstep(self) -> None:
        ax = self._axis_token()
        mod = int(self._cmb_ss_mod.currentData() or 0)
        self._send(
            f"SIXSTEP {ax} {self._spn_ss_g.value():.2f} {self._spn_ss_i.value():.2f} "
            f"{self._spn_ss_rpm.value():.0f} {self._spn_ss_adv.value():.1f} "
            f"{mod} {self._spn_ss_ramp.value()} {self._spn_ss_pll.value():.0f} {self._spn_ss_spd.value():.2f}"
        )
        self._send("PARAMS ALL")

    def _apply_abz(self) -> None:
        ax = self._axis_token()
        self._send(f"ABZ {ax} {self._spn_abz_cpr.value()}")

    def _apply_current(self) -> None:
        ax = self._axis_token()
        if self._cmb_curmode.currentData() == "PI":
            self._send(f"TUNE {ax} CURPI {self._spn_curkp.value():.4f} {self._spn_curki.value():.1f}")
        else:
            self._send(f"TUNE {ax} CUR {self._spn_curbw.value():.1f}")
        self._send(f"TUNE {ax} FF {1 if self._chk_ff.isChecked() else 0}")

    def _apply_speed(self) -> None:
        ax = self._axis_token()
        self._send(
            f"TUNE {ax} SPD {self._spn_spdkp.value():.5f} {self._spn_spdki.value():.4f} {self._spn_accel.value():.0f}"
        )

    def _apply_pos(self) -> None:
        ax = self._axis_token()
        self._send(
            f"TUNE {ax} POS {self._spn_poskp.value():.2f} {self._spn_poskd.value():.4f} {self._spn_posmax.value():.1f}"
        )

    def _apply_obs(self) -> None:
        ax = self._axis_token()
        self._send(
            f"TUNE {ax} OBS {self._spn_pllbw.value():.1f} {self._spn_lpf.value():.1f} {self._spn_lag.value():.0f}"
        )

    def _apply_limits(self) -> None:
        ax = self._axis_token()
        mr = self._spn_maxrpm.value()
        if 0 < mr < 60:
            mr = 60
            self._spn_maxrpm.setValue(60)
        self._send(
            f"LIMIT {ax} {self._spn_ilim.value():.2f} {self._spn_vlim.value():.1f} "
            f"{self._spn_ocp.value()} {self._spn_cala.value():.2f} {mr}"
        )
        self._send("PARAMS ALL")

    def _apply_all(self) -> None:
        self._apply_current()
        self._apply_speed()
        self._apply_pos()
        tok = self._current_sensor_token()
        if self._fb_category == "SENSORED":
            self._apply_obs()
            if tok == "ABZ":
                self._apply_abz()
        elif tok == "SENSORLESS":
            self._apply_smo()
        elif tok == "FLUX":
            self._apply_flux_obs()
        elif tok == "SIXSTEP":
            self._apply_sixstep()
        self._apply_limits()
        self._send("PARAMS ALL")

    def _open_motor_id_wizard(self) -> None:
        idx = self._cmb_axis.currentIndex()
        if idx == 2:
            QMessageBox.information(
                self,
                "请选择单轴辨识",
                "自动辨识每次仅针对单路电机执行（保护限流电源与排查单轴参数）。\n"
                "请在左上角「目标轴」选择 M1 或 M2 后再启动自动辨识。",
            )
            return
        axis = 1 if idx == 0 else 2
        sensor = self._current_sensor_token()
        cur_params = {
            "pp": float(self._spn_pp.value()),
            "rs": float(self._spn_rs.value()),
            "ls_mh": float(self._spn_ls.value()),
            "flux_mwb": float(self._spn_flux.value()),
            "curbw": float(self._spn_curbw.value()),
            "smo_g": float(self._spn_smo_g.value()),
            "smo_rpm": float(self._spn_smo_rpm.value()),
            "flux_g": float(self._spn_flux_g.value()),
            "flux_rpm": float(self._spn_flux_rpm.value()),
        }
        max_itest = min(self._hard_iq_a * 0.90, max(self._spn_ocp.value() * 0.00055, 0.25))
        dlg = MotorIdDialog(axis, sensor, cur_params, max_itest, self._send, self)
        self._id_dialog = dlg
        try:
            dlg.exec()
        finally:
            self._id_dialog = None

    def _restore_defaults(self) -> None:
        self._send(f"DEFAULTS {self._axis_token()}")
        self._send("PARAMS ALL")
        self._send("PWMCFG")

    def _register_custom_source(self, name: str, kind: str, fb_id: int) -> None:
        if not name or name in _BUILTIN_TOKENS:
            return
        target_list = self._sensored_items if kind == "ENCODER" else self._sensorless_items
        if any(tok == name for _, tok, _ in target_list):
            return
        tag = "自定义有感" if kind == "ENCODER" else "自定义无感观测器"
        label = f"{name} — {tag} (ID={fb_id})" if fb_id >= 0 else f"{name} — {tag}"
        target_list.append((label, name, name))
        # Refresh dropdown immediately if currently viewing that category
        if (kind == "ENCODER" and self._fb_category == "SENSORED") or (
            kind != "ENCODER" and self._fb_category == "SENSORLESS"
        ):
            cur = self._current_sensor_token()
            self._populate_sensor_combo(self._fb_category, preferred_token=cur)

    def _select_sensor_from_firmware(self, sname: str) -> None:
        if not sname:
            return
        cat = self._category_for_token(sname)
        # Unknown runtime plugin token that arrived before FBSOURCES: register safely under Sensorless
        if not any(tok == sname for _, tok, _ in (self._sensored_items + self._sensorless_items)):
            self._register_custom_source(sname, "SENSORLESS", -1)
            cat = "SENSORLESS"
        self._populate_sensor_combo(cat, preferred_token=sname)
        self._sync_visibility()

    def handle_ascii_line(self, line: str) -> None:
        if self._id_dialog is not None:
            self._id_dialog.handle_ascii_line(line)
        if line.startswith("PWMCFG ") or line.startswith("OK PWMCFG "):
            kv = _parse_kv(line)
            try:
                if "min_hz" in kv and "max_hz" in kv:
                    self._spn_pwm_hz.setRange(int(kv["min_hz"]), int(kv["max_hz"]))
                if "min_dt" in kv and "max_dt" in kv:
                    self._spn_hw_dt.setRange(int(kv["min_dt"]), int(kv["max_dt"]))
                hz = int(kv.get("pwm_hz", str(self._spn_pwm_hz.value())))
                dt = int(kv.get("dt_ns", str(self._spn_hw_dt.value())))
                dt_act = int(kv.get("dt_act_ns", str(dt)))
                top = int(kv.get("top", "5000"))
                adc = kv.get("adc_mhz", "33.3")
                self._spn_pwm_hz.setValue(hz)
                self._spn_hw_dt.setValue(dt)
                dt_txt = f"{dt_act} ns" if dt_act == dt else f"{dt}→{dt_act} ns"
                self._lbl_pwm_info.setText(
                    f"当前硬件: {hz} Hz (TOP={top}) · 死区 {dt_txt} · ADC {adc} MHz"
                )
                self._refresh_diagram_badges()
            except ValueError:
                pass
            return
        if line.startswith("FBSOURCE "):
            kv = _parse_kv(line)
            name = kv.get("name", "")
            kind = kv.get("kind", "SENSORLESS")
            hw_ok = kv.get("hw_ok", "1")
            try:
                fb_id = int(kv.get("id", "-1"))
            except ValueError:
                fb_id = -1
            if fb_id >= 6 and hw_ok == "1" and name:
                self._register_custom_source(name, kind, fb_id)
            return
        if line.startswith("FBPARAM "):
            self._lbl_user_fb_info.setText(line.strip())
            return
        if line.startswith("HPMODE ") or line.startswith("OK HPMODE "):
            self._apply_envelope_kv(_parse_kv(line))
            return
        if line.startswith("BOARD "):
            kv = _parse_kv(line)
            if "hard_iq" in kv:
                self._apply_envelope_kv(kv)
        elif line.startswith("PARAMS "):
            parts = line.split()
            if len(parts) < 3:
                return
            target_ax = "M2" if self._cmb_axis.currentIndex() == 1 else "M1"
            if parts[1] != target_ax:
                return
            kv = _parse_kv(line)
            try:
                if "sensor" in kv:
                    self._select_sensor_from_firmware(kv["sensor"])
                if "pp" in kv:
                    self._spn_pp.setValue(int(kv["pp"]))
                if "rs" in kv:
                    self._spn_rs.setValue(float(kv["rs"]))
                if "ls_mh" in kv:
                    self._spn_ls.setValue(float(kv["ls_mh"]))
                if "flux_mwb" in kv:
                    self._spn_flux.setValue(float(kv["flux_mwb"]))
                if "curmode" in kv:
                    self._cmb_curmode.setCurrentIndex(1 if kv["curmode"] == "PI" else 0)
                if "curbw" in kv:
                    self._spn_curbw.setValue(float(kv["curbw"]))
                if "curkp" in kv:
                    self._spn_curkp.setValue(float(kv["curkp"]))
                if "curki" in kv:
                    self._spn_curki.setValue(float(kv["curki"]))
                if "spdkp" in kv:
                    self._spn_spdkp.setValue(float(kv["spdkp"]))
                if "spdki" in kv:
                    self._spn_spdki.setValue(float(kv["spdki"]))
                if "poskp" in kv:
                    self._spn_poskp.setValue(float(kv["poskp"]))
                if "poskd" in kv:
                    self._spn_poskd.setValue(float(kv["poskd"]))
                if "posmax" in kv:
                    self._spn_posmax.setValue(float(kv["posmax"]))
                if "accel" in kv:
                    self._spn_accel.setValue(float(kv["accel"]))
                if "pllbw" in kv:
                    self._spn_pllbw.setValue(float(kv["pllbw"]))
                if "lpf" in kv:
                    self._spn_lpf.setValue(float(kv["lpf"]))
                if "lag" in kv:
                    self._spn_lag.setValue(float(kv["lag"]))
                if "ilim" in kv:
                    self._spn_ilim.setValue(float(kv["ilim"]))
                if "vlim" in kv:
                    self._spn_vlim.setValue(float(kv["vlim"]))
                if "ocp" in kv:
                    self._spn_ocp.setValue(int(kv["ocp"]))
                if "calA" in kv:
                    self._spn_cala.setValue(float(kv["calA"]))
                if "maxrpm" in kv:
                    self._spn_maxrpm.setValue(int(kv["maxrpm"]))
                if "ff" in kv:
                    self._chk_ff.setChecked(kv["ff"] != "0")
                if "smo_g" in kv:
                    self._spn_smo_g.setValue(float(kv["smo_g"]))
                if "smo_i" in kv:
                    self._spn_smo_i.setValue(float(kv["smo_i"]))
                if "smo_rpm" in kv:
                    self._spn_smo_rpm.setValue(float(kv["smo_rpm"]))
                if "smo_pll" in kv:
                    self._spn_smo_pll.setValue(float(kv["smo_pll"]))
                if "flux_g" in kv:
                    self._spn_flux_g.setValue(float(kv["flux_g"]))
                if "flux_i" in kv:
                    self._spn_flux_i.setValue(float(kv["flux_i"]))
                if "flux_rpm" in kv:
                    self._spn_flux_rpm.setValue(float(kv["flux_rpm"]))
                if "flux_pll" in kv:
                    self._spn_flux_pll.setValue(float(kv["flux_pll"]))
                if "flux_slow" in kv:
                    self._spn_flux_slow.setValue(float(kv["flux_slow"]))
                if "ss_g" in kv:
                    self._spn_ss_g.setValue(float(kv["ss_g"]))
                if "ss_i" in kv:
                    self._spn_ss_i.setValue(float(kv["ss_i"]))
                if "ss_rpm" in kv:
                    self._spn_ss_rpm.setValue(float(kv["ss_rpm"]))
                if "ss_adv" in kv:
                    self._spn_ss_adv.setValue(float(kv["ss_adv"]))
                if "ss_mod" in kv:
                    self._cmb_ss_mod.setCurrentIndex(1 if int(kv["ss_mod"]) != 0 else 0)
                if "ss_ramp" in kv:
                    self._spn_ss_ramp.setValue(int(kv["ss_ramp"]))
                if "ss_pll" in kv:
                    self._spn_ss_pll.setValue(float(kv["ss_pll"]))
                if "ss_spd" in kv:
                    self._spn_ss_spd.setValue(float(kv["ss_spd"]))
                if "abz_cpr" in kv:
                    self._spn_abz_cpr.setValue(int(kv["abz_cpr"]))
                self._update_flux_gamma_hint()
                self._refresh_diagram_badges()
            except ValueError:
                pass
