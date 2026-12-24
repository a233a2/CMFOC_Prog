"""Tuning & Motor Config Tab — Sensored/Sensorless config, Current/Speed/Position loops & limits."""

from __future__ import annotations

import re
from typing import Callable, Dict, Optional

from PySide6.QtWidgets import (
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

from ..widgets.motor_id_dialog import MotorIdDialog


def _parse_kv(line: str) -> Dict[str, str]:
    return dict(re.findall(r"([A-Za-z0-9_]+)=([^\s]+)", line))


class TuningTab(QWidget):
    """Per-axis Motor Model, Feedback Source, Cascaded PID Tuning, Observer & Safety Limits."""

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
        self._build_ui()

    def _build_ui(self) -> None:
        outer = QVBoxLayout(self)
        outer.setContentsMargins(10, 10, 10, 10)
        outer.setSpacing(10)

        # Top action bar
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

        # Scrollable cleanly grouped card grid (7 single-responsibility cards)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        content = QWidget()
        grid = QGridLayout(content)
        grid.setSpacing(12)
        grid.setContentsMargins(2, 2, 2, 2)

        grid.addWidget(self._build_motor_card(), 0, 0)
        grid.addWidget(self._build_current_card(), 0, 1)
        grid.addWidget(self._build_speed_pos_card(), 1, 0)
        grid.addWidget(self._build_safety_limit_card(), 1, 1)
        grid.addWidget(self._build_encoder_observer_card(), 2, 0)
        grid.addWidget(self._build_smo_card(), 2, 1)
        grid.addWidget(self._build_flux_obs_card(), 3, 0, 1, 2)
        grid.addWidget(self._build_sixstep_card(), 4, 0, 1, 2)
        grid.addWidget(self._build_pwm_hw_card(), 5, 0, 1, 2)
        grid.setRowStretch(6, 1)

        scroll.setWidget(content)
        outer.addWidget(scroll, 1)

    def _axis_token(self) -> str:
        idx = self._cmb_axis.currentIndex()
        return "1" if idx == 0 else ("2" if idx == 1 else "ALL")

    def _card(self, title: str, subtitle: str) -> tuple[QFrame, QVBoxLayout]:
        f = QFrame()
        f.setProperty("class", "Card")
        v = QVBoxLayout(f)
        v.setContentsMargins(14, 12, 14, 12)
        v.setSpacing(8)
        t = QLabel(title)
        t.setProperty("class", "SectionTitle")
        s = QLabel(subtitle)
        s.setProperty("class", "Muted")
        v.addWidget(t)
        v.addWidget(s)
        return f, v

    def _build_motor_card(self) -> QFrame:
        f, lay = self._card(
            "1. 电机模型与编码器反馈源",
            "配置电机本体参数、反馈源类型及 ABZ 编码器线数（切换反馈源需停机）",
        )
        g = QGridLayout()
        g.setHorizontalSpacing(10)
        g.setVerticalSpacing(8)

        self._cmb_sensor = QComboBox()
        self._cmb_sensor.addItem("AS5600 (I2C 12-bit 磁编码器 · 3.0/3.1)", "AS5600")
        self._cmb_sensor.addItem("无感 SMO 滑模观测器 + PLL (双向自启动)", "SENSORLESS")
        self._cmb_sensor.addItem("无感非线性磁链观测器 (VESC Ortega + PLL)", "FLUX")
        self._cmb_sensor.addItem("无感高速方波六步换相 (Six-Step + 六边形过调制)", "SIXSTEP")
        self._cmb_sensor.addItem("SPI0 14-bit 磁编码器 (MT6701 / AS5048A)", "SPI")
        self._cmb_sensor.addItem("ABZ 32-bit 硬件伺服编码器 (CMFOC 3.1)", "ABZ")
        self._cmb_sensor.currentIndexChanged.connect(self._update_sensor_hints)

        self._spn_abz_cpr = QSpinBox()
        self._spn_abz_cpr.setRange(64, 65536)
        self._spn_abz_cpr.setSingleStep(1000)
        self._spn_abz_cpr.setSuffix(" CPR")
        self._spn_abz_cpr.setValue(4000)
        self._spn_abz_cpr.setToolTip("4 倍频计数（如 2500 线伺服编码器填 10000 CPR），仅 ABZ 模式生效")

        self._spn_pp = QSpinBox()
        self._spn_pp.setRange(1, 64)
        self._spn_pp.setValue(7)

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

        self._lbl_abz_cpr = QLabel("ABZ 4× 计数:")
        g.addWidget(QLabel("反馈源:"), 0, 0)
        g.addWidget(self._cmb_sensor, 0, 1, 1, 3)
        g.addWidget(self._lbl_abz_cpr, 1, 0)
        g.addWidget(self._spn_abz_cpr, 1, 1)
        g.addWidget(QLabel("极对数 PP:"), 1, 2)
        g.addWidget(self._spn_pp, 1, 3)
        g.addWidget(QLabel("相电阻 Rs:"), 2, 0)
        g.addWidget(self._spn_rs, 2, 1)
        g.addWidget(QLabel("相电感 Ls:"), 2, 2)
        g.addWidget(self._spn_ls, 2, 3)
        g.addWidget(QLabel("磁链 Flux:"), 3, 0)
        g.addWidget(self._spn_flux, 3, 1)
        lay.addLayout(g)

        row = QHBoxLayout()
        btn_motor = QPushButton("应用电机模型")
        btn_motor.clicked.connect(self._apply_motor)
        btn_sensor = QPushButton("切换反馈源")
        btn_sensor.clicked.connect(self._apply_sensor)
        self._btn_abz = QPushButton("应用 ABZ CPR")
        self._btn_abz.clicked.connect(self._apply_abz)
        btn_autoid = QPushButton("🔍 自动辨识电机")
        btn_autoid.setObjectName("PrimaryBtn")
        btn_autoid.setToolTip("一键全自动/静止辨识陌生电机的 Rs、Ls、极对数 PP、磁链 Flux 与推荐控制参数")
        btn_autoid.clicked.connect(self._open_motor_id_wizard)
        row.addWidget(btn_motor)
        row.addWidget(btn_sensor)
        row.addWidget(self._btn_abz)
        row.addWidget(btn_autoid)
        row.addStretch(1)
        lay.addLayout(row)
        self._update_sensor_hints()
        return f

    def _update_sensor_hints(self) -> None:
        is_abz = (self._cmb_sensor.currentData() == "ABZ")
        self._lbl_abz_cpr.setStyleSheet("color: #22D3EE; font-weight: 700;" if is_abz else "")
        self._spn_abz_cpr.setEnabled(is_abz)
        self._btn_abz.setEnabled(is_abz)

    def _build_current_card(self) -> QFrame:
        f, lay = self._card("2. dq 电流环整定", "支持 IMC 按带宽自动整定或显式 Kp/Ki 手动整定（自动适配当前 PWM 频率）")
        g = QGridLayout()
        g.setHorizontalSpacing(10)
        g.setVerticalSpacing(8)

        self._cmb_curmode = QComboBox()
        self._cmb_curmode.addItem("IMC 模型带宽整定 (Kp=ωc·Ls, Ki=ωc·Rs)", "IMC")
        self._cmb_curmode.addItem("手动显式 PI 整定 (Kp / Ki)", "PI")

        self._spn_curbw = QDoubleSpinBox()
        self._spn_curbw.setRange(20.0, 1000.0)
        self._spn_curbw.setDecimals(1)
        self._spn_curbw.setSuffix(" Hz")
        self._spn_curbw.setValue(250.0)

        self._spn_curkp = QDoubleSpinBox()
        self._spn_curkp.setRange(0.01, 100.0)
        self._spn_curkp.setDecimals(4)
        self._spn_curkp.setSuffix(" V/A")
        self._spn_curkp.setValue(6.6759)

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
        btn.clicked.connect(self._apply_current)
        row.addWidget(btn)
        row.addStretch(1)
        lay.addLayout(row)
        return f

    def _build_speed_pos_card(self) -> QFrame:
        f, lay = self._card("3. 2 kHz 速度环 PI 与位置环 PD", "支持速度斜坡限制、位置误差比例与实测速度阻尼 D 项")
        g = QGridLayout()
        g.setHorizontalSpacing(10)
        g.setVerticalSpacing(8)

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

        self._spn_poskp = QDoubleSpinBox()
        self._spn_poskp.setRange(0.0, 500.0)
        self._spn_poskp.setDecimals(2)
        self._spn_poskp.setValue(12.0)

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

        g.addWidget(QLabel("速度 Kp (A·s/rad):"), 0, 0)
        g.addWidget(self._spn_spdkp, 0, 1)
        g.addWidget(QLabel("速度 Ki (A/rad):"), 0, 2)
        g.addWidget(self._spn_spdki, 0, 3)
        g.addWidget(QLabel("加速度斜坡:"), 1, 0)
        g.addWidget(self._spn_accel, 1, 1)
        g.addWidget(QLabel("位置 Kp (1/s):"), 2, 0)
        g.addWidget(self._spn_poskp, 2, 1)
        g.addWidget(QLabel("位置 Kd (阻尼):"), 2, 2)
        g.addWidget(self._spn_poskd, 2, 3)
        g.addWidget(QLabel("位置限速:"), 3, 0)
        g.addWidget(self._spn_posmax, 3, 1)
        lay.addLayout(g)

        row = QHBoxLayout()
        btn_s = QPushButton("应用速度环")
        btn_s.clicked.connect(self._apply_speed)
        btn_p = QPushButton("应用位置环")
        btn_p.clicked.connect(self._apply_pos)
        row.addWidget(btn_s)
        row.addWidget(btn_p)
        row.addStretch(1)
        lay.addLayout(row)
        return f

    def _build_safety_limit_card(self) -> QFrame:
        f, lay = self._card(
            "4. 安全保护与运行限幅",
            "软件电流/电压矢量边界、过流保护 OCP、软限速与 ALIGN 校准电流",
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

    def _build_encoder_observer_card(self) -> QFrame:
        f, lay = self._card(
            "5. 有感编码器观测器（Luenberger PLL）",
            "仅在有感编码器模式（AS5600 / SPI / ABZ）下生效：角度锁相带宽、速度滤波与采样延时补偿",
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

        row = QHBoxLayout()
        btn_o = QPushButton("应用有感观测器")
        btn_o.clicked.connect(self._apply_obs)
        row.addWidget(btn_o)
        row.addStretch(1)
        lay.addLayout(row)
        return f

    def _build_smo_card(self) -> QFrame:
        f, lay = self._card(
            "6. 无感 SMO 滑模观测器",
            "仅在无感 SMO 模式下生效：支持 SPEED / TORQUE 双向自动过零换向与 I/f 切入配置",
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
            "7. 无感非线性磁链观测器（VESC Ortega + PLL）",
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
        self._update_flux_gamma_hint()
        return f

    def _update_flux_gamma_hint(self) -> None:
        if not hasattr(self, "_lbl_flux_gamma") or not hasattr(self, "_spn_flux_g"):
            return
        lam_wb = max(self._spn_flux.value() * 1e-3, 1e-4)
        g = self._spn_flux_g.value()
        slow = self._spn_flux_slow.value()
        gamma_vesc = (2000.0 * g) / (lam_wb * lam_wb)
        self._lbl_flux_gamma.setText(
            f"VESC 等效 γ = {gamma_vesc:.2e} · 径向极点 {1000.0 * g:.0f} rad/s · 低速下限 {slow * 100.0:.0f}%"
        )

    def _build_sixstep_card(self) -> QFrame:
        f, lay = self._card(
            "8. 无感高速方波六步换相（Six-Step + 自动进角 + 六边形过调制）",
            "专为高速低阻低感无刷电机设计（如 X2212 / X2206）：精确径向虚拟磁链观测器 + 自动 Id=0 进角伺服 + 伏秒精确子拍六步换相 + 峰值电流软折返保护",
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

    def _build_pwm_hw_card(self) -> QFrame:
        f, lay = self._card(
            "9. PWM 载波频率 & 硬件死区配置（板级全局 · 需停机修改）",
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

        self._spn_hw_dt = QSpinBox()
        self._spn_hw_dt.setRange(100, 1500)
        self._spn_hw_dt.setSingleStep(10)
        self._spn_hw_dt.setSuffix(" ns")
        self._spn_hw_dt.setValue(500)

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
        for ns in (300, 500, 800, 1000):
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
        self._send(f"SENSOR {ax} {self._cmb_sensor.currentData()}")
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
        self._apply_obs()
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
        sensor = str(self._cmb_sensor.currentData() or "AS5600")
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
            if fb_id >= 6 and hw_ok == "1" and name and self._cmb_sensor.findData(name) < 0:
                tag = "无感" if kind == "SENSORLESS" else "有感"
                self._cmb_sensor.addItem(f"自定义反馈源: {name} ({tag} · ID={fb_id})", name)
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
                    sname = kv["sensor"]
                    idx = self._cmb_sensor.findData(sname)
                    if idx < 0 and sname:
                        self._cmb_sensor.addItem(f"自定义反馈源: {sname}", sname)
                        idx = self._cmb_sensor.findData(sname)
                    if idx >= 0:
                        self._cmb_sensor.setCurrentIndex(idx)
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
            except ValueError:
                pass
