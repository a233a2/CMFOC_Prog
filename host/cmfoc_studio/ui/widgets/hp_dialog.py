"""High-Power Mode Safety Confirmation Dialog for CMFOC Studio (v1.4.0)."""

from __future__ import annotations

from typing import Optional

from PySide6.QtCore import Qt
from PySide6.QtWidgets import (
    QCheckBox,
    QDialog,
    QFrame,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QPushButton,
    QTableWidget,
    QTableWidgetItem,
    QVBoxLayout,
    QWidget,
)


class HighPowerSafetyDialog(QDialog):
    """Explicit safety acknowledgement dialog before unlocking High-Power Mode (HPMODE 1)."""

    def __init__(self, hw_rev: Optional[str] = None, parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self._hw_rev = hw_rev or "CMFOC3.1"
        self.apply_recommended_limits = True

        self.setWindowTitle("⚡ 高功率模式安全确认 · High-Power Mode")
        self.setMinimumWidth(720)
        self.setModal(True)
        self._build_ui()

    def _build_ui(self) -> None:
        root = QVBoxLayout(self)
        root.setContentsMargins(18, 16, 18, 16)
        root.setSpacing(12)

        # Warning header banner
        banner = QFrame()
        banner.setStyleSheet(
            "QFrame { background-color: #3B1208; border: 1px solid #FB923C; border-radius: 9px; }"
        )
        b_lay = QVBoxLayout(banner)
        b_lay.setContentsMargins(14, 12, 14, 12)
        b_lay.setSpacing(4)

        lbl_t = QLabel(f"🔥 即将解锁【高功率模式 (High-Power Mode)】  ·  目标硬件：{self._hw_rev}")
        lbl_t.setStyleSheet("font-size: 15px; font-weight: 800; color: #FDBA74;")
        lbl_s = QLabel(
            "高功率模式将突破桌面 24V/1A 小电机保守限幅，按 CMFOC 3.1 硬件物理边界（INA181A1 采样线性区、"
            "28.5V 制动斩波、30V 硬件过压、F1 10A 保险丝及 DOD2606 结温）释放大功率与热稳定测试能力。"
            "掉电/复位冷启动将自动恢复标准安全模式。"
        )
        lbl_s.setWordWrap(True)
        lbl_s.setStyleSheet("font-size: 12px; color: #FED7AA;")
        b_lay.addWidget(lbl_t)
        b_lay.addWidget(lbl_s)
        root.addWidget(banner)

        # Limits comparison table
        lbl_tbl = QLabel("当前高功率模式保护上限与物理限制条件：")
        lbl_tbl.setProperty("class", "SectionTitle")
        root.addWidget(lbl_tbl)

        rows = [
            (
                "单轴电流 MAX (Iq)",
                "2.00 A",
                "7.00 A 峰值 (≈4.95 A rms)",
                "受 INA181A1 (±8.25 A ADC 满量程) 制约；若板载 U18/19/20 硬件 OCP 已贴，6.47 A 瞬态会触发 DRIVER_BKIN",
            ),
            (
                "软件过流 MAX (OCP)",
                "3500 mA",
                "7800 mA (逐周期)",
                "严卡在 8.25 A 采样削顶点下方，防止电流环失控爆管",
            ),
            (
                "功率 MAX (POWER)",
                "单轴 45 W / 净 75 W",
                "单轴 135 W / 净输入 225 W",
                "250 ms 持续触发 OVERPOWER；同板双对拖发电回馈自动抵消净输入，保护 F1 (10 A) 保险丝",
            ),
            (
                "温度 MAX (NTC)",
                "85.0 °C 硬停机",
                "80.0 °C 软降额 · 95.0 °C 硬停机",
                "80→93 °C 线性平滑降额至 40% 力矩不误报；95 °C 持续 500 ms 硬停机（保 DOD2606 结温与电解寿命）",
            ),
            (
                "母线电压 MAX (VBUS)",
                "28.0 V",
                "29.5 V 运行 / 27.5 V 待机",
                "让出 28.5 V 硬件制动斩波区间，仍低于 30.0 V 硬件过压锁存（稳态电源严禁超 26 V，SMBJ26A 红线）",
            ),
            (
                "电压矢量 / 占空比",
                "12.0 V (75%)",
                "13.2 V (≤16k:85% / ≤20k:80%)",
                "随 PWM 载频自动匹配最大占空比跨度，严格保住低侧分流器采样静默窗",
            ),
            (
                "校准 / SMO 起转电流",
                "0.80 A",
                "2.50 A",
                "支持 Kinco 200W 等大惯量低阻电机的 ALIGN、MOTORID 与 SMO 起转",
            ),
            (
                "双轴故障联锁",
                "独立运行",
                "开启（联动急停）",
                "对拖期间任一轴触发 FAULT，固件立即联动关断另一轴桥臂，防单轴硬拖飞车",
            ),
        ]

        tbl = QTableWidget(len(rows), 4)
        tbl.setHorizontalHeaderLabels(["保护项目", "标准模式", "高功率 MAX 上限", "物理依据与说明"])
        tbl.setAlternatingRowColors(True)
        tbl.setEditTriggers(QTableWidget.EditTrigger.NoEditTriggers)
        tbl.setSelectionMode(QTableWidget.SelectionMode.NoSelection)
        tbl.verticalHeader().setVisible(False)
        tbl.setWordWrap(True)

        for r_idx, (name, std_v, hp_v, note) in enumerate(rows):
            it0 = QTableWidgetItem(name)
            it1 = QTableWidgetItem(std_v)
            it2 = QTableWidgetItem(hp_v)
            it3 = QTableWidgetItem(note)
            f2 = it2.font()
            f2.setBold(True)
            it2.setFont(f2)
            it2.setForeground(Qt.GlobalColor.yellow)
            tbl.setItem(r_idx, 0, it0)
            tbl.setItem(r_idx, 1, it1)
            tbl.setItem(r_idx, 2, it2)
            tbl.setItem(r_idx, 3, it3)

        hdr = tbl.horizontalHeader()
        hdr.setSectionResizeMode(0, QHeaderView.ResizeMode.ResizeToContents)
        hdr.setSectionResizeMode(1, QHeaderView.ResizeMode.ResizeToContents)
        hdr.setSectionResizeMode(2, QHeaderView.ResizeMode.ResizeToContents)
        hdr.setSectionResizeMode(3, QHeaderView.ResizeMode.Stretch)
        tbl.resizeRowsToContents()
        tbl.setMinimumHeight(255)
        root.addWidget(tbl)

        # PSU recommendation strip
        psu_box = QFrame()
        psu_box.setStyleSheet(
            "QFrame { background-color: #0F1D2E; border: 1px solid #38BDF8; border-radius: 7px; }"
        )
        p_lay = QVBoxLayout(psu_box)
        p_lay.setContentsMargins(12, 8, 12, 8)
        p_lay.setSpacing(2)
        p_lbl = QLabel(
            "🔌 推荐直流电源设置：  "
            "① 同板共母线双对拖（M1 电动 + M2 发电回馈）：24.0 V / 4.0–5.0 A（初试可先 2.0 A）  |  "
            "② 单/双轴独立电动（无回馈）：24.0 V / 7.5 A 连续（峰值 ≤ 8.5–9.0 A，严禁超 F1 10 A）"
        )
        p_lbl.setWordWrap(True)
        p_lbl.setStyleSheet("font-size: 12px; color: #BAE6FD; font-weight: 600;")
        p_lay.addWidget(p_lbl)
        root.addWidget(psu_box)

        # Mandatory safety checkboxes
        chk_box = QFrame()
        chk_box.setProperty("class", "Card")
        c_lay = QVBoxLayout(chk_box)
        c_lay.setContentsMargins(12, 10, 12, 10)
        c_lay.setSpacing(6)

        self._chk_psu = QCheckBox(
            "1. 我已确认直流母线供电为 24 V（严禁超过 26 V，SMBJ26A 耐压红线），并按上述工况设好电源限流。"
        )
        self._chk_hw = QCheckBox(
            "2. 我已确认 J11 外接制动电阻（如 5 Ω / 100 W）已可靠接好，背面 UVW 开窗已加锡且端子紧固，双轴当前已停机。"
        )
        self._chk_risk = QCheckBox(
            "3. 我已清楚大功率拷机的发热与过载风险（将配合测温/通风并随时可用 Space 键急停），了解冷启动自动恢复标准模式。"
        )
        for c in (self._chk_psu, self._chk_hw, self._chk_risk):
            c.stateChanged.connect(self._update_confirm_state)
            c_lay.addWidget(c)

        self._chk_preset = QCheckBox(
            "解锁后自动将双轴运行限幅设为高功率推荐起手值（Iq = 6.00 A · Vlim = 12.5 V · OCP = 7500 mA，可随时微调至 7.00 A / 7800 mA）"
        )
        self._chk_preset.setChecked(True)
        self._chk_preset.setStyleSheet("color: #34D399; font-weight: 600; margin-top: 4px;")
        c_lay.addWidget(self._chk_preset)
        root.addWidget(chk_box)

        # Action buttons
        btns = QHBoxLayout()
        btns.setSpacing(10)
        btns.addStretch(1)

        btn_cancel = QPushButton("取消（保持标准安全模式）")
        btn_cancel.clicked.connect(self.reject)
        btns.addWidget(btn_cancel)

        self._btn_ok = QPushButton("🔥 我已确认全部风险，解锁高功率模式")
        self._btn_ok.setObjectName("HpBtnOn")
        self._btn_ok.setEnabled(False)
        self._btn_ok.clicked.connect(self._on_accept)
        btns.addWidget(self._btn_ok)
        root.addLayout(btns)

    def _update_confirm_state(self) -> None:
        all_ok = (
            self._chk_psu.isChecked()
            and self._chk_hw.isChecked()
            and self._chk_risk.isChecked()
        )
        self._btn_ok.setEnabled(all_ok)

    def _on_accept(self) -> None:
        self.apply_recommended_limits = self._chk_preset.isChecked()
        self.accept()
