"""Interactive Motor Parameter Auto-Identification Wizard Dialog for CMFOC Studio."""

from __future__ import annotations

from typing import Callable, Dict, Optional

from PySide6.QtCore import Qt, QTimer
from PySide6.QtWidgets import (
    QCheckBox,
    QDialog,
    QDoubleSpinBox,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QPushButton,
    QProgressBar,
    QStackedWidget,
    QTableWidget,
    QTableWidgetItem,
    QVBoxLayout,
    QWidget,
)

from ...protocol.constants import decode_motor_id_warnings, parse_motor_id_event
from ..theme import FAULT_RED, M1_CYAN, OK_GREEN, TEXT_MUTED, WARN_YELLOW

_APPLY_MODEL = 0x01
_APPLY_DT = 0x02
_APPLY_ALIGN = 0x04
_APPLY_TUNING = 0x08

_STEP_TITLES = [
    (1, "1. 相电阻 Rs 与死区压降辨识（自适应斜坡锁转子）"),
    (2, "2. 相电感 Ls 高频方波注入辨识（同步正交解调）"),
    (3, "3. 极对数 PP / 编码器方向 / 电零点对齐（有感正反扫）"),
    (4, "4. 永磁磁链 Flux / KV / Kt 旋转辨识（反电动势矢量法）"),
    (5, "5. 自动生成 IMC 电流环与无感 SMO 推荐整定参数"),
]


class MotorIdDialog(QDialog):
    """Three-stage wizard (Setup -> Live Progress -> Review & Apply) for MOTORID."""

    def __init__(
        self,
        axis: int,
        sensor_type: str,
        current_params: Dict[str, float],
        max_itest_a: float,
        send_cmd: Callable[[str], None],
        parent: Optional[QWidget] = None,
    ) -> None:
        super().__init__(parent)
        self._axis = axis
        self._sensor = sensor_type
        self._cur = dict(current_params)
        self._max_itest = max(0.30, min(1.80, max_itest_a))
        self._send = send_cmd
        self._running = False
        self._static_only = False
        self._no_enc_fallback = False
        self._saw_step3 = False
        self._result: Dict[str, str] = {}

        self.setWindowTitle(f"电机参数自动辨识向导 — M{axis}")
        self.setModal(True)
        self.resize(760, 620)
        self.setMinimumSize(680, 560)

        self._timeout = QTimer(self)
        self._timeout.setSingleShot(True)
        self._timeout.timeout.connect(self._on_timeout)

        self._build_ui()

    def _build_ui(self) -> None:
        root = QVBoxLayout(self)
        root.setContentsMargins(16, 14, 16, 14)
        root.setSpacing(12)

        # Header banner
        hdr = QHBoxLayout()
        title = QLabel(f"🔍 电机参数自动辨识 — M{self._axis}")
        title.setObjectName("BrandTitle")
        hdr.addWidget(title)

        sens_pill = QLabel(f"反馈源: {self._sensor}")
        sens_pill.setProperty("class", "PillHw31" if self._sensor not in ("SENSORLESS", "FLUX") else "PillHw30")
        hdr.addWidget(sens_pill)
        hdr.addStretch(1)

        self._lbl_stage_pill = QLabel("步骤 1/3 · 参数准备")
        self._lbl_stage_pill.setProperty("class", "Pill")
        hdr.addWidget(self._lbl_stage_pill)
        root.addLayout(hdr)

        # 3-page stacked flow
        self._stack = QStackedWidget()
        self._stack.addWidget(self._build_setup_page())
        self._stack.addWidget(self._build_progress_page())
        self._stack.addWidget(self._build_review_page())
        root.addWidget(self._stack, 1)

    # ------------------------------------------------------------------ Page 1
    def _build_setup_page(self) -> QWidget:
        w = QWidget()
        lay = QVBoxLayout(w)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(12)

        # Mode selection card
        c_mode = QFrame()
        c_mode.setProperty("class", "Card")
        ml = QVBoxLayout(c_mode)
        ml.setContentsMargins(14, 12, 14, 12)
        ml.setSpacing(8)
        t1 = QLabel("1. 选择辨识路径")
        t1.setProperty("class", "SectionTitle")
        ml.addWidget(t1)

        mode_row = QHBoxLayout()
        mode_row.setSpacing(10)
        self._btn_mode_full = QPushButton("⚡ 全自动辨识 (推荐)\nRs + Ls + PP/零点 + Flux + 环路整定")
        self._btn_mode_full.setCheckable(True)
        self._btn_mode_full.setChecked(True)
        self._btn_mode_full.setProperty("class", "PresetBtn")
        self._btn_mode_full.setMinimumHeight(60)
        self._btn_mode_full.clicked.connect(lambda: self._select_mode(False))

        self._btn_mode_static = QPushButton("🔒 仅静止辨识 (带载降级)\n仅锁转子测 Rs + Ls + 电流环")
        self._btn_mode_static.setCheckable(True)
        self._btn_mode_static.setProperty("class", "PresetBtn")
        self._btn_mode_static.setMinimumHeight(60)
        self._btn_mode_static.clicked.connect(lambda: self._select_mode(True))

        mode_row.addWidget(self._btn_mode_full, 1)
        mode_row.addWidget(self._btn_mode_static, 1)
        ml.addLayout(mode_row)

        if self._sensor in ("SENSORLESS", "FLUX"):
            obs_lbl = "无感磁链观测器 (VESC Ortega)" if self._sensor == "FLUX" else "无感 SMO"
            note = (
                f"提示：当前为{obs_lbl}模式，物理上无法自动测量极对数 PP，将沿用当前 PP="
                f"{int(self._cur.get('pp', 7))}（仅影响 RPM 显示，不影响无感 FOC 闭环），"
                "其余 Rs / Ls / 死区 / 磁链 Flux / SMO 与非线性磁链观测器推荐参数均全自动辨识。"
            )
        else:
            note = (
                f"提示：当前为有感模式（{self._sensor}），全自动路径将自动识别极对数 PP、"
                "编码器方向与电零点，无需手动查电机铭牌。"
            )
        lbl_note = QLabel(note)
        lbl_note.setWordWrap(True)
        lbl_note.setProperty("class", "Muted")
        ml.addWidget(lbl_note)
        lay.addWidget(c_mode)

        # Current limit card
        c_cur = QFrame()
        c_cur.setProperty("class", "Card")
        cl = QVBoxLayout(c_cur)
        cl.setContentsMargins(14, 12, 14, 12)
        cl.setSpacing(8)
        t2 = QLabel("2. 设置安全测试电流 I_test（全程闭环限流，防低阻电机过流）")
        t2.setProperty("class", "SectionTitle")
        cl.addWidget(t2)

        preset_row = QHBoxLayout()
        preset_row.setSpacing(8)
        for val, text in (
            (0.40, "0.40 A · 小云台/限流台架 (2208)"),
            (0.80, "0.80 A · 中小/航模电机 (X2212)"),
            (1.20, "1.20 A · 低阻大功率电机"),
        ):
            b = QPushButton(text)
            b.setProperty("class", "PresetBtn")
            eff = min(val, self._max_itest)
            b.clicked.connect(lambda _c=False, v=eff: self._spn_itest.setValue(v))
            preset_row.addWidget(b)
        cl.addLayout(preset_row)

        cur_grid = QHBoxLayout()
        cur_grid.addWidget(QLabel("测试相电流 I_test:"))
        self._spn_itest = QDoubleSpinBox()
        self._spn_itest.setRange(0.20, self._max_itest)
        self._spn_itest.setDecimals(2)
        self._spn_itest.setSingleStep(0.05)
        self._spn_itest.setSuffix(" A")
        default_i = 0.80 if self._sensor in ("SENSORLESS", "FLUX") else 0.40
        self._spn_itest.setValue(min(default_i, self._max_itest))
        cur_grid.addWidget(self._spn_itest)
        lbl_lim = QLabel(f"（当前轴安全上限 ≤ {self._max_itest:.2f} A，受 OCP 保护约束）")
        lbl_lim.setProperty("class", "Muted")
        cur_grid.addWidget(lbl_lim)
        cur_grid.addStretch(1)
        cl.addLayout(cur_grid)
        lay.addWidget(c_cur)

        # Safety confirmation
        c_safe = QFrame()
        c_safe.setProperty("class", "Card")
        sl = QVBoxLayout(c_safe)
        sl.setContentsMargins(14, 10, 14, 10)
        self._chk_safe = QCheckBox(
            "我已确认目标电机处于空载状态（全自动模式转子将正反转与中速旋转），且电源已做好限流保护"
        )
        self._chk_safe.stateChanged.connect(self._sync_start_btn)
        sl.addWidget(self._chk_safe)
        lay.addWidget(c_safe)

        lay.addStretch(1)

        btn_row = QHBoxLayout()
        btn_cancel = QPushButton("取消")
        btn_cancel.clicked.connect(self.reject)
        btn_row.addStretch(1)
        btn_row.addWidget(btn_cancel)
        self._btn_start = QPushButton("▶ 开始自动辨识")
        self._btn_start.setObjectName("PrimaryBtn")
        self._btn_start.setEnabled(False)
        self._btn_start.clicked.connect(self._start_id)
        btn_row.addWidget(self._btn_start)
        lay.addLayout(btn_row)
        return w

    def _select_mode(self, static_only: bool) -> None:
        self._static_only = static_only
        self._btn_mode_full.setChecked(not static_only)
        self._btn_mode_static.setChecked(static_only)
        self._sync_start_btn()

    def _sync_start_btn(self) -> None:
        self._btn_start.setEnabled(self._static_only or self._chk_safe.isChecked())

    # ------------------------------------------------------------------ Page 2
    def _build_progress_page(self) -> QWidget:
        w = QWidget()
        lay = QVBoxLayout(w)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(12)

        card = QFrame()
        card.setProperty("class", "Card")
        cl = QVBoxLayout(card)
        cl.setContentsMargins(16, 14, 16, 14)
        cl.setSpacing(10)

        self._lbl_prog_hdr = QLabel("正在执行全自动电机参数辨识，请勿触碰转子...")
        self._lbl_prog_hdr.setProperty("class", "SectionTitle")
        cl.addWidget(self._lbl_prog_hdr)

        self._step_icons: Dict[int, QLabel] = {}
        self._step_vals: Dict[int, QLabel] = {}
        for idx, text in _STEP_TITLES:
            row = QHBoxLayout()
            row.setSpacing(10)
            ic = QLabel("○")
            ic.setFixedWidth(22)
            ic.setAlignment(Qt.AlignmentFlag.AlignCenter)
            ic.setStyleSheet(f"color: {TEXT_MUTED}; font-size: 15px; font-weight: 700;")
            lbl = QLabel(text)
            val = QLabel("等待")
            val.setProperty("class", "Muted")
            val.setAlignment(Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)
            row.addWidget(ic)
            row.addWidget(lbl, 1)
            row.addWidget(val)
            cl.addLayout(row)
            self._step_icons[idx] = ic
            self._step_vals[idx] = val

        self._pbar = QProgressBar()
        self._pbar.setRange(0, 100)
        self._pbar.setValue(5)
        self._pbar.setTextVisible(True)
        cl.addWidget(self._pbar)

        self._lbl_fail = QLabel("")
        self._lbl_fail.setWordWrap(True)
        self._lbl_fail.setStyleSheet(f"color: {FAULT_RED}; font-weight: 600;")
        self._lbl_fail.setVisible(False)
        cl.addWidget(self._lbl_fail)
        lay.addWidget(card)
        lay.addStretch(1)

        btn_row = QHBoxLayout()
        self._btn_retry_fail = QPushButton("↻ 返回重设")
        self._btn_retry_fail.setVisible(False)
        self._btn_retry_fail.clicked.connect(self._reset_to_setup)
        btn_row.addWidget(self._btn_retry_fail)
        btn_row.addStretch(1)
        self._btn_abort = QPushButton("⛔ 紧急停止 (STOP)")
        self._btn_abort.setObjectName("EStopBtn")
        self._btn_abort.clicked.connect(self._abort_id)
        btn_row.addWidget(self._btn_abort)
        lay.addLayout(btn_row)
        return w

    # ------------------------------------------------------------------ Page 3
    def _build_review_page(self) -> QWidget:
        w = QWidget()
        lay = QVBoxLayout(w)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(10)

        # Quality + KV/Kt summary banner
        sum_card = QFrame()
        sum_card.setProperty("class", "Card")
        sl = QVBoxLayout(sum_card)
        sl.setContentsMargins(14, 10, 14, 10)
        sl.setSpacing(6)

        top = QHBoxLayout()
        self._pill_qual = QLabel("置信度 -- / 100")
        self._pill_qual.setProperty("class", "PillOk")
        top.addWidget(self._pill_qual)

        self._pill_kv = QLabel("KV: --")
        self._pill_kv.setProperty("class", "Pill")
        top.addWidget(self._pill_kv)

        self._pill_kt = QLabel("Kt: --")
        self._pill_kt.setProperty("class", "Pill")
        top.addWidget(self._pill_kt)
        top.addStretch(1)
        sl.addLayout(top)

        self._lbl_warn = QLabel("✓ 全部自检项通过，辨识结果暂存于固件缓存，尚未覆盖当前参数。")
        self._lbl_warn.setWordWrap(True)
        self._lbl_warn.setStyleSheet(f"color: {OK_GREEN}; font-size: 12px;")
        sl.addWidget(self._lbl_warn)
        lay.addWidget(sum_card)

        # Comparison table
        self._tbl = QTableWidget(0, 4)
        self._tbl.setHorizontalHeaderLabels(["参数项", "当前设定", "辨识结果", "诊断 / 说明"])
        self._tbl.setAlternatingRowColors(True)
        self._tbl.setEditTriggers(QTableWidget.EditTrigger.NoEditTriggers)
        self._tbl.setSelectionMode(QTableWidget.SelectionMode.NoSelection)
        self._tbl.verticalHeader().setVisible(False)
        hh = self._tbl.horizontalHeader()
        hh.setSectionResizeMode(0, QHeaderView.ResizeMode.ResizeToContents)
        hh.setSectionResizeMode(1, QHeaderView.ResizeMode.ResizeToContents)
        hh.setSectionResizeMode(2, QHeaderView.ResizeMode.ResizeToContents)
        hh.setSectionResizeMode(3, QHeaderView.ResizeMode.Stretch)
        lay.addWidget(self._tbl, 1)

        # Selective apply checkboxes
        opt_card = QFrame()
        opt_card.setProperty("class", "Card")
        og = QGridLayout(opt_card)
        og.setContentsMargins(12, 8, 12, 8)
        og.setHorizontalSpacing(14)
        og.setVerticalSpacing(4)
        self._chk_app_model = QCheckBox("应用电机电气模型 (PP / Rs / Ls / Flux)")
        self._chk_app_model.setChecked(True)
        self._chk_app_dt = QCheckBox("应用逆变器死区补偿 (dt_comp_ns)")
        self._chk_app_dt.setChecked(True)
        self._chk_app_align = QCheckBox("应用编码器方向与电零点对齐")
        self._chk_app_align.setChecked(True)
        self._chk_app_tune = QCheckBox("应用推荐的 IMC 电流环与无感 SMO 参数")
        self._chk_app_tune.setChecked(True)
        self._chk_switch_smo = QCheckBox("未检测到编码器：同时将反馈源切换为无感 SMO (SENSORLESS)")
        self._chk_switch_smo.setChecked(False)
        self._chk_switch_smo.setVisible(False)
        og.addWidget(self._chk_app_model, 0, 0)
        og.addWidget(self._chk_app_dt, 0, 1)
        og.addWidget(self._chk_app_align, 1, 0)
        og.addWidget(self._chk_app_tune, 1, 1)
        og.addWidget(self._chk_switch_smo, 2, 0, 1, 2)
        lay.addWidget(opt_card)

        # Action bar
        btn_row = QHBoxLayout()
        btn_redo = QPushButton("↻ 重新辨识")
        btn_redo.clicked.connect(self._reset_to_setup)
        btn_close = QPushButton("放弃并关闭")
        btn_close.clicked.connect(self.reject)
        btn_apply = QPushButton("✓ 仅应用到 RAM")
        btn_apply.setObjectName("PrimaryBtn")
        btn_apply.clicked.connect(lambda: self._apply_and_close(save_flash=False))
        btn_save = QPushButton("💾 应用并保存到 Flash")
        btn_save.setObjectName("SuccessBtn")
        btn_save.clicked.connect(lambda: self._apply_and_close(save_flash=True))
        btn_row.addWidget(btn_redo)
        btn_row.addStretch(1)
        btn_row.addWidget(btn_close)
        btn_row.addWidget(btn_apply)
        btn_row.addWidget(btn_save)
        lay.addLayout(btn_row)
        return w

    # ------------------------------------------------------------------ Flow
    def _set_step_state(self, step: int, state: str, detail: str = "") -> None:
        ic = self._step_icons.get(step)
        vl = self._step_vals.get(step)
        if ic is None or vl is None:
            return
        if state == "wait":
            ic.setText("○")
            ic.setStyleSheet(f"color: {TEXT_MUTED}; font-size: 15px; font-weight: 700;")
            vl.setText(detail or "等待")
            vl.setStyleSheet(f"color: {TEXT_MUTED};")
        elif state == "active":
            ic.setText("◉")
            ic.setStyleSheet(f"color: {M1_CYAN}; font-size: 15px; font-weight: 700;")
            vl.setText(detail or "测量中...")
            vl.setStyleSheet(f"color: {M1_CYAN}; font-weight: 600;")
        elif state == "done":
            ic.setText("✓")
            ic.setStyleSheet(f"color: {OK_GREEN}; font-size: 15px; font-weight: 700;")
            vl.setText(detail or "完成")
            vl.setStyleSheet(f"color: {OK_GREEN}; font-weight: 600;")
        elif state == "skip":
            ic.setText("—")
            ic.setStyleSheet(f"color: {TEXT_MUTED}; font-size: 15px; font-weight: 700;")
            vl.setText(detail or "已跳过")
            vl.setStyleSheet(f"color: {TEXT_MUTED};")
        elif state == "fail":
            ic.setText("✕")
            ic.setStyleSheet(f"color: {FAULT_RED}; font-size: 15px; font-weight: 700;")
            vl.setText(detail or "失败")
            vl.setStyleSheet(f"color: {FAULT_RED}; font-weight: 700;")

    def _reset_to_setup(self) -> None:
        self._timeout.stop()
        self._running = False
        self._lbl_fail.setVisible(False)
        self._btn_retry_fail.setVisible(False)
        self._lbl_stage_pill.setText("步骤 1/3 · 参数准备")
        self._stack.setCurrentIndex(0)

    def _start_id(self) -> None:
        self._running = True
        self._no_enc_fallback = False
        self._saw_step3 = False
        self._result.clear()
        self._lbl_fail.setVisible(False)
        self._btn_retry_fail.setVisible(False)
        self._btn_abort.setEnabled(True)
        self._lbl_stage_pill.setText("步骤 2/3 · 实时辨识中")
        self._stack.setCurrentIndex(1)
        self._pbar.setValue(8)

        for idx, _ in _STEP_TITLES:
            self._set_step_state(idx, "wait")
        if self._static_only:
            self._set_step_state(3, "skip", "静止模式跳过")
            self._set_step_state(4, "skip", "静止模式跳过")
        elif self._sensor in ("SENSORLESS", "FLUX"):
            self._set_step_state(3, "skip", "无感模式跳过")
        self._set_step_state(1, "active", "斜坡升压锁转子...")

        mode_str = "STATIC" if self._static_only else "FULL"
        self._send(f"MOTORID {self._axis} {self._spn_itest.value():.2f} {mode_str}")
        self._timeout.start(22000)

    def _abort_id(self) -> None:
        self._timeout.stop()
        self._running = False
        self._send(f"STOP {self._axis}")
        self._lbl_fail.setText("已发送急停命令，辨识已中止。")
        self._lbl_fail.setVisible(True)
        self._btn_retry_fail.setVisible(True)

    def _on_timeout(self) -> None:
        if not self._running:
            return
        self._running = False
        self._send(f"STOP {self._axis}")
        self._lbl_fail.setText("辨识超时（超过 22 秒未收到完成事件），已自动发送 STOP。请检查串口连接与板卡状态。")
        self._lbl_fail.setVisible(True)
        self._btn_retry_fail.setVisible(True)

    def handle_ascii_line(self, line: str) -> None:
        if not self._running:
            return
        ax_tag = f"M{self._axis}"
        if line.startswith("ERR "):
            self._timeout.stop()
            self._running = False
            self._lbl_fail.setText(f"固件拒绝启动辨识：{line}")
            self._lbl_fail.setVisible(True)
            self._btn_retry_fail.setVisible(True)
            return

        if line.startswith(f"OK MOTORID STARTED {ax_tag} "):
            if "sens=NO_ENC" in line:
                self._no_enc_fallback = True
                self._set_step_state(3, "skip", "未检测到编码器，已自动跳过")
            return

        evt = parse_motor_id_event(line)
        if not evt or evt.get("axis") != ax_tag:
            return

        kind = evt["kind"]
        if kind == "ID_STEP":
            step = int(evt.get("step", "0"))
            rs = float(evt.get("rs", "0"))
            ls_mh = float(evt.get("ls_mh", "0"))
            pp = int(evt.get("pp", "0"))
            if step == 1:
                self._set_step_state(1, "active", "3 点 OLS 测 Rs + 死区...")
                self._pbar.setValue(15)
            elif step == 2:
                self._set_step_state(1, "done", f"Rs = {rs:.4f} Ω")
                self._set_step_state(2, "active", "高频方波注入测 Ls...")
                self._pbar.setValue(35)
            elif step == 3:
                self._saw_step3 = True
                self._set_step_state(2, "done", f"Ls = {ls_mh:.4f} mH")
                self._set_step_state(3, "active", "双向电角扫频测 PP/零点...")
                self._pbar.setValue(55)
            elif step == 4:
                self._set_step_state(2, "done", f"Ls = {ls_mh:.4f} mH")
                if self._saw_step3:
                    self._set_step_state(3, "done", f"PP = {pp}")
                elif not self._static_only:
                    skip_txt = "无感模式跳过" if self._sensor in ("SENSORLESS", "FLUX") else "未检测到编码器，已自动跳过"
                    self._set_step_state(3, "skip", skip_txt)
                self._set_step_state(4, "active", "自适应 I/f 旋转测反电动势...")
                self._pbar.setValue(78)
            elif step == 5:
                self._set_step_state(5, "active", "整理推荐整定参数...")
                self._pbar.setValue(95)

        elif kind == "ID_FAIL":
            self._timeout.stop()
            self._running = False
            step = int(evt.get("step", "1"))
            msg = evt.get("msg", "FAIL")
            code = evt.get("code", "?")
            self._set_step_state(step, "fail", f"{msg} (#{code})")
            self._lbl_fail.setText(f"第 {step} 步辨识失败：{msg}（错误码 {code}）。请确认电机接线、空载状态或适当调整测试电流后重试。")
            self._lbl_fail.setVisible(True)
            self._btn_retry_fail.setVisible(True)

        elif kind == "ID_DONE":
            self._timeout.stop()
            self._running = False
            self._result = evt
            self._pbar.setValue(100)
            self._populate_review(evt)
            self._lbl_stage_pill.setText("步骤 3/3 · 结果审查与确认")
            self._stack.setCurrentIndex(2)

    def _populate_review(self, r: Dict[str, str]) -> None:
        is_static = r.get("mode", "FULL") == "STATIC"
        pp_auto = r.get("pp_auto", "0") == "1"
        pp = int(r.get("pp", "7"))
        pp_err = float(r.get("pp_err", "0"))
        rs = float(r.get("rs", "0"))
        ls_mh = float(r.get("ls_mh", "0"))
        flux_mwb = float(r.get("flux_mwb", "0"))
        dt_ns = float(r.get("dt_ns", "0"))
        kv = float(r.get("kv", "0"))
        kt_mnm = float(r.get("kt", "0"))
        enc_dir = int(r.get("dir", "1"))
        zero_rad = float(r.get("zero", "0"))
        cal_err = float(r.get("cal_err", "0"))
        rec_bw = float(r.get("rec_bw", "250"))
        rec_smo_g = float(r.get("rec_smo_g", "6.0"))
        rec_smo_i = float(r.get("rec_smo_i", "0.28"))
        rec_smo_rpm = float(r.get("rec_smo_rpm", "280"))
        rec_smo_pll = float(r.get("rec_smo_pll", "22"))
        rec_flux_g = float(r.get("rec_flux_g", "1.00"))
        rec_flux_rpm = float(r.get("rec_flux_rpm", "120"))
        rec_flux_pll = float(r.get("rec_flux_pll", "40"))
        qual = int(r.get("qual", "100"))
        warn_mask = int(r.get("warn", "0x0"), 0)

        # Quality badge
        q_label = "优秀" if qual >= 85 else ("良好 · 建议核对" if qual >= 65 else "偏低 · 建议重测")
        self._pill_qual.setText(f"置信度 {qual} / 100 · {q_label}")
        cls = "PillOk" if qual >= 85 else ("PillWarn" if qual >= 65 else "PillFault")
        self._pill_qual.setProperty("class", cls)
        self._pill_qual.style().unpolish(self._pill_qual)
        self._pill_qual.style().polish(self._pill_qual)

        if is_static:
            self._pill_kv.setText("KV: (静止未测)")
            self._pill_kt.setText("Kt: (静止未测)")
        else:
            self._pill_kv.setText(f"估算 KV ≈ {kv:.0f} RPM/V")
            self._pill_kt.setText(f"转矩常数 Kt = {kt_mnm:.2f} mN·m/A")

        warns = decode_motor_id_warnings(warn_mask)
        if warns:
            self._lbl_warn.setText("⚠ 诊断提示：" + "；".join(warns))
            self._lbl_warn.setStyleSheet(f"color: {WARN_YELLOW}; font-size: 12px;")
        else:
            self._lbl_warn.setText("✓ 全部自检项通过。结果暂存于固件缓冲区，请核对后点击下方按钮应用或保存。")
            self._lbl_warn.setStyleSheet(f"color: {OK_GREEN}; font-size: 12px;")

        rows = [
            (
                "极对数 PP",
                f"{int(self._cur.get('pp', 7))}",
                f"{pp}",
                f"自动识别 (小数偏差 {pp_err:.3f})" if pp_auto else "沿用当前设定 (静止/无感)",
            ),
            (
                "相电阻 Rs",
                f"{self._cur.get('rs', 0.0):.4f} Ω",
                f"{rs:.4f} Ω",
                "3 点锁转子 OLS（已剔除死区压降）",
            ),
            (
                "相电感 Ls",
                f"{self._cur.get('ls_mh', 0.0):.4f} mH",
                f"{ls_mh:.4f} mH",
                "直流偏置高频方波正交解调",
            ),
            (
                "永磁磁链 Flux",
                f"{self._cur.get('flux_mwb', 0.0):.4f} mWb",
                "(静止未测)" if is_static else f"{flux_mwb:.4f} mWb",
                "沿用原值" if is_static else f"反电动势矢量法 (KV≈{kv:.0f})",
            ),
            (
                "有效死区 dt",
                "--",
                f"{dt_ns:.1f} ns",
                "低阻电机仅记录数值（防过零抖动）" if rs < 0.8 else "将自动开启逆变器死区电压前馈补偿",
            ),
        ]
        if pp_auto:
            rows.append(
                (
                    "编码器对齐",
                    "--",
                    f"dir={enc_dir:+d}, zero={zero_rad:.4f} rad",
                    f"正反抵消摩擦后标准差 {cal_err:.2f}°",
                )
            )
        rows.append(
            (
                "推荐电流环 IMC",
                f"{self._cur.get('curbw', 250.0):.0f} Hz",
                f"{rec_bw:.0f} Hz",
                "自动同步 Kp = ωc·Ls, Ki = ωc·Rs",
            )
        )
        if not is_static:
            rows.append(
                (
                    "推荐无感 SMO",
                    f"{self._cur.get('smo_g', 6.0):.1f}V / {self._cur.get('smo_rpm', 280.0):.0f}RPM",
                    f"{rec_smo_g:.1f}V / {rec_smo_i:.2f}A / {rec_smo_rpm:.0f}RPM",
                    f"PLL 带宽 {rec_smo_pll:.0f} Hz（按磁链自动适配）",
                )
            )
            rows.append(
                (
                    "推荐磁链观测器",
                    f"g={self._cur.get('flux_g', 1.0):.2f} / {self._cur.get('flux_rpm', 120.0):.0f}RPM",
                    f"g={rec_flux_g:.2f} / {rec_smo_i:.2f}A / {rec_flux_rpm:.0f}RPM",
                    f"VESC Ortega · PLL {rec_flux_pll:.0f} Hz",
                )
            )

        self._tbl.setRowCount(len(rows))
        for row_idx, (name, old_s, new_s, note_s) in enumerate(rows):
            for col_idx, val in enumerate((name, old_s, new_s, note_s)):
                it = QTableWidgetItem(val)
                if col_idx == 2:
                    it.setForeground(Qt.GlobalColor.cyan)
                self._tbl.setItem(row_idx, col_idx, it)
        self._tbl.resizeRowsToContents()

        self._chk_app_align.setEnabled(pp_auto)
        self._chk_app_align.setChecked(pp_auto)
        offer_smo_switch = (not is_static) and (not pp_auto) and (self._sensor not in ("SENSORLESS", "FLUX"))
        self._chk_switch_smo.setVisible(offer_smo_switch)
        self._chk_switch_smo.setChecked(offer_smo_switch and self._no_enc_fallback)

    def _apply_and_close(self, save_flash: bool) -> None:
        mask = 0
        if self._chk_app_model.isChecked():
            mask |= _APPLY_MODEL
        if self._chk_app_dt.isChecked():
            mask |= _APPLY_DT
        if self._chk_app_align.isEnabled() and self._chk_app_align.isChecked():
            mask |= _APPLY_ALIGN
        if self._chk_app_tune.isChecked():
            mask |= _APPLY_TUNING
        if self._chk_switch_smo.isVisible() and self._chk_switch_smo.isChecked():
            self._send(f"SENSOR {self._axis} SENSORLESS")
        if mask != 0:
            self._send(f"MOTORID APPLY {self._axis} 0x{mask:02X}")
            if save_flash:
                self._send("SAVE")
            self._send("PARAMS ALL")
            self._send("COMP ALL")
            self._send("STATUS")
        self.accept()

    def closeEvent(self, event) -> None:
        if self._running:
            self._running = False
            self._timeout.stop()
            self._send(f"STOP {self._axis}")
        super().closeEvent(event)
