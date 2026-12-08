"""CAN Bus Tab — Board CAN0 Configuration + Live CANable SLCAN Tester + Bilateral Teleop."""

from __future__ import annotations

import re
import struct
import time
from typing import Callable, Dict, Optional

from PySide6.QtCore import Qt, QTimer
from PySide6.QtWidgets import (
    QCheckBox,
    QComboBox,
    QDoubleSpinBox,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QPushButton,
    QSpinBox,
    QSplitter,
    QTableWidget,
    QTableWidgetItem,
    QVBoxLayout,
    QWidget,
)

from ...protocol.can_link import (
    CMD_CLEAR_FAULT,
    CMD_DISABLE,
    CMD_ENABLE,
    CMD_MODE_MIT,
    CMD_MODE_POS,
    CMD_MODE_SPEED,
    CMD_MODE_TORQUE,
    CMD_ZERO_POS,
    MIT_PRESETS,
    SlcanLink,
    list_slcan_ports,
    pack_can_target_cmd,
    pack_mit_cmd,
    unpack_mit_fb,
)
from ..theme import M1_CYAN, M2_AMBER


class CanTab(QWidget):
    """Dual-pane CAN workbench: left = board CAN0 config via UART, right = live SLCAN & bilateral demo."""

    def __init__(self, send_uart: Callable[[str], None], parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self._send_uart = send_uart
        self._slcan = SlcanLink(self)
        self._slcan.connected_changed.connect(self._on_slcan_conn)
        self._slcan.frame_received.connect(self._on_slcan_frame)
        self._mit_range = MIT_PRESETS["2208"]
        self._latest_fb: Dict[int, dict] = {}
        self._rx_cnt = 0
        self._tx_cnt = 0
        self._build_ui()
        self._refresh_slcan_ports()

        self._mit_timer = QTimer(self)
        self._mit_timer.setInterval(50)  # 20 Hz continuous MIT stream
        self._mit_timer.timeout.connect(self._send_mit_once)

        self._teleop_timer = QTimer(self)
        self._teleop_timer.setInterval(20)  # 50 Hz bilateral haptic coupling over CAN
        self._teleop_timer.timeout.connect(self._step_bilateral)

    def _build_ui(self) -> None:
        lay = QHBoxLayout(self)
        lay.setContentsMargins(10, 10, 10, 10)
        lay.setSpacing(10)

        splitter = QSplitter(Qt.Orientation.Horizontal)
        splitter.addWidget(self._build_board_can_pane())
        splitter.addWidget(self._build_slcan_live_pane())
        splitter.setStretchFactor(0, 4)
        splitter.setStretchFactor(1, 6)
        lay.addWidget(splitter)

    def _build_board_can_pane(self) -> QFrame:
        f = QFrame()
        f.setProperty("class", "Card")
        v = QVBoxLayout(f)
        v.setContentsMargins(14, 12, 14, 12)
        v.setSpacing(10)

        t = QLabel("板载 CAN0 协议配置（串口下发 · CMFOC CAN v1.0）")
        t.setProperty("class", "SectionTitle")
        v.addWidget(t)

        g = QGridLayout()
        g.setHorizontalSpacing(10)
        g.setVerticalSpacing(8)

        self._cmb_baud = QComboBox()
        for b in (1000, 500, 250, 125):
            self._cmb_baud.addItem(f"{b} kbps", b)

        self._spn_m1_rx = QSpinBox()
        self._spn_m1_rx.setRange(1, 2047)
        self._spn_m1_rx.setValue(1)

        self._spn_m2_rx = QSpinBox()
        self._spn_m2_rx.setRange(1, 2047)
        self._spn_m2_rx.setValue(2)

        self._spn_master = QSpinBox()
        self._spn_master.setRange(0, 2047)
        self._spn_master.setValue(0)

        self._cmb_preset = QComboBox()
        self._cmb_preset.addItems(["2208", "STD"])
        self._cmb_preset.currentTextChanged.connect(
            lambda txt: setattr(self, "_mit_range", MIT_PRESETS.get(txt, MIT_PRESETS["2208"]))
        )

        self._cmb_posfmt = QComboBox()
        self._cmb_posfmt.addItems(["MULTI", "SINGLE"])

        self._spn_upload = QSpinBox()
        self._spn_upload.setRange(0, 5000)
        self._spn_upload.setSuffix(" ms")
        self._spn_upload.setValue(0)

        self._spn_timeout = QSpinBox()
        self._spn_timeout.setRange(0, 10000)
        self._spn_timeout.setSuffix(" ms")
        self._spn_timeout.setValue(0)

        g.addWidget(QLabel("波特率:"), 0, 0)
        g.addWidget(self._cmb_baud, 0, 1)
        g.addWidget(QLabel("Master ID:"), 0, 2)
        g.addWidget(self._spn_master, 0, 3)

        g.addWidget(QLabel("M1 接收 ID:"), 1, 0)
        g.addWidget(self._spn_m1_rx, 1, 1)
        g.addWidget(QLabel("M2 接收 ID:"), 1, 2)
        g.addWidget(self._spn_m2_rx, 1, 3)

        g.addWidget(QLabel("MIT 预设:"), 2, 0)
        g.addWidget(self._cmb_preset, 2, 1)
        g.addWidget(QLabel("位置格式:"), 2, 2)
        g.addWidget(self._cmb_posfmt, 2, 3)

        g.addWidget(QLabel("主动上传:"), 3, 0)
        g.addWidget(self._spn_upload, 3, 1)
        g.addWidget(QLabel("看门狗:"), 3, 2)
        g.addWidget(self._spn_timeout, 3, 3)
        v.addLayout(g)

        r1 = QHBoxLayout()
        b_read = QPushButton("↻ 读取配置")
        b_read.clicked.connect(lambda: self._send_uart("CAN SHOW"))
        b_apply = QPushButton("应用配置")
        b_apply.setObjectName("PrimaryBtn")
        b_apply.clicked.connect(self._apply_board_can)
        b_save = QPushButton("💾 保存 Flash")
        b_save.setObjectName("SuccessBtn")
        b_save.clicked.connect(lambda: self._send_uart("SAVE"))
        r1.addWidget(b_read)
        r1.addWidget(b_apply)
        r1.addWidget(b_save)
        v.addLayout(r1)

        r2 = QHBoxLayout()
        b_auth_en = QPushButton("授权运动 ENABLE")
        b_auth_en.setObjectName("SuccessBtn")
        b_auth_en.clicked.connect(lambda: self._send_uart("CAN MODE ENABLE"))
        b_auth_dis = QPushButton("撤销授权 DISABLE")
        b_auth_dis.setObjectName("WarnBtn")
        b_auth_dis.clicked.connect(lambda: self._send_uart("CAN MODE DISABLE"))
        b_lb = QPushButton("回环自检")
        b_lb.clicked.connect(lambda: self._send_uart("CAN LOOPBACK"))
        b_fb = QPushButton("触发反馈")
        b_fb.clicked.connect(lambda: self._send_uart("CAN FEEDBACK"))
        r2.addWidget(b_auth_en)
        r2.addWidget(b_auth_dis)
        r2.addWidget(b_lb)
        r2.addWidget(b_fb)
        v.addLayout(r2)

        # Bilateral Haptic Teleoperation Showcase Box
        tbox = QFrame()
        tbox.setObjectName("TeleopBox")
        tbox.setStyleSheet(
            "QFrame#TeleopBox { background-color: #0E1525; border: 1px solid #263A5C; border-radius: 8px; }"
        )
        tv = QVBoxLayout(tbox)
        tv.setContentsMargins(10, 8, 10, 8)
        tv.setSpacing(6)
        tl = QLabel("🤝 双轴 CAN 力反馈随动演示 (Bilateral MIT Teleop · 50 Hz)")
        tl.setStyleSheet("font-weight: 700; color: #38BDF8;")
        td = QLabel("将 M1 与 M2 通过 CAN MIT 虚拟弹簧阻尼双向耦合：手拧任一轴，另一轴同步随动并提供真实力反馈。")
        td.setWordWrap(True)
        td.setProperty("class", "Muted")
        tv.addWidget(tl)
        tv.addWidget(td)

        tr = QHBoxLayout()
        self._tele_kp = self._dspin(0.0, 0.50, 0.04, 3, "")
        self._tele_kd = self._dspin(0.0, 0.02, 0.0015, 4, "")
        self._btn_teleop = QPushButton("启动双轴随动")
        self._btn_teleop.setObjectName("PrimaryBtn")
        self._btn_teleop.setCheckable(True)
        self._btn_teleop.toggled.connect(self._toggle_bilateral)
        b_prep = QPushButton("准备 CAN 授权+归零")
        b_prep.clicked.connect(self._prepare_bilateral)
        tr.addWidget(QLabel("Kp:"))
        tr.addWidget(self._tele_kp)
        tr.addWidget(QLabel("Kd:"))
        tr.addWidget(self._tele_kd)
        tr.addWidget(b_prep)
        tr.addWidget(self._btn_teleop)
        tv.addLayout(tr)
        v.addWidget(tbox)

        self._lbl_can_stat = QLabel("板载 CAN0 状态: 等待查询...")
        self._lbl_can_stat.setWordWrap(True)
        self._lbl_can_stat.setStyleSheet(
            "background-color: #090D16; border: 1px solid #263147; border-radius: 8px; "
            "padding: 10px; font-family: 'Cascadia Mono', Consolas; font-size: 12px; color: #CBD5E1;"
        )
        v.addWidget(self._lbl_can_stat, 1)
        return f

    def _build_slcan_live_pane(self) -> QFrame:
        f = QFrame()
        f.setProperty("class", "Card")
        v = QVBoxLayout(f)
        v.setContentsMargins(14, 12, 14, 12)
        v.setSpacing(8)

        t = QLabel("实时 USB-CAN 总线控制台（直连 CANable 2.0 SLCAN）")
        t.setProperty("class", "SectionTitle")
        v.addWidget(t)

        # Connection bar
        cbar = QHBoxLayout()
        self._cmb_slcan_port = QComboBox()
        cbar.addWidget(self._cmb_slcan_port, 1)
        b_ref = QPushButton("刷新")
        b_ref.setFixedWidth(48)
        b_ref.setStyleSheet("padding: 5px 4px;")
        b_ref.clicked.connect(self._refresh_slcan_ports)
        cbar.addWidget(b_ref)
        self._btn_slcan_conn = QPushButton("连接 CAN")
        self._btn_slcan_conn.setObjectName("PrimaryBtn")
        self._btn_slcan_conn.clicked.connect(self._toggle_slcan)
        cbar.addWidget(self._btn_slcan_conn)
        self._lbl_slcan_st = QLabel("未连接")
        self._lbl_slcan_st.setProperty("class", "Pill")
        cbar.addWidget(self._lbl_slcan_st)
        v.addLayout(cbar)

        # Live M1 / M2 CAN Feedback Cards
        fbar = QHBoxLayout()
        fbar.setSpacing(8)
        self._lbl_fb_m1 = QLabel("M1 CAN FB: --")
        self._lbl_fb_m1.setStyleSheet(
            f"background-color: #090D16; border: 1px solid #1E3A5F; border-radius: 6px; padding: 6px 8px; "
            f"font-family: 'Cascadia Mono', Consolas; font-size: 12px; color: {M1_CYAN};"
        )
        self._lbl_fb_m2 = QLabel("M2 CAN FB: --")
        self._lbl_fb_m2.setStyleSheet(
            f"background-color: #090D16; border: 1px solid #4A3519; border-radius: 6px; padding: 6px 8px; "
            f"font-family: 'Cascadia Mono', Consolas; font-size: 12px; color: {M2_AMBER};"
        )
        fbar.addWidget(self._lbl_fb_m1, 1)
        fbar.addWidget(self._lbl_fb_m2, 1)
        v.addLayout(fbar)

        # Target node + Special commands
        sbar = QHBoxLayout()
        sbar.addWidget(QLabel("节点:"))
        self._cmb_node = QComboBox()
        self._cmb_node.addItem("M1 (0x01)", 0x01)
        self._cmb_node.addItem("M2 (0x02)", 0x02)
        sbar.addWidget(self._cmb_node)

        for label, fn in [
            ("查版本", self._send_ver_query),
            ("查状态", self._send_stat_query),
            ("使能 FC", lambda: self._send_special(CMD_ENABLE)),
            ("失能 FD", lambda: self._send_special(CMD_DISABLE)),
            ("归零 FE", lambda: self._send_special(CMD_ZERO_POS)),
            ("清错 FB", lambda: self._send_special(CMD_CLEAR_FAULT)),
        ]:
            b = QPushButton(label)
            b.clicked.connect(fn)
            sbar.addWidget(b)
        v.addLayout(sbar)

        # Structured mode & target row (0x100+node cmd 0x03)
        tbar = QHBoxLayout()
        tbar.addWidget(QLabel("模式/目标(0x03):"))
        self._cmb_can_mode = QComboBox()
        self._cmb_can_mode.addItem("TORQUE (A)", (2, CMD_MODE_TORQUE))
        self._cmb_can_mode.addItem("SPEED (RPM)", (3, CMD_MODE_SPEED))
        self._cmb_can_mode.addItem("POS (deg)", (4, CMD_MODE_POS))
        self._cmb_can_mode.addItem("MIT", (5, CMD_MODE_MIT))
        tbar.addWidget(self._cmb_can_mode)

        b_setm = QPushButton("切模式")
        b_setm.clicked.connect(self._send_can_mode)
        tbar.addWidget(b_setm)

        self._spn_can_targ = self._dspin(-1500.0, 1500.0, 60.0, 2, "")
        tbar.addWidget(self._spn_can_targ)

        b_sett = QPushButton("发 0x03 目标")
        b_sett.setObjectName("PrimaryBtn")
        b_sett.clicked.connect(self._send_can_target)
        tbar.addWidget(b_sett)

        b_clr = QPushButton("清表")
        b_clr.clicked.connect(lambda: self._tbl.setRowCount(0))
        tbar.addWidget(b_clr)
        v.addLayout(tbar)

        # MIT Impedance command box
        mg = QGridLayout()
        mg.setHorizontalSpacing(8)
        mg.setVerticalSpacing(6)
        self._mit_p = self._dspin(-12.5, 12.5, 0.0, 2, " rad")
        self._mit_v = self._dspin(-45.0, 45.0, 0.0, 2, " r/s")
        self._mit_kp = self._dspin(0.0, 500.0, 0.03, 3, "")
        self._mit_kd = self._dspin(0.0, 5.0, 0.001, 4, "")
        self._mit_t = self._dspin(-18.0, 18.0, 0.0, 3, " Nm")

        mg.addWidget(QLabel("P_des:"), 0, 0)
        mg.addWidget(self._mit_p, 0, 1)
        mg.addWidget(QLabel("V_des:"), 0, 2)
        mg.addWidget(self._mit_v, 0, 3)
        mg.addWidget(QLabel("Kp:"), 1, 0)
        mg.addWidget(self._mit_kp, 1, 1)
        mg.addWidget(QLabel("Kd:"), 1, 2)
        mg.addWidget(self._mit_kd, 1, 3)
        mg.addWidget(QLabel("T_ff:"), 2, 0)
        mg.addWidget(self._mit_t, 2, 1)

        b_mit = QPushButton("发送 MIT 帧")
        b_mit.setObjectName("PrimaryBtn")
        b_mit.clicked.connect(self._send_mit_once)
        mg.addWidget(b_mit, 2, 2)

        self._chk_mit_loop = QCheckBox("20 Hz 连续发送")
        self._chk_mit_loop.toggled.connect(self._on_mit_loop)
        mg.addWidget(self._chk_mit_loop, 2, 3)
        v.addLayout(mg)

        # Decoded CAN monitor table
        self._tbl = QTableWidget(0, 5)
        self._tbl.setHorizontalHeaderLabels(["时间", "方向", "ID", "原始数据 (HEX)", "协议解析"])
        self._tbl.setColumnWidth(0, 74)
        self._tbl.setColumnWidth(1, 44)
        self._tbl.setColumnWidth(2, 60)
        self._tbl.setColumnWidth(3, 175)
        self._tbl.horizontalHeader().setSectionResizeMode(4, QHeaderView.ResizeMode.Stretch)
        self._tbl.verticalHeader().setVisible(False)
        self._tbl.setAlternatingRowColors(True)
        v.addWidget(self._tbl, 1)
        return f

    def _dspin(self, lo: float, hi: float, val: float, dec: int, suf: str) -> QDoubleSpinBox:
        s = QDoubleSpinBox()
        s.setRange(lo, hi)
        s.setDecimals(dec)
        s.setValue(val)
        if suf:
            s.setSuffix(suf)
        return s

    def _apply_board_can(self) -> None:
        baud = self._cmb_baud.currentData()
        master = self._spn_master.value()
        self._send_uart(f"CAN BAUD {baud}")
        self._send_uart(f"CAN ID 1 {self._spn_m1_rx.value()} {master}")
        self._send_uart(f"CAN ID 2 {self._spn_m2_rx.value()} {master}")
        self._send_uart(f"CAN PRESET {self._cmb_preset.currentText()}")
        self._send_uart(f"CAN POS {self._cmb_posfmt.currentText()}")
        self._send_uart(f"CAN UPLOAD {self._spn_upload.value()}")
        self._send_uart(f"CAN TIMEOUT {self._spn_timeout.value()}")
        self._send_uart("CAN SHOW")

    def _refresh_slcan_ports(self) -> None:
        self._cmb_slcan_port.clear()
        for dev, label, _pref in list_slcan_ports():
            self._cmb_slcan_port.addItem(label, dev)

    def _toggle_slcan(self) -> None:
        if self._slcan.is_connected:
            self._chk_mit_loop.setChecked(False)
            self._btn_teleop.setChecked(False)
            self._slcan.disconnect_slcan()
        else:
            port = self._cmb_slcan_port.currentData()
            if port:
                self._slcan.connect_slcan(port, int(self._cmb_baud.currentData()))

    def _on_slcan_conn(self, ok: bool, msg: str) -> None:
        self._lbl_slcan_st.setText(msg)
        self._btn_slcan_conn.setText("断开 CAN" if ok else "连接 CAN")
        cls = "PillOk" if ok else "Pill"
        self._lbl_slcan_st.setProperty("class", cls)
        self._lbl_slcan_st.style().unpolish(self._lbl_slcan_st)
        self._lbl_slcan_st.style().polish(self._lbl_slcan_st)

    def _node_id(self) -> int:
        return int(self._cmb_node.currentData())

    def _log_can(self, direction: str, cid: int, data: bytes, summary: str) -> None:
        if direction == "TX":
            self._tx_cnt += 1
        else:
            self._rx_cnt += 1
        if self._teleop_timer.isActive() and (self._rx_cnt + self._tx_cnt) % 10 != 0:
            return  # Decimate table logging during 50 Hz bilateral demo to keep UI silky
        if self._tbl.rowCount() >= 80:
            self._tbl.removeRow(0)
        row = self._tbl.rowCount()
        self._tbl.insertRow(row)
        ts = time.strftime("%H:%M:%S")
        for col, text in enumerate([ts, direction, f"0x{cid:03X}", data.hex(" ").upper(), summary]):
            self._tbl.setItem(row, col, QTableWidgetItem(text))
        self._tbl.scrollToBottom()

    def _send_special(self, payload: bytes, cid: Optional[int] = None) -> None:
        nid = self._node_id() if cid is None else cid
        if self._slcan.send_std(nid, payload):
            self._log_can("TX", nid, payload, f"Special 0x{payload[-1]:02X}")

    def _send_can_mode(self) -> None:
        _mid, special = self._cmb_can_mode.currentData()
        self._send_special(special)

    def _send_can_target(self) -> None:
        mid, _special = self._cmb_can_mode.currentData()
        if mid not in (2, 3, 4):
            return
        cid = 0x100 + self._node_id()
        val = self._spn_can_targ.value()
        pl = pack_can_target_cmd(mid, val)
        if self._slcan.send_std(cid, pl):
            self._log_can("TX", cid, pl, f"SetTarget mode={mid} val={val:.3f}")

    def _send_ver_query(self) -> None:
        cid = 0x100 + self._node_id()
        pl = bytes([0x01, 0, 0, 0, 0, 0, 0, 0])
        if self._slcan.send_std(cid, pl):
            self._log_can("TX", cid, pl, "Query Version (v1.0)")

    def _send_stat_query(self) -> None:
        cid = 0x100 + self._node_id()
        pl = bytes([0x02, 0, 0, 0, 0, 0, 0, 0])
        if self._slcan.send_std(cid, pl):
            self._log_can("TX", cid, pl, "Query Status")

    def _send_mit_once(self) -> None:
        cid = self._node_id()
        pl = pack_mit_cmd(
            self._mit_range,
            self._mit_p.value(),
            self._mit_v.value(),
            self._mit_kp.value(),
            self._mit_kd.value(),
            self._mit_t.value(),
        )
        if self._slcan.send_std(cid, pl):
            self._log_can(
                "TX", cid, pl,
                f"MIT p={self._mit_p.value():.2f} v={self._mit_v.value():.1f} kp={self._mit_kp.value():.3f}",
            )

    def _on_mit_loop(self, checked: bool) -> None:
        if checked and self._slcan.is_connected:
            self._btn_teleop.setChecked(False)
            self._mit_timer.start()
        else:
            self._mit_timer.stop()

    def _prepare_bilateral(self) -> None:
        self._send_uart("STOP ALL")
        self._send_uart("ZERO ALL")
        self._send_uart("CAN MODE ENABLE")
        if self._slcan.is_connected:
            m1_id = self._spn_m1_rx.value()
            m2_id = self._spn_m2_rx.value()
            for nid in (m1_id, m2_id):
                self._send_special(CMD_MODE_MIT, nid)
                self._send_special(CMD_ZERO_POS, nid)
                self._send_special(CMD_ENABLE, nid)

    def _toggle_bilateral(self, checked: bool) -> None:
        if checked:
            if not self._slcan.is_connected:
                self._btn_teleop.setChecked(False)
                return
            self._chk_mit_loop.setChecked(False)
            self._btn_teleop.setText("停止双轴随动")
            self._teleop_timer.start()
        else:
            self._teleop_timer.stop()
            self._btn_teleop.setText("启动双轴随动")
            if self._slcan.is_connected:
                # Send zero-stiffness safe MIT frames before pausing
                z = pack_mit_cmd(self._mit_range, 0.0, 0.0, 0.0, 0.0, 0.0)
                self._slcan.send_std(self._spn_m1_rx.value(), z)
                self._slcan.send_std(self._spn_m2_rx.value(), z)

    def _step_bilateral(self) -> None:
        if not self._slcan.is_connected:
            self._btn_teleop.setChecked(False)
            return
        m1_id = self._spn_m1_rx.value()
        m2_id = self._spn_m2_rx.value()
        fb1 = self._latest_fb.get(1)
        fb2 = self._latest_fb.get(2)
        if fb1 is None or fb2 is None:
            # Ping both axes with zero stiffness to seed feedback first
            z = pack_mit_cmd(self._mit_range, 0.0, 0.0, 0.0, 0.0, 0.0)
            self._slcan.send_std(m1_id, z)
            self._slcan.send_std(m2_id, z)
            return

        kp = self._tele_kp.value()
        kd = self._tele_kd.value()
        # Symmetric virtual spring-damper coupling between M1 and M2
        p1_cmd = pack_mit_cmd(self._mit_range, fb2["pos_rad"], fb2["vel_rads"], kp, kd, 0.0)
        p2_cmd = pack_mit_cmd(self._mit_range, fb1["pos_rad"], fb1["vel_rads"], kp, kd, 0.0)
        self._slcan.send_std(m1_id, p1_cmd)
        self._slcan.send_std(m2_id, p2_cmd)

    def _on_slcan_frame(self, cid: int, data: bytes) -> None:
        summary = ""
        if 0x200 <= cid < 0x300 and len(data) == 8:
            if data[0] == 0x01:
                summary = f"VER fw={data[1]}.{data[2]}.{data[3]} proto=0x{data[4]:02X} hw=CMFOC{data[5]/10:.1f} ax={data[7]}"
            elif data[0] == 0x02:
                t_c = struct.unpack("b", bytes([data[6]]))[0]
                summary = f"STAT st={data[1]} flt={data[2]} mode={data[3]} vbus={data[5]/10:.1f}V T={t_c}°C auth={data[7]}"
            elif data[0] == 0x03:
                val = struct.unpack("<f", data[2:6])[0]
                summary = f"TARGET ack=0x{data[1]:02X} val={val:.3f}"
            else:
                summary = f"RSP cmd=0x{data[0]:02X}"
        elif cid == self._spn_master.value() and len(data) >= 6:
            fb = unpack_mit_fb(self._mit_range, data)
            if fb:
                mid = fb["motor_id"]
                self._latest_fb[mid] = fb
                lbl = self._lbl_fb_m1 if mid == 1 else (self._lbl_fb_m2 if mid == 2 else None)
                if lbl is not None:
                    lbl.setText(
                        f"M{mid} CAN: p={fb['pos_rad']:+.2f}rad  v={fb['vel_rads']:+.1f}r/s  "
                        f"τ={fb['tau_nm']:+.4f}Nm  T={fb['t_mos_c']}°C"
                    )
                summary = (
                    f"FB M{mid} flt={fb['fault']} pos={fb['pos_rad']:+.3f}rad "
                    f"vel={fb['vel_rads']:+.2f}r/s tau={fb['tau_nm']:+.4f}Nm T={fb['t_mos_c']}°C"
                )
        self._log_can("RX", cid, data, summary)

    def handle_ascii_line(self, line: str) -> None:
        if line.startswith("CAN ") or line.startswith("CANRANGE "):
            prev = self._lbl_can_stat.text()
            if line.startswith("CAN "):
                self._lbl_can_stat.setText(line)
                kv = dict(re.findall(r"([A-Za-z0-9_]+)=([^\s]+)", line))
                if "pos" in kv:
                    self._cmb_posfmt.setCurrentText(kv["pos"])
                if "upload_ms" in kv:
                    try:
                        self._spn_upload.setValue(int(kv["upload_ms"]))
                    except ValueError:
                        pass
            else:
                self._lbl_can_stat.setText(prev + "\n" + line)

    def shutdown(self) -> None:
        self._mit_timer.stop()
        self._teleop_timer.stop()
        self._slcan.disconnect_slcan()
