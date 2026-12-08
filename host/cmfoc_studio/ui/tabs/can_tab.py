"""CAN Bus Tab — Board CAN0 Configuration + Live Direct USB-CAN (CANable SLCAN) Controller."""

from __future__ import annotations

import re
import struct
import time
from typing import Callable, Optional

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
    pack_mit_cmd,
    unpack_mit_fb,
)


class CanTab(QWidget):
    """Dual-pane CAN workbench: left = board CAN0 config via UART, right = live SLCAN tester."""

    def __init__(self, send_uart: Callable[[str], None], parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self._send_uart = send_uart
        self._slcan = SlcanLink(self)
        self._slcan.connected_changed.connect(self._on_slcan_conn)
        self._slcan.frame_received.connect(self._on_slcan_frame)
        self._mit_range = MIT_PRESETS["2208"]
        self._build_ui()
        self._refresh_slcan_ports()

        self._mit_timer = QTimer(self)
        self._mit_timer.setInterval(50)  # 20 Hz continuous MIT stream
        self._mit_timer.timeout.connect(self._send_mit_once)

    def _build_ui(self) -> None:
        lay = QHBoxLayout(self)
        lay.setContentsMargins(10, 10, 10, 10)
        lay.setSpacing(10)

        splitter = QSplitter(Qt.Orientation.Horizontal)
        splitter.addWidget(self._build_board_can_pane())
        splitter.addWidget(self._build_slcan_live_pane())
        splitter.setStretchFactor(0, 1)
        splitter.setStretchFactor(1, 1)
        lay.addWidget(splitter)

    def _build_board_can_pane(self) -> QFrame:
        f = QFrame()
        f.setProperty("class", "Card")
        v = QVBoxLayout(f)
        v.setContentsMargins(14, 12, 14, 12)
        v.setSpacing(10)

        t = QLabel("板载 CAN0 协议配置（通过串口下发 · CMFOC CAN v1.0）")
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
        g.addWidget(QLabel("Master 反馈 ID:"), 0, 2)
        g.addWidget(self._spn_master, 0, 3)

        g.addWidget(QLabel("M1 接收 ID:"), 1, 0)
        g.addWidget(self._spn_m1_rx, 1, 1)
        g.addWidget(QLabel("M2 接收 ID:"), 1, 2)
        g.addWidget(self._spn_m2_rx, 1, 3)

        g.addWidget(QLabel("MIT 量程预设:"), 2, 0)
        g.addWidget(self._cmb_preset, 2, 1)
        g.addWidget(QLabel("反馈位置格式:"), 2, 2)
        g.addWidget(self._cmb_posfmt, 2, 3)

        g.addWidget(QLabel("主动上传周期:"), 3, 0)
        g.addWidget(self._spn_upload, 3, 1)
        g.addWidget(QLabel("看门狗超时:"), 3, 2)
        g.addWidget(self._spn_timeout, 3, 3)
        v.addLayout(g)

        r1 = QHBoxLayout()
        b_read = QPushButton("↻ 读取 CAN 状态")
        b_read.clicked.connect(lambda: self._send_uart("CAN SHOW"))
        b_apply = QPushButton("应用 CAN 配置")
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
        b_auth_en = QPushButton("授权 CAN 运动 (ENABLE)")
        b_auth_en.setObjectName("SuccessBtn")
        b_auth_en.clicked.connect(lambda: self._send_uart("CAN MODE ENABLE"))
        b_auth_dis = QPushButton("撤销 CAN 授权 (DISABLE)")
        b_auth_dis.setObjectName("WarnBtn")
        b_auth_dis.clicked.connect(lambda: self._send_uart("CAN MODE DISABLE"))
        b_lb = QPushButton("硬件回环自检")
        b_lb.clicked.connect(lambda: self._send_uart("CAN LOOPBACK"))
        b_fb = QPushButton("发一次反馈")
        b_fb.clicked.connect(lambda: self._send_uart("CAN FEEDBACK"))
        r2.addWidget(b_auth_en)
        r2.addWidget(b_auth_dis)
        r2.addWidget(b_lb)
        r2.addWidget(b_fb)
        v.addLayout(r2)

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
        if self._tbl.rowCount() >= 80:
            self._tbl.removeRow(0)
        row = self._tbl.rowCount()
        self._tbl.insertRow(row)
        ts = time.strftime("%H:%M:%S")
        for col, text in enumerate([ts, direction, f"0x{cid:03X}", data.hex(" ").upper(), summary]):
            self._tbl.setItem(row, col, QTableWidgetItem(text))
        self._tbl.scrollToBottom()

    def _send_special(self, payload: bytes) -> None:
        cid = self._node_id()
        if self._slcan.send_std(cid, payload):
            self._log_can("TX", cid, payload, f"Special 0x{payload[-1]:02X}")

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
            self._mit_timer.start()
        else:
            self._mit_timer.stop()

    def _on_slcan_frame(self, cid: int, data: bytes) -> None:
        summary = ""
        if 0x200 <= cid < 0x300 and len(data) == 8:
            if data[0] == 0x01:
                summary = f"VER fw={data[1]}.{data[2]}.{data[3]} proto=0x{data[4]:02X} hw=CMFOC{data[5]/10:.1f} ax={data[7]}"
            elif data[0] == 0x02:
                t_c = struct.unpack("b", bytes([data[6]]))[0]
                summary = f"STAT st={data[1]} flt={data[2]} mode={data[3]} vbus={data[5]/10:.1f}V T={t_c}°C auth={data[7]}"
            else:
                summary = f"RSP cmd=0x{data[0]:02X}"
        elif cid == self._spn_master.value() and len(data) >= 6:
            fb = unpack_mit_fb(self._mit_range, data)
            if fb:
                summary = (
                    f"FB M{fb['motor_id']} flt={fb['fault']} pos={fb['pos_rad']:+.3f}rad "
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
        self._slcan.disconnect_slcan()
