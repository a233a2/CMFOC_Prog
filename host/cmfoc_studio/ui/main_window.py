"""Main Window for CMFOC Studio — Persistent HUD, global E-STOP, and 5 workspace tabs."""

from __future__ import annotations

import re
from typing import List, Optional

from PySide6.QtCore import Qt, QTimer
from PySide6.QtGui import QKeySequence, QShortcut
from PySide6.QtWidgets import (
    QComboBox,
    QFrame,
    QHBoxLayout,
    QLabel,
    QMainWindow,
    QMessageBox,
    QPushButton,
    QTabWidget,
    QVBoxLayout,
    QWidget,
)

from .. import __proto_version__, __release__
from ..protocol.constants import (
    BoardTelemetry,
    DEFAULT_UART_BAUD,
    UART_BAUD_CHOICES,
    parse_board_identity,
)
from ..protocol.uart_link import UartLink, list_uart_ports
from .tabs.calibration_tab import CalibrationTab
from .tabs.can_tab import CanTab
from .tabs.console_tab import ConsoleTab
from .tabs.dashboard_tab import DashboardTab
from .tabs.tuning_tab import TuningTab


class MainWindow(QMainWindow):
    """Top-level CMFOC Studio window."""

    def __init__(self) -> None:
        super().__init__()
        self.setWindowTitle(f"CMFOC Studio  ·  {__release__}  (Proto v{__proto_version__})")
        self.resize(1380, 860)
        self.setMinimumSize(1120, 700)

        self._uart = UartLink(self)
        self._uart.connected_changed.connect(self._on_uart_conn)
        self._uart.line_received.connect(self._on_ascii_line)
        self._uart.telem_batch.connect(self._on_telem_batch)
        self._uart.stats_updated.connect(self._on_link_stats)

        self._last_hud_update = 0.0
        self._hw_rev: Optional[str] = None
        self._fw_ver: Optional[str] = None
        self._mcu_name: Optional[str] = None

        # Verified Save-to-Flash state machine (prevents silent / missed Flash writes)
        self._save_pending = False
        self._save_suppress_popup = False  # For automated headless tests if needed
        self._save_timeout_timer = QTimer(self)
        self._save_timeout_timer.setSingleShot(True)
        self._save_timeout_timer.setInterval(3000)
        self._save_timeout_timer.timeout.connect(self._on_save_timeout)

        self._build_ui()
        self._refresh_ports()

        # Global Spacebar Emergency Stop (unless typing in a text input)
        sc = QShortcut(QKeySequence(Qt.Key.Key_Space), self)
        sc.setContext(Qt.ShortcutContext.WindowShortcut)
        sc.activated.connect(self._on_space_estop)

    def _build_ui(self) -> None:
        central = QWidget()
        self.setCentralWidget(central)
        root = QVBoxLayout(central)
        root.setContentsMargins(0, 0, 0, 0)
        root.setSpacing(0)

        root.addWidget(self._build_hud())

        self._tabs = QTabWidget()
        self._tabs.setDocumentMode(True)
        self.tab_dash = DashboardTab(self._send_cmd)
        self.tab_tune = TuningTab(self._send_cmd)
        self.tab_cal = CalibrationTab(self._send_cmd)
        self.tab_can = CanTab(self._send_cmd)
        self.tab_con = ConsoleTab(self._send_cmd)

        self._tabs.addTab(self.tab_dash, "⚡ 实时监控与示波器")
        self._tabs.addTab(self.tab_tune, "🎛 电机配置与调参")
        self._tabs.addTab(self.tab_cal,  "🧭 校准与补偿")
        self._tabs.addTab(self.tab_can,  "🔗 CAN 总线与 MIT")
        self._tabs.addTab(self.tab_con,  "🖥 诊断与终端")
        root.addWidget(self._tabs, 1)

    def _build_hud(self) -> QFrame:
        hud = QFrame()
        hud.setObjectName("HudBar")
        lay = QHBoxLayout(hud)
        lay.setContentsMargins(12, 8, 12, 8)
        lay.setSpacing(8)

        brand = QLabel("CMFOC Studio")
        brand.setObjectName("BrandTitle")
        lay.addWidget(brand)

        ver = QLabel(f"{__release__}")
        ver.setProperty("class", "Pill")
        lay.addWidget(ver)

        self._pill_hw = QLabel("HW: 未连接")
        self._pill_hw.setProperty("class", "Pill")
        self._pill_hw.setToolTip("当前连接的驱动板硬件版本（连接后自动识别 CMFOC3.0 / CMFOC3.1）")
        lay.addWidget(self._pill_hw)

        self._cmb_port = QComboBox()
        self._cmb_port.setFixedWidth(185)
        lay.addWidget(self._cmb_port)

        b_ref = QPushButton("刷新")
        b_ref.setFixedWidth(48)
        b_ref.setStyleSheet("padding: 5px 4px;")
        b_ref.setToolTip("刷新串口列表")
        b_ref.clicked.connect(self._refresh_ports)
        lay.addWidget(b_ref)

        self._cmb_baud = QComboBox()
        self._cmb_baud.setFixedWidth(115)
        for b in UART_BAUD_CHOICES:
            self._cmb_baud.addItem(f"{b/1e6:.2g}M" if b >= 1000000 else f"{b}", b)
        self._cmb_baud.setCurrentIndex(UART_BAUD_CHOICES.index(DEFAULT_UART_BAUD))
        lay.addWidget(self._cmb_baud)

        self._cmb_rate = QComboBox()
        self._cmb_rate.setFixedWidth(82)
        for hz in (100, 200, 500, 1000):
            self._cmb_rate.addItem(f"{hz} Hz", hz)
        self._cmb_rate.setCurrentIndex(1)  # 200 Hz default
        self._cmb_rate.currentIndexChanged.connect(self._on_rate_changed)
        lay.addWidget(self._cmb_rate)

        self._btn_conn = QPushButton("连接")
        self._btn_conn.setObjectName("PrimaryBtn")
        self._btn_conn.clicked.connect(self._toggle_connect)
        lay.addWidget(self._btn_conn)

        lay.addStretch(1)

        self._pill_vbus = QLabel("24V --")
        self._pill_vbus.setProperty("class", "Pill")
        lay.addWidget(self._pill_vbus)

        self._pill_temp = QLabel("T --°/--°")
        self._pill_temp.setProperty("class", "Pill")
        lay.addWidget(self._pill_temp)

        self._pill_link = QLabel("未连接")
        self._pill_link.setProperty("class", "Pill")
        lay.addWidget(self._pill_link)

        b_estop = QPushButton("⛔ STOP [Space]")
        b_estop.setObjectName("EStopBtn")
        b_estop.clicked.connect(self._trigger_estop)
        lay.addWidget(b_estop)
        return hud

    def _refresh_ports(self) -> None:
        self._cmb_port.clear()
        for dev, label, _pref in list_uart_ports():
            self._cmb_port.addItem(label, dev)

    def _toggle_connect(self) -> None:
        if self._uart.is_connected:
            self._uart.disconnect_port()
        else:
            port = self._cmb_port.currentData()
            baud = int(self._cmb_baud.currentData())
            if port:
                self._uart.connect_port(port, baud)

    @staticmethod
    def _set_pill_class(pill: QLabel, cls: str) -> None:
        if pill.property("class") != cls:
            pill.setProperty("class", cls)
            pill.style().unpolish(pill)
            pill.style().polish(pill)

    def _update_hw_badge(self, hw: Optional[str], connected: bool) -> None:
        base_title = f"CMFOC Studio  ·  {__release__}  (Proto v{__proto_version__})"
        if not connected:
            self._pill_hw.setText("HW: 未连接")
            self._pill_hw.setToolTip("当前连接的驱动板硬件版本（连接后自动识别 CMFOC3.0 / CMFOC3.1）")
            self._set_pill_class(self._pill_hw, "Pill")
            self.setWindowTitle(base_title)
            return
        if not hw:
            self._pill_hw.setText("HW: 识别中...")
            self._pill_hw.setToolTip("正在读取驱动板硬件版本...")
            self._set_pill_class(self._pill_hw, "Pill")
            self.setWindowTitle(base_title)
            return

        self._pill_hw.setText(hw)
        cls = "PillHw31" if "3.1" in hw else "PillHw30"
        self._set_pill_class(self._pill_hw, cls)
        tip_parts = [f"硬件版本: {hw}"]
        if self._fw_ver:
            tip_parts.append(f"固件: v{self._fw_ver}")
        if self._mcu_name:
            tip_parts.append(f"MCU: {self._mcu_name}")
        self._pill_hw.setToolTip("  |  ".join(tip_parts))
        self.setWindowTitle(f"CMFOC Studio  ·  {hw}  ·  {__release__}  (Proto v{__proto_version__})")

    def _on_uart_conn(self, ok: bool, msg: str) -> None:
        self._btn_conn.setText("断开" if ok else "连接")
        self._pill_link.setText(msg)
        cls = "PillOk" if ok else "Pill"
        self._set_pill_class(self._pill_link, cls)
        self.tab_con.append_line(f"[LINK] {msg}")
        self._hw_rev = None
        self._fw_ver = None
        self._mcu_name = None
        if ok:
            self._update_hw_badge(None, connected=True)
            # Query board identity, parameters, CAN state, then start binary telemetry stream
            QTimer.singleShot(80, self._init_handshake)
        else:
            self._save_pending = False
            self._save_timeout_timer.stop()
            self._update_hw_badge(None, connected=False)
            self._pill_vbus.setText("24V --")
            self._pill_temp.setText("T --°/--°")

    def _init_handshake(self) -> None:
        if not self._uart.is_connected:
            return
        hz = int(self._cmb_rate.currentData())
        for cmd in ("VERSION", "BOARD", "STATUS", "PARAMS ALL", "PWMCFG", "COMP ALL", "CAN SHOW", f"TELEM BIN {hz}"):
            self._uart.send_command(cmd)

    def _on_rate_changed(self) -> None:
        if self._uart.is_connected:
            hz = int(self._cmb_rate.currentData())
            self._uart.send_command(f"TELEM BIN {hz}")

    def _send_cmd(self, cmd: str) -> None:
        if cmd.strip().upper() == "SAVE":
            if not self._uart.is_connected:
                if not self._save_suppress_popup:
                    QMessageBox.warning(
                        self,
                        "未连接驱动板",
                        "当前未连接串口，无法保存到板载 Flash。\n请先连接 CMFOC 驱动板后再重试。",
                    )
                return
            self._save_pending = True
            self._save_timeout_timer.start()
            self.tab_con.append_line("[FLASH] 正在写入板载 Bank 1 Flash，等待驱动板校验确认...")
        self._uart.send_command(cmd)

    def _on_save_timeout(self) -> None:
        if not self._save_pending:
            return
        self._save_pending = False
        self.tab_con.append_line("[FLASH] ⚠ 保存超时：3 秒内未收到驱动板 OK SAVED 回执！")
        if not self._save_suppress_popup:
            QMessageBox.warning(
                self,
                "保存到 Flash 超时",
                "已发送 SAVE 指令，但 3 秒内未收到驱动板的写入确认回执（OK SAVED）。\n\n"
                "参数可能【未能成功保存】到 Flash，请检查串口连接后重试。",
            )

    def _handle_flash_save_reply(self, line: str) -> None:
        if line.startswith("OK SAVED"):
            was_pending = self._save_pending
            self._save_pending = False
            self._save_timeout_timer.stop()
            kv = dict(re.findall(r"([A-Za-z0-9_]+)=([^\s]+)", line))
            addr = kv.get("addr", "0x08200000")
            saves = kv.get("saves", "?")
            # Trigger BOARD readback so cached Flash info stays strictly in sync
            self._uart.send_command("BOARD")
            if was_pending and not self._save_suppress_popup:
                QMessageBox.information(
                    self,
                    "已保存到 Flash",
                    "驱动板已完成 Bank 1 Flash 擦写、CRC32 与 64-bit ECC 校验，参数已掉电保存！\n\n"
                    f"• 存储地址：{addr}\n"
                    f"• 累计写入次数：第 {saves} 次\n"
                    "• 持久化范围：双轴电机模型 / PID / 限幅 / 零偏 / 补偿、CAN 配置、PWM 频率与死区",
                )
        elif self._save_pending and line.startswith("ERR STOP_BEFORE_SAVE"):
            self._save_pending = False
            self._save_timeout_timer.stop()
            if not self._save_suppress_popup:
                QMessageBox.warning(
                    self,
                    "保存被拒绝：电机正在运行",
                    "驱动板拒绝了本次 Flash 写入（ERR STOP_BEFORE_SAVE）。\n\n"
                    "为确保 Flash 擦写期间功率级安全，请先点击「停止 / STOP」让双路电机停机，"
                    "然后再重新点击「保存到 Flash」！",
                )
        elif self._save_pending and line.startswith("ERR SAVE_FAIL"):
            self._save_pending = False
            self._save_timeout_timer.stop()
            if not self._save_suppress_popup:
                QMessageBox.critical(
                    self,
                    "保存到 Flash 失败",
                    f"驱动板写入 Bank 1 Flash 时返回硬件错误：\n\n{line}\n\n"
                    "参数未能保存，请检查供电稳定后重试。",
                )

    def _on_space_estop(self) -> None:
        fw = self.focusWidget()
        if fw is not None and fw.__class__.__name__ in ("HistoryLineEdit", "QLineEdit"):
            return
        self._trigger_estop()

    def _trigger_estop(self) -> None:
        self._uart.send_command("STOP ALL")
        self.tab_con.append_line("[E-STOP] Sent STOP ALL")

    def _on_ascii_line(self, line: str) -> None:
        self.tab_con.append_line(line)
        self._handle_flash_save_reply(line)
        ident = parse_board_identity(line)
        if ident:
            if "fw" in ident:
                self._fw_ver = ident["fw"]
            if "mcu" in ident:
                self._mcu_name = ident["mcu"]
            if "hw" in ident:
                self._hw_rev = ident["hw"]
                self._update_hw_badge(self._hw_rev, connected=True)
            elif self._hw_rev:
                self._update_hw_badge(self._hw_rev, connected=True)
        self.tab_dash.handle_ascii_line(line)
        self.tab_tune.handle_ascii_line(line)
        self.tab_cal.handle_ascii_line(line)
        self.tab_can.handle_ascii_line(line)

    def _on_telem_batch(self, batch: List[BoardTelemetry]) -> None:
        self.tab_dash.on_telemetry_batch(batch)
        last = batch[-1]
        self.tab_cal.update_sensor_types(last.axes[0].sensor_type, last.axes[1].sensor_type)
        if (last.host_time - self._last_hud_update) >= 0.15:
            self._last_hud_update = last.host_time
            self._pill_vbus.setText(f"{last.vbus_v:.2f}V")
            self._pill_temp.setText(f"{last.t1_c:.1f}° / {last.t2_c:.1f}°")

    def _on_link_stats(self, fps: float, crc_err: int, seq_gaps: int, kbps: int) -> None:
        self._pill_link.setText(f"{fps:.0f}Hz · {kbps}k · ERR:{crc_err}")
        cls = "PillOk" if (crc_err == 0 and fps > 1.0) else "PillWarn"
        if self._pill_link.property("class") != cls:
            self._pill_link.setProperty("class", cls)
            self._pill_link.style().unpolish(self._pill_link)
            self._pill_link.style().polish(self._pill_link)

    def closeEvent(self, event) -> None:
        self.tab_dash.scope.stop_csv()
        self.tab_can.shutdown()
        self._uart.disconnect_port()
        super().closeEvent(event)
