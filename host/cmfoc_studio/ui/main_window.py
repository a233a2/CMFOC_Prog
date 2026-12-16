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

from .. import __proto_version__, __release__, __version__
from ..protocol.constants import (
    BoardTelemetry,
    DEFAULT_UART_BAUD,
    UART_BAUD_CHOICES,
    parse_board_identity,
    parse_hpmode_reply,
)
from ..protocol.uart_link import UartLink, list_uart_ports
from .tabs.calibration_tab import CalibrationTab
from .tabs.can_tab import CanTab
from .tabs.console_tab import ConsoleTab
from .tabs.dashboard_tab import DashboardTab
from .tabs.tuning_tab import TuningTab
from .widgets.hp_dialog import HighPowerSafetyDialog


class MainWindow(QMainWindow):
    """Top-level CMFOC Studio window."""

    def __init__(self) -> None:
        super().__init__()
        self.setWindowTitle(f"CMFOC Studio v{__version__}  ·  {__release__}  (Proto v{__proto_version__})")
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

        # High-Power Mode live state (always boots OFF on board cold-start)
        self._hp_mode = False
        self._hp_apply_preset_pending = False
        self._hp_suppress_popup = False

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
        self.tab_tune = TuningTab(self._send_cmd, on_toggle_hp=self._on_toggle_hp_mode)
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

        ver = QLabel(f"v{__version__}")
        ver.setProperty("class", "Pill")
        ver.setToolTip(f"{__release__}  ·  Proto v{__proto_version__}")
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

        self._btn_hp = QPushButton("⚡ 标准功率")
        self._btn_hp.setObjectName("HpBtnOff")
        self._btn_hp.setToolTip(
            "点击切换高功率模式 (HPMODE)：解锁至 Iq≤7.0A / OCP≤7.8A / 单轴135W / 净225W / 80°C软降额 / 95°C停机"
        )
        self._btn_hp.clicked.connect(self._on_toggle_hp_mode)
        lay.addWidget(self._btn_hp)

        self._pill_pwr = QLabel("0.0 W")
        self._pill_pwr.setProperty("class", "Pill")
        self._pill_pwr.setToolTip("实时双轴净电功率 P1+P2（对拖发电回馈为负值抵消；单轴功率见下方卡片）")
        lay.addWidget(self._pill_pwr)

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
        base_title = f"CMFOC Studio v{__version__}  ·  {__release__}  (Proto v{__proto_version__})"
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
        hp_tag = "  ·  [🔥 高功率模式]" if self._hp_mode else ""
        self.setWindowTitle(f"CMFOC Studio v{__version__}  ·  {hw}{hp_tag}  (Proto v{__proto_version__})")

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
            self._hp_apply_preset_pending = False
            self._set_hp_ui_state(False)
            self._update_hw_badge(None, connected=False)
            self._pill_pwr.setText("0.0 W")
            self._set_pill_class(self._pill_pwr, "Pill")
            self._pill_vbus.setText("24V --")
            self._pill_temp.setText("T --°/--°")

    def _init_handshake(self) -> None:
        if not self._uart.is_connected:
            return
        hz = int(self._cmb_rate.currentData())
        for cmd in ("VERSION", "BOARD", "HPMODE", "STATUS", "PARAMS ALL", "PWMCFG", "COMP ALL", "CAN SHOW", f"TELEM BIN {hz}"):
            self._uart.send_command(cmd)

    def _set_hp_ui_state(self, enabled: bool) -> None:
        self._hp_mode = bool(enabled)
        if self._hp_mode:
            self._btn_hp.setText("🔥 高功率 ON")
            self._btn_hp.setObjectName("HpBtnOn")
            self._btn_hp.setToolTip(
                "当前处于高功率模式 (HPMODE=1)：Iq≤7.0A · OCP≤7800mA · 单轴135W / 净225W · "
                "Vbus≤29.5V · 80°C热降额 / 95°C硬停机 · 双轴故障联锁。点击可切回标准安全模式。"
            )
        else:
            self._btn_hp.setText("⚡ 标准功率")
            self._btn_hp.setObjectName("HpBtnOff")
            self._btn_hp.setToolTip(
                "当前处于标准安全模式 (Iq≤2.0A / OCP≤3.5A / 85°C停机)。点击弹出安全确认并解锁高功率模式。"
            )
        self._btn_hp.style().unpolish(self._btn_hp)
        self._btn_hp.style().polish(self._btn_hp)
        self.tab_tune.set_hp_mode_visual(self._hp_mode)
        self.tab_dash.set_hp_mode(self._hp_mode)
        if self._hw_rev:
            self._update_hw_badge(self._hw_rev, connected=True)

    def _on_toggle_hp_mode(self) -> None:
        if not self._uart.is_connected:
            if not self._hp_suppress_popup:
                QMessageBox.warning(
                    self,
                    "未连接驱动板",
                    "请先连接 CMFOC 驱动板，再切换高功率模式。",
                )
            return
        if self._hp_mode:
            self._hp_apply_preset_pending = False
            self._uart.send_command("HPMODE 0")
            self._uart.send_command("BOARD")
            self._uart.send_command("PARAMS ALL")
            return
        dlg = HighPowerSafetyDialog(self._hw_rev, self)
        if dlg.exec() == HighPowerSafetyDialog.DialogCode.Accepted:
            self._hp_apply_preset_pending = dlg.apply_recommended_limits
            self._uart.send_command("HPMODE 1")
            self._uart.send_command("BOARD")

    def _handle_hpmode_reply(self, line: str) -> None:
        if line.startswith("ERR STOP_BEFORE_HPMODE"):
            self._hp_apply_preset_pending = False
            if not self._hp_suppress_popup:
                QMessageBox.warning(
                    self,
                    "请先停机再切换功率模式",
                    "驱动板拒绝了功率模式切换（ERR STOP_BEFORE_HPMODE）。\n\n"
                    "请先点击「停止 / STOP」让双路电机停机后再开启或关闭高功率模式。",
                )
            return
        hp = parse_hpmode_reply(line)
        if not hp:
            return
        en = hp.get("en") == "1"
        self._set_hp_ui_state(en)
        if line.startswith("OK HPMODE ") and en and self._hp_apply_preset_pending:
            self._hp_apply_preset_pending = False
            # Apply safe high-power starter limits: Iq=6.00A, Vlim=12.5V, OCP=7500mA
            self._uart.send_command("LIMIT ALL 6.00 12.5 7500")
            self._uart.send_command("PARAMS ALL")
            self.tab_con.append_line(
                "[HPMODE] 已解锁高功率模式，并自动同步双轴推荐起手限幅：Iq=6.00A · Vlim=12.5V · OCP=7500mA"
            )
        elif line.startswith("OK HPMODE ") and not en:
            self._uart.send_command("PARAMS ALL")
            self.tab_con.append_line("[HPMODE] 已切回标准安全模式 (Iq≤2.00A · OCP≤3500mA · 85°C)")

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
        self._handle_hpmode_reply(line)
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
            if last.hp_mode != self._hp_mode:
                self._set_hp_ui_state(last.hp_mode)
            p_net = last.net_power_w
            p1 = last.axes[0].elec_power_w
            p2 = last.axes[1].elec_power_w
            if last.thermal_derate:
                self._pill_pwr.setText(f"🔥降额 · {p_net:+.1f}W")
                self._set_pill_class(self._pill_pwr, "PillWarn")
            elif last.hp_mode:
                self._pill_pwr.setText(f"Pnet {p_net:+.1f}W")
                self._set_pill_class(self._pill_pwr, "PillHpOn" if (abs(p1) > 40.0 or abs(p2) > 40.0) else "Pill")
            else:
                self._pill_pwr.setText(f"{p_net:+.1f}W")
                self._set_pill_class(self._pill_pwr, "Pill")
            self._pill_pwr.setToolTip(
                f"M1: {p1:+.1f} W  |  M2: {p2:+.1f} W  |  净母线功率: {p_net:+.1f} W"
                + ("  |  ⚠ 温度超 80°C，已自动线性热降额" if last.thermal_derate else "")
            )
            self._pill_vbus.setText(f"{last.vbus_v:.2f}V")
            self._pill_temp.setText(f"{last.t1_c:.1f}° / {last.t2_c:.1f}°")
            tmax = max(last.t1_c, last.t2_c)
            t_cls = "PillFault" if tmax >= 88.0 else ("PillWarn" if tmax >= 75.0 else "Pill")
            self._set_pill_class(self._pill_temp, t_cls)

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
