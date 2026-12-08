"""Diagnostics & Console Tab — Live board diagnostics + interactive ASCII CLI terminal."""

from __future__ import annotations

from typing import Callable, List, Optional

from PySide6.QtCore import Qt
from PySide6.QtGui import QKeyEvent
from PySide6.QtWidgets import (
    QFrame,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QPlainTextEdit,
    QPushButton,
    QVBoxLayout,
    QWidget,
)


class HistoryLineEdit(QLineEdit):
    """Command input box supporting Up/Down history recall."""

    def __init__(self, parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self._history: List[str] = []
        self._idx = 0

    def push_history(self, cmd: str) -> None:
        if cmd and (not self._history or self._history[-1] != cmd):
            self._history.append(cmd)
        self._idx = len(self._history)

    def keyPressEvent(self, event: QKeyEvent) -> None:
        if event.key() == Qt.Key.Key_Up and self._history:
            self._idx = max(0, self._idx - 1)
            self.setText(self._history[self._idx])
            return
        if event.key() == Qt.Key.Key_Down and self._history:
            self._idx = min(len(self._history), self._idx + 1)
            self.setText(self._history[self._idx] if self._idx < len(self._history) else "")
            return
        super().keyPressEvent(event)


class ConsoleTab(QWidget):
    """Board health snapshot + interactive ASCII serial console."""

    def __init__(self, send_cmd: Callable[[str], None], parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self._send = send_cmd
        self._build_ui()

    def _build_ui(self) -> None:
        lay = QVBoxLayout(self)
        lay.setContentsMargins(10, 10, 10, 10)
        lay.setSpacing(10)

        # Quick diagnostic command chips
        chips = QHBoxLayout()
        chips.setSpacing(6)
        lbl = QLabel("快捷诊断:")
        lbl.setProperty("class", "SectionTitle")
        chips.addWidget(lbl)
        for cmd in ("VERSION", "BOARD", "STATUS", "PARAMS ALL", "ENCDIAG", "CAN SHOW", "HELP"):
            b = QPushButton(cmd)
            b.setProperty("class", "PresetBtn")
            b.clicked.connect(lambda _c, c=cmd: self._exec_cmd(c))
            chips.addWidget(b)
        chips.addStretch(1)
        b_clr = QPushButton("清空日志")
        b_clr.clicked.connect(self._clear_log)
        chips.addWidget(b_clr)
        lay.addLayout(chips)

        # Board summary card
        summary = QFrame()
        summary.setProperty("class", "Card")
        sl = QVBoxLayout(summary)
        sl.setContentsMargins(12, 8, 12, 8)
        self._lbl_ver = QLabel("固件信息: 等待连接...")
        self._lbl_ver.setProperty("class", "MonoValue")
        self._lbl_board = QLabel("板级状态: --")
        self._lbl_board.setWordWrap(True)
        self._lbl_board.setProperty("class", "Muted")
        sl.addWidget(self._lbl_ver)
        sl.addWidget(self._lbl_board)
        lay.addWidget(summary)

        # Log output (bounded block count prevents memory growth during 24h+ runs!)
        self._log = QPlainTextEdit()
        self._log.setReadOnly(True)
        self._log.setMaximumBlockCount(1500)
        lay.addWidget(self._log, 1)

        # Fixed bottom command input
        inp_row = QHBoxLayout()
        inp_row.setSpacing(8)
        self._inp = HistoryLineEdit()
        self._inp.setPlaceholderText("输入 ASCII 命令（例如 STATUS / RPM 1 60 / HELP），回车发送，↑/↓ 翻阅历史...")
        self._inp.returnPressed.connect(self._on_submit)
        inp_row.addWidget(self._inp, 1)

        b_send = QPushButton("发送")
        b_send.setObjectName("PrimaryBtn")
        b_send.clicked.connect(self._on_submit)
        inp_row.addWidget(b_send)
        lay.addLayout(inp_row)

    def _clear_log(self) -> None:
        self._log.clear()

    def _exec_cmd(self, cmd: str) -> None:
        self.append_line(f">> {cmd}")
        self._send(cmd)

    def _on_submit(self) -> None:
        cmd = self._inp.text().strip()
        if not cmd:
            return
        self._inp.push_history(cmd)
        self._inp.clear()
        self._exec_cmd(cmd)

    def append_line(self, line: str) -> None:
        self._log.appendPlainText(line)
        if line.startswith("VERSION "):
            self._lbl_ver.setText(line)
        elif line.startswith("BOARD "):
            self._lbl_board.setText(line)
