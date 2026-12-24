"""Custom high-craft QPainter widgets for CMFOC Firmware Flasher."""

from __future__ import annotations

import math
from pathlib import Path
from typing import Optional

from PySide6.QtCore import QPointF, QRectF, Qt, QTimer, Signal
from PySide6.QtGui import (
    QColor,
    QDragEnterEvent,
    QDropEvent,
    QFont,
    QFontMetrics,
    QLinearGradient,
    QPainter,
    QPainterPath,
    QPen,
    QRadialGradient,
)
from PySide6.QtWidgets import (
    QFrame,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QSizePolicy,
    QVBoxLayout,
    QWidget,
)

from ..core.config import APP_VERSION, FirmwareTrack


class FocWaveHeader(QFrame):
    """Hero header with live 3-phase sinusoidal FOC wave backdrop and hardware status pills."""

    probeClicked = Signal()
    settingsClicked = Signal()
    updateClicked = Signal()

    def __init__(self, parent: Optional[QWidget] = None):
        super().__init__(parent)
        self.setFixedHeight(84)
        self._phase = 0.0
        self._pulse = 0.0
        self._dap_connected = False
        self._dap_busy = False

        layout = QHBoxLayout(self)
        layout.setContentsMargins(22, 12, 22, 12)
        layout.setSpacing(14)

        # Brand block
        brand_col = QVBoxLayout()
        brand_col.setSpacing(2)

        title_row = QHBoxLayout()
        title_row.setSpacing(10)
        self.title_lbl = QLabel("CMFOC FIRMWARE FLASHER")
        self.title_lbl.setStyleSheet(
            "font-size: 19px; font-weight: 900; color: #f8fafc; letter-spacing: 1.2px; background: transparent;"
        )
        ver_pill = QLabel("GD32F527RM · DAPLink")
        ver_pill.setObjectName("BadgeCyan")

        self.update_btn = QPushButton(f"v{APP_VERSION} · 检查更新")
        self.update_btn.setObjectName("VerUpdateBtn")
        self.update_btn.setCursor(Qt.PointingHandCursor)
        self.update_btn.setToolTip("点击检查 CMFOC Flasher 的 GitHub 最新版本")
        self.update_btn.clicked.connect(self.updateClicked.emit)

        title_row.addWidget(self.title_lbl)
        title_row.addWidget(ver_pill)
        title_row.addWidget(self.update_btn)
        title_row.addStretch()

        sub_lbl = QLabel("双核心 GitHub 云端固件同步 · CMFOC_Prog 原始伺服 / Simulink XCP 科研套件 · 离线烧录")
        sub_lbl.setStyleSheet("color: #8aa2c0; font-size: 12px; background: transparent;")
        brand_col.addLayout(title_row)
        brand_col.addWidget(sub_lbl)
        layout.addLayout(brand_col, 1)

        # Right status & action pills
        self.dap_pill = QPushButton("  ●  未检测 DAPLink")
        self.dap_pill.setCursor(Qt.PointingHandCursor)
        self.dap_pill.setToolTip("点击立即探测 DAPLink (CMSIS-DAP) 与 GD32F527RM")
        self.dap_pill.clicked.connect(self.probeClicked.emit)
        self._update_dap_style("idle", "点击检测 DAPLink")

        self.net_pill = QLabel("GitHub 就绪")
        self.net_pill.setObjectName("BadgeMuted")
        self.net_pill.setFixedHeight(28)
        self.net_pill.setAlignment(Qt.AlignCenter)

        self.settings_btn = QPushButton("⚙ 设置")
        self.settings_btn.setCursor(Qt.PointingHandCursor)
        self.settings_btn.setFixedHeight(34)
        self.settings_btn.clicked.connect(self.settingsClicked.emit)

        layout.addWidget(self.net_pill, 0, Qt.AlignVCenter)
        layout.addWidget(self.dap_pill, 0, Qt.AlignVCenter)
        layout.addWidget(self.settings_btn, 0, Qt.AlignVCenter)

        self._timer = QTimer(self)
        self._timer.timeout.connect(self._tick)
        self._timer.start(40)  # 25 FPS smooth subtle wave

    def _tick(self) -> None:
        self._phase = (self._phase + 0.045) % (2 * math.pi)
        self._pulse = (self._pulse + 0.08) % (2 * math.pi)
        self.update()

    def set_dap_status(self, state: str, text: str) -> None:
        """state: 'idle' | 'probing' | 'connected' | 'error'"""
        self._dap_connected = state == "connected"
        self._dap_busy = state == "probing"
        self._update_dap_style(state, text)

    def _update_dap_style(self, state: str, text: str) -> None:
        if state == "connected":
            self.dap_pill.setText(f"●  {text}")
            self.dap_pill.setStyleSheet(
                "QPushButton { background: rgba(16, 185, 129, 0.16); color: #6ee7b7; "
                "border: 1px solid rgba(52, 211, 153, 0.5); border-radius: 17px; "
                "padding: 6px 14px; font-weight: 700; font-size: 12px; }"
                "QPushButton:hover { background: rgba(16, 185, 129, 0.26); }"
            )
        elif state == "probing":
            self.dap_pill.setText(f"◌  {text}")
            self.dap_pill.setStyleSheet(
                "QPushButton { background: rgba(56, 189, 248, 0.16); color: #7dd3fc; "
                "border: 1px solid rgba(56, 189, 248, 0.45); border-radius: 17px; "
                "padding: 6px 14px; font-weight: 700; font-size: 12px; }"
            )
        elif state == "error":
            self.dap_pill.setText(f"●  {text}")
            self.dap_pill.setStyleSheet(
                "QPushButton { background: rgba(244, 63, 94, 0.16); color: #fda4af; "
                "border: 1px solid rgba(251, 113, 133, 0.45); border-radius: 17px; "
                "padding: 6px 14px; font-weight: 700; font-size: 12px; }"
                "QPushButton:hover { background: rgba(244, 63, 94, 0.26); }"
            )
        else:
            self.dap_pill.setText(f"○  {text}")
            self.dap_pill.setStyleSheet(
                "QPushButton { background: rgba(148, 163, 184, 0.12); color: #cbd5e1; "
                "border: 1px solid rgba(148, 184, 224, 0.25); border-radius: 17px; "
                "padding: 6px 14px; font-weight: 600; font-size: 12px; }"
                "QPushButton:hover { background: rgba(56, 189, 248, 0.15); border-color: rgba(56, 189, 248, 0.45); }"
            )

    def set_network_status(self, online: bool, label: str) -> None:
        self.net_pill.setText(label)
        self.net_pill.setObjectName("BadgeEmerald" if online else "BadgeAmber")
        self.net_pill.style().unpolish(self.net_pill)
        self.net_pill.style().polish(self.net_pill)

    def set_update_available(self, new_version: Optional[str]) -> None:
        if new_version:
            self.update_btn.setText(f"⬆ v{new_version} · 立即更新")
            self.update_btn.setObjectName("VerUpdateAvailBtn")
            self.update_btn.setToolTip(f"发现新版 CMFOC Flasher v{new_version}（当前 v{APP_VERSION}），点击下载并覆盖重启")
        else:
            self.update_btn.setText(f"v{APP_VERSION} · 检查更新")
            self.update_btn.setObjectName("VerUpdateBtn")
            self.update_btn.setToolTip("当前已是最新版本（点击重新检查 GitHub 更新）")
        self.update_btn.style().unpolish(self.update_btn)
        self.update_btn.style().polish(self.update_btn)

    def paintEvent(self, event) -> None:  # noqa: N802
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        w, h = self.width(), self.height()

        # Deep sapphire gradient
        grad = QLinearGradient(0, 0, w, h)
        grad.setColorAt(0.0, QColor(9, 22, 44))
        grad.setColorAt(0.55, QColor(13, 30, 58))
        grad.setColorAt(1.0, QColor(8, 19, 38))
        p.fillRect(self.rect(), grad)

        # Ambient radial glow
        glow = QRadialGradient(w * 0.18, h * 0.3, w * 0.35)
        glow.setColorAt(0.0, QColor(56, 189, 248, 36))
        glow.setColorAt(1.0, QColor(56, 189, 248, 0))
        p.fillRect(self.rect(), glow)

        # Subtle 3-phase sinusoidal FOC field waves
        waves = [
            (0.0, QColor(56, 189, 248, 42), 1.6),
            (2.0 * math.pi / 3.0, QColor(52, 211, 153, 34), 1.4),
            (4.0 * math.pi / 3.0, QColor(129, 140, 248, 30), 1.3),
        ]
        amp = h * 0.22
        mid_y = h * 0.62
        step = 10
        for offset, color, pen_w in waves:
            path = QPainterPath()
            for x in range(0, w + step, step):
                t = (x / max(w, 1)) * 3.2 * math.pi - self._phase + offset
                y = mid_y + math.sin(t) * amp
                if x == 0:
                    path.moveTo(x, y)
                else:
                    path.lineTo(x, y)
            p.setPen(QPen(color, pen_w))
            p.drawPath(path)

        # Bottom luminous hairline
        line_grad = QLinearGradient(0, 0, w, 0)
        line_grad.setColorAt(0.0, QColor(56, 189, 248, 120))
        line_grad.setColorAt(0.5, QColor(52, 211, 153, 90))
        line_grad.setColorAt(1.0, QColor(148, 184, 224, 30))
        p.setPen(QPen(line_grad, 1.2))
        p.drawLine(0, h - 1, w, h - 1)


class TrackCard(QFrame):
    """Selectable glassmorphic card for switching between Prog, XCP, and Local Offline tracks."""

    clicked = Signal(str)

    def __init__(self, track: FirmwareTrack, parent: Optional[QWidget] = None):
        super().__init__(parent)
        self.track = track
        self._selected = False
        self._hovered = False
        self.setCursor(Qt.PointingHandCursor)
        self.setMinimumHeight(96)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Fixed)

        layout = QVBoxLayout(self)
        layout.setContentsMargins(16, 12, 16, 12)
        layout.setSpacing(5)

        top = QHBoxLayout()
        top.setSpacing(8)
        self.badge_lbl = QLabel(track.badge_text)
        self.badge_lbl.setStyleSheet(
            f"background: {self._rgba(track.accent_hex, 0.16)}; color: {track.accent_hex}; "
            f"border: 1px solid {self._rgba(track.accent_hex, 0.4)}; border-radius: 7px; "
            f"padding: 2px 8px; font-size: 10px; font-weight: 800; letter-spacing: 0.6px;"
        )
        self.meta_lbl = QLabel("待同步" if track.default_repo else "随时可用")
        self.meta_lbl.setStyleSheet("color: #7c93b0; font-size: 11px; background: transparent;")
        top.addWidget(self.badge_lbl)
        top.addStretch()
        top.addWidget(self.meta_lbl)

        self.title_lbl = QLabel(track.title)
        self.title_lbl.setStyleSheet("font-size: 14.5px; font-weight: 800; color: #f8fafc; background: transparent;")

        self.sub_lbl = QLabel(track.subtitle)
        self.sub_lbl.setStyleSheet("font-size: 11.5px; color: #94aec9; background: transparent;")

        layout.addLayout(top)
        layout.addWidget(self.title_lbl)
        layout.addWidget(self.sub_lbl)

    @staticmethod
    def _rgba(hex_color: str, alpha: float) -> str:
        c = QColor(hex_color)
        return f"rgba({c.red()}, {c.green()}, {c.blue()}, {alpha:.2f})"

    def set_selected(self, selected: bool) -> None:
        self._selected = selected
        self.update()

    def set_meta_text(self, text: str) -> None:
        self.meta_lbl.setText(text)

    def enterEvent(self, event) -> None:  # noqa: N802
        self._hovered = True
        self.update()
        super().enterEvent(event)

    def leaveEvent(self, event) -> None:  # noqa: N802
        self._hovered = False
        self.update()
        super().leaveEvent(event)

    def mousePressEvent(self, event) -> None:  # noqa: N802
        if event.button() == Qt.LeftButton:
            self.clicked.emit(self.track.key)
        super().mousePressEvent(event)

    def paintEvent(self, event) -> None:  # noqa: N802
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        rect = QRectF(self.rect()).adjusted(1, 1, -1, -1)
        accent = QColor(self.track.accent_hex)

        path = QPainterPath()
        path.addRoundedRect(rect, 14, 14)

        if self._selected:
            bg = QLinearGradient(0, 0, rect.width(), rect.height())
            bg.setColorAt(0.0, QColor(accent.red(), accent.green(), accent.blue(), 38))
            bg.setColorAt(1.0, QColor(14, 28, 52, 235))
            p.fillPath(path, bg)
            p.setPen(QPen(QColor(accent.red(), accent.green(), accent.blue(), 195), 1.6))
            p.drawPath(path)

            # Luminous top accent bar
            bar = QRectF(rect.left() + 18, rect.top() + 1, rect.width() - 36, 2.5)
            p.setPen(Qt.NoPen)
            p.setBrush(accent)
            p.drawRoundedRect(bar, 1.2, 1.2)
        else:
            bg_alpha = 225 if self._hovered else 195
            p.fillPath(path, QColor(12, 25, 46, bg_alpha))
            border_color = (
                QColor(accent.red(), accent.green(), accent.blue(), 110)
                if self._hovered
                else QColor(148, 184, 224, 38)
            )
            p.setPen(QPen(border_color, 1.1))
            p.drawPath(path)


class CircularGauge(QWidget):
    """Animated circular progress gauge for download/verify/flash telemetry."""

    def __init__(self, parent: Optional[QWidget] = None):
        super().__init__(parent)
        self.setMinimumSize(196, 196)
        self.setMaximumHeight(220)
        self._target_val = 0.0
        self._display_val = 0.0
        self._pulse_phase = 0.0
        self._state = "idle"  # idle | active | success | error
        self._stage_text = "准备就绪"
        self._sub_text = "选择固件并点击烧录"
        self._accent = QColor("#38bdf8")

        self._anim_timer = QTimer(self)
        self._anim_timer.timeout.connect(self._animate)
        self._anim_timer.start(25)

    def set_accent(self, hex_color: str) -> None:
        self._accent = QColor(hex_color)
        self.update()

    def set_progress(self, value: float, stage: str, sub: str = "", state: str = "active") -> None:
        self._target_val = max(0.0, min(100.0, float(value)))
        self._stage_text = stage
        if sub is not None:
            self._sub_text = sub
        self._state = state
        self.update()

    def reset_idle(self, sub: str = "选择固件并点击烧录") -> None:
        self._target_val = 0.0
        self._state = "idle"
        self._stage_text = "准备就绪"
        self._sub_text = sub
        self.update()

    def _animate(self) -> None:
        need_repaint = False
        diff = self._target_val - self._display_val
        if abs(diff) > 0.15:
            self._display_val += diff * 0.24
            need_repaint = True
        elif self._display_val != self._target_val:
            self._display_val = self._target_val
            need_repaint = True
        if self._state == "active":
            self._pulse_phase = (self._pulse_phase + 0.12) % (2.0 * math.pi)
            need_repaint = True
        if need_repaint:
            self.update()

    def paintEvent(self, event) -> None:  # noqa: N802
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)

        w, h = self.width(), self.height()
        size = min(w, h) - 24
        cx, cy = w / 2.0, h / 2.0
        rect = QRectF(cx - size / 2.0, cy - size / 2.0, size, size)

        if self._state == "success":
            ring_color = QColor("#34d399")
        elif self._state == "error":
            ring_color = QColor("#fb7185")
        else:
            ring_color = self._accent

        # Outer subtle halo
        halo = QRadialGradient(QPointF(cx, cy), size * 0.62)
        halo_alpha = 52 if self._state in ("active", "success", "error") else 22
        halo.setColorAt(0.45, QColor(ring_color.red(), ring_color.green(), ring_color.blue(), halo_alpha))
        halo.setColorAt(1.0, QColor(ring_color.red(), ring_color.green(), ring_color.blue(), 0))
        p.setPen(Qt.NoPen)
        p.setBrush(halo)
        p.drawEllipse(QPointF(cx, cy), size * 0.62, size * 0.62)

        # Inner dark disc
        p.setBrush(QColor(7, 17, 33, 220))
        p.setPen(QPen(QColor(148, 184, 224, 30), 1.2))
        p.drawEllipse(rect.adjusted(10, 10, -10, -10))

        # Track ring
        track_pen = QPen(QColor(148, 184, 224, 28), 9.0, Qt.SolidLine, Qt.RoundCap)
        p.setPen(track_pen)
        p.setBrush(Qt.NoBrush)
        p.drawArc(rect.adjusted(6, 6, -6, -6), 0, 360 * 16)

        # Active progress arc
        arc_rect = rect.adjusted(6, 6, -6, -6)
        if self._display_val > 0.5:
            span = -int((self._display_val / 100.0) * 360 * 16)
            arc_pen = QPen(ring_color, 9.5, Qt.SolidLine, Qt.RoundCap)
            p.setPen(arc_pen)
            p.drawArc(arc_rect, 90 * 16, span)

            # Subtle pulsing glow tip at arc head while active
            if self._state == "active":
                angle_rad = math.radians(90.0 - (self._display_val / 100.0) * 360.0)
                r_mid = arc_rect.width() / 2.0
                tip_x = cx + r_mid * math.cos(angle_rad)
                tip_y = cy - r_mid * math.sin(angle_rad)
                pulse_r = 7.0 + 2.5 * math.sin(self._pulse_phase)
                tip_glow = QRadialGradient(QPointF(tip_x, tip_y), pulse_r * 1.9)
                tip_glow.setColorAt(0.0, QColor(255, 255, 255, 220))
                tip_glow.setColorAt(0.45, QColor(ring_color.red(), ring_color.green(), ring_color.blue(), 170))
                tip_glow.setColorAt(1.0, QColor(ring_color.red(), ring_color.green(), ring_color.blue(), 0))
                p.setPen(Qt.NoPen)
                p.setBrush(tip_glow)
                p.drawEllipse(QPointF(tip_x, tip_y), pulse_r * 1.9, pulse_r * 1.9)

        # Center percentage / icon text (elided cleanly within inner disc)
        inner_text_w = max(100, int(size * 0.72))
        p.setPen(QColor("#f8fafc"))
        if self._state == "success":
            main_txt = "100%"
        elif self._state == "error":
            main_txt = "FAIL"
            p.setPen(QColor("#fda4af"))
        elif self._state == "idle":
            main_txt = "READY"
            p.setPen(ring_color)
        else:
            main_txt = f"{int(round(self._display_val))}%"

        f_big = QFont("Segoe UI", 22 if main_txt not in ("READY", "FAIL") else 18, QFont.Bold)
        p.setFont(f_big)
        p.drawText(QRectF(cx - inner_text_w / 2.0, cy - 32, inner_text_w, 36), Qt.AlignCenter, main_txt)

        f_stage = QFont("Microsoft YaHei UI", 9, QFont.DemiBold)
        p.setFont(f_stage)
        p.setPen(QColor("#cbd5e1"))
        stage_elided = QFontMetrics(f_stage).elidedText(self._stage_text, Qt.ElideRight, inner_text_w)
        p.drawText(QRectF(cx - inner_text_w / 2.0, cy + 7, inner_text_w, 22), Qt.AlignCenter, stage_elided)

        f_sub = QFont("JetBrains Mono", 8)
        p.setFont(f_sub)
        p.setPen(QColor("#7dd3fc" if self._state == "active" else "#7c93b0"))
        sub_elided = QFontMetrics(f_sub).elidedText(self._sub_text, Qt.ElideMiddle, inner_text_w - 8)
        p.drawText(QRectF(cx - (inner_text_w - 8) / 2.0, cy + 28, inner_text_w - 8, 20), Qt.AlignCenter, sub_elided)


class DropZoneWidget(QFrame):
    """Drag-and-drop file selector for offline .hex / .bin / .elf firmware images."""

    fileSelected = Signal(str)
    browseRequested = Signal()

    def __init__(self, parent: Optional[QWidget] = None):
        super().__init__(parent)
        self.setAcceptDrops(True)
        self.setCursor(Qt.PointingHandCursor)
        self.setMinimumHeight(136)
        self._dragging = False
        self._file_path: Optional[Path] = None

        layout = QVBoxLayout(self)
        layout.setContentsMargins(18, 18, 18, 18)
        layout.setSpacing(6)
        layout.setAlignment(Qt.AlignCenter)

        self.icon_lbl = QLabel("⬆")
        self.icon_lbl.setAlignment(Qt.AlignCenter)
        self.icon_lbl.setStyleSheet(
            "font-size: 26px; color: #f59e0b; background: transparent; font-weight: 700;"
        )

        self.title_lbl = QLabel("拖拽固件文件到此处，或点击浏览选择")
        self.title_lbl.setAlignment(Qt.AlignCenter)
        self.title_lbl.setStyleSheet("font-size: 13.5px; font-weight: 700; color: #f8fafc; background: transparent;")

        self.detail_lbl = QLabel("支持 .hex / .bin / .elf · 断网离线可直接通过 DAPLink 烧录")
        self.detail_lbl.setAlignment(Qt.AlignCenter)
        self.detail_lbl.setWordWrap(True)
        self.detail_lbl.setStyleSheet("font-size: 11.5px; color: #8aa2c0; background: transparent;")

        layout.addWidget(self.icon_lbl)
        layout.addWidget(self.title_lbl)
        layout.addWidget(self.detail_lbl)

    def set_file(self, path: Optional[Path], sha_short: str = "") -> None:
        self._file_path = path
        if path and path.is_file():
            size_kb = path.stat().st_size / 1024.0
            self.icon_lbl.setText("✓")
            self.icon_lbl.setStyleSheet("font-size: 24px; color: #34d399; background: transparent; font-weight: 800;")
            self.title_lbl.setText(path.name)
            sha_part = f" · SHA256 {sha_short}" if sha_short else ""
            self.detail_lbl.setText(f"{size_kb:.1f} KB · {path.suffix.upper()}{sha_part}\n{path.parent}")
        else:
            self.icon_lbl.setText("⬆")
            self.icon_lbl.setStyleSheet("font-size: 26px; color: #f59e0b; background: transparent; font-weight: 700;")
            self.title_lbl.setText("拖拽固件文件到此处，或点击浏览选择")
            self.detail_lbl.setText("支持 .hex / .bin / .elf · 断网离线可直接通过 DAPLink 烧录")
        self.update()

    def mousePressEvent(self, event) -> None:  # noqa: N802
        if event.button() == Qt.LeftButton:
            self.browseRequested.emit()
        super().mousePressEvent(event)

    def dragEnterEvent(self, event: QDragEnterEvent) -> None:  # noqa: N802
        if event.mimeData().hasUrls():
            for url in event.mimeData().urls():
                if url.isLocalFile() and Path(url.toLocalFile()).suffix.lower() in (".hex", ".bin", ".elf"):
                    self._dragging = True
                    self.update()
                    event.acceptProposedAction()
                    return
        event.ignore()

    def dragLeaveEvent(self, event) -> None:  # noqa: N802
        self._dragging = False
        self.update()
        super().dragLeaveEvent(event)

    def dropEvent(self, event: QDropEvent) -> None:  # noqa: N802
        self._dragging = False
        self.update()
        for url in event.mimeData().urls():
            if url.isLocalFile():
                p = Path(url.toLocalFile())
                if p.suffix.lower() in (".hex", ".bin", ".elf"):
                    self.fileSelected.emit(str(p))
                    event.acceptProposedAction()
                    return
        event.ignore()

    def paintEvent(self, event) -> None:  # noqa: N802
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        rect = QRectF(self.rect()).adjusted(2, 2, -2, -2)
        path = QPainterPath()
        path.addRoundedRect(rect, 14, 14)

        if self._dragging:
            p.fillPath(path, QColor(245, 158, 11, 34))
            pen = QPen(QColor("#fbbf24"), 2.0, Qt.DashLine)
        elif self._file_path and self._file_path.is_file():
            p.fillPath(path, QColor(16, 185, 129, 18))
            pen = QPen(QColor(52, 211, 153, 140), 1.5, Qt.SolidLine)
        else:
            p.fillPath(path, QColor(9, 20, 38, 175))
            pen = QPen(QColor(245, 158, 11, 115), 1.5, Qt.DashLine)

        p.setPen(pen)
        p.drawPath(path)
