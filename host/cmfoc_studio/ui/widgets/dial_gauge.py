"""Silky-smooth vector rotor angle & velocity dial gauge with kinematic animation."""

from __future__ import annotations

import math
from typing import Optional

from PySide6.QtCore import QPointF, QRectF, Qt
from PySide6.QtGui import QColor, QFont, QPainter, QPen
from PySide6.QtWidgets import QWidget


class RotorDialGauge(QWidget):
    """Lightweight vector rotor dial driven by smooth kinematic integration when running."""

    def __init__(self, accent_hex: str = "#22D3EE", parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self._accent = QColor(accent_hex)
        self._display_deg = 0.0
        self._real_deg = 0.0
        self._rpm_smooth = 0.0
        self._rpm_target = 0.0
        self._active = False
        self._fault = False
        self._sim_mode = True  # Smooth kinematic angle animation when running (zero jitter/stutter)
        self.setMinimumSize(108, 108)
        self.setMaximumSize(124, 124)

    def set_sim_mode(self, enabled: bool) -> None:
        self._sim_mode = enabled

    def feed_sample(self, mech_deg: float, rpm: float, active: bool, fault: bool) -> None:
        """Update target telemetry state without forcing an immediate repaint."""
        self._real_deg = mech_deg % 360.0
        self._rpm_target = rpm
        self._active = active
        self._fault = fault

    def tick_animation(self, dt_s: float) -> None:
        """Advance smooth kinematic display state at a fixed 25 FPS UI cadence."""
        # Low-pass filter RPM for readable center readout & smooth visual rotation
        alpha = min(1.0, dt_s * 6.0)
        self._rpm_smooth += alpha * (self._rpm_target - self._rpm_smooth)

        if self._sim_mode and self._active and abs(self._rpm_smooth) >= 2.0:
            # Pure smooth kinematic integration: 1 RPM = 6 deg/s (cap visual spin so needle stays pleasing)
            vis_rpm = max(-180.0, min(180.0, self._rpm_smooth))
            self._display_deg = (self._display_deg + vis_rpm * 6.0 * dt_s) % 360.0
        else:
            # Smooth shortest-path ease toward actual static mechanical angle
            diff = ((self._real_deg - self._display_deg + 180.0) % 360.0) - 180.0
            self._display_deg = (self._display_deg + diff * min(1.0, dt_s * 12.0)) % 360.0
        self.update()

    def paintEvent(self, _event) -> None:
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)

        w, h = self.width(), self.height()
        side = min(w, h) - 10
        cx, cy = w * 0.5, h * 0.5
        r = side * 0.5
        rect = QRectF(cx - r, cy - r, side, side)

        ring_color = QColor("#EF4444") if self._fault else (self._accent if self._active else QColor("#475569"))

        # Outer dark disc & track
        p.setPen(QPen(QColor("#1E293B"), 2))
        p.setBrush(QColor("#0B111D"))
        p.drawEllipse(rect)

        inner = rect.adjusted(5, 5, -5, -5)
        p.setPen(QPen(QColor("#1E293B"), 5, Qt.PenStyle.SolidLine, Qt.PenCapStyle.FlatCap))
        p.drawEllipse(inner)

        # Active arc (60 deg comet tail when spinning fast in sim mode, full angle arc when static)
        arc_pen = QPen(ring_color, 5, Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap)
        p.setPen(arc_pen)
        if self._sim_mode and self._active and abs(self._rpm_smooth) >= 2.0:
            tail_deg = 70.0 if self._rpm_smooth >= 0.0 else -70.0
            start16 = int((90.0 - self._display_deg) * 16.0)
            span16 = int(tail_deg * 16.0)
            p.drawArc(inner, start16, span16)
        else:
            p.drawArc(inner, 90 * 16, int(-self._display_deg * 16.0))

        # Rotor pointer dot
        rad = math.radians(self._display_deg - 90.0)
        px = cx + (r - 5) * math.cos(rad)
        py = cy + (r - 5) * math.sin(rad)
        p.setPen(Qt.PenStyle.NoPen)
        p.setBrush(QColor("#F8FAFC") if self._active else ring_color)
        p.drawEllipse(QPointF(px, py), 4.2, 4.2)

        # Center RPM & angle readout
        p.setPen(QColor("#F8FAFC"))
        p.setFont(QFont("Cascadia Mono", 11, QFont.Weight.Bold))
        p.drawText(QRectF(cx - r + 8, cy - 16, side - 16, 20), Qt.AlignmentFlag.AlignCenter, f"{self._rpm_smooth:+.1f}")

        p.setPen(QColor("#94A3B8"))
        p.setFont(QFont("Cascadia Mono", 8))
        p.drawText(QRectF(cx - r + 8, cy + 4, side - 16, 15), Qt.AlignmentFlag.AlignCenter, "RPM")
        p.setPen(ring_color)
        p.drawText(QRectF(cx - r + 8, cy + 18, side - 16, 15), Qt.AlignmentFlag.AlignCenter, f"{self._display_deg:05.1f}°")
        p.end()
