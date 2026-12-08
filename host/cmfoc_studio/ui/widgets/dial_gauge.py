"""Antialiased vector rotor angle & velocity dial gauge."""

from __future__ import annotations

import math
from typing import Optional

from PySide6.QtCore import QPointF, QRectF, Qt
from PySide6.QtGui import QColor, QFont, QPainter, QPen
from PySide6.QtWidgets import QWidget


class RotorDialGauge(QWidget):
    """Crisp vector mechanical angle dial with live speed readout."""

    def __init__(self, accent_hex: str = "#22D3EE", parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self._accent = QColor(accent_hex)
        self._angle_deg = 0.0
        self._rpm = 0.0
        self._active = False
        self._fault = False
        self.setMinimumSize(108, 108)
        self.setMaximumSize(124, 124)

    def set_reading(self, mech_deg: float, rpm: float, active: bool, fault: bool) -> None:
        self._angle_deg = mech_deg % 360.0
        self._rpm = rpm
        self._active = active
        self._fault = fault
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

        # Outer dark background disc
        p.setPen(QPen(QColor("#1E293B"), 2))
        p.setBrush(QColor("#0B111D"))
        p.drawEllipse(rect)

        # Track arc
        p.setPen(QPen(QColor("#1E293B"), 5, Qt.PenStyle.SolidLine, Qt.PenCapStyle.FlatCap))
        p.drawEllipse(rect.adjusted(5, 5, -5, -5))

        # Active angle arc (clockwise from top 90 deg)
        arc_pen = QPen(ring_color, 5, Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap)
        p.setPen(arc_pen)
        span16 = int(-self._angle_deg * 16.0)
        p.drawArc(rect.adjusted(5, 5, -5, -5), 90 * 16, span16)

        # Cardinal ticks (12 ticks around perimeter)
        for k in range(12):
            ang = math.radians(k * 30.0 - 90.0)
            r0 = r - (11 if k % 3 == 0 else 8)
            r1 = r - 3
            p.setPen(QPen(QColor("#475569") if k % 3 == 0 else QColor("#263147"), 1.5))
            p.drawLine(
                QPointF(cx + r0 * math.cos(ang), cy + r0 * math.sin(ang)),
                QPointF(cx + r1 * math.cos(ang), cy + r1 * math.sin(ang)),
            )

        # Rotor pointer dot on perimeter
        rad = math.radians(self._angle_deg - 90.0)
        px = cx + (r - 5) * math.cos(rad)
        py = cy + (r - 5) * math.sin(rad)
        p.setPen(Qt.PenStyle.NoPen)
        p.setBrush(QColor("#F8FAFC") if self._active else ring_color)
        p.drawEllipse(QPointF(px, py), 4.2, 4.2)

        # Center RPM & angle text
        p.setPen(QColor("#F8FAFC"))
        f_rpm = QFont("Cascadia Mono", 11, QFont.Weight.Bold)
        p.setFont(f_rpm)
        p.drawText(QRectF(cx - r + 8, cy - 16, side - 16, 20), Qt.AlignmentFlag.AlignCenter, f"{self._rpm:+.1f}")

        p.setPen(QColor("#94A3B8"))
        f_deg = QFont("Cascadia Mono", 8)
        p.setFont(f_deg)
        p.drawText(QRectF(cx - r + 8, cy + 4, side - 16, 15), Qt.AlignmentFlag.AlignCenter, f"RPM")
        p.setPen(ring_color)
        p.drawText(QRectF(cx - r + 8, cy + 18, side - 16, 15), Qt.AlignmentFlag.AlignCenter, f"{self._angle_deg:05.1f}°")
        p.end()
