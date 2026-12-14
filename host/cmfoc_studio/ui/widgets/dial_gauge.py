"""GPU-accelerated 60 FPS silky-smooth vector rotor angle & velocity dial gauge."""

from __future__ import annotations

import math
from typing import Optional

from PySide6.QtCore import QPointF, QRectF, Qt
from PySide6.QtGui import (
    QBrush,
    QColor,
    QConicalGradient,
    QFont,
    QPainter,
    QPainterPath,
    QPen,
    QRadialGradient,
    QSurfaceFormat,
)
from PySide6.QtWidgets import QWidget

try:
    from PySide6.QtOpenGLWidgets import QOpenGLWidget

    _DIAL_BASE = QOpenGLWidget
    _HAS_OPENGL = True
except Exception:
    _DIAL_BASE = QWidget
    _HAS_OPENGL = False

from ..theme import BG_CARD


class RotorDialGauge(_DIAL_BASE):  # type: ignore[misc]
    """60 FPS GPU-accelerated rotor dial with smooth kinematic integration & luminous comet tail."""

    def __init__(self, accent_hex: str = "#22D3EE", parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self._accent = QColor(accent_hex)
        self._bg_card = QColor(BG_CARD)
        self._display_deg = 0.0
        self._real_deg = 0.0
        self._rpm_smooth = 0.0
        self._rpm_target = 0.0
        self._spin_blend = 0.0  # 0 = static angle lock, 1 = continuous smooth kinematic spin
        self._active = False
        self._fault = False

        if _HAS_OPENGL:
            try:
                fmt = QSurfaceFormat.defaultFormat()
                if fmt.samples() < 4:
                    fmt.setSamples(4)
                fmt.setSwapBehavior(QSurfaceFormat.SwapBehavior.DoubleBuffer)
                fmt.setSwapInterval(1)
                self.setFormat(fmt)
                self.setUpdateBehavior(QOpenGLWidget.UpdateBehavior.NoPartialUpdate)
            except Exception:
                pass

        self.setMinimumSize(112, 112)
        self.setMaximumSize(126, 126)

    @property
    def is_gpu_accelerated(self) -> bool:
        return _HAS_OPENGL

    def feed_sample(self, mech_deg: float, rpm: float, active: bool, fault: bool) -> None:
        """Update target telemetry state without forcing an immediate repaint."""
        self._real_deg = mech_deg % 360.0
        self._rpm_target = rpm
        self._active = active
        self._fault = fault

    def tick_animation(self, dt_s: float) -> None:
        """Advance smooth kinematic display state at 60 FPS using exact elapsed dt."""
        dt = max(0.001, min(0.05, float(dt_s)))

        # Critically smooth velocity tracking (tau ~ 110 ms) for silky acceleration & readout
        alpha_v = 1.0 - math.exp(-dt * 9.0)
        self._rpm_smooth += alpha_v * (self._rpm_target - self._rpm_smooth)

        # Smoothly blend between static mechanical angle and continuous kinematic rotation
        abs_rpm = abs(self._rpm_smooth)
        target_blend = 1.0 if (self._active and abs_rpm >= 3.0) else 0.0
        alpha_b = 1.0 - math.exp(-dt * 10.0)
        self._spin_blend += alpha_b * (target_blend - self._spin_blend)

        if self._active and abs_rpm >= 1.0:
            # Smooth non-linear visual spin curve:
            # 1:1 true speed at low RPM, gracefully compressed via tanh at high RPM
            # so 1500-5000 RPM motors spin briskly without 60 Hz stroboscopic aliasing.
            vis_rpm = 210.0 * math.tanh(self._rpm_smooth / 260.0)
            self._display_deg = (self._display_deg + vis_rpm * 6.0 * dt) % 360.0
        else:
            # Smooth shortest-path ease toward actual mechanical angle when stopped/holding
            diff = ((self._real_deg - self._display_deg + 180.0) % 360.0) - 180.0
            ease = 1.0 - math.exp(-dt * 14.0)
            self._display_deg = (self._display_deg + diff * ease) % 360.0

        self.update()

    def paintEvent(self, _event) -> None:
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing, True)
        p.setRenderHint(QPainter.RenderHint.SmoothPixmapTransform, True)
        p.setRenderHint(QPainter.RenderHint.TextAntialiasing, True)

        # Seamless dark card backdrop (eliminates OpenGL framebuffer clear seam)
        p.fillRect(self.rect(), self._bg_card)

        w, h = float(self.width()), float(self.height())
        side = min(w, h) - 10.0
        cx, cy = w * 0.5, h * 0.5
        r = side * 0.5
        center = QPointF(cx, cy)
        rect = QRectF(cx - r, cy - r, side, side)

        ring_color = (
            QColor("#EF4444")
            if self._fault
            else (self._accent if self._active else QColor("#475569"))
        )

        # Subtle outer radial depth disc
        disc_grad = QRadialGradient(center, r)
        disc_grad.setColorAt(0.0, QColor("#10192B"))
        disc_grad.setColorAt(0.78, QColor("#0B111D"))
        disc_grad.setColorAt(1.0, QColor("#080D17"))
        p.setPen(QPen(QColor("#1E293B"), 1.6))
        p.setBrush(QBrush(disc_grad))
        p.drawEllipse(rect)

        # 12 subtle stator compass ticks so rotation reads clearly at a glance
        tick_pen = QPen(QColor("#26354D"), 1.2, Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap)
        p.setPen(tick_pen)
        r_tick_in = r - 11.5
        r_tick_out = r - 8.5
        for k in range(12):
            ang = math.radians(k * 30.0 - 90.0)
            ca, sa = math.cos(ang), math.sin(ang)
            p.drawLine(
                QPointF(cx + r_tick_in * ca, cy + r_tick_in * sa),
                QPointF(cx + r_tick_out * ca, cy + r_tick_out * sa),
            )

        # Base circular track
        inner = rect.adjusted(5.5, 5.5, -5.5, -5.5)
        p.setPen(QPen(QColor("#1B263B"), 5.0, Qt.PenStyle.SolidLine, Qt.PenCapStyle.FlatCap))
        p.setBrush(Qt.BrushStyle.NoBrush)
        p.drawEllipse(inner)

        # Floating-point precision arc (zero 1/16 deg integer stutter)
        qt_head = (90.0 - self._display_deg) % 360.0
        if self._spin_blend > 0.05:
            speed_norm = min(1.0, abs(self._rpm_smooth) / 400.0)
            tail_deg = (45.0 + 115.0 * speed_norm) * self._spin_blend
            tail_deg = max(18.0, min(165.0, tail_deg))
            span = tail_deg if self._rpm_smooth >= 0.0 else -tail_deg

            grad = QConicalGradient(center, qt_head)
            c_bright = QColor(ring_color)
            c_bright.setAlpha(245)
            c_mid = QColor(ring_color)
            c_mid.setAlpha(110)
            c_fade = QColor(ring_color)
            c_fade.setAlpha(0)
            frac = tail_deg / 360.0
            if span >= 0.0:
                grad.setColorAt(0.0, c_bright)
                grad.setColorAt(frac * 0.45, c_mid)
                grad.setColorAt(min(0.99, frac), c_fade)
                grad.setColorAt(1.0, c_fade)
            else:
                grad.setColorAt(0.0, c_fade)
                grad.setColorAt(max(0.01, 1.0 - frac), c_fade)
                grad.setColorAt(1.0 - frac * 0.45, c_mid)
                grad.setColorAt(1.0, c_bright)

            path = QPainterPath()
            path.arcMoveTo(inner, qt_head)
            path.arcTo(inner, qt_head, span)
            arc_pen = QPen(QBrush(grad), 5.2, Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap)
            p.setPen(arc_pen)
            p.drawPath(path)
        else:
            path = QPainterPath()
            path.arcMoveTo(inner, 90.0)
            path.arcTo(inner, 90.0, -self._display_deg)
            arc_pen = QPen(ring_color, 5.0, Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap)
            p.setPen(arc_pen)
            p.drawPath(path)

        # Rotor pointer tip + soft GPU radial glow halo
        rad = math.radians(self._display_deg - 90.0)
        tip_r = r - 5.5
        px = cx + tip_r * math.cos(rad)
        py = cy + tip_r * math.sin(rad)
        tip_pt = QPointF(px, py)

        if self._active or self._fault:
            glow = QRadialGradient(tip_pt, 10.5)
            g0 = QColor(ring_color)
            g0.setAlpha(165)
            g1 = QColor(ring_color)
            g1.setAlpha(0)
            glow.setColorAt(0.0, g0)
            glow.setColorAt(1.0, g1)
            p.setPen(Qt.PenStyle.NoPen)
            p.setBrush(QBrush(glow))
            p.drawEllipse(tip_pt, 10.5, 10.5)

        p.setPen(Qt.PenStyle.NoPen)
        p.setBrush(QColor("#F8FAFC") if self._active else ring_color)
        p.drawEllipse(tip_pt, 3.8, 3.8)

        # Center RPM & mechanical angle readout
        p.setPen(QColor("#F8FAFC"))
        p.setFont(QFont("Cascadia Mono", 11, QFont.Weight.Bold))
        p.drawText(
            QRectF(cx - r + 8.0, cy - 17.0, side - 16.0, 20.0),
            Qt.AlignmentFlag.AlignCenter,
            f"{self._rpm_smooth:+.1f}",
        )

        p.setPen(QColor("#94A3B8"))
        p.setFont(QFont("Cascadia Mono", 8))
        p.drawText(
            QRectF(cx - r + 8.0, cy + 3.0, side - 16.0, 15.0),
            Qt.AlignmentFlag.AlignCenter,
            "RPM",
        )

        p.setPen(ring_color)
        p.drawText(
            QRectF(cx - r + 8.0, cy + 17.0, side - 16.0, 15.0),
            Qt.AlignmentFlag.AlignCenter,
            f"{self._display_deg:05.1f}°",
        )
        p.end()
