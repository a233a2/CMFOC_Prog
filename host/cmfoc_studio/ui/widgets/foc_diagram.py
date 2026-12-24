"""Minimalist interactive FOC block diagram widget for CMFOC Studio TuningTab.

Clicking any block selects that control stage (Position, Speed, Current,
PWM/Power, Motor/Safety, or Feedback/Observer) so TuningTab reveals only the
matching parameter panel below.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, List, Optional

from PySide6.QtCore import QPointF, QRectF, Qt, Signal
from PySide6.QtGui import QBrush, QColor, QFont, QMouseEvent, QPainter, QPainterPath, QPen, QPolygonF
from PySide6.QtWidgets import QSizePolicy, QWidget

from ..theme import BG_CARD, BORDER, M1_CYAN, M2_AMBER, OK_GREEN, TEXT_MAIN, TEXT_MUTED


@dataclass
class _BlockSpec:
    key: str
    title: str
    subtitle: str
    accent: str
    tooltip: str


class FocDiagramWidget(QWidget):
    """Clickable, minimalist Obsidian-Lab vector FOC control architecture schematic."""

    module_selected = Signal(str)

    def __init__(self, parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self.setMouseTracking(True)
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
        self.setMinimumHeight(168)
        self.setMaximumHeight(176)

        self._selected: str = "fb"
        self._hovered: Optional[str] = None
        self._rects: Dict[str, QRectF] = {}

        self._blocks: Dict[str, _BlockSpec] = {
            "pos": _BlockSpec(
                key="pos",
                title="位置 / MIT",
                subtitle="PD · Kp=12",
                accent="#38BDF8",
                tooltip="点击配置位置环 PD 与限速参数",
            ),
            "spd": _BlockSpec(
                key="spd",
                title="速度环",
                subtitle="PI · 2500/s",
                accent="#22D3EE",
                tooltip="点击配置速度环算法（PI，预留 ADRC/MFPCC 扩展）与斜坡参数",
            ),
            "cur": _BlockSpec(
                key="cur",
                title="电流环 dq",
                subtitle="IMC · 250Hz",
                accent="#818CF8",
                tooltip="点击配置 dq 电流环 IMC 带宽 / 手动 PI 与前馈解耦",
            ),
            "pwm": _BlockSpec(
                key="pwm",
                title="调制 / PWM",
                subtitle="20kHz · 500ns",
                accent="#34D399",
                tooltip="点击配置 PWM 载波频率、硬件死区与调制/功率级",
            ),
            "motor": _BlockSpec(
                key="motor",
                title="电机与安全",
                subtitle="7PP · 0.50A",
                accent="#F59E0B",
                tooltip="点击配置电机本体模型（Rs/Ls/Flux/自动辨识）与安全保护限幅",
            ),
            "fb": _BlockSpec(
                key="fb",
                title="反馈源 & 观测器",
                subtitle="有感 · AS5600",
                accent=M1_CYAN,
                tooltip="点击切换有感/无感模式，并配置对应编码器或无感观测器",
            ),
        }

    def selected_module(self) -> str:
        return self._selected

    def set_selected(self, key: str, emit_signal: bool = False) -> None:
        if key not in self._blocks:
            return
        if self._selected != key:
            self._selected = key
            self.update()
        if emit_signal:
            self.module_selected.emit(key)

    def set_badge(self, key: str, subtitle: str, accent: Optional[str] = None, title: Optional[str] = None) -> None:
        spec = self._blocks.get(key)
        if spec is None:
            return
        changed = False
        if spec.subtitle != subtitle:
            spec.subtitle = subtitle
            changed = True
        if accent is not None and spec.accent != accent:
            spec.accent = accent
            changed = True
        if title is not None and spec.title != title:
            spec.title = title
            changed = True
        if changed:
            self.update()

    def _compute_layout(self) -> Dict[str, QRectF]:
        w = float(max(self.width(), 640))
        h = float(self.height())
        pad_x = 18.0
        top_y = 14.0
        box_h = 56.0
        gap_x = max(24.0, min(42.0, (w - 2.0 * pad_x) * 0.042))
        usable_w = w - 2.0 * pad_x - 4.0 * gap_x
        box_w = max(92.0, usable_w / 5.0)

        keys_top: List[str] = ["pos", "spd", "cur", "pwm", "motor"]
        rects: Dict[str, QRectF] = {}
        x = pad_x
        for k in keys_top:
            rects[k] = QRectF(x, top_y, box_w, box_h)
            x += box_w + gap_x

        # Bottom centered wide feedback / observer node spanning below spd..pwm
        fb_h = 54.0
        fb_y = min(h - fb_h - 14.0, top_y + box_h + 38.0)
        fb_x0 = rects["spd"].left() + box_w * 0.15
        fb_x1 = rects["pwm"].right() - box_w * 0.15
        fb_w = max(240.0, fb_x1 - fb_x0)
        fb_x = 0.5 * (rects["spd"].left() + rects["pwm"].right()) - 0.5 * fb_w
        rects["fb"] = QRectF(fb_x, fb_y, fb_w, fb_h)
        return rects

    def _hit_test(self, pos: QPointF) -> Optional[str]:
        for key, rect in self._rects.items():
            if rect.contains(pos):
                return key
        return None

    def mouseMoveEvent(self, event: QMouseEvent) -> None:
        hit = self._hit_test(event.position())
        if hit != self._hovered:
            self._hovered = hit
            if hit is not None:
                self.setCursor(Qt.CursorShape.PointingHandCursor)
                self.setToolTip(self._blocks[hit].tooltip)
            else:
                self.unsetCursor()
                self.setToolTip("点击框图中的任意控制模块，在下方查看并调整对应参数")
            self.update()
        super().mouseMoveEvent(event)

    def leaveEvent(self, event) -> None:  # type: ignore[override]
        if self._hovered is not None:
            self._hovered = None
            self.unsetCursor()
            self.update()
        super().leaveEvent(event)

    def mousePressEvent(self, event: QMouseEvent) -> None:
        if event.button() == Qt.MouseButton.LeftButton:
            hit = self._hit_test(event.position())
            if hit is not None:
                self._selected = hit
                self.update()
                self.module_selected.emit(hit)
                event.accept()
                return
        super().mousePressEvent(event)

    @staticmethod
    def _draw_arrow_head(p: QPainter, tip: QPointF, direction: str, color: QColor) -> None:
        sz = 5.5
        if direction == "right":
            pts = [tip, QPointF(tip.x() - sz * 1.3, tip.y() - sz * 0.72), QPointF(tip.x() - sz * 1.3, tip.y() + sz * 0.72)]
        elif direction == "left":
            pts = [tip, QPointF(tip.x() + sz * 1.3, tip.y() - sz * 0.72), QPointF(tip.x() + sz * 1.3, tip.y() + sz * 0.72)]
        elif direction == "up":
            pts = [tip, QPointF(tip.x() - sz * 0.72, tip.y() + sz * 1.3), QPointF(tip.x() + sz * 0.72, tip.y() + sz * 1.3)]
        else:
            pts = [tip, QPointF(tip.x() - sz * 0.72, tip.y() - sz * 1.3), QPointF(tip.x() + sz * 0.72, tip.y() - sz * 1.3)]
        p.setPen(Qt.PenStyle.NoPen)
        p.setBrush(QBrush(color))
        p.drawPolygon(QPolygonF(pts))

    def paintEvent(self, event) -> None:  # type: ignore[override]
        del event
        self._rects = self._compute_layout()
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing, True)
        p.setRenderHint(QPainter.RenderHint.TextAntialiasing, True)

        # Subtle schematic canvas backdrop
        bg_rect = QRectF(0.5, 0.5, self.width() - 1.0, self.height() - 1.0)
        p.setPen(QPen(QColor("#1E293B"), 1.0))
        p.setBrush(QBrush(QColor("#0D1320")))
        p.drawRoundedRect(bg_rect, 10.0, 10.0)

        # 1. Forward signal arrows between top blocks
        wire_col = QColor("#475569")
        lbl_col = QColor("#64748B")
        small_font = QFont("Cascadia Mono", 8)
        p.setFont(small_font)

        forward_links = [
            ("pos", "spd", "ω*"),
            ("spd", "cur", "Iq*"),
            ("cur", "pwm", "Vd,Vq"),
            ("pwm", "motor", "PWM"),
        ]
        for src, dst, label in forward_links:
            r0 = self._rects[src]
            r1 = self._rects[dst]
            y = r0.center().y()
            x0 = r0.right() + 2.0
            x1 = r1.left() - 2.0
            p.setPen(QPen(wire_col, 1.5))
            p.drawLine(QPointF(x0, y), QPointF(x1 - 4.0, y))
            self._draw_arrow_head(p, QPointF(x1, y), "right", wire_col)
            p.setPen(lbl_col)
            p.drawText(QRectF(x0, y - 18.0, x1 - x0, 14.0), Qt.AlignmentFlag.AlignCenter, label)

        # 2. Feedback return bus: Motor bottom -> FB right, FB left -> pos/spd/cur bottom
        r_motor = self._rects["motor"]
        r_fb = self._rects["fb"]
        fb_active = self._selected == "fb"
        fb_col = QColor(self._blocks["fb"].accent if fb_active else "#3B526B")
        fb_pen = QPen(fb_col, 1.6 if fb_active else 1.4)

        # Right side: motor bottom -> down -> left into fb right
        p.setPen(fb_pen)
        p.setBrush(Qt.BrushStyle.NoBrush)
        p_m = QPointF(r_motor.center().x(), r_motor.bottom() + 2.0)
        y_fb = r_fb.center().y()
        path_r = QPainterPath(p_m)
        path_r.lineTo(p_m.x(), y_fb)
        path_r.lineTo(r_fb.right() + 6.0, y_fb)
        p.drawPath(path_r)
        self._draw_arrow_head(p, QPointF(r_fb.right() + 2.0, y_fb), "left", fb_col)
        p.setPen(lbl_col)
        p.drawText(
            QRectF(r_fb.right() + 8.0, y_fb - 17.0, max(50.0, p_m.x() - r_fb.right() - 12.0), 14.0),
            Qt.AlignmentFlag.AlignCenter,
            "Iabc / 传感器",
        )

        # Left side: fb left -> left rail -> branch up into pos, spd, cur
        rail_y = r_fb.top() - 16.0
        fb_left_exit = QPointF(r_fb.left() - 2.0, y_fb)
        x_pos = self._rects["pos"].center().x()
        x_spd = self._rects["spd"].center().x()
        x_cur = self._rects["cur"].center().x()

        p.setPen(fb_pen)
        p.setBrush(Qt.BrushStyle.NoBrush)
        # Main return line from fb.left() left to x_pos, then up to pos bottom
        path_l = QPainterPath(fb_left_exit)
        path_l.lineTo(x_pos, y_fb)
        path_l.lineTo(x_pos, self._rects["pos"].bottom() + 6.0)
        p.drawPath(path_l)
        self._draw_arrow_head(p, QPointF(x_pos, self._rects["pos"].bottom() + 2.0), "up", fb_col)

        # Horizontal tap rail at rail_y branching up into spd and cur
        p.setPen(fb_pen)
        p.drawLine(QPointF(x_pos, rail_y), QPointF(x_cur, rail_y))
        for bx, key in ((x_spd, "spd"), (x_cur, "cur")):
            bot = self._rects[key].bottom()
            p.drawLine(QPointF(bx, rail_y), QPointF(bx, bot + 6.0))
            self._draw_arrow_head(p, QPointF(bx, bot + 2.0), "up", fb_col)
            # Junction dot
            p.setPen(Qt.PenStyle.NoPen)
            p.setBrush(QBrush(fb_col))
            p.drawEllipse(QPointF(bx, rail_y), 2.5, 2.5)
            p.setPen(fb_pen)

        # Junction dot on left vertical trunk
        p.setPen(Qt.PenStyle.NoPen)
        p.setBrush(QBrush(fb_col))
        p.drawEllipse(QPointF(x_pos, rail_y), 2.5, 2.5)

        p.setPen(lbl_col)
        p.drawText(
            QRectF(x_pos + 6.0, y_fb - 17.0, max(60.0, r_fb.left() - x_pos - 12.0), 14.0),
            Qt.AlignmentFlag.AlignCenter,
            "θe, ωm, pos",
        )

        # 3. Draw clickable nodes
        title_font = QFont("Microsoft YaHei UI", 9)
        title_font.setBold(True)
        sub_font = QFont("Cascadia Mono", 8)

        for key, rect in self._rects.items():
            spec = self._blocks[key]
            is_sel = key == self._selected
            is_hov = key == self._hovered
            acc = QColor(spec.accent)

            if is_sel:
                # Soft outer glow ring
                glow = QColor(acc)
                glow.setAlpha(45)
                p.setPen(QPen(glow, 5.0))
                p.setBrush(Qt.BrushStyle.NoBrush)
                p.drawRoundedRect(rect.adjusted(-1.0, -1.0, 1.0, 1.0), 9.0, 9.0)

                fill = QColor(acc)
                fill.setAlpha(30)
                border_pen = QPen(acc, 2.0)
            elif is_hov:
                fill = QColor("#1A2438")
                hov_border = QColor(acc)
                hov_border.setAlpha(170)
                border_pen = QPen(hov_border, 1.5)
            else:
                fill = QColor(BG_CARD)
                border_pen = QPen(QColor(BORDER), 1.2)

            p.setPen(border_pen)
            p.setBrush(QBrush(fill))
            p.drawRoundedRect(rect, 8.0, 8.0)

            # Top accent bar inside each node
            bar_h = 3.0 if is_sel else 2.0
            bar_col = QColor(acc)
            if not is_sel and not is_hov:
                bar_col.setAlpha(140)
            p.setPen(Qt.PenStyle.NoPen)
            p.setBrush(QBrush(bar_col))
            p.drawRoundedRect(QRectF(rect.left() + 8.0, rect.top() + 3.0, rect.width() - 16.0, bar_h), 1.5, 1.5)

            # Title & live subtitle
            p.setFont(title_font)
            p.setPen(QColor("#F8FAFC") if (is_sel or is_hov) else QColor(TEXT_MAIN))
            p.drawText(
                QRectF(rect.left() + 6.0, rect.top() + 9.0, rect.width() - 12.0, 22.0),
                Qt.AlignmentFlag.AlignCenter,
                spec.title,
            )

            p.setFont(sub_font)
            sub_col = acc if is_sel else QColor(TEXT_MUTED)
            p.setPen(sub_col)
            p.drawText(
                QRectF(rect.left() + 6.0, rect.top() + 31.0, rect.width() - 12.0, 18.0),
                Qt.AlignmentFlag.AlignCenter,
                spec.subtitle,
            )

        p.end()
