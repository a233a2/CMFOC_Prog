"""Calibration Tab — Guided Encoder ALIGN, Flash persistence, and Phase 3 roadmap."""

from __future__ import annotations

import re
from typing import Callable, Optional

from PySide6.QtWidgets import (
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QVBoxLayout,
    QWidget,
)

from ..theme import M1_CYAN, M2_AMBER


class CalibrationTab(QWidget):
    """Guided encoder alignment, Flash NVM management, and advanced calibration slots."""

    def __init__(self, send_cmd: Callable[[str], None], parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self._send = send_cmd
        self._build_ui()

    def _build_ui(self) -> None:
        lay = QVBoxLayout(self)
        lay.setContentsMargins(10, 10, 10, 10)
        lay.setSpacing(12)

        # Card 1: Encoder ALIGN
        c1 = QFrame()
        c1.setProperty("class", "Card")
        v1 = QVBoxLayout(c1)
        v1.setContentsMargins(16, 14, 16, 14)
        v1.setSpacing(10)

        t1 = QLabel("1. 编码器极性与电角度零点自动校准 (Bidirectional ALIGN)")
        t1.setProperty("class", "SectionTitle")
        d1 = QLabel(
            "电机将在设定校准电流下执行「正转 1 圈 + 反转 1 圈 + 正转 1 圈」对称扫描，"
            "自动识别编码器方向、电角度零位并抵消摩擦/齿槽滞后。24V 1A 限流台架建议逐轴校准，完成后点击保存到 Flash。"
        )
        d1.setWordWrap(True)
        d1.setProperty("class", "Muted")
        v1.addWidget(t1)
        v1.addWidget(d1)

        btns = QHBoxLayout()
        btns.setSpacing(8)
        b_m1 = QPushButton("校准 M1 (CAL 1)")
        b_m1.setObjectName("PrimaryBtn")
        b_m1.clicked.connect(lambda: self._send("CAL 1"))
        btns.addWidget(b_m1)

        b_m2 = QPushButton("校准 M2 (CAL 2)")
        b_m2.setObjectName("PrimaryBtn")
        b_m2.clicked.connect(lambda: self._send("CAL 2"))
        btns.addWidget(b_m2)

        b_all = QPushButton("双路校准 (CAL ALL)")
        b_all.clicked.connect(lambda: self._send("CAL ALL"))
        btns.addWidget(b_all)

        btns.addSpacing(12)
        b_save = QPushButton("💾 保存标定与参数到 Flash")
        b_save.setObjectName("SuccessBtn")
        b_save.clicked.connect(lambda: self._send("SAVE"))
        btns.addWidget(b_save)

        b_load = QPushButton("从 Flash 加载")
        b_load.clicked.connect(lambda: self._send("LOAD"))
        btns.addWidget(b_load)

        b_erase = QPushButton("擦除 Flash")
        b_erase.setObjectName("WarnBtn")
        b_erase.clicked.connect(lambda: self._send("ERASE"))
        btns.addWidget(b_erase)
        btns.addStretch(1)
        v1.addLayout(btns)

        res_grid = QGridLayout()
        res_grid.setSpacing(10)
        self._lbl_m1_res = QLabel("M1: 等待状态读取...")
        self._lbl_m1_res.setStyleSheet(f"color: {M1_CYAN}; font-family: 'Cascadia Mono', Consolas; font-weight: 600;")
        self._lbl_m2_res = QLabel("M2: 等待状态读取...")
        self._lbl_m2_res.setStyleSheet(f"color: {M2_AMBER}; font-family: 'Cascadia Mono', Consolas; font-weight: 600;")
        self._lbl_event = QLabel("最近事件: --")
        self._lbl_event.setProperty("class", "Pill")
        res_grid.addWidget(self._lbl_m1_res, 0, 0)
        res_grid.addWidget(self._lbl_m2_res, 1, 0)
        res_grid.addWidget(self._lbl_event, 2, 0)
        v1.addLayout(res_grid)
        lay.addWidget(c1)

        # Card 2: Phase 3 Roadmap Features
        c2 = QFrame()
        c2.setProperty("class", "Card")
        v2 = QVBoxLayout(c2)
        v2.setContentsMargins(16, 14, 16, 14)
        v2.setSpacing(10)

        t2 = QLabel("2. 高级辨识与补偿模块（Phase 3 规划接入）")
        t2.setProperty("class", "SectionTitle")
        v2.addWidget(t2)

        cards = QHBoxLayout()
        cards.setSpacing(10)
        for name, desc in [
            ("抗齿槽 256-bin ILC 标定", "双向低速轨迹扫频 + 迭代残差精修，存入 Bank 1 Page 1 独立 Flash 区并绘制齿槽力矩波形。"),
            ("摩擦模型辨识", "正反多速点自动扫描拟合库仑摩擦与粘性系数，零速平滑补偿。"),
            ("死区电压辨识与补偿", "锁轴正负 Iq 采样拟合等效死区电压误差，提升低速电流线性度。"),
            ("20 kHz 阶跃响应与带宽分析", "片上 512 点高频缓存回传，自动计算 10%–90% 上升时间与闭环带宽 BW ≈ 0.35/tr。"),
        ]:
            box = QFrame()
            box.setObjectName("RoadmapCard")
            box.setStyleSheet(
                "QFrame#RoadmapCard { background-color: #0E1421; border: 1px dashed #2A3854; border-radius: 8px; }"
            )
            bl = QVBoxLayout(box)
            bl.setContentsMargins(12, 10, 12, 10)
            lt = QLabel(name)
            lt.setStyleSheet("font-weight: 700; color: #CBD5E1;")
            ld = QLabel(desc)
            ld.setWordWrap(True)
            ld.setProperty("class", "Muted")
            pill = QLabel("Phase 3 计划中")
            pill.setProperty("class", "Pill")
            bl.addWidget(lt)
            bl.addWidget(ld, 1)
            bl.addWidget(pill)
            cards.addWidget(box)
        v2.addLayout(cards)
        lay.addWidget(c2)
        lay.addStretch(1)

    def handle_ascii_line(self, line: str) -> None:
        if line.startswith("EVENT CAL_DONE") or line.startswith("OK SAVED") or line.startswith("OK FLASH"):
            self._lbl_event.setText(f"最近事件: {line}")
            self._send("STATUS")
        elif line.startswith("M1 ") or line.startswith("M2 "):
            m = re.search(r"enc=(\d+)\(ok=(\d),cal=(\d),dir=(-?\d),z0=(-?\d+),err=([0-9.]+)\)", line)
            if m:
                raw, ok, cal, d, z0, err = m.groups()
                txt = (
                    f"{line[:2]}: {'已校准' if cal == '1' else '未校准'} | "
                    f"dir={d} | zero={int(z0)/1000.0:.4f} rad | 线性误差={err}° | raw={raw} (ok={ok})"
                )
                if line.startswith("M1 "):
                    self._lbl_m1_res.setText(txt)
                else:
                    self._lbl_m2_res.setText(txt)
