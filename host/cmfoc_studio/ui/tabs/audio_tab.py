"""Motor Audio Studio Tab — MIDI Polyphonic Duet, MP3/WAV Motor-Speaker & Virtual Piano."""

from __future__ import annotations

import re
import time
from pathlib import Path
from typing import Callable, Dict, List, Optional, Set, Tuple

import numpy as np
import pyqtgraph as pg
from PySide6.QtCore import Qt, QRectF, QTimer, Signal
from PySide6.QtGui import QBrush, QColor, QKeyEvent, QMouseEvent, QPainter, QPen
from PySide6.QtWidgets import (
    QCheckBox,
    QComboBox,
    QDoubleSpinBox,
    QFileDialog,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QMessageBox,
    QProgressBar,
    QPushButton,
    QRadioButton,
    QSlider,
    QSpinBox,
    QTableWidget,
    QTableWidgetItem,
    QTabWidget,
    QVBoxLayout,
    QWidget,
)

from ...audio.audio_decoder import QtAudioFileDecoder
from ...audio.audio_dsp import (
    DSP_PRESETS,
    extract_melody_from_audio,
    prepare_pcm_ulaw_stream,
)
from ...audio.audio_streamer import AudioPlaybackController
from ...audio.midi_parser import (
    ParsedScore,
    get_builtin_scores,
    midi_note_name,
    midi_note_to_hz,
    parse_midi_file,
    parse_rtttl_text,
)
from ...protocol.constants import (
    AUDIO_WAVE_NAMES,
    AudioStatusFrame,
    BoardTelemetry,
    pack_audio_synth_frame,
)
from ..theme import BG_CARD, BORDER, M1_CYAN, M2_AMBER, OK_GREEN, TEXT_MAIN, TEXT_MUTED


def _fmt_time(sec: float) -> str:
    s = max(0, int(sec))
    return f"{s // 60:02d}:{s % 60:02d}"


class PianoRollWidget(QWidget):
    """Lightweight scrolling Piano Roll showing upcoming & active M1 (Cyan) / M2 (Amber) notes."""

    def __init__(self, parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self.setMinimumHeight(140)
        self._score: Optional[ParsedScore] = None
        self._cur_s = 0.0
        self._active_m1: Set[int] = set()
        self._active_m2: Set[int] = set()

    def set_score(self, score: Optional[ParsedScore]) -> None:
        self._score = score
        self._cur_s = 0.0
        self._active_m1.clear()
        self._active_m2.clear()
        self.update()

    def set_playback(self, cur_s: float, m1_notes: List[int], m2_notes: List[int]) -> None:
        self._cur_s = cur_s
        self._active_m1 = set(m1_notes)
        self._active_m2 = set(m2_notes)
        self.update()

    def paintEvent(self, _event) -> None:
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        w = float(self.width())
        h = float(self.height())
        p.fillRect(QRectF(0, 0, w, h), QColor("#0A0F1A"))
        p.setPen(QPen(QColor(BORDER), 1.0))
        p.drawRoundedRect(QRectF(0.5, 0.5, w - 1.0, h - 1.0), 8.0, 8.0)

        if self._score is None or not self._score.notes:
            p.setPen(QColor(TEXT_MUTED))
            p.drawText(
                QRectF(0, 0, w, h),
                Qt.AlignmentFlag.AlignCenter,
                "加载 MIDI / RTTTL 或选择内置曲目后，此处将实时滚动显示 M1(青) / M2(琥珀) 双电机音符轨",
            )
            return

        # Pitch bounds across score
        p_lo = min((t.min_pitch for t in self._score.tracks), default=48)
        p_hi = max((t.max_pitch for t in self._score.tracks), default=84)
        p_lo = max(24, p_lo - 2)
        p_hi = min(108, max(p_lo + 14, p_hi + 2))
        span_p = float(p_hi - p_lo + 1)

        # Horizontal time window: [-1.0 s .. +5.0 s] around playhead
        win_past = 1.0
        win_future = 5.0
        win_total = win_past + win_future
        play_x = (win_past / win_total) * w

        # Subtle octave grid lines
        p.setPen(QPen(QColor("#172033"), 1.0))
        for midi_c in range(36, 108, 12):
            if p_lo <= midi_c <= p_hi:
                y = h - ((midi_c - p_lo + 0.5) / span_p) * (h - 16.0) - 8.0
                p.drawLine(8, int(y), int(w) - 8, int(y))

        m1_trks = {t.index for t in self._score.tracks if t.route_m1}
        m2_trks = {t.index for t in self._score.tracks if t.route_m2}
        t_min = self._cur_s - win_past
        t_max = self._cur_s + win_future
        row_h = max(4.0, min(11.0, (h - 16.0) / span_p))

        for n in self._score.notes:
            if n.start_s > t_max:
                break
            if n.end_s < t_min:
                continue
            in1 = n.track_idx in m1_trks
            in2 = n.track_idx in m2_trks
            if not (in1 or in2):
                continue
            x0 = ((n.start_s - t_min) / win_total) * w
            x1 = ((n.end_s - t_min) / win_total) * w
            nw = max(3.0, x1 - x0)
            y = h - ((n.pitch - p_lo + 0.5) / span_p) * (h - 16.0) - 8.0 - row_h * 0.5
            is_now = (n.start_s <= self._cur_s <= n.end_s)
            if in1 and in2:
                col = QColor("#34D399") if is_now else QColor(16, 185, 129, 145)
            elif in1:
                col = QColor(M1_CYAN) if is_now else QColor(34, 211, 238, 145)
            else:
                col = QColor(M2_AMBER) if is_now else QColor(245, 158, 11, 145)
            p.setPen(Qt.PenStyle.NoPen)
            p.setBrush(QBrush(col))
            p.drawRoundedRect(QRectF(x0, y, nw, row_h), 2.5, 2.5)

        # Glowing playhead line
        p.setPen(QPen(QColor("#F8FAFC"), 2.0))
        p.drawLine(int(play_x), 4, int(play_x), int(h) - 4)


class VirtualPianoWidget(QWidget):
    """Interactive 2-octave (C4..B5) virtual piano supporting mouse & computer keyboard."""

    notes_changed = Signal(list)  # list of active MIDI pitches

    # White key semitone offsets inside an octave
    _WHITE_OFF = (0, 2, 4, 5, 7, 9, 11)
    _BLACK_POS = {1: 0.65, 3: 1.65, 6: 3.65, 8: 4.65, 10: 5.65}

    def __init__(self, parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self.setMinimumHeight(145)
        self.setMaximumHeight(175)
        self.setFocusPolicy(Qt.FocusPolicy.StrongFocus)
        self._base_midi = 60  # C4
        self._octaves = 2
        self._pressed_mouse: Optional[int] = None
        self._pressed_keys: Set[int] = set()
        self._white_rects: List[Tuple[int, QRectF]] = []
        self._black_rects: List[Tuple[int, QRectF]] = []

    def set_octave_shift(self, shift: int) -> None:
        self._base_midi = 60 + max(-2, min(2, int(shift))) * 12
        self.release_all()
        self.update()

    def release_all(self) -> None:
        changed = (self._pressed_mouse is not None) or bool(self._pressed_keys)
        self._pressed_mouse = None
        self._pressed_keys.clear()
        if changed:
            self.notes_changed.emit([])
            self.update()

    def _emit_active(self) -> None:
        active = set(self._pressed_keys)
        if self._pressed_mouse is not None:
            active.add(self._pressed_mouse)
        self.notes_changed.emit(sorted(active))
        self.update()

    def _rebuild_geometry(self) -> None:
        self._white_rects.clear()
        self._black_rects.clear()
        w = float(self.width()) - 8.0
        h = float(self.height()) - 8.0
        total_w = 7 * self._octaves
        kw = w / float(total_w)
        idx = 0
        for oct_i in range(self._octaves):
            oct_base = self._base_midi + oct_i * 12
            for off in self._WHITE_OFF:
                r = QRectF(4.0 + idx * kw, 4.0, kw - 1.5, h)
                self._white_rects.append((oct_base + off, r))
                idx += 1
            for off, rel_x in self._BLACK_POS.items():
                bx = 4.0 + (oct_i * 7 + rel_x) * kw
                r = QRectF(bx, 4.0, kw * 0.64, h * 0.60)
                self._black_rects.append((oct_base + off, r))

    def _hit_test(self, x: float, y: float) -> Optional[int]:
        for pitch, r in self._black_rects:
            if r.contains(x, y):
                return pitch
        for pitch, r in self._white_rects:
            if r.contains(x, y):
                return pitch
        return None

    def paintEvent(self, _event) -> None:
        self._rebuild_geometry()
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        p.fillRect(self.rect(), QColor("#0B0F17"))
        active = set(self._pressed_keys)
        if self._pressed_mouse is not None:
            active.add(self._pressed_mouse)

        for pitch, r in self._white_rects:
            is_on = pitch in active
            p.setPen(QPen(QColor("#1E293B"), 1.0))
            p.setBrush(QBrush(QColor(M1_CYAN) if is_on else QColor("#E2E8F0")))
            p.drawRoundedRect(r, 4.0, 4.0)
            p.setPen(QColor("#0F172A"))
            p.drawText(
                QRectF(r.x(), r.bottom() - 22.0, r.width(), 18.0),
                Qt.AlignmentFlag.AlignCenter,
                midi_note_name(pitch),
            )

        for pitch, r in self._black_rects:
            is_on = pitch in active
            p.setPen(QPen(QColor("#020617"), 1.0))
            p.setBrush(QBrush(QColor(M2_AMBER) if is_on else QColor("#1E293B")))
            p.drawRoundedRect(r, 3.0, 3.0)

    def mousePressEvent(self, ev: QMouseEvent) -> None:
        if ev.button() == Qt.MouseButton.LeftButton:
            self.setFocus()
            pt = ev.position()
            self._pressed_mouse = self._hit_test(pt.x(), pt.y())
            self._emit_active()

    def mouseMoveEvent(self, ev: QMouseEvent) -> None:
        if ev.buttons() & Qt.MouseButton.LeftButton:
            pt = ev.position()
            hit = self._hit_test(pt.x(), pt.y())
            if hit != self._pressed_mouse:
                self._pressed_mouse = hit
                self._emit_active()

    def mouseReleaseEvent(self, _ev: QMouseEvent) -> None:
        if self._pressed_mouse is not None:
            self._pressed_mouse = None
            self._emit_active()

    # Computer keyboard mapping: Z..M = lower octave C..B, Q..U = upper octave C..B
    _KEY_MAP = {
        Qt.Key.Key_Z: 0, Qt.Key.Key_S: 1, Qt.Key.Key_X: 2, Qt.Key.Key_D: 3,
        Qt.Key.Key_C: 4, Qt.Key.Key_V: 5, Qt.Key.Key_G: 6, Qt.Key.Key_B: 7,
        Qt.Key.Key_H: 8, Qt.Key.Key_N: 9, Qt.Key.Key_J: 10, Qt.Key.Key_M: 11,
        Qt.Key.Key_Q: 12, Qt.Key.Key_2: 13, Qt.Key.Key_W: 14, Qt.Key.Key_3: 15,
        Qt.Key.Key_E: 16, Qt.Key.Key_R: 17, Qt.Key.Key_5: 18, Qt.Key.Key_T: 19,
        Qt.Key.Key_6: 20, Qt.Key.Key_Y: 21, Qt.Key.Key_7: 22, Qt.Key.Key_U: 23,
    }

    def keyPressEvent(self, ev: QKeyEvent) -> None:
        if ev.isAutoRepeat():
            return
        off = self._KEY_MAP.get(ev.key())
        if off is not None:
            self._pressed_keys.add(self._base_midi + off)
            self._emit_active()
            ev.accept()
            return
        super().keyPressEvent(ev)

    def keyReleaseEvent(self, ev: QKeyEvent) -> None:
        if ev.isAutoRepeat():
            return
        off = self._KEY_MAP.get(ev.key())
        if off is not None:
            self._pressed_keys.discard(self._base_midi + off)
            self._emit_active()
            ev.accept()
            return
        super().keyReleaseEvent(ev)


class AudioTab(QWidget):
    """CMFOC Studio Motor Audio / Singing Workbench."""

    def __init__(
        self,
        send_cmd: Callable[[str], None],
        send_raw: Callable[[bytes], bool],
        parent: Optional[QWidget] = None,
    ) -> None:
        super().__init__(parent)
        self._send_cmd = send_cmd
        self._send_raw = send_raw

        self._ctrl = AudioPlaybackController(send_cmd, send_raw, self)
        self._ctrl.playback_state_changed.connect(self._on_playback_state)
        self._ctrl.position_updated.connect(self._on_playback_pos)
        self._ctrl.active_notes_updated.connect(self._on_active_notes)

        self._decoder = QtAudioFileDecoder(self)
        self._decoder.progress.connect(self._on_decode_progress)
        self._decoder.finished_ok.connect(self._on_decode_done)
        self._decoder.failed.connect(self._on_decode_failed)

        # Cached motor R/L from PARAMS replies for automatic impedance pre-emphasis
        self._motor_rs = [7.80, 7.80]
        self._motor_ls = [0.00425, 0.00425]
        self._pwm_hz = 20000
        self._any_bridge_on = False
        self._piano_armed = False

        # MIDI / Score state
        self._builtin_scores = get_builtin_scores()
        self._cur_score: Optional[ParsedScore] = None
        self._midi_seeking = False

        # Decoded MP3/WAV audio state
        self._raw_audio: Optional[np.ndarray] = None
        self._raw_rate = 24000
        self._raw_title = ""
        self._pcm_ulaw = b""
        self._pcm_dur_s = 0.0
        self._extracted_score: Optional[ParsedScore] = None
        self._mp3_seeking = False

        # Sweep timer
        self._sweep_timer = QTimer(self)
        self._sweep_timer.setInterval(40)
        self._sweep_timer.timeout.connect(self._on_sweep_tick)
        self._sweep_freq = 120.0

        self._build_ui()
        # Pre-load first built-in duet score so MIDI tab is immediately ready
        first_name = next(iter(self._builtin_scores))
        self._load_score(self._builtin_scores[first_name])

    def _build_ui(self) -> None:
        root = QVBoxLayout(self)
        root.setContentsMargins(12, 10, 12, 10)
        root.setSpacing(10)

        root.addWidget(self._build_top_control_card())

        self._sub_tabs = QTabWidget()
        self._sub_tabs.addTab(self._build_midi_page(), "🎹 MIDI / 简谱双电机合奏")
        self._sub_tabs.addTab(self._build_mp3_page(), "🎧 MP3 / WAV 歌声直放 (Motor Speaker)")
        self._sub_tabs.addTab(self._build_piano_page(), "🎼 实时虚拟钢琴 & 共振扫频")
        root.addWidget(self._sub_tabs, 1)

    def _build_top_control_card(self) -> QFrame:
        card = QFrame()
        card.setProperty("class", "Card")
        outer = QVBoxLayout(card)
        outer.setContentsMargins(12, 10, 12, 10)
        outer.setSpacing(8)

        row1 = QHBoxLayout()
        row1.setSpacing(10)

        title = QLabel("🎵 电机发声安全控制台")
        title.setProperty("class", "SectionTitle")
        row1.addWidget(title)

        row1.addWidget(QLabel("发声轴:"))
        self._cmb_axis = QComboBox()
        self._cmb_axis.addItem("M1 + M2 双电机合奏", 3)
        self._cmb_axis.addItem("仅 M1", 1)
        self._cmb_axis.addItem("仅 M2", 2)
        self._cmb_axis.setFixedWidth(162)
        row1.addWidget(self._cmb_axis)

        row1.addWidget(QLabel("模式:"))
        self._cmb_drive = QComboBox()
        self._cmb_drive.addItem("🔊 强音 (Q轴微振)", "Q")
        self._cmb_drive.addItem("🔇 稳态 (D轴静音)", "D")
        self._cmb_drive.setFixedWidth(150)
        self._cmb_drive.setToolTip(
            "强音模式 (Q轴微振 + 轻d轴防漂移)：类似电调唱歌，音量大 3~10 倍且转子不旋转；\n"
            "稳态模式 (纯D轴径向注入)：声音柔和、完全零切向抖动。播放中可随时热切换！"
        )
        self._cmb_drive.currentIndexChanged.connect(self._on_drive_mode_changed)
        row1.addWidget(self._cmb_drive)

        row1.addWidget(QLabel("音量:"))
        self._sld_vol = QSlider(Qt.Orientation.Horizontal)
        self._sld_vol.setRange(0, 100)
        self._sld_vol.setValue(90)
        self._sld_vol.setFixedWidth(100)
        self._sld_vol.valueChanged.connect(self._on_vol_changed)
        row1.addWidget(self._sld_vol)
        self._lbl_vol = QLabel("90%")
        self._lbl_vol.setProperty("class", "MonoValue")
        self._lbl_vol.setFixedWidth(38)
        row1.addWidget(self._lbl_vol)

        row1.addWidget(QLabel("峰值电流:"))
        self._spn_imax = QDoubleSpinBox()
        self._spn_imax.setRange(0.10, 5.00)
        self._spn_imax.setSingleStep(0.10)
        self._spn_imax.setValue(0.65)
        self._spn_imax.setSuffix(" A")
        self._spn_imax.setToolTip(
            "交流音频峰值电流预算（支持突破 0.85×Iq 限制至 min(2.2×Iq, 0.78×OCP)，\n"
            "配合 20 kHz 死区电压补偿 + 实时峰值软限幅 AGC，高阻/低阻电机均响亮且安全！）"
        )
        self._spn_imax.valueChanged.connect(self._on_vol_changed)
        row1.addWidget(self._spn_imax)

        row1.addWidget(QLabel("锁轴直流:"))
        self._spn_dc = QDoubleSpinBox()
        self._spn_dc.setRange(0.00, 0.45)
        self._spn_dc.setSingleStep(0.02)
        self._spn_dc.setValue(0.10)
        self._spn_dc.setSuffix(" A")
        self._spn_dc.setToolTip("d 轴轻直流磁弹簧防漂移电流（静音超 0.6 秒自动撤除防发热）")
        row1.addWidget(self._spn_dc)

        row1.addStretch(1)

        self._btn_pwm_silent = QPushButton("🔇 切至 25 kHz 静音载波")
        self._btn_pwm_silent.setToolTip("当前 PWM ≤ 20 kHz 可能有轻微高频哨音；点击一键切至 25 kHz（高于人耳听觉上限，需停机态）")
        self._btn_pwm_silent.clicked.connect(self._on_switch_silent_pwm)
        row1.addWidget(self._btn_pwm_silent)

        b_stop = QPushButton("⏹ 停止发声")
        b_stop.setObjectName("DangerBtn")
        b_stop.clicked.connect(self.stop_all_audio)
        row1.addWidget(b_stop)
        outer.addLayout(row1)

        # Row 2: Live MCU buffer watermarks, peak current & status
        row2 = QHBoxLayout()
        row2.setSpacing(12)

        self._lbl_status = QLabel("就绪 · 默认 Q轴强音模式 + 20kHz 死区补偿（放硬木桌面上声音可再放大 3–5 倍！）")
        self._lbl_status.setProperty("class", "Muted")
        row2.addWidget(self._lbl_status, 1)

        row2.addWidget(QLabel("M1 缓冲:"))
        self._bar_buf1 = QProgressBar()
        self._bar_buf1.setRange(0, 100)
        self._bar_buf1.setValue(0)
        self._bar_buf1.setFixedWidth(90)
        self._bar_buf1.setTextVisible(True)
        self._bar_buf1.setFormat("%p%")
        row2.addWidget(self._bar_buf1)

        row2.addWidget(QLabel("M2 缓冲:"))
        self._bar_buf2 = QProgressBar()
        self._bar_buf2.setRange(0, 100)
        self._bar_buf2.setValue(0)
        self._bar_buf2.setFixedWidth(90)
        self._bar_buf2.setTextVisible(True)
        self._bar_buf2.setFormat("%p%")
        row2.addWidget(self._bar_buf2)

        self._lbl_audio_diag = QLabel("复音: 0/0 · 峰值: 0/0 mA · 欠载: 0")
        self._lbl_audio_diag.setProperty("class", "Pill")
        row2.addWidget(self._lbl_audio_diag)
        outer.addLayout(row2)
        return card

    # ---- Sub-Tab 1: MIDI / RTTTL Polyphonic Duet ----------------------------
    def _build_midi_page(self) -> QWidget:
        page = QWidget()
        lay = QVBoxLayout(page)
        lay.setContentsMargins(6, 8, 6, 6)
        lay.setSpacing(8)

        # File & built-in selection row
        top = QHBoxLayout()
        b_open = QPushButton("📂 上传 MIDI / RTTTL 文件...")
        b_open.setObjectName("PrimaryBtn")
        b_open.clicked.connect(self._on_open_midi)
        top.addWidget(b_open)

        top.addWidget(QLabel("内置双电机曲库:"))
        self._cmb_builtin = QComboBox()
        for name in self._builtin_scores:
            self._cmb_builtin.addItem(name)
        self._cmb_builtin.currentTextChanged.connect(self._on_builtin_selected)
        self._cmb_builtin.setMinimumWidth(210)
        top.addWidget(self._cmb_builtin)

        top.addStretch(1)

        b_demo0 = QPushButton("🔔 板载开机和弦")
        b_demo0.setToolTip("直接运行 MCU Flash 内置演示旋律（不占用串口带宽）")
        b_demo0.clicked.connect(lambda: self._run_mcu_demo(0))
        top.addWidget(b_demo0)

        b_demo1 = QPushButton("🎶 板载欢乐颂")
        b_demo1.clicked.connect(lambda: self._run_mcu_demo(1))
        top.addWidget(b_demo1)
        lay.addLayout(top)

        # Playback controls & synth params
        bar = QHBoxLayout()
        self._btn_midi_play = QPushButton("▶ 开始演奏")
        self._btn_midi_play.setObjectName("SuccessBtn")
        self._btn_midi_play.clicked.connect(self._on_midi_play)
        bar.addWidget(self._btn_midi_play)

        self._btn_midi_pause = QPushButton("⏸ 暂停")
        self._btn_midi_pause.clicked.connect(self._on_toggle_pause)
        bar.addWidget(self._btn_midi_pause)

        b_mstop = QPushButton("⏹ 停止")
        b_mstop.clicked.connect(self.stop_all_audio)
        bar.addWidget(b_mstop)

        self._lbl_midi_t = QLabel("00:00 / 00:00")
        self._lbl_midi_t.setProperty("class", "MonoValue")
        bar.addWidget(self._lbl_midi_t)

        self._sld_midi_pos = QSlider(Qt.Orientation.Horizontal)
        self._sld_midi_pos.setRange(0, 1000)
        self._sld_midi_pos.sliderPressed.connect(lambda: setattr(self, "_midi_seeking", True))
        self._sld_midi_pos.sliderReleased.connect(self._on_midi_seek_released)
        bar.addWidget(self._sld_midi_pos, 1)

        bar.addWidget(QLabel("音色:"))
        self._cmb_wave = QComboBox()
        for wid, wname in AUDIO_WAVE_NAMES.items():
            self._cmb_wave.addItem(wname, wid)
        self._cmb_wave.setCurrentIndex(2)  # SQR default for maximum punch & clarity
        self._cmb_wave.currentIndexChanged.connect(self._on_synth_param_changed)
        bar.addWidget(self._cmb_wave)

        bar.addWidget(QLabel("倍速:"))
        self._spn_tempo = QDoubleSpinBox()
        self._spn_tempo.setRange(0.5, 2.0)
        self._spn_tempo.setSingleStep(0.1)
        self._spn_tempo.setValue(1.0)
        self._spn_tempo.setSuffix("×")
        self._spn_tempo.valueChanged.connect(self._on_synth_param_changed)
        bar.addWidget(self._spn_tempo)

        bar.addWidget(QLabel("移调:"))
        self._spn_trans = QSpinBox()
        self._spn_trans.setRange(-12, 12)
        self._spn_trans.setValue(0)
        self._spn_trans.setSuffix(" st")
        self._spn_trans.valueChanged.connect(self._on_synth_param_changed)
        bar.addWidget(self._spn_trans)
        lay.addLayout(bar)

        # Live Piano Roll
        self._piano_roll = PianoRollWidget()
        lay.addWidget(self._piano_roll, 1)

        # Track routing table (M1 / M2 checkboxes)
        trk_hdr = QLabel("音轨双电机分配（可自由勾选 M1 主旋律 / M2 和声伴奏，实现双电机立体声重奏）")
        trk_hdr.setProperty("class", "Muted")
        lay.addWidget(trk_hdr)

        self._tbl_tracks = QTableWidget(0, 5)
        self._tbl_tracks.setHorizontalHeaderLabels(["音轨名称", "音符数", "音域", "分配至 M1 (青)", "分配至 M2 (琥珀)"])
        hdr = self._tbl_tracks.horizontalHeader()
        hdr.setSectionResizeMode(0, QHeaderView.ResizeMode.Stretch)
        for c in (1, 2, 3, 4):
            hdr.setSectionResizeMode(c, QHeaderView.ResizeMode.ResizeToContents)
        self._tbl_tracks.setMaximumHeight(165)
        self._tbl_tracks.setAlternatingRowColors(True)
        lay.addWidget(self._tbl_tracks)
        return page

    # ---- Sub-Tab 2: MP3 / WAV Motor-Speaker Streaming -----------------------
    def _build_mp3_page(self) -> QWidget:
        page = QWidget()
        lay = QVBoxLayout(page)
        lay.setContentsMargins(6, 8, 6, 6)
        lay.setSpacing(8)

        top = QHBoxLayout()
        b_open = QPushButton("📂 上传 MP3 / WAV / FLAC / M4A 歌曲...")
        b_open.setObjectName("PrimaryBtn")
        b_open.clicked.connect(self._on_open_audio_file)
        top.addWidget(b_open)

        self._lbl_mp3_file = QLabel("尚未加载音频文件（支持直接上传流行歌曲 MP3，零 ffmpeg 依赖原生解码）")
        self._lbl_mp3_file.setProperty("class", "Muted")
        top.addWidget(self._lbl_mp3_file, 1)

        self._bar_decode = QProgressBar()
        self._bar_decode.setRange(0, 100)
        self._bar_decode.setValue(0)
        self._bar_decode.setFixedWidth(130)
        self._bar_decode.setVisible(False)
        top.addWidget(self._bar_decode)
        lay.addLayout(top)

        # Mode & DSP Settings row
        opt = QHBoxLayout()
        opt.setSpacing(10)
        self._rad_pcm = QRadioButton("🎙 原声直放模式（真正唱出人声歌词）")
        self._rad_pcm.setChecked(True)
        self._rad_melody = QRadioButton("👾 旋律提取模式（转为电机芯片电子音）")
        opt.addWidget(self._rad_pcm)
        opt.addWidget(self._rad_melody)

        opt.addWidget(QLabel("声学预设:"))
        self._cmb_dsp = QComboBox()
        for k in DSP_PRESETS:
            self._cmb_dsp.addItem(k)
        self._cmb_dsp.currentIndexChanged.connect(self._recondition_loaded_audio)
        opt.addWidget(self._cmb_dsp)

        opt.addWidget(QLabel("采样率:"))
        self._cmb_rate = QComboBox()
        self._cmb_rate.addItem("12 kHz (均衡推荐)", 12000)
        self._cmb_rate.addItem("16 kHz (高清人声)", 16000)
        self._cmb_rate.addItem("8 kHz (低带宽)", 8000)
        self._cmb_rate.currentIndexChanged.connect(self._recondition_loaded_audio)
        opt.addWidget(self._cmb_rate)

        self._chk_stereo = QCheckBox("L→M1 / R→M2 立体声")
        self._chk_stereo.setChecked(True)
        self._chk_stereo.stateChanged.connect(self._recondition_loaded_audio)
        opt.addWidget(self._chk_stereo)
        opt.addStretch(1)
        lay.addLayout(opt)

        # Playback controls
        pbar = QHBoxLayout()
        self._btn_mp3_play = QPushButton("▶ 开始播放")
        self._btn_mp3_play.setObjectName("SuccessBtn")
        self._btn_mp3_play.setEnabled(False)
        self._btn_mp3_play.clicked.connect(self._on_mp3_play)
        pbar.addWidget(self._btn_mp3_play)

        b_pause = QPushButton("⏸ 暂停")
        b_pause.clicked.connect(self._on_toggle_pause)
        pbar.addWidget(b_pause)

        b_stop = QPushButton("⏹ 停止")
        b_stop.clicked.connect(self.stop_all_audio)
        pbar.addWidget(b_stop)

        self._lbl_mp3_t = QLabel("00:00 / 00:00")
        self._lbl_mp3_t.setProperty("class", "MonoValue")
        pbar.addWidget(self._lbl_mp3_t)

        self._sld_mp3_pos = QSlider(Qt.Orientation.Horizontal)
        self._sld_mp3_pos.setRange(0, 1000)
        self._sld_mp3_pos.sliderPressed.connect(lambda: setattr(self, "_mp3_seeking", True))
        self._sld_mp3_pos.sliderReleased.connect(self._on_mp3_seek_released)
        pbar.addWidget(self._sld_mp3_pos, 1)
        lay.addLayout(pbar)

        # Waveform preview plot
        self._wave_plot = pg.PlotWidget()
        self._wave_plot.setBackground("#0A0F1A")
        self._wave_plot.showGrid(x=True, y=True, alpha=0.18)
        self._wave_plot.setLabel("left", "归一化幅值")
        self._wave_plot.setLabel("bottom", "时间 (s)")
        self._wave_plot.setYRange(-1.05, 1.05)
        self._wave_plot.setMouseEnabled(x=False, y=False)
        self._wave_curve = self._wave_plot.plot([], [], pen=pg.mkPen(M1_CYAN, width=1.2))
        self._wave_cursor = pg.InfiniteLine(pos=0.0, angle=90, pen=pg.mkPen(M2_AMBER, width=2.0))
        self._wave_plot.addItem(self._wave_cursor)
        lay.addWidget(self._wave_plot, 1)

        tip = QLabel(
            "💡 音质小贴士：播放 MP3 人声时，建议在顶部点击「切至 25 kHz 静音载波」消除开关底噪；"
            "上位机已自动按当前电机 Rs/Ls 做 260 Hz 高通防抖 + 感抗预加重 + 人声增强处理。"
        )
        tip.setProperty("class", "Muted")
        tip.setWordWrap(True)
        lay.addWidget(tip)
        return page

    # ---- Sub-Tab 3: Real-Time Virtual Piano & Resonance Sweep ---------------
    def _build_piano_page(self) -> QWidget:
        page = QWidget()
        lay = QVBoxLayout(page)
        lay.setContentsMargins(6, 8, 6, 6)
        lay.setSpacing(10)

        pcard = QFrame()
        pcard.setProperty("class", "Card")
        pl = QVBoxLayout(pcard)
        pl.setContentsMargins(12, 10, 12, 10)
        pl.setSpacing(8)

        phdr = QHBoxLayout()
        phdr.addWidget(QLabel("🎹 实时虚拟钢琴（鼠标点击或键盘 Z~M / Q~U 弹奏和弦！）"))
        phdr.addStretch(1)

        self._btn_piano_arm = QPushButton("⚡ 启用钢琴发声")
        self._btn_piano_arm.setCheckable(True)
        self._btn_piano_arm.setObjectName("PrimaryBtn")
        self._btn_piano_arm.clicked.connect(self._on_toggle_piano_arm)
        phdr.addWidget(self._btn_piano_arm)

        phdr.addWidget(QLabel("八度:"))
        self._spn_oct = QSpinBox()
        self._spn_oct.setRange(-2, 2)
        self._spn_oct.setValue(0)
        self._spn_oct.valueChanged.connect(lambda v: self._piano.set_octave_shift(v))
        phdr.addWidget(self._spn_oct)

        phdr.addWidget(QLabel("音色:"))
        self._cmb_piano_wave = QComboBox()
        for wid, wname in AUDIO_WAVE_NAMES.items():
            self._cmb_piano_wave.addItem(wname, wid)
        self._cmb_piano_wave.setCurrentIndex(2)
        phdr.addWidget(self._cmb_piano_wave)
        pl.addLayout(phdr)

        self._piano = VirtualPianoWidget()
        self._piano.notes_changed.connect(self._on_piano_notes)
        pl.addWidget(self._piano)
        lay.addWidget(pcard)

        # Acoustic resonance tester card
        scard = QFrame()
        scard.setProperty("class", "Card")
        sl = QGridLayout(scard)
        sl.setContentsMargins(12, 10, 12, 10)
        sl.setSpacing(8)

        stitle = QLabel("🔊 电机声学共振甜点测试器（100 Hz – 4000 Hz 单音 / 自动扫频）")
        stitle.setProperty("class", "SectionTitle")
        sl.addWidget(stitle, 0, 0, 1, 5)

        sl.addWidget(QLabel("频率 (Hz):"), 1, 0)
        self._sld_freq = QSlider(Qt.Orientation.Horizontal)
        self._sld_freq.setRange(100, 4000)
        self._sld_freq.setValue(880)
        self._sld_freq.valueChanged.connect(lambda v: self._lbl_freq.setText(f"{v} Hz"))
        sl.addWidget(self._sld_freq, 1, 1)

        self._lbl_freq = QLabel("880 Hz")
        self._lbl_freq.setProperty("class", "MonoValue")
        self._lbl_freq.setFixedWidth(72)
        sl.addWidget(self._lbl_freq, 1, 2)

        b_beep = QPushButton("🔊 试音 500 ms")
        b_beep.setObjectName("SuccessBtn")
        b_beep.clicked.connect(self._on_test_tone)
        sl.addWidget(b_beep, 1, 3)

        self._btn_sweep = QPushButton("📈 自动扫频 (120→3200 Hz)")
        self._btn_sweep.setCheckable(True)
        self._btn_sweep.clicked.connect(self._on_toggle_sweep)
        sl.addWidget(self._btn_sweep, 1, 4)

        lay.addWidget(scard)
        lay.addStretch(1)
        return page

    # ---- Helpers & Event Handlers -------------------------------------------
    def _axis_mask(self) -> int:
        return int(self._cmb_axis.currentData() or 3)

    def _axis_token(self) -> str:
        m = self._axis_mask()
        return "ALL" if m == 3 else str(m)

    def _drive_token(self) -> str:
        return str(self._cmb_drive.currentData() or "Q")

    def _on_drive_mode_changed(self) -> None:
        drv = self._drive_token()
        self._ctrl.set_live_params(drive_mode=drv)
        if self._piano_armed or self._sweep_timer.isActive():
            self._send_cmd(f"AUDIO DRIVE {self._axis_token()} {drv}")
        tag = "🔊 强音模式 (Q轴微振)" if drv == "Q" else "🔇 稳态模式 (D轴静音)"
        self._lbl_status.setText(f"已切换发声驱动：{tag}")

    def _on_vol_changed(self) -> None:
        v = self._sld_vol.value()
        self._lbl_vol.setText(f"{v}%")
        imax = float(self._spn_imax.value())
        self._ctrl.set_live_params(vol_pct=float(v), i_max_a=imax)
        if self._piano_armed:
            self._send_cmd(f"AUDIO VOL {self._axis_token()} {v} {imax:.2f}")

    def _on_synth_param_changed(self) -> None:
        self._ctrl.set_live_params(
            tempo_scale=float(self._spn_tempo.value()),
            transpose=int(self._spn_trans.value()),
            wave_id=int(self._cmb_wave.currentData() or 1),
        )

    def _on_switch_silent_pwm(self) -> None:
        if self._any_bridge_on or self._ctrl.is_playing:
            self.stop_all_audio()
        self._send_cmd("PWMCFG 25000")
        self._lbl_status.setText("已请求切换至 25 kHz 静音载波（人耳听觉上限以上，无开关哨音）")

    def _run_mcu_demo(self, song_id: int) -> None:
        self.stop_all_audio(send_mcu_stop=False)
        self._send_cmd(f"AUDIO DEMO {self._axis_token()} {song_id} {self._drive_token()}")
        self._lbl_status.setText(f"正在播放 MCU 板载内置演示曲 #{song_id} ({self._drive_token()} 模式)...")

    # ---- MIDI handlers ------------------------------------------------------
    def _on_builtin_selected(self, name: str) -> None:
        sc = self._builtin_scores.get(name)
        if sc is not None:
            self._load_score(sc)

    def _on_open_midi(self) -> None:
        path, _ = QFileDialog.getOpenFileName(
            self,
            "选择 MIDI 或 RTTTL 乐谱文件",
            "",
            "乐谱文件 (*.mid *.midi *.rtttl *.txt);;所有文件 (*.*)",
        )
        if not path:
            return
        p = Path(path)
        try:
            if p.suffix.lower() in (".mid", ".midi"):
                score = parse_midi_file(p)
            else:
                score = parse_rtttl_text(p.read_text(encoding="utf-8", errors="ignore"), fallback_title=p.stem)
        except Exception as exc:
            QMessageBox.warning(self, "解析乐谱失败", str(exc))
            return
        self._load_score(score)
        self._lbl_status.setText(
            f"已加载 {score.source_kind}: {score.title} · {len(score.tracks)} 音轨 · {len(score.notes)} 音符 · {_fmt_time(score.duration_s)}"
        )

    def _load_score(self, score: ParsedScore) -> None:
        self._cur_score = score
        self._piano_roll.set_score(score)
        self._lbl_midi_t.setText(f"00:00 / {_fmt_time(score.duration_s)}")
        self._sld_midi_pos.setValue(0)

        self._tbl_tracks.setRowCount(len(score.tracks))
        for r, trk in enumerate(score.tracks):
            self._tbl_tracks.setItem(r, 0, QTableWidgetItem(trk.name))
            it_cnt = QTableWidgetItem(str(trk.note_count))
            it_cnt.setTextAlignment(Qt.AlignmentFlag.AlignCenter)
            self._tbl_tracks.setItem(r, 1, it_cnt)
            rng = f"{midi_note_name(trk.min_pitch)} ~ {midi_note_name(trk.max_pitch)}"
            it_rng = QTableWidgetItem(rng)
            it_rng.setTextAlignment(Qt.AlignmentFlag.AlignCenter)
            self._tbl_tracks.setItem(r, 2, it_rng)

            chk1 = QCheckBox()
            chk1.setChecked(trk.route_m1)
            chk1.stateChanged.connect(lambda st, t=trk: self._set_track_route(t, 1, st == Qt.CheckState.Checked.value))
            w1 = QWidget()
            l1 = QHBoxLayout(w1)
            l1.setContentsMargins(0, 0, 0, 0)
            l1.setAlignment(Qt.AlignmentFlag.AlignCenter)
            l1.addWidget(chk1)
            self._tbl_tracks.setCellWidget(r, 3, w1)

            chk2 = QCheckBox()
            chk2.setChecked(trk.route_m2)
            chk2.stateChanged.connect(lambda st, t=trk: self._set_track_route(t, 2, st == Qt.CheckState.Checked.value))
            w2 = QWidget()
            l2 = QHBoxLayout(w2)
            l2.setContentsMargins(0, 0, 0, 0)
            l2.setAlignment(Qt.AlignmentFlag.AlignCenter)
            l2.addWidget(chk2)
            self._tbl_tracks.setCellWidget(r, 4, w2)

    def _set_track_route(self, trk, motor: int, enabled: bool) -> None:
        if motor == 1:
            trk.route_m1 = enabled
        else:
            trk.route_m2 = enabled
        self._piano_roll.update()

    def _on_midi_play(self) -> None:
        if self._cur_score is None or not self._cur_score.notes:
            QMessageBox.information(self, "未加载乐谱", "请先选择内置曲目或上传 MIDI 文件。")
            return
        self._disarm_piano_and_sweep()
        start_s = (self._sld_midi_pos.value() / 1000.0) * self._cur_score.duration_s
        if start_s >= self._cur_score.duration_s - 0.2:
            start_s = 0.0
        self._ctrl.start_synth(
            score=self._cur_score,
            axis_mask=self._axis_mask(),
            vol_pct=float(self._sld_vol.value()),
            i_max_a=float(self._spn_imax.value()),
            dc_hold_a=float(self._spn_dc.value()),
            drive_mode=self._drive_token(),
            tempo_scale=float(self._spn_tempo.value()),
            transpose=int(self._spn_trans.value()),
            wave_id=int(self._cmb_wave.currentData() or 2),
            start_s=start_s,
        )

    def _on_midi_seek_released(self) -> None:
        self._midi_seeking = False
        if self._cur_score is not None:
            t = (self._sld_midi_pos.value() / 1000.0) * self._cur_score.duration_s
            self._ctrl.seek(t)
            self._piano_roll.set_playback(t, [], [])

    # ---- MP3 / WAV handlers -------------------------------------------------
    def _on_open_audio_file(self) -> None:
        path, _ = QFileDialog.getOpenFileName(
            self,
            "选择 MP3 / WAV / FLAC / M4A 歌曲文件",
            "",
            "音频文件 (*.mp3 *.wav *.flac *.m4a *.ogg *.aac *.wma);;所有文件 (*.*)",
        )
        if not path:
            return
        self._btn_mp3_play.setEnabled(False)
        self._bar_decode.setValue(0)
        self._bar_decode.setVisible(True)
        self._lbl_mp3_file.setText(f"正在解码: {Path(path).name} ...")
        self._decoder.decode_file(path, target_rate=24000)

    def _on_decode_progress(self, pct: int) -> None:
        self._bar_decode.setValue(pct)

    def _on_decode_failed(self, err: str) -> None:
        self._bar_decode.setVisible(False)
        self._lbl_mp3_file.setText(err)
        QMessageBox.warning(self, "音频解码失败", err)

    def _on_decode_done(self, stereo: np.ndarray, rate: int, title: str) -> None:
        self._bar_decode.setVisible(False)
        self._raw_audio = stereo
        self._raw_rate = rate
        self._raw_title = title
        self._extracted_score = None
        self._recondition_loaded_audio()
        self._btn_mp3_play.setEnabled(True)

    def _recondition_loaded_audio(self) -> None:
        if self._raw_audio is None:
            return
        dst_rate = int(self._cmb_rate.currentData() or 12000)
        stereo_out = self._chk_stereo.isChecked() and (self._axis_mask() == 3)
        prof_name = self._cmb_dsp.currentText()
        ulaw, preview, dur_s = prepare_pcm_ulaw_stream(
            self._raw_audio,
            self._raw_rate,
            dst_rate=dst_rate,
            stereo_out=stereo_out,
            rs_m1=self._motor_rs[0],
            ls_m1=self._motor_ls[0],
            rs_m2=self._motor_rs[1],
            ls_m2=self._motor_ls[1],
            profile_name=prof_name,
        )
        self._pcm_ulaw = ulaw
        self._pcm_dur_s = dur_s
        self._lbl_mp3_file.setText(
            f"已就绪: {self._raw_title} · {_fmt_time(dur_s)} · {dst_rate / 1000:.0f} kHz μ-law "
            f"({'立体声' if stereo_out else '单声道'}, {len(ulaw) / 1024:.0f} KB)"
        )
        self._lbl_mp3_t.setText(f"00:00 / {_fmt_time(dur_s)}")
        self._sld_mp3_pos.setValue(0)

        # Downsample waveform to ~2000 points for crisp, fast plot
        n = preview.size
        step = max(1, n // 2000)
        y_ds = preview[::step]
        t_ds = np.linspace(0.0, dur_s, y_ds.size)
        self._wave_curve.setData(t_ds, y_ds)
        self._wave_plot.setXRange(0.0, max(1.0, dur_s))
        self._wave_cursor.setValue(0.0)

    def _on_mp3_play(self) -> None:
        if self._raw_audio is None:
            return
        self._disarm_piano_and_sweep()
        if self._rad_melody.isChecked():
            if self._extracted_score is None:
                self._lbl_status.setText("正在通过谐波积谱(HPS)提取主旋律...")
                self._extracted_score = extract_melody_from_audio(
                    self._raw_audio, self._raw_rate, title=self._raw_title
                )
            start_s = (self._sld_mp3_pos.value() / 1000.0) * self._extracted_score.duration_s
            self._ctrl.start_synth(
                score=self._extracted_score,
                axis_mask=self._axis_mask(),
                vol_pct=float(self._sld_vol.value()),
                i_max_a=float(self._spn_imax.value()),
                dc_hold_a=float(self._spn_dc.value()),
                drive_mode=self._drive_token(),
                wave_id=2,
                start_s=start_s,
            )
            return

        # Direct Motor-Speaker PCM streaming
        dst_rate = int(self._cmb_rate.currentData() or 12000)
        stereo_out = self._chk_stereo.isChecked() and (self._axis_mask() == 3)
        # Ensure stereo/mono encoding matches current axis selection
        self._recondition_loaded_audio()
        start_s = (self._sld_mp3_pos.value() / 1000.0) * self._pcm_dur_s
        if start_s >= self._pcm_dur_s - 0.2:
            start_s = 0.0
        self._ctrl.start_pcm(
            ulaw_bytes=self._pcm_ulaw,
            sample_rate_hz=dst_rate,
            stereo=stereo_out,
            axis_mask=self._axis_mask(),
            vol_pct=float(self._sld_vol.value()),
            i_max_a=float(self._spn_imax.value()),
            dc_hold_a=float(self._spn_dc.value()),
            drive_mode=self._drive_token(),
            title=self._raw_title,
            start_s=start_s,
        )

    def _on_mp3_seek_released(self) -> None:
        self._mp3_seeking = False
        dur = self._pcm_dur_s
        if self._rad_melody.isChecked() and self._extracted_score is not None:
            dur = self._extracted_score.duration_s
        t = (self._sld_mp3_pos.value() / 1000.0) * dur
        self._ctrl.seek(t)
        self._wave_cursor.setValue(t)

    # ---- Virtual Piano & Sweep handlers -------------------------------------
    def _disarm_piano_and_sweep(self) -> None:
        if self._sweep_timer.isActive():
            self._sweep_timer.stop()
            self._btn_sweep.setChecked(False)
        if self._piano_armed:
            self._piano_armed = False
            self._btn_piano_arm.setChecked(False)
            self._btn_piano_arm.setText("⚡ 启用钢琴发声")
            self._piano.release_all()

    def _on_toggle_piano_arm(self, checked: bool) -> None:
        if checked:
            self._ctrl.stop(send_mcu_stop=False)
            if self._sweep_timer.isActive():
                self._sweep_timer.stop()
                self._btn_sweep.setChecked(False)
            self._piano_armed = True
            self._btn_piano_arm.setText("🟢 钢琴已武装（点击关闭）")
            imax = float(self._spn_imax.value())
            dc = float(self._spn_dc.value())
            vol = self._sld_vol.value()
            self._send_cmd(f"AUDIO START {self._axis_token()} SYNTH 12000 {imax:.2f} {dc:.2f} {self._drive_token()}")
            self._send_cmd(f"AUDIO VOL {self._axis_token()} {vol} {imax:.2f}")
            self._piano.setFocus()
            self._lbl_status.setText("虚拟钢琴已武装：请用鼠标点击琴键或按电脑键盘 Z~M / Q~U 弹奏！")
        else:
            self._disarm_piano_and_sweep()
            self._send_cmd("AUDIO STOP ALL")
            self._lbl_status.setText("已退出虚拟钢琴模式")

    def _on_piano_notes(self, pitches: List[int]) -> None:
        if not self._piano_armed:
            return
        wid = int(self._cmb_piano_wave.currentData() or 1)
        voices = [(midi_note_to_hz(p), 0.90, wid) for p in pitches[:6]]
        self._send_raw(pack_audio_synth_frame(self._axis_mask(), voices))

    def _on_test_tone(self) -> None:
        self._disarm_piano_and_sweep()
        self._ctrl.stop(send_mcu_stop=False)
        freq = self._sld_freq.value()
        vol = self._sld_vol.value()
        wid = int(self._cmb_piano_wave.currentData() or 1)
        wname = ("SIN", "TRI", "SQR", "SAW")[wid & 3]
        self._send_cmd(f"AUDIO DRIVE {self._axis_token()} {self._drive_token()}")
        self._send_cmd(f"AUDIO TONE {self._axis_token()} {freq} 500 {vol} {wname}")
        self._send_cmd(f"AUDIO VOL {self._axis_token()} {vol} {float(self._spn_imax.value()):.2f}")

    def _on_toggle_sweep(self, checked: bool) -> None:
        if checked:
            self._disarm_piano_and_sweep()
            self._ctrl.stop(send_mcu_stop=False)
            self._btn_sweep.setChecked(True)
            self._sweep_freq = 120.0
            imax = float(self._spn_imax.value())
            dc = float(self._spn_dc.value())
            vol = self._sld_vol.value()
            self._send_cmd(f"AUDIO START {self._axis_token()} SYNTH 12000 {imax:.2f} {dc:.2f} {self._drive_token()}")
            self._send_cmd(f"AUDIO VOL {self._axis_token()} {vol} {imax:.2f}")
            self._sweep_timer.start()
            self._lbl_status.setText("正在执行 120 → 3200 Hz 对数扫频（聆听电机共振甜点频段）...")
        else:
            self._sweep_timer.stop()
            self._send_cmd("AUDIO STOP ALL")
            self._lbl_status.setText("扫频已停止")

    def _on_sweep_tick(self) -> None:
        if self._sweep_freq > 3200.0:
            self._sweep_timer.stop()
            self._btn_sweep.setChecked(False)
            self._send_cmd("AUDIO STOP ALL")
            self._lbl_status.setText("共振扫频完成")
            return
        self._sld_freq.blockSignals(True)
        self._sld_freq.setValue(int(self._sweep_freq))
        self._sld_freq.blockSignals(False)
        self._lbl_freq.setText(f"{int(self._sweep_freq)} Hz")
        self._send_raw(pack_audio_synth_frame(self._axis_mask(), [(self._sweep_freq, 0.85, 0)]))
        self._sweep_freq *= 1.022  # ~6 seconds logarithmic sweep 120..3200 Hz

    # ---- Playback feedback & external hooks ---------------------------------
    def _on_toggle_pause(self) -> None:
        paused = self._ctrl.toggle_pause()
        self._btn_midi_pause.setText("▶ 继续" if paused else "⏸ 暂停")

    def _on_playback_state(self, is_playing: bool, text: str) -> None:
        self._lbl_status.setText(text)
        if not is_playing:
            self._btn_midi_pause.setText("⏸ 暂停")

    def _on_playback_pos(self, cur_s: float, total_s: float) -> None:
        ratio = int(max(0.0, min(1.0, cur_s / max(0.01, total_s))) * 1000.0)
        t_txt = f"{_fmt_time(cur_s)} / {_fmt_time(total_s)}"
        if self._sub_tabs.currentIndex() == 0:
            self._lbl_midi_t.setText(t_txt)
            if not self._midi_seeking:
                self._sld_midi_pos.setValue(ratio)
        elif self._sub_tabs.currentIndex() == 1:
            self._lbl_mp3_t.setText(t_txt)
            self._wave_cursor.setValue(cur_s)
            if not self._mp3_seeking:
                self._sld_mp3_pos.setValue(ratio)

    def _on_active_notes(self, m1: List[int], m2: List[int]) -> None:
        if self._cur_score is not None:
            self._piano_roll.set_playback(self._ctrl._cur_time_s, m1, m2)

    def on_audio_stat(self, stat: AudioStatusFrame) -> None:
        self._ctrl.update_mcu_audio_stat(stat)
        a0, a1 = stat.axes
        self._bar_buf1.setValue(a0.fill_pct)
        self._bar_buf2.setValue(a1.fill_pct)
        agc_tag = " · ⚡AGC" if (a0.agc_active or a1.agc_active) else ""
        drv_tag = a0.drive_name if a0.active else (a1.drive_name if a1.active else self._drive_token())
        self._lbl_audio_diag.setText(
            f"{drv_tag} · 复音: {a0.voices}/{a1.voices} · 峰值: {a0.peak_ma}/{a1.peak_ma} mA · 欠载: {a0.underruns + a1.underruns}{agc_tag}"
        )

    def on_telemetry(self, last: BoardTelemetry) -> None:
        self._any_bridge_on = last.axes[0].bridge_on or last.axes[1].bridge_on

    def handle_ascii_line(self, line: str) -> None:
        if line.startswith("PARAMS M1 ") or line.startswith("PARAMS M2 "):
            idx = 0 if line.startswith("PARAMS M1 ") else 1
            kv = dict(re.findall(r"([A-Za-z0-9_]+)=([^\s]+)", line))
            try:
                if "rs" in kv:
                    self._motor_rs[idx] = float(kv["rs"])
                if "ls_mh" in kv:
                    self._motor_ls[idx] = float(kv["ls_mh"]) * 1e-3
            except ValueError:
                pass
        elif line.startswith(("PWMCFG ", "OK PWMCFG ")):
            kv = dict(re.findall(r"([A-Za-z0-9_]+)=([^\s]+)", line))
            if "pwm_hz" in kv:
                try:
                    self._pwm_hz = int(kv["pwm_hz"])
                    silent = self._pwm_hz >= 24000
                    self._btn_pwm_silent.setText(
                        f"🔇 静音载波 {self._pwm_hz // 1000} kHz ✓" if silent else "🔇 切至 25 kHz 静音载波"
                    )
                except ValueError:
                    pass
        elif line.startswith("EVENT AUDIO_DONE"):
            self._lbl_status.setText(f"MCU 播放完成 ({line})")

    def stop_all_audio(self, send_mcu_stop: bool = True) -> None:
        self._disarm_piano_and_sweep()
        self._ctrl.stop(send_mcu_stop=send_mcu_stop)

    def shutdown(self) -> None:
        self._decoder.cancel()
        self.stop_all_audio(send_mcu_stop=False)
