"""Real-time Motor Audio Playback & Closed-Loop PCM Streamer.

Handles two high-precision playback engines on a dedicated background thread:
  1. Polyphonic Synth Sequencer (MIDI / RTTTL / Built-in / Extracted Melody):
     - Sends compact TYPE_AUDIO_SYNTH (0x11) frames at up to 100 Hz on note changes
     - Independent M1 & M2 track routing (stereo dual-motor duet!)
     - Live tempo scale, semitone transpose, waveform switching, pause/resume, seek
  2. Closed-Loop Watermark-Paced PCM Streamer (MP3 / WAV / FLAC / M4A):
     - Streams 180-byte u-law chunks via TYPE_AUDIO_PCM (0x10)
     - Uses 50 Hz MCU buffer fill_pct feedback (TYPE_AUDIO_STAT 0x12) to maintain
       buffer around 45%..65%, eliminating clock drift and underruns over long songs!
"""

from __future__ import annotations

import threading
import time
from typing import Callable, Dict, List, Optional, Tuple

from PySide6.QtCore import QObject, Signal

from ..protocol.constants import (
    AudioStatusFrame,
    pack_audio_pcm_frame,
    pack_audio_synth_frame,
)
from .midi_parser import ParsedScore, midi_note_to_hz


class AudioPlaybackController(QObject):
    """Thread-safe controller bridging CMFOC Studio AudioTab and UartLink."""

    playback_state_changed = Signal(bool, str)          # (is_playing, status_text)
    position_updated = Signal(float, float)             # (cur_s, total_s)
    active_notes_updated = Signal(list, list)           # (m1_pitches, m2_pitches)

    def __init__(
        self,
        send_cmd: Callable[[str], None],
        send_raw: Callable[[bytes], bool],
        parent: Optional[QObject] = None,
    ) -> None:
        super().__init__(parent)
        self._send_cmd = send_cmd
        self._send_raw = send_raw

        self._lock = threading.Lock()
        self._stop_evt = threading.Event()
        self._thread: Optional[threading.Thread] = None

        self._mode = "IDLE"        # "IDLE" | "SYNTH" | "PCM"
        self._playing = False
        self._paused = False
        self._axis_mask = 3
        self._i_max_a = 0.65
        self._dc_hold_a = 0.10
        self._vol_pct = 90.0
        self._drive_mode = "Q"     # "Q" = Q-axis loud mode, "D" = D-axis quiet stable mode

        # Synth live parameters
        self._score: Optional[ParsedScore] = None
        self._tempo_scale = 1.0
        self._transpose = 0
        self._wave_id = 1          # TRI default (warm & musical)
        self._cur_time_s = 0.0
        self._seek_req_s: Optional[float] = None

        # PCM stream state
        self._pcm_ulaw = b""
        self._pcm_rate_hz = 12000
        self._pcm_stereo = False
        self._pcm_dur_s = 0.0
        self._pcm_byte_pos = 0
        self._pcm_seq = 0

        # MCU buffer watermark feedback (updated from TYPE_AUDIO_STAT 0x12)
        self._mcu_fill_pct = [0, 0]
        self._mcu_stat_time = 0.0

    @property
    def is_playing(self) -> bool:
        return self._playing

    def update_mcu_audio_stat(self, stat: AudioStatusFrame) -> None:
        with self._lock:
            self._mcu_fill_pct[0] = int(stat.axes[0].fill_pct)
            self._mcu_fill_pct[1] = int(stat.axes[1].fill_pct)
            self._mcu_stat_time = stat.host_time

    def set_live_params(
        self,
        vol_pct: Optional[float] = None,
        i_max_a: Optional[float] = None,
        dc_hold_a: Optional[float] = None,
        drive_mode: Optional[str] = None,
        tempo_scale: Optional[float] = None,
        transpose: Optional[int] = None,
        wave_id: Optional[int] = None,
    ) -> None:
        send_vol = False
        send_drv = False
        with self._lock:
            if vol_pct is not None:
                self._vol_pct = max(0.0, min(100.0, float(vol_pct)))
                send_vol = True
            if i_max_a is not None:
                self._i_max_a = max(0.05, float(i_max_a))
                send_vol = True
            if dc_hold_a is not None:
                self._dc_hold_a = max(0.0, float(dc_hold_a))
            if drive_mode is not None:
                self._drive_mode = "D" if str(drive_mode).upper().startswith("D") else "Q"
                send_drv = True
            if tempo_scale is not None:
                self._tempo_scale = max(0.25, min(3.0, float(tempo_scale)))
            if transpose is not None:
                self._transpose = max(-24, min(24, int(transpose)))
            if wave_id is not None:
                self._wave_id = int(wave_id) & 0x03
            playing = self._playing
            mask = self._axis_mask
            vp = self._vol_pct
            im = self._i_max_a
            drv = self._drive_mode
        if playing:
            mask_tok = "ALL" if mask == 3 else str(mask)
            if send_vol:
                self._send_cmd(f"AUDIO VOL {mask_tok} {vp:.0f} {im:.2f}")
            if send_drv:
                self._send_cmd(f"AUDIO DRIVE {mask_tok} {drv}")

    def start_synth(
        self,
        score: ParsedScore,
        axis_mask: int,
        vol_pct: float,
        i_max_a: float,
        dc_hold_a: float,
        drive_mode: str = "Q",
        tempo_scale: float = 1.0,
        transpose: int = 0,
        wave_id: int = 2,
        start_s: float = 0.0,
    ) -> None:
        self.stop(send_mcu_stop=False)
        drv = "D" if str(drive_mode).upper().startswith("D") else "Q"
        with self._lock:
            self._mode = "SYNTH"
            self._score = score
            self._axis_mask = axis_mask & 0x03 or 1
            self._vol_pct = vol_pct
            self._i_max_a = i_max_a
            self._dc_hold_a = dc_hold_a
            self._drive_mode = drv
            self._tempo_scale = tempo_scale
            self._transpose = transpose
            self._wave_id = wave_id & 0x03
            self._cur_time_s = max(0.0, start_s)
            self._seek_req_s = None
            self._paused = False
            self._playing = True

        mask_tok = "ALL" if self._axis_mask == 3 else str(self._axis_mask)
        self._send_cmd(f"AUDIO START {mask_tok} SYNTH 12000 {i_max_a:.2f} {dc_hold_a:.2f} {drv}")
        self._send_cmd(f"AUDIO VOL {mask_tok} {vol_pct:.0f} {i_max_a:.2f}")

        self._stop_evt.clear()
        self._thread = threading.Thread(target=self._run_synth_loop, name="cmfoc-audio-synth", daemon=True)
        self._thread.start()
        self.playback_state_changed.emit(True, f"正在演奏: {score.title}")

    def start_pcm(
        self,
        ulaw_bytes: bytes,
        sample_rate_hz: int,
        stereo: bool,
        axis_mask: int,
        vol_pct: float,
        i_max_a: float,
        dc_hold_a: float,
        drive_mode: str = "Q",
        title: str = "PCM 音频",
        start_s: float = 0.0,
    ) -> None:
        self.stop(send_mcu_stop=False)
        drv = "D" if str(drive_mode).upper().startswith("D") else "Q"
        bpf = 2 if stereo else 1
        total_frames = len(ulaw_bytes) // bpf
        dur_s = total_frames / float(max(1, sample_rate_hz))
        start_frame = max(0, min(total_frames, int(start_s * sample_rate_hz)))

        with self._lock:
            self._mode = "PCM"
            self._pcm_ulaw = ulaw_bytes
            self._pcm_rate_hz = int(sample_rate_hz)
            self._pcm_stereo = bool(stereo)
            self._pcm_dur_s = dur_s
            self._pcm_byte_pos = start_frame * bpf
            self._pcm_seq = 0
            self._axis_mask = axis_mask & 0x03 or 1
            self._vol_pct = vol_pct
            self._i_max_a = i_max_a
            self._dc_hold_a = dc_hold_a
            self._drive_mode = drv
            self._cur_time_s = start_frame / float(max(1, sample_rate_hz))
            self._seek_req_s = None
            self._paused = False
            self._playing = True
            self._mcu_fill_pct = [0, 0]
            self._mcu_stat_time = 0.0

        mask_tok = "ALL" if self._axis_mask == 3 else str(self._axis_mask)
        self._send_cmd(f"AUDIO START {mask_tok} PCM {sample_rate_hz} {i_max_a:.2f} {dc_hold_a:.2f} {drv}")
        self._send_cmd(f"AUDIO VOL {mask_tok} {vol_pct:.0f} {i_max_a:.2f}")

        self._stop_evt.clear()
        self._thread = threading.Thread(target=self._run_pcm_loop, name="cmfoc-audio-pcm", daemon=True)
        self._thread.start()
        self.playback_state_changed.emit(True, f"正在直放: {title}")

    def toggle_pause(self) -> bool:
        with self._lock:
            if not self._playing:
                return False
            self._paused = not self._paused
            paused = self._paused
            mask = self._axis_mask
            mode = self._mode
        if paused and mode == "SYNTH":
            self._send_raw(pack_audio_synth_frame(mask, []))
        self.playback_state_changed.emit(True, "已暂停" if paused else "播放中")
        return paused

    def seek(self, target_s: float) -> None:
        with self._lock:
            if self._playing:
                self._seek_req_s = max(0.0, float(target_s))

    def stop(self, send_mcu_stop: bool = True) -> None:
        self._stop_evt.set()
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=0.5)
        self._thread = None
        was_playing = self._playing
        with self._lock:
            self._playing = False
            self._paused = False
            self._mode = "IDLE"
        if send_mcu_stop:
            self._send_cmd("AUDIO STOP ALL")
        if was_playing:
            self.active_notes_updated.emit([], [])
            self.playback_state_changed.emit(False, "已停止")

    def _run_synth_loop(self) -> None:
        # Wait 190 ms for MCU soft d-axis alignment before emitting first note
        if self._stop_evt.wait(0.19):
            return

        last_t = time.perf_counter()
        last_ui = last_t
        last_m1_sig: Tuple[Tuple[int, int, int], ...] = ()
        last_m2_sig: Tuple[Tuple[int, int, int], ...] = ()

        while not self._stop_evt.is_set():
            now = time.perf_counter()
            dt = min(0.05, max(0.0, now - last_t))
            last_t = now

            with self._lock:
                score = self._score
                paused = self._paused
                tempo = self._tempo_scale
                trans = self._transpose
                wave_id = self._wave_id
                axis_mask = self._axis_mask
                if self._seek_req_s is not None:
                    self._cur_time_s = self._seek_req_s
                    self._seek_req_s = None
                elif not paused:
                    self._cur_time_s += dt * tempo
                cur_s = self._cur_time_s

            if score is None:
                break

            if cur_s >= score.duration_s + 0.15:
                self._send_raw(pack_audio_synth_frame(axis_mask, []))
                time.sleep(0.05)
                self._send_cmd("AUDIO STOP ALL")
                with self._lock:
                    self._playing = False
                    self._mode = "IDLE"
                self.position_updated.emit(score.duration_s, score.duration_s)
                self.active_notes_updated.emit([], [])
                self.playback_state_changed.emit(False, "演奏完成")
                return

            if paused:
                time.sleep(0.02)
                continue

            # Collect active notes for M1 and M2 based on track routing
            m1_tracks = {t.index for t in score.tracks if t.route_m1}
            m2_tracks = {t.index for t in score.tracks if t.route_m2}
            m1_raw: Dict[int, float] = {}
            m2_raw: Dict[int, float] = {}

            for n in score.notes:
                if n.start_s > cur_s:
                    break
                if n.end_s > cur_s:
                    if (axis_mask & 1) and (n.track_idx in m1_tracks):
                        if n.pitch not in m1_raw or n.velocity > m1_raw[n.pitch]:
                            m1_raw[n.pitch] = n.velocity
                    if (axis_mask & 2) and (n.track_idx in m2_tracks):
                        if n.pitch not in m2_raw or n.velocity > m2_raw[n.pitch]:
                            m2_raw[n.pitch] = n.velocity

            # Prioritize top 6 highest-velocity / highest-pitch voices per motor
            m1_sel = sorted(m1_raw.items(), key=lambda kv: (kv[1], kv[0]), reverse=True)[:6]
            m2_sel = sorted(m2_raw.items(), key=lambda kv: (kv[1], kv[0]), reverse=True)[:6]

            m1_voices = [(midi_note_to_hz(p, trans), v, wave_id) for p, v in m1_sel]
            m2_voices = [(midi_note_to_hz(p, trans), v, wave_id) for p, v in m2_sel]

            m1_sig = tuple((int(round(f * 10)), int(round(a * 1000)), w) for f, a, w in m1_voices)
            m2_sig = tuple((int(round(f * 10)), int(round(a * 1000)), w) for f, a, w in m2_voices)

            if (axis_mask == 3) and (m1_sig == m2_sig):
                if m1_sig != last_m1_sig or m2_sig != last_m2_sig:
                    self._send_raw(pack_audio_synth_frame(3, m1_voices))
                    last_m1_sig = m1_sig
                    last_m2_sig = m2_sig
            else:
                if (axis_mask & 1) and m1_sig != last_m1_sig:
                    self._send_raw(pack_audio_synth_frame(1, m1_voices))
                    last_m1_sig = m1_sig
                if (axis_mask & 2) and m2_sig != last_m2_sig:
                    self._send_raw(pack_audio_synth_frame(2, m2_voices))
                    last_m2_sig = m2_sig

            if (now - last_ui) >= 0.033:
                last_ui = now
                self.position_updated.emit(cur_s, score.duration_s)
                self.active_notes_updated.emit([p for p, _ in m1_sel], [p for p, _ in m2_sel])

            time.sleep(0.01)

    def _run_pcm_loop(self) -> None:
        # Wait 120 ms so MCU enters AXIS_AUDIO before initial pre-buffer burst
        if self._stop_evt.wait(0.12):
            return

        chunk_bytes = 180  # 180 bytes mono (15 ms @ 12 kHz) or 90 stereo L/R pairs (7.5 ms)
        last_ui = time.perf_counter()
        next_pace_t = time.perf_counter()

        while not self._stop_evt.is_set():
            with self._lock:
                paused = self._paused
                ulaw = self._pcm_ulaw
                rate = self._pcm_rate_hz
                stereo = self._pcm_stereo
                dur_s = self._pcm_dur_s
                axis_mask = self._axis_mask
                bpf = 2 if stereo else 1
                if self._seek_req_s is not None:
                    f_idx = max(0, min(len(ulaw) // bpf, int(self._seek_req_s * rate)))
                    self._pcm_byte_pos = f_idx * bpf
                    self._seek_req_s = None
                    next_pace_t = time.perf_counter()
                pos = self._pcm_byte_pos
                fill0 = self._mcu_fill_pct[0]
                fill1 = self._mcu_fill_pct[1]
                stat_age = time.perf_counter() - self._mcu_stat_time

            if paused:
                time.sleep(0.02)
                next_pace_t = time.perf_counter()
                continue

            if pos >= len(ulaw):
                # Wait briefly for MCU ring buffer to finish playing remaining buffered samples
                for _ in range(30):
                    if self._stop_evt.is_set():
                        return
                    with self._lock:
                        fmax = max(
                            self._mcu_fill_pct[0] if (axis_mask & 1) else 0,
                            self._mcu_fill_pct[1] if (axis_mask & 2) else 0,
                        )
                    if fmax <= 2:
                        break
                    time.sleep(0.05)
                self._send_cmd("AUDIO STOP ALL")
                with self._lock:
                    self._playing = False
                    self._mode = "IDLE"
                self.position_updated.emit(dur_s, dur_s)
                self.playback_state_changed.emit(False, "播放完成")
                return

            # Closed-loop watermark flow control when MCU status feedback is fresh (< 0.5 s)
            if stat_age < 0.5:
                active_fills = []
                if axis_mask & 1:
                    active_fills.append(fill0)
                if axis_mask & 2:
                    active_fills.append(fill1)
                fill_max = max(active_fills) if active_fills else 0
                if fill_max >= 62:
                    time.sleep(0.010)
                    next_pace_t = time.perf_counter()
                    continue
                burst = 4 if fill_max < 28 else (2 if fill_max < 48 else 1)
            else:
                # Open-loop fallback pacing if telemetry/stat hasn't arrived yet
                now_p = time.perf_counter()
                if now_p < next_pace_t:
                    time.sleep(min(0.010, next_pace_t - now_p))
                    continue
                burst = 1

            for _ in range(burst):
                if self._stop_evt.is_set() or pos >= len(ulaw):
                    break
                end = min(len(ulaw), pos + chunk_bytes)
                if stereo and ((end - pos) & 1):
                    end -= 1
                if end <= pos:
                    break
                chunk = ulaw[pos:end]
                seq = self._pcm_seq
                self._pcm_seq = (seq + 1) & 0xFFFF
                ok = self._send_raw(pack_audio_pcm_frame(axis_mask, stereo, seq, chunk))
                if not ok:
                    time.sleep(0.005)
                    break
                pos = end
                chunk_dur = (len(chunk) / float(bpf)) / float(max(1, rate))
                next_pace_t = max(time.perf_counter(), next_pace_t + chunk_dur)

            with self._lock:
                self._pcm_byte_pos = pos
                cur_s = (pos / float(bpf)) / float(max(1, rate))
                self._cur_time_s = cur_s

            now_u = time.perf_counter()
            if (now_u - last_ui) >= 0.06:
                last_ui = now_u
                self.position_updated.emit(cur_s, dur_s)

            time.sleep(0.004)
