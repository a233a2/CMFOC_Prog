"""Asynchronous Audio File Decoder (WAV stdlib + PySide6 QtMultimedia for MP3/FLAC/M4A/OGG).

Zero external binaries (no ffmpeg install required) — uses PySide6's built-in QtMultimedia
backend natively on Windows to decode MP3, FLAC, M4A, AAC, OGG, WMA, and WAV into float32
stereo NumPy arrays without blocking the Qt UI thread.
"""

from __future__ import annotations

import wave
from pathlib import Path
from typing import List, Optional, Tuple

import numpy as np
from PySide6.QtCore import QObject, QUrl, Signal
from PySide6.QtMultimedia import QAudioDecoder, QAudioFormat


def decode_wav_sync(path: str | Path) -> Tuple[np.ndarray, int]:
    """Fast synchronous stdlib WAV decoder -> (float32 (N, 2) stereo, sample_rate)."""
    p = Path(path)
    with wave.open(str(p), "rb") as wf:
        ch = wf.getnchannels()
        sw = wf.getsampwidth()
        rate = wf.getframerate()
        nframes = wf.getnframes()
        raw = wf.readframes(nframes)

    if sw == 1:
        arr = (np.frombuffer(raw, dtype=np.uint8).astype(np.float32) - 128.0) / 128.0
    elif sw == 2:
        arr = np.frombuffer(raw, dtype=np.int16).astype(np.float32) / 32768.0
    elif sw == 3:
        b = np.frombuffer(raw, dtype=np.uint8).reshape(-1, 3)
        i32 = (b[:, 0].astype(np.int32) | (b[:, 1].astype(np.int32) << 8) | (b[:, 2].astype(np.int32) << 16))
        i32 = np.where(i32 & 0x800000, i32 - 0x1000000, i32)
        arr = i32.astype(np.float32) / 8388608.0
    elif sw == 4:
        arr = np.frombuffer(raw, dtype=np.int32).astype(np.float32) / 2147483648.0
    else:
        raise ValueError(f"不支持的 WAV 位深: {sw * 8}-bit")

    if ch <= 1:
        stereo = np.column_stack([arr, arr])
    else:
        reshaped = arr.reshape(-1, ch)
        stereo = reshaped[:, :2].copy()
    return stereo.astype(np.float32, copy=False), int(rate)


class QtAudioFileDecoder(QObject):
    """Non-blocking QtMultimedia audio file decoder (MP3 / WAV / FLAC / M4A / OGG / AAC)."""

    progress = Signal(int)                    # 0..100
    finished_ok = Signal(object, int, str)    # (stereo_f32_ndarray, sample_rate, title)
    failed = Signal(str)

    def __init__(self, parent: Optional[QObject] = None) -> None:
        super().__init__(parent)
        self._decoder: Optional[QAudioDecoder] = None
        self._chunks: List[np.ndarray] = []
        self._title = ""
        self._target_rate = 24000
        self._active = False

    def cancel(self) -> None:
        self._active = False
        if self._decoder is not None:
            try:
                self._decoder.stop()
            except Exception:
                pass
            self._decoder.deleteLater()
            self._decoder = None
        self._chunks.clear()

    def decode_file(self, path: str | Path, target_rate: int = 24000) -> None:
        self.cancel()
        p = Path(path)
        if not p.exists():
            self.failed.emit(f"文件不存在: {p}")
            return
        self._title = p.stem
        self._target_rate = int(target_rate)

        # Fast path for standard PCM WAV files
        if p.suffix.lower() == ".wav":
            try:
                stereo, rate = decode_wav_sync(p)
                self.progress.emit(100)
                self.finished_ok.emit(stereo, rate, self._title)
                return
            except Exception:
                # Fall through to QAudioDecoder for IEEE-float / ADPCM WAV variants
                pass

        dec = QAudioDecoder(self)
        fmt = QAudioFormat()
        fmt.setSampleRate(self._target_rate)
        fmt.setChannelCount(2)
        fmt.setSampleFormat(QAudioFormat.SampleFormat.Int16)
        dec.setAudioFormat(fmt)
        dec.setSource(QUrl.fromLocalFile(str(p.resolve())))

        dec.bufferReady.connect(self._on_buffer_ready)
        dec.finished.connect(self._on_finished)
        dec.error.connect(self._on_error)
        dec.positionChanged.connect(self._on_pos_changed)

        self._decoder = dec
        self._chunks = []
        self._active = True
        self.progress.emit(2)
        dec.start()

    def _on_pos_changed(self, pos_ms: int) -> None:
        if not self._active or self._decoder is None:
            return
        dur = self._decoder.duration()
        if dur > 0:
            pct = max(2, min(98, int(pos_ms * 100 / dur)))
            self.progress.emit(pct)

    def _on_buffer_ready(self) -> None:
        if not self._active or self._decoder is None:
            return
        while self._decoder.bufferAvailable():
            buf = self._decoder.read()
            if not buf.isValid():
                break
            raw = bytes(buf.constData())
            if not raw:
                continue
            fmt = buf.format()
            sf = fmt.sampleFormat()
            ch = max(1, fmt.channelCount())
            if sf == QAudioFormat.SampleFormat.Float:
                arr = np.frombuffer(raw, dtype=np.float32).copy()
            elif sf == QAudioFormat.SampleFormat.Int16:
                arr = np.frombuffer(raw, dtype=np.int16).astype(np.float32) / 32768.0
            elif sf == QAudioFormat.SampleFormat.Int32:
                arr = np.frombuffer(raw, dtype=np.int32).astype(np.float32) / 2147483648.0
            elif sf == QAudioFormat.SampleFormat.UInt8:
                arr = (np.frombuffer(raw, dtype=np.uint8).astype(np.float32) - 128.0) / 128.0
            else:
                continue
            n_frames = arr.size // ch
            if n_frames <= 0:
                continue
            arr = arr[: n_frames * ch].reshape(n_frames, ch)
            if ch == 1:
                stereo = np.column_stack([arr[:, 0], arr[:, 0]])
            else:
                stereo = arr[:, :2].copy()
            self._chunks.append(stereo)

    def _on_finished(self) -> None:
        if not self._active:
            return
        self._active = False
        rate = self._target_rate
        if self._decoder is not None:
            try:
                r = self._decoder.audioFormat().sampleRate()
                if r > 0:
                    rate = r
            except Exception:
                pass
            self._decoder.deleteLater()
            self._decoder = None
        if not self._chunks:
            self.failed.emit("音频解码结果为空（文件可能损坏或编码不受系统支持）")
            return
        stereo = np.concatenate(self._chunks, axis=0).astype(np.float32, copy=False)
        self._chunks.clear()
        self.progress.emit(100)
        self.finished_ok.emit(stereo, int(rate), self._title)

    def _on_error(self, _err) -> None:
        if not self._active:
            return
        msg = self._decoder.errorString() if self._decoder is not None else "解码器错误"
        self.cancel()
        self.failed.emit(f"音频解码失败: {msg}")
