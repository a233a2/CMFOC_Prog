"""Motor-Speaker DSP Conditioning & MP3-to-Melody Pitch Extraction (Pure NumPy).

Conditioning pipeline transforms raw stereo MP3/WAV audio into crisp, safe, intelligible
audio tailored for BLDC stator/bell electromagnetic radiation:
  1. Frequency-domain Zero-Phase High-Pass Filter (cuts sub-bass < 240 Hz that only heats
     windings and shakes the rotor without producing audible sound).
  2. Motor RL Impedance Pre-Emphasis + Vocal Presence Boost (compensates inductive current
     rolloff |Z(f)| = sqrt(Rs^2 + (2*pi*f*Ls)^2) capped smoothly to avoid high-freq hiss).
  3. Anti-Aliasing Low-Pass & Resampling to MCU streaming sample rate (e.g. 12 kHz).
  4. Smooth Dynamic Range Compression (DRC) + Soft Limiter so vocals stay clear and loud.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import List, Tuple

import numpy as np

from .midi_parser import MidiNote, MidiTrackInfo, ParsedScore, hz_to_midi_note
from .ulaw import encode_ulaw


@dataclass(frozen=True)
class MotorDspProfile:
    name: str
    hpf_hz: float
    vocal_boost_db: float
    pre_emph_max_db: float
    drc_drive: float


DSP_PRESETS = {
    "人声清晰 (推荐)": MotorDspProfile("人声清晰 (推荐)", hpf_hz=260.0, vocal_boost_db=6.0, pre_emph_max_db=8.0, drc_drive=2.8),
    "强力共振 (大音量)": MotorDspProfile("强力共振 (大音量)", hpf_hz=320.0, vocal_boost_db=8.5, pre_emph_max_db=10.0, drc_drive=4.0),
    "轻柔自然 (低失真)": MotorDspProfile("轻柔自然 (低失真)", hpf_hz=200.0, vocal_boost_db=3.0, pre_emph_max_db=5.0, drc_drive=1.6),
}


def _resample_linear(x: np.ndarray, src_rate: int, dst_rate: int) -> np.ndarray:
    if src_rate == dst_rate or x.size == 0:
        return x.astype(np.float32, copy=False)
    n_out = max(1, int(round(x.shape[0] * (dst_rate / float(src_rate)))))
    t_out = np.linspace(0.0, x.shape[0] - 1, n_out, dtype=np.float64)
    idx0 = np.floor(t_out).astype(np.int64)
    idx1 = np.minimum(idx0 + 1, x.shape[0] - 1)
    frac = (t_out - idx0).astype(np.float32)
    return ((1.0 - frac) * x[idx0] + frac * x[idx1]).astype(np.float32)


def _condition_channel(
    sig: np.ndarray,
    src_rate: int,
    dst_rate: int,
    rs_ohm: float,
    ls_h: float,
    profile: MotorDspProfile,
) -> np.ndarray:
    """Apply zero-phase FFT acoustic EQ + RL pre-emphasis + resample + smooth DRC."""
    x = np.asarray(sig, dtype=np.float32)
    if x.size < 32:
        return np.zeros(1, dtype=np.float32)

    # Remove DC offset first
    x = x - float(np.mean(x))

    # Frequency-domain conditioning (fast vectorized rfft even for 5-min songs)
    n = x.size
    spec = np.fft.rfft(x)
    freqs = np.fft.rfftfreq(n, d=1.0 / float(src_rate)).astype(np.float32)

    # 1. Smooth 4th-order-like High-Pass rolloff below hpf_hz (prevents rotor buzz/heat)
    f_hp = max(80.0, float(profile.hpf_hz))
    hp_gain = (freqs / f_hp) ** 2
    hp_gain = hp_gain / (1.0 + hp_gain)
    hp_gain[0] = 0.0

    # 2. Anti-aliasing Low-Pass at 0.45 * dst_rate
    f_lp = min(0.45 * float(dst_rate), 0.48 * float(src_rate))
    lp_ratio = (freqs / max(500.0, f_lp)) ** 4
    lp_gain = 1.0 / (1.0 + lp_ratio)

    # 3. Motor RL impedance pre-emphasis (compensate inductive rolloff, capped cleanly)
    rs = max(0.05, float(rs_ohm))
    ls = max(1e-6, float(ls_h))
    z_ratio = np.sqrt(rs * rs + (2.0 * np.pi * freqs * ls) ** 2) / rs
    z_ref = float(np.sqrt(rs * rs + (2.0 * np.pi * 1000.0 * ls) ** 2) / rs)
    max_lin = 10.0 ** (profile.pre_emph_max_db / 20.0)
    pre_emph = np.clip(z_ratio / max(1.0, z_ref * 0.65), 0.7, max_lin)

    # 4. Vocal presence bell centered around 1.8 kHz (800 Hz .. 3.5 kHz)
    vocal_lin = 10.0 ** (profile.vocal_boost_db / 20.0)
    bell = 1.0 + (vocal_lin - 1.0) * np.exp(-0.5 * ((np.log2(np.maximum(freqs, 20.0) / 1800.0)) / 0.85) ** 2)

    eq_curve = (hp_gain * lp_gain * pre_emph * bell).astype(np.float32)
    y = np.fft.irfft(spec * eq_curve, n=n).astype(np.float32)

    # Resample to MCU PCM rate
    y = _resample_linear(y, src_rate, dst_rate)

    # RMS normalization + smooth dynamic range compression (tanh soft-limiter)
    rms = float(np.sqrt(np.mean(y * y)) + 1e-7)
    if rms < 1e-5:
        return np.zeros_like(y)
    # Slow block-RMS AGC (200 ms blocks) so quiet verses stay audible
    blk = max(64, int(dst_rate * 0.20))
    n_blk = (y.size + blk - 1) // blk
    pad = n_blk * blk - y.size
    y_pad = np.pad(y, (0, pad)) if pad > 0 else y
    blk_rms = np.sqrt(np.mean(y_pad.reshape(n_blk, blk) ** 2, axis=1) + 1e-8)
    # Smooth gain envelope across blocks (clamped to avoid boosting pure silence noise floor)
    target_rms = 0.28
    noise_floor = rms * 0.12
    gains = np.where(blk_rms > noise_floor, np.clip(target_rms / blk_rms, 0.35, 3.2), 0.35)
    # 3-tap smoothing on block gains
    if gains.size >= 3:
        gains = np.convolve(np.pad(gains, (1, 1), mode="edge"), np.array([0.25, 0.5, 0.25]), mode="valid")
    env = np.interp(np.arange(y.size), np.arange(n_blk) * blk + blk * 0.5, gains).astype(np.float32)

    driven = y * env * float(profile.drc_drive)
    out = np.tanh(driven).astype(np.float32)
    peak = float(np.max(np.abs(out)))
    if peak > 0.01:
        out *= 0.94 / peak
    return out


def prepare_pcm_ulaw_stream(
    stereo_audio: np.ndarray,
    src_rate: int,
    dst_rate: int = 12000,
    stereo_out: bool = False,
    rs_m1: float = 7.8,
    ls_m1: float = 0.00425,
    rs_m2: float = 7.8,
    ls_m2: float = 0.00425,
    profile_name: str = "人声清晰 (推荐)",
) -> Tuple[bytes, np.ndarray, float]:
    """Condition stereo float32 audio and encode to u-law bytes ready for MCU streaming.

    Returns: (ulaw_bytes, preview_mono_float32, duration_s).
    If stereo_out=True, ulaw_bytes contains interleaved L,R u-law bytes (2 bytes per sample frame).
    """
    prof = DSP_PRESETS.get(profile_name, DSP_PRESETS["人声清晰 (推荐)"])
    arr = np.asarray(stereo_audio, dtype=np.float32)
    if arr.ndim == 1:
        left = arr
        right = arr
    else:
        left = arr[:, 0]
        right = arr[:, 1] if arr.shape[1] > 1 else arr[:, 0]

    if stereo_out:
        l_proc = _condition_channel(left, src_rate, dst_rate, rs_m1, ls_m1, prof)
        r_proc = _condition_channel(right, src_rate, dst_rate, rs_m2, ls_m2, prof)
        n = min(l_proc.size, r_proc.size)
        l_proc = l_proc[:n]
        r_proc = r_proc[:n]
        interleaved = np.empty(n * 2, dtype=np.float32)
        interleaved[0::2] = l_proc
        interleaved[1::2] = r_proc
        ulaw = encode_ulaw(interleaved)
        preview = 0.5 * (l_proc + r_proc)
        dur_s = n / float(dst_rate)
        return ulaw, preview, dur_s

    mono = 0.5 * (left + right)
    m_proc = _condition_channel(mono, src_rate, dst_rate, rs_m1, ls_m1, prof)
    ulaw = encode_ulaw(m_proc)
    dur_s = m_proc.size / float(dst_rate)
    return ulaw, m_proc, dur_s


def extract_melody_from_audio(
    stereo_audio: np.ndarray,
    src_rate: int,
    title: str = "MP3 旋律提取",
) -> ParsedScore:
    """Extract dominant vocal/melody pitch contour from MP3/WAV into a ParsedScore.

    Uses Harmonic Product Spectrum (HPS, 4 harmonics) over 25 ms hops in the 140..1800 Hz
    melody band + median de-glitching so motors play a crisp chiptune cover of any song.
    """
    arr = np.asarray(stereo_audio, dtype=np.float32)
    mono = arr if arr.ndim == 1 else np.mean(arr, axis=1)
    # Downsample to 8 kHz for fast, clean pitch tracking
    fs = 8000
    y = _resample_linear(mono - float(np.mean(mono)), src_rate, fs)
    if y.size < 1024:
        return ParsedScore(title=title, source_kind="MELODY_EXTRACT", duration_s=0.0)

    win_n = 1024
    hop_n = 200  # 25 ms per frame
    n_frames = max(0, (y.size - win_n) // hop_n)
    if n_frames == 0:
        return ParsedScore(title=title, source_kind="MELODY_EXTRACT", duration_s=y.size / float(fs))

    window = np.hanning(win_n).astype(np.float32)
    freqs = np.fft.rfftfreq(win_n, d=1.0 / fs)
    lo_bin = int(np.searchsorted(freqs, 140.0))
    hi_bin = int(np.searchsorted(freqs, 1600.0))

    raw_pitches = np.zeros(n_frames, dtype=np.int32)
    raw_energy = np.zeros(n_frames, dtype=np.float32)

    for i in range(n_frames):
        seg = y[i * hop_n : i * hop_n + win_n] * window
        rms = float(np.sqrt(np.mean(seg * seg)))
        raw_energy[i] = rms
        if rms < 0.008:
            continue
        mag = np.abs(np.fft.rfft(seg))
        band_mag = mag[lo_bin:hi_bin]
        if band_mag.size < 4:
            continue
        band_max = float(np.max(band_mag))
        if band_max <= 1e-6:
            continue
        # Harmonic Sum Spectrum (works cleanly on both rich vocals and pure/flute tones)
        hss = np.zeros(hi_bin - lo_bin, dtype=np.float32)
        for idx_rel, k in enumerate(range(lo_bin, hi_bin)):
            m1 = float(mag[k])
            if m1 < 0.22 * band_max:
                continue  # Gate out phantom sub-harmonics with weak fundamental
            s = m1
            if 2 * k < mag.size:
                s += 0.50 * float(mag[2 * k])
            if 3 * k < mag.size:
                s += 0.30 * float(mag[3 * k])
            if 4 * k < mag.size:
                s += 0.20 * float(mag[4 * k])
            hss[idx_rel] = s
        pk_rel = int(np.argmax(hss))
        if hss[pk_rel] <= 0.0:
            continue
        pk = lo_bin + pk_rel
        raw_pitches[i] = max(40, min(96, hz_to_midi_note(float(freqs[pk]))))

    # Adaptive energy gate (15% of track peak RMS, never drops steady signals)
    e_thresh = max(0.01, float(np.max(raw_energy)) * 0.15)
    raw_pitches[raw_energy < e_thresh] = 0

    # 3-frame median filter to remove single-frame octave glitches
    smooth = raw_pitches.copy()
    for i in range(1, n_frames - 1):
        tri = sorted((int(raw_pitches[i - 1]), int(raw_pitches[i]), int(raw_pitches[i + 1])))
        smooth[i] = tri[1]

    # Merge contiguous identical pitches into MidiNote events (>= 60 ms)
    hop_s = hop_n / float(fs)
    notes: List[MidiNote] = []
    cur_p = 0
    cur_st = 0
    e_max = max(1e-5, float(np.max(raw_energy)))
    for i in range(n_frames):
        p = int(smooth[i])
        if p != cur_p:
            if cur_p > 0 and (i - cur_st) >= 3:
                vel = min(1.0, max(0.35, float(np.mean(raw_energy[cur_st:i])) / e_max * 1.6))
                notes.append(MidiNote(cur_st * hop_s, i * hop_s, cur_p, vel, track_idx=0, channel=0))
            cur_p = p
            cur_st = i
    if cur_p > 0 and (n_frames - cur_st) >= 3:
        vel = min(1.0, max(0.35, float(np.mean(raw_energy[cur_st:n_frames])) / e_max * 1.6))
        notes.append(MidiNote(cur_st * hop_s, n_frames * hop_s, cur_p, vel, track_idx=0, channel=0))

    dur_s = y.size / float(fs)
    pitches = [n.pitch for n in notes] or [60]
    trk = MidiTrackInfo(
        index=0,
        name=f"{title} [主旋律提取]",
        note_count=len(notes),
        min_pitch=min(pitches),
        max_pitch=max(pitches),
        avg_pitch=sum(pitches) / len(pitches),
        is_percussion=False,
        route_m1=True,
        route_m2=True,
    )
    return ParsedScore(title=title, source_kind="MELODY_EXTRACT", duration_s=dur_s, tracks=[trk], notes=notes)
