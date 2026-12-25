"""Pure-Python Standard MIDI (SMF 0/1) & RTTTL/Ringtone parser + built-in dual-motor songs.

Zero external dependencies. Produces time-aligned MidiNote events with accurate tempo maps
and automatic M1 (melody) / M2 (harmony/bass) track routing for dual-axis CMFOC motors.
"""

from __future__ import annotations

import math
import re
import struct
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Optional, Tuple


def midi_note_to_hz(note: int, transpose: int = 0) -> float:
    """Convert MIDI note number (69 = A4 = 440 Hz) to frequency [Hz]."""
    n = max(21, min(115, int(note) + int(transpose)))
    return 440.0 * (2.0 ** ((n - 69) / 12.0))


def hz_to_midi_note(hz: float) -> int:
    if hz <= 20.0:
        return 0
    return int(round(69.0 + 12.0 * math.log2(hz / 440.0)))


_NOTE_NAMES = ("C", "C#", "D", "D#", "E", "F", "F#", "G", "G#", "A", "A#", "B")


def midi_note_name(note: int) -> str:
    n = max(0, min(127, int(note)))
    return f"{_NOTE_NAMES[n % 12]}{(n // 12) - 1}"


@dataclass(slots=True)
class MidiNote:
    start_s: float
    end_s: float
    pitch: int          # MIDI note number 0..127 (60 = C4)
    velocity: float     # 0.0..1.0
    track_idx: int = 0
    channel: int = 0


@dataclass
class MidiTrackInfo:
    index: int
    name: str
    note_count: int
    min_pitch: int
    max_pitch: int
    avg_pitch: float
    is_percussion: bool
    route_m1: bool = False
    route_m2: bool = False


@dataclass
class ParsedScore:
    title: str
    source_kind: str        # "MIDI", "RTTTL", "BUILTIN", "MELODY_EXTRACT"
    duration_s: float
    tracks: List[MidiTrackInfo] = field(default_factory=list)
    notes: List[MidiNote] = field(default_factory=list)


def _read_vlq(data: bytes, pos: int) -> Tuple[int, int]:
    val = 0
    for _ in range(4):
        if pos >= len(data):
            break
        b = data[pos]
        pos += 1
        val = (val << 7) | (b & 0x7F)
        if not (b & 0x80):
            break
    return val, pos


def _auto_assign_tracks(tracks: List[MidiTrackInfo]) -> None:
    """Heuristically route melodic tracks to M1 (lead) and M2 (accompaniment/bass)."""
    melodic = [t for t in tracks if not t.is_percussion and t.note_count > 0]
    if not melodic:
        return
    if len(melodic) == 1:
        melodic[0].route_m1 = True
        melodic[0].route_m2 = True
        return
    # Score lead likelihood: higher average pitch + good note density
    by_lead = sorted(melodic, key=lambda t: (t.avg_pitch + min(t.note_count, 400) * 0.04), reverse=True)
    lead = by_lead[0]
    lead.route_m1 = True
    # Pick best distinct accompaniment track (prefer second highest note count / lower register)
    others = [t for t in melodic if t.index != lead.index]
    others.sort(key=lambda t: t.note_count, reverse=True)
    others[0].route_m2 = True


def parse_midi_bytes(data: bytes, title: str = "MIDI") -> ParsedScore:
    """Parse Standard MIDI File (Format 0 or 1) raw bytes into a ParsedScore."""
    if len(data) < 14 or data[:4] != b"MThd":
        raise ValueError("不是有效的标准 MIDI 文件（缺少 MThd 文件头）")

    hdr_len = struct.unpack(">I", data[4:8])[0]
    _fmt, n_tracks, division = struct.unpack(">HHH", data[8:14])
    if division & 0x8000:
        # SMPTE timecode division fallback
        fps = -((division >> 8) - 256)
        ticks_per_sec = max(1.0, float(fps * (division & 0xFF)))
        ppqn = 480
        is_smpte = True
    else:
        ppqn = max(1, division)
        ticks_per_sec = 0.0
        is_smpte = False

    pos = 8 + hdr_len
    tempo_events: List[Tuple[int, int]] = [(0, 500000)]  # (tick, us_per_quarter = 120 BPM)
    raw_tracks: List[Tuple[int, str, List[Tuple[int, int, int, float, int]]]] = []
    # Each raw note: (start_tick, end_tick, pitch, velocity_01, channel)

    for trk_idx in range(n_tracks):
        if pos + 8 > len(data):
            break
        chunk_id = data[pos : pos + 4]
        chunk_len = struct.unpack(">I", data[pos + 4 : pos + 8])[0]
        pos += 8
        chunk_end = min(len(data), pos + chunk_len)
        if chunk_id != b"MTrk":
            pos = chunk_end
            continue

        cur = pos
        tick = 0
        running_status = 0
        trk_name = f"Track {trk_idx + 1}"
        active_notes: Dict[Tuple[int, int], List[Tuple[int, float]]] = {}
        trk_notes: List[Tuple[int, int, int, float, int]] = []

        while cur < chunk_end:
            delta, cur = _read_vlq(data, cur)
            tick += delta
            if cur >= chunk_end:
                break
            status = data[cur]
            if status < 0x80:
                status = running_status
            else:
                cur += 1
                if status < 0xF0:
                    running_status = status

            if status == 0xFF:
                if cur >= chunk_end:
                    break
                meta_type = data[cur]
                cur += 1
                mlen, cur = _read_vlq(data, cur)
                mdata = data[cur : min(chunk_end, cur + mlen)]
                cur += mlen
                if meta_type == 0x51 and len(mdata) == 3:
                    us_per_q = (mdata[0] << 16) | (mdata[1] << 8) | mdata[2]
                    if us_per_q > 0:
                        tempo_events.append((tick, us_per_q))
                elif meta_type == 0x03 and mdata:
                    decoded = mdata.decode("utf-8", errors="ignore").strip()
                    if decoded:
                        trk_name = decoded[:40]
                elif meta_type == 0x2F:
                    break
            elif status in (0xF0, 0xF7):
                slen, cur = _read_vlq(data, cur)
                cur += slen
            else:
                kind = status & 0xF0
                ch = status & 0x0F
                if kind in (0xC0, 0xD0):
                    cur += 1
                elif kind in (0x80, 0x90, 0xA0, 0xB0, 0xE0):
                    if cur + 2 > chunk_end:
                        break
                    d1 = data[cur]
                    d2 = data[cur + 1]
                    cur += 2
                    if kind == 0x90 and d2 > 0:
                        key = (ch, d1)
                        active_notes.setdefault(key, []).append((tick, max(0.15, d2 / 127.0)))
                    elif kind == 0x80 or (kind == 0x90 and d2 == 0):
                        key = (ch, d1)
                        stack = active_notes.get(key)
                        if stack:
                            st_tick, vel = stack.pop(0)
                            if tick > st_tick:
                                trk_notes.append((st_tick, tick, d1, vel, ch))
                else:
                    break

        # Close any dangling notes at track end
        for (ch, pitch), stack in active_notes.items():
            for st_tick, vel in stack:
                end_tick = max(tick, st_tick + ppqn // 4)
                trk_notes.append((st_tick, end_tick, pitch, vel, ch))

        if trk_notes:
            raw_tracks.append((trk_idx, trk_name, trk_notes))
        pos = chunk_end

    # Build monotonic tempo map: [(tick, time_s, us_per_q), ...]
    tempo_events.sort(key=lambda x: x[0])
    merged_tempo: List[Tuple[int, int]] = []
    for t_tick, us_q in tempo_events:
        if merged_tempo and merged_tempo[-1][0] == t_tick:
            merged_tempo[-1] = (t_tick, us_q)
        else:
            merged_tempo.append((t_tick, us_q))

    tempo_segments: List[Tuple[int, float, float]] = []
    acc_s = 0.0
    prev_tick = 0
    prev_us = merged_tempo[0][1]
    for t_tick, us_q in merged_tempo:
        if not is_smpte:
            acc_s += ((t_tick - prev_tick) / ppqn) * (prev_us * 1e-6)
        else:
            acc_s = t_tick / ticks_per_sec
        tempo_segments.append((t_tick, acc_s, us_q * 1e-6 / ppqn))
        prev_tick = t_tick
        prev_us = us_q

    def tick_to_sec(tk: int) -> float:
        if is_smpte:
            return tk / ticks_per_sec
        lo, hi = 0, len(tempo_segments) - 1
        while lo < hi:
            mid = (lo + hi + 1) // 2
            if tempo_segments[mid][0] <= tk:
                lo = mid
            else:
                hi = mid - 1
        seg_tk, seg_s, s_per_tick = tempo_segments[lo]
        return seg_s + (tk - seg_tk) * s_per_tick

    all_notes: List[MidiNote] = []
    track_infos: List[MidiTrackInfo] = []
    max_end = 0.0

    for out_idx, (_orig_idx, name, trk_notes) in enumerate(raw_tracks):
        pitches: List[int] = []
        perc_cnt = 0
        for st_tk, en_tk, pitch, vel, ch in trk_notes:
            st_s = tick_to_sec(st_tk)
            en_s = max(st_s + 0.025, tick_to_sec(en_tk))
            if en_s > max_end:
                max_end = en_s
            pitches.append(pitch)
            if ch == 9:
                perc_cnt += 1
            all_notes.append(
                MidiNote(
                    start_s=st_s,
                    end_s=en_s,
                    pitch=pitch,
                    velocity=vel,
                    track_idx=out_idx,
                    channel=ch,
                )
            )
        is_perc = perc_cnt > (len(trk_notes) // 2)
        track_infos.append(
            MidiTrackInfo(
                index=out_idx,
                name=name + (" [打击乐]" if is_perc else ""),
                note_count=len(trk_notes),
                min_pitch=min(pitches),
                max_pitch=max(pitches),
                avg_pitch=sum(pitches) / len(pitches),
                is_percussion=is_perc,
            )
        )

    all_notes.sort(key=lambda n: (n.start_s, n.track_idx, -n.pitch))
    _auto_assign_tracks(track_infos)
    return ParsedScore(
        title=title,
        source_kind="MIDI",
        duration_s=max_end,
        tracks=track_infos,
        notes=all_notes,
    )


def parse_midi_file(path: str | Path) -> ParsedScore:
    p = Path(path)
    return parse_midi_bytes(p.read_bytes(), title=p.stem)


_RTTTL_PITCH_MAP = {
    "c": 0, "c#": 1, "d": 2, "d#": 3, "e": 4, "f": 5,
    "f#": 6, "g": 7, "g#": 8, "a": 9, "a#": 10, "b": 11,
}


def parse_rtttl_text(text: str, fallback_title: str = "RTTTL") -> ParsedScore:
    """Parse Nokia RTTTL ringtone string (Name:d=4,o=5,b=120:4c,4d,4e...)."""
    parts = text.strip().split(":")
    if len(parts) < 3:
        raise ValueError("RTTTL 格式无效（应为 名称:d=4,o=5,b=120:音符序列）")
    title = parts[0].strip() or fallback_title
    defaults = parts[1].lower()
    body = ":".join(parts[2:]).lower()

    def_dur = 4
    def_oct = 5
    bpm = 120
    for kv in defaults.split(","):
        kv = kv.strip()
        if kv.startswith("d="):
            def_dur = max(1, int(kv[2:]))
        elif kv.startswith("o="):
            def_oct = max(3, min(7, int(kv[2:])))
        elif kv.startswith("b="):
            bpm = max(30, min(320, int(kv[2:])))

    whole_s = 240.0 / float(bpm)
    notes: List[MidiNote] = []
    t = 0.0
    token_re = re.compile(r"^(\d+)?([a-gp]#?)(\.?)(\d)?(\.?)$")
    for raw_tok in body.split(","):
        tok = raw_tok.strip()
        if not tok:
            continue
        m = token_re.match(tok)
        if not m:
            continue
        dur_v = int(m.group(1)) if m.group(1) else def_dur
        note_s = m.group(2)
        dot = bool(m.group(3) or m.group(5))
        oct_v = int(m.group(4)) if m.group(4) else def_oct
        dur_s = whole_s / max(1, dur_v)
        if dot:
            dur_s *= 1.5
        if note_s != "p" and note_s in _RTTTL_PITCH_MAP:
            midi_p = (oct_v + 1) * 12 + _RTTTL_PITCH_MAP[note_s]
            notes.append(MidiNote(t, t + dur_s * 0.90, midi_p, 0.85, track_idx=0, channel=0))
        t += dur_s

    if not notes:
        raise ValueError("RTTTL 文件中未解析到有效音符")
    pitches = [n.pitch for n in notes]
    trk = MidiTrackInfo(
        index=0,
        name=title,
        note_count=len(notes),
        min_pitch=min(pitches),
        max_pitch=max(pitches),
        avg_pitch=sum(pitches) / len(pitches),
        is_percussion=False,
        route_m1=True,
        route_m2=True,
    )
    return ParsedScore(title=title, source_kind="RTTTL", duration_s=t, tracks=[trk], notes=notes)


def _seq_to_notes(
    seq: List[Tuple[int, float]],
    bpm: float,
    track_idx: int,
    vel: float = 0.85,
    gate: float = 0.88,
) -> Tuple[List[MidiNote], float]:
    """Convert [(midi_pitch_or_0_rest, beats), ...] to MidiNote list."""
    beat_s = 60.0 / bpm
    t = 0.0
    out: List[MidiNote] = []
    for pitch, beats in seq:
        dur = beats * beat_s
        if pitch > 0:
            out.append(MidiNote(t, t + dur * gate, pitch, vel, track_idx=track_idx, channel=track_idx))
        t += dur
    return out, t


def _build_duet_score(
    title: str,
    bpm: float,
    m1_seq: List[Tuple[int, float]],
    m2_seq: List[Tuple[int, float]],
) -> ParsedScore:
    n1, d1 = _seq_to_notes(m1_seq, bpm, track_idx=0, vel=0.90)
    n2, d2 = _seq_to_notes(m2_seq, bpm, track_idx=1, vel=0.72)
    notes = sorted(n1 + n2, key=lambda n: (n.start_s, n.track_idx))
    p1 = [n.pitch for n in n1] or [60]
    p2 = [n.pitch for n in n2] or [48]
    tracks = [
        MidiTrackInfo(0, "主旋律 (M1)", len(n1), min(p1), max(p1), sum(p1) / len(p1), False, True, False),
        MidiTrackInfo(1, "和声伴奏 (M2)", len(n2), min(p2), max(p2), sum(p2) / len(p2), False, False, True),
    ]
    return ParsedScore(title=title, source_kind="BUILTIN", duration_s=max(d1, d2), tracks=tracks, notes=notes)


def get_builtin_scores() -> Dict[str, ParsedScore]:
    """Return built-in dual-motor stereo demo songs (ready to play without uploading files)."""
    # 1. Ode to Joy (Duet)
    ode_m1 = [
        (76, 1), (76, 1), (77, 1), (79, 1), (79, 1), (77, 1), (76, 1), (74, 1),
        (72, 1), (72, 1), (74, 1), (76, 1), (76, 1.5), (74, 0.5), (74, 2),
        (76, 1), (76, 1), (77, 1), (79, 1), (79, 1), (77, 1), (76, 1), (74, 1),
        (72, 1), (72, 1), (74, 1), (76, 1), (74, 1.5), (72, 0.5), (72, 2),
    ]
    ode_m2 = [
        (60, 2), (67, 2), (65, 2), (64, 2),
        (60, 2), (62, 2), (67, 2), (67, 2),
        (60, 2), (67, 2), (65, 2), (64, 2),
        (60, 2), (67, 2), (60, 4),
    ]

    # 2. Super Mario Bros Main Theme Excerpt (Duet)
    mario_m1 = [
        (76, 0.5), (76, 0.5), (0, 0.5), (76, 0.5), (0, 0.5), (72, 0.5), (76, 1.0),
        (79, 1.0), (0, 1.0), (67, 1.0), (0, 1.0),
        (72, 1.0), (0, 0.5), (67, 0.5), (0, 1.0), (64, 1.0),
        (0, 0.5), (69, 0.5), (0, 0.5), (71, 0.5), (0, 0.5), (70, 0.5), (69, 1.0),
        (67, 0.67), (76, 0.67), (79, 0.66), (81, 1.0), (77, 0.5), (79, 0.5),
        (0, 0.5), (76, 0.5), (0, 0.5), (72, 0.5), (74, 0.5), (71, 1.0),
    ]
    mario_m2 = [
        (62, 0.5), (62, 0.5), (0, 0.5), (62, 0.5), (0, 0.5), (62, 0.5), (62, 1.0),
        (67, 1.0), (0, 1.0), (55, 1.0), (0, 1.0),
        (67, 1.0), (0, 0.5), (64, 0.5), (0, 1.0), (60, 1.0),
        (0, 0.5), (65, 0.5), (0, 0.5), (67, 0.5), (0, 0.5), (66, 0.5), (65, 1.0),
        (64, 0.67), (72, 0.67), (76, 0.66), (77, 1.0), (74, 0.5), (76, 0.5),
        (0, 0.5), (72, 0.5), (0, 0.5), (69, 0.5), (71, 0.5), (67, 1.0),
    ]

    # 3. Canon in D Excerpt (Duet)
    canon_m1 = [
        (78, 2), (76, 2), (74, 2), (73, 2),
        (71, 2), (69, 2), (71, 2), (73, 2),
        (74, 1), (78, 1), (81, 1), (79, 1), (78, 1), (74, 1), (78, 1), (76, 1),
        (74, 1), (71, 1), (74, 1), (78, 1), (79, 1), (76, 1), (79, 1), (81, 1),
    ]
    canon_m2 = [
        (62, 2), (57, 2), (59, 2), (54, 2),
        (55, 2), (50, 2), (55, 2), (57, 2),
        (62, 2), (57, 2), (59, 2), (54, 2),
        (55, 2), (50, 2), (55, 2), (57, 2),
    ]

    # 4. Twinkle Twinkle Little Star (Duet)
    twinkle_m1 = [
        (72, 1), (72, 1), (79, 1), (79, 1), (81, 1), (81, 1), (79, 2),
        (77, 1), (77, 1), (76, 1), (76, 1), (74, 1), (74, 1), (72, 2),
    ]
    twinkle_m2 = [
        (60, 2), (64, 2), (65, 2), (64, 2),
        (62, 2), (60, 2), (67, 2), (60, 2),
    ]

    return {
        "欢乐颂 (双电机重奏)": _build_duet_score("欢乐颂 (双电机重奏)", 126.0, ode_m1, ode_m2),
        "超级马里奥主题 (双电机重奏)": _build_duet_score("超级马里奥主题 (双电机重奏)", 175.0, mario_m1, mario_m2),
        "卡农 D 大调片段 (双电机重奏)": _build_duet_score("卡农 D 大调片段 (双电机重奏)", 108.0, canon_m1, canon_m2),
        "小星星 (双电机重奏)": _build_duet_score("小星星 (双电机重奏)", 120.0, twinkle_m1, twinkle_m2),
    }
