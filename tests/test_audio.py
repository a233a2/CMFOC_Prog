"""Offline unit tests for CMFOC Motor Audio: binary protocol, u-law, MIDI/RTTTL, DSP & GUI."""

from __future__ import annotations

import os
import struct
import sys
import tempfile
import unittest
import wave
from pathlib import Path

import numpy as np

HOST_DIR = Path(__file__).resolve().parents[1] / "host"
if str(HOST_DIR) not in sys.path:
    sys.path.insert(0, str(HOST_DIR))

from cmfoc_studio.audio.audio_decoder import decode_wav_sync
from cmfoc_studio.audio.audio_dsp import (
    extract_melody_from_audio,
    prepare_pcm_ulaw_stream,
)
from cmfoc_studio.audio.midi_parser import (
    get_builtin_scores,
    midi_note_to_hz,
    parse_midi_bytes,
    parse_rtttl_text,
)
from cmfoc_studio.audio.ulaw import decode_ulaw, encode_ulaw
from cmfoc_studio.protocol.constants import (
    AUDIO_STAT_STRUCT,
    PROTO_VER_BYTE,
    STATE_NAMES,
    SYNC_0,
    SYNC_1,
    TYPE_AUDIO_PCM,
    TYPE_AUDIO_STAT,
    TYPE_AUDIO_SYNTH,
    crc16_ccitt,
    pack_audio_pcm_frame,
    pack_audio_synth_frame,
    pack_bin_frame,
)
from cmfoc_studio.protocol.uart_link import HybridParser


def _build_synthetic_midi_format1() -> bytes:
    """Build a valid 2-track Format-1 MIDI with 120 BPM tempo + C5/E5 melody & C4 bass."""
    # Header: MThd, len=6, format=1, ntrks=2, division=480
    hdr = b"MThd" + struct.pack(">IHHH", 6, 1, 2, 480)

    # Track 1: Tempo 120 BPM (500000 us/q), name "Lead", C5(72) + E5(76)
    t1_body = bytearray()
    t1_body += b"\x00\xFF\x03\x04Lead"
    t1_body += b"\x00\xFF\x51\x03\x07\xA1\x20"  # 500000 us
    t1_body += b"\x00\x90\x48\x64"              # Note On C5 vel=100 @ tick 0
    t1_body += b"\x83\x60\x80\x48\x00"          # delta 480 -> Note Off C5
    t1_body += b"\x00\x90\x4C\x70"              # Note On E5 vel=112 @ tick 480
    t1_body += b"\x83\x60\x80\x4C\x00"          # delta 480 -> Note Off E5
    t1_body += b"\x00\xFF\x2F\x00"              # End of track
    trk1 = b"MTrk" + struct.pack(">I", len(t1_body)) + bytes(t1_body)

    # Track 2: name "Bass", C4(60) whole note (960 ticks)
    t2_body = bytearray()
    t2_body += b"\x00\xFF\x03\x04Bass"
    t2_body += b"\x00\x91\x3C\x5A"              # Note On C4 vel=90 @ tick 0
    t2_body += b"\x87\x40\x81\x3C\x00"          # delta 960 -> Note Off C4
    t2_body += b"\x00\xFF\x2F\x00"
    trk2 = b"MTrk" + struct.pack(">I", len(t2_body)) + bytes(t2_body)
    return hdr + trk1 + trk2


class TestMotorAudio(unittest.TestCase):
    def test_audio_state_and_binary_frames(self) -> None:
        self.assertEqual(STATE_NAMES[11], "AUDIO")

        # Verify TYPE_AUDIO_PCM frame layout & CRC
        pcm_frame = pack_audio_pcm_frame(axis_mask=3, stereo=True, seq=0x1234, ulaw_bytes=bytes([0xFF, 0x7F, 0x80, 0x00]))
        self.assertEqual(pcm_frame[0], SYNC_0)
        self.assertEqual(pcm_frame[1], SYNC_1)
        self.assertEqual(pcm_frame[2], PROTO_VER_BYTE)
        self.assertEqual(pcm_frame[3], TYPE_AUDIO_PCM)
        self.assertEqual(pcm_frame[4], 8)
        rx_crc = pcm_frame[-2] | (pcm_frame[-1] << 8)
        self.assertEqual(rx_crc, crc16_ccitt(pcm_frame[2:-2]))

        # Verify TYPE_AUDIO_SYNTH frame layout
        syn_frame = pack_audio_synth_frame(axis_mask=1, voices=[(440.0, 0.85, 1), (880.0, 0.50, 0)])
        self.assertEqual(syn_frame[3], TYPE_AUDIO_SYNTH)
        self.assertEqual(syn_frame[4], 4 + 2 * 6)
        self.assertEqual(syn_frame[-2] | (syn_frame[-1] << 8), crc16_ccitt(syn_frame[2:-2]))

    def test_hybrid_parser_decodes_audio_stat(self) -> None:
        parser = HybridParser()
        payload = AUDIO_STAT_STRUCT.pack(
            12345,
            2, 54, 0, 0x13, 0, 285,
            1, 0, 3, 0x01, 0, 210,
        )
        frame = pack_bin_frame(TYPE_AUDIO_STAT, payload)
        stream = b"OK AUDIO START mask=3\r\n" + frame + b"EVENT AUDIO_DONE M1\r\n"
        lines, telem = parser.feed(stream, 9.5)
        stats = parser.pop_audio_stats()
        self.assertEqual(parser.crc_errors, 0)
        self.assertEqual(lines, ["OK AUDIO START mask=3", "EVENT AUDIO_DONE M1"])
        self.assertEqual(len(telem), 0)
        self.assertEqual(len(stats), 1)
        st = stats[0]
        self.assertEqual(st.uptime_ms, 12345)
        self.assertEqual(st.axes[0].fill_pct, 54)
        self.assertTrue(st.axes[0].active)
        self.assertTrue(st.axes[0].prebuf_ready)
        self.assertTrue(st.axes[0].q_loud)
        self.assertFalse(st.axes[1].q_loud)
        self.assertEqual(st.axes[0].peak_ma, 285)
        self.assertEqual(st.axes[1].voices, 3)

    def test_ulaw_codec_roundtrip_snr(self) -> None:
        t = np.linspace(0.0, 0.1, 1200, dtype=np.float32)
        sig = (0.75 * np.sin(2.0 * np.pi * 660.0 * t) + 0.15 * np.sin(2.0 * np.pi * 1500.0 * t)).astype(np.float32)
        enc = encode_ulaw(sig)
        self.assertEqual(len(enc), sig.size)
        dec = decode_ulaw(enc)
        err_rms = float(np.sqrt(np.mean((sig - dec) ** 2)))
        sig_rms = float(np.sqrt(np.mean(sig ** 2)))
        snr_db = 20.0 * np.log10(sig_rms / max(err_rms, 1e-9))
        self.assertGreater(snr_db, 32.0)

    def test_midi_rtttl_and_builtin_scores(self) -> None:
        raw_mid = _build_synthetic_midi_format1()
        score = parse_midi_bytes(raw_mid, title="SyntheticDuet")
        self.assertEqual(len(score.tracks), 2)
        self.assertEqual(score.tracks[0].name, "Lead")
        self.assertEqual(score.tracks[1].name, "Bass")
        self.assertTrue(score.tracks[0].route_m1)
        self.assertTrue(score.tracks[1].route_m2)
        self.assertEqual(len(score.notes), 3)
        self.assertAlmostEqual(score.duration_s, 1.0, places=2)
        self.assertAlmostEqual(midi_note_to_hz(69), 440.0, places=3)

        rtttl = parse_rtttl_text("Scale:d=4,o=5,b=120:c,d,e,f,g,a,b,2c6")
        self.assertEqual(rtttl.title, "Scale")
        self.assertEqual(len(rtttl.notes), 8)

        builtins = get_builtin_scores()
        self.assertGreaterEqual(len(builtins), 4)
        for sc in builtins.values():
            self.assertGreater(len(sc.notes), 10)
            self.assertEqual(len(sc.tracks), 2)

    def test_dsp_conditioning_and_melody_extraction(self) -> None:
        fs = 24000
        t = np.arange(fs * 2, dtype=np.float32) / float(fs)
        # First second: A4 (440 Hz) + strong 50 Hz sub-bass hum; second second: A5 (880 Hz)
        sig = np.zeros_like(t)
        sig[:fs] = 0.5 * np.sin(2.0 * np.pi * 440.0 * t[:fs]) + 0.6 * np.sin(2.0 * np.pi * 50.0 * t[:fs])
        sig[fs:] = 0.5 * np.sin(2.0 * np.pi * 880.0 * t[fs:])
        stereo = np.column_stack([sig, sig])

        # Verify mono & stereo PCM stream preparation
        ulaw_m, prev_m, dur_m = prepare_pcm_ulaw_stream(stereo, fs, dst_rate=12000, stereo_out=False)
        self.assertAlmostEqual(dur_m, 2.0, delta=0.05)
        self.assertEqual(len(ulaw_m), prev_m.size)
        # Ensure 50 Hz sub-bass was heavily attenuated by HPF
        spec = np.abs(np.fft.rfft(prev_m[:12000]))
        freqs = np.fft.rfftfreq(12000, d=1.0 / 12000.0)
        e_50 = float(spec[np.argmin(np.abs(freqs - 50.0))])
        e_440 = float(spec[np.argmin(np.abs(freqs - 440.0))])
        self.assertLess(e_50, e_440 * 0.15)

        ulaw_s, _prev_s, dur_s = prepare_pcm_ulaw_stream(stereo, fs, dst_rate=12000, stereo_out=True)
        self.assertAlmostEqual(dur_s, 2.0, delta=0.05)
        self.assertEqual(len(ulaw_s), len(ulaw_m) * 2)

        # Verify WAV sync decode roundtrip
        with tempfile.TemporaryDirectory() as td:
            wav_p = Path(td) / "tone.wav"
            with wave.open(str(wav_p), "wb") as wf:
                wf.setnchannels(1)
                wf.setsampwidth(2)
                wf.setframerate(fs)
                pcm16 = np.clip(sig * 32000.0, -32767, 32767).astype(np.int16)
                wf.writeframes(pcm16.tobytes())
            dec_st, dec_fs = decode_wav_sync(wav_p)
            self.assertEqual(dec_fs, fs)
            self.assertEqual(dec_st.shape[1], 2)

        # Verify HPS melody extraction recovers A4 (69) and A5 (81)
        mel = extract_melody_from_audio(stereo, fs, title="ToneTest")
        pitches = {n.pitch for n in mel.notes}
        self.assertIn(69, pitches)
        self.assertIn(81, pitches)

    def test_headless_studio_audio_tab_smoke(self) -> None:
        os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
        from PySide6.QtWidgets import QApplication
        from cmfoc_studio.ui.main_window import MainWindow

        app = QApplication.instance() or QApplication([])
        win = MainWindow(auto_check_updates=False)
        try:
            self.assertTrue(hasattr(win, "tab_audio"))
            tab = win.tab_audio
            self.assertIsNotNone(tab._cur_score)
            self.assertGreater(tab._tbl_tracks.rowCount(), 0)

            # Simulate PARAMS and PWMCFG replies
            tab.handle_ascii_line("PARAMS M1 rs=0.150 ls_mh=0.020")
            tab.handle_ascii_line("PWMCFG pwm_hz=25000 act_hz=25000")
            self.assertAlmostEqual(tab._motor_rs[0], 0.150, places=3)
            self.assertEqual(tab._pwm_hz, 25000)

            # Verify default Q-loud drive mode and switching to D-quiet
            self.assertEqual(tab._drive_token(), "Q")
            tab._cmb_drive.setCurrentIndex(1)
            self.assertEqual(tab._drive_token(), "D")
            tab._cmb_drive.setCurrentIndex(0)

            # Simulate MCU AUDIO_STAT binary frame
            from cmfoc_studio.protocol.constants import AudioAxisStat, AudioStatusFrame
            st = AudioStatusFrame(
                host_time=1.0,
                uptime_ms=500,
                axes=(AudioAxisStat(2, 60, 0, 0x13, 0, 240), AudioAxisStat(2, 58, 0, 0x13, 0, 220)),
            )
            tab.on_audio_stat(st)
            self.assertEqual(tab._bar_buf1.value(), 60)
            self.assertEqual(tab._bar_buf2.value(), 58)
            app.processEvents()
        finally:
            win.close()


if __name__ == "__main__":
    unittest.main()
