"""Offline unit tests for CMFOC_Prog1.0 UART binary framing, CRC16, and CAN MIT codecs."""

from __future__ import annotations

import struct
import sys
import unittest
from pathlib import Path

HOST_DIR = Path(__file__).resolve().parents[1] / "host"
if str(HOST_DIR) not in sys.path:
    sys.path.insert(0, str(HOST_DIR))

from cmfoc_studio.protocol.can_link import (
    MIT_PRESETS,
    pack_can_target_cmd,
    pack_mit_cmd,
    unpack_mit_fb,
)
from cmfoc_studio.protocol.constants import (
    FAULT_NAMES,
    PROTO_VER_BYTE,
    SENSOR_NAMES,
    STATE_NAMES,
    SYNC_0,
    SYNC_1,
    TELEM_STRUCT,
    TYPE_TELEM_DUAL,
    analyze_step_response,
    crc16_ccitt,
    decode_motor_id_warnings,
    parse_board_identity,
    parse_hpmode_reply,
    parse_motor_id_event,
    unpack_telem_payload,
)
from cmfoc_studio.protocol.uart_link import HybridParser


def _make_bin_frame(seq: int, uptime_ms: int, vbus_mv: int, m1_rpm_c10: int, m2_rpm_c10: int) -> bytes:
    ax1 = (4, 0, 3, 0x07, 1024, 300, 10, 120, 125, 100, 850, 200, m1_rpm_c10, 600, 18000, 18000, 18, 500)
    ax2 = (4, 0, 4, 0x07, 2048, 250, -5, -80, -80, -50, -600, 150, m2_rpm_c10, -600, -18000, -18000, 19, -500)
    payload = TELEM_STRUCT.pack(seq, uptime_ms, vbus_mv, 235, 245, 0x0F, *ax1, *ax2)
    hdr = bytes([PROTO_VER_BYTE, TYPE_TELEM_DUAL, len(payload)])
    crc = crc16_ccitt(hdr + payload)
    return bytes([SYNC_0, SYNC_1]) + hdr + payload + struct.pack("<H", crc)


class TestProtocols(unittest.TestCase):
    def test_crc16_known_vector(self) -> None:
        # Standard CRC-16/CCITT-FALSE check value for "123456789" is 0x29B1
        self.assertEqual(crc16_ccitt(b"123456789"), 0x29B1)

    def test_hybrid_interleaved_ascii_and_binary(self) -> None:
        parser = HybridParser()
        f1 = _make_bin_frame(1, 1000, 24000, 600, -600)
        f2 = _make_bin_frame(2, 1005, 23950, 605, -595)
        stream = b"OK START mask=3\r\n" + f1[:37] + f1[37:] + b"EVENT CAL_DONE M1\r\n" + f2

        # Feed byte-by-byte in irregular chunks to verify boundary robustness
        all_lines, all_frames = [], []
        for i in range(0, len(stream), 13):
            lines, frames = parser.feed(stream[i : i + 13], 1.23)
            all_lines.extend(lines)
            all_frames.extend(frames)

        self.assertEqual(parser.crc_errors, 0)
        self.assertEqual(parser.seq_gaps, 0)
        self.assertEqual(all_lines, ["OK START mask=3", "EVENT CAL_DONE M1"])
        self.assertEqual(len(all_frames), 2)
        self.assertAlmostEqual(all_frames[0].vbus_v, 24.0, places=3)
        self.assertAlmostEqual(all_frames[0].axes[0].rpm, 60.0, places=1)
        self.assertAlmostEqual(all_frames[1].axes[1].rpm, -59.5, places=1)

    def test_binary_crc_corruption_rejected(self) -> None:
        parser = HybridParser()
        bad = bytearray(_make_bin_frame(10, 5000, 24000, 0, 0))
        bad[20] ^= 0xFF
        _lines, frames = parser.feed(bytes(bad), 0.0)
        self.assertEqual(len(frames), 0)
        self.assertEqual(parser.crc_errors, 1)

    def test_mit_pack_and_fb_unpack(self) -> None:
        r = MIT_PRESETS["2208"]
        cmd = pack_mit_cmd(r, 1.57, -2.5, 0.35, 0.008, 0.025)
        self.assertEqual(len(cmd), 8)
        # Synthesize feedback frame matching firmware packing
        fb_raw = bytes([0x01, 0x80, 0x00, 0x80, 0x08, 0x00, 25, (3 << 5) | (4 << 2) | 3])
        fb = unpack_mit_fb(r, fb_raw)
        self.assertIsNotNone(fb)
        assert fb is not None
        self.assertEqual(fb["motor_id"], 1)
        self.assertEqual(fb["fault"], 0)
        self.assertEqual(fb["t_mos_c"], 25)
        self.assertEqual(fb["mode"], 3)
        self.assertEqual(fb["state"], 4)

    def test_can_target_pack_layout(self) -> None:
        raw = pack_can_target_cmd(3, 120.5)
        self.assertEqual(len(raw), 8)
        self.assertEqual(raw[0], 0x03)
        self.assertEqual(raw[1], 3)
        self.assertAlmostEqual(struct.unpack("<f", raw[2:6])[0], 120.5, places=4)

    def test_step_response_bandwidth_analyzer(self) -> None:
        import math
        rate = 20000.0
        pre = 32
        n = 400
        bw_true = 250.0
        wc = 2.0 * math.pi * bw_true
        ref = [0.0 if i < pre else 0.25 for i in range(n)]
        meas = [
            0.0 if i < pre else 0.25 * (1.0 - math.exp(-wc * (i - pre) / rate))
            for i in range(n)
        ]
        m = analyze_step_response(ref, meas, rate, pre)
        # Theoretical 10-90% rise time of 1st-order system is ln(9)/wc = 2.1972/(2*pi*250) = 1.3988 ms -> 0.35/tr = 250.2 Hz
        self.assertAlmostEqual(m.tr_ms, 1.40, delta=0.06)
        self.assertAlmostEqual(m.bw_hz, 250.0, delta=12.0)
        self.assertLess(m.overshoot_pct, 0.5)
        self.assertAlmostEqual(m.ss_err, 0.0, delta=1e-3)

    def test_phase3_states_present(self) -> None:
        self.assertEqual(STATE_NAMES[6], "COG_CAL")
        self.assertEqual(STATE_NAMES[7], "FRIC_CAL")
        self.assertEqual(STATE_NAMES[8], "DT_CAL")
        self.assertEqual(STATE_NAMES[9], "STEP_CAP")

    def test_phase4_sensorless_and_fault_codes(self) -> None:
        self.assertEqual(FAULT_NAMES[12], "SMO_LOCK")
        self.assertEqual(SENSOR_NAMES[0], "AS5600")
        self.assertEqual(SENSOR_NAMES[1], "SPI")
        self.assertEqual(SENSOR_NAMES[2], "ABZ")
        self.assertEqual(SENSOR_NAMES[3], "SENSORLESS")

        # Verify mixed-mode sensor_type bitfield decoding (M1=AS5600, M2=SENSORLESS)
        ax1 = (4, 0, 3, 0x07 | (0 << 4), 1024, 300, 10, 120, 125, 100, 850, 200, 3000, 3000, 0, 0, 120, 0)
        ax2 = (4, 0, 3, 0x07 | (3 << 4), 0, 250, 0, 20, 20, 0, 1800, 300, -5000, -5000, 0, 0, 150, 0)
        payload = TELEM_STRUCT.pack(42, 9000, 23950, 235, 242, 0x0F, *ax1, *ax2)
        pkt = unpack_telem_payload(payload, 0.0)
        self.assertEqual(pkt.axes[0].sensor_type, 0)
        self.assertEqual(pkt.axes[1].sensor_type, 3)

    def test_mit_2208_low_kd_precision(self) -> None:
        r = MIT_PRESETS["2208"]
        cmd = pack_mit_cmd(r, 0.5, 0.0, 0.08, 0.0007, 0.0)
        kd_u = (cmd[5] << 4) | (cmd[6] >> 4)
        kd_back = kd_u * r.kd_max / 4095.0
        self.assertAlmostEqual(kd_back, 0.0007, delta=1e-5)

    def test_parse_board_identity(self) -> None:
        v30 = parse_board_identity(
            "VERSION release=CMFOC_Prog1.0 fw=1.0.0 proto=1.0 hw=CMFOC3.0 mcu=GD32F527RMT7 core_hz=120000000"
        )
        self.assertEqual(v30["hw"], "CMFOC3.0")
        self.assertEqual(v30["fw"], "1.0.0")
        self.assertEqual(v30["mcu"], "GD32F527RMT7")

        v31 = parse_board_identity(
            "BOARD release=CMFOC_Prog1.0 hw=CMFOC3.1 vbus=14.956V flt_ok=1 T1=26.2C T2=26.2C"
        )
        self.assertEqual(v31["hw"], "CMFOC3.1")

        pong = parse_board_identity("PONG CMFOC_Prog1.0 proto=1.0 hw=CMFOC3.1")
        self.assertEqual(pong["hw"], "CMFOC3.1")

        v31_200 = parse_board_identity(
            "VERSION release=CMFOC_Prog1.0 fw=1.0.0 proto=1.0 hw=CMFOC3.1 mcu=GD32F527RMT7 core_hz=200000000 pwm_hz=25000 dt_ns=400 baud=1500000 clk=HXTAL"
        )
        self.assertEqual(v31_200["hw"], "CMFOC3.1")
        self.assertEqual(v31_200["mcu"], "GD32F527RMT7")

        self.assertEqual(parse_board_identity("OK START mask=3"), {})

    def test_motor_id_event_parsing(self) -> None:
        self.assertEqual(STATE_NAMES[10], "MOTOR_ID")
        st = parse_motor_id_event("EVENT ID_STEP M2 step=2 name=LS rs=7.9950 ls_mh=0.0000 pp=4")
        self.assertEqual(st["kind"], "ID_STEP")
        self.assertEqual(st["axis"], "M2")
        self.assertEqual(st["step"], "2")
        self.assertAlmostEqual(float(st["rs"]), 7.995, places=3)

        dn = parse_motor_id_event(
            "EVENT ID_DONE M1 mode=FULL pp=7 pp_auto=0 pp_err=0.000 rs=0.0720 ls_mh=0.0480 "
            "flux_mwb=0.9400 dt_ns=245.0 kv=838.0 kt=9.87 dir=1 zero=0.0000 cal_err=0.00 "
            "rec_bw=200 rec_smo_g=2.8 rec_smo_i=0.55 rec_smo_rpm=1100 rec_smo_pll=32 qual=100 warn=0x00"
        )
        self.assertEqual(dn["kind"], "ID_DONE")
        self.assertEqual(dn["axis"], "M1")
        self.assertAlmostEqual(float(dn["rs"]), 0.072, places=3)
        self.assertAlmostEqual(float(dn["ls_mh"]), 0.048, places=3)
        self.assertEqual(decode_motor_id_warnings(0x00), [])
        self.assertEqual(len(decode_motor_id_warnings(0x05)), 2)

        fl = parse_motor_id_event("EVENT ID_FAIL M1 step=1 code=1 msg=OPEN_PHASE")
        self.assertEqual(fl["kind"], "ID_FAIL")
        self.assertEqual(fl["msg"], "OPEN_PHASE")
        self.assertEqual(parse_motor_id_event("OK START mask=1"), {})

    def test_v140_high_power_mode_protocol_and_power(self) -> None:
        self.assertEqual(FAULT_NAMES[13], "OVERPOWER")

        # Synthesize back-to-back dyno telemetry: M1 motoring (+100.8W), M2 regen (-42.0W), HP + derate flags
        ax1 = (4, 0, 3, 0x07 | (2 << 4), 1024, 780, 0, 6000, 6000, 0, 11200, 6200, 12000, 12000, 0, 0, 92, 0)
        ax2 = (4, 0, 2, 0x07 | (2 << 4), 2048, 450, 0, -6000, -6000, 0, 4667, 6100, 12000, 0, 0, 0, 91, 0)
        payload = TELEM_STRUCT.pack(77, 12345, 24100, 825, 790, 0x0F | 0x20 | 0x40, *ax1, *ax2)
        pkt = unpack_telem_payload(payload, 1.0)
        self.assertTrue(pkt.hp_mode)
        self.assertTrue(pkt.thermal_derate)
        self.assertAlmostEqual(pkt.axes[0].elec_power_w, 100.8, delta=0.2)
        self.assertAlmostEqual(pkt.axes[1].elec_power_w, -42.0, delta=0.2)
        self.assertAlmostEqual(pkt.net_power_w, 58.8, delta=0.3)

        hp = parse_hpmode_reply(
            "OK HPMODE en=1 hard_iq=7.00A hard_v=13.2V hard_ocp=7800mA hard_cal=2.50A "
            "duty=0.80 vbus_max=29.5V t_derate=80.0C t_trip=95.0C p_axis=135W p_total=225W "
            "scale1=1.00 scale2=1.00 p1=0.0W p2=0.0W"
        )
        self.assertEqual(hp["en"], "1")
        self.assertEqual(hp["hard_iq"], "7.00A")
        self.assertEqual(hp["hard_ocp"], "7800mA")
        self.assertEqual(hp["t_trip"], "95.0C")
        self.assertEqual(hp["p_axis"], "135W")
        self.assertEqual(hp["p_total"], "225W")
        self.assertEqual(parse_hpmode_reply("OK START mask=3"), {})

    def test_v150_vesc_nonlinear_flux_observer_protocol(self) -> None:
        self.assertEqual(FAULT_NAMES[14], "FLUX_LOCK")
        self.assertEqual(SENSOR_NAMES[4], "FLUX")

        # M1=FLUX (flags[5:4]=3 + board_flags bit8=0x0100), M2=SENSORLESS SMO (flags[5:4]=3, bit9=0)
        ax1 = (4, 0, 3, 0x07 | (3 << 4), 1024, 320, 0, 400, 400, 0, 3200, 500, 6000, 6000, 0, 0, 88, 120)
        ax2 = (4, 0, 3, 0x07 | (3 << 4), 2048, 300, 0, -400, -400, 0, -3000, 480, -6000, -6000, 0, 0, 90, -120)
        payload = TELEM_STRUCT.pack(108, 25000, 24000, 250, 255, 0x0F | 0x0100, *ax1, *ax2)
        pkt = unpack_telem_payload(payload, 2.0)
        self.assertEqual(pkt.axes[0].sensor_type, 4)
        self.assertTrue(pkt.axes[0].is_sensorless)
        self.assertEqual(pkt.axes[1].sensor_type, 3)
        self.assertTrue(pkt.axes[1].is_sensorless)

        # Both axes FLUX (bit8 + bit9 = 0x0300)
        payload_both = TELEM_STRUCT.pack(109, 25005, 24000, 250, 255, 0x0F | 0x0300, *ax1, *ax2)
        pkt_both = unpack_telem_payload(payload_both, 2.1)
        self.assertEqual(pkt_both.axes[0].sensor_type, 4)
        self.assertEqual(pkt_both.axes[1].sensor_type, 4)

        # Ensure non-sensorless axis never misdecodes as FLUX even if high bit were set
        ax_enc = (4, 0, 3, 0x07 | (0 << 4), 1024, 200, 0, 100, 100, 0, 800, 150, 600, 600, 0, 0, 80, 0)
        payload_enc = TELEM_STRUCT.pack(110, 25010, 24000, 250, 255, 0x0F | 0x0100, *ax_enc, *ax2)
        pkt_enc = unpack_telem_payload(payload_enc, 2.2)
        self.assertEqual(pkt_enc.axes[0].sensor_type, 0)
        self.assertFalse(pkt_enc.axes[0].is_sensorless)

        # Verify MOTORID v1.5 recommended flux observer fields parse cleanly
        dn = parse_motor_id_event(
            "EVENT ID_DONE M1 mode=FULL pp=7 pp_auto=0 pp_err=0.000 rs=0.1400 ls_mh=0.0173 "
            "flux_mwb=0.9090 dt_ns=0.0 kv=866.5 kt=9.54 dir=1 zero=0.0000 cal_err=0.00 "
            "rec_bw=400 rec_smo_g=2.8 rec_smo_i=0.60 rec_smo_rpm=1100 rec_smo_pll=35 "
            "rec_flux_g=1.00 rec_flux_rpm=495 rec_flux_pll=60 qual=100 warn=0x00"
        )
        self.assertAlmostEqual(float(dn["rec_flux_g"]), 1.00, places=2)
        self.assertAlmostEqual(float(dn["rec_flux_rpm"]), 495.0, places=1)
        self.assertAlmostEqual(float(dn["rec_flux_pll"]), 60.0, places=1)

    def test_v160_user_feedback_plugin_protocol(self) -> None:
        self.assertEqual(FAULT_NAMES[15], "FB_LOCK")
        self.assertEqual(SENSOR_NAMES[5], "SIXSTEP")
        self.assertEqual(SENSOR_NAMES[6], "USER_SL")
        self.assertEqual(SENSOR_NAMES[7], "USER_ENC")

        # Built-in SIXSTEP on M1 (flags[5:4]=3 + board_flags bit12=0x1000) & M2 (0x2000)
        ax1 = (4, 0, 3, 0x07 | (3 << 4), 1024, 320, 0, 350, 350, 0, 2900, 420, 4500, 4500, 0, 0, 86, 110)
        ax2 = (4, 0, 3, 0x07 | (3 << 4), 2048, 220, 0, 120, 120, 0, 900, 180, 600, 600, 9000, 9000, 74, 210)
        payload_ss = TELEM_STRUCT.pack(200, 29000, 24000, 250, 255, 0x0F | 0x1000 | 0x2000, *ax1, *ax2)
        pkt_ss = unpack_telem_payload(payload_ss, 2.9)
        self.assertEqual(pkt_ss.axes[0].sensor_type, 5)
        self.assertTrue(pkt_ss.axes[0].is_sensorless)
        self.assertEqual(pkt_ss.axes[1].sensor_type, 5)
        self.assertTrue(pkt_ss.axes[1].is_sensorless)

        # M1=USER_SL (flags[5:4]=3 + board_flags bit10=0x0400),
        # M2=USER_ENC (flags[5:4]=0 + board_flags bit11=0x0800)
        ax2_enc = (4, 0, 4, 0x07 | (0 << 4), 2048, 220, 0, 120, 120, 0, 900, 180, 600, 600, 9000, 9000, 74, 210)
        payload = TELEM_STRUCT.pack(201, 30000, 24000, 250, 255, 0x0F | 0x0400 | 0x0800, *ax1, *ax2_enc)
        pkt = unpack_telem_payload(payload, 3.0)
        self.assertEqual(pkt.axes[0].sensor_type, 6)
        self.assertTrue(pkt.axes[0].is_sensorless)
        self.assertEqual(pkt.axes[1].sensor_type, 7)
        self.assertFalse(pkt.axes[1].is_sensorless)


if __name__ == "__main__":
    unittest.main()
