"""Unified CMFOC_Prog1.0 protocol constants, structs, and status enums."""

from __future__ import annotations

import struct
from dataclasses import dataclass

RELEASE_TAG = "CMFOC_Prog1.0"
PROTO_VER_STR = "1.0"
PROTO_VER_BYTE = 0x10

SYNC_0 = 0xAA
SYNC_1 = 0xBB
TYPE_TELEM_DUAL = 0x01
TELEM_PAYLOAD_LEN = 96
TYPE_AUDIO_PCM = 0x10
TYPE_AUDIO_SYNTH = 0x11
TYPE_AUDIO_STAT = 0x12
AUDIO_STAT_PAYLOAD_LEN = 20

DEFAULT_UART_BAUD = 1500000
UART_BAUD_CHOICES = [1500000, 1000000, 921600, 460800, 115200]

STATE_NAMES = {
    0: "CAL_ADC",
    1: "READY",
    2: "BOOT",
    3: "ENC_CAL",
    4: "RUN",
    5: "FAULT",
    6: "COG_CAL",
    7: "FRIC_CAL",
    8: "DT_CAL",
    9: "STEP_CAP",
    10: "MOTOR_ID",
    11: "AUDIO",
}

AUDIO_MODE_NAMES = {
    0: "OFF",
    1: "SYNTH",
    2: "PCM",
    3: "DEMO",
}

AUDIO_WAVE_NAMES = {
    0: "正弦 SIN",
    1: "三角 TRI",
    2: "方波 SQR",
    3: "锯齿 SAW",
}

MODE_NAMES = {
    0: "OFF",
    1: "OPEN",
    2: "TORQUE",
    3: "SPEED",
    4: "POS",
    5: "MIT",
}

FAULT_NAMES = {
    0: "NONE",
    1: "CLOCK",
    2: "ADC_OFFSET",
    3: "ADC_TIMEOUT",
    4: "TIMING",
    5: "BUS_RANGE",
    6: "DRIVER_BKIN",
    7: "OVERCURRENT",
    8: "OVERTEMP",
    9: "ENC_LOSS",
    10: "ENC_CAL",
    11: "OVERSPEED",
    12: "SMO_LOCK",
    13: "OVERPOWER",
    14: "FLUX_LOCK",
    15: "FB_LOCK",
}

SENSOR_NAMES = {
    0: "AS5600",
    1: "SPI",
    2: "ABZ",
    3: "SENSORLESS",
    4: "FLUX",
    5: "SIXSTEP",
    6: "USER_SL",
    7: "USER_ENC",
}

# Little-endian packed binary telemetry layout (96 bytes total)
_HDR_FMT = "<IIHhhH"
_AXIS_FMT = "<BBBBHHhhhhhHiiiiHh"
TELEM_STRUCT = struct.Struct(_HDR_FMT + _AXIS_FMT[1:] + _AXIS_FMT[1:])
assert TELEM_STRUCT.size == TELEM_PAYLOAD_LEN


def crc16_ccitt(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


@dataclass(slots=True)
class AxisTelemetry:
    state: int
    fault: int
    mode: int
    flags: int
    enc_raw: int
    duty_pm: int
    id_a: float
    iq_a: float
    iq_ref_a: float
    vd_v: float
    vq_v: float
    peak_a: float
    rpm: float
    rpm_ref: float
    pos_deg: float
    pos_ref_deg: float
    isr_us: float
    theta_e_rad: float
    flux_obs: bool = False
    sixstep_obs: bool = False
    user_fb: bool = False

    @property
    def bridge_on(self) -> bool:
        return bool(self.flags & 0x01)

    @property
    def enc_ok(self) -> bool:
        return bool(self.flags & 0x02)

    @property
    def enc_cal(self) -> bool:
        return bool(self.flags & 0x04)

    @property
    def cur_explicit(self) -> bool:
        return bool(self.flags & 0x08)

    @property
    def sensor_type(self) -> int:
        raw = (self.flags >> 4) & 0x03
        if self.user_fb:
            return 6 if raw == 3 else 7
        if raw == 3 and self.sixstep_obs:
            return 5
        if raw == 3 and self.flux_obs:
            return 4
        return raw

    @property
    def is_sensorless(self) -> bool:
        return self.sensor_type in (3, 4, 5, 6)

    @property
    def ff_enable(self) -> bool:
        return bool(self.flags & 0x40)

    @property
    def comp_active(self) -> bool:
        return bool(self.flags & 0x80)

    @property
    def mech_deg(self) -> float:
        return (self.enc_raw * 360.0) / 4096.0

    @property
    def elec_power_w(self) -> float:
        """Signed 3-phase inverter electrical power [W]: +motoring, -regenerating."""
        return 1.5 * (self.vd_v * self.id_a + self.vq_v * self.iq_a)


@dataclass(slots=True)
class BoardTelemetry:
    host_time: float
    seq: int
    uptime_ms: int
    vbus_v: float
    t1_c: float
    t2_c: float
    board_flags: int
    axes: tuple[AxisTelemetry, AxisTelemetry]

    @property
    def fault_pin_ok(self) -> bool:
        return bool(self.board_flags & 0x01)

    @property
    def flash_valid(self) -> bool:
        return bool(self.board_flags & 0x02)

    @property
    def can_ready(self) -> bool:
        return bool(self.board_flags & 0x04)

    @property
    def can_auth(self) -> bool:
        return bool(self.board_flags & 0x08)

    @property
    def can_bus_off(self) -> bool:
        return bool(self.board_flags & 0x10)

    @property
    def hp_mode(self) -> bool:
        return bool(self.board_flags & 0x20)

    @property
    def thermal_derate(self) -> bool:
        return bool(self.board_flags & 0x40)

    @property
    def net_power_w(self) -> float:
        return self.axes[0].elec_power_w + self.axes[1].elec_power_w


def unpack_telem_payload(payload: bytes, host_time: float) -> BoardTelemetry:
    v = TELEM_STRUCT.unpack(payload)
    bflags = v[5]
    axes = []
    for idx in range(2):
        o = 6 + idx * 18
        axes.append(AxisTelemetry(
            state=v[o + 0],
            fault=v[o + 1],
            mode=v[o + 2],
            flags=v[o + 3],
            enc_raw=v[o + 4],
            duty_pm=v[o + 5],
            id_a=v[o + 6] * 1e-3,
            iq_a=v[o + 7] * 1e-3,
            iq_ref_a=v[o + 8] * 1e-3,
            vd_v=v[o + 9] * 1e-3,
            vq_v=v[o + 10] * 1e-3,
            peak_a=v[o + 11] * 1e-3,
            rpm=v[o + 12] * 0.1,
            rpm_ref=v[o + 13] * 0.1,
            pos_deg=v[o + 14] * 0.01,
            pos_ref_deg=v[o + 15] * 0.01,
            isr_us=v[o + 16] * 0.1,
            theta_e_rad=v[o + 17] * 1e-3,
            flux_obs=bool(bflags & (0x0100 << idx)),
            sixstep_obs=bool(bflags & (0x1000 << idx)),
            user_fb=bool(bflags & (0x0400 << idx)),
        ))
    return BoardTelemetry(
        host_time=host_time,
        seq=v[0],
        uptime_ms=v[1],
        vbus_v=v[2] * 1e-3,
        t1_c=v[3] * 0.1,
        t2_c=v[4] * 0.1,
        board_flags=v[5],
        axes=(axes[0], axes[1]),
    )


@dataclass(frozen=True)
class StepMetrics:
    """Closed-loop step response performance metrics."""

    y0: float
    y_final: float
    target: float
    tr_ms: float
    bw_hz: float
    overshoot_pct: float
    ts_ms: float
    ss_err: float
    t10_ms: float
    t90_ms: float
    y10: float
    y90: float


def analyze_step_response(
    ref: list[float],
    meas: list[float],
    rate_hz: float,
    pre_samples: int,
) -> StepMetrics:
    """Compute 10%-90% rise time, BW ~= 0.35/tr, overshoot, and +/-5% settling time."""
    n = min(len(ref), len(meas))
    if n < pre_samples + 10 or rate_hz <= 0.0:
        return StepMetrics(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)

    dt_ms = 1000.0 / rate_hz
    pre_n = max(1, min(pre_samples, n - 1))
    y0 = sum(meas[:pre_n]) / pre_n
    tail_n = max(5, (n - pre_n) // 5)
    y_final = sum(meas[n - tail_n : n]) / tail_n
    target = ref[n - 1]
    dy = y_final - y0
    sgn = 1.0 if dy >= 0.0 else -1.0
    amp = abs(dy)
    if amp < 1e-6:
        return StepMetrics(y0, y_final, target, 0.0, 0.0, 0.0, 0.0, y_final - target, 0.0, 0.0, y0, y_final)

    y10 = y0 + 0.10 * dy
    y90 = y0 + 0.90 * dy

    def find_cross_ms(level: float) -> float:
        for i in range(pre_n, n):
            cur = (meas[i] - level) * sgn
            if cur >= 0.0:
                if i > pre_n:
                    prev = (meas[i - 1] - level) * sgn
                    denom = cur - prev
                    frac = (-prev / denom) if abs(denom) > 1e-9 else 0.0
                    return (i - 1 - pre_n + frac) * dt_ms
                return 0.0
        return 0.0

    t10 = find_cross_ms(y10)
    t90 = find_cross_ms(y90)
    tr_ms = max(0.0, t90 - t10)
    bw_hz = (350.0 / tr_ms) if tr_ms > 1e-4 else 0.0

    post = meas[pre_n:n]
    peak = max(post) if sgn > 0.0 else min(post)
    overshoot = max(0.0, ((peak - y_final) * sgn) / amp * 100.0)

    band = 0.05 * amp
    last_out = pre_n
    for i in range(pre_n, n):
        if abs(meas[i] - y_final) > band:
            last_out = i
    ts_ms = max(0.0, (last_out - pre_n) * dt_ms)

    return StepMetrics(
        y0=y0,
        y_final=y_final,
        target=target,
        tr_ms=tr_ms,
        bw_hz=bw_hz,
        overshoot_pct=overshoot,
        ts_ms=ts_ms,
        ss_err=y_final - target,
        t10_ms=t10,
        t90_ms=t90,
        y10=y10,
        y90=y90,
    )


def parse_board_identity(line: str) -> dict[str, str]:
    """Extract hardware/firmware identity tokens (hw, fw, mcu, release, proto) from CLI replies.

    Recognizes ``VERSION ...``, ``BOARD ...``, ``PONG ...``, and ``EVENT BOOT ...`` lines.
    Returns an empty dict for unrelated lines.
    """
    s = line.strip()
    if not s.startswith(("VERSION ", "BOARD ", "PONG ", "EVENT BOOT")):
        return {}
    info: dict[str, str] = {}
    for tok in s.split()[1:]:
        if "=" not in tok:
            continue
        k, v = tok.split("=", 1)
        if k in ("hw", "fw", "mcu", "release", "proto") and v:
            info[k] = v
    return info


MOTOR_ID_WARN_LABELS = {
    0x01: "受母线/电压限幅，实际辨识电流低于设定值",
    0x02: "电阻线性拟合残差偏大（请确认电机线接触良好）",
    0x04: "电感交流信噪比偏低（可适当提高测试电流重测）",
    0x08: "极对数小数偏差偏大（请确认空载无卡滞且编码器牢固）",
    0x10: "磁链测量反电动势偏低（< 0.6 V）",
    0x20: "磁链旋转期编码器转速与电角速度偏差偏大（可能失步）",
}


def decode_motor_id_warnings(warn_mask: int) -> list[str]:
    return [msg for bit, msg in MOTOR_ID_WARN_LABELS.items() if warn_mask & bit]


def parse_motor_id_event(line: str) -> dict[str, str]:
    """Parse ``EVENT ID_STEP / ID_DONE / ID_FAIL`` lines into a structured dict."""
    s = line.strip()
    if not s.startswith(("EVENT ID_STEP ", "EVENT ID_DONE ", "EVENT ID_FAIL ")):
        return {}
    parts = s.split()
    if len(parts) < 3:
        return {}
    out: dict[str, str] = {"kind": parts[1], "axis": parts[2]}
    for tok in parts[3:]:
        if "=" in tok:
            k, v = tok.split("=", 1)
            out[k] = v
    return out


def parse_hpmode_reply(line: str) -> dict[str, str]:
    """Parse ``HPMODE ...`` or ``OK HPMODE ...`` status replies into a key-value dict."""
    s = line.strip()
    if s.startswith("OK HPMODE "):
        body = s[len("OK HPMODE "):]
    elif s.startswith("HPMODE "):
        body = s[len("HPMODE "):]
    else:
        return {}
    out: dict[str, str] = {}
    for tok in body.split():
        if "=" in tok:
            k, v = tok.split("=", 1)
            out[k] = v
    return out


AUDIO_STAT_STRUCT = struct.Struct("<IBBBBHHBBBBHH")
assert AUDIO_STAT_STRUCT.size == AUDIO_STAT_PAYLOAD_LEN


@dataclass(slots=True)
class AudioAxisStat:
    mode: int
    fill_pct: int
    voices: int
    flags: int
    underruns: int
    peak_ma: int

    @property
    def active(self) -> bool:
        return bool(self.flags & 0x01)

    @property
    def prebuf_ready(self) -> bool:
        return bool(self.flags & 0x02)

    @property
    def agc_active(self) -> bool:
        return bool(self.flags & 0x04)

    @property
    def q_loud(self) -> bool:
        return bool(self.flags & 0x10)

    @property
    def drive_name(self) -> str:
        return "Q强音" if self.q_loud else "D稳态"

    @property
    def mode_name(self) -> str:
        return AUDIO_MODE_NAMES.get(self.mode, f"?{self.mode}")


@dataclass(slots=True)
class AudioStatusFrame:
    host_time: float
    uptime_ms: int
    axes: tuple[AudioAxisStat, AudioAxisStat]


def unpack_audio_stat(payload: bytes, host_time: float) -> AudioStatusFrame:
    vals = AUDIO_STAT_STRUCT.unpack(payload)
    ax0 = AudioAxisStat(vals[1], vals[2], vals[3], vals[4], vals[5], vals[6])
    ax1 = AudioAxisStat(vals[7], vals[8], vals[9], vals[10], vals[11], vals[12])
    return AudioStatusFrame(host_time=host_time, uptime_ms=vals[0], axes=(ax0, ax1))


def pack_bin_frame(ptype: int, payload: bytes) -> bytes:
    """Pack a Host -> MCU 0xAA 0xBB CRC-16/CCITT binary frame."""
    if len(payload) > 240:
        raise ValueError(f"Binary frame payload too large: {len(payload)} > 240")
    hdr = bytes([PROTO_VER_BYTE, ptype & 0xFF, len(payload)])
    crc = crc16_ccitt(hdr + payload)
    return bytes([SYNC_0, SYNC_1]) + hdr + payload + struct.pack("<H", crc)


def pack_audio_pcm_frame(axis_mask: int, stereo: bool, seq: int, ulaw_bytes: bytes) -> bytes:
    """Pack a TYPE_AUDIO_PCM (0x10) u-law audio chunk (<= 236 sample bytes)."""
    if len(ulaw_bytes) > 236:
        raise ValueError("PCM chunk exceeds 236 bytes")
    hdr = struct.pack("<BBH", axis_mask & 0x03, 1 if stereo else 0, seq & 0xFFFF)
    return pack_bin_frame(TYPE_AUDIO_PCM, hdr + ulaw_bytes)


def pack_audio_synth_frame(
    axis_mask: int,
    voices: list[tuple[float, float, int]],
    flags: int = 0,
) -> bytes:
    """Pack a TYPE_AUDIO_SYNTH (0x11) multi-voice update (up to 6 voices)."""
    clipped = voices[:6]
    buf = bytearray(struct.pack("<BBBB", axis_mask & 0x03, len(clipped), flags & 0xFF, 0))
    for freq_hz, amp_01, wave in clipped:
        f_dhz = max(300, min(65000, int(round(freq_hz * 10.0))))
        amp_pm = max(0, min(1000, int(round(amp_01 * 1000.0))))
        buf.extend(struct.pack("<HHBB", f_dhz, amp_pm, int(wave) & 0x03, 0))
    return pack_bin_frame(TYPE_AUDIO_SYNTH, bytes(buf))
