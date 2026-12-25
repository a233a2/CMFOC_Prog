"""Vectorized ITU-T G.711 u-law (mu=255) codec matching firmware foc_audio.c LUT."""

from __future__ import annotations

import numpy as np

_BIAS = 0x84
_CLIP = 32635


def _build_decode_lut() -> np.ndarray:
    lut = np.empty(256, dtype=np.float32)
    for i in range(256):
        u = (~i) & 0xFF
        sign = -1.0 if (u & 0x80) else 1.0
        exp = (u >> 4) & 0x07
        man = u & 0x0F
        mag = (((man << 3) + _BIAS) << exp) - _BIAS
        lut[i] = np.float32(sign * mag / 32124.0)
    return lut


ULAW_DECODE_LUT = _build_decode_lut()


def encode_ulaw(samples: np.ndarray) -> bytes:
    """Encode float32/float64 samples in [-1.0, +1.0] into ITU-T G.711 u-law bytes."""
    arr = np.asarray(samples, dtype=np.float32)
    if arr.size == 0:
        return b""
    pcm = np.clip(np.rint(arr * 32124.0), -_CLIP, _CLIP).astype(np.int32)
    sign = np.where(pcm < 0, 0x80, 0x00)
    mag = np.abs(pcm) + _BIAS
    # Find exponent 0..7 such that mag is shifted into [0x80..0xFF]
    # mag >= 0x84 (bit 7 set) up to 0x7FFF (bit 14 set)
    exp = np.zeros_like(mag)
    for e in range(7, 0, -1):
        exp = np.where((exp == 0) & (mag >= (0x80 << e)), e, exp)
    mantissa = (mag >> (exp + 3)) & 0x0F
    ulaw = (~(sign | (exp << 4) | mantissa)) & 0xFF
    return ulaw.astype(np.uint8).tobytes()


def decode_ulaw(data: bytes) -> np.ndarray:
    """Decode u-law bytes back to float32 [-1.0, +1.0] (matches firmware LUT)."""
    if not data:
        return np.empty(0, dtype=np.float32)
    idx = np.frombuffer(data, dtype=np.uint8)
    return ULAW_DECODE_LUT[idx].copy()
