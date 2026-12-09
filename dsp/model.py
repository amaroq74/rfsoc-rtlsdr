#!/usr/bin/env python3
"""Bit-exact integer model of one DDC channel (hdl/ddc_channel.sv).

ddc(i, q, cfg) takes the RFDC I/Q sample stream (int16 numpy arrays at
2.4576 GSPS) and returns the uint8 interleaved I/Q bytes that the channel
writes to DDR, exactly as the RTL does. sim/run_ddc_sim.py compares the
two; the self-test at the bottom checks the DSP with a tone.
"""
import os
import sys
from dataclasses import dataclass

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import params as P  # noqa: E402

_C = np.load(os.path.join(os.path.dirname(os.path.abspath(__file__)), "coeffs.npz"))
H1 = _C["h1"].astype(object)
G2 = _C["g2"].astype(object)
COS = _C["cos"].astype(np.int64)
SIN = _C["sin"].astype(np.int64)


@dataclass
class ChanCfg:
    phase_inc: int = 0      # 32-bit unsigned NCO step per input sample
    cic_r: int = 64
    cic_shift: int = 30
    gain: int = 1 << 16     # 18-bit unsigned
    gain_shift: int = 16
    conj: bool = False      # negate Q at the output (spectral inversion)


def sat(x, w):
    lo, hi = -(1 << (w - 1)), (1 << (w - 1)) - 1
    return max(lo, min(hi, x))


def wrap(x, w):
    x &= (1 << w) - 1
    return x - (1 << w) if x >> (w - 1) else x


def rshift_round(x, s):
    return (x + (1 << (s - 1))) >> s if s > 0 else x


def mixer(i, q, phase_inc):
    n = len(i)
    m = np.arange(n, dtype=np.uint64)
    ph = (m * np.uint64(phase_inc)) & np.uint64(0xFFFFFFFF)
    idx = (ph >> np.uint64(32 - P.LUT_ADDR_W)).astype(np.int64)
    c, s = COS[idx], SIN[idx]
    i = i.astype(np.int64)
    q = q.astype(np.int64)
    r = 1 << (P.MIX_SHIFT - 1)
    mi = (i * c + q * s + r) >> P.MIX_SHIFT
    mq = (q * c - i * s + r) >> P.MIX_SHIFT
    return mi, mq


def stage1(x):
    """y[n] = sum_k h1[k] x[8n+7-k], round >> 16, saturate 20 bits."""
    x = np.concatenate([np.zeros(P.H1_TAPS, dtype=np.int64), x])
    nout = (len(x) - P.H1_TAPS) // P.LANES
    h = _C["h1"].astype(np.int64)
    out = np.empty(nout, dtype=np.int64)
    for n in range(nout):
        last = P.H1_TAPS + 8 * n + 7
        acc = int(np.dot(h, x[last - np.arange(P.H1_TAPS)]))
        out[n] = sat(rshift_round(acc, P.S1_SHIFT), P.S1_W)
    return out


def cic(x, R, shift):
    W = P.CIC_W
    mask = (1 << W) - 1
    integ = [0] * P.CIC_N
    comb = [0] * P.CIC_N
    out = []
    cnt = 0
    for v in x:
        a = int(v)
        for k in range(P.CIC_N):
            integ[k] = (integ[k] + a) & mask
            a = integ[k]
        if cnt == R - 1:
            cnt = 0
            z = a
            for k in range(P.CIC_N):
                z, comb[k] = (z - comb[k]) & mask, z
            out.append(sat(rshift_round(wrap(z, W), shift), P.CIC_OUT_W))
        else:
            cnt += 1
    return out


def stage3(u):
    """y[m] = sum_k g2[k] u[2m+1-k]; output produced on every odd input."""
    hist = [0] * P.G2_TAPS
    out = []
    for j, v in enumerate(u):
        hist = [v] + hist[:-1]
        if j & 1:
            acc = sum(int(G2[k]) * hist[k] for k in range(P.G2_TAPS))
            out.append(sat(rshift_round(acc, P.S3_SHIFT), P.S3_W))
    return out


def gain(v, g, s):
    return max(-127, min(127, rshift_round(v * g, s)))


def ddc(i, q, cfg: ChanCfg):
    mi, mq = mixer(i, q, cfg.phase_inc)
    yi, yq = stage1(mi), stage1(mq)
    ci, cq = cic(yi, cfg.cic_r, cfg.cic_shift), cic(yq, cfg.cic_r, cfg.cic_shift)
    fi, fq = stage3(ci), stage3(cq)
    out = np.empty(2 * len(fi), dtype=np.uint8)
    for k, (a, b) in enumerate(zip(fi, fq)):
        oi = gain(a, cfg.gain, cfg.gain_shift)
        oq = gain(b, cfg.gain, cfg.gain_shift)
        if cfg.conj:
            oq = -oq
        out[2 * k] = (oi + 128) & 0xFF
        out[2 * k + 1] = (oq + 128) & 0xFF
    return out


# ---------------------------------------------------------------------------
# Helpers shared with the daemon logic (mirrors sw/rtltcpd/ddc_math.c)

def cic_shift_for(R):
    """Smallest shift with R**N / 2**shift <= 1."""
    return int(np.ceil(P.CIC_N * np.log2(R)))


def gain_regs(linear, R):
    """Return (gain, gain_shift) so that the end-to-end gain from the
    stage-1 output to the 8-bit output is `linear`, compensating the
    CIC's R**N/2**shift residue."""
    s = cic_shift_for(R)
    m = linear / (R ** P.CIC_N / 2 ** s)
    gs = 16 - int(np.floor(np.log2(m)))
    gs = max(1, min(63, gs))
    g = int(round(m * 2 ** gs))
    g = max(1, min((1 << P.GAIN_W) - 1, g))
    return g, gs


def self_test():
    """Tone at +200 kHz from the tuned frequency, 2.4 MSPS output."""
    R = 64
    fs_out = P.FS_IQ / (P.FIXED_DECIM * R)
    f_tune = 100e6
    f_tone = f_tune + 200e3
    n_out = 2048
    n_in = n_out * P.FIXED_DECIM * R + 4096
    t = np.arange(n_in) / P.FS_IQ
    amp = 2000.0
    rng = np.random.default_rng(1)
    i = np.round(amp * np.cos(2 * np.pi * f_tone * t) + rng.normal(0, 4, n_in)).astype(np.int16)
    q = np.round(amp * np.sin(2 * np.pi * f_tone * t) + rng.normal(0, 4, n_in)).astype(np.int16)

    pinc = int(round(f_tune / P.FS_IQ * 2 ** 32)) & 0xFFFFFFFF
    g, gs = gain_regs(100 / (2 * amp), R)   # tone -> ~100 counts
    cfg = ChanCfg(pinc, R, cic_shift_for(R), g, gs)
    b = ddc(i, q, cfg).astype(np.float64) - 127.5
    z = b[0::2] + 1j * b[1::2]
    z = z[200:]                       # skip filter fill
    win = np.hanning(len(z))
    sp = np.fft.fftshift(np.abs(np.fft.fft(z * win)) ** 2)
    f = np.fft.fftshift(np.fft.fftfreq(len(z), 1 / fs_out))
    pk = np.argmax(sp)
    print(f"fs_out={fs_out/1e6:.3f} MSPS  peak at {f[pk]/1e3:+.1f} kHz "
          f"(expect +200.0), amplitude ~{np.abs(z).mean():.1f} counts")
    noise = np.median(sp)
    print(f"peak-to-median-bin ratio {10*np.log10(sp[pk]/noise):.1f} dB")
    assert abs(f[pk] - 200e3) < 2 * fs_out / len(z)


if __name__ == "__main__":
    self_test()
