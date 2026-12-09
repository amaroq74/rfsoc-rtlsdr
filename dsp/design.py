#!/usr/bin/env python3
"""Design the channelizer filters and NCO table, and write the RTL memory files.

Outputs (relative to repo root):
  hdl/mem/h1.mem       stage-1 polyphase FIR taps (32 x 18-bit, hex)
  hdl/mem/g2.mem       compensation FIR taps (64 x 18-bit, hex)
  hdl/mem/nco_lut.mem  4096 x 32-bit {sin[31:16], cos[15:0]}
  dsp/coeffs.npz       the same integers, for the golden model

Run:  python3 dsp/design.py [--plot]
"""
import argparse
import os
import sys

import numpy as np
from scipy import signal

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import params as P  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
MEM = os.path.join(ROOT, "hdl", "mem")


def quantize(h, gain_bits):
    """Scale h so sum(h) == 2**gain_bits, round, and fix rounding drift at the centre tap."""
    q = np.round(h / h.sum() * 2 ** gain_bits).astype(np.int64)
    q[len(q) // 2] += 2 ** gain_bits - q.sum()
    lim = 2 ** (P.COEF_W - 1) - 1
    assert np.all(np.abs(q) <= lim), "coefficient overflow"
    return q


def design_h1():
    """Decimate-by-8 low-pass at 2.4576 GSPS. Only needs to protect +-1.6 MHz
    around DC from the images at multiples of 307.2 MHz, so the transition
    band is huge and 32 taps give > 80 dB."""
    fs = P.FS_IQ
    pb = 2.0e6 / fs
    sb = (P.FABRIC_CLK - 2.0e6) / fs
    h = signal.remez(P.H1_TAPS, [0, pb, sb, 0.5], [1, 0], weight=[1, 10], fs=1.0)
    return quantize(h, P.S1_SHIFT + 1)


def cic_resp(f, N=P.CIC_N):
    """CIC magnitude (normalised, large-R limit) at f in cycles per CIC output sample."""
    return np.abs(np.sinc(f)) ** N


def design_g2():
    """Decimate-by-2 compensation FIR running at the CIC output rate.
    Passband 0..0.2 (=0.4 of final rate) shaped as 1/CIC, stopband 0.3..0.5."""
    n = P.G2_TAPS
    grid = np.linspace(0, 0.5, 4000)
    pb = grid <= 0.2
    sb = grid >= 0.3
    d = np.zeros_like(grid)
    d[pb] = 1.0 / cic_resp(grid[pb])
    w = np.zeros_like(grid)
    w[pb] = 1.0
    w[sb] = 30.0
    # Symmetric even-length (type II) least squares
    k = np.arange(n // 2)
    A = 2 * np.cos(2 * np.pi * np.outer(grid, (n - 1) / 2 - k))
    sw = np.sqrt(w)
    a, *_ = np.linalg.lstsq(A * sw[:, None], d * sw, rcond=None)
    h = np.concatenate([a, a[::-1]])
    return quantize(h, P.S3_SHIFT)


def nco_lut():
    n = 1 << P.LUT_ADDR_W
    ph = 2 * np.pi * np.arange(n) / n
    amp = 2 ** (P.LUT_W - 1) - 1
    c = np.round(amp * np.cos(ph)).astype(np.int64)
    s = np.round(amp * np.sin(ph)).astype(np.int64)
    return c, s


def to_hex(vals, width):
    mask = (1 << width) - 1
    digits = (width + 3) // 4
    return "\n".join(f"{int(v) & mask:0{digits}x}" for v in vals) + "\n"


def report(h1, g2):
    def db(x):
        return 20 * np.log10(np.maximum(np.abs(x), 1e-12))

    # Stage 1
    w, H = signal.freqz(h1 / h1.sum(), worN=1 << 16, fs=P.FS_IQ)
    pb = w <= 1.6e6
    alias = np.zeros_like(w, dtype=bool)
    for k in range(1, 5):
        alias |= np.abs(w - k * P.FABRIC_CLK) <= 1.6e6
    print(f"h1: passband droop {db(H[pb]).min():.4f} dB, "
          f"worst alias rejection {-db(H[alias]).max():.1f} dB")

    # Stage 3 incl. CIC droop
    w, G = signal.freqz(g2 / g2.sum(), worN=1 << 14, fs=1.0)
    tot = np.abs(G) * cic_resp(w)
    pb = w <= 0.2
    sb = w >= 0.3
    print(f"g2*cic: passband ripple {db(tot[pb]).max() - db(tot[pb]).min():.3f} dB p-p, "
          f"stopband {-db(tot[sb]).max():.1f} dB")
    # CIC alias rejection into final passband (fold from k*fs_cic +- 0.2)
    f = np.linspace(0.8, 1.0, 1000)
    print(f"cic: worst alias rejection into passband {-db(cic_resp(f)).max():.1f} dB")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--plot", action="store_true")
    args = ap.parse_args()

    os.makedirs(MEM, exist_ok=True)
    h1 = design_h1()
    g2 = design_g2()
    c, s = nco_lut()

    with open(os.path.join(MEM, "h1.mem"), "w") as f:
        f.write(to_hex(h1, P.COEF_W))
    with open(os.path.join(MEM, "g2.mem"), "w") as f:
        f.write(to_hex(g2, P.COEF_W))
    lut = ((s & 0xFFFF) << 16) | (c & 0xFFFF)
    with open(os.path.join(MEM, "nco_lut.mem"), "w") as f:
        f.write(to_hex(lut, 32))
    np.savez(os.path.join(ROOT, "dsp", "coeffs.npz"), h1=h1, g2=g2, cos=c, sin=s)

    report(h1, g2)
    print(f"wrote {MEM}/h1.mem, g2.mem, nco_lut.mem")

    if args.plot:
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(2, 1, figsize=(9, 7))
        w, H = signal.freqz(h1 / h1.sum(), worN=1 << 15, fs=P.FS_IQ / 1e6)
        ax[0].plot(w, 20 * np.log10(np.abs(H) + 1e-12))
        ax[0].set_title("Stage 1 (decimate by 8)")
        ax[0].set_xlabel("MHz")
        w, G = signal.freqz(g2 / g2.sum(), worN=1 << 14, fs=1.0)
        ax[1].plot(w, 20 * np.log10(np.abs(G) * cic_resp(w) + 1e-12))
        ax[1].set_title("CIC x compensation FIR (x = CIC output rate)")
        for a in ax:
            a.grid(True)
            a.set_ylim(-140, 5)
        plt.tight_layout()
        plt.savefig(os.path.join(ROOT, "dsp", "filters.png"), dpi=110)
        print("wrote dsp/filters.png")


if __name__ == "__main__":
    main()
