#!/usr/bin/env python3
"""Build and run the Verilator simulation of rtlsdr_top, then check every
channel's DDR ring contents byte-for-byte against the golden model.

  python3 sim/run_top_sim.py [--beats N]
"""
import argparse
import os
import shutil
import subprocess
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, "dsp"))
import params as P  # noqa: E402
import model as M   # noqa: E402

BUILD = os.path.join(HERE, "build")
HDL = ["rtlsdr_top.sv", "rtlsdr_regs.sv", "ring_writer.sv", "ddc_channel.sv",
       "nco_mixer.sv", "poly_decim8.sv", "cic_decim.sv", "comp_fir_decim2.sv",
       "gain_requant.sv"]

# (tune offset from RFDC centre in Hz, CIC R, conj, linear gain)
CHANNELS = [
    (+100.0e6, 40, False, 80 / 6000),
    (-250.0e6, 48, False, 80 / 6000),
    (+12.3456e6, 64, False, 40 / 6000),
    (+600.0e6, 75, True, 80 / 6000),
    (-833.1e6, 60, False, 400 / 6000),   # deliberately clips
    (+0.0, 80, False, 80 / 6000),
    (+100.3e6, 150, False, 80 / 6000),
    (-12.0e6, 40, True, 120 / 6000),
]


def make_stim(nbeats):
    n = nbeats * P.LANES
    t = np.arange(n) / P.FS_IQ
    rng = np.random.default_rng(7)
    z = np.zeros(n, dtype=np.complex128)
    for f, a in [(100.2e6, 3000), (-250.5e6, 2500), (12.4e6, 3000), (600.3e6, 2000),
                 (-833.0e6, 3000), (-0.15e6, 1500), (100.31e6, 2000), (-12.6e6, 2500)]:
        z += a * np.exp(2j * np.pi * f * t + 1j * rng.uniform(0, 6.28))
    z += rng.normal(0, 30, n) + 1j * rng.normal(0, 30, n)
    i = np.clip(np.round(z.real), -32768, 32767).astype(np.int16)
    q = np.clip(np.round(z.imag), -32768, 32767).astype(np.int16)
    beats = np.concatenate([i.reshape(-1, 8), q.reshape(-1, 8)], axis=1)
    return i, q, beats


def chan_cfg(f, R, conj, lin):
    pinc = int(round(f / P.FS_IQ * 2 ** 32)) & 0xFFFFFFFF
    if conj:
        pinc = (-pinc) & 0xFFFFFFFF
    g, gs = M.gain_regs(lin, R)
    return M.ChanCfg(pinc, R, M.cic_shift_for(R), g, gs, conj)


def build():
    os.makedirs(BUILD, exist_ok=True)
    srcs = [os.path.join(ROOT, "hdl", s) for s in HDL]
    cmd = ["verilator", "--cc", "--exe", "--build", "-O3", "-j", "2",
           "-Wno-WIDTHEXPAND", "-Wno-WIDTHTRUNC", "-Wno-UNUSEDSIGNAL",
           "--top-module", "rtlsdr_top", "-Mdir", os.path.join(BUILD, "obj"),
           "-o", "Vtb", os.path.join(HERE, "tb_top.cpp")] + srcs
    subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL)
    for m in ("h1.mem", "g2.mem", "nco_lut.mem"):
        shutil.copy(os.path.join(ROOT, "hdl", "mem", m), BUILD)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--beats", type=int, default=200_000)
    ap.add_argument("--ring-log2", type=int, default=16,
                    help="per-channel ring size; use 12 to exercise wrap-around")
    args = ap.parse_args()

    print("building verilator model ...")
    build()
    i, q, beats = make_stim(args.beats)
    beats.tofile(os.path.join(BUILD, "stim.bin"))
    cfgs = [chan_cfg(*c) for c in CHANNELS]
    with open(os.path.join(BUILD, "cfg.txt"), "w") as f:
        for c, cfg in enumerate(cfgs):
            b = 0x100 + 0x40 * c
            f.write(f"{b+0x04:x} {cfg.phase_inc:x}\n{b+0x08:x} {cfg.cic_r:x}\n"
                    f"{b+0x0c:x} {cfg.cic_shift:x}\n{b+0x10:x} {cfg.gain:x}\n"
                    f"{b+0x14:x} {cfg.gain_shift:x}\n")
        for c, cfg in enumerate(cfgs):    # enable all last, together
            f.write(f"{0x100 + 0x40*c:x} {1 | (2 if cfg.conj else 0):x}\n")

    os.makedirs(os.path.join(BUILD, "out"), exist_ok=True)
    print(f"simulating {args.beats} beats ...")
    subprocess.run([os.path.join(BUILD, "obj", "Vtb"), f"+ring_log2={args.ring_log2}"],
                   cwd=BUILD, check=True)

    lines = open(os.path.join(BUILD, "out", "counts.txt")).read().split("\n")
    print(lines[P.LANES])
    assert "axi_err 0 violations 0" in lines[P.LANES]
    ddr = np.fromfile(os.path.join(BUILD, "out", "ddr.bin"), dtype=np.uint8)
    ok = True
    for c, cfg in enumerate(cfgs):
        _, nbytes, nclip, ndrop, nover = map(int, lines[c].split())
        ref = M.ddc(i, q, cfg)
        size = 1 << args.ring_log2
        ring = ddr[c * size:(c + 1) * size]
        # the ring holds the last min(nbytes, size) bytes, byte k at k mod size
        lo = max(0, nbytes - size)
        idx = np.arange(lo, nbytes)
        got = ring[idx % size]
        ref = ref[lo:]
        nbytes -= lo
        match = nbytes > 0 and np.array_equal(got, ref[:nbytes])
        ok &= match and ndrop == 0 and nover == 0
        ref_clip = int(np.sum((ref[:nbytes] == 1) | (ref[:nbytes] == 255)))
        print(f"ch{c}: R={cfg.cic_r:4d} checked={nbytes:6d} wrapped={lo > 0} "
              f"clip={nclip} drop={ndrop} overrun={nover} "
              f"{'MATCH' if match else 'MISMATCH'}  [model clipped bytes {ref_clip}]")
        if not match and nbytes:
            bad = np.nonzero(got != ref[:nbytes])[0]
            print(f"   first mismatch at byte {bad[0]}: got {got[bad[0]:bad[0]+8]} "
                  f"ref {ref[bad[0]:bad[0]+8]}")
    print("PASS" if ok else "FAIL")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
