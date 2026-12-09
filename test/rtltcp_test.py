#!/usr/bin/env python3
"""rtl_tcp client test: connects to one or more channels at once, configures
each like an RTL-SDR app would, then checks the sample rate and the
frequency of the strongest signal.

  python3 test/rtltcp_test.py HOST [--port 1234] [--seconds 3]

Default plan (matches the sim backend's test signals), all four at once:
  ch0  100.20 MHz @ 2.048 MS/s -> tone at +100 kHz (100.3 MHz)
  ch1  433.70 MHz @ 2.400 MS/s -> tone at +220 kHz (433.92 MHz)
  ch2  144.00 MHz @ 1.024 MS/s -> tone at +390 kHz (144.39 MHz)
  ch3  1089.8 MHz @ 2.400 MS/s -> tone at +200 kHz (1090 MHz)
On real hardware, edit DEFAULT_PLAN to match signals you inject.
"""
import argparse
import asyncio
import struct
import time

import numpy as np

DEFAULT_PLAN = [
    # (freq Hz, rate S/s, expected tone offset Hz or None)
    (100.2e6, 2.048e6, +100e3),
    (433.70e6, 2.4e6, +220e3),
    (144.0e6, 1.024e6, +390e3),
    (1089.8e6, 2.4e6, +200e3),
]


async def run_channel(host, port, freq, rate, seconds, gain_tenths=300):
    r, w = await asyncio.open_connection(host, port)
    hdr = await r.readexactly(12)
    magic, tuner, ngain = hdr[:4], *struct.unpack(">II", hdr[4:])
    assert magic == b"RTL0", magic

    def cmd(c, p):
        w.write(struct.pack(">BI", c, p & 0xFFFFFFFF))

    cmd(2, int(rate))
    cmd(1, int(freq))
    cmd(3, 1)
    cmd(4, gain_tenths)
    await w.drain()
    # discard the first 0.2 s (filters settle, old data)
    t_end = time.monotonic() + 0.2
    while time.monotonic() < t_end:
        await asyncio.wait_for(r.read(65536), 5)
    buf = bytearray()
    t0 = time.monotonic()
    while time.monotonic() - t0 < seconds:
        buf += await asyncio.wait_for(r.read(1 << 20), 5)
    dt = time.monotonic() - t0
    w.close()
    return tuner, ngain, bytes(buf), dt


def analyse(data, rate):
    a = np.frombuffer(data[: len(data) // 2 * 2], dtype=np.uint8).astype(np.float64) - 127.5
    z = a[0::2] + 1j * a[1::2]
    n = 1 << int(np.log2(min(len(z), 1 << 18)))
    z = z[-n:]
    sp = np.fft.fftshift(np.abs(np.fft.fft(z * np.hanning(n))) ** 2)
    f = np.fft.fftshift(np.fft.fftfreq(n, 1 / rate))
    k = np.argmax(sp)
    snr = 10 * np.log10(sp[k] / np.median(sp))
    return f[k], snr, np.sqrt(np.mean(np.abs(z) ** 2))


async def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("host")
    ap.add_argument("--port", type=int, default=1234)
    ap.add_argument("--seconds", type=float, default=3.0)
    args = ap.parse_args()

    tasks = [run_channel(args.host, args.port + i, f, r, args.seconds)
             for i, (f, r, _) in enumerate(DEFAULT_PLAN)]
    results = await asyncio.gather(*tasks)
    ok = True
    for i, ((f, rate, exp), (tuner, ngain, data, dt)) in enumerate(zip(DEFAULT_PLAN, results)):
        from_rate = len(data) / 2 / dt
        rate_ok = abs(from_rate / rate - 1) < 0.05
        pk, snr, rms = analyse(data, rate)
        tone_ok = exp is None or (abs(pk - exp) < 2e3 and snr > 20)
        ok &= rate_ok and tone_ok
        print(f"ch{i}: tuner={tuner} gains={ngain} {f/1e6:.3f} MHz @ {rate/1e6:.3f} MS/s: "
              f"got {from_rate/1e6:.3f} MS/s, peak {pk/1e3:+.1f} kHz (expect {exp/1e3:+.1f}), "
              f"SNR {snr:.0f} dB, rms {rms:.1f}  {'OK' if rate_ok and tone_ok else 'FAIL'}")
    print("PASS" if ok else "FAIL")
    raise SystemExit(0 if ok else 1)


if __name__ == "__main__":
    asyncio.run(main())
