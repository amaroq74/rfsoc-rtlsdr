#!/usr/bin/env python3
"""rtl_tcp server for the RFSoC 4x2 virtual RTL-SDR channelizer.

Each DDC channel is exposed as an independent rtl_tcp device on its own TCP
port (base port + channel). Optionally a "pool" port hands each new client
the first free channel.

  On the board (as root, PYNQ venv active):
      python3 rtlsdr_server.py --bit rtlsdr.bit
  On a PC, without hardware:
      python3 rtlsdr_server.py --backend sim

Point any rtl_tcp client at <board>:1234 ... <board>:1241.
"""
import argparse
import asyncio
import logging
import os
import struct
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ddc_math as D                       # noqa: E402
from backends import ChannelRegs           # noqa: E402

log = logging.getLogger("rtlsdr")

TUNER_R820T = 5
CHUNK = 64 * 1024            # max bytes per socket write
POLL_S = 0.004               # ring poll interval when idle

CMD_NAMES = {1: "freq", 2: "rate", 3: "gain_mode", 4: "gain", 5: "ppm", 6: "if_gain",
             7: "test_mode", 8: "agc", 9: "direct_sampling", 10: "offset_tuning",
             11: "rtl_xtal", 12: "tuner_xtal", 13: "gain_index", 14: "bias_tee"}


class Channel:
    def __init__(self, idx, backend, args):
        self.idx = idx
        self.be = backend
        self.args = args
        self.busy = False
        self.reset_state()

    def reset_state(self):
        self.freq = 100_000_000
        self.rate = 2_048_000
        self.manual_gain = False
        self.gain_tenths = 0
        self.ppm = 0
        self.resync = True
        self.cic_rate = None

    # -------------------------------------------------------------- registers
    def regs(self):
        a = self.args
        r, actual = D.cic_rate_for(self.rate)
        f = self.freq * (1 + self.ppm * 1e-6)
        lo, hi = D.tuning_range(self.be.nco_hz, actual)
        if not lo <= f <= hi:
            log.warning("ch%d: %.3f MHz outside %.1f-%.1f MHz, clamping",
                        self.idx, f / 1e6, lo / 1e6, hi / 1e6)
            f = min(max(f, lo), hi)
        off = f - self.be.nco_hz
        if a.invert_spectrum:
            off = -off
        gain_db = (self.gain_tenths / 10.0 if self.manual_gain else a.auto_gain_db) + a.gain_offset_db
        g, gs = D.gain_regs(D.gain_db_to_linear(gain_db), r)
        return ChannelRegs(D.phase_inc_for(off), r, g, gs, conj=a.invert_spectrum), actual

    def apply(self):
        regs, actual = self.regs()
        restart = regs.cic_rate != self.cic_rate
        self.be.configure(self.idx, regs, restart)
        if restart:
            self.cic_rate = regs.cic_rate
            self.resync = True
            if abs(actual - self.rate) > 1:
                log.info("ch%d: rate %d -> %.1f S/s (nearest supported)", self.idx, self.rate, actual)

    def command(self, cmd, param):
        sparam = param - (1 << 32) if param & 0x80000000 else param
        if cmd == 1:
            self.freq = param
        elif cmd == 2:
            self.rate = max(1, param)
        elif cmd == 3:
            self.manual_gain = bool(param)
        elif cmd == 4:
            self.gain_tenths = sparam
        elif cmd == 5:
            self.ppm = sparam
        elif cmd == 8:
            if param:                     # RTL2832 AGC on: use the auto gain
                self.manual_gain = False
        elif cmd == 13:
            if 0 <= param < len(D.R820T_GAINS):
                self.gain_tenths = D.R820T_GAINS[param]
        else:
            log.debug("ch%d: ignoring %s(%d)", self.idx, CMD_NAMES.get(cmd, cmd), sparam)
            return
        log.debug("ch%d: %s = %d", self.idx, CMD_NAMES.get(cmd, cmd), sparam)
        self.apply()

    # -------------------------------------------------------------- client
    async def serve(self, reader, writer):
        peer = writer.get_extra_info("peername")
        if self.busy:
            log.warning("ch%d: already in use, rejecting %s", self.idx, peer)
            writer.close()
            return
        self.busy = True
        self.reset_state()
        log.info("ch%d: client %s connected", self.idx, peer)
        sock = writer.get_extra_info("socket")
        if sock is not None:
            import socket
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        try:
            writer.write(b"RTL0" + struct.pack(">II", TUNER_R820T, len(D.R820T_GAINS)))
            self.apply()
            streamer = asyncio.create_task(self.stream(writer))
            cmds = asyncio.create_task(self.read_commands(reader))
            done, pending = await asyncio.wait({streamer, cmds}, return_when=asyncio.FIRST_COMPLETED)
            for t in pending:
                t.cancel()
            for t in done:
                if t.exception() and not isinstance(t.exception(), (ConnectionError, asyncio.IncompleteReadError)):
                    log.error("ch%d: %r", self.idx, t.exception())
        finally:
            self.be.disable(self.idx)
            self.cic_rate = None
            self.busy = False
            writer.close()
            st = self.be.stats(self.idx)
            log.info("ch%d: client %s disconnected (clip=%d drop=%d overrun=%d)",
                     self.idx, peer, st["clip"], st["drop"], st["overrun"])

    async def read_commands(self, reader):
        while True:
            b = await reader.readexactly(5)
            self.command(b[0], int.from_bytes(b[1:5], "big"))

    async def stream(self, writer):
        size = self.be.ring_size
        rd = 0
        while True:
            if self.resync:
                self.resync = False
                rd = self.be.byte_count(self.idx)
            cnt = self.be.byte_count(self.idx)
            avail = (cnt - rd) & 0xFFFFFFFF
            if avail > size - 4 * CHUNK:
                log.warning("ch%d: client too slow, skipping %d bytes", self.idx, avail)
                rd = (cnt - CHUNK) & 0xFFFFFFFF
                continue
            if avail == 0:
                await asyncio.sleep(POLL_S)
                continue
            pos = rd % size
            n = min(avail, CHUNK, size - pos)
            writer.write(bytes(self.be.read(self.idx, pos, n)))   # copy: ring keeps moving
            rd = (rd + n) & 0xFFFFFFFF
            await writer.drain()


async def main_async(args, backend):
    nch = min(args.channels or backend.nch, backend.nch)
    chans = [Channel(i, backend, args) for i in range(nch)]
    servers = []
    for ch in chans:
        servers.append(await asyncio.start_server(ch.serve, args.bind, args.port + ch.idx))
        log.info("ch%d listening on %s:%d", ch.idx, args.bind, args.port + ch.idx)

    if args.pool_port:
        async def pool(reader, writer):
            for ch in chans:
                if not ch.busy:
                    return await ch.serve(reader, writer)
            log.warning("pool: all channels busy")
            writer.close()
        servers.append(await asyncio.start_server(pool, args.bind, args.pool_port))
        log.info("pool port %s:%d (first free channel)", args.bind, args.pool_port)

    lo, hi = D.tuning_range(backend.nco_hz, 2.4e6)
    log.info("tuning range %.0f-%.0f MHz, rates %.0f kS/s - %.2f MS/s", lo / 1e6, hi / 1e6,
             D.FS_IQ / D.FIXED_DECIM / D.CIC_R_MAX / 1e3, D.FS_IQ / D.FIXED_DECIM / D.CIC_R_MIN / 1e6)
    await asyncio.gather(*(s.serve_forever() for s in servers))


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--backend", choices=["pynq", "sim"], default="pynq")
    ap.add_argument("--bit", default=os.path.join(here, "rtlsdr.bit"), help="overlay bitstream (.hwh alongside)")
    ap.add_argument("--bind", default="0.0.0.0")
    ap.add_argument("--port", type=int, default=1234, help="port of channel 0; channel n is port+n")
    ap.add_argument("--pool-port", type=int, default=0, help="optional port that assigns the first free channel")
    ap.add_argument("--channels", type=int, default=0, help="limit number of channels served")
    ap.add_argument("--ring-log2", type=int, default=21, help="log2 bytes per channel ring (21 = 2 MiB)")
    ap.add_argument("--nco-mhz", type=float, default=983.04, help="RFDC coarse NCO (centre of tuning range)")
    ap.add_argument("--invert-spectrum", action="store_true", help="flip spectrum if tones appear mirrored")
    ap.add_argument("--gain-offset-db", type=float, default=10.0,
                    help="digital gain added to the client's gain setting")
    ap.add_argument("--auto-gain-db", type=float, default=30.0, help="gain used when client selects auto gain")
    ap.add_argument("--no-clock-init", action="store_true", help="skip LMK/LMX programming")
    ap.add_argument("-v", "--verbose", action="store_true")
    args = ap.parse_args()

    logging.basicConfig(level=logging.DEBUG if args.verbose else logging.INFO,
                        format="%(asctime)s %(name)s %(levelname)s %(message)s")
    if args.backend == "pynq":
        from backends import PynqBackend
        backend = PynqBackend(args.bit, args.ring_log2, args.nco_mhz, not args.no_clock_init)
    else:
        from backends import SimBackend
        backend = SimBackend(8, args.ring_log2, args.nco_mhz)
    try:
        asyncio.run(main_async(args, backend))
    except KeyboardInterrupt:
        pass
    finally:
        backend.close()


if __name__ == "__main__":
    main()
