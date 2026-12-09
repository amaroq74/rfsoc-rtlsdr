"""Hardware backends for the rtl_tcp server.

PynqBackend  runs on the RFSoC 4x2: loads the overlay, brings up the RF
             clocks and the RF-ADC, allocates the DDR ring buffers and drives
             the channelizer registers.
SimBackend   runs anywhere (no FPGA): synthesises a few test signals per
             channel at the configured frequency/rate so the server and your
             SDR applications can be tested on a PC.

Both expose the same small interface used by rtlsdr_server.py.
"""
import logging
import threading
import time

import numpy as np

import ddc_math as D

log = logging.getLogger("backend")

# Register map (hdl/rtlsdr_regs.sv)
REG_ID, REG_VERSION, REG_CTRL, REG_NUM_CH = 0x000, 0x004, 0x008, 0x00C
REG_RING_BASE_L, REG_RING_BASE_H, REG_RING_LOG2, REG_AXI_ERR = 0x010, 0x014, 0x018, 0x01C
CH_BASE, CH_STRIDE = 0x100, 0x40
CH_CTRL, CH_PINC, CH_CIC_R, CH_CIC_SHIFT = 0x00, 0x04, 0x08, 0x0C
CH_GAIN, CH_GAIN_SHIFT, CH_BYTES, CH_CLIP, CH_DROP, CH_OVERRUN = 0x10, 0x14, 0x18, 0x1C, 0x20, 0x24
ID_MAGIC = 0x52544C53


def detect_adc(ol):
    """Find which front-panel ADC the loaded overlay was built for, from the
    RF data converter's parameters in the .hwh."""
    params = ol.ip_dict["rfdc"].get("parameters", {})
    slices = {"A": "22", "B": "20", "C": "02", "D": "00"}
    found = [n for n, sl in slices.items()
             if str(params.get(f"C_ADC_Slice{sl}_Enable", "")).lower() == "true"]
    if len(found) != 1:
        raise RuntimeError(f"expected exactly one enabled ADC in the overlay, found {found or 'none'}")
    return found[0], PynqBackend.ADC_MAP[found[0]]


class ChannelRegs:
    """Register values for one channel, computed by the server."""

    def __init__(self, phase_inc=0, cic_rate=64, gain=1 << 16, gain_shift=16, conj=False):
        self.phase_inc = phase_inc
        self.cic_rate = cic_rate
        self.cic_shift = D.cic_shift_for(cic_rate)
        self.gain = gain
        self.gain_shift = gain_shift
        self.conj = conj


class PynqBackend:
    """Real hardware via PYNQ."""

    # (tile index, block) for each 4x2 front-panel input, from the schematic.
    ADC_MAP = {"A": (2, 1), "B": (2, 0), "C": (0, 1), "D": (0, 0)}

    def __init__(self, bitfile, ring_log2=21, nco_mhz=983.04, init_clocks=True, adc_atten_db=None):
        import pynq
        import xrfclk
        import xrfdc

        self.ring_log2 = ring_log2
        self.ring_size = 1 << ring_log2
        self.nco_hz = nco_mhz * 1e6

        # Same order as the PYNQ base overlay, which gets the sample clock
        # right on this board: load the bitstream, then program the LMK/LMX,
        # then re-run the ADC tile's PLL configuration so it locks to the
        # 491.52 MHz reference. Programming the clocks before the download
        # coincided with a tuning error of a few hundred kHz that changed on
        # every start; the base overlay's order is known to work on this board.
        log.info("loading overlay %s", bitfile)
        self.ol = pynq.Overlay(bitfile)

        self.adc_name, (self.ADC_TILE, self.ADC_BLOCK) = detect_adc(self.ol)
        log.info("overlay uses ADC %s (tile index %d, block %d)", self.adc_name, self.ADC_TILE, self.ADC_BLOCK)
        tile = self.ol.rfdc.adc_tiles[self.ADC_TILE]
        blk = tile.blocks[self.ADC_BLOCK]

        if init_clocks:
            log.info("programming LMK/LMX (245.76 / 491.52 MHz)")
            xrfclk.set_ref_clks(lmk_freq=245.76, lmx_freq=491.52)
            time.sleep(0.5)
        try:
            tile.DynamicPLLConfig(1, 491.52, 4915.2)   # internal PLL, 491.52 MHz ref, 4.9152 GSPS
            time.sleep(0.6)
        except Exception as e:                         # pragma: no cover
            log.warning("tile DynamicPLLConfig: %s", e)
            try:
                tile.StartUp()
            except Exception as e2:
                log.warning("tile StartUp: %s", e2)
        lock = tile.PLLLockStatus
        log.info("ADC tile %d PLL lock status %s (2 = locked)", self.ADC_TILE, lock)
        if lock != 2:
            log.error("RF-ADC PLL not locked: check the LMK/LMX clock setup")
        blk.NyquistZone = 1
        # Negative frequency brings +nco_mhz to DC for a 1st-Nyquist-zone ADC
        # (same convention as the PYNQ rfsystem examples).
        blk.MixerSettings = {
            "CoarseMixFreq": xrfdc.COARSE_MIX_BYPASS,
            "EventSource": xrfdc.EVNT_SRC_TILE,
            "FineMixerScale": xrfdc.MIXER_SCALE_1P0,
            "Freq": -nco_mhz,
            "MixerMode": xrfdc.MIXER_MODE_R2C,
            "MixerType": xrfdc.MIXER_TYPE_FINE,
            "PhaseOffset": 0.0,
        }
        blk.UpdateEvent(xrfdc.EVENT_MIXER)
        self._blk = blk
        if adc_atten_db is not None:
            self.set_adc_attenuation(adc_atten_db)
        try:
            log.info("RF-ADC attenuator (DSA): %.1f dB", blk.DSA["Attenuation"])
        except Exception as e:                       # pragma: no cover
            log.warning("could not read RF-ADC DSA: %s", e)
        tile.SetupFIFO(True)

        ip = self.ol.ip_dict["rtlsdr"]
        self.mmio = pynq.MMIO(ip["phys_addr"], 0x1000)
        ident = self.mmio.read(REG_ID)
        if ident != ID_MAGIC:
            raise RuntimeError(f"rtlsdr core not found (ID {ident:#x})")
        self.nch = self.mmio.read(REG_NUM_CH)
        log.info("rtlsdr core v%#x, %d channels", self.mmio.read(REG_VERSION), self.nch)

        # One physically contiguous buffer holds all rings. Default PYNQ
        # buffers are non-cacheable, so the CPU sees the PL's writes directly.
        self.buf = pynq.allocate(shape=(self.nch << ring_log2,), dtype=np.uint8)
        self._cacheable = bool(getattr(self.buf, "cacheable", False))
        self._partial_sync = None
        if self._cacheable:
            try:
                import pyxrt
                self._partial_sync = pyxrt.xclBOSyncDirection.XCL_BO_SYNC_BO_FROM_DEVICE
                log.info("ring buffer may be cached; invalidating only the bytes read")
            except Exception:
                log.warning("ring buffer may be cached; invalidating the whole buffer per read (slower)")
        pa = self.buf.physical_address
        log.info("ring buffers at %#x, %d KiB per channel", pa, self.ring_size // 1024)

        self.mmio.write(REG_CTRL, 0)
        self.mmio.write(REG_RING_BASE_L, pa & 0xFFFFFFFF)
        self.mmio.write(REG_RING_BASE_H, pa >> 32)
        self.mmio.write(REG_RING_LOG2, ring_log2)
        for ch in range(self.nch):
            self.mmio.write(CH_BASE + CH_STRIDE * ch + CH_CTRL, 0)
        self.mmio.write(REG_CTRL, 1)

    def set_adc_attenuation(self, db):
        """RF-ADC input attenuator (Gen 3 DSA): 0 to 27 dB, attenuation only.
        DisableRTS=1 so the (unused) real-time DSA pins can't override it."""
        db = max(0.0, min(27.0, float(db)))
        self._blk.DSA = {"DisableRTS": 1, "Attenuation": db}
        log.info("RF-ADC attenuator set to %.1f dB", db)

    def _ch(self, ch, reg):
        return CH_BASE + CH_STRIDE * ch + reg

    def configure(self, ch, regs, restart):
        """Apply register values. restart=True resets the channel's filters
        (needed after a sample-rate change); otherwise the update is live."""
        m = self.mmio
        if restart:
            m.write(self._ch(ch, CH_CTRL), 0)
        m.write(self._ch(ch, CH_PINC), regs.phase_inc)
        m.write(self._ch(ch, CH_CIC_R), regs.cic_rate)
        m.write(self._ch(ch, CH_CIC_SHIFT), regs.cic_shift)
        m.write(self._ch(ch, CH_GAIN), regs.gain)
        m.write(self._ch(ch, CH_GAIN_SHIFT), regs.gain_shift)
        m.write(self._ch(ch, CH_CTRL), 1 | (2 if regs.conj else 0))

    def disable(self, ch):
        self.mmio.write(self._ch(ch, CH_CTRL), 0)

    def byte_count(self, ch):
        return self.mmio.read(self._ch(ch, CH_BYTES))

    def read(self, ch, pos, n):
        """Bytes [pos, pos+n) of channel ch's ring (pos already reduced mod size,
        pos+n <= size)."""
        base = ch << self.ring_log2
        if self._cacheable:
            if self._partial_sync is not None:
                try:
                    self.buf.bo.sync(self._partial_sync, n, base + pos)
                except Exception as e:
                    log.warning("partial cache invalidate failed (%s); using whole-buffer invalidate", e)
                    self._partial_sync = None
                    self.buf.invalidate()
            else:
                self.buf.invalidate()
        return memoryview(self.buf)[base + pos:base + pos + n]

    def stats(self, ch):
        r = self.mmio.read
        return {"clip": r(self._ch(ch, CH_CLIP)), "drop": r(self._ch(ch, CH_DROP)),
                "overrun": r(self._ch(ch, CH_OVERRUN)), "axi_err": r(REG_AXI_ERR)}

    def close(self):
        self.mmio.write(REG_CTRL, 0)
        self.buf.freebuffer()


class SimBackend:
    """Software stand-in for the FPGA. A background thread writes 8-bit I/Q
    into per-channel rings in real time. The simulated antenna sees:
      - a tone at each of SIM_TONES (Hz, dBFS)
      - an FM-modulated carrier at 100.1 MHz
      - white noise at about -86 dBFS in 2.4 MHz (similar to the real ADC)
    """

    SIM_TONES = [(100.3e6, -60.0), (433.92e6, -50.0), (1090.0e6, -70.0), (144.39e6, -65.0)]

    def __init__(self, nch=8, ring_log2=21, nco_mhz=983.04):
        self.nch = nch
        self.ring_log2 = ring_log2
        self.ring_size = 1 << ring_log2
        self.nco_hz = nco_mhz * 1e6
        self.rings = np.zeros((nch, self.ring_size), dtype=np.uint8)
        self.counts = [0] * nch
        self.regs = [None] * nch
        self.phase = [0.0] * nch
        self.t = [0] * nch
        self.lock = threading.Lock()
        rng = np.random.default_rng()
        self.noise = ((rng.standard_normal(1 << 20) + 1j * rng.standard_normal(1 << 20))
                      / np.sqrt(2)).astype(np.complex64)
        self.noise_pos = 0
        self.stop = False
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def configure(self, ch, regs, restart):
        with self.lock:
            self.regs[ch] = regs

    def disable(self, ch):
        with self.lock:
            self.regs[ch] = None

    def byte_count(self, ch):
        return self.counts[ch] & 0xFFFFFFFF

    def read(self, ch, pos, n):
        return memoryview(self.rings[ch])[pos:pos + n]

    def stats(self, ch):
        return {"clip": 0, "drop": 0, "overrun": 0, "axi_err": 0}

    def close(self):
        self.stop = True

    def _synth(self, ch, regs, n):
        fs = D.FS_IQ / D.FIXED_DECIM / regs.cic_rate
        pinc = regs.phase_inc - (1 << 32) if regs.phase_inc >= 1 << 31 else regs.phase_inc
        if getattr(regs, "neg_offset", regs.conj):
            pinc = -pinc
        f_tuned = self.nco_hz + pinc / 2 ** 32 * D.FS_IQ
        t = ((self.t[ch] + np.arange(n)) / fs)
        z = np.zeros(n, dtype=np.complex64)
        for f, dbfs in self.SIM_TONES:
            off = f - f_tuned
            if abs(off) < 0.4 * fs:
                z += 10 ** (dbfs / 20) * np.exp(2j * np.pi * off * t)
        off = 100.1e6 - f_tuned
        if abs(off) < 0.5 * fs:
            dev = 75e3 / 1e3 * np.sin(2 * np.pi * 1e3 * t)       # 1 kHz tone, 75 kHz deviation
            z += 10 ** (-55 / 20) * np.exp(1j * (2 * np.pi * off * t + dev))
        nsd = 10 ** (-86 / 20) * np.sqrt(fs / 2.4e6) / np.sqrt(2)
        k = self.noise_pos % (len(self.noise) - n)
        self.noise_pos = k + 7919 * n                               # cheap pseudo-random reuse
        z += nsd * np.sqrt(2) * self.noise[k:k + n]
        # same gain law as the hardware: full scale (1.0) * linear -> counts
        lin = regs.gain / 2 ** regs.gain_shift * (regs.cic_rate ** D.CIC_N / 2 ** regs.cic_shift)
        z *= lin * 32768.0
        if regs.conj:
            z = np.conj(z)
        i = np.clip(np.round(z.real), -127, 127).astype(np.int16) + 128
        q = np.clip(np.round(z.imag), -127, 127).astype(np.int16) + 128
        out = np.empty(2 * n, dtype=np.uint8)
        out[0::2] = i
        out[1::2] = q
        self.t[ch] += n
        return out

    def _run(self):
        last = time.monotonic()
        acc = [0.0] * self.nch
        while not self.stop:
            time.sleep(0.01)
            now = time.monotonic()
            dt, last = now - last, now
            with self.lock:
                regs = list(self.regs)
            for ch, r in enumerate(regs):
                if r is None:
                    continue
                fs = D.FS_IQ / D.FIXED_DECIM / r.cic_rate
                acc[ch] = min(acc[ch] + fs * dt, 0.05 * fs)   # fall behind -> drop, like HW
                n = int(acc[ch]) // 128 * 128        # whole 256-byte bursts, like the HW
                if n == 0:
                    continue
                acc[ch] -= n
                data = self._synth(ch, r, n)
                pos = self.counts[ch] % self.ring_size
                k = min(len(data), self.ring_size - pos)
                self.rings[ch, pos:pos + k] = data[:k]
                self.rings[ch, :len(data) - k] = data[k:]
                self.counts[ch] += len(data)
