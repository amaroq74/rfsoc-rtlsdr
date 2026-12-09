"""Register calculations for one DDC channel. Mirrors dsp/params.py and
dsp/model.py (test/test_ddc_math.py checks they agree). Kept standalone so
sw/server/ can be copied to the board on its own."""
import math

FS_IQ = 4.9152e9 / 2          # complex rate into the PL
FIXED_DECIM = 16               # /8 polyphase * /2 compensation FIR
CIC_N = 5
CIC_R_MIN, CIC_R_MAX = 40, 1023
GAIN_W = 18

# R820T gain table in tenths of a dB, as reported by librtlsdr
R820T_GAINS = [0, 9, 14, 27, 37, 77, 87, 125, 144, 157, 166, 197, 207, 229, 254,
               280, 297, 328, 338, 364, 372, 386, 402, 421, 434, 439, 445, 480, 496]

# Digital gain reference: 0 dB maps a full-scale ADC sine (which reaches
# 2^15 at the stage-1 output) to the full 8-bit range.
K0 = 127.0 / 32768.0


def cic_rate_for(sample_rate):
    """Nearest supported CIC rate R and the resulting actual output rate."""
    r = round(FS_IQ / FIXED_DECIM / sample_rate)
    r = max(CIC_R_MIN, min(CIC_R_MAX, r))
    return r, FS_IQ / FIXED_DECIM / r


def cic_shift_for(r):
    return int(math.ceil(CIC_N * math.log2(r)))


def phase_inc_for(offset_hz):
    return int(round(offset_hz / FS_IQ * 2 ** 32)) & 0xFFFFFFFF


def gain_regs(linear, r):
    """(gain, gain_shift) for an end-to-end gain of `linear` from the
    stage-1 output to the 8-bit output, compensating the CIC residue."""
    s = cic_shift_for(r)
    m = linear / (r ** CIC_N / 2 ** s)
    gs = 16 - int(math.floor(math.log2(m)))
    gs = max(1, min(63, gs))
    g = int(round(m * 2 ** gs))
    g = max(1, min((1 << GAIN_W) - 1, g))
    return g, gs


def gain_db_to_linear(db):
    return K0 * 10 ** (db / 20.0)


def tuning_range(rfdc_nco_hz, sample_rate):
    """Usable RF range: the RFDC decimation filter passes +-0.4*FS_IQ."""
    half = 0.4 * FS_IQ - sample_rate / 2
    return rfdc_nco_hz - half, rfdc_nco_hz + half
