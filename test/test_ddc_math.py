#!/usr/bin/env python3
"""Check that the server's register maths (sw/server/ddc_math.py) agrees
with the DSP parameters and golden model used to verify the RTL."""
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "dsp"))
sys.path.insert(0, os.path.join(ROOT, "sw", "server"))
import ddc_math as D   # noqa: E402
import model as M      # noqa: E402
import params as P     # noqa: E402

assert D.FS_IQ == P.FS_IQ
assert D.FIXED_DECIM == P.FIXED_DECIM
assert D.CIC_N == P.CIC_N
assert (D.CIC_R_MIN, D.CIC_R_MAX) == (P.CIC_R_MIN, P.CIC_R_MAX)
assert D.GAIN_W == P.GAIN_W

for r in range(D.CIC_R_MIN, D.CIC_R_MAX + 1):
    assert D.cic_shift_for(r) == M.cic_shift_for(r), r
    # CIC register must hold the full growth
    assert P.S1_W + D.cic_shift_for(r) <= P.CIC_W, r
    for db in (0, 10, 30, 59.6):
        assert D.gain_regs(D.gain_db_to_linear(db), r) == M.gain_regs(D.gain_db_to_linear(db), r)
        g, gs = D.gain_regs(D.gain_db_to_linear(db), r)
        assert 1 <= g < (1 << D.GAIN_W) and 1 <= gs <= 63

for rate in (240e3, 1.024e6, 1.92e6, 2.048e6, 2.4e6, 2.56e6, 3.2e6):
    r, actual = D.cic_rate_for(rate)
    assert abs(actual - rate) < 1, (rate, actual)

print("ddc_math consistent with dsp/params.py and dsp/model.py: PASS")
