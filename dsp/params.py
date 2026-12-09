"""Shared fixed-point parameters for the RFSoC virtual RTL-SDR channelizer.

Every number here must match the RTL (hdl/rtlsdr_pkg.sv) and the C daemon
(sw/rtltcpd/ddc_math.h). Change them in all three places together.
"""

# Clocking / rates
ADC_FS = 4.9152e9          # RF-ADC sample rate (real)
RFDC_DECIM = 2             # RFDC on-chip decimation (real -> complex I/Q)
FS_IQ = ADC_FS / RFDC_DECIM  # 2.4576 GSPS complex into the PL
LANES = 8                  # complex samples per AXIS beat
FABRIC_CLK = FS_IQ / LANES   # 307.2 MHz
RFDC_NCO_HZ = 983.04e6     # RFDC coarse mixer centre (see README, "Tuning range")

# Stage widths
IN_W = 16        # RFDC sample width
LUT_ADDR_W = 12  # NCO phase bits used for the sin/cos table
LUT_W = 16       # sin/cos amplitude width (signed, peak 32767)
MIX_W = 18       # mixer output width
MIX_SHIFT = 15

# Stage 1: polyphase decimate-by-8 FIR
H1_TAPS = 32
COEF_W = 18
S1_SHIFT = 16    # DC gain of h1 is 2**17, so stage 1 has gain x2
S1_W = 20

# Stage 2: CIC
CIC_N = 5
CIC_W = 72
CIC_OUT_W = 24
CIC_R_MIN = 40   # limited by serial compensation FIR (needs < 2R clocks)
CIC_R_MAX = 1023

# Stage 3: compensation FIR, decimate by 2
G2_TAPS = 64
S3_SHIFT = 17    # DC gain of g2 is 2**17 -> unity
S3_W = 24

# Stage 4: gain + requantize to 8 bits
GAIN_W = 18

FIXED_DECIM = LANES * 2   # total decimation = 16 * R
