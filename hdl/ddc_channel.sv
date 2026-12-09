// One virtual RTL-SDR channel:
//   NCO/mixer (8 lanes) -> decimate-by-8 FIR -> CIC (/R) -> comp FIR (/2) -> gain -> 8-bit I/Q
// Total decimation = 16*R from 2.4576 GSPS. Held in reset while disabled.
`default_nettype none
module ddc_channel #(
    parameter int    LANES = 8,
    parameter string MEM_DIR = ""
) (
    input  wire                    clk,
    input  wire                    rst,
    // configuration (from regs, quasi-static)
    input  wire                    enable,
    input  wire [31:0]             phase_inc,
    input  wire [9:0]              cic_rate,
    input  wire [5:0]              cic_shift,
    input  wire [17:0]             gain,
    input  wire [5:0]              gain_shift,
    input  wire                    conj,
    // RFDC I/Q, LANES x 16-bit each
    input  wire                    in_valid,
    input  wire [LANES*16-1:0]     in_i,
    input  wire [LANES*16-1:0]     in_q,
    // output: {Q8, I8} unsigned
    output logic                   out_valid,
    output logic [15:0]            out_data,
    output logic                   clipped,
    output logic                   overrun
);
    logic crst;
    always_ff @(posedge clk) crst <= rst | ~enable;

    logic               mv;
    logic [LANES*18-1:0] mi, mq;
    nco_mixer #(.LANES(LANES), .IN_W(16), .OUT_W(18), .LUT_FILE({MEM_DIR, "nco_lut.mem"})) u_mix (
        .clk, .rst(crst), .phase_inc, .in_valid, .in_i, .in_q,
        .out_valid(mv), .out_i(mi), .out_q(mq));

    logic s1v_i, s1v_q;
    logic signed [19:0] s1i, s1q;
    poly_decim8 #(.LANES(LANES), .TAPS(32), .IN_W(18), .SHIFT(16), .OUT_W(20),
                  .COEF_FILE({MEM_DIR, "h1.mem"})) u_s1i (
        .clk, .rst(crst), .in_valid(mv), .in_x(mi), .out_valid(s1v_i), .out_y(s1i));
    poly_decim8 #(.LANES(LANES), .TAPS(32), .IN_W(18), .SHIFT(16), .OUT_W(20),
                  .COEF_FILE({MEM_DIR, "h1.mem"})) u_s1q (
        .clk, .rst(crst), .in_valid(mv), .in_x(mq), .out_valid(s1v_q), .out_y(s1q));

    logic cv_i, cv_q;
    logic signed [23:0] ci, cq;
    cic_decim #(.N(5), .IN_W(20), .W(72), .OUT_W(24), .RW(10)) u_cic_i (
        .clk, .rst(crst), .rate(cic_rate), .shift(cic_shift),
        .in_valid(s1v_i), .in_x(s1i), .out_valid(cv_i), .out_y(ci));
    cic_decim #(.N(5), .IN_W(20), .W(72), .OUT_W(24), .RW(10)) u_cic_q (
        .clk, .rst(crst), .rate(cic_rate), .shift(cic_shift),
        .in_valid(s1v_q), .in_x(s1q), .out_valid(cv_q), .out_y(cq));

    logic fv;
    logic signed [23:0] fi, fq;
    comp_fir_decim2 #(.TAPS(64), .IN_W(24), .SHIFT(17), .OUT_W(24),
                      .COEF_FILE({MEM_DIR, "g2.mem"})) u_s3 (
        .clk, .rst(crst), .in_valid(cv_i), .in_i(ci), .in_q(cq),
        .out_valid(fv), .out_i(fi), .out_q(fq), .overrun);

    gain_requant #(.IN_W(24), .GAIN_W(18)) u_gain (
        .clk, .rst(crst), .gain, .shift(gain_shift), .conj,
        .in_valid(fv), .in_i(fi), .in_q(fq),
        .out_valid, .out_data, .clipped);

    // I and Q paths are identical and run in lockstep; cv_q / s1v_q are unused.
    wire unused = &{1'b0, s1v_q, cv_q};
endmodule
`default_nettype wire
