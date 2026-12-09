// 8-lane NCO + complex mixer.
// Shifts the input down by phase_inc/2^32 * Fs:  out = in * exp(-j*phase)
//   mi = round((I*cos + Q*sin) / 2^15),  mq = round((Q*cos - I*sin) / 2^15)
// Lane 0 is the earliest sample in each beat. Latency: 6 clocks.
`default_nettype none
module nco_mixer #(
    parameter int    LANES    = 8,
    parameter int    IN_W     = 16,
    parameter int    OUT_W    = 18,
    parameter string LUT_FILE = "nco_lut.mem"
) (
    input  wire                     clk,
    input  wire                     rst,
    input  wire [31:0]              phase_inc,
    input  wire                     in_valid,
    input  wire [LANES*IN_W-1:0]    in_i,
    input  wire [LANES*IN_W-1:0]    in_q,
    output logic                    out_valid,
    output logic [LANES*OUT_W-1:0]  out_i,
    output logic [LANES*OUT_W-1:0]  out_q
);
    localparam int AW = 12;

    // Per-lane phase offsets k*phase_inc (quasi-static, registered)
    logic [31:0] lane_off [LANES];
    logic [31:0] step;
    always_ff @(posedge clk) begin
        step <= phase_inc * LANES;
        for (int k = 0; k < LANES; k++) lane_off[k] <= phase_inc * k;
    end

    // Stage 0: phase accumulator (phase of lane 0 of the current beat)
    logic [31:0] acc;
    logic [AW-1:0] addr [LANES];
    logic          v1;
    logic signed [IN_W-1:0] i1 [LANES], q1 [LANES];
    always_ff @(posedge clk) begin
        if (rst) begin
            acc <= '0;
            v1  <= 1'b0;
        end else begin
            v1 <= in_valid;
            if (in_valid) acc <= acc + step;
        end
        for (int k = 0; k < LANES; k++) begin
            addr[k] <= AW'(32'(acc + lane_off[k]) >> (32 - AW));
            i1[k]   <= in_i[k*IN_W +: IN_W];
            q1[k]   <= in_q[k*IN_W +: IN_W];
        end
    end

    // Stage 1: ROM lookup (one ROM per lane, infers BRAM)
    logic signed [15:0] c2 [LANES], s2 [LANES];
    logic signed [IN_W-1:0] i2 [LANES], q2 [LANES];
    logic v2;
    for (genvar k = 0; k < LANES; k++) begin : g_rom
        logic [31:0] rom [0:(1<<AW)-1];
        initial $readmemh(LUT_FILE, rom);
        logic [31:0] rd;
        always_ff @(posedge clk) rd <= rom[addr[k]];
        assign c2[k] = rd[15:0];
        assign s2[k] = rd[31:16];
    end
    always_ff @(posedge clk) begin
        v2 <= rst ? 1'b0 : v1;
        for (int k = 0; k < LANES; k++) begin
            i2[k] <= i1[k];
            q2[k] <= q1[k];
        end
    end

    // Stage 2-3: products (two register stages for DSP48 pipelining)
    logic signed [IN_W+15:0] p_ic [LANES], p_qs [LANES], p_qc [LANES], p_is [LANES];
    logic signed [IN_W+15:0] r_ic [LANES], r_qs [LANES], r_qc [LANES], r_is [LANES];
    logic v3, v4;
    always_ff @(posedge clk) begin
        v3 <= rst ? 1'b0 : v2;
        v4 <= rst ? 1'b0 : v3;
        for (int k = 0; k < LANES; k++) begin
            p_ic[k] <= i2[k] * c2[k];
            p_qs[k] <= q2[k] * s2[k];
            p_qc[k] <= q2[k] * c2[k];
            p_is[k] <= i2[k] * s2[k];
            r_ic[k] <= p_ic[k];
            r_qs[k] <= p_qs[k];
            r_qc[k] <= p_qc[k];
            r_is[k] <= p_is[k];
        end
    end

    // Stage 4: sum, round, shift
    localparam int SW = IN_W + 17;
    always_ff @(posedge clk) begin
        out_valid <= rst ? 1'b0 : v4;
        for (int k = 0; k < LANES; k++) begin
            logic signed [SW-1:0] si, sq;
            si = SW'(r_ic[k]) + SW'(r_qs[k]) + SW'(1 << 14);
            sq = SW'(r_qc[k]) - SW'(r_is[k]) + SW'(1 << 14);
            out_i[k*OUT_W +: OUT_W] <= OUT_W'(si >>> 15);
            out_q[k*OUT_W +: OUT_W] <= OUT_W'(sq >>> 15);
        end
    end
endmodule
`default_nettype wire
