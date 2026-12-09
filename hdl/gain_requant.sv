// Digital gain and requantisation to rtl_tcp's unsigned 8-bit I/Q.
//   v = clamp( round( x * gain / 2^shift ), -127, 127 );  byte = v + 128
// conj=1 negates Q (spectral inversion). Output word is {Q[7:0], I[7:0]} so
// that little-endian memory holds I then Q, as rtl_tcp clients expect.
`default_nettype none
module gain_requant #(
    parameter int IN_W   = 24,
    parameter int GAIN_W = 18
) (
    input  wire                  clk,
    input  wire                  rst,
    input  wire [GAIN_W-1:0]     gain,
    input  wire [5:0]            shift,
    input  wire                  conj,
    input  wire                  in_valid,
    input  wire signed [IN_W-1:0] in_i,
    input  wire signed [IN_W-1:0] in_q,
    output logic                 out_valid,
    output logic [15:0]          out_data,
    output logic                 clipped
);
    localparam int PW = IN_W + GAIN_W + 1;

    logic [PW-1:0] rnd;
    always_ff @(posedge clk) rnd <= (shift == 0) ? '0 : (PW'(1) << (shift - 1));

    logic signed [PW-1:0] pi, pq, ri, rq, si, sq;
    logic v1, v2, v3;
    always_ff @(posedge clk) begin
        v1 <= rst ? 1'b0 : in_valid;
        v2 <= rst ? 1'b0 : v1;
        v3 <= rst ? 1'b0 : v2;
        pi <= in_i * $signed({1'b0, gain});
        pq <= in_q * $signed({1'b0, gain});
        ri <= pi + $signed(rnd);
        rq <= pq + $signed(rnd);
        si <= ri >>> shift;
        sq <= rq >>> shift;
    end

    function automatic logic [7:0] clamp8(input logic signed [PW-1:0] x, input logic neg);
        logic signed [8:0] c;
        c = (x > 127) ? 9'sd127 : (x < -127) ? -9'sd127 : 9'(x);
        if (neg) c = -c;
        return 8'(c) ^ 8'h80;   // + 128
    endfunction

    always_ff @(posedge clk) begin
        out_valid <= rst ? 1'b0 : v3;
        out_data  <= {clamp8(sq, conj), clamp8(si, 1'b0)};
        clipped   <= v3 && !rst && (si > 127 || si < -127 || sq > 127 || sq < -127);
    end
endmodule
`default_nettype wire
