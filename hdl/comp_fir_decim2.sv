// Serial decimate-by-2 FIR for I and Q (one MAC each).
//   y[m] = sat( round( sum_{k=0}^{TAPS-1} g[k] * u[2m+1-k] / 2^SHIFT ) )
// An output computation starts on every odd input sample and takes TAPS+5
// clocks, so inputs must be at least (TAPS+5)/2 clocks apart (CIC R >= 40).
`default_nettype none
module comp_fir_decim2 #(
    parameter int    TAPS   = 64,
    parameter int    IN_W   = 24,
    parameter int    COEF_W = 18,
    parameter int    SHIFT  = 17,
    parameter int    OUT_W  = 24,
    parameter string COEF_FILE = "g2.mem"
) (
    input  wire                     clk,
    input  wire                     rst,
    input  wire                     in_valid,
    input  wire signed [IN_W-1:0]   in_i,
    input  wire signed [IN_W-1:0]   in_q,
    output logic                    out_valid,
    output logic signed [OUT_W-1:0] out_i,
    output logic signed [OUT_W-1:0] out_q,
    output logic                    overrun    // a start arrived while busy
);
    localparam int DEPTH = 2 * TAPS;
    localparam int AW    = $clog2(DEPTH);
    localparam int KW    = $clog2(TAPS);
    localparam int PW    = IN_W + COEF_W;
    localparam int ACCW  = PW + KW + 1;

    logic [COEF_W-1:0] coef [0:TAPS-1];
    initial $readmemh(COEF_FILE, coef);

    // Sample buffer (BRAM/LUTRAM), written at the input rate
    logic [2*IN_W-1:0] buf_mem [0:DEPTH-1];
    logic [AW-1:0] wp, base;
    logic          odd;
    logic          busy;
    logic [KW:0]   k;          // tap counter
    logic [KW:0]   nsamp;      // samples since reset, saturating at TAPS
    logic [KW:0]   avail;      // valid history length for this output

    always_ff @(posedge clk) begin
        if (in_valid) buf_mem[wp] <= {in_i, in_q};
    end

    always_ff @(posedge clk) begin
        if (rst) begin
            wp      <= '0;
            nsamp   <= '0;
            odd     <= 1'b0;
            busy    <= 1'b0;
            k       <= '0;
            overrun <= 1'b0;
        end else begin
            overrun <= 1'b0;
            if (in_valid) begin
                wp  <= wp + 1'b1;
                odd <= ~odd;
                if (nsamp != TAPS) nsamp <= nsamp + 1'b1;
                if (odd) begin
                    if (busy) overrun <= 1'b1;
                    base  <= wp;
                    avail <= (nsamp == TAPS) ? (KW+1)'(TAPS) : nsamp + 1'b1;
                    busy <= 1'b1;
                    k    <= '0;
                end
            end
            if (busy && !(in_valid && odd)) begin
                if (k == TAPS - 1) busy <= 1'b0;
                k <= k + 1'b1;
            end
        end
    end

    // MAC pipeline: addr -> read -> multiply -> accumulate
    logic [AW-1:0]     rd_addr;
    logic [KW-1:0]     rd_k;
    logic              a_v, a_first, a_last, a_zero, b_zero;
    logic [2*IN_W-1:0] rd_data;
    logic signed [COEF_W-1:0] rd_coef;
    logic              b_v, b_first, b_last;
    always_ff @(posedge clk) begin
        // stage A: issue read of u[base - k]
        a_v     <= busy && !rst;
        a_first <= (k == 0);
        a_last  <= (k == TAPS - 1);
        a_zero  <= (k >= avail);   // before start of stream: treat as 0
        rd_addr <= base - AW'(k);
        rd_k    <= k[KW-1:0];
        // stage B: data + coefficient available
        rd_data <= buf_mem[rd_addr];
        rd_coef <= $signed(coef[rd_k]);
        b_v     <= a_v && !rst;
        b_first <= a_first;
        b_last  <= a_last;
        b_zero  <= a_zero;
    end

    localparam logic signed [COEF_W-1:0] ZC = '0;
    logic signed [PW-1:0]   pi, pq;
    logic                   c_v, c_first, c_last;
    logic signed [ACCW-1:0] acc_i, acc_q;
    logic                   d_v;
    always_ff @(posedge clk) begin
        // stage C: multiply
        // (keep both ?: arms signed: an unsigned '0 would make the multiply unsigned)
        pi      <= $signed(rd_data[2*IN_W-1:IN_W]) * (b_zero ? ZC : rd_coef);
        pq      <= $signed(rd_data[IN_W-1:0]) * (b_zero ? ZC : rd_coef);
        c_v     <= b_v && !rst;
        c_first <= b_first;
        c_last  <= b_last;
        // stage D: accumulate
        d_v <= 1'b0;
        if (c_v && !rst) begin
            acc_i <= (c_first ? '0 : acc_i) + ACCW'(pi);
            acc_q <= (c_first ? '0 : acc_q) + ACCW'(pq);
            d_v   <= c_last;
        end
    end

    // Round, shift, saturate
    localparam logic signed [ACCW-1:0] RND  = ACCW'(1) <<< (SHIFT - 1);
    localparam logic signed [ACCW-1:0] MAXV = (ACCW'(1) <<< (OUT_W - 1)) - 1;
    localparam logic signed [ACCW-1:0] MINV = -(ACCW'(1) <<< (OUT_W - 1));
    logic signed [ACCW-1:0] si, sq;
    always_comb begin
        si = (acc_i + RND) >>> SHIFT;
        sq = (acc_q + RND) >>> SHIFT;
    end
    always_ff @(posedge clk) begin
        out_valid <= d_v && !rst;
        out_i <= (si > MAXV) ? OUT_W'(MAXV) : (si < MINV) ? OUT_W'(MINV) : OUT_W'(si);
        out_q <= (sq > MAXV) ? OUT_W'(MAXV) : (sq < MINV) ? OUT_W'(MINV) : OUT_W'(sq);
    end
endmodule
`default_nettype wire
