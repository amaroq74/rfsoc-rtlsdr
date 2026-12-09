// Decimate-by-LANES FIR taking LANES samples per clock, producing one per beat.
//   y[n] = sat( round( sum_{k=0}^{TAPS-1} h[k] * x[LANES*n + LANES-1 - k] / 2^SHIFT ) )
// Real coefficients, applied identically to I and Q (two instances).
// Fully parallel: TAPS multipliers, pipelined adder tree. Latency 3 + log2(TAPS) + 1.
`default_nettype none
module poly_decim8 #(
    parameter int    LANES  = 8,
    parameter int    TAPS   = 32,
    parameter int    IN_W   = 18,
    parameter int    COEF_W = 18,
    parameter int    SHIFT  = 16,
    parameter int    OUT_W  = 20,
    parameter string COEF_FILE = "h1.mem"
) (
    input  wire                     clk,
    input  wire                     rst,
    input  wire                     in_valid,
    input  wire [LANES*IN_W-1:0]    in_x,
    output logic                    out_valid,
    output logic signed [OUT_W-1:0] out_y
);
    localparam int BEATS = TAPS / LANES;
    localparam int PW    = IN_W + COEF_W;
    localparam int LV    = $clog2(TAPS);
    localparam int AW    = PW + LV;

    logic [COEF_W-1:0] coef_raw [0:TAPS-1];
    initial $readmemh(COEF_FILE, coef_raw);

    // History: hist[0] = newest sample. Updated once per valid beat.
    logic signed [IN_W-1:0] hist [TAPS];
    logic vh;
    always_ff @(posedge clk) begin
        if (rst) begin
            for (int k = 0; k < TAPS; k++) hist[k] <= '0;
            vh <= 1'b0;
        end else begin
            vh <= in_valid;
            if (in_valid) begin
                for (int k = 0; k < TAPS - LANES; k++) hist[k + LANES] <= hist[k];
                for (int l = 0; l < LANES; l++)
                    hist[LANES - 1 - l] <= in_x[l*IN_W +: IN_W];
            end
        end
    end

    // Multiply (2 stages for DSP pipelining)
    logic signed [PW-1:0] p0 [TAPS], p1 [TAPS];
    logic vp0, vp1;
    always_ff @(posedge clk) begin
        vp0 <= rst ? 1'b0 : vh;
        vp1 <= rst ? 1'b0 : vp0;
        for (int k = 0; k < TAPS; k++) begin
            p0[k] <= hist[k] * $signed(coef_raw[k]);
            p1[k] <= p0[k];
        end
    end

    // Pipelined binary adder tree: level lv holds TAPS>>(lv+1) partial sums
    for (genvar lv = 0; lv < LV; lv++) begin : g_tree
        localparam int N = TAPS >> (lv + 1);
        logic signed [AW-1:0] row [N];
        logic v;
        if (lv == 0) begin : g_first
            always_ff @(posedge clk) begin
                v <= rst ? 1'b0 : vp1;
                for (int k = 0; k < N; k++)
                    row[k] <= AW'(p1[2*k]) + AW'(p1[2*k+1]);
            end
        end else begin : g_next
            always_ff @(posedge clk) begin
                v <= rst ? 1'b0 : g_tree[lv-1].v;
                for (int k = 0; k < N; k++)
                    row[k] <= g_tree[lv-1].row[2*k] + g_tree[lv-1].row[2*k+1];
            end
        end
    end

    // Round, shift, saturate
    localparam logic signed [AW-1:0] RND = AW'(1) <<< (SHIFT - 1);
    localparam logic signed [AW-1:0] MAXV = (AW'(1) <<< (OUT_W - 1)) - 1;
    localparam logic signed [AW-1:0] MINV = -(AW'(1) <<< (OUT_W - 1));
    logic signed [AW-1:0] sh;
    always_comb sh = (g_tree[LV-1].row[0] + RND) >>> SHIFT;
    always_ff @(posedge clk) begin
        out_valid <= rst ? 1'b0 : g_tree[LV-1].v;
        out_y <= (sh > MAXV) ? OUT_W'(MAXV) : (sh < MINV) ? OUT_W'(MINV) : OUT_W'(sh);
    end
endmodule
`default_nettype wire
