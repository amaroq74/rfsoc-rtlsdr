// N-stage CIC decimator, M=1, runtime-programmable rate R and output shift.
// Integrators run at the input rate (one sample per clock max), combs at the
// decimated rate. Arithmetic wraps modulo 2^W (Hogenauer), so W must be
// >= IN_W + N*log2(Rmax).  out = sat( round( comb_out / 2^shift ) ).
`default_nettype none
module cic_decim #(
    parameter int N     = 5,
    parameter int IN_W  = 20,
    parameter int W     = 72,
    parameter int OUT_W = 24,
    parameter int RW    = 10
) (
    input  wire                     clk,
    input  wire                     rst,
    input  wire [RW-1:0]            rate,      // R
    input  wire [5:0]               shift,
    input  wire                     in_valid,
    input  wire signed [IN_W-1:0]   in_x,
    output logic                    out_valid,
    output logic signed [OUT_W-1:0] out_y
);
    // ---------------- integrators ----------------
    logic [W-1:0] integ [N];
    logic         iv [N];
    always_ff @(posedge clk) begin
        if (rst) begin
            for (int k = 0; k < N; k++) begin
                integ[k] <= '0;
                iv[k]    <= 1'b0;
            end
        end else begin
            iv[0] <= in_valid;
            if (in_valid) integ[0] <= integ[0] + W'(in_x);
            for (int k = 1; k < N; k++) begin
                iv[k] <= iv[k-1];
                if (iv[k-1]) integ[k] <= integ[k] + integ[k-1];
            end
        end
    end

    // ---------------- decimate ----------------
    logic [RW-1:0] cnt;
    logic [W-1:0]  dz;
    logic          dv;
    always_ff @(posedge clk) begin
        if (rst) begin
            cnt <= '0;
            dv  <= 1'b0;
        end else begin
            dv <= 1'b0;
            if (iv[N-1]) begin
                if (cnt == rate - 1) begin
                    cnt <= '0;
                    dv  <= 1'b1;
                    dz  <= integ[N-1];
                end else begin
                    cnt <= cnt + 1'b1;
                end
            end
        end
    end

    // ---------------- combs ----------------
    logic [W-1:0] cz [N], cd [N];
    logic         cv [N];
    always_ff @(posedge clk) begin
        if (rst) begin
            for (int k = 0; k < N; k++) begin
                cd[k] <= '0;
                cv[k] <= 1'b0;
            end
        end else begin
            cv[0] <= dv;
            if (dv) begin
                cz[0] <= dz - cd[0];
                cd[0] <= dz;
            end
            for (int k = 1; k < N; k++) begin
                cv[k] <= cv[k-1];
                if (cv[k-1]) begin
                    cz[k] <= cz[k-1] - cd[k];
                    cd[k] <= cz[k-1];
                end
            end
        end
    end

    // ---------------- round + shift (2 stages) + saturate ----------------
    logic [W-1:0] rnd;
    always_ff @(posedge clk) rnd <= (shift == 0) ? '0 : (W'(1) << (shift - 1));

    logic signed [W-1:0] s0, s1, s2;
    logic v0, v1, v2;
    always_ff @(posedge clk) begin
        v0 <= rst ? 1'b0 : cv[N-1];
        v1 <= rst ? 1'b0 : v0;
        v2 <= rst ? 1'b0 : v1;
        s0 <= $signed(cz[N-1] + rnd);
        s1 <= s0 >>> {shift[5:3], 3'b000};
        s2 <= s1 >>> shift[2:0];
    end

    localparam logic signed [W-1:0] MAXV = (W'(1) <<< (OUT_W - 1)) - 1;
    localparam logic signed [W-1:0] MINV = -(W'(1) <<< (OUT_W - 1));
    always_ff @(posedge clk) begin
        out_valid <= rst ? 1'b0 : v2;
        out_y <= (s2 > MAXV) ? OUT_W'(MAXV) : (s2 < MINV) ? OUT_W'(MINV) : OUT_W'(s2);
    end
endmodule
`default_nettype wire
