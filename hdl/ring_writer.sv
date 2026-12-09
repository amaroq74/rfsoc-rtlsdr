// Packs each channel's 16-bit I/Q words into 128-bit beats and writes them
// with 256-byte AXI4 bursts into a per-channel ring buffer in DDR:
//   channel c ring = ring_base + (c << ring_log2), size 2^ring_log2 bytes
// BYTE_COUNT[c] advances by 256 after each burst's write response, so
// software reads up to (BYTE_COUNT mod ring size). Write-only AXI master.
`default_nettype none
module ring_writer #(
    parameter int NCH    = 8,
    parameter int ADDR_W = 49,
    parameter int FIFO_LOG2 = 6        // beats per channel FIFO
) (
    input  wire                 clk,
    input  wire                 rst,
    input  wire                 enable,     // 0 = flush FIFOs, zero ring offsets
    input  wire [63:0]          ring_base,
    input  wire [4:0]           ring_log2,
    input  wire [NCH-1:0]       ch_active,  // channel enabled (resets its packer)
    input  wire [NCH-1:0]       in_valid,
    input  wire [NCH*16-1:0]    in_data,
    output logic [NCH*32-1:0]   byte_count,
    output logic [NCH*32-1:0]   drop_count,
    output logic [31:0]         axi_err,
    // AXI4 master (write channels)
    output logic [ADDR_W-1:0]   m_axi_awaddr,
    output logic [7:0]          m_axi_awlen,
    output logic [2:0]          m_axi_awsize,
    output logic [1:0]          m_axi_awburst,
    output logic [3:0]          m_axi_awcache,
    output logic [2:0]          m_axi_awprot,
    output logic                m_axi_awlock,
    output logic [3:0]          m_axi_awqos,
    output logic                m_axi_awvalid,
    input  wire                 m_axi_awready,
    output logic [127:0]        m_axi_wdata,
    output logic [15:0]         m_axi_wstrb,
    output logic                m_axi_wlast,
    output logic                m_axi_wvalid,
    input  wire                 m_axi_wready,
    input  wire [1:0]           m_axi_bresp,
    input  wire                 m_axi_bvalid,
    output logic                m_axi_bready,
    // AXI4 master (read channels, unused)
    output logic [ADDR_W-1:0]   m_axi_araddr,
    output logic [7:0]          m_axi_arlen,
    output logic [2:0]          m_axi_arsize,
    output logic [1:0]          m_axi_arburst,
    output logic [3:0]          m_axi_arcache,
    output logic [2:0]          m_axi_arprot,
    output logic                m_axi_arlock,
    output logic [3:0]          m_axi_arqos,
    output logic                m_axi_arvalid,
    input  wire                 m_axi_arready,
    input  wire [127:0]         m_axi_rdata,
    input  wire [1:0]           m_axi_rresp,
    input  wire                 m_axi_rlast,
    input  wire                 m_axi_rvalid,
    output logic                m_axi_rready
);
    localparam int BURST = 16;                 // beats of 16 bytes = 256 B
    localparam int FDEPTH = 1 << FIFO_LOG2;
    localparam int CW = $clog2(NCH);

    // read channel tie-off
    assign m_axi_araddr  = '0;
    assign m_axi_arlen   = '0;
    assign m_axi_arsize  = 3'd4;
    assign m_axi_arburst = 2'b01;
    assign m_axi_arcache = 4'b0011;
    assign m_axi_arprot  = 3'b000;
    assign m_axi_arlock  = 1'b0;
    assign m_axi_arqos   = '0;
    assign m_axi_arvalid = 1'b0;
    assign m_axi_rready  = 1'b1;

    assign m_axi_awlen   = 8'(BURST - 1);
    assign m_axi_awsize  = 3'd4;
    assign m_axi_awburst = 2'b01;
    assign m_axi_awcache = 4'b0011;
    assign m_axi_awprot  = 3'b000;
    assign m_axi_awlock  = 1'b0;
    assign m_axi_awqos   = '0;
    assign m_axi_wstrb   = '1;

    // ---------------- per-channel packer + FIFO ----------------
    logic [127:0]          fifo_head [NCH];
    logic [FIFO_LOG2:0]    fifo_cnt  [NCH];
    logic [NCH-1:0]        pop;

    for (genvar c = 0; c < NCH; c++) begin : g_ch
        logic [127:0] pack;
        logic [2:0]   pidx;
        logic         push;
        logic [127:0] mem [FDEPTH];
        logic [FIFO_LOG2-1:0] wptr, rptr;
        logic [FIFO_LOG2:0]   cnt;
        logic [31:0]  drops;

        always_ff @(posedge clk) begin
            push <= 1'b0;
            if (rst || !ch_active[c] || !enable) begin
                pidx <= '0;
            end else if (in_valid[c]) begin
                pack[pidx*16 +: 16] <= in_data[c*16 +: 16];
                pidx <= pidx + 1'b1;
                if (pidx == 3'd7) push <= 1'b1;
            end
        end

        always_ff @(posedge clk) begin
            if (rst || !enable) begin
                wptr  <= '0;
                rptr  <= '0;
                cnt   <= '0;
                drops <= rst ? '0 : drops;
            end else begin
                automatic logic do_push = push && (cnt != FDEPTH);
                if (push && !do_push) drops <= drops + 1'b1;
                if (do_push) begin
                    mem[wptr] <= pack;
                    wptr <= wptr + 1'b1;
                end
                if (pop[c]) rptr <= rptr + 1'b1;
                cnt <= cnt + (do_push ? 1'b1 : 1'b0) - (pop[c] ? 1'b1 : 1'b0);
            end
        end
        assign fifo_head[c] = mem[rptr];
        assign fifo_cnt[c]  = cnt;
        assign drop_count[c*32 +: 32] = drops;
    end

    // ---------------- burst engine ----------------
    typedef enum logic [1:0] {S_IDLE, S_AW, S_W, S_B} state_t;
    state_t state;
    logic [CW-1:0] cur, rr;
    logic [4:0]    beat;
    logic [23:0]   offset [NCH];
    logic [31:0]   bcount [NCH];
    logic [23:0]   ring_mask;

    always_comb ring_mask = (24'(1) << ring_log2) - 1'b1;

    // Round-robin pick: first channel at or after rr with a full burst queued
    logic          found;
    logic [CW-1:0] pick;
    always_comb begin
        found = 1'b0;
        pick  = '0;
        for (int i = 0; i < NCH; i++) begin
            automatic logic [CW-1:0] c = CW'(rr + CW'(i));
            if (!found && fifo_cnt[c] >= BURST) begin
                found = 1'b1;
                pick  = c;
            end
        end
    end

    always_comb begin
        pop = '0;
        if (state == S_W && m_axi_wvalid && m_axi_wready) pop[cur] = 1'b1;
    end
    assign m_axi_wdata  = fifo_head[cur];
    assign m_axi_wvalid = (state == S_W);
    assign m_axi_wlast  = (state == S_W) && (beat == BURST - 1);
    assign m_axi_bready = (state == S_B);

    always_ff @(posedge clk) begin
        if (rst || !enable) begin
            state <= S_IDLE;
            rr    <= '0;
            cur   <= '0;
            m_axi_awvalid <= 1'b0;
            for (int c = 0; c < NCH; c++) begin
                offset[c] <= '0;
                bcount[c] <= '0;   // ring position == bcount mod ring size
            end
            if (rst) axi_err <= '0;
        end else begin
            case (state)
                S_IDLE: if (found) begin
                    cur   <= pick;
                    m_axi_awaddr  <= ADDR_W'(ring_base + (64'(pick) << ring_log2) + 64'(offset[pick]));
                    m_axi_awvalid <= 1'b1;
                    beat  <= '0;
                    state <= S_AW;
                end
                S_AW: if (m_axi_awready) begin
                    m_axi_awvalid <= 1'b0;
                    state <= S_W;
                end
                S_W: if (m_axi_wready) begin
                    beat <= beat + 1'b1;
                    if (beat == BURST - 1) state <= S_B;
                end
                S_B: if (m_axi_bvalid) begin
                    if (m_axi_bresp != 2'b00) axi_err <= axi_err + 1'b1;
                    offset[cur] <= (offset[cur] + 24'd256) & ring_mask;
                    bcount[cur] <= bcount[cur] + 32'd256;
                    rr    <= cur + 1'b1;
                    state <= S_IDLE;
                end
                default: state <= S_IDLE;
            endcase
        end
    end

    for (genvar c = 0; c < NCH; c++) begin : g_bc
        assign byte_count[c*32 +: 32] = bcount[c];
    end

    wire unused = &{1'b0, m_axi_arready, m_axi_rdata, m_axi_rresp, m_axi_rlast, m_axi_rvalid};
endmodule
`default_nettype wire
