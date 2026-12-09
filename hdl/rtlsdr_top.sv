// Virtual RTL-SDR channelizer: NCH independent DDC channels fed from one
// RFDC I/Q stream, written to per-channel DDR ring buffers. Single clock
// domain (RFDC AXIS clock, 307.2 MHz); the block design's SmartConnects do
// the clock crossing for AXI-Lite and the HP port.
`default_nettype none
module rtlsdr_top #(
    parameter int    NCH     = 8,
    parameter int    LANES   = 8,
    parameter int    ADDR_W  = 49,
    parameter string MEM_DIR = ""
) (
    input  wire                 aclk,
    input  wire                 aresetn,
    // RFDC ADC I and Q streams (LANES x 16 bit)
    input  wire [LANES*16-1:0]  s_axis_i_tdata,
    input  wire                 s_axis_i_tvalid,
    output logic                s_axis_i_tready,
    input  wire [LANES*16-1:0]  s_axis_q_tdata,
    input  wire                 s_axis_q_tvalid,
    output logic                s_axis_q_tready,
    // AXI4-Lite control
    input  wire [11:0]  s_axil_awaddr,
    input  wire         s_axil_awvalid,
    output logic        s_axil_awready,
    input  wire [31:0]  s_axil_wdata,
    input  wire [3:0]   s_axil_wstrb,
    input  wire         s_axil_wvalid,
    output logic        s_axil_wready,
    output logic [1:0]  s_axil_bresp,
    output logic        s_axil_bvalid,
    input  wire         s_axil_bready,
    input  wire [11:0]  s_axil_araddr,
    input  wire         s_axil_arvalid,
    output logic        s_axil_arready,
    output logic [31:0] s_axil_rdata,
    output logic [1:0]  s_axil_rresp,
    output logic        s_axil_rvalid,
    input  wire         s_axil_rready,
    // AXI4 master to DDR
    output logic [ADDR_W-1:0] m_axi_awaddr,
    output logic [7:0]   m_axi_awlen,
    output logic [2:0]   m_axi_awsize,
    output logic [1:0]   m_axi_awburst,
    output logic [3:0]   m_axi_awcache,
    output logic [2:0]   m_axi_awprot,
    output logic         m_axi_awlock,
    output logic [3:0]   m_axi_awqos,
    output logic         m_axi_awvalid,
    input  wire          m_axi_awready,
    output logic [127:0] m_axi_wdata,
    output logic [15:0]  m_axi_wstrb,
    output logic         m_axi_wlast,
    output logic         m_axi_wvalid,
    input  wire          m_axi_wready,
    input  wire [1:0]    m_axi_bresp,
    input  wire          m_axi_bvalid,
    output logic         m_axi_bready,
    output logic [ADDR_W-1:0] m_axi_araddr,
    output logic [7:0]   m_axi_arlen,
    output logic [2:0]   m_axi_arsize,
    output logic [1:0]   m_axi_arburst,
    output logic [3:0]   m_axi_arcache,
    output logic [2:0]   m_axi_arprot,
    output logic         m_axi_arlock,
    output logic [3:0]   m_axi_arqos,
    output logic         m_axi_arvalid,
    input  wire          m_axi_arready,
    input  wire [127:0]  m_axi_rdata,
    input  wire [1:0]    m_axi_rresp,
    input  wire          m_axi_rlast,
    input  wire          m_axi_rvalid,
    output logic         m_axi_rready
);
    logic rst;
    always_ff @(posedge aclk) rst <= ~aresetn;

    assign s_axis_i_tready = 1'b1;
    assign s_axis_q_tready = 1'b1;

    // Register the RFDC data once to ease timing into 8 channels
    logic [LANES*16-1:0] in_i, in_q;
    logic                in_v;
    always_ff @(posedge aclk) begin
        in_i <= s_axis_i_tdata;
        in_q <= s_axis_q_tdata;
        in_v <= s_axis_i_tvalid & s_axis_q_tvalid;
    end

    logic        wr_enable;
    logic [63:0] ring_base;
    logic [4:0]  ring_log2;
    logic [31:0] axi_err;
    logic [NCH-1:0]    ch_enable, ch_conj;
    logic [NCH*32-1:0] ch_phase_inc;
    logic [NCH*10-1:0] ch_cic_rate;
    logic [NCH*6-1:0]  ch_cic_shift, ch_gain_shift;
    logic [NCH*18-1:0] ch_gain;
    logic [NCH*32-1:0] byte_count, clip_count, drop_count, overrun_count;

    rtlsdr_regs #(.NCH(NCH)) u_regs (
        .clk(aclk), .rst,
        .s_axil_awaddr, .s_axil_awvalid, .s_axil_awready,
        .s_axil_wdata, .s_axil_wstrb, .s_axil_wvalid, .s_axil_wready,
        .s_axil_bresp, .s_axil_bvalid, .s_axil_bready,
        .s_axil_araddr, .s_axil_arvalid, .s_axil_arready,
        .s_axil_rdata, .s_axil_rresp, .s_axil_rvalid, .s_axil_rready,
        .wr_enable, .ring_base, .ring_log2, .axi_err,
        .ch_enable, .ch_conj, .ch_phase_inc, .ch_cic_rate, .ch_cic_shift,
        .ch_gain, .ch_gain_shift,
        .ch_byte_count(byte_count), .ch_clip_count(clip_count),
        .ch_drop_count(drop_count), .ch_overrun_count(overrun_count));

    logic [NCH-1:0]    ov;
    logic [NCH*16-1:0] od;

    for (genvar c = 0; c < NCH; c++) begin : g_ch
        logic clipped, overrun;
        logic [31:0] nclip, nover;
        ddc_channel #(.LANES(LANES), .MEM_DIR(MEM_DIR)) u_ddc (
            .clk(aclk), .rst,
            .enable(ch_enable[c]),
            .phase_inc(ch_phase_inc[c*32 +: 32]),
            .cic_rate(ch_cic_rate[c*10 +: 10]),
            .cic_shift(ch_cic_shift[c*6 +: 6]),
            .gain(ch_gain[c*18 +: 18]),
            .gain_shift(ch_gain_shift[c*6 +: 6]),
            .conj(ch_conj[c]),
            .in_valid(in_v), .in_i, .in_q,
            .out_valid(ov[c]), .out_data(od[c*16 +: 16]),
            .clipped, .overrun);
        always_ff @(posedge aclk) begin
            if (rst) begin
                nclip <= '0;
                nover <= '0;
            end else begin
                if (clipped) nclip <= nclip + 1'b1;
                if (overrun) nover <= nover + 1'b1;
            end
        end
        assign clip_count[c*32 +: 32]    = nclip;
        assign overrun_count[c*32 +: 32] = nover;
    end

    ring_writer #(.NCH(NCH), .ADDR_W(ADDR_W)) u_wr (
        .clk(aclk), .rst, .enable(wr_enable),
        .ring_base, .ring_log2, .ch_active(ch_enable),
        .in_valid(ov), .in_data(od),
        .byte_count, .drop_count, .axi_err,
        .m_axi_awaddr, .m_axi_awlen, .m_axi_awsize, .m_axi_awburst, .m_axi_awcache,
        .m_axi_awprot, .m_axi_awlock, .m_axi_awqos, .m_axi_awvalid, .m_axi_awready,
        .m_axi_wdata, .m_axi_wstrb, .m_axi_wlast, .m_axi_wvalid, .m_axi_wready,
        .m_axi_bresp, .m_axi_bvalid, .m_axi_bready,
        .m_axi_araddr, .m_axi_arlen, .m_axi_arsize, .m_axi_arburst, .m_axi_arcache,
        .m_axi_arprot, .m_axi_arlock, .m_axi_arqos, .m_axi_arvalid, .m_axi_arready,
        .m_axi_rdata, .m_axi_rresp, .m_axi_rlast, .m_axi_rvalid, .m_axi_rready);
endmodule
`default_nettype wire
