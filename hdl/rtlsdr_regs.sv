// AXI4-Lite register file. 4 KB window. See docs in README "Register map".
//
//  Global
//   0x000 ID          RO  0x52544C53 ("RTLS")
//   0x004 VERSION     RO
//   0x008 CTRL        RW  [0] ring writer enable (0 = flush/reset pointers)
//   0x00C NUM_CH      RO
//   0x010 RING_BASE_L RW  physical base of the ring area (4 KB aligned)
//   0x014 RING_BASE_H RW
//   0x018 RING_LOG2   RW  log2(bytes per channel ring), 12..24
//   0x01C AXI_ERR     RO  count of non-OKAY write responses
//  Channel c at 0x100 + 0x40*c
//   +0x00 CTRL        RW  [0] enable  [1] conj (invert spectrum)
//   +0x04 PHASE_INC   RW
//   +0x08 CIC_RATE    RW  [9:0]
//   +0x0C CIC_SHIFT   RW  [5:0]
//   +0x10 GAIN        RW  [17:0]
//   +0x14 GAIN_SHIFT  RW  [5:0]
//   +0x18 BYTE_COUNT  RO  total bytes committed to the ring (wraps at 2^32)
//   +0x1C CLIP_COUNT  RO  samples clipped at the 8-bit output
//   +0x20 DROP_COUNT  RO  beats dropped because the FIFO was full
//   +0x24 OVERRUN     RO  comp-FIR overruns (CIC rate too low)
`default_nettype none
module rtlsdr_regs #(
    parameter int NCH     = 8,
    parameter int VERSION = 32'h0001_0000
) (
    input  wire         clk,
    input  wire         rst,
    // AXI4-Lite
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
    // global
    output logic        wr_enable,
    output logic [63:0] ring_base,
    output logic [4:0]  ring_log2,
    input  wire  [31:0] axi_err,
    // per channel
    output logic [NCH-1:0]        ch_enable,
    output logic [NCH-1:0]        ch_conj,
    output logic [NCH*32-1:0]     ch_phase_inc,
    output logic [NCH*10-1:0]     ch_cic_rate,
    output logic [NCH*6-1:0]      ch_cic_shift,
    output logic [NCH*18-1:0]     ch_gain,
    output logic [NCH*6-1:0]      ch_gain_shift,
    input  wire  [NCH*32-1:0]     ch_byte_count,
    input  wire  [NCH*32-1:0]     ch_clip_count,
    input  wire  [NCH*32-1:0]     ch_drop_count,
    input  wire  [NCH*32-1:0]     ch_overrun_count
);
    // ---------------- write ----------------
    logic [11:0] waddr;
    logic        have_aw, have_w;
    logic [31:0] wdata;

    assign s_axil_awready = !have_aw && !s_axil_bvalid;
    assign s_axil_wready  = !have_w  && !s_axil_bvalid;
    assign s_axil_bresp   = 2'b00;

    always_ff @(posedge clk) begin
        if (rst) begin
            have_aw <= 1'b0;
            have_w  <= 1'b0;
            s_axil_bvalid <= 1'b0;
            wr_enable <= 1'b0;
            ring_base <= '0;
            ring_log2 <= 5'd21;
            ch_enable <= '0;
            ch_conj   <= '0;
            ch_phase_inc  <= '0;
            for (int c = 0; c < NCH; c++) begin
                ch_cic_rate[c*10 +: 10]  <= 10'd64;
                ch_cic_shift[c*6 +: 6]   <= 6'd30;
                ch_gain[c*18 +: 18]      <= 18'd65536;
                ch_gain_shift[c*6 +: 6]  <= 6'd16;
            end
        end else begin
            if (s_axil_awvalid && s_axil_awready) begin
                waddr   <= s_axil_awaddr;
                have_aw <= 1'b1;
            end
            if (s_axil_wvalid && s_axil_wready) begin
                wdata  <= s_axil_wdata;
                have_w <= 1'b1;
            end
            if (s_axil_bvalid && s_axil_bready) s_axil_bvalid <= 1'b0;

            if (have_aw && have_w) begin
                have_aw <= 1'b0;
                have_w  <= 1'b0;
                s_axil_bvalid <= 1'b1;
                if (waddr < 12'h100) begin
                    case (waddr[7:2])
                        6'h02: wr_enable         <= wdata[0];
                        6'h04: ring_base[31:0]   <= wdata;
                        6'h05: ring_base[63:32]  <= wdata;
                        6'h06: ring_log2         <= wdata[4:0];
                        default: ;
                    endcase
                end else begin
                    automatic int c = (int'(waddr) - 'h100) >> 6;
                    if (c < NCH) begin
                        case (waddr[5:2])
                            4'h0: begin
                                ch_enable[c] <= wdata[0];
                                ch_conj[c]   <= wdata[1];
                            end
                            4'h1: ch_phase_inc[c*32 +: 32] <= wdata;
                            4'h2: ch_cic_rate[c*10 +: 10]  <= wdata[9:0];
                            4'h3: ch_cic_shift[c*6 +: 6]   <= wdata[5:0];
                            4'h4: ch_gain[c*18 +: 18]      <= wdata[17:0];
                            4'h5: ch_gain_shift[c*6 +: 6]  <= wdata[5:0];
                            default: ;
                        endcase
                    end
                end
            end
        end
    end

    // ---------------- read ----------------
    assign s_axil_arready = !s_axil_rvalid;
    assign s_axil_rresp   = 2'b00;
    always_ff @(posedge clk) begin
        if (rst) begin
            s_axil_rvalid <= 1'b0;
        end else begin
            if (s_axil_rvalid && s_axil_rready) s_axil_rvalid <= 1'b0;
            if (s_axil_arvalid && s_axil_arready) begin
                s_axil_rvalid <= 1'b1;
                s_axil_rdata  <= 32'h0;
                if (s_axil_araddr < 12'h100) begin
                    case (s_axil_araddr[7:2])
                        6'h00: s_axil_rdata <= 32'h5254_4C53;
                        6'h01: s_axil_rdata <= VERSION;
                        6'h02: s_axil_rdata <= {31'b0, wr_enable};
                        6'h03: s_axil_rdata <= NCH;
                        6'h04: s_axil_rdata <= ring_base[31:0];
                        6'h05: s_axil_rdata <= ring_base[63:32];
                        6'h06: s_axil_rdata <= {27'b0, ring_log2};
                        6'h07: s_axil_rdata <= axi_err;
                        default: ;
                    endcase
                end else begin
                    automatic int c = (int'(s_axil_araddr) - 'h100) >> 6;
                    if (c < NCH) begin
                        case (s_axil_araddr[5:2])
                            4'h0: s_axil_rdata <= {30'b0, ch_conj[c], ch_enable[c]};
                            4'h1: s_axil_rdata <= ch_phase_inc[c*32 +: 32];
                            4'h2: s_axil_rdata <= {22'b0, ch_cic_rate[c*10 +: 10]};
                            4'h3: s_axil_rdata <= {26'b0, ch_cic_shift[c*6 +: 6]};
                            4'h4: s_axil_rdata <= {14'b0, ch_gain[c*18 +: 18]};
                            4'h5: s_axil_rdata <= {26'b0, ch_gain_shift[c*6 +: 6]};
                            4'h6: s_axil_rdata <= ch_byte_count[c*32 +: 32];
                            4'h7: s_axil_rdata <= ch_clip_count[c*32 +: 32];
                            4'h8: s_axil_rdata <= ch_drop_count[c*32 +: 32];
                            4'h9: s_axil_rdata <= ch_overrun_count[c*32 +: 32];
                            default: ;
                        endcase
                    end
                end
            end
        end
    end

    wire unused = &{1'b0, s_axil_wstrb};
endmodule
`default_nettype wire
