# Build the rtlsdr overlay for the RFSoC 4x2 (bitstream + hardware handoff).
#
#   vivado -mode batch -source vivado/build.tcl -tclargs <RFSoC-PYNQ checkout> [jobs]
#
# <RFSoC-PYNQ checkout> is a clone of https://github.com/Xilinx/RFSoC-PYNQ at the
# tag matching your board's PYNQ image, with the 4x2 board files downloaded
# (run `make board_files` in boards/RFSoC4x2/base once). The PS configuration is
# copied verbatim from that tag's base overlay so DDR/MIO settings match the image.
#
# Outputs: vivado/out/rtlsdr.bit, vivado/out/rtlsdr.hwh
#
# Data path:  ADC B (tile 226, slice 20, 4.9152 GSPS, real->I/Q, /2, fine NCO)
#             -> rtlsdr_top (8 DDC channels) -> HP0 -> DDR ring buffers
# Control:    HPM0 @ pl_clk0 (100 MHz) -> SmartConnect -> RFDC s_axi + rtlsdr regs

set root      [file normalize [file join [file dirname [info script]] ..]]
set pynq_repo [file normalize [lindex $argv 0]]
set jobs      [expr {[llength $argv] > 1 ? [lindex $argv 1] : 8}]
set proj_dir  $root/vivado/build
set out_dir   $root/vivado/out
set base_dir  $pynq_repo/boards/RFSoC4x2/base

# ------------------------------------------------------------------ project
set board_repo $base_dir/board_files/rfsoc4x2/1.0
if {![file isdirectory $board_repo]} {
    error "Board files not found at $board_repo. Run 'make board_files' in $base_dir first."
}
set_param board.repoPaths [list $board_repo]
create_project rtlsdr $proj_dir -part xczu48dr-ffvg1517-2-e -force
set_property BOARD_PART realdigital.org:rfsoc4x2:part0:1.0 [current_project]

add_files -norecurse [concat [glob $root/hdl/*.sv] [list $root/hdl/rtlsdr_top_wrapper.v]]
add_files -norecurse [glob $root/hdl/mem/*.mem]
set_property file_type SystemVerilog [get_files *.sv]
update_compile_order -fileset sources_1

proc latest_ip {name} {
    set defs [lsort [get_ipdefs -all xilinx.com:ip:${name}:*]]
    if {$defs eq ""} { error "IP $name not found in catalog" }
    return [lindex $defs end]
}

# Copy the zynq_ultra_ps_e CONFIG dict from the PYNQ base overlay script
proc base_ps_config {base_tcl} {
    set fh [open $base_tcl r]
    set txt [read $fh]
    close $fh
    set re {create_bd_cell -type ip -vlnv xilinx\.com:ip:zynq_ultra_ps_e:[0-9.]+ zynq_ultra_ps_e_0 \]\s*set_property -dict \[list (.*?)\] \$zynq_ultra_ps_e_0}
    if {![regexp $re $txt -> body]} { error "could not find PS config in $base_tcl" }
    return [string map [list "\\\n" " "] $body]
}

create_bd_design rtlsdr

# ------------------------------------------------------------------ PS
set ps [create_bd_cell -type ip -vlnv [latest_ip zynq_ultra_ps_e] ps]
set base_tcl $base_dir/base.tcl
if {[file exists $base_tcl]} {
    puts "INFO: applying PS configuration from $base_tcl"
    set_property -dict [base_ps_config $base_tcl] $ps
} else {
    puts "WARNING: $base_tcl not found, using board preset"
    apply_bd_automation -rule xilinx.com:bd_rule:zynq_ultra_ps_e -config {apply_board_preset "1"} $ps
}
# Only the ports this design uses
set_property -dict [list \
    CONFIG.PSU__USE__M_AXI_GP0 {1} \
    CONFIG.PSU__MAXIGP0__DATA_WIDTH {32} \
    CONFIG.PSU__USE__M_AXI_GP1 {0} \
    CONFIG.PSU__USE__M_AXI_GP2 {0} \
    CONFIG.PSU__USE__S_AXI_GP0 {0} \
    CONFIG.PSU__USE__S_AXI_GP1 {0} \
    CONFIG.PSU__USE__S_AXI_GP2 {1} \
    CONFIG.PSU__SAXIGP2__DATA_WIDTH {128} \
    CONFIG.PSU__USE__S_AXI_GP3 {0} \
    CONFIG.PSU__USE__S_AXI_GP4 {0} \
    CONFIG.PSU__USE__S_AXI_GP5 {0} \
    CONFIG.PSU__USE__S_AXI_GP6 {0} \
    CONFIG.PSU__USE__IRQ0 {0} \
    CONFIG.PSU__USE__IRQ1 {0} \
    CONFIG.PSU__FPGA_PL0_ENABLE {1} \
    CONFIG.PSU__CRL_APB__PL0_REF_CTRL__FREQMHZ {100} \
    CONFIG.PSU__FPGA_PL1_ENABLE {0} \
] $ps

# ------------------------------------------------------------------ RF data converter
# ADC B on the 4x2 front panel = tile 226 (index 2), slice 20 (VIN2_01).
# (ADC A is the other slice of the same tile: slice 22, VIN2_23, m22/m23_axis.)
# Same rates/modes as the PYNQ base overlay: 4.9152 GSPS, real->I/Q, /2,
# fine mixer, 8 samples per AXIS beat -> 307.2 MHz fabric clock. The NCO
# (-983.04 MHz) is set at runtime by sw/boot/rtlsdr_boot.py.
set rfdc [create_bd_cell -type ip -vlnv [latest_ip usp_rf_data_converter] rfdc]
set_property -dict [list \
    CONFIG.ADC_Slice00_Enable {false} \
    CONFIG.ADC2_PLL_Enable {true} \
    CONFIG.ADC2_Refclk_Freq {491.520} \
    CONFIG.ADC2_Sampling_Rate {4.9152} \
    CONFIG.ADC2_Outclk_Freq {307.200} \
    CONFIG.ADC_Slice20_Enable {true} \
    CONFIG.ADC_Data_Type20 {1} \
    CONFIG.ADC_Data_Width20 {8} \
    CONFIG.ADC_Decimation_Mode20 {2} \
    CONFIG.ADC_Mixer_Type20 {2} \
    CONFIG.ADC_Mixer_Mode20 {0} \
    CONFIG.DAC_Slice00_Enable {false} \
] $rfdc

set adc2_clk [create_bd_intf_port -mode Slave -vlnv xilinx.com:interface:diff_clock_rtl:1.0 adc2_clk]
set_property CONFIG.FREQ_HZ 491520000.0 $adc2_clk
create_bd_intf_port -mode Slave -vlnv xilinx.com:display_usp_rf_data_converter:diff_pins_rtl:1.0 sysref_in
create_bd_intf_port -mode Slave -vlnv xilinx.com:interface:diff_analog_io_rtl:1.0 vin2_01
connect_bd_intf_net [get_bd_intf_ports adc2_clk]  [get_bd_intf_pins rfdc/adc2_clk]
connect_bd_intf_net [get_bd_intf_ports sysref_in] [get_bd_intf_pins rfdc/sysref_in]
connect_bd_intf_net [get_bd_intf_ports vin2_01]   [get_bd_intf_pins rfdc/vin2_01]

# ------------------------------------------------------------------ channelizer
set rtl [create_bd_cell -type module -reference rtlsdr_top_wrapper rtlsdr]
connect_bd_intf_net [get_bd_intf_pins rfdc/m20_axis] [get_bd_intf_pins rtlsdr/s_axis_i]
connect_bd_intf_net [get_bd_intf_pins rfdc/m21_axis] [get_bd_intf_pins rtlsdr/s_axis_q]

# ------------------------------------------------------------------ clocks / resets
set rst_ps  [create_bd_cell -type ip -vlnv [latest_ip proc_sys_reset] rst_ps]
set rst_adc [create_bd_cell -type ip -vlnv [latest_ip proc_sys_reset] rst_adc]

set clk_ps  [get_bd_pins ps/pl_clk0]
set clk_adc [get_bd_pins rfdc/clk_adc2]
connect_bd_net $clk_ps  [get_bd_pins rst_ps/slowest_sync_clk]
connect_bd_net $clk_adc [get_bd_pins rst_adc/slowest_sync_clk]
connect_bd_net [get_bd_pins ps/pl_resetn0] [get_bd_pins rst_ps/ext_reset_in] [get_bd_pins rst_adc/ext_reset_in]

# Control interconnect: PS (100 MHz) -> RFDC regs (100 MHz), rtlsdr regs (307.2 MHz)
set smc_ctl [create_bd_cell -type ip -vlnv [latest_ip smartconnect] smc_ctl]
set_property -dict [list CONFIG.NUM_SI {1} CONFIG.NUM_MI {2} CONFIG.NUM_CLKS {2}] $smc_ctl
connect_bd_intf_net [get_bd_intf_pins ps/M_AXI_HPM0_FPD] [get_bd_intf_pins smc_ctl/S00_AXI]
connect_bd_intf_net [get_bd_intf_pins smc_ctl/M00_AXI]   [get_bd_intf_pins rfdc/s_axi]
connect_bd_intf_net [get_bd_intf_pins smc_ctl/M01_AXI]   [get_bd_intf_pins rtlsdr/s_axil]

# Data interconnect: rtlsdr AXI master (307.2 MHz) -> HP0
set smc_hp [create_bd_cell -type ip -vlnv [latest_ip smartconnect] smc_hp]
set_property -dict [list CONFIG.NUM_SI {1} CONFIG.NUM_MI {1} CONFIG.NUM_CLKS {1}] $smc_hp
connect_bd_intf_net [get_bd_intf_pins rtlsdr/m_axi]   [get_bd_intf_pins smc_hp/S00_AXI]
connect_bd_intf_net [get_bd_intf_pins smc_hp/M00_AXI] [get_bd_intf_pins ps/S_AXI_HP0_FPD]

connect_bd_net $clk_ps [get_bd_pins ps/maxihpm0_fpd_aclk] [get_bd_pins rfdc/s_axi_aclk] \
    [get_bd_pins smc_ctl/aclk]
connect_bd_net $clk_adc [get_bd_pins rfdc/m2_axis_aclk] [get_bd_pins rtlsdr/aclk] \
    [get_bd_pins smc_ctl/aclk1] [get_bd_pins smc_hp/aclk] [get_bd_pins ps/saxihp0_fpd_aclk]
connect_bd_net [get_bd_pins rst_ps/peripheral_aresetn] [get_bd_pins rfdc/s_axi_aresetn] \
    [get_bd_pins smc_ctl/aresetn]
connect_bd_net [get_bd_pins rst_adc/peripheral_aresetn] [get_bd_pins rfdc/m2_axis_aresetn] \
    [get_bd_pins rtlsdr/aresetn] [get_bd_pins smc_hp/aresetn]

# ------------------------------------------------------------------ address map
assign_bd_address -offset 0xA0000000 -range 0x00040000 -target_address_space [get_bd_addr_spaces ps/Data] \
    [get_bd_addr_segs rfdc/s_axi/Reg] -force
assign_bd_address -offset 0xA0040000 -range 0x00010000 -target_address_space [get_bd_addr_spaces ps/Data] \
    [get_bd_addr_segs rtlsdr/s_axil/reg0] -force
assign_bd_address   ;# rtlsdr/m_axi -> all DDR segments reachable through HP0

validate_bd_design
save_bd_design

# ------------------------------------------------------------------ build
set bd_file [get_files rtlsdr.bd]
generate_target all $bd_file
make_wrapper -files $bd_file -top
add_files -norecurse [glob $proj_dir/rtlsdr.gen/sources_1/bd/rtlsdr/hdl/rtlsdr_wrapper.v]
set_property top rtlsdr_wrapper [current_fileset]
update_compile_order -fileset sources_1

set_property strategy Performance_ExplorePostRoutePhysOpt [get_runs impl_1]
launch_runs impl_1 -to_step write_bitstream -jobs $jobs
wait_on_run impl_1

file mkdir $out_dir
open_run impl_1
set wns [get_property SLACK [get_timing_paths -max_paths 1 -nworst 1 -setup]]
report_timing_summary -file $out_dir/timing_summary.rpt
report_utilization -file $out_dir/utilization.rpt
file copy -force [glob $proj_dir/rtlsdr.runs/impl_1/*.bit] $out_dir/rtlsdr.bit
file copy -force [glob $proj_dir/rtlsdr.gen/sources_1/bd/rtlsdr/hw_handoff/rtlsdr.hwh] $out_dir/rtlsdr.hwh
puts "INFO: worst setup slack = $wns ns"
if {$wns < 0} { puts "CRITICAL WARNING: timing not met, see $out_dir/timing_summary.rpt" }
puts "INFO: outputs in $out_dir (copy rtlsdr.bit and rtlsdr.hwh to the board)"
