# Standalone Gowin gw_sh Synthesis & P&R Script for zeprv_core DSE
# Usage: gw_sh synth_core.tcl <dual_issue 0|1> <enable_btb 0|1> <target_mhz>
set dual_issue [lindex $argv 0]
set enable_btb [lindex $argv 1]
set target_mhz [lindex $argv 2]
if {$dual_issue eq ""} { set dual_issue 0 }
if {$enable_btb eq ""} { set enable_btb 0 }
if {$target_mhz eq ""} { set target_mhz 54 }

set repo_root  [file normalize [file join [file dirname [info script]] ../../..]]
set tag        "core_d${dual_issue}_b${enable_btb}_${target_mhz}m"
set build_dir  [file join $repo_root fpga/tangnano9k/build_dse $tag]
file mkdir $build_dir

# Generate dynamic SDC for target_mhz
set period_ns [format "%.3f" [expr {1000.0 / double($target_mhz)}]]
set sdc_path  [file join $build_dir "core_dse.sdc"]
set fp [open $sdc_path w]
puts $fp "create_clock -name clk -period $period_ns \[get_ports {clk}\]"
close $fp

# Generate parameter wrapper override file so Gowin uses exact parameters
set top_sv [file join $build_dir "zeprv_dse_top.sv"]
set fp2 [open $top_sv w]
puts $fp2 "module zeprv_dse_top ("
puts $fp2 "    input  logic clk, rst_n, bus_gnt_i, bus_rvalid_i, irq_ext_i,"
puts $fp2 "    input  logic \[7:0\] bus_rdata_byte_i,"
puts $fp2 "    output logic bus_req_o, bus_we_o,"
puts $fp2 "    output logic \[7:0\] bus_xor_o,"
puts $fp2 "    output logic \[1:0\] perf_retire_o"
puts $fp2 ");"
puts $fp2 "    zeprv_core_synth_wrap #(.DUAL_ISSUE(1'b${dual_issue}), .ENABLE_BTB(1'b${enable_btb})) u_wrap (.*);"
puts $fp2 "endmodule"
close $fp2

create_project -name $tag -dir $build_dir -pn GW1NR-LV9QN88PC6/I5 -device_version C -force

set_option -verilog_std sysv2017
set_option -top_module zeprv_dse_top
set_option -place_option 1
set_option -route_option 1
set_option -timing_driven 1

foreach f {
    rtl/core/zeprv_pkg.sv
    rtl/core/zeprv_rvc_dec.sv
    rtl/core/zeprv_muldiv.sv
    rtl/core/zeprv_rf.sv
    rtl/core/zeprv_bpu.sv
    rtl/core/zeprv_mmu.sv
    rtl/core/zeprv_icache.sv
    rtl/core/zeprv_dcache.sv
    rtl/core/zeprv_csr.sv
    rtl/core/zeprv_core.sv
    rtl/core/zeprv_core_synth_wrap.sv
} {
    add_file -type verilog [file join $repo_root $f]
}
add_file -type verilog $top_sv
add_file -type sdc $sdc_path

run syn
run pnr
