# Headless Gowin Synthesis & Place-and-Route Build Script (Phase 0 -> Full SoC)
set script_dir [file dirname [file normalize [info script]]]
set fpga_dir   [file dirname $script_dir]
set root_dir   [file dirname [file dirname $fpga_dir]]
set build_dir  [file join $fpga_dir build]

file delete -force $build_dir
file mkdir $build_dir

create_project -name zeprv_tangnano9k -dir $build_dir -pn GW1NR-LV9QN88PC6/I5 -device_version C -force

# Project Options (SystemVerilog 2017, MSPI as GPIO for Flash XIP, keep JTAG intact!)
set_option -verilog_std sysv2017
set_option -top_module zeprv_phase0_top
set_option -use_mspi_as_gpio 1
set_option -use_sspi_as_gpio 1
set_option -use_jtag_as_gpio 0
set_option -use_ready_as_gpio 1
set_option -use_done_as_gpio 1
set_option -place_option 0
set_option -route_option 0
set_option -print_all_synthesis_warning 0

# Add Phase 0 RTL (uses native Gowin rPLL, CLKDIV, ODDR, OSER10, ELVDS_OBUF primitives)
add_file -type verilog [file join $root_dir rtl display gowin_dvi_tx.sv]
add_file -type verilog [file join $root_dir rtl display hdmi_colorbar.sv]
add_file -type verilog [file join $root_dir rtl display st7789_init_colorbar.sv]
add_file -type verilog [file join $root_dir rtl periph uart_echo_phase0.sv]
add_file -type verilog [file join $root_dir rtl soc zeprv_phase0_top.sv]

# Add Constraints
add_file -type cst [file join $fpga_dir constraints tangnano9k_phase0.cst]
add_file -type sdc [file join $fpga_dir constraints timing.sdc]

# Run Synthesis + Place & Route
run all
puts "=== Gowin Build Complete ==="
exit
