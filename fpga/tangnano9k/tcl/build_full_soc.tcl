# Headless Gowin Full-SoC Synthesis & Place-and-Route Build Script (Tang Nano 9K / GW1NR-9C)
set script_dir [file dirname [file normalize [info script]]]
set fpga_dir   [file dirname $script_dir]
set root_dir   [file dirname [file dirname $fpga_dir]]
set build_dir  [file join $fpga_dir build_soc]

file delete -force $build_dir
file mkdir $build_dir

create_project -name zeprv_soc_9k -dir $build_dir -pn GW1NR-LV9QN88PC6/I5 -device_version C -force

# Project Options (SystemVerilog 2017, MSPI as GPIO for P25Q32U Flash XIP, NEVER disable JTAG!)
set_option -verilog_std sysv2017
set_option -top_module zeprv_tangnano9k_top
set_option -use_mspi_as_gpio 1
set_option -use_sspi_as_gpio 1
set_option -use_jtag_as_gpio 0
set_option -use_ready_as_gpio 1
set_option -use_done_as_gpio 1
set_option -timing_driven 1
set_option -place_option 2
set_option -route_option 2
set_option -opt_goal area
set_option -global_freq 36
set_option -print_all_synthesis_warning 0
set_option -include_path "[file join $fpga_dir ips gowin_psram_hs]"
file copy -force [file join $root_dir sw bootrom bootrom.hex] [file join $build_dir zeprv_soc_9k bootrom.hex]

# Official Gowin SiP PSRAM_HS IP (GW1NR-9C 64 Mbit = 8 MB)
add_file -type verilog [file join $fpga_dir ips gowin_psram_hs PSRAM_TOP.v]
add_file -type verilog [file join $fpga_dir ips gowin_psram_hs psram_code.v]

# ZEP-RV32 CPU Core (RV32IMAC + Sv32 MMU + VIPT 8KB I$ / 4KB D$ + 128-entry BTB)
add_file -type verilog [file join $root_dir rtl core zeprv_pkg.sv]
add_file -type verilog [file join $root_dir rtl core zeprv_rvc_dec.sv]
add_file -type verilog [file join $root_dir rtl core zeprv_muldiv.sv]
add_file -type verilog [file join $root_dir rtl core zeprv_rf.sv]
add_file -type verilog [file join $root_dir rtl core zeprv_bpu.sv]
add_file -type verilog [file join $root_dir rtl core zeprv_mmu.sv]
add_file -type verilog [file join $root_dir rtl core zeprv_icache.sv]
add_file -type verilog [file join $root_dir rtl core zeprv_dcache.sv]
add_file -type verilog [file join $root_dir rtl core zeprv_csr.sv]
add_file -type verilog [file join $root_dir rtl core zeprv_core.sv]

# Standard AMBA AXI4 + APB3 Interconnect & Memory Bridges
add_file -type verilog [file join $root_dir rtl soc soc_cfg_pkg.sv]
add_file -type verilog [file join $root_dir rtl soc core_to_axi4.sv]
add_file -type verilog [file join $root_dir rtl soc axi4_xbar.sv]
add_file -type verilog [file join $root_dir rtl soc axi4_to_apb3.sv]
add_file -type verilog [file join $root_dir rtl soc apb3_intercon.sv]
add_file -type verilog [file join $root_dir rtl soc bootrom_axi4.sv]
add_file -type verilog [file join $root_dir rtl soc psram_axi4.sv]
add_file -type verilog [file join $root_dir rtl soc qspi_psram_ext.sv]

# Peripherals, Debug & Dual Displays
add_file -type verilog [file join $root_dir rtl periph clint.sv]
add_file -type verilog [file join $root_dir rtl periph plic.sv]
add_file -type verilog [file join $root_dir rtl periph uart_16550.sv]
add_file -type verilog [file join $root_dir rtl periph uart_boot_bridge.sv]
add_file -type verilog [file join $root_dir rtl periph sys_ctrl.sv]
add_file -type verilog [file join $root_dir rtl periph gpio.sv]
add_file -type verilog [file join $root_dir rtl periph adv_timer.sv]
add_file -type verilog [file join $root_dir rtl periph spi_master.sv]
add_file -type verilog [file join $root_dir rtl periph spi_xip.sv]
add_file -type verilog [file join $root_dir rtl periph dma_engine.sv]
add_file -type verilog [file join $root_dir rtl display gowin_dvi_tx.sv]
add_file -type verilog [file join $root_dir rtl display hdmi_scanout.sv]
add_file -type verilog [file join $root_dir rtl display st7789_ctrl.sv]
add_file -type verilog [file join $root_dir rtl debug riscv_dm.sv]
add_file -type verilog [file join $root_dir rtl soc zeprv_soc.sv]
add_file -type verilog [file join $root_dir rtl soc zeprv_tangnano9k_top.sv]

# Constraints
add_file -type cst [file join $fpga_dir constraints tangnano9k_full.cst]
add_file -type sdc [file join $fpga_dir constraints timing_full.sdc]

# Run Synthesis + Place & Route
run all
puts "=== ZEP-RV32 Full-SoC Gowin Build Complete ==="
exit
