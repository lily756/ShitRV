// ZEP-RV32 Full-Chip Timing Constraints (Tang Nano 9K / GW1NR-LV9QN88PC6/I5)
// Input XTAL = 27.000 MHz (37.037 ns)
create_clock -name xtal_27m -period 37.037 -waveform {0 18.518} [get_ports {xtal_27m}]

// rPLL_0: 27 MHz * 16 / 3 = 144 MHz; CLKOUTD = 72 MHz (memory_clk) -> PSRAM_HS clk_out = 36.000 MHz (27.778 ns)
create_generated_clock -name clk_mem_72m -source [get_ports {xtal_27m}] -multiply_by 8 -divide_by 3 [get_nets {clk_mem_72m}]
create_generated_clock -name sys_clk -source [get_nets {clk_mem_72m}] -divide_by 2 [get_nets {sys_clk}]

// rPLL_1: 27 MHz * 14 / 3 = 126 MHz (TMDS 5x), CLKDIV /5 = 25.200 MHz (HDMI 640x480@60 pixel clock)
create_generated_clock -name clk_tmds_5x -source [get_ports {xtal_27m}] -multiply_by 14 -divide_by 3 [get_nets {clk_tmds_5x}]
create_generated_clock -name clk_pix -source [get_nets {clk_tmds_5x}] -divide_by 5 [get_nets {clk_pix}]

// Asynchronous clock domain groups (single-line per Gowin SDC parser)
set_clock_groups -asynchronous -group [get_clocks {xtal_27m}] -group [get_clocks {clk_mem_72m sys_clk}] -group [get_clocks {clk_tmds_5x clk_pix}]

// Internal Gowin PSRAM_HS static calibration signal -> IDES4 CALIB async control pin
set_false_path -from [get_regs {u_psram_hs/u_psram_top/u_psram_init/calib*}] -to [get_pins {u_psram_hs/u_psram_top/u_psram_wd/*u_ides4*/CALIB}]
