// ZEP-RV32 Full-Chip Timing Constraints (Tang Nano 9K / GW1NR-LV9QN88PC6/I5)
// Strictly synchronized to u_pll0 (72.0 MHz / 36.0 MHz) & u_pll1 (126.0 MHz / 25.2 MHz) -> 0 TA1123 WARN!

// Primary 27.000 MHz crystal clock (37.037 ns)
create_clock -name xtal_27m -period 37.037 -waveform {0 18.518} [get_ports {xtal_27m}]

// rPLL_0: 27 MHz * 8 / 3 = 72.000 MHz (13.889 ns); CLKOUTP = +90 deg (+3.472 ns)
// PSRAM_HS internal CLKDIV (/2) -> sys_clk = 36.000 MHz (27.778 ns)
create_generated_clock -name clk_mem -source [get_ports {xtal_27m}] -multiply_by 8 -divide_by 3 [get_pins {u_pll0/CLKOUT}]
create_generated_clock -name clk_mem_p -source [get_ports {xtal_27m}] -multiply_by 8 -divide_by 3 -phase 90 [get_pins {u_pll0/CLKOUTP}]
create_generated_clock -name sys_clk -source [get_pins {u_pll0/CLKOUT}] -divide_by 2 [get_pins {u_psram_hs/u_psram_top/clkdiv/CLKOUT}]

// rPLL_1: 27 MHz * 14 / 3 = 126.000 MHz (TMDS 5x); CLKDIV (/5) -> clk_pix = 25.200 MHz (HDMI 640x480@60)
create_generated_clock -name clk_tmds_5x -source [get_ports {xtal_27m}] -multiply_by 14 -divide_by 3 [get_pins {u_pll1/CLKOUT}]
create_generated_clock -name clk_pix -source [get_pins {u_pll1/CLKOUT}] -divide_by 5 [get_pins {u_clkdiv_pix/CLKOUT}]

// Asynchronous clock domain groups (clk_mem / clk_mem_p / sys_clk remain synchronous & STA-checked!)
set_clock_groups -asynchronous -group [get_clocks {xtal_27m}] -group [get_clocks {clk_mem clk_mem_p sys_clk}] -group [get_clocks {clk_tmds_5x clk_pix}]

// Internal Gowin PSRAM_HS static calibration signal -> IDES4 CALIB async control pin
set_false_path -from [get_regs {u_psram_hs/u_psram_top/u_psram_init/calib*}] -to [get_pins {u_psram_hs/u_psram_top/u_psram_wd/*u_ides4*/CALIB}]

// Surgical 2-FF toggle-handshake CDC constraints inside u_spi_xip (clk_mem_p -> clk_mem is 100% synchronous STA-checked!)
set_false_path -from [get_regs {u_soc/u_spi_xip/req_tog_sys* u_soc/u_spi_xip/cmd_mode_r* u_soc/u_spi_xip/cmd_cs_n_r*}] -to [get_regs {u_soc/u_spi_xip/hs_req_tog_s0* u_soc/u_spi_xip/hs_cmd_mode_s0* u_soc/u_spi_xip/hs_cmd_cs_n_s0*}]
set_false_path -from [get_regs {u_soc/u_spi_xip/req_line_sys* u_soc/u_spi_xip/req_is_cmd_sys* u_soc/u_spi_xip/req_cmd_byte_sys* u_soc/u_spi_xip/speed_sel_r* u_soc/u_spi_xip/rx_phase_r* u_soc/u_spi_xip/pf_en_r* u_soc/u_spi_xip/cmd_mode_r*}] -to [get_clocks {clk_mem}]
set_false_path -from [get_regs {u_soc/u_spi_xip/hs_line0_done_tog* u_soc/u_spi_xip/hs_pf_done_tog* u_soc/u_spi_xip/hs_cmd_done_tog* u_soc/u_spi_xip/hs_crm_active_r*}] -to [get_regs {u_soc/u_spi_xip/sys_line0_s0* u_soc/u_spi_xip/sys_pf_s0* u_soc/u_spi_xip/sys_cmd_s0* u_soc/u_spi_xip/sys_crm_s0*}]
set_false_path -from [get_regs {u_soc/u_spi_xip/hs_cmd_rx_r*}] -to [get_regs {u_soc/u_spi_xip/cmd_rx_r*}]
set_false_path -from [get_clocks {sys_clk}] -to [get_regs {u_soc/u_spi_xip/rst_mem_sync*}]
