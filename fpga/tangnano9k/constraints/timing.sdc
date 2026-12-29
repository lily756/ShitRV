// ZEP-RV32 Timing Constraints (GW1NR-9C / Tang Nano 9K)
// Input XTAL = 27.000 MHz (37.037 ns)
create_clock -name xtal_27m -period 37.037 -waveform {0 18.518} [get_ports {xtal_27m}]

// rPLL_0: 27MHz * 16 / 9 = 48.000 MHz (CLKOUTD3 = 144/3, Phase 0 sys/SPI/UART clock)
create_generated_clock -name clk_48m -source [get_ports {xtal_27m}] -multiply_by 16 -divide_by 9 [get_nets {clk_48m}]

// rPLL_1: 27MHz * 14 / 3 = 126.000 MHz (TMDS 5x), CLKDIV /5 = 25.200 MHz (HDMI 640x480@60 pixel clock)
create_generated_clock -name clk_tmds_5x -source [get_ports {xtal_27m}] -multiply_by 14 -divide_by 3 [get_nets {clk_tmds_5x}]
create_generated_clock -name clk_pix -source [get_nets {clk_tmds_5x}] -divide_by 5 [get_nets {clk_pix}]

// Asynchronous clock domain groups (single-line per Gowin SDC parser)
set_clock_groups -asynchronous -group [get_clocks {xtal_27m}] -group [get_clocks {clk_48m}] -group [get_clocks {clk_tmds_5x clk_pix}]
