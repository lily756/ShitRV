// ZEP-RV32 Phase 0 Top — Tang Nano 9K (GW1NR-LV9QN88PC6/I5, GW1NR-9C)
// Zero-External-Module Bring-Up:
//   - rPLL_0 (27 -> 144 / 72 / 48 MHz) + rPLL_1 (27 -> 126 / 25.2 MHz)
//   - Gowin DVI_TX HDMI 640x480@60 Colorbars
//   - 1.14" ST7789 IPS 135x240@60fps Autonomous ODDR Colorbars (distinct from HDMI!)
//   - BL702 UART0 Loopback + S2/Pin25 Force-Download Latch Indicator
module zeprv_phase0_top #(
`ifdef SIMULATION
    parameter bit FAST_SIM  = 1'b1,
    parameter int UART_BAUD = 3_000_000
`else
    parameter bit FAST_SIM  = 1'b0,
    parameter int UART_BAUD = 115_200
`endif
) (
    input  logic       xtal_27m,
    input  logic       btn_s1_n,       // Board Reset (active low)
    input  logic       btn_s2_n,       // Force-Download button (active low during reset)
    input  logic       ext_boot_dl_n,  // External Force-Download Pin 25 (active low)
    output logic [5:0] led_n,          // 6 Onboard LEDs (active low, Bank 3 1.8V)

    // BL702 USB-UART0
    output logic       uart0_tx,
    input  logic       uart0_rx,

    // HDMI TMDS
    output logic       tmds_clk_p,
    output logic       tmds_clk_n,
    output logic [2:0] tmds_d_p,
    output logic [2:0] tmds_d_n,

    // 1.14" ST7789 IPS
    output logic       lcd_clk,
    output logic       lcd_mosi,
    output logic       lcd_cs_n,
    output logic       lcd_dc,
    output logic       lcd_rst_n
`ifdef SIMULATION
    ,
    output logic       sim_clk_48m,
    output logic       sim_clk_pix,
    output logic       sim_hdmi_vs,
    output logic       sim_hdmi_de,
    output logic [7:0] sim_hdmi_r,
    output logic [7:0] sim_hdmi_g,
    output logic [7:0] sim_hdmi_b
`endif
);
    // -------------------------------------------------------------------------
    // 1. Dual rPLL Clock Generation (27 MHz XTAL -> 144/72/48 MHz & 126/25.2 MHz)
    // -------------------------------------------------------------------------
    logic clk_144m, clk_72m, clk_48m, pll0_lock;
    logic clk_tmds_5x, clk_pix, pll1_lock;
    logic por_rst_n;

    // Power-on reset + S1 button
    logic [7:0] por_cnt = 8'd0;
    always_ff @(posedge xtal_27m) begin
        if (!btn_s1_n)
            por_cnt <= 8'd0;
        else if (por_cnt != 8'hFF)
            por_cnt <= por_cnt + 8'd1;
    end
    assign por_rst_n = (por_cnt == 8'hFF) & btn_s1_n;

    rPLL #(
        .FCLKIN         ("27"),
        .DYN_IDIV_SEL   ("false"),
        .IDIV_SEL       (2),         // /3 -> 9 MHz PFD
        .DYN_FBDIV_SEL  ("false"),
        .FBDIV_SEL      (15),        // *16 -> 144 MHz CLKOUT
        .DYN_ODIV_SEL   ("false"),
        .ODIV_SEL       (4),         // VCO = 576 MHz
        .PSDA_SEL       ("0000"),
        .DYN_DA_EN      ("false"),
        .DUTYDA_SEL     ("1000"),
        .CLKOUT_FT_DIR  (1'b1),
        .CLKOUTP_FT_DIR (1'b1),
        .CLKOUT_DLY_STEP(0),
        .CLKOUTP_DLY_STEP(0),
        .CLKFB_SEL      ("internal"),
        .CLKOUT_BYPASS  ("false"),
        .CLKOUTP_BYPASS ("false"),
        .CLKOUTD_BYPASS ("false"),
        .DYN_SDIV_SEL   (2),         // CLKOUTD = 144/2 = 72 MHz
        .CLKOUTD_SRC    ("CLKOUT"),
        .CLKOUTD3_SRC   ("CLKOUT"),  // CLKOUTD3 = 144/3 = 48 MHz
        .DEVICE         ("GW1NR-9C")
    ) u_pll0 (
        .CLKOUT   (clk_144m),
        .LOCK     (pll0_lock),
        .CLKOUTP  (),
        .CLKOUTD  (clk_72m),
        .CLKOUTD3 (clk_48m),
        .RESET    (~por_rst_n),
        .RESET_P  (1'b0),
        .CLKIN    (xtal_27m),
        .CLKFB    (1'b0),
        .FBDSEL   (6'd0),
        .IDSEL    (6'd0),
        .ODSEL    (6'd0),
        .PSDA     (4'd0),
        .DUTYDA   (4'd0),
        .FDLY     (4'd0)
    );

    rPLL #(
        .FCLKIN         ("27"),
        .DYN_IDIV_SEL   ("false"),
        .IDIV_SEL       (2),         // /3 -> 9 MHz
        .DYN_FBDIV_SEL  ("false"),
        .FBDIV_SEL      (13),        // *14 -> 126 MHz TMDS 5x
        .DYN_ODIV_SEL   ("false"),
        .ODIV_SEL       (4),         // VCO = 504 MHz
        .PSDA_SEL       ("0000"),
        .DYN_DA_EN      ("false"),
        .DUTYDA_SEL     ("1000"),
        .CLKOUT_FT_DIR  (1'b1),
        .CLKOUTP_FT_DIR (1'b1),
        .CLKOUT_DLY_STEP(0),
        .CLKOUTP_DLY_STEP(0),
        .CLKFB_SEL      ("internal"),
        .CLKOUT_BYPASS  ("false"),
        .CLKOUTP_BYPASS ("false"),
        .CLKOUTD_BYPASS ("false"),
        .DYN_SDIV_SEL   (2),
        .CLKOUTD_SRC    ("CLKOUT"),
        .CLKOUTD3_SRC   ("CLKOUT"),
        .DEVICE         ("GW1NR-9C")
    ) u_pll1 (
        .CLKOUT   (clk_tmds_5x),
        .LOCK     (pll1_lock),
        .CLKOUTP  (),
        .CLKOUTD  (),
        .CLKOUTD3 (),
        .RESET    (~por_rst_n),
        .RESET_P  (1'b0),
        .CLKIN    (xtal_27m),
        .CLKFB    (1'b0),
        .FBDSEL   (6'd0),
        .IDSEL    (6'd0),
        .ODSEL    (6'd0),
        .PSDA     (4'd0),
        .DUTYDA   (4'd0),
        .FDLY     (4'd0)
    );

    CLKDIV #(
        .DIV_MODE ("5"),
        .GSREN    ("false")
    ) u_clkdiv_pix (
        .CLKOUT (clk_pix),
        .HCLKIN (clk_tmds_5x),
        .RESETN (pll1_lock),
        .CALIB  (1'b0)
    );

    // -------------------------------------------------------------------------
    // 2. Synchronized Resets & Force-Download Pin Latch
    // -------------------------------------------------------------------------
    logic [2:0] rst48_sync, rstpix_sync;
    logic       rst48_n, rstpix_n;
    logic       boot_dl_latched;
    logic       dl_sampled;

    always_ff @(posedge clk_48m or negedge pll0_lock) begin
        if (!pll0_lock) rst48_sync <= 3'b000;
        else            rst48_sync <= {rst48_sync[1:0], 1'b1};
    end
    assign rst48_n = rst48_sync[2];

    always_ff @(posedge clk_pix or negedge pll1_lock) begin
        if (!pll1_lock) rstpix_sync <= 3'b000;
        else            rstpix_sync <= {rstpix_sync[1:0], 1'b1};
    end
    assign rstpix_n = rstpix_sync[2];

    // Latch force-download pin (S2 or Header Pin 25) on reset release
    always_ff @(posedge clk_48m or negedge rst48_n) begin
        if (!rst48_n) begin
            boot_dl_latched <= 1'b0;
            dl_sampled      <= 1'b0;
        end else if (!dl_sampled) begin
            boot_dl_latched <= (~btn_s2_n) | (~ext_boot_dl_n);
            dl_sampled      <= 1'b1;
        end
    end

    // -------------------------------------------------------------------------
    // 3. HDMI 640x480@60 Colorbars -> Gowin DVI_TX
    // -------------------------------------------------------------------------
    logic       hdmi_hs, hdmi_vs, hdmi_de, hdmi_frame_tick;
    logic [7:0] hdmi_r, hdmi_g, hdmi_b;

    hdmi_colorbar u_hdmi_gen (
        .clk_pix    (clk_pix),
        .rst_n      (rstpix_n),
        .hsync      (hdmi_hs),
        .vsync      (hdmi_vs),
        .de         (hdmi_de),
        .rgb_r      (hdmi_r),
        .rgb_g      (hdmi_g),
        .rgb_b      (hdmi_b),
        .frame_tick (hdmi_frame_tick)
    );

    gowin_dvi_tx u_dvi_tx (
        .I_rst_n       (rstpix_n),
        .I_serial_clk  (clk_tmds_5x),
        .I_rgb_clk     (clk_pix),
        .I_rgb_vs      (hdmi_vs),
        .I_rgb_hs      (hdmi_hs),
        .I_rgb_de      (hdmi_de),
        .I_rgb_r       (hdmi_r),
        .I_rgb_g       (hdmi_g),
        .I_rgb_b       (hdmi_b),
        .O_tmds_clk_p  (tmds_clk_p),
        .O_tmds_clk_n  (tmds_clk_n),
        .O_tmds_data_p (tmds_d_p),
        .O_tmds_data_n (tmds_d_n)
    );

    // -------------------------------------------------------------------------
    // 4. 1.14" ST7789 IPS 240x135@30fps Pure-FF 24 MHz SPI Colorbars
    // -------------------------------------------------------------------------
    logic ips_frame_done;

    st7789_init_colorbar #(
        .FAST_SIM   (FAST_SIM),
        .CLK_HZ     (48_000_000),
        .TARGET_FPS (30)
    ) u_st7789 (
        .clk        (clk_48m),
        .rst_n      (rst48_n),
        .lcd_clk    (lcd_clk),
        .lcd_mosi   (lcd_mosi),
        .lcd_cs_n   (lcd_cs_n),
        .lcd_dc     (lcd_dc),
        .lcd_rst_n  (lcd_rst_n),
        .frame_done (ips_frame_done)
    );

    // -------------------------------------------------------------------------
    // 5. BL702 UART0 Loopback
    // -------------------------------------------------------------------------
    logic uart_rx_act, uart_tx_act;

    uart_echo_phase0 #(
        .CLK_HZ (48_000_000),
        .BAUD   (UART_BAUD)
    ) u_uart0 (
        .clk             (clk_48m),
        .rst_n           (rst48_n),
        .boot_dl_latched (boot_dl_latched),
        .rx              (uart0_rx),
        .tx              (uart0_tx),
        .rx_activity     (uart_rx_act),
        .tx_activity     (uart_tx_act)
    );

    // -------------------------------------------------------------------------
    // 6. Status LEDs (Active-Low)
    // -------------------------------------------------------------------------
    logic [24:0] hb_cnt;
    logic        ips_led;
    always_ff @(posedge clk_48m or negedge rst48_n) begin
        if (!rst48_n) begin
            hb_cnt  <= 25'd0;
            ips_led <= 1'b0;
        end else begin
            hb_cnt <= hb_cnt + 25'd1;
            if (ips_frame_done) ips_led <= ~ips_led;
        end
    end

    assign led_n[0] = ~hb_cnt[24];          // Heartbeat (~1.4 Hz)
    assign led_n[1] = ~(pll0_lock & pll1_lock);
    assign led_n[2] = ~boot_dl_latched;     // ON when Force-Download pin latched!
    assign led_n[3] = ~uart_rx_act;
    assign led_n[4] = ~uart_tx_act;
    assign led_n[5] = ~ips_led;             // Toggles at 60 Hz (30 Hz blink) on IPS frames

`ifdef SIMULATION
    assign sim_clk_48m = clk_48m;
    assign sim_clk_pix = clk_pix;
    assign sim_hdmi_vs = hdmi_vs;
    assign sim_hdmi_de = hdmi_de;
    assign sim_hdmi_r  = hdmi_r;
    assign sim_hdmi_g  = hdmi_g;
    assign sim_hdmi_b  = hdmi_b;
`endif
endmodule
