// ZEP-RV32 Full-Chip Hardware Top — Sipeed Tang Nano 9K (GW1NR-LV9QN88PC6/I5, GW1NR-9C)
// Integrates:
//   - rPLL_0 (27 MHz -> 144 MHz / 72 MHz memory_clk -> PSRAM_HS clk_out = 36 MHz sys_clk)
//   - rPLL_1 (27 MHz -> 126 MHz TMDS 5x -> CLKDIV /5 = 25.2 MHz HDMI pixel clock)
//   - Official Gowin PSRAM_Memory_Interface_HS_Top (8 MB internal SiP 64 Mbit PSRAM)
//   - Optional 32 MB external 4x ESP-PSRAM64H (2-Rank x 8-bit Dual-QPI on 11 3.3V pins)
//   - 4 MB P25Q32U SPI Flash (MSPI pins 59..62, 0x3B Dual-Output XIP + Command Mode)
//   - Onboard TF Card SPI (Pins 36..39, mainline Linux mmc_spi)
//   - BL702 Single-USB-C UART0 (Pins 17/18, up to 3 Mbps) + GW_JTAG ER1/ER2 OpenOCD GDB
//   - Dual Independent Displays: HDMI 640x480@60 (/dev/fb0) + 1.14" ST7789 IPS (/dev/fb1)
module zeprv_tangnano9k_top #(
    parameter bit    DUAL_ISSUE            = 1'b0,
    parameter bit    ENABLE_BTB            = 1'b0,
    parameter bit    ENABLE_EXT_QSPI_PSRAM = 1'b1,
    parameter int    SYS_CLK_HZ            = 36_000_000,
    parameter string BOOTROM_HEX           = "/Users/akira/zeprv/sw/bootrom/bootrom.hex"
) (
    input  logic        xtal_27m,
    input  logic        btn_s1_n,       // Reset button (Bank 3 1.8V, active low)
    input  logic        btn_s2_n,       // Force-Download button (Bank 3 1.8V, active low)
    input  logic        ext_boot_dl_n,  // External Force-Download Pin 25 (3.3V, active low)
    output logic [5:0]  led_n,          // 6 Onboard LEDs (Bank 3 1.8V, active low)

    // BL702 UART0 (Console + 3 Mbps Loader)
    output logic        uart0_tx,
    input  logic        uart0_rx,

    // 32 Mbit P25Q32U SPI Flash (MSPI pins 59..62, 0x3B Dual-Output XIP)
    output logic        flash_sclk,
    output logic        flash_cs_n,
    inout  wire         flash_io0,
    input  logic        flash_io1,

    // Onboard TF Card Slot (SPI Mode, Pins 36..39)
    output logic        sd_sclk,
    output logic        sd_mosi,
    output logic        sd_cs_n,
    input  logic        sd_miso,

    // HDMI TMDS Differential Outputs (Pins 68..75)
    output logic        tmds_clk_p,
    output logic        tmds_clk_n,
    output logic [2:0]  tmds_d_p,
    output logic [2:0]  tmds_d_n,

    // 1.14" ST7789 IPS (Pins 76, 77, 48, 49, 47)
    output logic        lcd_clk,
    output logic        lcd_mosi,
    output logic        lcd_cs_n,
    output logic        lcd_dc,
    output logic        lcd_rst_n,

    // Header GPIO & Advanced Timer 4-Ch PWM
    inout  wire  [1:0]  ext_gpio,
    output logic [3:0]  pwm_out,

    // External 32 MB 4x ESP-PSRAM64H (2-Rank x 8-bit Dual-QPI, 11 3.3V pins)
    output logic        qpsram_clk,
    output logic        qpsram_ce0_n,
    output logic        qpsram_ce1_n,
    inout  wire  [7:0]  qpsram_io,

    // Dedicated GW1NR-9C SiP 64 Mbit PSRAM Ports (auto-placed by Gowin P&R!)
    output wire  [1:0]  O_psram_ck,
    output wire  [1:0]  O_psram_ck_n,
    inout  wire  [15:0] IO_psram_dq,
    inout  wire  [1:0]  IO_psram_rwds,
    output wire  [1:0]  O_psram_cs_n,
    output wire  [1:0]  O_psram_reset_n
);
    // -------------------------------------------------------------------------
    // 1. Power-On Reset + Dual rPLL Clocking (27 MHz -> 72/36 MHz & 126/25.2 MHz)
    // -------------------------------------------------------------------------
    logic [7:0] por_cnt = 8'd0;
    always_ff @(posedge xtal_27m) begin
        if (!btn_s1_n) por_cnt <= 8'd0;
        else if (por_cnt != 8'hFF) por_cnt <= por_cnt + 8'd1;
    end
    wire por_rst_n = (por_cnt == 8'hFF) & btn_s1_n;

    logic clk_144m, clk_mem_72m, pll0_lock;
    logic clk_tmds_5x, clk_pix, pll1_lock;
    logic sys_clk; // Driven directly by PSRAM_HS clk_out (= memory_clk / 2 = 36 MHz!)

    rPLL #(
        .FCLKIN         ("27"),
        .DYN_IDIV_SEL   ("false"),
        .IDIV_SEL       (2),         // /3 -> 9 MHz PFD
        .DYN_FBDIV_SEL  ("false"),
        .FBDIV_SEL      (7),         // *8 -> 72 MHz CLKOUT (direct HCLK to PSRAM_HS!)
        .DYN_ODIV_SEL   ("false"),
        .ODIV_SEL       (8),         // VCO = 576 MHz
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
    ) u_pll0 (
        .CLKOUT   (clk_mem_72m),
        .LOCK     (pll0_lock),
        .CLKOUTP  (),
        .CLKOUTD  (clk_144m),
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
    // 2. Official Gowin PSRAM_HS (8 MB SiP PSRAM, clk_out = 36 MHz sys_clk!)
    // -------------------------------------------------------------------------
    logic        psram_init_calib, psram_cmd_rdy;
    logic        psram_cmd, psram_cmd_en;
    logic [20:0] psram_addr;
    logic [63:0] psram_wr_data, psram_rd_data;
    logic [7:0]  psram_data_mask;
    logic        psram_rd_data_valid;

    PSRAM_Memory_Interface_HS_Top u_psram_hs (
        .clk             (xtal_27m),
        .memory_clk      (clk_mem_72m),
        .pll_lock        (pll0_lock),
        .rst_n           (por_rst_n),
        .O_psram_ck      (O_psram_ck),
        .O_psram_ck_n    (O_psram_ck_n),
        .IO_psram_dq     (IO_psram_dq),
        .IO_psram_rwds   (IO_psram_rwds),
        .O_psram_cs_n    (O_psram_cs_n),
        .O_psram_reset_n (O_psram_reset_n),
        .wr_data         (psram_wr_data),
        .rd_data         (psram_rd_data),
        .rd_data_valid   (psram_rd_data_valid),
        .addr            (psram_addr),
        .cmd             (psram_cmd),
        .cmd_en          (psram_cmd_en),
        .cmd_rdy         (psram_cmd_rdy),
        .init_calib      (psram_init_calib),
        .clk_out         (sys_clk),
        .data_mask       (psram_data_mask)
    );

    // Synchronized resets
    logic [2:0] rst_sys_sync, rst_pix_sync;
    always_ff @(posedge sys_clk or negedge pll0_lock) begin
        if (!pll0_lock) rst_sys_sync <= 3'b000;
        else            rst_sys_sync <= {rst_sys_sync[1:0], por_rst_n};
    end
    wire sys_rst_n = rst_sys_sync[2];

    always_ff @(posedge clk_pix or negedge pll1_lock) begin
        if (!pll1_lock) rst_pix_sync <= 3'b000;
        else            rst_pix_sync <= {rst_pix_sync[1:0], por_rst_n};
    end
    wire pix_rst_n = rst_pix_sync[2];

    // -------------------------------------------------------------------------
    // 3. Bidirectional IOBUFs (Flash IO0, 4x ESP-PSRAM64H IO[7:0], Ext GPIO)
    // -------------------------------------------------------------------------
    logic       flash_io0_o, flash_io0_oe, flash_io0_i;
    IOBUF u_iobuf_flash_io0 (
        .O   (flash_io0_i),
        .IO  (flash_io0),
        .I   (flash_io0_o),
        .OEN (~flash_io0_oe)
    );

    logic [7:0] qpsram_io_o, qpsram_io_oe, qpsram_io_i;
    genvar gi;
    generate
        for (gi = 0; gi < 8; gi++) begin : g_qpsram_io
            IOBUF u_iobuf_qpsram (
                .O   (qpsram_io_i[gi]),
                .IO  (qpsram_io[gi]),
                .I   (qpsram_io_o[gi]),
                .OEN (~qpsram_io_oe[gi])
            );
        end
    endgenerate

    logic [15:0] gpio_out, gpio_oe, gpio_in;
    generate
        for (gi = 0; gi < 2; gi++) begin : g_ext_gpio
            IOBUF u_iobuf_gpio (
                .O   (gpio_in[6 + gi]),
                .IO  (ext_gpio[gi]),
                .I   (gpio_out[6 + gi]),
                .OEN (~gpio_oe[6 + gi])
            );
        end
    endgenerate
    assign gpio_in[5:0]  = 6'd0;
    assign gpio_in[15:8] = 8'd0;

    // -------------------------------------------------------------------------
    // 4. Debug Interface (GW1NR-9C lacks user GW_JTAG primitive -> tie idle;
    //    BL702 single-USB-C provides FPGA JTAG programming + 3 Mbps UART0 console/loader!)
    // -------------------------------------------------------------------------
    wire jtag_tck = 1'b0, jtag_tdi = 1'b0, jtag_sh_cap = 1'b0, jtag_upd = 1'b0;
    wire jtag_er1 = 1'b0, jtag_er2 = 1'b0;
    logic jtag_tdo_er1, jtag_tdo_er2;

    // -------------------------------------------------------------------------
    // 5. ZEP-RV32 Complete Linux-Capable Dual-Display SoC Core
    // -------------------------------------------------------------------------
    logic       vid_hsync, vid_vsync, vid_de;
    logic [7:0] vid_r, vid_g, vid_b;
    logic [1:0] perf_retire;

    zeprv_soc #(
        .DUAL_ISSUE            (DUAL_ISSUE),
        .ENABLE_BTB            (ENABLE_BTB),
        .ENABLE_EXT_QSPI_PSRAM (ENABLE_EXT_QSPI_PSRAM),
        .SYS_CLK_HZ            (SYS_CLK_HZ),
        .BOOTROM_HEX           (BOOTROM_HEX)
    ) u_soc (
        .sys_clk               (sys_clk),
        .sys_rst_n             (sys_rst_n),
        .pix_clk               (clk_pix),
        .pix_rst_n             (pix_rst_n),

        .boot_dl_n_i           (btn_s2_n & ext_boot_dl_n),

        .uart0_tx_o            (uart0_tx),
        .uart0_rx_i            (uart0_rx),

        .flash_sclk_o          (flash_sclk),
        .flash_cs_n_o          (flash_cs_n),
        .flash_io0_o           (flash_io0_o),
        .flash_io0_oe          (flash_io0_oe),
        .flash_io0_i           (flash_io0_i),
        .flash_io1_i           (flash_io1),

        .sd_sclk_o             (sd_sclk),
        .sd_mosi_o             (sd_mosi),
        .sd_miso_i             (sd_miso),
        .sd_cs_n_o             (sd_cs_n),

        .lcd_clk_o             (lcd_clk),
        .lcd_mosi_o            (lcd_mosi),
        .lcd_cs_n_o            (lcd_cs_n),
        .lcd_dc_o              (lcd_dc),
        .lcd_rst_n_o           (lcd_rst_n),

        .vid_hsync_o           (vid_hsync),
        .vid_vsync_o           (vid_vsync),
        .vid_de_o              (vid_de),
        .vid_r_o               (vid_r),
        .vid_g_o               (vid_g),
        .vid_b_o               (vid_b),

        .gpio_out_o            (gpio_out),
        .gpio_oe_o             (gpio_oe),
        .gpio_in_i             (gpio_in),
        .pwm_out_o             (pwm_out),
        .cap_in_i              (gpio_in[7:6]),

        .psram_init_calib_i    (psram_init_calib),
        .psram_cmd_rdy_i       (psram_cmd_rdy),
        .psram_cmd_o           (psram_cmd),
        .psram_cmd_en_o        (psram_cmd_en),
        .psram_addr_o          (psram_addr),
        .psram_wr_data_o       (psram_wr_data),
        .psram_data_mask_o     (psram_data_mask),
        .psram_rd_data_i       (psram_rd_data),
        .psram_rd_data_valid_i (psram_rd_data_valid),

        .qpsram_clk_o          (qpsram_clk),
        .qpsram_ce0_n_o        (qpsram_ce0_n),
        .qpsram_ce1_n_o        (qpsram_ce1_n),
        .qpsram_io_o           (qpsram_io_o),
        .qpsram_io_oe          (qpsram_io_oe),
        .qpsram_io_i           (qpsram_io_i),

        .jtag_tck_i            (jtag_tck),
        .jtag_tdi_i            (jtag_tdi),
        .jtag_shift_i          (jtag_sh_cap),
        .jtag_capture_i        (1'b0),
        .jtag_update_i         (jtag_upd),
        .jtag_sel_er1_i        (jtag_er1),
        .jtag_sel_er2_i        (jtag_er2),
        .jtag_tdo_er1_o        (jtag_tdo_er1),
        .jtag_tdo_er2_o        (jtag_tdo_er2),

        .perf_retire_o         (perf_retire)
    );

    // -------------------------------------------------------------------------
    // 6. HDMI TMDS Serializer (Proven Phase 0 Gowin OSER10 + ELVDS_OBUF!)
    // -------------------------------------------------------------------------
    gowin_dvi_tx u_dvi_tx (
        .I_rst_n       (pix_rst_n),
        .I_serial_clk  (clk_tmds_5x),
        .I_rgb_clk     (clk_pix),
        .I_rgb_vs      (vid_vsync),
        .I_rgb_hs      (vid_hsync),
        .I_rgb_de      (vid_de),
        .I_rgb_r       (vid_r),
        .I_rgb_g       (vid_g),
        .I_rgb_b       (vid_b),
        .O_tmds_clk_p  (tmds_clk_p),
        .O_tmds_clk_n  (tmds_clk_n),
        .O_tmds_data_p (tmds_d_p),
        .O_tmds_data_n (tmds_d_n)
    );

    // -------------------------------------------------------------------------
    // 7. Onboard LEDs (Active-Low: LED0=Heartbeat, LED1=PSRAM Calib, LED2..5=GPIO)
    // -------------------------------------------------------------------------
    logic [24:0] hb_cnt;
    always_ff @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) hb_cnt <= 25'd0;
        else            hb_cnt <= hb_cnt + 25'd1;
    end
    assign led_n[0]   = ~hb_cnt[24];
    assign led_n[1]   = ~psram_init_calib;
    assign led_n[5:2] = ~(gpio_out[5:2] & gpio_oe[5:2]);
endmodule
