// ZEP-RV32 Complete Linux-Capable Dual-Display FPGA SoC Core (`zeprv_soc`)
// Portable between Verilator Full-Chip Simulation (L2) and Gowin GW1NR-9C Hardware Top (L3).
// - CPU: zeprv_core (RV32IMAC_Zicsr_Zifencei + Sv32 MMU + VIPT 8KB I$ / 4KB D$ + 128-entry BTB)
// - Interconnect: Standard AMBA AXI4 (4x5 sparse crossbar) + AMBA APB3 (12 slaves from soc_cfg_pkg)
// - Memory: 4 KB BootROM + 8 MB SiP PSRAM + optional 32 MB 4x ESP-PSRAM64H + 4 MB 0x3B Dual-XIP Flash
// - Peripherals: CLINT, 16-src PLIC, NS16550A UART0 (3 Mbps) + Hardware Rescue Bridge, SysCtrl,
//   GPIO, Advanced Timer (4-ch PWM + Dead-time + Capture), SPI1-SD (mmc_spi), 2-ch AXI4 DMA,
//   HDMI 640x480@60 FB0 Scanout, ST7789 1.14" IPS FB1 Autonomous Scanout, GW_JTAG RISC-V DM!
module zeprv_soc #(
    parameter bit    DUAL_ISSUE            = 1'b0,
    parameter bit    ENABLE_BTB            = 1'b0,
    parameter bit    ENABLE_EXT_QSPI_PSRAM = 1'b1,
    parameter bit    ENABLE_UART_RESCUE    = 1'b0,
    parameter bit    ENABLE_DM             = 1'b0,
    parameter int    SYS_CLK_HZ            = 36_000_000,
    parameter string BOOTROM_HEX           = ""
) (
    input  logic        sys_clk,
    input  logic        sys_rst_n,
    input  logic        pix_clk,
    input  logic        pix_rst_n,

    // Force-Download Pin (S2 & ext_boot_dl_n, active-low)
    input  logic        boot_dl_n_i,

    // BL702 UART0 (Pin 17 TX, Pin 18 RX)
    output logic        uart0_tx_o,
    input  logic        uart0_rx_i,

    // SPI0 Flash (MSPI Pins 59..62, 0x3B Dual-Output XIP + Command Mode)
    output logic        flash_sclk_o,
    output logic        flash_cs_n_o,
    output logic        flash_io0_o,
    output logic        flash_io0_oe,
    input  logic        flash_io0_i,
    input  logic        flash_io1_i,

    // SPI1 TF Card (Pins 36..39, Linux mmc_spi)
    output logic        sd_sclk_o,
    output logic        sd_mosi_o,
    input  logic        sd_miso_i,
    output logic        sd_cs_n_o,

    // 1.14" ST7789 IPS (Pins 76, 77, 48, 49, 47)
    output logic        lcd_clk_o,
    output logic        lcd_mosi_o,
    output logic        lcd_cs_n_o,
    output logic        lcd_dc_o,
    output logic        lcd_rst_n_o,

    // HDMI Video Stream (25.2 MHz pix_clk -> gowin_dvi_tx)
    output logic        vid_hsync_o,
    output logic        vid_vsync_o,
    output logic        vid_de_o,
    output logic [7:0]  vid_r_o,
    output logic [7:0]  vid_g_o,
    output logic [7:0]  vid_b_o,

    // GPIO & Advanced Timer PWM/Capture
    output logic [15:0] gpio_out_o,
    output logic [15:0] gpio_oe_o,
    input  logic [15:0] gpio_in_i,
    output logic [3:0]  pwm_out_o,
    input  logic [1:0]  cap_in_i,

    // Internal 8 MB SiP PSRAM Native Interface (to Gowin PSRAM_HS or Sim Model)
    input  logic        psram_init_calib_i,
    input  logic        psram_cmd_rdy_i,
    output logic        psram_cmd_o,
    output logic        psram_cmd_en_o,
    output logic [20:0] psram_addr_o,
    output logic [63:0] psram_wr_data_o,
    output logic [7:0]  psram_data_mask_o,
    input  logic [63:0] psram_rd_data_i,
    input  logic        psram_rd_data_valid_i,

    // External 32 MB 4x ESP-PSRAM64H (2-Rank x 8-bit Dual-QPI)
    output logic        qpsram_clk_o,
    output logic        qpsram_ce0_n_o,
    output logic        qpsram_ce1_n_o,
    output logic [7:0]  qpsram_io_o,
    output logic [7:0]  qpsram_io_oe,
    input  logic [7:0]  qpsram_io_i,

    // GW_JTAG ER1/ER2 Tunnel (BL702 OpenOCD GDB)
    input  logic        jtag_tck_i,
    input  logic        jtag_tdi_i,
    input  logic        jtag_shift_i,
    input  logic        jtag_capture_i,
    input  logic        jtag_update_i,
    input  logic        jtag_sel_er1_i,
    input  logic        jtag_sel_er2_i,
    output logic        jtag_tdo_er1_o,
    output logic        jtag_tdo_er2_o,

    // Telemetry
    output logic [1:0]  perf_retire_o
);
    import soc_cfg_pkg::*;

    localparam int MTIME_DIV    = (SYS_CLK_HZ >= 1_000_000) ? (SYS_CLK_HZ / 1_000_000) : 1;
    localparam int UART_DEF_DIV = (SYS_CLK_HZ + (16 * 115200) / 2) / (16 * 115200);
    localparam logic [7:0] SYS_MHZ_U8 = 8'(SYS_CLK_HZ / 1_000_000);

    // -------------------------------------------------------------------------
    // Force-Download Pin Latch (sampled on reset release!)
    // -------------------------------------------------------------------------
    logic boot_dl_latched_r, boot_dl_sampled_r;
    always_ff @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            boot_dl_latched_r <= 1'b0;
            boot_dl_sampled_r <= 1'b0;
        end else if (!boot_dl_sampled_r) begin
            boot_dl_latched_r <= ~boot_dl_n_i; // Active-low S2 / Pin 25 -> 1 = Force Download!
            boot_dl_sampled_r <= 1'b1;
        end
    end

    // CPU Reset & Halt aggregation (SysCtrl soft-reset + UART Rescue + GW_JTAG DM)
    logic cpu_soft_rst, rsc_cpu_halt, rsc_cpu_rst, dm_halt_req, dm_ndmreset, cpu_halted;
    wire  cpu_rst_n = sys_rst_n && !cpu_soft_rst && !rsc_cpu_rst && !dm_ndmreset;

    // -------------------------------------------------------------------------
    // AXI4 Crossbar Wires (4 Masters x 5 Slaves)
    // -------------------------------------------------------------------------
    localparam int NM = ENABLE_UART_RESCUE ? 4 : 3;
    localparam int NS = N_AXI_SLAVES;

    logic [NM-1:0]       m_awvalid, m_awready, m_wvalid, m_wready, m_wlast, m_bvalid, m_bready;
    logic [NM-1:0][31:0] m_awaddr, m_wdata;
    logic [NM-1:0][7:0]  m_awlen;
    logic [NM-1:0][2:0]  m_awsize;
    logic [NM-1:0][1:0]  m_awburst, m_bresp;
    logic [NM-1:0][3:0]  m_wstrb;

    logic [NM-1:0]       m_arvalid, m_arready, m_rvalid, m_rready, m_rlast;
    logic [NM-1:0][31:0] m_araddr, m_rdata;
    logic [NM-1:0][7:0]  m_arlen;
    logic [NM-1:0][2:0]  m_arsize;
    logic [NM-1:0][1:0]  m_arburst, m_rresp;

    logic [NS-1:0]       s_awvalid, s_awready, s_wvalid, s_wready, s_bvalid, s_bready;
    logic [31:0]         s_awaddr, s_wdata;
    logic [7:0]          s_awlen;
    logic [2:0]          s_awsize;
    logic [1:0]          s_awburst;
    logic [3:0]          s_wstrb;
    logic                s_wlast;
    logic [NS-1:0][1:0]  s_bresp;

    logic [NS-1:0]       s_arvalid, s_arready, s_rvalid, s_rready, s_rlast;
    logic [31:0]         s_araddr;
    logic [7:0]          s_arlen;
    logic [2:0]          s_arsize;
    logic [1:0]          s_arburst;
    logic [NS-1:0][31:0] s_rdata;
    logic [NS-1:0][1:0]  s_rresp;

    // Tie off unused write channels on read-only M0 (HDMI)
    assign m_awvalid[0] = 1'b0;
    assign m_awaddr[0]  = 32'd0;
    assign m_awlen[0]   = 8'd0;
    assign m_awsize[0]  = 3'b010;
    assign m_awburst[0] = 2'b01;
    assign m_wvalid[0]  = 1'b0;
    assign m_wdata[0]   = 32'd0;
    assign m_wstrb[0]   = 4'd0;
    assign m_wlast[0]   = 1'b1;
    assign m_bready[0]  = 1'b1;

    // -------------------------------------------------------------------------
    // 1. ZEP-RV32 CPU Core + AXI4 Master M2
    // -------------------------------------------------------------------------
    logic        irq_m_soft, irq_m_timer, irq_m_ext, irq_s_ext;
    logic [63:0] mtime;
    logic        c_bus_req, c_bus_we, c_bus_gnt, c_bus_rvalid, c_bus_err;
    logic [31:0] c_bus_addr, c_bus_wdata, c_bus_rdata;
    logic [3:0]  c_bus_wstrb;
    logic [2:0]  c_bus_len;

    zeprv_core #(
        .RESET_PC   (32'h0000_0000), // Boot from 4 KB BSRAM BootROM!
        .DUAL_ISSUE (DUAL_ISSUE),
        .ENABLE_BTB (ENABLE_BTB)
    ) u_core (
        .clk               (sys_clk),
        .rst_n             (cpu_rst_n),
        .irq_m_soft_i      (irq_m_soft),
        .irq_m_timer_i     (irq_m_timer),
        .irq_m_ext_i       (irq_m_ext),
        .irq_s_ext_i       (irq_s_ext),
        .mtime_i           (mtime),
        .dbg_halt_req_i    (dm_halt_req || rsc_cpu_halt),
        .dbg_halted_o      (cpu_halted),
        .bus_req_o         (c_bus_req),
        .bus_we_o          (c_bus_we),
        .bus_addr_o        (c_bus_addr),
        .bus_wdata_o       (c_bus_wdata),
        .bus_wstrb_o       (c_bus_wstrb),
        .bus_len_o         (c_bus_len),
        .bus_gnt_i         (c_bus_gnt),
        .bus_rvalid_i      (c_bus_rvalid),
        .bus_rdata_i       (c_bus_rdata),
        .bus_err_i         (c_bus_err),
        .perf_retire_o     (perf_retire_o),
        .perf_ic_hit_o     (),
        .perf_ic_miss_o    (),
        .perf_dc_hit_o     (),
        .perf_dc_miss_o    (),
        .perf_br_mispred_o ()
`ifdef SIMULATION
        ,
        .sim_st_commit_o   (),
        .sim_st_pa_o       (),
        .sim_st_wdata_o    ()
`endif
    );

    core_to_axi4 u_core_axi (
        .clk           (sys_clk),
        .rst_n         (cpu_rst_n),
        .bus_req_i     (c_bus_req),
        .bus_we_i      (c_bus_we),
        .bus_addr_i    (c_bus_addr),
        .bus_wdata_i   (c_bus_wdata),
        .bus_wstrb_i   (c_bus_wstrb),
        .bus_len_i     (c_bus_len),
        .bus_gnt_o     (c_bus_gnt),
        .bus_rvalid_o  (c_bus_rvalid),
        .bus_rdata_o   (c_bus_rdata),
        .bus_err_o     (c_bus_err),
        .m_axi_awvalid (m_awvalid[2]),
        .m_axi_awready (m_awready[2]),
        .m_axi_awaddr  (m_awaddr[2]),
        .m_axi_awlen   (m_awlen[2]),
        .m_axi_awsize  (m_awsize[2]),
        .m_axi_awburst (m_awburst[2]),
        .m_axi_wvalid  (m_wvalid[2]),
        .m_axi_wready  (m_wready[2]),
        .m_axi_wdata   (m_wdata[2]),
        .m_axi_wstrb   (m_wstrb[2]),
        .m_axi_wlast   (m_wlast[2]),
        .m_axi_bvalid  (m_bvalid[2]),
        .m_axi_bready  (m_bready[2]),
        .m_axi_bresp   (m_bresp[2]),
        .m_axi_arvalid (m_arvalid[2]),
        .m_axi_arready (m_arready[2]),
        .m_axi_araddr  (m_araddr[2]),
        .m_axi_arlen   (m_arlen[2]),
        .m_axi_arsize  (m_arsize[2]),
        .m_axi_arburst (m_arburst[2]),
        .m_axi_rvalid  (m_rvalid[2]),
        .m_axi_rready  (m_rready[2]),
        .m_axi_rdata   (m_rdata[2]),
        .m_axi_rresp   (m_rresp[2]),
        .m_axi_rlast   (m_rlast[2])
    );

    // -------------------------------------------------------------------------
    // 2. Standard AMBA AXI4 4x5 Crossbar + AXI4->APB3 Bridge + APB3 Interconnect
    // -------------------------------------------------------------------------
    axi4_xbar #(.NM(NM), .NS(NS)) u_axi_xbar (
        .clk       (sys_clk),
        .rst_n     (sys_rst_n),
        .m_awvalid (m_awvalid), .m_awready (m_awready), .m_awaddr  (m_awaddr),
        .m_awlen   (m_awlen),   .m_awsize  (m_awsize),  .m_awburst (m_awburst),
        .m_wvalid  (m_wvalid),  .m_wready  (m_wready),  .m_wdata   (m_wdata),
        .m_wstrb   (m_wstrb),   .m_wlast   (m_wlast),
        .m_bvalid  (m_bvalid),  .m_bready  (m_bready),  .m_bresp   (m_bresp),
        .m_arvalid (m_arvalid), .m_arready (m_arready), .m_araddr  (m_araddr),
        .m_arlen   (m_arlen),   .m_arsize  (m_arsize),  .m_arburst (m_arburst),
        .m_rvalid  (m_rvalid),  .m_rready  (m_rready),  .m_rdata   (m_rdata),
        .m_rresp   (m_rresp),   .m_rlast   (m_rlast),
        .s_awvalid (s_awvalid), .s_awready (s_awready), .s_awaddr  (s_awaddr),
        .s_awlen   (s_awlen),   .s_awsize  (s_awsize),  .s_awburst (s_awburst),
        .s_wvalid  (s_wvalid),  .s_wready  (s_wready),  .s_wdata   (s_wdata),
        .s_wstrb   (s_wstrb),   .s_wlast   (s_wlast),
        .s_bvalid  (s_bvalid),  .s_bready  (s_bready),  .s_bresp   (s_bresp),
        .s_arvalid (s_arvalid), .s_arready (s_arready), .s_araddr  (s_araddr),
        .s_arlen   (s_arlen),   .s_arsize  (s_arsize),  .s_arburst (s_arburst),
        .s_rvalid  (s_rvalid),  .s_rready  (s_rready),  .s_rdata   (s_rdata),
        .s_rresp   (s_rresp),   .s_rlast   (s_rlast)
    );

    logic [31:0] apb_m_paddr, apb_m_pwdata, apb_m_prdata;
    logic        apb_m_psel, apb_m_penable, apb_m_pwrite, apb_m_pready, apb_m_pslverr;
    logic [3:0]  apb_m_pstrb;

    axi4_to_apb3 u_axi2apb (
        .clk           (sys_clk),
        .rst_n         (sys_rst_n),
        .s_axi_awvalid (s_awvalid[AXI_S_APB_BRIDGE]), .s_axi_awready (s_awready[AXI_S_APB_BRIDGE]),
        .s_axi_awaddr  (s_awaddr),                    .s_axi_awlen   (s_awlen),
        .s_axi_awsize  (s_awsize),                    .s_axi_awburst (s_awburst),
        .s_axi_wvalid  (s_wvalid[AXI_S_APB_BRIDGE]),  .s_axi_wready  (s_wready[AXI_S_APB_BRIDGE]),
        .s_axi_wdata   (s_wdata),                     .s_axi_wstrb   (s_wstrb),
        .s_axi_wlast   (s_wlast),
        .s_axi_bvalid  (s_bvalid[AXI_S_APB_BRIDGE]),  .s_axi_bready  (s_bready[AXI_S_APB_BRIDGE]),
        .s_axi_bresp   (s_bresp[AXI_S_APB_BRIDGE]),
        .s_axi_arvalid (s_arvalid[AXI_S_APB_BRIDGE]), .s_axi_arready (s_arready[AXI_S_APB_BRIDGE]),
        .s_axi_araddr  (s_araddr),                    .s_axi_arlen   (s_arlen),
        .s_axi_arsize  (s_arsize),                    .s_axi_arburst (s_arburst),
        .s_axi_rvalid  (s_rvalid[AXI_S_APB_BRIDGE]),  .s_axi_rready  (s_rready[AXI_S_APB_BRIDGE]),
        .s_axi_rdata   (s_rdata[AXI_S_APB_BRIDGE]),   .s_axi_rresp   (s_rresp[AXI_S_APB_BRIDGE]),
        .s_axi_rlast   (s_rlast[AXI_S_APB_BRIDGE]),
        .m_apb_paddr   (apb_m_paddr),   .m_apb_psel    (apb_m_psel),
        .m_apb_penable (apb_m_penable), .m_apb_pwrite  (apb_m_pwrite),
        .m_apb_pwdata  (apb_m_pwdata),  .m_apb_pstrb   (apb_m_pstrb),
        .m_apb_prdata  (apb_m_prdata),  .m_apb_pready  (apb_m_pready),
        .m_apb_pslverr (apb_m_pslverr)
    );

    logic [N_APB_SLAVES-1:0]       apb_psel, apb_pready, apb_pslverr;
    logic [31:0]                   apb_paddr, apb_pwdata;
    logic                          apb_penable, apb_pwrite;
    logic [3:0]                    apb_pstrb;
    logic [N_APB_SLAVES-1:0][31:0] apb_prdata;

    apb3_intercon #(.N(N_APB_SLAVES)) u_apb_intercon (
        .m_paddr   (apb_m_paddr),  .m_psel    (apb_m_psel),   .m_penable (apb_m_penable),
        .m_pwrite  (apb_m_pwrite), .m_pwdata  (apb_m_pwdata), .m_pstrb   (apb_m_pstrb),
        .m_prdata  (apb_m_prdata), .m_pready  (apb_m_pready), .m_pslverr (apb_m_pslverr),
        .s_psel    (apb_psel),     .s_paddr   (apb_paddr),    .s_penable (apb_penable),
        .s_pwrite  (apb_pwrite),   .s_pwdata  (apb_pwdata),   .s_pstrb   (apb_pstrb),
        .s_prdata  (apb_prdata),   .s_pready  (apb_pready),   .s_pslverr (apb_pslverr)
    );

    // -------------------------------------------------------------------------
    // 3. AXI4 Slaves: S0 BootROM, S2 Flash XIP, S3 Internal PSRAM, S4 Ext QPI PSRAM
    // -------------------------------------------------------------------------
    bootrom_axi4 #(.INIT_HEX(BOOTROM_HEX)) u_bootrom (
        .clk           (sys_clk),                    .rst_n         (sys_rst_n),
        .s_axi_awvalid (s_awvalid[AXI_S_BOOTROM]),   .s_axi_awready (s_awready[AXI_S_BOOTROM]),
        .s_axi_awaddr  (s_awaddr),                   .s_axi_awlen   (s_awlen),
        .s_axi_awsize  (s_awsize),                   .s_axi_awburst (s_awburst),
        .s_axi_wvalid  (s_wvalid[AXI_S_BOOTROM]),    .s_axi_wready  (s_wready[AXI_S_BOOTROM]),
        .s_axi_wdata   (s_wdata),                    .s_axi_wstrb   (s_wstrb),
        .s_axi_wlast   (s_wlast),
        .s_axi_bvalid  (s_bvalid[AXI_S_BOOTROM]),    .s_axi_bready  (s_bready[AXI_S_BOOTROM]),
        .s_axi_bresp   (s_bresp[AXI_S_BOOTROM]),
        .s_axi_arvalid (s_arvalid[AXI_S_BOOTROM]),   .s_axi_arready (s_arready[AXI_S_BOOTROM]),
        .s_axi_araddr  (s_araddr),                   .s_axi_arlen   (s_arlen),
        .s_axi_arsize  (s_arsize),                   .s_axi_arburst (s_arburst),
        .s_axi_rvalid  (s_rvalid[AXI_S_BOOTROM]),    .s_axi_rready  (s_rready[AXI_S_BOOTROM]),
        .s_axi_rdata   (s_rdata[AXI_S_BOOTROM]),     .s_axi_rresp   (s_rresp[AXI_S_BOOTROM]),
        .s_axi_rlast   (s_rlast[AXI_S_BOOTROM])
    );

    logic irq_spi0_xip;
    spi_xip u_spi_xip (
        .clk           (sys_clk),                    .rst_n         (sys_rst_n),
        .s_axi_awvalid (s_awvalid[AXI_S_FLASH_XIP]), .s_axi_awready (s_awready[AXI_S_FLASH_XIP]),
        .s_axi_awaddr  (s_awaddr),                   .s_axi_awlen   (s_awlen),
        .s_axi_awsize  (s_awsize),                   .s_axi_awburst (s_awburst),
        .s_axi_wvalid  (s_wvalid[AXI_S_FLASH_XIP]),  .s_axi_wready  (s_wready[AXI_S_FLASH_XIP]),
        .s_axi_wdata   (s_wdata),                    .s_axi_wstrb   (s_wstrb),
        .s_axi_wlast   (s_wlast),
        .s_axi_bvalid  (s_bvalid[AXI_S_FLASH_XIP]),  .s_axi_bready  (s_bready[AXI_S_FLASH_XIP]),
        .s_axi_bresp   (s_bresp[AXI_S_FLASH_XIP]),
        .s_axi_arvalid (s_arvalid[AXI_S_FLASH_XIP]), .s_axi_arready (s_arready[AXI_S_FLASH_XIP]),
        .s_axi_araddr  (s_araddr),                   .s_axi_arlen   (s_arlen),
        .s_axi_arsize  (s_arsize),                   .s_axi_arburst (s_arburst),
        .s_axi_rvalid  (s_rvalid[AXI_S_FLASH_XIP]),  .s_axi_rready  (s_rready[AXI_S_FLASH_XIP]),
        .s_axi_rdata   (s_rdata[AXI_S_FLASH_XIP]),   .s_axi_rresp   (s_rresp[AXI_S_FLASH_XIP]),
        .s_axi_rlast   (s_rlast[AXI_S_FLASH_XIP]),
        .psel          (apb_psel[APB_S_SPI0_XIP_CTRL]),
        .penable       (apb_penable), .pwrite (apb_pwrite), .paddr (apb_paddr),
        .pwdata        (apb_pwdata),  .pstrb  (apb_pstrb),
        .prdata        (apb_prdata[APB_S_SPI0_XIP_CTRL]),
        .pready        (apb_pready[APB_S_SPI0_XIP_CTRL]),
        .pslverr       (apb_pslverr[APB_S_SPI0_XIP_CTRL]),
        .irq_o         (irq_spi0_xip),
        .flash_sclk_o  (flash_sclk_o), .flash_cs_n_o (flash_cs_n_o),
        .flash_io0_o   (flash_io0_o),  .flash_io0_oe (flash_io0_oe),
        .flash_io0_i   (flash_io0_i),  .flash_io1_i  (flash_io1_i)
    );

    psram_axi4 u_psram_int (
        .clk                   (sys_clk),                    .rst_n         (sys_rst_n),
        .s_axi_awvalid         (s_awvalid[AXI_S_PSRAM_INT]), .s_axi_awready (s_awready[AXI_S_PSRAM_INT]),
        .s_axi_awaddr          (s_awaddr),                   .s_axi_awlen   (s_awlen),
        .s_axi_awsize          (s_awsize),                   .s_axi_awburst (s_awburst),
        .s_axi_wvalid          (s_wvalid[AXI_S_PSRAM_INT]),  .s_axi_wready  (s_wready[AXI_S_PSRAM_INT]),
        .s_axi_wdata           (s_wdata),                    .s_axi_wstrb   (s_wstrb),
        .s_axi_wlast           (s_wlast),
        .s_axi_bvalid          (s_bvalid[AXI_S_PSRAM_INT]),  .s_axi_bready  (s_bready[AXI_S_PSRAM_INT]),
        .s_axi_bresp           (s_bresp[AXI_S_PSRAM_INT]),
        .s_axi_arvalid         (s_arvalid[AXI_S_PSRAM_INT]), .s_axi_arready (s_arready[AXI_S_PSRAM_INT]),
        .s_axi_araddr          (s_araddr),                   .s_axi_arlen   (s_arlen),
        .s_axi_arsize          (s_arsize),                   .s_axi_arburst (s_arburst),
        .s_axi_rvalid          (s_rvalid[AXI_S_PSRAM_INT]),  .s_axi_rready  (s_rready[AXI_S_PSRAM_INT]),
        .s_axi_rdata           (s_rdata[AXI_S_PSRAM_INT]),   .s_axi_rresp   (s_rresp[AXI_S_PSRAM_INT]),
        .s_axi_rlast           (s_rlast[AXI_S_PSRAM_INT]),
        .psram_init_calib_i    (psram_init_calib_i),
        .psram_cmd_rdy_i       (psram_cmd_rdy_i),
        .psram_cmd_o           (psram_cmd_o),
        .psram_cmd_en_o        (psram_cmd_en_o),
        .psram_addr_o          (psram_addr_o),
        .psram_wr_data_o       (psram_wr_data_o),
        .psram_data_mask_o     (psram_data_mask_o),
        .psram_rd_data_i       (psram_rd_data_i),
        .psram_rd_data_valid_i (psram_rd_data_valid_i)
    );

    generate
        if (ENABLE_EXT_QSPI_PSRAM) begin : g_ext_psram
            qspi_psram_ext u_psram_ext (
                .clk           (sys_clk),                    .rst_n         (sys_rst_n),
                .s_axi_awvalid (s_awvalid[AXI_S_PSRAM_EXT]), .s_axi_awready (s_awready[AXI_S_PSRAM_EXT]),
                .s_axi_awaddr  (s_awaddr),                   .s_axi_awlen   (s_awlen),
                .s_axi_awsize  (s_awsize),                   .s_axi_awburst (s_awburst),
                .s_axi_wvalid  (s_wvalid[AXI_S_PSRAM_EXT]),  .s_axi_wready  (s_wready[AXI_S_PSRAM_EXT]),
                .s_axi_wdata   (s_wdata),                    .s_axi_wstrb   (s_wstrb),
                .s_axi_wlast   (s_wlast),
                .s_axi_bvalid  (s_bvalid[AXI_S_PSRAM_EXT]),  .s_axi_bready  (s_bready[AXI_S_PSRAM_EXT]),
                .s_axi_bresp   (s_bresp[AXI_S_PSRAM_EXT]),
                .s_axi_arvalid (s_arvalid[AXI_S_PSRAM_EXT]), .s_axi_arready (s_arready[AXI_S_PSRAM_EXT]),
                .s_axi_araddr  (s_araddr),                   .s_axi_arlen   (s_arlen),
                .s_axi_arsize  (s_arsize),                   .s_axi_arburst (s_arburst),
                .s_axi_rvalid  (s_rvalid[AXI_S_PSRAM_EXT]),  .s_axi_rready  (s_rready[AXI_S_PSRAM_EXT]),
                .s_axi_rdata   (s_rdata[AXI_S_PSRAM_EXT]),   .s_axi_rresp   (s_rresp[AXI_S_PSRAM_EXT]),
                .s_axi_rlast   (s_rlast[AXI_S_PSRAM_EXT]),
                .psel          (apb_psel[APB_S_PSRAM_EXT_CTRL]),
                .penable       (apb_penable), .pwrite (apb_pwrite), .paddr (apb_paddr),
                .pwdata        (apb_pwdata),  .pstrb  (apb_pstrb),
                .prdata        (apb_prdata[APB_S_PSRAM_EXT_CTRL]),
                .pready        (apb_pready[APB_S_PSRAM_EXT_CTRL]),
                .pslverr       (apb_pslverr[APB_S_PSRAM_EXT_CTRL]),
                .qpsram_clk_o   (qpsram_clk_o),
                .qpsram_ce0_n_o (qpsram_ce0_n_o),
                .qpsram_ce1_n_o (qpsram_ce1_n_o),
                .qpsram_io_o    (qpsram_io_o),
                .qpsram_io_oe   (qpsram_io_oe),
                .qpsram_io_i    (qpsram_io_i)
            );
        end else begin : g_no_ext_psram
            assign s_awready[AXI_S_PSRAM_EXT]        = 1'b1;
            assign s_wready[AXI_S_PSRAM_EXT]         = 1'b1;
            assign s_bvalid[AXI_S_PSRAM_EXT]         = 1'b0;
            assign s_bresp[AXI_S_PSRAM_EXT]          = 2'b11;
            assign s_arready[AXI_S_PSRAM_EXT]        = 1'b1;
            assign s_rvalid[AXI_S_PSRAM_EXT]         = 1'b0;
            assign s_rdata[AXI_S_PSRAM_EXT]          = 32'd0;
            assign s_rresp[AXI_S_PSRAM_EXT]          = 2'b11;
            assign s_rlast[AXI_S_PSRAM_EXT]          = 1'b1;
            assign apb_prdata[APB_S_PSRAM_EXT_CTRL]  = 32'd0;
            assign apb_pready[APB_S_PSRAM_EXT_CTRL]  = 1'b1;
            assign apb_pslverr[APB_S_PSRAM_EXT_CTRL] = 1'b0;
            assign qpsram_clk_o   = 1'b0;
            assign qpsram_ce0_n_o = 1'b1;
            assign qpsram_ce1_n_o = 1'b1;
            assign qpsram_io_o    = 8'd0;
            assign qpsram_io_oe   = 8'd0;
        end
    endgenerate

    // -------------------------------------------------------------------------
    // 4. APB3 Peripherals: CLINT, PLIC, UART0 + Rescue, SysCtrl, GPIO, AdvTimer, SPI1-SD
    // -------------------------------------------------------------------------
    clint #(.TICK_DIV(MTIME_DIV)) u_clint (
        .clk           (sys_clk),                    .rst_n         (sys_rst_n),
        .psel          (apb_psel[APB_S_CLINT]),      .penable       (apb_penable),
        .pwrite        (apb_pwrite),                 .paddr         (apb_paddr),
        .pwdata        (apb_pwdata),                 .pstrb         (apb_pstrb),
        .prdata        (apb_prdata[APB_S_CLINT]),    .pready        (apb_pready[APB_S_CLINT]),
        .pslverr       (apb_pslverr[APB_S_CLINT]),
        .mtime_o       (mtime),
        .irq_m_soft_o  (irq_m_soft),
        .irq_m_timer_o (irq_m_timer)
    );

    logic [15:1] plic_irqs;
    plic #(.N_IRQS(N_PLIC_IRQS)) u_plic (
        .clk         (sys_clk),                 .rst_n       (sys_rst_n),
        .psel        (apb_psel[APB_S_PLIC]),    .penable     (apb_penable),
        .pwrite      (apb_pwrite),              .paddr       (apb_paddr),
        .pwdata      (apb_pwdata),              .pstrb       (apb_pstrb),
        .prdata      (apb_prdata[APB_S_PLIC]),  .pready      (apb_pready[APB_S_PLIC]),
        .pslverr     (apb_pslverr[APB_S_PLIC]),
        .irq_src_i   (plic_irqs),
        .irq_m_ext_o (irq_m_ext),
        .irq_s_ext_o (irq_s_ext)
    );

    logic       irq_uart0, rsc_active, rsc_tx_valid, rsc_tx_ready, rsc_rx_valid;
    logic [7:0] rsc_tx_byte, rsc_rx_byte;

    uart_16550 #(.DEFAULT_DIV(UART_DEF_DIV)) u_uart0 (
        .clk               (sys_clk),                  .rst_n             (sys_rst_n),
        .psel              (apb_psel[APB_S_UART0]),    .penable           (apb_penable),
        .pwrite            (apb_pwrite),               .paddr             (apb_paddr),
        .pwdata            (apb_pwdata),               .pstrb             (apb_pstrb),
        .prdata            (apb_prdata[APB_S_UART0]),  .pready            (apb_pready[APB_S_UART0]),
        .pslverr           (apb_pslverr[APB_S_UART0]),
        .irq_o             (irq_uart0),
        .tx_o              (uart0_tx_o),               .rx_i              (uart0_rx_i),
        .rescue_active_i   (rsc_active),
        .rescue_tx_valid_i (rsc_tx_valid),             .rescue_tx_byte_i  (rsc_tx_byte),
        .rescue_tx_ready_o (rsc_tx_ready),
        .rescue_rx_valid_o (rsc_rx_valid),             .rescue_rx_byte_o  (rsc_rx_byte)
    );

    generate
        if (ENABLE_UART_RESCUE) begin : g_uart_rescue
            uart_boot_bridge u_uart_rescue (
                .clk            (sys_clk),      .rst_n          (sys_rst_n),
                .rx_valid_i     (rsc_rx_valid), .rx_byte_i      (rsc_rx_byte),
                .rescue_active_o(rsc_active),
                .tx_valid_o     (rsc_tx_valid), .tx_byte_o      (rsc_tx_byte), .tx_ready_i (rsc_tx_ready),
                .cpu_halt_req_o (rsc_cpu_halt), .cpu_rst_req_o  (rsc_cpu_rst),
                .m_axi_awvalid  (m_awvalid[3]), .m_axi_awready  (m_awready[3]),
                .m_axi_awaddr   (m_awaddr[3]),  .m_axi_awlen    (m_awlen[3]),
                .m_axi_awsize   (m_awsize[3]),  .m_axi_awburst  (m_awburst[3]),
                .m_axi_wvalid   (m_wvalid[3]),  .m_axi_wready   (m_wready[3]),
                .m_axi_wdata    (m_wdata[3]),   .m_axi_wstrb    (m_wstrb[3]),
                .m_axi_wlast    (m_wlast[3]),
                .m_axi_bvalid   (m_bvalid[3]),  .m_axi_bready   (m_bready[3]),  .m_axi_bresp (m_bresp[3]),
                .m_axi_arvalid  (m_arvalid[3]), .m_axi_arready  (m_arready[3]),
                .m_axi_araddr   (m_araddr[3]),  .m_axi_arlen    (m_arlen[3]),
                .m_axi_arsize   (m_arsize[3]),  .m_axi_arburst  (m_arburst[3]),
                .m_axi_rvalid   (m_rvalid[3]),  .m_axi_rready   (m_rready[3]),
                .m_axi_rdata    (m_rdata[3]),   .m_axi_rresp    (m_rresp[3]),   .m_axi_rlast (m_rlast[3])
            );
        end else begin : g_no_uart_rescue
            assign rsc_active   = 1'b0;
            assign rsc_tx_valid = 1'b0;
            assign rsc_tx_byte  = 8'd0;
            assign rsc_cpu_halt = 1'b0;
            assign rsc_cpu_rst  = 1'b0;
        end
    endgenerate

    sys_ctrl #(.DUAL_ISSUE(DUAL_ISSUE), .ENABLE_BTB(ENABLE_BTB), .SYS_MHZ(SYS_MHZ_U8)) u_sys_ctrl (
        .clk                (sys_clk),                    .rst_n              (sys_rst_n),
        .psel               (apb_psel[APB_S_SYS_CTRL]),   .penable            (apb_penable),
        .pwrite             (apb_pwrite),                 .paddr              (apb_paddr),
        .pwdata             (apb_pwdata),                 .pstrb              (apb_pstrb),
        .prdata             (apb_prdata[APB_S_SYS_CTRL]), .pready             (apb_pready[APB_S_SYS_CTRL]),
        .pslverr            (apb_pslverr[APB_S_SYS_CTRL]),
        .boot_dl_latched_i  (boot_dl_latched_r),
        .psram_calib_done_i (psram_init_calib_i),
        .cpu_soft_rst_o     (cpu_soft_rst)
    );

    logic irq_gpio;
    logic [7:0] gpio_out_w, gpio_oe_w;
    assign gpio_out_o = {8'd0, gpio_out_w};
    assign gpio_oe_o  = {8'd0, gpio_oe_w};
    gpio #(.WIDTH(8)) u_gpio (
        .clk        (sys_clk),                 .rst_n      (sys_rst_n),
        .psel       (apb_psel[APB_S_GPIO]),    .penable    (apb_penable),
        .pwrite     (apb_pwrite),              .paddr      (apb_paddr),
        .pwdata     (apb_pwdata),              .pstrb      (apb_pstrb),
        .prdata     (apb_prdata[APB_S_GPIO]),  .pready     (apb_pready[APB_S_GPIO]),
        .pslverr    (apb_pslverr[APB_S_GPIO]),
        .gpio_out_o (gpio_out_w),              .gpio_oe_o  (gpio_oe_w),
        .gpio_in_i  (gpio_in_i[7:0]),          .irq_o      (irq_gpio)
    );

    logic irq_tim_upd, irq_tim_cc;
    adv_timer u_adv_timer (
        .clk       (sys_clk),                      .rst_n     (sys_rst_n),
        .psel      (apb_psel[APB_S_ADV_TIMER]),    .penable   (apb_penable),
        .pwrite    (apb_pwrite),                   .paddr     (apb_paddr),
        .pwdata    (apb_pwdata),                   .pstrb     (apb_pstrb),
        .prdata    (apb_prdata[APB_S_ADV_TIMER]),  .pready    (apb_pready[APB_S_ADV_TIMER]),
        .pslverr   (apb_pslverr[APB_S_ADV_TIMER]),
        .pwm_out_o (pwm_out_o),                    .cap_in_i  (cap_in_i),
        .irq_upd_o (irq_tim_upd),                  .irq_cc_o  (irq_tim_cc)
    );

    logic irq_spi1_sd;
    spi_master u_spi1_sd (
        .clk        (sys_clk),                    .rst_n      (sys_rst_n),
        .psel       (apb_psel[APB_S_SPI1_SD]),    .penable    (apb_penable),
        .pwrite     (apb_pwrite),                 .paddr      (apb_paddr),
        .pwdata     (apb_pwdata),                 .pstrb      (apb_pstrb),
        .prdata     (apb_prdata[APB_S_SPI1_SD]),  .pready     (apb_pready[APB_S_SPI1_SD]),
        .pslverr    (apb_pslverr[APB_S_SPI1_SD]),
        .irq_o      (irq_spi1_sd),
        .spi_sclk_o (sd_sclk_o),                  .spi_mosi_o (sd_mosi_o),
        .spi_miso_i (sd_miso_i),                  .spi_cs_n_o (sd_cs_n_o)
    );

    // -------------------------------------------------------------------------
    // 5. Phase 3: 2-ch DMA + Dual Display Engines (HDMI M0 & ST7789 sharing M1)
    // -------------------------------------------------------------------------
    logic        irq_hdmi_vsync, irq_lcd_done, irq_dma0, irq_dma1;
    logic        dma_arvalid, dma_arready, dma_rvalid, dma_rready, dma_rlast;
    logic [31:0] dma_araddr, dma_rdata;
    logic [7:0]  dma_arlen;
    logic [2:0]  dma_arsize;
    logic [1:0]  dma_arburst, dma_rresp;

    logic        lcd_fb_req, lcd_fb_gnt, lcd_fb_rvalid;
    logic [31:0] lcd_fb_addr, lcd_fb_rdata;
    logic [2:0]  lcd_fb_len;

    // Lightweight M1 Read-Channel Arbiter (ST7789 FB1 Scanout > DMA Read)
    logic m1_rd_owner_lcd; // 0 = idle/DMA, 1 = ST7789 burst active
    logic m1_rd_active;

    always_comb begin
        dma_arready   = 1'b0;
        lcd_fb_gnt    = 1'b0;
        m_arvalid[1]  = 1'b0;
        m_araddr[1]   = dma_araddr;
        m_arlen[1]    = dma_arlen;
        m_arsize[1]   = 3'b010;
        m_arburst[1]  = dma_arburst;

        if (!m1_rd_active) begin
            if (lcd_fb_req) begin
                m_arvalid[1] = 1'b1;
                m_araddr[1]  = lcd_fb_addr;
                m_arlen[1]   = {5'd0, lcd_fb_len};
                m_arburst[1] = 2'b01;
                lcd_fb_gnt   = m_arready[1];
            end else if (dma_arvalid) begin
                m_arvalid[1] = 1'b1;
                dma_arready  = m_arready[1];
            end
        end
    end

    assign lcd_fb_rvalid = m1_rd_active &&  m1_rd_owner_lcd && m_rvalid[1];
    assign lcd_fb_rdata  = m_rdata[1];
    assign dma_rvalid    = m1_rd_active && !m1_rd_owner_lcd && m_rvalid[1];
    assign dma_rdata     = m_rdata[1];
    assign dma_rresp     = m_rresp[1];
    assign dma_rlast     = m_rlast[1];
    assign m_rready[1]   = m1_rd_owner_lcd ? 1'b1 : dma_rready;

    always_ff @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            m1_rd_active    <= 1'b0;
            m1_rd_owner_lcd <= 1'b0;
        end else if (!m1_rd_active) begin
            if (lcd_fb_req && m_arready[1]) begin
                m1_rd_active    <= 1'b1;
                m1_rd_owner_lcd <= 1'b1;
            end else if (dma_arvalid && m_arready[1]) begin
                m1_rd_active    <= 1'b1;
                m1_rd_owner_lcd <= 1'b0;
            end
        end else if (m_rvalid[1] && m_rready[1] && m_rlast[1]) begin
            m1_rd_active <= 1'b0;
        end
    end

    dma_engine u_dma (
        .clk           (sys_clk),                .rst_n         (sys_rst_n),
        .psel          (apb_psel[APB_S_DMA]),    .penable       (apb_penable),
        .pwrite        (apb_pwrite),             .paddr         (apb_paddr),
        .pwdata        (apb_pwdata),             .pstrb         (apb_pstrb),
        .prdata        (apb_prdata[APB_S_DMA]),  .pready        (apb_pready[APB_S_DMA]),
        .pslverr       (apb_pslverr[APB_S_DMA]),
        .irq_ch0_o     (irq_dma0),               .irq_ch1_o     (irq_dma1),
        .m_axi_awvalid (m_awvalid[1]),           .m_axi_awready (m_awready[1]),
        .m_axi_awaddr  (m_awaddr[1]),            .m_axi_awlen   (m_awlen[1]),
        .m_axi_awsize  (m_awsize[1]),            .m_axi_awburst (m_awburst[1]),
        .m_axi_wvalid  (m_wvalid[1]),            .m_axi_wready  (m_wready[1]),
        .m_axi_wdata   (m_wdata[1]),             .m_axi_wstrb   (m_wstrb[1]),
        .m_axi_wlast   (m_wlast[1]),
        .m_axi_bvalid  (m_bvalid[1]),            .m_axi_bready  (m_bready[1]), .m_axi_bresp (m_bresp[1]),
        .m_axi_arvalid (dma_arvalid),            .m_axi_arready (dma_arready),
        .m_axi_araddr  (dma_araddr),             .m_axi_arlen   (dma_arlen),
        .m_axi_arsize  (dma_arsize),             .m_axi_arburst (dma_arburst),
        .m_axi_rvalid  (dma_rvalid),             .m_axi_rready  (dma_rready),
        .m_axi_rdata   (dma_rdata),              .m_axi_rresp   (dma_rresp),   .m_axi_rlast (dma_rlast)
    );

    hdmi_scanout u_hdmi (
        .sys_clk       (sys_clk),                      .sys_rst_n     (sys_rst_n),
        .psel          (apb_psel[APB_S_DISP_CTRL]),    .penable       (apb_penable),
        .pwrite        (apb_pwrite),                   .paddr         (apb_paddr),
        .pwdata        (apb_pwdata),                   .pstrb         (apb_pstrb),
        .prdata        (apb_prdata[APB_S_DISP_CTRL]),  .pready        (apb_pready[APB_S_DISP_CTRL]),
        .pslverr       (apb_pslverr[APB_S_DISP_CTRL]),
        .irq_vsync_o   (irq_hdmi_vsync),
        .m_axi_arvalid (m_arvalid[0]),                 .m_axi_arready (m_arready[0]),
        .m_axi_araddr  (m_araddr[0]),                  .m_axi_arlen   (m_arlen[0]),
        .m_axi_arsize  (m_arsize[0]),                  .m_axi_arburst (m_arburst[0]),
        .m_axi_rvalid  (m_rvalid[0]),                  .m_axi_rready  (m_rready[0]),
        .m_axi_rdata   (m_rdata[0]),                   .m_axi_rresp   (m_rresp[0]),
        .m_axi_rlast   (m_rlast[0]),
        .pix_clk       (pix_clk),                      .pix_rst_n     (pix_rst_n),
        .vid_hsync_o   (vid_hsync_o),                  .vid_vsync_o   (vid_vsync_o),
        .vid_de_o      (vid_de_o),                     .vid_r_o       (vid_r_o),
        .vid_g_o       (vid_g_o),                      .vid_b_o       (vid_b_o)
    );

    st7789_ctrl u_st7789 (
        .clk         (sys_clk),                    .rst_n       (sys_rst_n),
        .psel        (apb_psel[APB_S_SPI2_LCD]),   .penable     (apb_penable),
        .pwrite      (apb_pwrite),                 .paddr       (apb_paddr),
        .pwdata      (apb_pwdata),                 .pstrb       (apb_pstrb),
        .prdata      (apb_prdata[APB_S_SPI2_LCD]), .pready      (apb_pready[APB_S_SPI2_LCD]),
        .pslverr     (apb_pslverr[APB_S_SPI2_LCD]),
        .irq_o       (irq_lcd_done),
        .fb_req_o    (lcd_fb_req),                 .fb_addr_o   (lcd_fb_addr),
        .fb_len_o    (lcd_fb_len),                 .fb_gnt_i    (lcd_fb_gnt),
        .fb_rvalid_i (lcd_fb_rvalid),              .fb_rdata_i  (lcd_fb_rdata),
        .lcd_clk_o   (lcd_clk_o),                  .lcd_mosi_o  (lcd_mosi_o),
        .lcd_cs_n_o  (lcd_cs_n_o),                 .lcd_dc_o    (lcd_dc_o),
        .lcd_rst_n_o (lcd_rst_n_o)
    );

    // -------------------------------------------------------------------------
    // 6. RISC-V Debug Module over GW_JTAG ER1/ER2 Tunnel
    // -------------------------------------------------------------------------
    generate
        if (ENABLE_DM) begin : g_dm
            riscv_dm u_dm (
                .clk            (sys_clk),        .rst_n          (sys_rst_n),
                .dbg_halt_req_o (dm_halt_req),    .dbg_ndmreset_o (dm_ndmreset),
                .dbg_halted_i   (cpu_halted),
                .jtag_tck_i     (jtag_tck_i),     .jtag_tdi_i     (jtag_tdi_i),
                .jtag_shift_i   (jtag_shift_i),   .jtag_capture_i (jtag_capture_i),
                .jtag_update_i  (jtag_update_i),
                .jtag_sel_er1_i (jtag_sel_er1_i), .jtag_sel_er2_i (jtag_sel_er2_i),
                .jtag_tdo_er1_o (jtag_tdo_er1_o), .jtag_tdo_er2_o (jtag_tdo_er2_o)
            );
        end else begin : g_no_dm
            assign dm_halt_req    = 1'b0;
            assign dm_ndmreset    = 1'b0;
            assign jtag_tdo_er1_o = 1'b0;
            assign jtag_tdo_er2_o = 1'b0;
        end
    endgenerate

    // -------------------------------------------------------------------------
    // 7. PLIC Interrupt Wiring (matches SPEC.md Section 4.2 & soc_map.yaml)
    // -------------------------------------------------------------------------
    assign plic_irqs[1]  = irq_uart0;
    assign plic_irqs[2]  = 1'b0;
    assign plic_irqs[3]  = irq_gpio;
    assign plic_irqs[4]  = irq_tim_upd;
    assign plic_irqs[5]  = irq_tim_cc;
    assign plic_irqs[6]  = irq_spi1_sd;
    assign plic_irqs[7]  = irq_lcd_done;
    assign plic_irqs[8]  = irq_dma0;
    assign plic_irqs[9]  = irq_dma1;
    assign plic_irqs[10] = irq_hdmi_vsync;
    assign plic_irqs[11] = irq_spi0_xip;
    assign plic_irqs[15:12] = 4'd0;
endmodule
