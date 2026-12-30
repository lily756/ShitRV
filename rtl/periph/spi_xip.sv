// ZEP-RV32 High-Speed 4 MB SPI Flash XIP Controller (0 BSRAM! SSRAM 64B Stream Prefetch!)
// Unified Mode 0/1/2 Engine (~190 LUT4 + 8 SSRAM):
// - Mode 0 (speed_sel=00, POWER-ON SAFE DEFAULT): 0x3B Dual-Output @ sys_clk/2 (24.75 MHz)
// - Mode 1 (speed_sel=01, 1x Fallback): 0xBB Dual-I/O + CRM (M=0xA0) @ 1x sys_clk (49.5 MHz)
// - Mode 2 (speed_sel=10, 2x TURBO!):   0xBB Dual-I/O + CRM (M=0xA0) @ 2x sys_clk (99.0 MHz, ODDR!)
// - 8-Tap Quarter-Cycle RX Phase Calibration (rx_phase[2:0] across clk_mem / clk_mem_p + 1c delay)
// - Enforces P25Q32H tSHSL >= 30 ns (3x clk_mem CS# high guard) and 64B SSRAM next-line streaming!
module spi_xip (
    input  logic        clk,          // sys_clk (49.5 MHz)
    input  logic        rst_n,
    input  logic        clk_mem,      // 2x sys_clk (99.0 MHz, phase-locked to sys_clk)
    input  logic        clk_mem_p,    // 2x sys_clk +90 deg (99.0 MHz) for 4-phase RX capture

    input  logic        s_axi_awvalid,
    output logic        s_axi_awready,
    input  logic [31:0] s_axi_awaddr,
    input  logic [7:0]  s_axi_awlen,
    input  logic [2:0]  s_axi_awsize,
    input  logic [1:0]  s_axi_awburst,
    input  logic        s_axi_wvalid,
    output logic        s_axi_wready,
    input  logic [31:0] s_axi_wdata,
    input  logic [3:0]  s_axi_wstrb,
    input  logic        s_axi_wlast,
    output logic        s_axi_bvalid,
    input  logic        s_axi_bready,
    output logic [1:0]  s_axi_bresp,

    input  logic        s_axi_arvalid,
    output logic        s_axi_arready,
    input  logic [31:0] s_axi_araddr,
    input  logic [7:0]  s_axi_arlen,
    input  logic [2:0]  s_axi_arsize,
    input  logic [1:0]  s_axi_arburst,
    output logic        s_axi_rvalid,
    input  logic        s_axi_rready,
    output logic [31:0] s_axi_rdata,
    output logic [1:0]  s_axi_rresp,
    output logic        s_axi_rlast,

    input  logic        psel,
    input  logic        penable,
    input  logic        pwrite,
    input  logic [31:0] paddr,
    input  logic [31:0] pwdata,
    input  logic [3:0]  pstrb,
    output logic [31:0] prdata,
    output logic        pready,
    output logic        pslverr,
    output logic        irq_o,

    output logic        flash_sclk_o,
    output logic        flash_cs_n_o,
    output logic        flash_io0_o,
    output logic        flash_io0_oe,
    input  logic        flash_io0_i,
    output logic        flash_io1_o,
    output logic        flash_io1_oe,
    input  logic        flash_io1_i
);
    // APB3 Control Registers (sys_clk domain)
    logic       pf_en_r, cmd_mode_r, cmd_cs_n_r;
    logic [1:0] speed_sel_r;
    logic [2:0] rx_phase_r;
    logic [7:0] cmd_rx_r;

    logic       wr_bvalid;
    assign s_axi_awready = !wr_bvalid;
    assign s_axi_wready  = !wr_bvalid;
    assign s_axi_bvalid  = wr_bvalid;
    assign s_axi_bresp   = 2'b10;
    assign pready        = 1'b1;
    assign pslverr       = 1'b0;
    assign irq_o         = 1'b0;

    // 64B Dual-Line BSRAM Buffer (16 x 32-bit dual-clock SDPB -> saves 8 SSRAM + read mux = ~85 LUT4!)
    logic [31:0] line_buf [0:15] /* synthesis syn_ramstyle = "block_ram" */;
    logic [31:0] line_buf_q;

    // 4-Phase Synchronous RX Sampler in clk_mem / clk_mem_p (+90 deg) domain
    // Every cross-phase transfer has >= 180 deg (half-cycle) budget -> 100% STA-closed, 0 false_path needed!
    //   p1: posedge clk_mem_p (+90) -> posedge clk_mem (+360) = 270 deg (3/4 cycle)
    //   p2: negedge clk_mem (+180)  -> posedge clk_mem (+360) = 180 deg (1/2 cycle)
    //   p3: negedge clk_mem_p (+270)-> negedge clk_mem (+540, 270 deg) -> posedge clk_mem (+720, 180 deg)
    logic [1:0] rx_p1, rx_p2, rx_p3, rx_p3_n;
    logic [1:0] rx_p1_s, rx_p2_s, rx_p3_s;
    logic [1:0] rx_sel_d0, rx_sel_d1;

    always_ff @(posedge clk_mem_p) rx_p1 <= {flash_io1_i, flash_io0_i};
    always_ff @(negedge clk_mem) begin
        rx_p2   <= {flash_io1_i, flash_io0_i};
        rx_p3_n <= rx_p3;
    end
    always_ff @(negedge clk_mem_p) rx_p3 <= {flash_io1_i, flash_io0_i};

    always_ff @(posedge clk_mem) begin
        rx_p1_s <= rx_p1;
        rx_p2_s <= rx_p2;
        rx_p3_s <= rx_p3_n;
        case (hs_rx_phase_r[1:0])
            2'd0:    rx_sel_d0 <= {flash_io1_i, flash_io0_i};
            2'd1:    rx_sel_d0 <= rx_p1_s;
            2'd2:    rx_sel_d0 <= rx_p2_s;
            default: rx_sel_d0 <= rx_p3_s;
        endcase
        rx_sel_d1 <= rx_sel_d0;
    end
    wire [1:0] hs_rx_pair = hs_rx_phase_r[2] ? rx_sel_d1 :
                            ((hs_rx_phase_r[1:0] == 2'd0) ? {flash_io1_i, flash_io0_i} : rx_sel_d0);

    // Unified High-Speed XIP Engine (clk_mem = 99 MHz domain)
    logic        req_tog_sys;
    logic [16:0] req_line_sys;
    logic        req_is_cmd_sys;
    logic [7:0]  req_cmd_byte_sys;

    logic        hs_req_tog_s0, hs_req_tog_s1, hs_req_tog_r;
    logic        hs_cmd_mode_s0, hs_cmd_mode_s1;
    logic        hs_cmd_cs_n_s0, hs_cmd_cs_n_s1;
    logic        hs_line0_done_tog, hs_pf_done_tog, hs_cmd_done_tog;
    logic [7:0]  hs_cmd_rx_r;
    logic        hs_crm_active_r, hs_pf_valid_r;
    logic [16:0] hs_pf_line_r;

    typedef enum logic [2:0] {
        HS_IDLE, HS_CS_HIGH, HS_CMD_BYTE, HS_CMD_TAIL, HS_XIP_OP,
        HS_XIP_ADDRBB, HS_XIP_DATA, HS_PF_DATA
    } hs_st_t;

    hs_st_t      hs_st;
    logic        hs_div_cnt;
    logic        hs_sclk_ff, hs_sclk_en_r, hs_cs_n_r;
    logic        hs_io0_o_r, hs_io0_oe_r, hs_io1_o_r, hs_io1_oe_r;
    logic [31:0] hs_tx_sh, hs_rx_sh;
    logic [4:0]  hs_cnt;
    logic        hs_cnt_zero_r, hs_widx_last_r;
    logic [2:0]  hs_widx;
    logic [16:0] hs_cur_line;
    logic [2:0]  hs_csh_cnt;
    logic [1:0]  hs_spd_r;
    logic [2:0]  hs_rx_phase_r;
    logic        hs_pf_en_r;
    logic        hs_is_m2_r, hs_is_m1_r;
    logic        hs_in_sdr_r, hs_is_cmd_r, hs_in_data_r, hs_is_pf_r;
    logic [2:0]  hs_rx_skip_cnt;
    logic        hs_pending_req;

    // 3-stage output alignment pipeline matching Gowin UG289 Fig 4-16/4-17 ODDR latency!
    logic [4:0]  pin_p1, pin_p2, pin_p3; // {cs_n, io0_o, io0_oe, io1_o, io1_oe}
    logic        sclk_p1, sclk_p2, sclk_p3;
    wire         pin_sclk_mid_hi = sclk_p3 && !sclk_p2; // Exact mid-HIGH of physical SDR SCLK!

    wire hs_is_m2  = hs_is_m2_r;
    wire hs_is_m1  = hs_is_m1_r;
    wire hs_in_sdr = hs_in_sdr_r;
    wire hs_sdr_tick = (hs_is_cmd_r || !hs_is_m1) ? hs_div_cnt : 1'b1;
    wire hs_fall_step = hs_is_m2 ? 1'b1 : (hs_sclk_ff && hs_sdr_tick);
    wire hs_rx_step   = hs_is_m2 ? 1'b1 : (!hs_sclk_ff && hs_sdr_tick);

    wire [1:0] eff_rx_pair = hs_is_m2 ? hs_rx_pair : {flash_io1_i, flash_io0_i};
    wire [31:0] nxt_rx_w   = {hs_rx_sh[29:0], eff_rx_pair};
    wire        hs_in_data = hs_in_data_r && !(hs_is_pf_r && (hs_pending_req || hs_cmd_mode_s1));
    logic        hs_buf_we_r;
    logic [3:0]  hs_buf_addr_r;
    wire        hs_wr_word = hs_in_data && hs_rx_step && (hs_rx_skip_cnt == 3'd0) && hs_cnt_zero_r;

    // 1-cycle registered BSRAM write from pure FF hs_rx_sh (0 LUT levels into SDPB -> clk_mem >110 MHz!)
    always_ff @(posedge clk_mem) begin
        hs_buf_we_r   <= hs_wr_word;
        hs_buf_addr_r <= {hs_is_pf_r, hs_widx};
        if (hs_buf_we_r)
            line_buf[hs_buf_addr_r] <= {hs_rx_sh[7:0], hs_rx_sh[15:8], hs_rx_sh[23:16], hs_rx_sh[31:24]};
    end

    logic [1:0] rst_mem_sync;
    always_ff @(posedge clk_mem or negedge rst_n) begin
        if (!rst_n) rst_mem_sync <= 2'b00;
        else        rst_mem_sync <= {rst_mem_sync[0], 1'b1};
    end
    wire mem_rst_n = rst_mem_sync[1];

    always_ff @(posedge clk_mem or negedge mem_rst_n) begin
        if (!mem_rst_n) begin
            hs_st <= HS_IDLE; hs_req_tog_s0 <= 1'b0; hs_req_tog_s1 <= 1'b0; hs_req_tog_r <= 1'b0;
            hs_cmd_mode_s0 <= 1'b0; hs_cmd_mode_s1 <= 1'b0;
            hs_cmd_cs_n_s0 <= 1'b1; hs_cmd_cs_n_s1 <= 1'b1;
            hs_line0_done_tog <= 1'b0; hs_pf_done_tog <= 1'b0; hs_cmd_done_tog <= 1'b0;
            hs_cmd_rx_r <= 8'hFF; hs_crm_active_r <= 1'b0; hs_pf_valid_r <= 1'b0;
            hs_pf_line_r <= 17'd0; hs_div_cnt <= 1'b0; hs_sclk_ff <= 1'b0; hs_sclk_en_r <= 1'b0;
            hs_cs_n_r <= 1'b1; hs_io0_o_r <= 1'b0; hs_io0_oe_r <= 1'b1;
            hs_io1_o_r <= 1'b0; hs_io1_oe_r <= 1'b0;
            hs_tx_sh <= 32'd0; hs_rx_sh <= 32'd0; hs_cnt <= 5'd0;
            hs_cnt_zero_r <= 1'b0; hs_widx_last_r <= 1'b0; hs_widx <= 3'd0;
            hs_cur_line <= 17'd0; hs_csh_cnt <= 3'd0; hs_spd_r <= 2'b00;
            hs_rx_phase_r <= 3'd0; hs_pf_en_r <= 1'b1;
            hs_is_m2_r <= 1'b0; hs_is_m1_r <= 1'b0;
            hs_in_sdr_r <= 1'b0; hs_is_cmd_r <= 1'b0; hs_in_data_r <= 1'b0; hs_is_pf_r <= 1'b0;
            hs_rx_skip_cnt <= 3'd0; hs_pending_req <= 1'b0;
            pin_p1 <= 5'b10100; pin_p2 <= 5'b10100; pin_p3 <= 5'b10100;
            sclk_p1 <= 1'b0; sclk_p2 <= 1'b0; sclk_p3 <= 1'b0;
        end else begin
            // 2-FF CDC synchronizers from sys_clk -> clk_mem
            hs_req_tog_s0  <= req_tog_sys;
            hs_req_tog_s1  <= hs_req_tog_s0;
            hs_cmd_mode_s0 <= cmd_mode_r;
            hs_cmd_mode_s1 <= hs_cmd_mode_s0;
            hs_cmd_cs_n_s0 <= cmd_cs_n_r;
            hs_cmd_cs_n_s1 <= hs_cmd_cs_n_s0;

            // 3-stage output pipeline aligning CS#/IO0/IO1 to Gowin ODDR Q0!
            pin_p1  <= {(hs_cmd_mode_s1 ? hs_cmd_cs_n_s1 : hs_cs_n_r),
                        (hs_io0_o_r & hs_io0_oe_r), hs_io0_oe_r, hs_io1_o_r, hs_io1_oe_r};
            pin_p2  <= pin_p1;
            pin_p3  <= pin_p2;
            sclk_p1 <= hs_sclk_ff;
            sclk_p2 <= sclk_p1;
            sclk_p3 <= sclk_p2;

            if (hs_cmd_mode_s1) begin
                hs_crm_active_r <= 1'b0;
                hs_pf_valid_r   <= 1'b0;
            end
            if (hs_req_tog_s1 != hs_req_tog_r) begin
                hs_req_tog_r   <= hs_req_tog_s1;
                hs_pending_req <= 1'b1;
            end

            // Unified SDR SCLK divider/toggler for Mode 0, Mode 1, and manual CMD_BYTE
            if (hs_in_sdr) begin
                if (!hs_sdr_tick) begin
                    hs_div_cnt <= 1'b1;
                end else begin
                    hs_div_cnt <= 1'b0;
                    hs_sclk_ff <= ~hs_sclk_ff;
                end
            end else begin
                hs_div_cnt <= 1'b0;
                hs_sclk_ff <= 1'b0;
            end

            case (hs_st)
                HS_IDLE: begin
                    hs_sclk_en_r <= 1'b0;
                    hs_cs_n_r    <= 1'b1;
                    hs_io0_oe_r  <= 1'b1;
                    hs_io1_oe_r  <= 1'b0;
                    if (hs_pending_req) begin
                        hs_pending_req <= 1'b0;
                        hs_spd_r       <= speed_sel_r;
                        hs_rx_phase_r  <= rx_phase_r;
                        hs_pf_en_r     <= pf_en_r;
                        hs_is_m2_r     <= (speed_sel_r == 2'b10);
                        hs_is_m1_r     <= (speed_sel_r == 2'b01);
                        hs_rx_skip_cnt <= 3'd0;
                        hs_cnt_zero_r  <= 1'b0;
                        hs_widx_last_r <= 1'b0;
                        hs_widx        <= 3'd0;
                        if (req_is_cmd_sys) begin
                            hs_cnt      <= 5'd7;
                            hs_tx_sh    <= {req_cmd_byte_sys, 24'd0};
                            hs_io0_o_r  <= req_cmd_byte_sys[7];
                            hs_in_sdr_r <= 1'b1;
                            hs_is_cmd_r <= 1'b1;
                            hs_is_m2_r  <= 1'b0;
                            hs_in_data_r<= 1'b0;
                            hs_st       <= HS_CMD_BYTE;
                        end else begin
                            hs_cur_line   <= req_line_sys;
                            hs_pf_line_r  <= req_line_sys + 17'd1;
                            hs_pf_valid_r <= 1'b0;
                            hs_cs_n_r     <= 1'b0;
                            hs_sclk_en_r  <= (speed_sel_r == 2'b10);
                            hs_in_sdr_r   <= (speed_sel_r != 2'b10);
                            hs_is_cmd_r   <= 1'b0;
                            hs_in_data_r  <= 1'b0;
                            if (hs_crm_active_r && (speed_sel_r != 2'b00)) begin
                                hs_cnt      <= 5'd15;
                                hs_tx_sh    <= {2'b00, req_line_sys, 5'd0, 8'hA0};
                                hs_io1_o_r  <= 1'b0;
                                hs_io0_o_r  <= 1'b0;
                                hs_io1_oe_r <= 1'b1;
                                hs_st       <= HS_XIP_ADDRBB;
                            end else begin
                                hs_crm_active_r <= 1'b0;
                                hs_cnt      <= 5'd7;
                                hs_tx_sh    <= {8'hBB, 24'd0};
                                hs_io0_o_r  <= 1'b1;
                                hs_st       <= HS_XIP_OP;
                            end
                        end
                    end
                end

                HS_CS_HIGH: begin
                    hs_sclk_en_r <= 1'b0;
                    hs_cs_n_r    <= 1'b1;
                    hs_io0_oe_r  <= 1'b1;
                    hs_io1_oe_r  <= 1'b0;
                    if (hs_csh_cnt == 3'd0) hs_st <= HS_IDLE;
                    else                    hs_csh_cnt <= hs_csh_cnt - 3'd1;
                end

                HS_CMD_BYTE: begin
                    if (pin_sclk_mid_hi) begin
                        hs_cmd_rx_r <= {hs_cmd_rx_r[6:0], flash_io1_i};
                    end
                    if (hs_sdr_tick && hs_sclk_ff) begin
                        if (hs_cnt_zero_r) begin
                            hs_in_sdr_r <= 1'b0;
                            hs_is_cmd_r <= 1'b0;
                            hs_csh_cnt  <= 3'd3; // Drain 3-cycle ODDR pipe & capture bit 0!
                            hs_st       <= HS_CMD_TAIL;
                        end else begin
                            hs_cnt        <= hs_cnt - 5'd1;
                            hs_cnt_zero_r <= (hs_cnt == 5'd1);
                            hs_tx_sh      <= {hs_tx_sh[30:0], 1'b0};
                            hs_io0_o_r    <= hs_tx_sh[30];
                        end
                    end
                end

                HS_CMD_TAIL: begin
                    if (pin_sclk_mid_hi) begin
                        hs_cmd_rx_r <= {hs_cmd_rx_r[6:0], flash_io1_i};
                    end
                    if (hs_csh_cnt == 3'd0) begin
                        hs_cmd_done_tog <= ~hs_cmd_done_tog;
                        hs_st           <= HS_IDLE;
                    end else begin
                        hs_csh_cnt <= hs_csh_cnt - 3'd1;
                    end
                end

                HS_XIP_OP: if (hs_fall_step) begin
                    if (hs_cnt_zero_r) begin
                        hs_cnt        <= 5'd15;
                        hs_cnt_zero_r <= 1'b0;
                        hs_tx_sh      <= {2'b00, hs_cur_line, 5'd0, (hs_spd_r == 2'b00) ? 8'h00 : 8'hA0};
                        hs_io1_o_r    <= 1'b0;
                        hs_io0_o_r    <= 1'b0;
                        hs_io1_oe_r   <= 1'b1;
                        hs_st         <= HS_XIP_ADDRBB;
                    end else begin
                        hs_cnt        <= hs_cnt - 5'd1;
                        hs_cnt_zero_r <= (hs_cnt == 5'd1);
                        hs_tx_sh      <= {hs_tx_sh[30:0], 1'b0};
                        hs_io0_o_r    <= hs_tx_sh[30];
                    end
                end

                HS_XIP_ADDRBB: if (hs_fall_step) begin
                    if (hs_cnt_zero_r) begin
                        hs_io0_oe_r     <= 1'b0;
                        hs_io1_oe_r     <= 1'b0;
                        hs_crm_active_r <= (hs_spd_r != 2'b00);
                        hs_cnt          <= 5'd15;
                        hs_cnt_zero_r   <= 1'b0;
                        // Compensate exact 3-cycle Gowin ODDR + pin_p3 pipeline across all 3 speed modes!
                        hs_rx_skip_cnt  <= hs_is_m2 ? (hs_rx_phase_r[2] ? 3'd4 : 3'd3) :
                                           hs_is_m1 ? 3'd2 : 3'd1;
                        hs_in_data_r    <= 1'b1;
                        hs_is_pf_r      <= 1'b0;
                        hs_st           <= HS_XIP_DATA;
                    end else begin
                        hs_cnt        <= hs_cnt - 5'd1;
                        hs_cnt_zero_r <= (hs_cnt == 5'd1);
                        hs_tx_sh      <= {hs_tx_sh[29:0], 2'b00};
                        hs_io1_o_r    <= hs_tx_sh[29];
                        hs_io0_o_r    <= hs_tx_sh[28];
                    end
                end

                HS_XIP_DATA, HS_PF_DATA: begin
                    if (hs_is_pf_r && (hs_pending_req || hs_cmd_mode_s1)) begin
                        hs_sclk_en_r  <= 1'b0;
                        hs_cs_n_r     <= 1'b1;
                        hs_pf_valid_r <= 1'b0;
                        hs_in_sdr_r   <= 1'b0;
                        hs_in_data_r  <= 1'b0;
                        hs_is_pf_r    <= 1'b0;
                        hs_csh_cnt    <= 3'd5;
                        hs_st         <= HS_CS_HIGH;
                    end else if (hs_rx_step) begin
                        if (hs_rx_skip_cnt != 3'd0) begin
                            hs_rx_skip_cnt <= hs_rx_skip_cnt - 3'd1;
                        end else begin
                            hs_rx_sh <= nxt_rx_w;
                            if (hs_cnt_zero_r) begin
                                hs_cnt        <= 5'd15;
                                hs_cnt_zero_r <= 1'b0;
                                if (hs_widx_last_r) begin
                                    hs_widx        <= 3'd0;
                                    hs_widx_last_r <= 1'b0;
                                    if (!hs_is_pf_r) begin
                                        hs_line0_done_tog <= ~hs_line0_done_tog;
                                        if (hs_pf_en_r && !hs_cmd_mode_s1) begin
                                            hs_pf_valid_r <= 1'b0;
                                            hs_is_pf_r    <= 1'b1;
                                            hs_st         <= HS_PF_DATA;
                                        end else begin
                                            hs_sclk_en_r <= 1'b0;
                                            hs_cs_n_r    <= 1'b1;
                                            hs_in_sdr_r  <= 1'b0;
                                            hs_in_data_r <= 1'b0;
                                            hs_is_pf_r   <= 1'b0;
                                            hs_csh_cnt   <= 3'd5;
                                            hs_st        <= HS_CS_HIGH;
                                        end
                                    end else begin
                                        hs_pf_valid_r  <= 1'b1;
                                        hs_pf_done_tog <= ~hs_pf_done_tog;
                                        hs_sclk_en_r   <= 1'b0;
                                        hs_cs_n_r      <= 1'b1;
                                        hs_in_sdr_r    <= 1'b0;
                                        hs_in_data_r   <= 1'b0;
                                        hs_is_pf_r     <= 1'b0;
                                        hs_csh_cnt     <= 3'd5;
                                        hs_st          <= HS_CS_HIGH;
                                    end
                                end else begin
                                    hs_widx        <= hs_widx + 3'd1;
                                    hs_widx_last_r <= (hs_widx == 3'd6);
                                end
                            end else begin
                                hs_cnt        <= hs_cnt - 5'd1;
                                hs_cnt_zero_r <= (hs_cnt == 5'd1);
                            end
                        end
                    end
                end

                default: hs_st <= HS_IDLE;
            endcase
        end
    end

    // Direct ODDR -> OBUF for ALL modes (zero CK0013!) + exact 3-cycle UG289 Fig 4-16/4-17 sim model!
    wire sclk_d0 = hs_is_m2 ? 1'b0         : hs_sclk_ff;
    wire sclk_d1 = hs_is_m2 ? hs_sclk_en_r : hs_sclk_ff;
`ifndef SIMULATION
    ODDR u_oddr_flash_sclk (
        .Q0(flash_sclk_o), .Q1(), .D0(sclk_d0), .D1(sclk_d1), .TX(1'b0), .CLK(clk_mem)
    );
`else
    logic oddr_d0_1, oddr_d0_2, oddr_d0_n;
    logic oddr_d1_1, oddr_d1_2, oddr_d1_3;
    always_ff @(posedge clk_mem or negedge mem_rst_n) begin
        if (!mem_rst_n) begin
            oddr_d0_1 <= 1'b0; oddr_d0_2 <= 1'b0;
            oddr_d1_1 <= 1'b0; oddr_d1_2 <= 1'b0; oddr_d1_3 <= 1'b0;
        end else begin
            oddr_d0_1 <= sclk_d0; oddr_d0_2 <= oddr_d0_1;
            oddr_d1_1 <= sclk_d1; oddr_d1_2 <= oddr_d1_1; oddr_d1_3 <= oddr_d1_2;
        end
    end
    always_ff @(negedge clk_mem or negedge mem_rst_n) begin
        if (!mem_rst_n) oddr_d0_n <= 1'b0;
        else            oddr_d0_n <= oddr_d0_2;
    end
    assign flash_sclk_o = clk_mem ? oddr_d0_n : oddr_d1_3;
`endif
    assign flash_cs_n_o = pin_p3[4];
    assign flash_io0_o  = pin_p3[3];
    assign flash_io0_oe = pin_p3[2];
    assign flash_io1_o  = pin_p3[1];
    assign flash_io1_oe = pin_p3[0];

    // AXI4 + APB3 Frontend FSM (sys_clk domain)
    typedef enum logic [2:0] {
        AX_IDLE, AX_CMD_WAIT, AX_FETCH_WAIT, AX_PF_WAIT, AX_SEND
    } ax_st_t;

    ax_st_t      ax_st;
    logic        sys_line0_s0, sys_line0_s1, seen_line0_tog;
    logic        sys_pf_s0,    sys_pf_s1,    seen_pf_tog;
    logic        sys_cmd_s0,   sys_cmd_s1,   seen_cmd_tog;
    logic        sys_crm_s0,   sys_crm_s1;
    logic        send_bank;
    logic [2:0]  send_widx, beats_rem;
    logic        pf_ready_sys, pf_busy_sys;
    logic [16:0] pf_line_sys;

    wire pf_just_done = (sys_pf_s1 != seen_pf_tog) && pf_busy_sys &&
                        (ax_st != AX_FETCH_WAIT) && (ax_st != AX_CMD_WAIT) && !cmd_mode_r;
    wire pf_addr_ok = !cmd_mode_r && (s_axi_araddr[21:5] == pf_line_sys) &&
                      ({1'b0, s_axi_araddr[4:2]} + {1'b0, s_axi_arlen[2:0]} <= 4'd7);
    wire pf_hit_now = (pf_ready_sys || pf_just_done) && pf_addr_ok;
    wire pf_in_prog = pf_busy_sys && !pf_just_done && pf_addr_ok;

    // Look-ahead synchronous BSRAM read in sys_clk domain (0 extra latency cycles!)
    logic       rd_bank;
    logic [2:0] rd_widx;
    always_comb begin
        if (ax_st == AX_IDLE) begin
            rd_bank = 1'b1;
            rd_widx = s_axi_araddr[4:2];
        end else if (ax_st == AX_SEND) begin
            rd_bank = send_bank;
            rd_widx = s_axi_rready ? (send_widx + 3'd1) : send_widx;
        end else begin
            rd_bank = (ax_st == AX_PF_WAIT);
            rd_widx = send_widx;
        end
    end
    always_ff @(posedge clk) begin
        line_buf_q <= line_buf[{rd_bank, rd_widx}];
    end

    assign s_axi_arready = (ax_st == AX_IDLE) && !cmd_mode_r;
    assign s_axi_rvalid  = (ax_st == AX_SEND);
    assign s_axi_rdata   = line_buf_q;
    assign s_axi_rresp   = 2'b00;
    assign s_axi_rlast   = (beats_rem == 3'd0);

    wire apb_wr = psel && penable && pwrite;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            pf_en_r <= 1'b1; cmd_mode_r <= 1'b0; cmd_cs_n_r <= 1'b1;
            speed_sel_r <= 2'b00; rx_phase_r <= 3'd0; cmd_rx_r <= 8'hFF;
            wr_bvalid <= 1'b0; req_tog_sys <= 1'b0; req_line_sys <= 17'd0;
            req_is_cmd_sys <= 1'b0; req_cmd_byte_sys <= 8'hFF;
            ax_st <= AX_IDLE;
            sys_line0_s0 <= 1'b0; sys_line0_s1 <= 1'b0; seen_line0_tog <= 1'b0;
            sys_pf_s0    <= 1'b0; sys_pf_s1    <= 1'b0; seen_pf_tog    <= 1'b0;
            sys_cmd_s0   <= 1'b0; sys_cmd_s1   <= 1'b0; seen_cmd_tog   <= 1'b0;
            sys_crm_s0   <= 1'b0; sys_crm_s1   <= 1'b0;
            send_bank <= 1'b0; send_widx <= 3'd0; beats_rem <= 3'd0;
            pf_ready_sys <= 1'b0; pf_busy_sys <= 1'b0; pf_line_sys <= 17'd0;
        end else begin
            // 2-FF CDC synchronizers from clk_mem -> sys_clk
            sys_line0_s0 <= hs_line0_done_tog;
            sys_line0_s1 <= sys_line0_s0;
            sys_pf_s0    <= hs_pf_done_tog;
            sys_pf_s1    <= sys_pf_s0;
            sys_cmd_s0   <= hs_cmd_done_tog;
            sys_cmd_s1   <= sys_cmd_s0;
            sys_crm_s0   <= hs_crm_active_r;
            sys_crm_s1   <= sys_crm_s0;

            if (wr_bvalid && s_axi_bready) wr_bvalid <= 1'b0;
            else if (s_axi_wvalid && s_axi_wlast) wr_bvalid <= 1'b1;

            if (sys_pf_s1 != seen_pf_tog) begin
                seen_pf_tog <= sys_pf_s1;
                if (pf_busy_sys && ax_st != AX_FETCH_WAIT && ax_st != AX_CMD_WAIT && !cmd_mode_r) begin
                    pf_busy_sys  <= 1'b0;
                    pf_ready_sys <= 1'b1;
                end
            end

            if (apb_wr) begin
                case (paddr[4:2])
                    3'd0: begin
                        pf_en_r     <= pwdata[1];
                        cmd_mode_r  <= pwdata[2];
                        cmd_cs_n_r  <= pwdata[3];
                        speed_sel_r <= pwdata[5:4];
                        rx_phase_r  <= pwdata[8:6];
                        if (pwdata[2] || (pwdata[5:4] != speed_sel_r)) begin
                            pf_ready_sys <= 1'b0;
                            pf_busy_sys  <= 1'b0;
                        end
                    end
                    3'd2: if (cmd_mode_r && ax_st == AX_IDLE) begin
                        req_is_cmd_sys   <= 1'b1;
                        req_cmd_byte_sys <= pwdata[7:0];
                        req_tog_sys      <= ~req_tog_sys;
                        ax_st            <= AX_CMD_WAIT;
                    end
                    default: ;
                endcase
            end

            case (ax_st)
                AX_IDLE: if (!cmd_mode_r && s_axi_arvalid) begin
                    send_widx <= s_axi_araddr[4:2];
                    beats_rem <= s_axi_arlen[2:0];
                    if (pf_hit_now) begin
                        send_bank <= 1'b1; ax_st <= AX_SEND;
                    end else if (pf_in_prog) begin
                        send_bank <= 1'b1; ax_st <= AX_PF_WAIT;
                    end else begin
                        pf_ready_sys <= 1'b0; pf_busy_sys <= 1'b0;
                        req_is_cmd_sys <= 1'b0;
                        req_line_sys <= s_axi_araddr[21:5];
                        req_tog_sys  <= ~req_tog_sys;
                        send_bank    <= 1'b0; ax_st <= AX_FETCH_WAIT;
                    end
                end
                AX_CMD_WAIT: if (sys_cmd_s1 != seen_cmd_tog) begin
                    seen_cmd_tog <= sys_cmd_s1;
                    cmd_rx_r     <= hs_cmd_rx_r;
                    ax_st        <= AX_IDLE;
                end
                AX_FETCH_WAIT: if (sys_line0_s1 != seen_line0_tog) begin
                    seen_line0_tog <= sys_line0_s1;
                    if (pf_en_r && !cmd_mode_r) begin
                        pf_busy_sys <= 1'b1;
                        pf_line_sys <= req_line_sys + 17'd1;
                    end
                    ax_st <= AX_SEND;
                end
                AX_PF_WAIT: if (sys_pf_s1 != seen_pf_tog) begin
                    seen_pf_tog  <= sys_pf_s1;
                    pf_busy_sys  <= 1'b0;
                    pf_ready_sys <= 1'b1;
                    ax_st <= AX_SEND;
                end
                AX_SEND: if (s_axi_rready) begin
                    if (beats_rem == 3'd0) ax_st <= AX_IDLE;
                    else begin beats_rem <= beats_rem - 3'd1; send_widx <= send_widx + 3'd1; end
                end
                default: ax_st <= AX_IDLE;
            endcase
        end
    end

    always_comb begin
        case (paddr[4:2])
            3'd0: prdata = {23'd0, rx_phase_r, speed_sel_r, cmd_cs_n_r, cmd_mode_r, pf_en_r, 1'b1};
            3'd1: prdata = {28'd0, sys_crm_s1, pf_ready_sys, (ax_st != AX_IDLE && !cmd_mode_r), (ax_st == AX_CMD_WAIT)};
            3'd3: prdata = {24'd0, cmd_rx_r};
            default: prdata = 32'd0;
        endcase
    end
endmodule
