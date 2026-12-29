// ZEP-RV32 4 MB SPI Flash 0x3B Dual-Output XIP + 32B Prefetcher + APB3 Command Mode
// Area-Optimized (~190 LUT4): Dedicated 0x3B Dual-Output XIP @ sys_clk/2 (18 MHz = 36 Mbps!)
module spi_xip (
    input  logic        clk,
    input  logic        rst_n,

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
    input  logic        flash_io1_i
);
    logic       pf_en_r, cmd_mode_r, cmd_cs_n_r;
    logic [7:0] cmd_rx_r;

    // 16x32 BSRAM (depth 16 forces Gowin BSRAM -> 0 LUTs for prefetch buffer!)
    logic [31:0] pf_buf [0:15] /* synthesis syn_ramstyle = "block_ram" */;
    logic [31:0] pf_q;
    logic        pf_valid;
    logic [21:5] pf_line_addr;

    logic        wr_bvalid;
    assign s_axi_awready = !wr_bvalid;
    assign s_axi_wready  = !wr_bvalid;
    assign s_axi_bvalid  = wr_bvalid;
    assign s_axi_bresp   = 2'b10;

    typedef enum logic [2:0] {
        ST_IDLE, ST_CMD_SHIFT, ST_PF_HIT, ST_XIP_HDR, ST_XIP_DATA, ST_XIP_RWAIT, ST_PF_FILL
    } st_t;

    st_t         st;
    logic        sclk_r, cs_n_r, io0_o_r, io0_oe_r;
    logic [31:0] shreg;
    logic [5:0]  bit_cnt;
    logic [21:2] cur_word_addr;
    logic [2:0]  beats_rem; // Max burst is 8 words (len 0..7)
    logic [2:0]  pf_widx;
    logic        cmd_start_req;
    logic [7:0]  cmd_tx_byte;

    wire [31:0] word_le = {shreg[7:0], shreg[15:8], shreg[23:16], shreg[31:24]};
    wire pf_hit = pf_valid && !cmd_mode_r && (s_axi_araddr[21:5] == pf_line_addr) &&
                  ({1'b0, s_axi_araddr[4:2]} + {1'b0, s_axi_arlen[2:0]} <= 4'd7);

    // Look-ahead read address for synchronous pf_buf BSRAM
    wire [2:0] pf_ridx = (st == ST_IDLE) ? s_axi_araddr[4:2] :
                         (s_axi_rready ? (cur_word_addr[4:2] + 3'd1) : cur_word_addr[4:2]);
    wire pf_buf_we = (st == ST_PF_FILL) && sclk_r && (bit_cnt == 6'd15);

    always_ff @(posedge clk) begin
        if (pf_buf_we) begin
            logic [31:0] nxt_sh;
            nxt_sh = {shreg[29:0], flash_io1_i, flash_io0_i};
            pf_buf[{1'b0, pf_widx}] <= {nxt_sh[7:0], nxt_sh[15:8], nxt_sh[23:16], nxt_sh[31:24]};
        end
        pf_q <= pf_buf[{1'b0, pf_ridx}];
    end

    assign s_axi_arready = (st == ST_IDLE) && !cmd_mode_r && !cmd_start_req;
    assign s_axi_rvalid  = (st == ST_XIP_RWAIT) || (st == ST_PF_HIT);
    assign s_axi_rdata   = (st == ST_PF_HIT) ? pf_q : word_le;
    assign s_axi_rresp   = 2'b00;
    assign s_axi_rlast   = (beats_rem == 3'd0);

    assign flash_sclk_o  = sclk_r;
    assign flash_cs_n_o  = cmd_mode_r ? cmd_cs_n_r : cs_n_r;
    assign flash_io0_o   = io0_o_r;
    assign flash_io0_oe  = io0_oe_r;
    assign pready        = 1'b1;
    assign pslverr       = 1'b0;
    assign irq_o         = 1'b0;

    wire apb_wr = psel && penable && pwrite;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            pf_en_r <= 1'b1; cmd_mode_r <= 1'b0; cmd_cs_n_r <= 1'b1;
            cmd_rx_r <= 8'hFF; pf_valid <= 1'b0; pf_line_addr <= 17'd0;
            wr_bvalid <= 1'b0; st <= ST_IDLE; sclk_r <= 1'b0; cs_n_r <= 1'b1;
            io0_o_r <= 1'b0; io0_oe_r <= 1'b1; shreg <= 32'd0; bit_cnt <= 6'd0;
            cur_word_addr <= 20'd0; beats_rem <= 3'd0; pf_widx <= 3'd0;
            cmd_start_req <= 1'b0; cmd_tx_byte <= 8'hFF;
        end else begin
            if (wr_bvalid && s_axi_bready) wr_bvalid <= 1'b0;
            else if (s_axi_wvalid && s_axi_wlast) wr_bvalid <= 1'b1;

            if (apb_wr) begin
                case (paddr[4:2])
                    3'd0: begin
                        pf_en_r <= pwdata[1]; cmd_mode_r <= pwdata[2]; cmd_cs_n_r <= pwdata[3];
                        if (pwdata[2]) pf_valid <= 1'b0;
                    end
                    3'd2: if (cmd_mode_r && st == ST_IDLE) begin
                        cmd_start_req <= 1'b1; cmd_tx_byte <= pwdata[7:0];
                    end
                    default: ;
                endcase
            end

            case (st)
                ST_IDLE: begin
                    sclk_r <= 1'b0; cs_n_r <= 1'b1; io0_oe_r <= 1'b1;
                    if (cmd_start_req) begin
                        cmd_start_req <= 1'b0;
                        shreg <= {cmd_tx_byte, 24'd0}; io0_o_r <= cmd_tx_byte[7];
                        bit_cnt <= 6'd0; st <= ST_CMD_SHIFT;
                    end else if (!cmd_mode_r && s_axi_arvalid) begin
                        cur_word_addr <= s_axi_araddr[21:2];
                        beats_rem     <= s_axi_arlen[2:0];
                        if (pf_hit) begin
                            st <= ST_PF_HIT;
                        end else begin
                            cs_n_r  <= 1'b0; io0_oe_r <= 1'b1;
                            shreg   <= {8'h3B, 2'b00, s_axi_araddr[21:2], 2'b00};
                            io0_o_r <= 1'b0; bit_cnt <= 6'd0; st <= ST_XIP_HDR;
                        end
                    end
                end

                ST_PF_HIT: if (s_axi_rready) begin
                    if (beats_rem == 3'd0) st <= ST_IDLE;
                    else begin beats_rem <= beats_rem - 3'd1; cur_word_addr <= cur_word_addr + 20'd1; end
                end

                ST_CMD_SHIFT: begin
                    if (!sclk_r) begin
                        sclk_r <= 1'b1; cmd_rx_r <= {cmd_rx_r[6:0], flash_io1_i};
                    end else begin
                        sclk_r <= 1'b0;
                        if (bit_cnt == 6'd7) st <= ST_IDLE;
                        else begin bit_cnt <= bit_cnt + 6'd1; shreg <= {shreg[30:0], 1'b0}; io0_o_r <= shreg[30]; end
                    end
                end

                ST_XIP_HDR: begin
                    if (!sclk_r) sclk_r <= 1'b1;
                    else begin
                        sclk_r <= 1'b0;
                        if (bit_cnt == 6'd39) begin
                            io0_oe_r <= 1'b0; bit_cnt <= 6'd0; st <= ST_XIP_DATA;
                        end else begin
                            bit_cnt <= bit_cnt + 6'd1;
                            shreg   <= {shreg[30:0], 1'b0};
                            io0_o_r <= (bit_cnt < 6'd31) ? shreg[30] : 1'b0;
                        end
                    end
                end

                ST_XIP_DATA: begin
                    if (!sclk_r) sclk_r <= 1'b1;
                    else begin
                        sclk_r <= 1'b0;
                        shreg  <= {shreg[29:0], flash_io1_i, flash_io0_i};
                        if (bit_cnt == 6'd15) begin bit_cnt <= 6'd0; st <= ST_XIP_RWAIT; end
                        else                  bit_cnt <= bit_cnt + 6'd1;
                    end
                end

                ST_XIP_RWAIT: if (s_axi_rready) begin
                    if (beats_rem == 3'd0) begin
                        if (pf_en_r && (cur_word_addr[4:2] == 3'd7) && !cmd_mode_r) begin
                            pf_valid <= 1'b0; pf_line_addr <= cur_word_addr[21:5] + 17'd1;
                            pf_widx <= 3'd0; bit_cnt <= 6'd0; st <= ST_PF_FILL;
                        end else begin
                            cs_n_r <= 1'b1; io0_oe_r <= 1'b1; st <= ST_IDLE;
                        end
                    end else begin
                        beats_rem <= beats_rem - 3'd1; cur_word_addr <= cur_word_addr + 20'd1;
                        bit_cnt <= 6'd0; st <= ST_XIP_DATA;
                    end
                end

                ST_PF_FILL: begin
                    if (s_axi_arvalid || cmd_mode_r) begin
                        cs_n_r <= 1'b1; io0_oe_r <= 1'b1; pf_valid <= 1'b0; st <= ST_IDLE;
                    end else if (!sclk_r) begin
                        sclk_r <= 1'b1;
                    end else begin
                        sclk_r <= 1'b0;
                        shreg  <= {shreg[29:0], flash_io1_i, flash_io0_i};
                        if (bit_cnt == 6'd15) begin
                            bit_cnt <= 6'd0;
                            if (pf_widx == 3'd7) begin
                                pf_valid <= 1'b1; cs_n_r <= 1'b1; io0_oe_r <= 1'b1; st <= ST_IDLE;
                            end else pf_widx <= pf_widx + 3'd1;
                        end else bit_cnt <= bit_cnt + 6'd1;
                    end
                end
                default: st <= ST_IDLE;
            endcase
        end
    end

    always_comb begin
        case (paddr[4:2])
            3'd0: prdata = {28'd0, cmd_cs_n_r, cmd_mode_r, pf_en_r, 1'b1};
            3'd1: prdata = {29'd0, pf_valid, (st != ST_IDLE && !cmd_mode_r), (st == ST_CMD_SHIFT)};
            3'd3: prdata = {24'd0, cmd_rx_r};
            default: prdata = 32'd0;
        endcase
    end
endmodule
