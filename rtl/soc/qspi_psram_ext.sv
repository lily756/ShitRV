// ZEP-RV32 External 32 MB 2-Rank x 8-bit Dual-QPI PSRAM Controller (4x ESP-PSRAM64H)
// Ultra-Compact (~200 LUT4): 2-bit offset subtract + shift-register header/write (ZERO wide muxes!)
module qspi_psram_ext (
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

    output logic        qpsram_clk_o,
    output logic        qpsram_ce0_n_o,
    output logic        qpsram_ce1_n_o,
    output logic [7:0]  qpsram_io_o,
    output logic [7:0]  qpsram_io_oe,
    input  logic [7:0]  qpsram_io_i
);
    logic        rank0_en_r, rank1_en_r, qpi_mode_r;

    typedef enum logic [3:0] {
        ST_IDLE, ST_CMD_SPI, ST_QPI_HDR, ST_QPI_DUMMY,
        ST_QPI_RD, ST_QPI_RWAIT, ST_QPI_WR_WAIT, ST_QPI_WR_SEND, ST_QPI_B, ST_QPI_RMW_GAP
    } st_t;

    st_t         st;
    logic        is_wr_r, cur_rank, rmw_r;
    logic [27:0] hdr_sh;
    logic [22:0] rmw_chip;
    logic [31:0] rmw_wdata;
    logic [3:0]  wstrb_r;
    logic [2:0]  beats_rem;     // Max AXI4 burst is 8 words (len 0..7)
    logic [31:0] word_buf;      // Shared between QPI data & 0x9F ID_LO -> deletes 32 FF + 32 LUT4!
    logic [5:0]  step_cnt;
    logic        sclk_r, ce0_n_r, ce1_n_r;
    logic [7:0]  io_o_r, io_oe_r, spi_cmd_r;
    logic        cmd_rank_r, cmd_pend_r;

    // Subtract 0x80_0000 (bit 23) using ONLY a 2-bit subtract on [24:23]!
    wire [1:0]  ar_hi2     = s_axi_araddr[24:23] - 2'd1;
    wire [1:0]  aw_hi2     = s_axi_awaddr[24:23] - 2'd1;
    wire        ar_rank    = ar_hi2[1];
    wire        aw_rank    = aw_hi2[1];
    wire [22:0] ar_chip    = {ar_hi2[0], s_axi_araddr[22:2], 1'b0};
    wire [22:0] aw_chip    = {aw_hi2[0], s_axi_awaddr[22:2], 1'b0};
    wire        ar_rank_ok = ar_rank ? rank1_en_r : rank0_en_r;

    assign s_axi_awready = (st == ST_IDLE) && !cmd_pend_r;
    assign s_axi_arready = (st == ST_IDLE) && !cmd_pend_r && !s_axi_awvalid;
    assign s_axi_wready  = (st == ST_QPI_WR_WAIT);
    assign s_axi_bvalid  = (st == ST_QPI_B);
    assign s_axi_bresp   = 2'b00;
    assign s_axi_rvalid  = (st == ST_QPI_RWAIT);
    assign s_axi_rdata   = word_buf;
    assign s_axi_rresp   = 2'b00;
    assign s_axi_rlast   = (beats_rem == 3'd0);

    assign qpsram_clk_o   = sclk_r;
    assign qpsram_ce0_n_o = ce0_n_r;
    assign qpsram_ce1_n_o = ce1_n_r;
    assign qpsram_io_o    = io_o_r;
    assign qpsram_io_oe   = io_oe_r;
    assign pready         = 1'b1;
    assign pslverr        = 1'b0;

    wire apb_wr = psel && penable && pwrite;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rank0_en_r <= 1'b0; rank1_en_r <= 1'b0; qpi_mode_r <= 1'b0;
            st <= ST_IDLE; is_wr_r <= 1'b0; cur_rank <= 1'b0; rmw_r <= 1'b0;
            hdr_sh <= 28'd0; rmw_chip <= 23'd0; rmw_wdata <= 32'd0; wstrb_r <= 4'hF;
            beats_rem <= 3'd0; word_buf <= 32'd0;
            step_cnt <= 6'd0; sclk_r <= 1'b0; ce0_n_r <= 1'b1; ce1_n_r <= 1'b1;
            io_o_r <= 8'd0; io_oe_r <= 8'h00; spi_cmd_r <= 8'd0;
            cmd_rank_r <= 1'b0; cmd_pend_r <= 1'b0;
        end else begin
            if (apb_wr) begin
                case (paddr[3:2])
                    2'd0: begin rank0_en_r <= pwdata[0]; rank1_en_r <= pwdata[1]; qpi_mode_r <= pwdata[2]; end
                    2'd1: if (pwdata[9] && st == ST_IDLE) begin
                        spi_cmd_r <= pwdata[7:0]; cmd_rank_r <= pwdata[8]; cmd_pend_r <= 1'b1;
                    end
                    default: ;
                endcase
            end

            case (st)
                ST_IDLE: begin
                    sclk_r <= 1'b0; ce0_n_r <= 1'b1; ce1_n_r <= 1'b1; io_oe_r <= 8'h00;
                    if (cmd_pend_r) begin
                        cmd_pend_r <= 1'b0;
                        ce0_n_r    <= cmd_rank_r;
                        ce1_n_r    <= !cmd_rank_r;
                        io_oe_r    <= 8'b0001_0001;
                        io_o_r     <= {3'd0, spi_cmd_r[7], 3'd0, spi_cmd_r[7]};
                        hdr_sh[27:20] <= {spi_cmd_r[6:0], 1'b0}; // Shift remaining 7 cmd bits!
                        step_cnt   <= 6'd0; word_buf <= 32'd0; st <= ST_CMD_SPI;
                    end else if (s_axi_awvalid) begin
                        is_wr_r <= 1'b1; cur_rank <= aw_rank; rmw_r <= 1'b0;
                        rmw_chip <= aw_chip;
                        hdr_sh  <= {4'h8, 1'b0, aw_chip}; // 0x38 low nib + 24b addr
                        beats_rem <= s_axi_awlen[2:0];
                        st <= ST_QPI_WR_WAIT;
                    end else if (s_axi_arvalid) begin
                        is_wr_r <= 1'b0; cur_rank <= ar_rank;
                        hdr_sh  <= {4'hB, 1'b0, ar_chip}; // 0xEB low nib + 24b addr
                        beats_rem <= s_axi_arlen[2:0];
                        if (!ar_rank_ok || !qpi_mode_r) begin
                            word_buf <= 32'd0; st <= ST_QPI_RWAIT;
                        end else begin
                            ce0_n_r <= ar_rank; ce1_n_r <= !ar_rank;
                            io_oe_r <= 8'hFF; io_o_r <= 8'hEE;
                            step_cnt <= 6'd0; st <= ST_QPI_HDR;
                        end
                    end
                end

                ST_CMD_SPI: begin
                    if (!sclk_r) begin
                        sclk_r <= 1'b1;
                        if (spi_cmd_r == 8'h9F && step_cnt >= 6'd32) begin
                            word_buf[15:0]  <= {word_buf[14:0],  qpsram_io_i[1]};
                            word_buf[31:16] <= {word_buf[30:16], qpsram_io_i[5]};
                        end
                    end else begin
                        sclk_r <= 1'b0;
                        if (step_cnt == ((spi_cmd_r == 8'h9F) ? 6'd47 : 6'd7)) begin
                            st <= ST_IDLE;
                        end else begin
                            step_cnt <= step_cnt + 6'd1;
                            io_o_r   <= {3'd0, hdr_sh[27], 3'd0, hdr_sh[27]};
                            hdr_sh[27:20] <= {hdr_sh[26:20], 1'b0};
                        end
                    end
                end

                ST_QPI_HDR: begin
                    if (!sclk_r) sclk_r <= 1'b1;
                    else begin
                        sclk_r <= 1'b0;
                        if (step_cnt[2:0] == 3'd7) begin
                            step_cnt <= 6'd0;
                            if (is_wr_r) begin
                                io_o_r   <= word_buf[7:0];
                                word_buf <= {8'd0, word_buf[31:8]};
                                st       <= ST_QPI_WR_SEND;
                            end else begin
                                io_oe_r <= 8'h00; st <= ST_QPI_DUMMY;
                            end
                        end else begin
                            step_cnt <= step_cnt + 6'd1;
                            io_o_r   <= {hdr_sh[27:24], hdr_sh[27:24]};
                            hdr_sh   <= {hdr_sh[23:0], 4'd0};
                        end
                    end
                end

                ST_QPI_DUMMY: begin
                    if (!sclk_r) sclk_r <= 1'b1;
                    else begin
                        sclk_r <= 1'b0;
                        if (step_cnt[2:0] == 3'd5) begin step_cnt <= 6'd0; st <= ST_QPI_RD; end
                        else                       step_cnt <= step_cnt + 6'd1;
                    end
                end

                ST_QPI_RD: begin
                    if (!sclk_r) sclk_r <= 1'b1;
                    else begin
                        sclk_r <= 1'b0;
                        if (step_cnt[1:0] == 2'd3) begin
                            step_cnt <= 6'd0;
                            if (rmw_r) begin
                                // Merge 32-bit read word {qpsram_io_i, word_buf[31:8]} with rmw_wdata via wstrb_r!
                                word_buf[7:0]   <= wstrb_r[0] ? rmw_wdata[7:0]   : word_buf[15:8];
                                word_buf[15:8]  <= wstrb_r[1] ? rmw_wdata[15:8]  : word_buf[23:16];
                                word_buf[23:16] <= wstrb_r[2] ? rmw_wdata[23:16] : word_buf[31:24];
                                word_buf[31:24] <= wstrb_r[3] ? rmw_wdata[31:24] : qpsram_io_i;
                                ce0_n_r <= 1'b1; ce1_n_r <= 1'b1; io_oe_r <= 8'h00;
                                st <= ST_QPI_RMW_GAP;
                            end else begin
                                word_buf <= {qpsram_io_i, word_buf[31:8]}; // Shift in 4 bytes LSB-first!
                                st <= ST_QPI_RWAIT;
                            end
                        end else begin
                            word_buf <= {qpsram_io_i, word_buf[31:8]};
                            step_cnt <= step_cnt + 6'd1;
                        end
                    end
                end

                ST_QPI_RMW_GAP: begin
                    // 1-cycle CE# high gap (>= 27.7 ns > 18 ns t_CPH), then issue 0x38 write of merged word!
                    rmw_r    <= 1'b0;
                    is_wr_r  <= 1'b1;
                    hdr_sh   <= {4'h8, 1'b0, rmw_chip};
                    ce0_n_r  <= cur_rank; ce1_n_r <= !cur_rank;
                    io_oe_r  <= 8'hFF; io_o_r <= 8'h33;
                    step_cnt <= 6'd0;
                    st       <= ST_QPI_HDR;
                end

                ST_QPI_RWAIT: if (s_axi_rready) begin
                    if (beats_rem == 3'd0) st <= ST_IDLE;
                    else begin
                        beats_rem <= beats_rem - 3'd1;
                        st <= ((cur_rank ? rank1_en_r : rank0_en_r) && qpi_mode_r) ? ST_QPI_RD : ST_QPI_RWAIT;
                    end
                end

                ST_QPI_WR_WAIT: if (s_axi_wvalid) begin
                    if (!(cur_rank ? rank1_en_r : rank0_en_r) || !qpi_mode_r) begin
                        if (s_axi_wlast) st <= ST_QPI_B;
                    end else if (ce0_n_r && ce1_n_r) begin
                        if (s_axi_wstrb != 4'hF) begin
                            // Sub-word write (sb/sh): perform 1-word QPI RMW (0xEB read -> merge -> 0x38 write)!
                            rmw_r     <= 1'b1;
                            is_wr_r   <= 1'b0;
                            wstrb_r   <= s_axi_wstrb;
                            rmw_wdata <= s_axi_wdata;
                            hdr_sh    <= {4'hB, 1'b0, rmw_chip}; // 0xEB low nib + 24b addr
                            ce0_n_r   <= cur_rank; ce1_n_r <= !cur_rank;
                            io_oe_r   <= 8'hFF; io_o_r <= 8'hEE;
                            step_cnt  <= 6'd0; st <= ST_QPI_HDR;
                        end else begin
                            word_buf <= s_axi_wdata;
                            ce0_n_r  <= cur_rank; ce1_n_r <= !cur_rank;
                            io_oe_r  <= 8'hFF; io_o_r <= 8'h33;
                            step_cnt <= 6'd0; st <= ST_QPI_HDR;
                        end
                    end else begin
                        io_o_r   <= s_axi_wdata[7:0];
                        word_buf <= {8'd0, s_axi_wdata[31:8]};
                        step_cnt <= 6'd0; st <= ST_QPI_WR_SEND;
                    end
                end

                ST_QPI_WR_SEND: begin
                    if (!sclk_r) sclk_r <= 1'b1;
                    else begin
                        sclk_r <= 1'b0;
                        if (step_cnt[1:0] == 2'd3) begin
                            step_cnt <= 6'd0;
                            if (beats_rem == 3'd0) st <= ST_QPI_B;
                            else begin beats_rem <= beats_rem - 3'd1; st <= ST_QPI_WR_WAIT; end
                        end else begin
                            step_cnt <= step_cnt + 6'd1;
                            io_o_r   <= word_buf[7:0];
                            word_buf <= {8'd0, word_buf[31:8]};
                        end
                    end
                end

                ST_QPI_B: begin
                    ce0_n_r <= 1'b1; ce1_n_r <= 1'b1; io_oe_r <= 8'h00;
                    if (s_axi_bready) st <= ST_IDLE;
                end
                default: st <= ST_IDLE;
            endcase
        end
    end

    always_comb begin
        case (paddr[3:2])
            2'd0: prdata = {29'd0, qpi_mode_r, rank1_en_r, rank0_en_r};
            2'd2: prdata = word_buf;
            2'd3: prdata = {31'd0, (st != ST_IDLE) || cmd_pend_r};
            default: prdata = 32'd0;
        endcase
    end
endmodule
