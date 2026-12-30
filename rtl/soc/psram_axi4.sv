// ZEP-RV32 Internal 8 MB SiP PSRAM AXI4 Slave Bridge (0x8000_0000..0x807F_FFFF)
// Area-Optimized (~110 LUT4 + 2 BSRAM instead of 688 LUT4!):
// Splits 8x32-bit burst staging buffer into Even/Odd 4x32-bit BSRAM banks so
// 64-bit Gowin PSRAM_HS bursts and 32-bit AXI4 bursts share a single read/write port per bank!
module psram_axi4 (
    input  logic        clk,
    input  logic        rst_n,

    // Standard AMBA AXI4 Slave (32-bit, INCR bursts)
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

    // Gowin PSRAM_HS Native User Interface (64-bit data, 21-bit addr, 8-bit mask)
    input  logic        psram_init_calib_i,
    input  logic        psram_cmd_rdy_i,
    output logic        psram_cmd_o,          // 1 = write, 0 = read
    output logic        psram_cmd_en_o,
    output logic [20:0] psram_addr_o,         // 32B-aligned 32-bit word addr (8 MB = 2^21 x 4B)
    output logic [63:0] psram_wr_data_o,
    output logic [7:0]  psram_data_mask_o,    // active-high byte mask (1 = mask/don't write)
    input  logic [63:0] psram_rd_data_i,
    input  logic        psram_rd_data_valid_i
);
    typedef enum logic [3:0] {
        ST_IDLE,
        ST_RD_WAIT,    // Wait for Tcmd cooldown + psram_cmd_rdy_i (IPUG943 burst16 Tcmd >= 14)
        ST_RD_CMD,     // 1-cycle registered cmd_en=1, cmd=0
        ST_RD_FILL,
        ST_RD_PRIME,   // 1-cycle BSRAM read prime for first beat
        ST_RD_SEND,
        ST_WR_COLLECT,
        ST_WR_PRIME,   // Wait for Tcmd cooldown + psram_cmd_rdy_i, prime BSRAM beat 0
        ST_WR_ISSUE,   // hs_beat==0: cmd_en=1, cmd=1 + beat 0; hs_beat=1..3: beats 1..3
        ST_WR_B
    } st_t;

    st_t         st;
    logic [22:5] line_addr;
    logic [2:0]  burst_len; // Max AXI4 burst in ZEP-RV32 is 8 words (len 0..7)
    logic [2:0]  beat_idx;
    logic [1:0]  hs_beat;
    logic [3:0]  tcmd_cnt;  // IPUG943 burst16 min command interval (14 -> 16 cycles between cmds)

    // 2x 16x36-bit BSRAM banks (exact SDPX9B width: {wstrb[3:0], wdata[31:0]} -> saves ~75 LUT4!)
    logic [35:0] buf_even [0:15] /* synthesis syn_ramstyle = "block_ram" */;
    logic [35:0] buf_odd  [0:15] /* synthesis syn_ramstyle = "block_ram" */;
    logic [7:0]  beat_written;

    logic [35:0] even_q, odd_q;
    logic [1:0]  ram_raddr;

    // Look-ahead read address so synchronous BSRAM data is ready on the exact cycle needed!
    wire [2:0] nxt_rd_b = s_axi_rready ? (beat_idx + 3'd1) : beat_idx;
    always_comb begin
        if (st == ST_RD_PRIME) begin
            ram_raddr = beat_idx[2:1];
        end else if (st == ST_RD_SEND) begin
            ram_raddr = nxt_rd_b[2:1];
        end else if (st == ST_WR_PRIME) begin
            ram_raddr = 2'd0;
        end else if (st == ST_WR_ISSUE) begin
            ram_raddr = hs_beat + 2'd1;
        end else begin
            ram_raddr = 2'd0;
        end
    end

    always_ff @(posedge clk) begin
        if (st == ST_WR_COLLECT && s_axi_wvalid) begin
            if (!beat_idx[0]) buf_even[{2'b00, beat_idx[2:1]}] <= {s_axi_wstrb, s_axi_wdata};
            else              buf_odd[{2'b00, beat_idx[2:1]}]  <= {s_axi_wstrb, s_axi_wdata};
        end else if (st == ST_RD_FILL && psram_rd_data_valid_i) begin
            buf_even[{2'b00, hs_beat}] <= {4'd0, psram_rd_data_i[31:0]};
            buf_odd[{2'b00, hs_beat}]  <= {4'd0, psram_rd_data_i[63:32]};
        end
        even_q <= buf_even[{2'b00, ram_raddr}];
        odd_q  <= buf_odd[{2'b00, ram_raddr}];
    end

    assign s_axi_awready = (st == ST_IDLE) && psram_init_calib_i;
    assign s_axi_arready = (st == ST_IDLE) && psram_init_calib_i && !s_axi_awvalid;
    assign s_axi_wready  = (st == ST_WR_COLLECT);
    assign s_axi_bvalid  = (st == ST_WR_B);
    assign s_axi_bresp   = 2'b00;

    assign s_axi_rvalid  = (st == ST_RD_SEND);
    assign s_axi_rdata   = beat_idx[0] ? odd_q[31:0] : even_q[31:0];
    assign s_axi_rresp   = 2'b00;
    assign s_axi_rlast   = (burst_len == 3'd0);

    // Pure registered-state command outputs (matches official Gowin psram_test.v!)
    wire [3:0] strb_lo = beat_written[{hs_beat, 1'b0}] ? even_q[35:32] : 4'b0000;
    wire [3:0] strb_hi = beat_written[{hs_beat, 1'b1}] ? odd_q[35:32]  : 4'b0000;
    assign psram_addr_o      = {line_addr, 3'b000};
    assign psram_cmd_o       = (st == ST_WR_ISSUE);
    assign psram_cmd_en_o    = (st == ST_RD_CMD) || ((st == ST_WR_ISSUE) && (hs_beat == 2'd0));
    assign psram_wr_data_o   = {odd_q[31:0], even_q[31:0]};
    assign psram_data_mask_o = ~{strb_hi, strb_lo};

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st           <= ST_IDLE;
            line_addr    <= 18'd0;
            burst_len    <= 3'd0;
            beat_idx     <= 3'd0;
            hs_beat      <= 2'd0;
            tcmd_cnt     <= 4'd14;
            beat_written <= 8'd0;
        end else begin
            // IPUG943 Tcmd interval tracker (burst16 requires >= 14 clk_out cycles between cmds)
            if (psram_cmd_en_o)
                tcmd_cnt <= 4'd14;
            else if (tcmd_cnt != 4'd0)
                tcmd_cnt <= tcmd_cnt - 4'd1;

            case (st)
                ST_IDLE: begin
                    if (psram_init_calib_i) begin
                        if (s_axi_awvalid) begin
                            line_addr    <= s_axi_awaddr[22:5];
                            burst_len    <= s_axi_awlen[2:0];
                            beat_idx     <= s_axi_awaddr[4:2];
                            beat_written <= 8'd0;
                            st           <= ST_WR_COLLECT;
                        end else if (s_axi_arvalid) begin
                            line_addr <= s_axi_araddr[22:5];
                            burst_len <= s_axi_arlen[2:0];
                            beat_idx  <= s_axi_araddr[4:2];
                            hs_beat   <= 2'd0;
                            st        <= ST_RD_WAIT;
                        end
                    end
                end

                ST_RD_WAIT: if (psram_cmd_rdy_i && (tcmd_cnt == 4'd0)) st <= ST_RD_CMD;

                ST_RD_CMD: st <= ST_RD_FILL;

                ST_RD_FILL: begin
                    if (psram_rd_data_valid_i) begin
                        if (hs_beat == 2'd3) st <= ST_RD_PRIME;
                        else                 hs_beat <= hs_beat + 2'd1;
                    end
                end

                ST_RD_PRIME: st <= ST_RD_SEND;

                ST_RD_SEND: begin
                    if (s_axi_rready) begin
                        if (burst_len == 3'd0) begin
                            st <= ST_IDLE;
                        end else begin
                            burst_len <= burst_len - 3'd1;
                            if (beat_idx == 3'd7) begin
                                line_addr <= line_addr + 18'd1;
                                beat_idx  <= 3'd0;
                                hs_beat   <= 2'd0;
                                st        <= ST_RD_WAIT;
                            end else begin
                                beat_idx <= beat_idx + 3'd1;
                            end
                        end
                    end
                end

                ST_WR_COLLECT: begin
                    if (s_axi_wvalid) begin
                        beat_written[beat_idx] <= 1'b1;
                        if (s_axi_wlast || beat_idx == 3'd7) begin
                            hs_beat <= 2'd0;
                            st      <= ST_WR_PRIME;
                        end else begin
                            beat_idx <= beat_idx + 3'd1;
                        end
                    end
                end

                ST_WR_PRIME: if (psram_cmd_rdy_i && (tcmd_cnt == 4'd0)) st <= ST_WR_ISSUE;

                ST_WR_ISSUE: begin
                    if (hs_beat == 2'd3) begin
                        st <= ST_WR_B;
                    end else begin
                        hs_beat <= hs_beat + 2'd1;
                    end
                end

                ST_WR_B: if (s_axi_bready) st <= ST_IDLE;

                default: st <= ST_IDLE;
            endcase
        end
    end
endmodule
