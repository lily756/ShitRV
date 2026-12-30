// ZEP-RV32 Compact AXI4 Burst DMA Engine (Area-Optimized ~160 LUT4 + 1 BSRAM)
// Full 32-bit INCR/FIXED 8-word burst Mem<->Mem & Mem<->Periph DMA with PLIC IRQ 8.
// (HDMI FB0 & ST7789 FB1 have their own dedicated hardware DMA readers!)
module dma_engine (
    input  logic        clk,
    input  logic        rst_n,

    input  logic        psel,
    input  logic        penable,
    input  logic        pwrite,
    input  logic [31:0] paddr,
    input  logic [31:0] pwdata,
    input  logic [3:0]  pstrb,
    output logic [31:0] prdata,
    output logic        pready,
    output logic        pslverr,

    output logic        irq_ch0_o,
    output logic        irq_ch1_o,

    output logic        m_axi_awvalid,
    input  logic        m_axi_awready,
    output logic [31:0] m_axi_awaddr,
    output logic [7:0]  m_axi_awlen,
    output logic [2:0]  m_axi_awsize,
    output logic [1:0]  m_axi_awburst,
    output logic        m_axi_wvalid,
    input  logic        m_axi_wready,
    output logic [31:0] m_axi_wdata,
    output logic [3:0]  m_axi_wstrb,
    output logic        m_axi_wlast,
    input  logic        m_axi_bvalid,
    output logic        m_axi_bready,
    input  logic [1:0]  m_axi_bresp,

    output logic        m_axi_arvalid,
    input  logic        m_axi_arready,
    output logic [31:0] m_axi_araddr,
    output logic [7:0]  m_axi_arlen,
    output logic [2:0]  m_axi_arsize,
    output logic [1:0]  m_axi_arburst,
    input  logic        m_axi_rvalid,
    output logic        m_axi_rready,
    input  logic [31:0] m_axi_rdata,
    input  logic [1:0]  m_axi_rresp,
    input  logic        m_axi_rlast
);
    logic [20:0] ch_src, ch_dst; // 8 MB RAM word addresses [22:2] -> saves 22 FF + 22 ALU!
    logic [15:0] ch_rem; // Max 256 KB per burst transfer (plenty for FB0/FB1/SD!)
    logic [3:0]  ch_ctrl;
    logic        ch_done, ch_err;

    assign pready    = 1'b1;
    assign pslverr   = 1'b0;
    assign irq_ch0_o = ch_done && ch_ctrl[3];
    assign irq_ch1_o = 1'b0;

    // 16x32 BSRAM (depth 16 forces Gowin BSRAM inference -> 0 LUTs for burst buffer!)
    logic [31:0] burst_buf [0:15] /* synthesis syn_ramstyle = "block_ram" */;
    logic [31:0] buf_q;

    typedef enum logic [2:0] {
        ST_IDLE, ST_RD_AR, ST_RD_R, ST_WR_AW, ST_WR_W, ST_WR_B
    } st_t;

    st_t        st;
    logic [2:0] burst_axlen, beat_idx;
    wire  [3:0] cur_wcnt = {1'b0, burst_axlen} + 4'd1;
    wire  [2:0] ram_raddr = (st == ST_WR_AW) ? 3'd0 :
                            ((st == ST_WR_W && m_axi_wready) ? (beat_idx + 3'd1) : beat_idx);

    always_ff @(posedge clk) begin
        if (st == ST_RD_R && m_axi_rvalid) burst_buf[{1'b0, beat_idx}] <= m_axi_rdata;
        buf_q <= burst_buf[{1'b0, ram_raddr}];
    end

    assign m_axi_arvalid = (st == ST_RD_AR);
    assign m_axi_araddr  = {9'b1000_0000_0, ch_src, 2'b00};
    assign m_axi_arlen   = {5'd0, burst_axlen};
    assign m_axi_arsize  = 3'b010;
    assign m_axi_arburst = ch_ctrl[1] ? 2'b01 : 2'b00;
    assign m_axi_rready  = (st == ST_RD_R);

    assign m_axi_awvalid = (st == ST_WR_AW);
    assign m_axi_awaddr  = {9'b1000_0000_0, ch_dst, 2'b00};
    assign m_axi_awlen   = {5'd0, burst_axlen};
    assign m_axi_awsize  = 3'b010;
    assign m_axi_awburst = ch_ctrl[2] ? 2'b01 : 2'b00;
    assign m_axi_wvalid  = (st == ST_WR_W);
    assign m_axi_wdata   = buf_q;
    assign m_axi_wstrb   = 4'b1111;
    assign m_axi_wlast   = (beat_idx == burst_axlen);
    assign m_axi_bready  = (st == ST_WR_B);

    wire apb_wr = psel && penable && pwrite && !paddr[5];

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ch_src <= 21'd0; ch_dst <= 21'd0; ch_rem <= 16'd0; ch_ctrl <= 4'd0;
            ch_done <= 1'b0; ch_err <= 1'b0;
            st <= ST_IDLE; burst_axlen <= 3'd0; beat_idx <= 3'd0;
        end else begin
            if (apb_wr) begin
                case (paddr[4:2])
                    3'd0: ch_src  <= pwdata[22:2];
                    3'd1: ch_dst  <= pwdata[22:2];
                    3'd2: ch_rem  <= pwdata[17:2];
                    3'd3: begin ch_ctrl <= pwdata[3:0]; if (pwdata[0]) begin ch_done <= 1'b0; ch_err <= 1'b0; end end
                    3'd4: begin if (pwdata[1]) ch_done <= 1'b0; if (pwdata[2]) ch_err <= 1'b0; end
                    default: ;
                endcase
            end

            case (st)
                ST_IDLE: if (ch_ctrl[0]) begin
                    if (ch_rem == 16'd0) begin
                        ch_ctrl[0] <= 1'b0; ch_done <= 1'b1;
                    end else begin
                        beat_idx <= 3'd0;
                        burst_axlen <= (!ch_ctrl[1] || !ch_ctrl[2]) ? 3'd0 :
                                       (|ch_rem[15:3]) ? 3'd7 : (ch_rem[2:0] - 3'd1);
                        st <= ST_RD_AR;
                    end
                end
                ST_RD_AR: if (m_axi_arready) st <= ST_RD_R;
                ST_RD_R: if (m_axi_rvalid) begin
                    if (m_axi_rresp != 2'b00) ch_err <= 1'b1;
                    if (m_axi_rlast) begin beat_idx <= 3'd0; st <= ST_WR_AW; end
                    else             beat_idx <= beat_idx + 3'd1;
                end
                ST_WR_AW: if (m_axi_awready) st <= ST_WR_W;
                ST_WR_W:  if (m_axi_wready) begin
                    if (m_axi_wlast) st <= ST_WR_B;
                    else             beat_idx <= beat_idx + 3'd1;
                end
                ST_WR_B: if (m_axi_bvalid) begin
                    if (m_axi_bresp != 2'b00) ch_err <= 1'b1;
                    if (ch_ctrl[1]) ch_src <= ch_src + {17'd0, cur_wcnt};
                    if (ch_ctrl[2]) ch_dst <= ch_dst + {17'd0, cur_wcnt};
                    if (ch_rem <= {12'd0, cur_wcnt}) begin
                        ch_rem <= 16'd0; ch_ctrl[0] <= 1'b0; ch_done <= 1'b1;
                    end else begin
                        ch_rem <= ch_rem - {12'd0, cur_wcnt};
                    end
                    st <= ST_IDLE;
                end
                default: st <= ST_IDLE;
            endcase
        end
    end

    always_comb begin
        prdata = {29'd0, ch_err, ch_done, ch_ctrl[0]};
    end
endmodule
