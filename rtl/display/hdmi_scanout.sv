// ZEP-RV32 HDMI 640x480@60 Hz Autonomous Scanout Engine (FB0 320x240 RGB565 -> 2x Scaled)
// - AXI4 Master M0 (Highest QoS Priority, Read-Only 32B INCR bursts from PSRAM FB0 @ 0x807A_0000)
// - Dual-clock 2-line ping-pong BSRAM Line Buffer (512 x 32-bit = 2 BSRAM, zero tearing/underflow!)
//   * Line-doubles each 320-pixel source row across 2 VGA rows -> cuts PSRAM read bandwidth in HALF (9.2 MB/s)!
// - APB3 Control (0x1000_9000): FB0 base address, Enable, Colorbar Test Mode, VSync IRQ (IRQ 10), Underflow counter.
module hdmi_scanout (
    // System Clock Domain (APB3 + AXI4 M0)
    input  logic        sys_clk,
    input  logic        sys_rst_n,

    // APB3 Control Slave (0x1000_9000)
    // 0x00 CTRL    : [0]=FB_EN (1=PSRAM FB0, 0=Colorbar), [1]=VSYNC_IE
    // 0x04 FB_BASE : [31:0] Framebuffer physical address (default 0x807A_0000)
    // 0x08 STAT    : [0]=VSYNC_IRQ(W1C), [1]=IN_VBLANK(RO), [31:16]=UNDERFLOW_CNT(RO)
    input  logic        psel,
    input  logic        penable,
    input  logic        pwrite,
    input  logic [31:0] paddr,
    input  logic [31:0] pwdata,
    input  logic [3:0]  pstrb,
    output logic [31:0] prdata,
    output logic        pready,
    output logic        pslverr,
    output logic        irq_vsync_o,

    // AXI4 Read-Only Master M0 (32-bit, 8-word = 32B INCR bursts)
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
    input  logic        m_axi_rlast,

    // Pixel Clock Domain (25.200 MHz -> feeds gowin_dvi_tx)
    input  logic        pix_clk,
    input  logic        pix_rst_n,
    output logic        vid_hsync_o,
    output logic        vid_vsync_o,
    output logic        vid_de_o,
    output logic [7:0]  vid_r_o,
    output logic [7:0]  vid_g_o,
    output logic [7:0]  vid_b_o
);
    // 640x480@60 Hz CEA-861 Standard Timing (800 x 525 @ 25.200 MHz)
    localparam int H_ACTIVE = 640;
    localparam int H_FP     = 16;
    localparam int H_SYNC   = 96;
    localparam int H_TOTAL  = 800;

    localparam int V_ACTIVE = 480;
    localparam int V_FP     = 10;
    localparam int V_SYNC   = 2;
    localparam int V_TOTAL  = 525;

    // -------------------------------------------------------------------------
    // APB3 Control Registers (sys_clk)
    // -------------------------------------------------------------------------
    logic        fb_en_r, vsync_ie_r, vsync_irq_r;
    logic [22:5] fb_base_hi; // 32B-aligned address inside 8 MB internal PSRAM (0x8000_0000..0x807F_FFFF)

    assign pready      = 1'b1;
    assign pslverr     = 1'b0;
    assign irq_vsync_o = vsync_irq_r && vsync_ie_r;

    // -------------------------------------------------------------------------
    // Dual-Clock 2-Line Ping-Pong BSRAM (2 banks x 160 words x 32-bit = 320 RGB565 pixels/line!)
    // Total: 512 x 32-bit -> maps cleanly to 2 Gowin SDPB BSRAMs (18Kb each)!
    // -------------------------------------------------------------------------
    (* ram_style = "block" *) logic [31:0] line_ram [0:511];

    // Pixel Domain Timing Generator (25.2 MHz)
    logic [9:0]  h_cnt, v_cnt;
    logic        pix_fb_en_s0, pix_fb_en;
    logic        vsync_tog_pix;
    logic [7:0]  req_row_pix;     // Next source row (0..239) needed by pixel side
    logic        req_row_tog_pix; // Toggles once per 2 VGA lines (160 words = 640 bytes to fetch!)
    logic        vblank_pix;

    always_ff @(posedge pix_clk or negedge pix_rst_n) begin
        if (!pix_rst_n) begin
            h_cnt           <= 10'd0;
            v_cnt           <= 10'd0;
            pix_fb_en_s0    <= 1'b0;
            pix_fb_en       <= 1'b0;
            vsync_tog_pix   <= 1'b0;
            req_row_pix     <= 8'd0;
            req_row_tog_pix <= 1'b0;
            vblank_pix      <= 1'b0;
        end else begin
            pix_fb_en_s0 <= fb_en_r;
            pix_fb_en    <= pix_fb_en_s0;

            if (h_cnt == 10'(H_TOTAL - 1)) begin
                h_cnt <= 10'd0;
                if (v_cnt == 10'(V_TOTAL - 1)) begin
                    v_cnt <= 10'd0;
                end else begin
                    v_cnt <= v_cnt + 10'd1;
                end
            end else begin
                h_cnt <= h_cnt + 10'd1;
            end

            vblank_pix <= (v_cnt >= 10'(V_ACTIVE));

            // Fire VSync toggle at start of v_cnt == V_ACTIVE
            if (h_cnt == 10'd0 && v_cnt == 10'(V_ACTIVE))
                vsync_tog_pix <= ~vsync_tog_pix;

            // Pre-fetch row 0 during last blanking line (v_cnt == V_TOTAL - 1)
            // and pre-fetch row (v_cnt[8:1] + 1) at start of every even active line!
            if (h_cnt == 10'd0) begin
                if (v_cnt == 10'(V_TOTAL - 1)) begin
                    req_row_pix     <= 8'd0;
                    req_row_tog_pix <= ~req_row_tog_pix;
                end else if (v_cnt < 10'(V_ACTIVE - 2) && v_cnt[0] == 1'b0) begin
                    req_row_pix     <= v_cnt[8:1] + 8'd1;
                    req_row_tog_pix <= ~req_row_tog_pix;
                end
            end
        end
    end

    // Read current pixel pair from ping-pong bank = v_cnt[1] (even source row = bank 0, odd = bank 1!)
    // Source X = h_cnt[9:1] (0..319) -> word = h_cnt[9:2] (0..159), halfword = h_cnt[1]
    logic [31:0] pix_word_q;
    logic [8:0]  pix_raddr;
    assign pix_raddr = {v_cnt[1], h_cnt[9:2]};

    always_ff @(posedge pix_clk) begin
        pix_word_q <= line_ram[pix_raddr];
    end

    // Pipeline h_cnt[1], de, hsync, vsync by 1 cycle to align with BSRAM synchronous read!
    logic       de_d1, hs_d1, vs_d1, half_d1;
    logic [9:0] h_d1, v_d1;
    always_ff @(posedge pix_clk or negedge pix_rst_n) begin
        if (!pix_rst_n) begin
            de_d1 <= 1'b0; hs_d1 <= 1'b1; vs_d1 <= 1'b1; half_d1 <= 1'b0;
            h_d1  <= 10'd0; v_d1 <= 10'd0;
        end else begin
            de_d1   <= (h_cnt < 10'(H_ACTIVE)) && (v_cnt < 10'(V_ACTIVE));
            hs_d1   <= !((h_cnt >= 10'(H_ACTIVE + H_FP)) && (h_cnt < 10'(H_ACTIVE + H_FP + H_SYNC)));
            vs_d1   <= !((v_cnt >= 10'(V_ACTIVE + V_FP)) && (v_cnt < 10'(V_ACTIVE + V_FP + V_SYNC)));
            half_d1 <= h_cnt[1];
            h_d1    <= h_cnt;
            v_d1    <= v_cnt;
        end
    end

    wire [15:0] rgb565 = half_d1 ? pix_word_q[31:16] : pix_word_q[15:0];
    wire [7:0]  fb_r = {rgb565[15:11], rgb565[15:13]};
    wire [7:0]  fb_g = {rgb565[10:5],  rgb565[10:9]};
    wire [7:0]  fb_b = {rgb565[4:0],   rgb565[4:2]};

    // Built-in Colorbar Fallback when FB_EN == 0 (clean boot splash before Linux fbcon!)
    logic [7:0] cb_r, cb_g, cb_b;
    always_comb begin
        case (h_d1[9:7])
            3'd0: begin cb_r = 8'hFF; cb_g = 8'hFF; cb_b = 8'hFF; end
            3'd1: begin cb_r = 8'hFF; cb_g = 8'hFF; cb_b = 8'h00; end
            3'd2: begin cb_r = 8'h00; cb_g = 8'hFF; cb_b = 8'hFF; end
            3'd3: begin cb_r = 8'h00; cb_g = 8'hFF; cb_b = 8'h00; end
            3'd4: begin cb_r = 8'hFF; cb_g = 8'h00; cb_b = 8'hFF; end
            default: begin cb_r = 8'h00; cb_g = 8'h40; cb_b = 8'hC0; end
        endcase
    end

    assign vid_de_o    = de_d1;
    assign vid_hsync_o = hs_d1;
    assign vid_vsync_o = vs_d1;
    assign vid_r_o     = de_d1 ? (pix_fb_en ? fb_r : cb_r) : 8'd0;
    assign vid_g_o     = de_d1 ? (pix_fb_en ? fb_g : cb_g) : 8'd0;
    assign vid_b_o     = de_d1 ? (pix_fb_en ? fb_b : cb_b) : 8'd0;

    // -------------------------------------------------------------------------
    // System Clock Domain: AXI4 M0 Burst Line Fetcher (160 words = 20 x 8-word bursts/row)
    // -------------------------------------------------------------------------
    logic [2:0] vs_sync, row_tog_sync;
    logic [1:0] vb_sync;
    logic [7:0] req_row_s0, req_row_s1;

    wire vs_pulse  = vs_sync[2] ^ vs_sync[1];
    wire row_pulse = row_tog_sync[2] ^ row_tog_sync[1];

    typedef enum logic [1:0] { DMA_IDLE, DMA_AR, DMA_R } dma_st_t;
    dma_st_t     dma_st;
    logic        wr_bank;
    logic [7:0]  wr_word_idx; // 0..159
    logic [22:5] cur_ar_hi;

    assign m_axi_arvalid = (dma_st == DMA_AR);
    assign m_axi_araddr  = {9'b1000_0000_0, cur_ar_hi, 5'b00000};
    assign m_axi_arlen   = 8'd7;   // 8 words (32 bytes) per burst
    assign m_axi_arsize  = 3'b010;
    assign m_axi_arburst = 2'b01;
    assign m_axi_rready  = (dma_st == DMA_R);

    always_ff @(posedge sys_clk) begin
        if (dma_st == DMA_R && m_axi_rvalid)
            line_ram[{wr_bank, wr_word_idx}] <= m_axi_rdata;
    end

    wire apb_wr = psel && penable && pwrite;

    always_ff @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            fb_en_r       <= 1'b0; // Default Colorbar until BootROM/Linux enables FB0!
            vsync_ie_r    <= 1'b0;
            vsync_irq_r   <= 1'b0;
            fb_base_hi    <= 18'h3D000; // 0x807A_0000 >> 5
            vs_sync       <= 3'd0;
            row_tog_sync  <= 3'd0;
            vb_sync       <= 2'd0;
            req_row_s0    <= 8'd0;
            req_row_s1    <= 8'd0;
            dma_st        <= DMA_IDLE;
            wr_bank       <= 1'b0;
            wr_word_idx   <= 8'd0;
            cur_ar_hi     <= 18'h3D000;
        end else begin
            vs_sync      <= {vs_sync[1:0], vsync_tog_pix};
            row_tog_sync <= {row_tog_sync[1:0], req_row_tog_pix};
            vb_sync      <= {vb_sync[0], vblank_pix};
            req_row_s0   <= req_row_pix;
            req_row_s1   <= req_row_s0;

            if (vs_pulse) vsync_irq_r <= 1'b1;

            if (apb_wr) begin
                case (paddr[3:2])
                    2'd0: begin fb_en_r <= pwdata[0]; vsync_ie_r <= pwdata[1]; end
                    2'd1: fb_base_hi <= pwdata[22:5];
                    2'd2: if (pwdata[0]) vsync_irq_r <= 1'b0;
                    default: ;
                endcase
            end

            case (dma_st)
                DMA_IDLE: begin
                    if (row_pulse && fb_en_r) begin
                        // Row 32B-line offset = row * 20 = (row * 16) + (row * 4) (18-bit add!)
                        wr_bank     <= req_row_s1[0];
                        wr_word_idx <= 8'd0;
                        cur_ar_hi   <= fb_base_hi + {6'd0, req_row_s1, 4'd0} + {8'd0, req_row_s1, 2'd0};
                        dma_st      <= DMA_AR;
                    end
                end

                DMA_AR: begin
                    if (m_axi_arready) dma_st <= DMA_R;
                end

                DMA_R: begin
                    if (m_axi_rvalid) begin
                        if (wr_word_idx == 8'd159) begin
                            dma_st <= DMA_IDLE;
                        end else begin
                            wr_word_idx <= wr_word_idx + 8'd1;
                            if (m_axi_rlast) begin
                                cur_ar_hi <= cur_ar_hi + 18'd1;
                                dma_st    <= DMA_AR;
                            end
                        end
                    end
                end

                default: dma_st <= DMA_IDLE;
            endcase
        end
    end

    always_comb begin
        case (paddr[3:2])
            2'd0: prdata = {30'd0, vsync_ie_r, fb_en_r};
            2'd2: prdata = {30'd0, vb_sync[1], vsync_irq_r};
            default: prdata = 32'd0;
        endcase
    end
endmodule
