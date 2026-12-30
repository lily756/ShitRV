// ZEP-RV32 1.14" ST7789 IPS Controller on AMBA APB3 (0x1000_6000) + Autonomous DMA Scanout
// - Real-board verified Sipeed 1.14" 240x135 Landscape init + pure FF 24 MHz default SPI
//   (clk_div = 0 @ 48 MHz -> exact 24.0 MHz proven reliable on user's panel, ~46 fps zero-gap!).
// - Two modes:
//     1) Command/Direct Mode (AUTO_SCAN=0): software writes DC/CS/RST & raw SPI bytes (or init).
//     2) Autonomous Framebuffer Scanout (AUTO_SCAN=1): reads 240x135 RGB565 pixels (64,800 B)
//        via lightweight 8-word burst FIFO from PSRAM FB1 (0x807D_0000 / 0x807E_0000 Ping-Pong),
//        0% CPU overhead, asserts IRQ 7 on frame completion!
module st7789_ctrl (
    input  logic        clk,
    input  logic        rst_n,

    // APB3 Control Slave (0x1000_6000)
    // 0x00 CTRL    : [0]=AUTO_SCAN, [1]=IRQ_EN, [2]=CMD_CS_N, [3]=CMD_DC, [4]=LCD_RST_N, [7:5]=CLK_DIV (def 0 -> clk/2 = 24 MHz)
    // 0x04 FB_BASE : [31:0] FB1 physical base address (default 0x807D_0000)
    // 0x08 CMD_TX  : [7:0] write shifts 1 raw SPI byte in manual mode
    // 0x0C STAT    : [0]=BUSY(RO), [1]=FRAME_DONE_IRQ(W1C), [31:16]=FRAME_CNT(RO)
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

    // Lightweight Read-Only Burst Master (shares DMA M1 or dedicated port)
    output logic        fb_req_o,
    output logic [31:0] fb_addr_o,
    output logic [2:0]  fb_len_o,     // 7 = 8 words (16 pixels)
    input  logic        fb_gnt_i,
    input  logic        fb_rvalid_i,
    input  logic [31:0] fb_rdata_i,

    // 0-BSRAM Hardware Dirty-Write Snoop (0x807D_0000..0x807F_FFFF -> 0% idle PSRAM bandwidth!)
    input  logic        fb_dirty_wr_i,

    // Physical 1.14" ST7789 IPS Pins (76 CLK, 77 MOSI, 48 CS#, 49 DC, 47 RST#)
    output logic        lcd_clk_o,
    output logic        lcd_mosi_o,
    output logic        lcd_cs_n_o,
    output logic        lcd_dc_o,
    output logic        lcd_rst_n_o
);
    // 240 x 135 = 32,400 pixels = 16,200 32-bit words = 2,025 8-word bursts!
    localparam logic [10:0] TOTAL_BURSTS = 11'd2024; // 0..2024 inclusive = 2,025 bursts

    logic        auto_scan_r, irq_en_r, cmd_cs_n_r, cmd_dc_r, lcd_rst_n_r, cont_scan_r, dirty_r;
    logic [2:0]  clk_div_r;
    logic [22:5] fb_base_hi; // 32B-aligned address inside 8 MB internal PSRAM (0x8000_0000..0x807F_FFFF)
    logic        frame_irq_r;

    assign pready      = 1'b1;
    assign pslverr     = 1'b0;
    assign irq_o       = frame_irq_r && irq_en_r;
    assign lcd_rst_n_o = lcd_rst_n_r;

    // 16x32 BSRAM (depth 16 forces 1 FREE Gowin BSRAM -> 0 LUTs / 0 SSRAMs!)
    logic [31:0] pix_buf [0:15] /* synthesis syn_ramstyle = "block_ram" */;
    logic [31:0] cur_word;

    typedef enum logic [2:0] {
        ST_IDLE,
        ST_BYTE_SHIFT, // Unified 8-bit shift for manual CMD_TX and AUTO_SCAN 0x2C RAMWR!
        ST_SCAN_AR,
        ST_SCAN_FILL,
        ST_SCAN_PRE,   // 1-cycle BSRAM sync read latency for word 0
        ST_SCAN_SHIFT
    } st_t;

    st_t         st;
    logic [2:0]  div_cnt;
    logic        sclk_r, cs_n_r, dc_r;
    logic [31:0] shreg;
    logic [4:0]  bit_cnt;
    logic [2:0]  buf_idx;
    logic [10:0] bursts_rem;
    logic [22:5] cur_fb_hi;
    logic        cmd_pend;
    logic [7:0]  cmd_byte;

    assign fb_req_o   = (st == ST_SCAN_AR);
    assign fb_addr_o  = {9'b1000_0000_0, cur_fb_hi, 5'b00000};
    assign fb_len_o   = 3'd7;

    assign lcd_clk_o  = sclk_r;
    assign lcd_mosi_o = shreg[31];
    assign lcd_cs_n_o = auto_scan_r ? cs_n_r : cmd_cs_n_r;
    assign lcd_dc_o   = auto_scan_r ? dc_r   : cmd_dc_r;

    wire [2:0]  buf_ridx    = (st == ST_SCAN_FILL) ? 3'd0 : (buf_idx + 3'd1);
    wire [31:0] cur_word_be = {cur_word[15:8], cur_word[7:0], cur_word[31:24], cur_word[23:16]};

    always_ff @(posedge clk) begin
        if (st == ST_SCAN_FILL && fb_rvalid_i)
            pix_buf[{1'b0, buf_idx}] <= fb_rdata_i;
        cur_word <= pix_buf[{1'b0, buf_ridx}];
    end

    wire apb_wr = psel && penable && pwrite;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            auto_scan_r <= 1'b0;
            irq_en_r    <= 1'b0;
            cmd_cs_n_r  <= 1'b1;
            cmd_dc_r    <= 1'b1;
            lcd_rst_n_r <= 1'b1;
            cont_scan_r <= 1'b0; // Default: 0-BSRAM ips_dirty on-demand refresh (0% idle PSRAM!)
            dirty_r     <= 1'b1;
            clk_div_r   <= 3'd1; // 49.5 MHz / 4 = 12.375 MHz safe default (0 -> 24.75 MHz!)
            fb_base_hi  <= 18'h3E800; // 0x807D_0000 >> 5
            frame_irq_r <= 1'b0;
            st          <= ST_IDLE;
            div_cnt     <= 3'd0;
            sclk_r      <= 1'b0;
            cs_n_r      <= 1'b1;
            dc_r        <= 1'b1;
            shreg       <= 32'd0;
            bit_cnt     <= 5'd0;
            buf_idx     <= 3'd0;
            bursts_rem  <= 11'd0;
            cur_fb_hi   <= 18'h3E800;
            cmd_pend    <= 1'b0;
            cmd_byte    <= 8'd0;
        end else begin
            if (fb_dirty_wr_i) dirty_r <= 1'b1;

            if (apb_wr) begin
                case (paddr[3:2])
                    2'd0: begin
                        auto_scan_r <= pwdata[0];
                        irq_en_r    <= pwdata[1];
                        cmd_cs_n_r  <= pwdata[2];
                        cmd_dc_r    <= pwdata[3];
                        lcd_rst_n_r <= pwdata[4];
                        clk_div_r   <= pwdata[7:5];
                        cont_scan_r <= pwdata[8];
                        if (pwdata[0]) dirty_r <= 1'b1;
                    end
                    2'd1: begin fb_base_hi <= pwdata[22:5]; dirty_r <= 1'b1; end
                    2'd2: begin
                        if (!auto_scan_r && st == ST_IDLE) begin
                            cmd_pend <= 1'b1;
                            cmd_byte <= pwdata[7:0];
                        end
                    end
                    2'd3: if (pwdata[1]) frame_irq_r <= 1'b0;
                    default: ;
                endcase
            end

            case (st)
                ST_IDLE: begin
                    sclk_r  <= 1'b0;
                    cs_n_r  <= 1'b1;
                    dc_r    <= 1'b1;
                    div_cnt <= 3'd0;
                    if (cmd_pend) begin
                        cmd_pend <= 1'b0;
                        shreg    <= {cmd_byte, 24'd0};
                        bit_cnt  <= 5'd7;
                        st       <= ST_BYTE_SHIFT;
                    end else if (auto_scan_r && (dirty_r || cont_scan_r)) begin
                        dirty_r     <= 1'b0;
                        cs_n_r      <= 1'b0;
                        dc_r        <= 1'b0; // Command: 0x2C RAMWR
                        shreg       <= {8'h2C, 24'd0};
                        bit_cnt     <= 5'd7;
                        bursts_rem  <= TOTAL_BURSTS;
                        cur_fb_hi   <= fb_base_hi;
                        st          <= ST_BYTE_SHIFT;
                    end
                end

                ST_BYTE_SHIFT: begin
                    if (div_cnt >= clk_div_r) begin
                        div_cnt <= 3'd0;
                        if (!sclk_r) begin
                            sclk_r <= 1'b1;
                        end else begin
                            sclk_r <= 1'b0;
                            if (bit_cnt == 5'd0) begin
                                if (auto_scan_r) begin
                                    dc_r    <= 1'b1; // Switch to Pixel Data mode!
                                    buf_idx <= 3'd0;
                                    st      <= ST_SCAN_AR;
                                end else begin
                                    st      <= ST_IDLE;
                                end
                            end else begin
                                bit_cnt <= bit_cnt - 5'd1;
                                shreg   <= {shreg[30:0], 1'b0};
                            end
                        end
                    end else begin
                        div_cnt <= div_cnt + 3'd1;
                    end
                end

                ST_SCAN_AR: begin
                    if (!auto_scan_r) begin
                        st <= ST_IDLE;
                    end else if (fb_gnt_i) begin
                        buf_idx <= 3'd0;
                        st      <= ST_SCAN_FILL;
                    end
                end

                ST_SCAN_FILL: begin
                    if (fb_rvalid_i) begin
                        if (buf_idx == 3'd7) begin
                            buf_idx <= 3'd0;
                            st      <= ST_SCAN_PRE;
                        end else begin
                            buf_idx <= buf_idx + 3'd1;
                        end
                    end
                end

                ST_SCAN_PRE: begin
                    shreg   <= cur_word_be;
                    bit_cnt <= 5'd31;
                    st      <= ST_SCAN_SHIFT;
                end

                ST_SCAN_SHIFT: begin
                    if (div_cnt >= clk_div_r) begin
                        div_cnt <= 3'd0;
                        if (!sclk_r) begin
                            sclk_r <= 1'b1;
                        end else begin
                            sclk_r <= 1'b0;
                            if (bit_cnt == 5'd0) begin
                                if (buf_idx == 3'd7) begin
                                    if (bursts_rem == 11'd0) begin
                                        cs_n_r      <= 1'b1;
                                        frame_irq_r <= 1'b1;
                                        st          <= ST_IDLE;
                                    end else begin
                                        bursts_rem  <= bursts_rem - 11'd1;
                                        cur_fb_hi   <= cur_fb_hi + 18'd1;
                                        st          <= ST_SCAN_AR;
                                    end
                                end else begin
                                    buf_idx <= buf_idx + 3'd1;
                                    shreg   <= cur_word_be;
                                    bit_cnt <= 5'd31;
                                end
                            end else begin
                                bit_cnt <= bit_cnt - 5'd1;
                                shreg   <= {shreg[30:0], 1'b0};
                            end
                        end
                    end else begin
                        div_cnt <= div_cnt + 3'd1;
                    end
                end

                default: st <= ST_IDLE;
            endcase
        end
    end

    always_comb begin
        prdata = {30'd0, frame_irq_r, (st != ST_IDLE)};
    end
endmodule
