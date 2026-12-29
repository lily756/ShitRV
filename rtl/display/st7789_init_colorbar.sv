// 1.14" ST7789V3 IPS (240x135 Landscape RGB565) Pure-FF 24 MHz SPI 30 fps Colorbar Engine
// - Follows Sipeed TangNano-9K-example/spi_lcd exact 69-byte Sitronix init sequence
// - Pure FF-driven 24.0 MHz SCLK (20.8 ns setup + 20.8 ns hold, zero ODDR skew!)
// - 240*135*16 = 518,400 bits @ 24 MHz = 21.60 ms/frame (max 46.3 fps, paced to 30.0 fps)
module st7789_init_colorbar #(
    parameter bit FAST_SIM   = 1'b0,
    parameter int CLK_HZ     = 48_000_000,
    parameter int TARGET_FPS = 30
) (
    input  logic clk,          // 48 MHz clock domain -> 24 MHz SCLK (2 cycles/bit)
    input  logic rst_n,
    output logic lcd_clk,
    output logic lcd_mosi,
    output logic lcd_cs_n,
    output logic lcd_dc,       // 0 = Command, 1 = Data
    output logic lcd_rst_n,
    output logic frame_done
);
    localparam int WIDTH     = 240;
    localparam int HEIGHT    = 135;
    localparam int FRAME_CYC = FAST_SIM ? 1_060_000 : (CLK_HZ / TARGET_FPS); // 1,600,000 @ 48MHz = 33.33ms
    localparam int CNT_100MS = FAST_SIM ? 16 : (CLK_HZ / 10);                // 100 ms
    localparam int CNT_200MS = FAST_SIM ? 24 : (CLK_HZ / 5);                 // 200 ms
    localparam int CNT_120MS = FAST_SIM ? 20 : ((CLK_HZ / 1000) * 120);      // 120 ms

    // Exact Sipeed Tang Nano 9K 1.14" ST7789V3 initialization ROM (69 entries: 0..68)
    localparam int INIT_LEN = 69;
    function automatic logic [8:0] init_rom(input logic [6:0] idx);
        case (idx)
            7'd0:  return 9'h036; // MADCTL
            7'd1:  return 9'h170; // Landscape 240x135
            7'd2:  return 9'h03A; // COLMOD
            7'd3:  return 9'h105; // 16-bit RGB565
            7'd4:  return 9'h0B2; // PORCTRL
            7'd5:  return 9'h10C;
            7'd6:  return 9'h10C;
            7'd7:  return 9'h100;
            7'd8:  return 9'h133;
            7'd9:  return 9'h133;
            7'd10: return 9'h0B7; // GCTRL
            7'd11: return 9'h135;
            7'd12: return 9'h0BB; // VCOMS
            7'd13: return 9'h119;
            7'd14: return 9'h0C0; // LCMCTRL
            7'd15: return 9'h12C;
            7'd16: return 9'h0C2; // VDVVRHEN
            7'd17: return 9'h101;
            7'd18: return 9'h0C3; // VRHS
            7'd19: return 9'h112;
            7'd20: return 9'h0C4; // VDVS
            7'd21: return 9'h120;
            7'd22: return 9'h0C6; // FRCTRL2 (60 Hz internal panel scan)
            7'd23: return 9'h10F;
            7'd24: return 9'h0D0; // PWCTRL1
            7'd25: return 9'h1A4;
            7'd26: return 9'h1A1;
            7'd27: return 9'h0E0; // PVGAMCTRL
            7'd28: return 9'h1D0;
            7'd29: return 9'h104;
            7'd30: return 9'h10D;
            7'd31: return 9'h111;
            7'd32: return 9'h113;
            7'd33: return 9'h12B;
            7'd34: return 9'h13F;
            7'd35: return 9'h154;
            7'd36: return 9'h14C;
            7'd37: return 9'h118;
            7'd38: return 9'h10D;
            7'd39: return 9'h10B;
            7'd40: return 9'h11F;
            7'd41: return 9'h123;
            7'd42: return 9'h0E1; // NVGAMCTRL
            7'd43: return 9'h1D0;
            7'd44: return 9'h104;
            7'd45: return 9'h10C;
            7'd46: return 9'h111;
            7'd47: return 9'h113;
            7'd48: return 9'h12C;
            7'd49: return 9'h13F;
            7'd50: return 9'h144;
            7'd51: return 9'h151;
            7'd52: return 9'h12F;
            7'd53: return 9'h11F;
            7'd54: return 9'h11F;
            7'd55: return 9'h120;
            7'd56: return 9'h123;
            7'd57: return 9'h021; // INVON
            7'd58: return 9'h029; // DISPON
            7'd59: return 9'h02A; // CASET: 40..279
            7'd60: return 9'h100;
            7'd61: return 9'h128;
            7'd62: return 9'h101;
            7'd63: return 9'h117;
            7'd64: return 9'h02B; // RASET: 53..187
            7'd65: return 9'h100;
            7'd66: return 9'h135;
            7'd67: return 9'h100;
            7'd68: return 9'h1BB;
            default: return 9'h02C;
        endcase
    endfunction

    typedef enum logic [3:0] {
        ST_RST_LOW,
        ST_POST_RST,
        ST_SLPOUT,
        ST_POST_SLP,
        ST_INIT_SEND,
        ST_FRAME_CMD,
        ST_FRAME_PIX,
        ST_FRAME_PACE
    } state_t;

    state_t      state;
    logic [23:0] dly_cnt;
    logic [20:0] frame_timer;
    logic [6:0]  init_idx;
    logic [7:0]  px_x;
    logic [7:0]  px_y;
    logic [7:0]  frame_seq;
    logic        hi_byte;

    // Pure synchronous FF-driven 24 MHz SPI (CPOL=0, CPHA=0):
    // phase=0: drive MOSI/CS/DC, lcd_clk <= 0 (20.8 ns setup!)
    // phase=1: lcd_clk <= 1 (rising edge samples MOSI!), shift on next cycle (20.8 ns hold!)
    logic [7:0]  shreg;
    logic [2:0]  bit_cnt;
    logic        shifting;
    logic        spi_phase;

    logic [15:0] cur_pixel;
    logic        ips_border;
    logic        ips_mover;
    assign ips_border = (px_x < 4) || (px_x >= WIDTH - 4) || (px_y < 4) || (px_y >= HEIGHT - 4);
    assign ips_mover  = (px_x >= frame_seq) && (px_x < frame_seq + 8'd16) && (px_y >= 8'd48) && (px_y < 8'd88);

    always_comb begin
        if (ips_border) begin
            cur_pixel = 16'hFFE0; // Bright Yellow border
        end else if (ips_mover) begin
            cur_pixel = 16'hFFFF; // White moving block
        end else if (px_y < 45) begin
            cur_pixel = {px_x[7:3], 6'd0, 5'd0};
        end else if (px_y < 90) begin
            cur_pixel = {5'd0, px_x[7:2], 5'd0};
        end else begin
            cur_pixel = (px_x[3] ^ px_y[3]) ? 16'h07FF : 16'h001F;
        end
    end

    assign lcd_mosi = shreg[7];

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state       <= ST_RST_LOW;
            dly_cnt     <= 24'd0;
            frame_timer <= 21'd0;
            init_idx    <= 7'd0;
            px_x        <= 8'd0;
            px_y        <= 8'd0;
            frame_seq   <= 8'd0;
            hi_byte     <= 1'b0;
            shreg       <= 8'hFF;
            bit_cnt     <= 3'd0;
            shifting    <= 1'b0;
            spi_phase   <= 1'b0;
            lcd_clk     <= 1'b0;
            lcd_cs_n    <= 1'b1;
            lcd_dc      <= 1'b1;
            lcd_rst_n   <= 1'b0;
            frame_done  <= 1'b0;
        end else begin
            frame_done <= 1'b0;
            if (state == ST_FRAME_CMD || state == ST_FRAME_PIX || state == ST_FRAME_PACE) begin
                if (frame_timer != FRAME_CYC - 1)
                    frame_timer <= frame_timer + 21'd1;
            end

            case (state)
                ST_RST_LOW: begin
                    lcd_rst_n <= 1'b0;
                    lcd_cs_n  <= 1'b1;
                    lcd_clk   <= 1'b0;
                    if (dly_cnt == CNT_100MS) begin
                        dly_cnt   <= 24'd0;
                        lcd_rst_n <= 1'b1;
                        state     <= ST_POST_RST;
                    end else begin
                        dly_cnt <= dly_cnt + 24'd1;
                    end
                end

                ST_POST_RST: begin
                    if (dly_cnt == CNT_200MS) begin
                        dly_cnt <= 24'd0;
                        state   <= ST_SLPOUT;
                    end else begin
                        dly_cnt <= dly_cnt + 24'd1;
                    end
                end

                ST_SLPOUT: begin
                    if (!shifting) begin
                        lcd_cs_n  <= 1'b0;
                        lcd_dc    <= 1'b0;
                        lcd_clk   <= 1'b0;
                        shreg     <= 8'h11;
                        bit_cnt   <= 3'd7;
                        spi_phase <= 1'b0;
                        shifting  <= 1'b1;
                    end else if (!spi_phase) begin
                        lcd_clk   <= 1'b1; // Rising edge: ST7789 samples shreg[7]
                        spi_phase <= 1'b1;
                    end else begin
                        lcd_clk   <= 1'b0;
                        spi_phase <= 1'b0;
                        shreg     <= {shreg[6:0], 1'b0};
                        if (bit_cnt == 3'd0) begin
                            shifting <= 1'b0;
                            lcd_cs_n <= 1'b1;
                            dly_cnt  <= 24'd0;
                            state    <= ST_POST_SLP;
                        end else begin
                            bit_cnt <= bit_cnt - 3'd1;
                        end
                    end
                end

                ST_POST_SLP: begin
                    if (dly_cnt == CNT_120MS) begin
                        dly_cnt  <= 24'd0;
                        init_idx <= 7'd0;
                        state    <= ST_INIT_SEND;
                    end else begin
                        dly_cnt <= dly_cnt + 24'd1;
                    end
                end

                ST_INIT_SEND: begin
                    if (!shifting) begin
                        lcd_cs_n        <= 1'b0;
                        lcd_clk         <= 1'b0;
                        {lcd_dc, shreg} <= init_rom(init_idx);
                        bit_cnt         <= 3'd7;
                        spi_phase       <= 1'b0;
                        shifting        <= 1'b1;
                    end else if (!spi_phase) begin
                        lcd_clk   <= 1'b1;
                        spi_phase <= 1'b1;
                    end else begin
                        lcd_clk   <= 1'b0;
                        spi_phase <= 1'b0;
                        shreg     <= {shreg[6:0], 1'b0};
                        if (bit_cnt == 3'd0) begin
                            shifting <= 1'b0;
                            lcd_cs_n <= 1'b1;
                            if (init_idx == INIT_LEN - 1) begin
                                frame_timer <= 21'd0;
                                state       <= ST_FRAME_CMD;
                            end else begin
                                init_idx <= init_idx + 7'd1;
                            end
                        end else begin
                            bit_cnt <= bit_cnt - 3'd1;
                        end
                    end
                end

                ST_FRAME_CMD: begin
                    if (!shifting) begin
                        lcd_cs_n  <= 1'b0;
                        lcd_dc    <= 1'b0;
                        lcd_clk   <= 1'b0;
                        shreg     <= 8'h2C; // RAMWR
                        bit_cnt   <= 3'd7;
                        spi_phase <= 1'b0;
                        shifting  <= 1'b1;
                        px_x      <= 8'd0;
                        px_y      <= 8'd0;
                        hi_byte   <= 1'b0;
                    end else if (!spi_phase) begin
                        lcd_clk   <= 1'b1;
                        spi_phase <= 1'b1;
                    end else begin
                        lcd_clk   <= 1'b0;
                        spi_phase <= 1'b0;
                        if (bit_cnt == 3'd0) begin
                            // Release CS for 1 cycle before pixel data (matches Sipeed top.v!)
                            shifting <= 1'b0;
                            lcd_cs_n <= 1'b1;
                            state    <= ST_FRAME_PIX;
                        end else begin
                            shreg   <= {shreg[6:0], 1'b0};
                            bit_cnt <= bit_cnt - 3'd1;
                        end
                    end
                end

                ST_FRAME_PIX: begin
                    if (!shifting) begin
                        lcd_cs_n  <= 1'b0;
                        lcd_dc    <= 1'b1;
                        lcd_clk   <= 1'b0;
                        shreg     <= cur_pixel[15:8];
                        bit_cnt   <= 3'd7;
                        spi_phase <= 1'b0;
                        hi_byte   <= 1'b1;
                        shifting  <= 1'b1;
                    end else if (!spi_phase) begin
                        lcd_clk   <= 1'b1;
                        spi_phase <= 1'b1;
                    end else begin
                        lcd_clk   <= 1'b0;
                        spi_phase <= 1'b0;
                        if (bit_cnt == 3'd0) begin
                            if (hi_byte) begin
                                shreg   <= cur_pixel[7:0];
                                bit_cnt <= 3'd7;
                                hi_byte <= 1'b0;
                                if (px_x == WIDTH - 1) begin
                                    px_x <= 8'd0;
                                    if (px_y == HEIGHT - 1)
                                        px_y <= 8'd0;
                                    else
                                        px_y <= px_y + 8'd1;
                                end else begin
                                    px_x <= px_x + 8'd1;
                                end
                            end else begin
                                if (px_x == 8'd0 && px_y == 8'd0) begin
                                    shifting   <= 1'b0;
                                    lcd_cs_n   <= 1'b1;
                                    frame_done <= 1'b1;
                                    frame_seq  <= (frame_seq >= 8'd220) ? 8'd4 : (frame_seq + 8'd3);
                                    state      <= ST_FRAME_PACE;
                                end else begin
                                    shreg   <= cur_pixel[15:8];
                                    bit_cnt <= 3'd7;
                                    hi_byte <= 1'b1;
                                end
                            end
                        end else begin
                            shreg   <= {shreg[6:0], 1'b0};
                            bit_cnt <= bit_cnt - 3'd1;
                        end
                    end
                end

                ST_FRAME_PACE: begin
                    if (frame_timer >= FRAME_CYC - 1) begin
                        frame_timer <= 21'd0;
                        state       <= ST_FRAME_CMD;
                    end
                end

                default: state <= ST_RST_LOW;
            endcase
        end
    end
endmodule
