// ZEP-RV32 OpenCores Tiny-SPI Compatible APB3 Master (0x1000_5000: TF Card mmc_spi)
// 100% compatible with mainline Linux `drivers/spi/spi-oc-tiny.c` (`opencores,tiny-spi-rtlsvn2`)
// plus native CS_CTRL register at 0x14 (no GPIO shim needed, also works with GPIO CS!).
module spi_master (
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

    output logic        irq_o,

    output logic        spi_sclk_o,
    output logic        spi_mosi_o,
    input  logic        spi_miso_i,
    output logic        spi_cs_n_o
);
    // Register map (opencores tiny-spi standard):
    // 0x00 RXDATA  (RO): [7:0] received byte
    // 0x04 TXDATA  (WO): [7:0] write starts 8-bit full-duplex transfer
    // 0x08 STATUS  (RO): [0]=TXE (idle & shift done), [1]=TXR (ready to accept TX byte)
    // 0x0C CONTROL (RW): [0]=IE_TXE, [1]=IE_TXR, [2]=CPHA, [3]=CPOL
    // 0x10 BAUD    (RW): [15:0] sclk = clk / (2 * (BAUD + 1))
    // 0x14 CS_CTRL (RW): [0]=cs_n (1=deasserted, 0=asserted)
    logic [7:0]  rxdata_r, tx_buf_r, shreg_r, rx_sh_r;
    logic        tx_buf_full;
    logic [3:0]  ctrl_r;
    logic [15:0] baud_r, div_cnt;
    logic        cs_n_r;
    logic        busy;
    logic [3:0]  half_bit; // 0..15 (16 half-periods = 8 SCLK cycles)
    logic        sclk_r;

    wire cpol  = ctrl_r[3];
    wire cpha  = ctrl_r[2];
    wire txe   = !busy && !tx_buf_full;
    wire txr   = !tx_buf_full;

    assign pready     = 1'b1;
    assign pslverr    = 1'b0;
    assign irq_o      = (ctrl_r[0] && txe) || (ctrl_r[1] && txr);
    assign spi_sclk_o = sclk_r;
    assign spi_mosi_o = shreg_r[7];
    assign spi_cs_n_o = cs_n_r;

    wire wr_en = psel && penable && pwrite;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rxdata_r    <= 8'hFF;
            tx_buf_r    <= 8'hFF;
            shreg_r     <= 8'hFF;
            rx_sh_r     <= 8'hFF;
            tx_buf_full <= 1'b0;
            ctrl_r      <= 4'd0;
            baud_r      <= 16'd60; // ~400 kHz safe SD init default @ 48 MHz
            div_cnt     <= 16'd0;
            cs_n_r      <= 1'b1;
            busy        <= 1'b0;
            half_bit    <= 4'd0;
            sclk_r      <= 1'b0;
        end else begin
            if (!busy) begin
                sclk_r <= cpol;
                if (tx_buf_full) begin
                    shreg_r     <= tx_buf_r;
                    tx_buf_full <= 1'b0;
                    busy        <= 1'b1;
                    half_bit    <= 4'd0;
                    div_cnt     <= 16'd0;
                end
            end else begin
                if (div_cnt >= baud_r) begin
                    div_cnt <= 16'd0;
                    sclk_r  <= ~sclk_r;
                    // Mode 0/2 (cpha=0): sample MISO on even half_bit, shift MOSI on odd half_bit
                    // Mode 1/3 (cpha=1): shift MOSI on even half_bit, sample MISO on odd half_bit
                    if (half_bit[0] == cpha) begin
                        // Sample MISO into dedicated rx_sh_r (never clobbers TX shreg_r!)
                        rx_sh_r <= {rx_sh_r[6:0], spi_miso_i};
                        if (half_bit == 4'd15) begin
                            rxdata_r <= {rx_sh_r[6:0], spi_miso_i};
                            if (tx_buf_full) begin
                                shreg_r     <= tx_buf_r;
                                tx_buf_full <= 1'b0;
                                half_bit    <= 4'd0;
                            end else begin
                                busy <= 1'b0;
                            end
                        end else begin
                            half_bit <= half_bit + 4'd1;
                        end
                    end else begin
                        // Shift MSB out on trailing edge
                        if (half_bit == 4'd15) begin
                            rxdata_r <= rx_sh_r;
                            if (tx_buf_full) begin
                                shreg_r     <= tx_buf_r;
                                tx_buf_full <= 1'b0;
                                half_bit    <= 4'd0;
                            end else begin
                                busy <= 1'b0;
                            end
                        end else begin
                            shreg_r  <= {shreg_r[6:0], 1'b1};
                            half_bit <= half_bit + 4'd1;
                        end
                    end
                end else begin
                    div_cnt <= div_cnt + 16'd1;
                end
            end

            if (wr_en) begin
                case (paddr[4:2])
                    3'd1: begin
                        if (!busy && !tx_buf_full) begin
                            shreg_r  <= pwdata[7:0];
                            busy     <= 1'b1;
                            half_bit <= 4'd0;
                            div_cnt  <= 16'd0;
                            sclk_r   <= cpol;
                        end else begin
                            tx_buf_r    <= pwdata[7:0];
                            tx_buf_full <= 1'b1;
                        end
                    end
                    3'd3: ctrl_r <= pwdata[3:0];
                    3'd4: baud_r <= pwdata[15:0];
                    3'd5: cs_n_r <= pwdata[0];
                    default: ;
                endcase
            end
        end
    end

    always_comb begin
        case (paddr[4:2])
            3'd0: prdata = {24'd0, rxdata_r};
            3'd2: prdata = {30'd0, txr, txe};
            3'd3: prdata = {28'd0, ctrl_r};
            3'd4: prdata = {16'd0, baud_r};
            3'd5: prdata = {31'd0, cs_n_r};
            default: prdata = 32'd0;
        endcase
    end
endmodule
