// ZEP-RV32 NS16550A-Compatible UART0 on AMBA APB3 (0x1000_0000)
// - Mainline Linux `ns16550a` (reg-shift=2, reg-io-width=4) & OpenSBI `uart8250` compatible!
// - Supports 115,200 bps up to 3,000,000 bps (div=1 @ 48 MHz -> exact 3.000 Mbps!).
// - 16-byte TX & RX FIFOs in compact RAM16SDP4 SSRAM (0 BSRAM, ~220 LUT4).
// - Built-in hardware rescue tap for uart_boot_bridge on the same BL702 Pin 17/18!
module uart_16550 #(
    parameter int DEFAULT_DIV = 26 // 48 MHz / (16 * 115200) = 26.04 -> +0.16% error!
) (
    input  logic        clk,
    input  logic        rst_n,

    // APB3 Slave (reg-shift = 2 -> paddr[4:2] selects 16550 register 0..7)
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

    // Physical UART pins (BL702 Pin 17 TX / Pin 18 RX)
    output logic        tx_o,
    input  logic        rx_i,

    // Hardware Rescue Bridge Tap (shares TX/RX pins cleanly!)
    input  logic        rescue_active_i,
    input  logic        rescue_tx_valid_i,
    input  logic [7:0]  rescue_tx_byte_i,
    output logic        rescue_tx_ready_o,
    output logic        rescue_rx_valid_o,
    output logic [7:0]  rescue_rx_byte_o
);
    // 16-byte TX and RX FIFOs in distributed RAM16SDP4
    logic [7:0] tx_fifo [0:15] /* synthesis syn_ramstyle = "distributed_ram" */;
    logic [7:0] rx_fifo [0:15] /* synthesis syn_ramstyle = "distributed_ram" */;
    logic [3:0] tx_head, tx_tail, rx_head, rx_tail;
    logic [4:0] tx_cnt, rx_cnt;

    wire tx_empty = (tx_cnt == 5'd0);
    wire tx_full  = (tx_cnt == 5'd16);
    wire rx_empty = (rx_cnt == 5'd0);
    wire rx_full  = (rx_cnt == 5'd16);

    // 16550 Registers (Linux 8250 autoconfig requires full R/W LCR, MCR[4:0], IER[3:0], SCR!)
    logic [11:0] div_r;
    logic [3:0]  ier_r;
    logic [7:0]  lcr_r;
    logic [4:0]  mcr_r;
    logic [7:0]  scr_r;
    logic        rx_overrun_r;
    logic        thre_ip_r; // Spec-compliant NS16550A THRE interrupt latch (clears on IIR read or THR write!)

    wire dlab = lcr_r[7];
    wire [2:0] reg_idx = paddr[4:2];
    wire wr_en = psel && penable &&  pwrite;
    wire rd_en = psel && penable && !pwrite;

    assign pready  = 1'b1;
    assign pslverr = 1'b0;

    // 16x Baud Tick Down-Counter (eliminates 12-bit subtractor + >= comparator!)
    logic [11:0] baud_cnt;
    logic        tick_16x;
    wire [11:0]  eff_div = (div_r == 12'd0) ? 12'd1 : div_r;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            baud_cnt <= 12'd1;
            tick_16x <= 1'b0;
        end else if (baud_cnt <= 12'd1) begin
            baud_cnt <= eff_div;
            tick_16x <= 1'b1;
        end else begin
            baud_cnt <= baud_cnt - 12'd1;
            tick_16x <= 1'b0;
        end
    end

    // TX Shifter (8N1)
    logic        tx_busy;
    logic [3:0]  tx_sub;
    logic [3:0]  tx_bit;
    logic [9:0]  tx_shreg; // {stop(1), data[7:0], start(0)}
    assign tx_o = tx_busy ? tx_shreg[0] : 1'b1;

    wire tx_pop = !tx_busy && !tx_empty;
    wire [7:0] tx_head_byte = tx_fifo[tx_head];

    // RX 2-FF Synchronizer + MCR[4] Loopback + 16x Oversampling Receiver (8N1)
    wire rx_in_eff = mcr_r[4] ? tx_o : rx_i;
    logic [2:0] rx_sync;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) rx_sync <= 3'b111;
        else        rx_sync <= {rx_sync[1:0], rx_in_eff};
    end
    wire rx_s = rx_sync[2];

    logic       rx_busy;
    logic [3:0] rx_sub;
    logic [3:0] rx_bit;
    logic [7:0] rx_shreg;
    logic       rx_byte_done;
    logic [7:0] rx_byte_val;

    assign rescue_rx_valid_o = rx_byte_done;
    assign rescue_rx_byte_o  = rx_byte_val;
    assign rescue_tx_ready_o = !tx_full;

    // CPU & Rescue FIFO Push/Pop
    wire cpu_tx_push = wr_en && !dlab && (reg_idx == 3'd0) && !rescue_active_i && !tx_full;
    wire rsc_tx_push = rescue_active_i && rescue_tx_valid_i && !tx_full;
    wire tx_push     = cpu_tx_push || rsc_tx_push;
    wire [7:0] tx_push_data = rescue_active_i ? rescue_tx_byte_i : pwdata[7:0];

    wire cpu_rx_pop  = rd_en && !dlab && (reg_idx == 3'd0) && !rx_empty;
    wire rx_push     = rx_byte_done && !rescue_active_i && !rx_full;

    wire fcr_wr      = wr_en && (reg_idx == 3'd2);
    wire clr_rx_fifo = fcr_wr && pwdata[1];
    wire clr_tx_fifo = fcr_wr && pwdata[2];

    always_ff @(posedge clk) begin
        if (tx_push) tx_fifo[tx_tail] <= tx_push_data;
        if (rx_push) rx_fifo[rx_tail] <= rx_byte_val;
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            div_r        <= 12'(DEFAULT_DIV);
            ier_r        <= 4'd0;
            lcr_r        <= 8'h03;
            mcr_r        <= 5'd0;
            scr_r        <= 8'd0;
            rx_overrun_r <= 1'b0;
            thre_ip_r    <= 1'b0;
            tx_head      <= 4'd0;
            tx_tail      <= 4'd0;
            tx_cnt       <= 5'd0;
            rx_head      <= 4'd0;
            rx_tail      <= 4'd0;
            rx_cnt       <= 5'd0;
            tx_busy      <= 1'b0;
            tx_sub       <= 4'd0;
            tx_bit       <= 4'd0;
            tx_shreg     <= 10'h3FF;
            rx_busy      <= 1'b0;
            rx_sub       <= 4'd0;
            rx_bit       <= 4'd0;
            rx_shreg     <= 8'd0;
            rx_byte_done <= 1'b0;
            rx_byte_val  <= 8'd0;
        end else begin
            rx_byte_done <= 1'b0;

            // TX FIFO pointers
            if (clr_tx_fifo) begin
                tx_head <= 4'd0;
                tx_tail <= 4'd0;
                tx_cnt  <= 5'd0;
            end else begin
                if (tx_push) tx_tail <= tx_tail + 4'd1;
                if (tx_pop)  tx_head <= tx_head + 4'd1;
                tx_cnt <= tx_cnt + {4'd0, tx_push} - {4'd0, tx_pop};
            end

            // RX FIFO pointers
            if (clr_rx_fifo) begin
                rx_head <= 4'd0;
                rx_tail <= 4'd0;
                rx_cnt  <= 5'd0;
            end else begin
                if (rx_push)    rx_tail <= rx_tail + 4'd1;
                if (cpu_rx_pop) rx_head <= rx_head + 4'd1;
                rx_cnt <= rx_cnt + {4'd0, rx_push} - {4'd0, cpu_rx_pop};
            end

            if (rx_byte_done && !rescue_active_i && rx_full) rx_overrun_r <= 1'b1;
            else if (rd_en && (reg_idx == 3'd5))             rx_overrun_r <= 1'b0;

            // TX FSM
            if (!tx_busy) begin
                if (tx_pop) begin
                    tx_busy  <= 1'b1;
                    tx_sub   <= 4'd0;
                    tx_bit   <= 4'd0;
                    tx_shreg <= {1'b1, tx_head_byte, 1'b0};
                end
            end else if (tick_16x) begin
                if (tx_sub == 4'd15) begin
                    tx_sub   <= 4'd0;
                    tx_shreg <= {1'b1, tx_shreg[9:1]};
                    if (tx_bit == 4'd9) tx_busy <= 1'b0;
                    else                tx_bit  <= tx_bit + 4'd1;
                end else begin
                    tx_sub <= tx_sub + 4'd1;
                end
            end

            // RX FSM (sample at mid-bit: tick 7 for start, every 16 ticks thereafter)
            if (!rx_busy) begin
                if (!rx_s) begin // Falling start bit
                    rx_busy <= 1'b1;
                    rx_sub  <= 4'd0;
                    rx_bit  <= 4'd0;
                end
            end else if (tick_16x) begin
                if (rx_bit == 4'd0) begin
                    if (rx_sub == 4'd7) begin
                        if (!rx_s) begin
                            rx_sub <= 4'd0;
                            rx_bit <= 4'd1;
                        end else begin
                            rx_busy <= 1'b0; // False start glitch
                        end
                    end else begin
                        rx_sub <= rx_sub + 4'd1;
                    end
                end else if (rx_sub == 4'd15) begin
                    rx_sub <= 4'd0;
                    if (rx_bit <= 4'd8) begin
                        rx_shreg <= {rx_s, rx_shreg[7:1]};
                        rx_bit   <= rx_bit + 4'd1;
                    end else begin
                        // Stop bit
                        rx_busy <= 1'b0;
                        if (rx_s) begin
                            rx_byte_done <= 1'b1;
                            rx_byte_val  <= rx_shreg;
                        end
                    end
                end else begin
                    rx_sub <= rx_sub + 4'd1;
                end
            end

            // Spec-compliant NS16550A THRE interrupt pending latch:
            // - Clears on THR write or reading IIR while THRE is highest pending IRQ (and !irq_rx)
            // - Sets when TX FIFO transitions non-empty -> empty, or IER[1] is enabled while tx_empty
            if (cpu_tx_push) begin
                thre_ip_r <= 1'b0;
            end else if (clr_tx_fifo) begin
                thre_ip_r <= ier_r[1];
            end else if (tx_pop && (tx_cnt == 5'd1)) begin
                thre_ip_r <= 1'b1;
            end else if (wr_en && !dlab && (reg_idx == 3'd1)) begin
                if (!pwdata[1])                         thre_ip_r <= 1'b0;
                else if (!ier_r[1] && tx_empty)         thre_ip_r <= 1'b1;
            end else if (rd_en && (reg_idx == 3'd2) && !irq_rx && irq_thre) begin
                thre_ip_r <= 1'b0;
            end

            // APB Register Writes
            if (wr_en) begin
                case (reg_idx)
                    3'd0: if (dlab) div_r[7:0]  <= pwdata[7:0];
                    3'd1: if (dlab) div_r[11:8] <= pwdata[3:0]; else ier_r <= pwdata[3:0];
                    3'd3: lcr_r <= pwdata[7:0];
                    3'd4: mcr_r <= pwdata[4:0];
                    3'd7: scr_r <= pwdata[7:0];
                    default: ;
                endcase
            end
        end
    end

    // Interrupt generation (RX Data Available > THRE)
    wire irq_rx   = ier_r[0] && !rx_empty;
    wire irq_thre = ier_r[1] &&  thre_ip_r && tx_empty;
    assign irq_o  = irq_rx || irq_thre;

    wire [7:0] iir_val = irq_rx   ? 8'hC4 :
                         irq_thre ? 8'hC2 : 8'hC1;
    wire [7:0] lsr_val = {1'b0, (tx_empty && !tx_busy), tx_empty, 3'b000, rx_overrun_r, !rx_empty};

    always_comb begin
        prdata = 32'd0;
        case (reg_idx)
            3'd0: prdata = {24'd0, dlab ? div_r[7:0]  : rx_fifo[rx_head]};
            3'd1: prdata = {24'd0, dlab ? {4'd0, div_r[11:8]} : {4'd0, ier_r}};
            3'd2: prdata = {24'd0, iir_val};
            3'd3: prdata = {24'd0, lcr_r};
            3'd4: prdata = {24'd0, 3'd0, mcr_r};
            3'd5: prdata = {24'd0, lsr_val};
            3'd6: prdata = {24'd0, mcr_r[4] ? {mcr_r[3], mcr_r[2], mcr_r[0], mcr_r[1], 4'h0} : 8'hB0}; // CTS/DSR/DCD + Loopback
            3'd7: prdata = {24'd0, scr_r};
        endcase
    end
endmodule
