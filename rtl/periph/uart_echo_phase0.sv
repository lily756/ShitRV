// Phase 0 BL702 UART0 Loopback & Status Responder (115200 bps default @ 48 MHz)
// Echoes RX -> TX (uppercase if boot_dl_latched is active so Force-Download pin is testable).
module uart_echo_phase0 #(
    parameter int CLK_HZ = 48_000_000,
    parameter int BAUD   = 115_200
) (
    input  logic clk,
    input  logic rst_n,
    input  logic boot_dl_latched,
    input  logic rx,
    output logic tx,
    output logic rx_activity,
    output logic tx_activity
);
    localparam int DIV = CLK_HZ / BAUD;
    localparam int HALF_DIV = DIV / 2;

    // 2-FF RX synchronizer
    logic rx_s0, rx_s1;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rx_s0 <= 1'b1;
            rx_s1 <= 1'b1;
        end else begin
            rx_s0 <= rx;
            rx_s1 <= rx_s0;
        end
    end

    // UART RX FSM
    typedef enum logic [1:0] { RX_IDLE, RX_START, RX_DATA, RX_STOP } rx_st_t;
    rx_st_t      rx_st;
    logic [15:0] rx_cnt;
    logic [2:0]  rx_bit;
    logic [7:0]  rx_shreg;
    logic        rx_valid;
    logic [7:0]  rx_data;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rx_st       <= RX_IDLE;
            rx_cnt      <= 16'd0;
            rx_bit      <= 3'd0;
            rx_shreg    <= 8'd0;
            rx_valid    <= 1'b0;
            rx_data     <= 8'd0;
            rx_activity <= 1'b0;
        end else begin
            rx_valid <= 1'b0;
            case (rx_st)
                RX_IDLE: begin
                    if (!rx_s1) begin
                        rx_st  <= RX_START;
                        rx_cnt <= 16'd0;
                    end
                end
                RX_START: begin
                    if (rx_cnt == HALF_DIV - 1) begin
                        if (!rx_s1) begin
                            rx_cnt <= 16'd0;
                            rx_bit <= 3'd0;
                            rx_st  <= RX_DATA;
                        end else begin
                            rx_st <= RX_IDLE;
                        end
                    end else begin
                        rx_cnt <= rx_cnt + 16'd1;
                    end
                end
                RX_DATA: begin
                    if (rx_cnt == DIV - 1) begin
                        rx_cnt   <= 16'd0;
                        rx_shreg <= {rx_s1, rx_shreg[7:1]};
                        if (rx_bit == 3'd7) begin
                            rx_st <= RX_STOP;
                        end else begin
                            rx_bit <= rx_bit + 3'd1;
                        end
                    end else begin
                        rx_cnt <= rx_cnt + 16'd1;
                    end
                end
                RX_STOP: begin
                    if (rx_cnt == DIV - 1) begin
                        rx_st <= RX_IDLE;
                        if (rx_s1) begin
                            rx_valid    <= 1'b1;
                            rx_data     <= rx_shreg;
                            rx_activity <= ~rx_activity;
                        end
                    end else begin
                        rx_cnt <= rx_cnt + 16'd1;
                    end
                end
            endcase
        end
    end

    // Small 16-byte TX FIFO so echoed bytes never drop
    logic [7:0] tx_fifo [0:15];
    logic [3:0] wr_ptr, rd_ptr;
    logic       fifo_empty, fifo_full;
    assign fifo_empty = (wr_ptr == rd_ptr);
    assign fifo_full  = ((wr_ptr + 4'd1) == rd_ptr);

    logic [7:0] echo_byte;
    always_comb begin
        if (boot_dl_latched && rx_data >= 8'h61 && rx_data <= 8'h7A)
            echo_byte = rx_data - 8'h20; // Uppercase proves Force-Download latch works
        else
            echo_byte = rx_data;
    end

    // UART TX FSM
    logic        tx_busy;
    logic [15:0] tx_cnt;
    logic [3:0]  tx_bit;
    logic [9:0]  tx_shreg;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wr_ptr      <= 4'd0;
            rd_ptr      <= 4'd0;
            tx_busy     <= 1'b0;
            tx_cnt      <= 16'd0;
            tx_bit      <= 4'd0;
            tx_shreg    <= 10'h3FF;
            tx          <= 1'b1;
            tx_activity <= 1'b0;
        end else begin
            if (rx_valid && !fifo_full) begin
                tx_fifo[wr_ptr] <= echo_byte;
                wr_ptr          <= wr_ptr + 4'd1;
            end

            if (!tx_busy) begin
                tx <= 1'b1;
                if (!fifo_empty) begin
                    tx_shreg    <= {1'b1, tx_fifo[rd_ptr], 1'b0};
                    rd_ptr      <= rd_ptr + 4'd1;
                    tx_busy     <= 1'b1;
                    tx_cnt      <= 16'd0;
                    tx_bit      <= 4'd0;
                    tx_activity <= ~tx_activity;
                end
            end else begin
                tx <= tx_shreg[0];
                if (tx_cnt == DIV - 1) begin
                    tx_cnt   <= 16'd0;
                    tx_shreg <= {1'b1, tx_shreg[9:1]};
                    if (tx_bit == 4'd9) begin
                        tx_busy <= 1'b0;
                    end else begin
                        tx_bit <= tx_bit + 4'd1;
                    end
                end else begin
                    tx_cnt <= tx_cnt + 16'd1;
                end
            end
        end
    end
endmodule
