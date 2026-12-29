// ZEP-RV32 32-bit GPIO with Synchronized Edge Interrupts on AMBA APB3 (0x1000_2000)
module gpio #(
    parameter int WIDTH = 16 // Compact 16-bit physical IO (bits 5:0 = LEDs, bit 6 = S2, etc.)
) (
    input  logic             clk,
    input  logic             rst_n,

    input  logic             psel,
    input  logic             penable,
    input  logic             pwrite,
    input  logic [31:0]      paddr,
    input  logic [31:0]      pwdata,
    input  logic [3:0]       pstrb,
    output logic [31:0]      prdata,
    output logic             pready,
    output logic             pslverr,

    output logic [WIDTH-1:0] gpio_out_o,
    output logic [WIDTH-1:0] gpio_oe_o,
    input  logic [WIDTH-1:0] gpio_in_i,
    output logic             irq_o
);
    logic [WIDTH-1:0] dir_r, out_r, ien_r, itype_r, ists_r;
    logic [WIDTH-1:0] sync0, sync1, prev_in;

    assign pready     = 1'b1;
    assign pslverr    = 1'b0;
    assign gpio_out_o = out_r;
    assign gpio_oe_o  = dir_r;
    assign irq_o      = |(ists_r & ien_r);

    wire [WIDTH-1:0] rise_edge =  sync1 & ~prev_in;
    wire [WIDTH-1:0] fall_edge = ~sync1 &  prev_in;
    wire [WIDTH-1:0] trig_edge = (itype_r & fall_edge) | (~itype_r & rise_edge);

    wire wr_en = psel && penable && pwrite;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            dir_r   <= '0;
            out_r   <= '0;
            ien_r   <= '0;
            itype_r <= '0;
            ists_r  <= '0;
            sync0   <= '0;
            sync1   <= '0;
            prev_in <= '0;
        end else begin
            sync0   <= gpio_in_i;
            sync1   <= sync0;
            prev_in <= sync1;

            ists_r <= (ists_r | (trig_edge & ien_r));

            if (wr_en) begin
                case (paddr[4:2])
                    3'd0: dir_r   <= pwdata[WIDTH-1:0];
                    3'd1: out_r   <= pwdata[WIDTH-1:0];
                    3'd3: ien_r   <= pwdata[WIDTH-1:0];
                    3'd4: itype_r <= pwdata[WIDTH-1:0];
                    3'd5: ists_r  <= (ists_r & ~pwdata[WIDTH-1:0]) | (trig_edge & ien_r); // W1C
                    default: ;
                endcase
            end
        end
    end

    always_comb begin
        case (paddr[4:2])
            3'd0: prdata = {{(32-WIDTH){1'b0}}, dir_r};
            3'd1: prdata = {{(32-WIDTH){1'b0}}, out_r};
            3'd2: prdata = {{(32-WIDTH){1'b0}}, sync1};
            3'd3: prdata = {{(32-WIDTH){1'b0}}, ien_r};
            3'd4: prdata = {{(32-WIDTH){1'b0}}, itype_r};
            3'd5: prdata = {{(32-WIDTH){1'b0}}, ists_r};
            default: prdata = 32'd0;
        endcase
    end
endmodule
