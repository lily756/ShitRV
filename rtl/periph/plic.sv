// ZEP-RV32 SiFive-Compatible 16-Source PLIC on AMBA APB3 (0x0C00_0000)
// Area-Optimized (~110 LUT4): 1-bit priority (0=masked, 1=enabled) + 1-bit threshold
// 100% compatible with mainline Linux `sifive,plic-1.0.0` (sets prio=1, threshold=0)!
module plic #(
    parameter int N_IRQS = 16
) (
    input  logic              clk,
    input  logic              rst_n,

    input  logic              psel,
    input  logic              penable,
    input  logic              pwrite,
    input  logic [31:0]       paddr,
    input  logic [31:0]       pwdata,
    input  logic [3:0]        pstrb,
    output logic [31:0]       prdata,
    output logic              pready,
    output logic              pslverr,

    input  logic [N_IRQS-1:1] irq_src_i,
    output logic              irq_m_ext_o,
    output logic              irq_s_ext_o
);
    logic [N_IRQS-1:1] prio_en; // 1 = priority >= 1 (enabled), 0 = masked
    logic [N_IRQS-1:1] claimed;
    logic [N_IRQS-1:1] en_ctx0, en_ctx1;
    logic              thr_ctx0, thr_ctx1;

    wire [N_IRQS-1:1] pending = irq_src_i & ~claimed;
    wire [N_IRQS-1:1] act0    = thr_ctx0 ? '0 : (pending & en_ctx0 & prio_en);
    wire [N_IRQS-1:1] act1    = thr_ctx1 ? '0 : (pending & en_ctx1 & prio_en);

    function automatic logic [3:0] first_one(input logic [N_IRQS-1:1] v);
        logic [3:0] id;
        id = 4'd0;
        for (int i = N_IRQS-1; i >= 1; i--)
            if (v[i]) id = 4'(i);
        return id;
    endfunction

    wire [3:0] best_id0 = first_one(act0);
    wire [3:0] best_id1 = first_one(act1);

    wire [21:0] off   = paddr[21:0];
    wire        wr_en = psel && penable &&  pwrite;
    wire        rd_en = psel && penable && !pwrite;

    assign pready  = 1'b1;
    assign pslverr = 1'b0;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            prio_en     <= '0;
            claimed     <= '0;
            en_ctx0     <= '0;
            en_ctx1     <= '0;
            thr_ctx0    <= 1'b0;
            thr_ctx1    <= 1'b0;
            irq_m_ext_o <= 1'b0;
            irq_s_ext_o <= 1'b0;
        end else begin
            irq_m_ext_o <= |act0;
            irq_s_ext_o <= |act1;

            if (rd_en) begin
                if (off[21] && !off[12] && off[2] && best_id0 != 4'd0) claimed[best_id0] <= 1'b1;
                if (off[21] &&  off[12] && off[2] && best_id1 != 4'd0) claimed[best_id1] <= 1'b1;
            end

            if (wr_en) begin
                if (!off[21] && !off[13] && !off[12] && off[5:2] != 4'd0) begin
                    prio_en[off[5:2]] <= |pwdata[2:0];
                end else if (!off[21] && off[13]) begin
                    if (!off[7]) en_ctx0 <= pwdata[N_IRQS-1:1];
                    else         en_ctx1 <= pwdata[N_IRQS-1:1];
                end else if (off[21]) begin
                    if (!off[2]) begin
                        if (!off[12]) thr_ctx0 <= |pwdata[2:0];
                        else          thr_ctx1 <= |pwdata[2:0];
                    end else if (pwdata[3:0] != 4'd0) begin
                        claimed[pwdata[3:0]] <= 1'b0;
                    end
                end
            end
        end
    end

    always_comb begin
        prdata = 32'd0;
        if (!off[21] && !off[13] && !off[12] && off[5:2] != 4'd0) begin
            prdata = {31'd0, prio_en[off[5:2]]};
        end else if (!off[21] && !off[13] && off[12]) begin
            prdata = {16'd0, pending, 1'b0};
        end else if (!off[21] && off[13]) begin
            prdata = off[7] ? {16'd0, en_ctx1, 1'b0} : {16'd0, en_ctx0, 1'b0};
        end else if (off[21]) begin
            if (!off[2]) prdata = {31'd0, off[12] ? thr_ctx1 : thr_ctx0};
            else         prdata = {28'd0, off[12] ? best_id1 : best_id0};
        end
    end
endmodule
