// ZEP-RV32 Standard RISC-V CLINT on AMBA APB3 (0x0200_0000) — Ultra-Compact (~150 LUT4)
// 40-bit monotonic 1 MHz timebase (12.7 days before wrap; upper 24b zero-extended to 64b!)
module clint #(
    parameter int TICK_DIV = 36
) (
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

    output logic [63:0] mtime_o,
    output logic        irq_m_soft_o,
    output logic        irq_m_timer_o
);
    logic        msip;
    logic [39:0] mtime;
    logic [39:0] mtimecmp;
    logic [5:0]  div_cnt;

    wire wr_en = psel && penable && pwrite;
    assign pready       = 1'b1;
    assign pslverr      = 1'b0;
    assign mtime_o      = {24'd0, mtime};
    assign irq_m_soft_o = msip;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            msip          <= 1'b0;
            mtime         <= 40'd0;
            mtimecmp      <= 40'hFF_FFFF_FFFF;
            div_cnt       <= 6'd0;
            irq_m_timer_o <= 1'b0;
        end else begin
            if (div_cnt == 6'(TICK_DIV - 1)) begin
                div_cnt <= 6'd0;
                mtime   <= mtime + 40'd1;
            end else begin
                div_cnt <= div_cnt + 6'd1;
            end

            if (wr_en) begin
                if      (!paddr[15] && !paddr[14])            msip            <= pwdata[0];
                else if (!paddr[15] &&  paddr[14] && !paddr[2]) mtimecmp[31:0]  <= pwdata;
                else if (!paddr[15] &&  paddr[14] &&  paddr[2]) mtimecmp[39:32] <= pwdata[7:0];
                else if ( paddr[15] && !paddr[2])               mtime[31:0]     <= pwdata;
                else if ( paddr[15] &&  paddr[2])               mtime[39:32]    <= pwdata[7:0];
            end

            irq_m_timer_o <= (mtime >= mtimecmp);
        end
    end

    always_comb begin
        if      (!paddr[15] && !paddr[14])              prdata = {31'd0, msip};
        else if (!paddr[15] &&  paddr[14] && !paddr[2]) prdata = mtimecmp[31:0];
        else if (!paddr[15] &&  paddr[14] &&  paddr[2]) prdata = {24'd0, mtimecmp[39:32]};
        else if ( paddr[15] && !paddr[2])               prdata = mtime[31:0];
        else                                            prdata = {24'd0, mtime[39:32]};
    end
endmodule
