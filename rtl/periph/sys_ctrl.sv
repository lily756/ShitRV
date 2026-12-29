// ZEP-RV32 System Control Peripheral on AMBA APB3 (0x1000_1000) — Ultra-Compact (~15 LUT4!)
module sys_ctrl #(
    parameter bit         DUAL_ISSUE = 1'b0,
    parameter bit         ENABLE_BTB = 1'b0,
    parameter logic [7:0] SYS_MHZ    = 8'd36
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

    input  logic        boot_dl_latched_i,
    input  logic        psram_calib_done_i,
    output logic        cpu_soft_rst_o
);
    logic [7:0] ram_mb_r;
    logic [3:0] rst_cnt_r;

    assign pready         = 1'b1;
    assign pslverr        = 1'b0;
    assign cpu_soft_rst_o = (rst_cnt_r != 4'd0);

    wire wr_en = psel && penable && pwrite;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ram_mb_r  <= 8'd8;
            rst_cnt_r <= 4'd0;
        end else begin
            if (rst_cnt_r != 4'd0) rst_cnt_r <= rst_cnt_r - 4'd1;
            if (wr_en) begin
                if (paddr[3:2] == 2'd1) ram_mb_r <= pwdata[15:8];
                if (paddr[3:2] == 2'd2 && pwdata == 32'h5A45_0001) rst_cnt_r <= 4'd15;
            end
        end
    end

    // Compact 16-bit-only status readback (0 upper-16b LUTs in APB3 mux!)
    assign prdata = {16'd0, ram_mb_r, 6'd0, psram_calib_done_i, boot_dl_latched_i};
endmodule
