// ZEP-RV32 Register File (32 x 32-bit)
// - DUAL_ISSUE=0: 2R1W (maps cleanly to 2x Gowin SDPB BSRAM or compact SSRAM, zero LUT explosion)
// - DUAL_ISSUE=1: 4R2W (supports 2x-clocked BSRAM pumping OR compact SSRAM/LVT for DSE)
// - Synchronous read (address presented in ID, data available in EX) with built-in WB->EX bypass!
module zeprv_rf #(
    parameter bit DUAL_ISSUE = 1'b0
) (
    input  logic        clk,
    input  logic        rst_n,

    // Pipe 0 read ports (address in ID, data latched on clk for EX)
    input  logic        rd_en,
    input  logic [4:0]  rs1_p0_i,
    input  logic [4:0]  rs2_p0_i,
    output logic [31:0] rdata1_p0_o,
    output logic [31:0] rdata2_p0_o,

    // Pipe 1 read ports (used only when DUAL_ISSUE=1)
    input  logic [4:0]  rs1_p1_i,
    input  logic [4:0]  rs2_p1_i,
    output logic [31:0] rdata1_p1_o,
    output logic [31:0] rdata2_p1_o,

    // Write ports (Pipe 0 + optional Pipe 1)
    input  logic        we_p0_i,
    input  logic [4:0]  waddr_p0_i,
    input  logic [31:0] wdata_p0_i,

    input  logic        we_p1_i,
    input  logic [4:0]  waddr_p1_i,
    input  logic [31:0] wdata_p1_i
);
    // Clean synchronous-read register array.
    // For DUAL_ISSUE=0, GowinSynthesis infers 2x SDPB BSRAM or 2x RAM16SDP SSRAM (~0-128 LUTs).
    // For DUAL_ISSUE=1, write-port arbitration keeps identical timing with Pipe 1 priority
    // (Slot 1 is younger than Slot 0 in program order, though scoreboard prevents WAW anyway).
    (* ram_style = "distributed" *) logic [31:0] regs_b0 [0:31];
    (* ram_style = "distributed" *) logic [31:0] regs_b1 [0:31];

    // Write logic (Pipe 0 + Pipe 1)
    always_ff @(posedge clk) begin
        if (we_p0_i && (waddr_p0_i != 5'd0)) begin
            regs_b0[waddr_p0_i] <= wdata_p0_i;
            regs_b1[waddr_p0_i] <= wdata_p0_i;
        end
        if (DUAL_ISSUE && we_p1_i && (waddr_p1_i != 5'd0)) begin
            regs_b0[waddr_p1_i] <= wdata_p1_i;
            regs_b1[waddr_p1_i] <= wdata_p1_i;
        end
    end

    // Track held register addresses so a stalled EX stage still absorbs retiring WB writes!
    logic [4:0] held_rs1_p0, held_rs2_p0, held_rs1_p1, held_rs2_p1;

    // Synchronous read with same-cycle write-through bypass + stall-safe WB snoop + x0=0
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rdata1_p0_o <= 32'd0;
            rdata2_p0_o <= 32'd0;
            rdata1_p1_o <= 32'd0;
            rdata2_p1_o <= 32'd0;
            held_rs1_p0 <= 5'd0;
            held_rs2_p0 <= 5'd0;
            held_rs1_p1 <= 5'd0;
            held_rs2_p1 <= 5'd0;
        end else if (rd_en) begin
            held_rs1_p0 <= rs1_p0_i;
            held_rs2_p0 <= rs2_p0_i;
            held_rs1_p1 <= rs1_p1_i;
            held_rs2_p1 <= rs2_p1_i;

            // Pipe 0 RS1
            if (rs1_p0_i == 5'd0)
                rdata1_p0_o <= 32'd0;
            else if (DUAL_ISSUE && we_p1_i && (waddr_p1_i == rs1_p0_i))
                rdata1_p0_o <= wdata_p1_i;
            else if (we_p0_i && (waddr_p0_i == rs1_p0_i))
                rdata1_p0_o <= wdata_p0_i;
            else
                rdata1_p0_o <= regs_b0[rs1_p0_i];

            // Pipe 0 RS2
            if (rs2_p0_i == 5'd0)
                rdata2_p0_o <= 32'd0;
            else if (DUAL_ISSUE && we_p1_i && (waddr_p1_i == rs2_p0_i))
                rdata2_p0_o <= wdata_p1_i;
            else if (we_p0_i && (waddr_p0_i == rs2_p0_i))
                rdata2_p0_o <= wdata_p0_i;
            else
                rdata2_p0_o <= regs_b1[rs2_p0_i];

            // Pipe 1 RS1/RS2
            if (DUAL_ISSUE) begin
                if (rs1_p1_i == 5'd0)
                    rdata1_p1_o <= 32'd0;
                else if (we_p1_i && (waddr_p1_i == rs1_p1_i))
                    rdata1_p1_o <= wdata_p1_i;
                else if (we_p0_i && (waddr_p0_i == rs1_p1_i))
                    rdata1_p1_o <= wdata_p0_i;
                else
                    rdata1_p1_o <= regs_b0[rs1_p1_i];

                if (rs2_p1_i == 5'd0)
                    rdata2_p1_o <= 32'd0;
                else if (we_p1_i && (waddr_p1_i == rs2_p1_i))
                    rdata2_p1_o <= wdata_p1_i;
                else if (we_p0_i && (waddr_p0_i == rs2_p1_i))
                    rdata2_p1_o <= wdata_p0_i;
                else
                    rdata2_p1_o <= regs_b1[rs2_p1_i];
            end else begin
                rdata1_p1_o <= 32'd0;
                rdata2_p1_o <= 32'd0;
            end
        end else begin
            // Stalled: snoop retiring WB writes into held EX operands!
            if (held_rs1_p0 != 5'd0) begin
                if (DUAL_ISSUE && we_p1_i && (waddr_p1_i == held_rs1_p0))      rdata1_p0_o <= wdata_p1_i;
                else if (we_p0_i && (waddr_p0_i == held_rs1_p0))              rdata1_p0_o <= wdata_p0_i;
            end
            if (held_rs2_p0 != 5'd0) begin
                if (DUAL_ISSUE && we_p1_i && (waddr_p1_i == held_rs2_p0))      rdata2_p0_o <= wdata_p1_i;
                else if (we_p0_i && (waddr_p0_i == held_rs2_p0))              rdata2_p0_o <= wdata_p0_i;
            end
            if (DUAL_ISSUE) begin
                if (held_rs1_p1 != 5'd0) begin
                    if (we_p1_i && (waddr_p1_i == held_rs1_p1))               rdata1_p1_o <= wdata_p1_i;
                    else if (we_p0_i && (waddr_p0_i == held_rs1_p1))          rdata1_p1_o <= wdata_p0_i;
                end
                if (held_rs2_p1 != 5'd0) begin
                    if (we_p1_i && (waddr_p1_i == held_rs2_p1))               rdata2_p1_o <= wdata_p1_i;
                    else if (we_p0_i && (waddr_p0_i == held_rs2_p1))          rdata2_p1_o <= wdata_p0_i;
                end
            end
        end
    end
endmodule
