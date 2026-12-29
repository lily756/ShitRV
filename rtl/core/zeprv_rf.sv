// ZEP-RV32 Register File (32 x 32-bit)
// Area-Optimized for GW1NR-9C (~65 LUT4 + 2 FREE BSRAMs instead of 356 LUT4 / 32 SSRAMs!):
// Uses 2x Gowin SDPB BSRAM banks (1 per read port) with synchronous ID->EX read + WB->EX bypass!
module zeprv_rf #(
    parameter bit DUAL_ISSUE = 1'b0
) (
    input  logic        clk,
    input  logic        rst_n,

    input  logic        rd_en,
    input  logic [4:0]  rs1_p0_i,
    input  logic [4:0]  rs2_p0_i,
    output logic [31:0] rdata1_p0_o,
    output logic [31:0] rdata2_p0_o,

    input  logic [4:0]  rs1_p1_i,
    input  logic [4:0]  rs2_p1_i,
    output logic [31:0] rdata1_p1_o,
    output logic [31:0] rdata2_p1_o,

    input  logic        we_p0_i,
    input  logic [4:0]  waddr_p0_i,
    input  logic [31:0] wdata_p0_i,

    input  logic        we_p1_i,
    input  logic [4:0]  waddr_p1_i,
    input  logic [31:0] wdata_p1_i
);
    // 2x 32x32-bit BSRAM banks (0 LUTs, 0 SSRAMs! Uses 2 of our 7 free GW1NR-9C BSRAMs!)
    logic [31:0] regs_b0 [0:31] /* synthesis syn_ramstyle = "block_ram" */;
    logic [31:0] regs_b1 [0:31] /* synthesis syn_ramstyle = "block_ram" */;
`ifdef SIMULATION
    initial begin
        for (int i = 0; i < 32; i++) begin regs_b0[i] = 32'd0; regs_b1[i] = 32'd0; end
    end
`endif

    logic [4:0]  held_rs1, held_rs2;
    wire  [4:0]  raddr1 = rd_en ? rs1_p0_i : held_rs1;
    wire  [4:0]  raddr2 = rd_en ? rs2_p0_i : held_rs2;
    logic [31:0] q1_ram, q2_ram;
    logic [31:0] byp1_data, byp2_data;
    logic        byp1_en, byp2_en, zero1_r, zero2_r;

    // Pure synchronous write + synchronous read (clean Gowin SDPB BSRAM inference!)
    always_ff @(posedge clk) begin
        if (we_p0_i && (waddr_p0_i != 5'd0)) begin
            regs_b0[waddr_p0_i] <= wdata_p0_i;
            regs_b1[waddr_p0_i] <= wdata_p0_i;
        end
        q1_ram <= regs_b0[raddr1];
        q2_ram <= regs_b1[raddr2];
    end

    // Track WB->EX bypass & x0=0 (handles both active issue AND stalled EX WB snooping!)
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            held_rs1  <= 5'd0; held_rs2  <= 5'd0;
            byp1_en   <= 1'b0; byp2_en   <= 1'b0;
            byp1_data <= 32'd0; byp2_data <= 32'd0;
            zero1_r   <= 1'b1; zero2_r   <= 1'b1;
        end else if (rd_en) begin
            held_rs1 <= rs1_p0_i;
            held_rs2 <= rs2_p0_i;
            zero1_r  <= (rs1_p0_i == 5'd0);
            zero2_r  <= (rs2_p0_i == 5'd0);
            if (we_p0_i && (waddr_p0_i != 5'd0) && (waddr_p0_i == rs1_p0_i)) begin
                byp1_en <= 1'b1; byp1_data <= wdata_p0_i;
            end else begin
                byp1_en <= 1'b0;
            end
            if (we_p0_i && (waddr_p0_i != 5'd0) && (waddr_p0_i == rs2_p0_i)) begin
                byp2_en <= 1'b1; byp2_data <= wdata_p0_i;
            end else begin
                byp2_en <= 1'b0;
            end
        end else begin
            // Stalled: BSRAM re-reads held_rs1/2 every cycle, so any retiring WB write
            // shows up either via bypass on this cycle or in BSRAM on the next cycle!
            if (we_p0_i && (waddr_p0_i != 5'd0) && (waddr_p0_i == held_rs1)) begin
                byp1_en <= 1'b1; byp1_data <= wdata_p0_i;
            end
            if (we_p0_i && (waddr_p0_i != 5'd0) && (waddr_p0_i == held_rs2)) begin
                byp2_en <= 1'b1; byp2_data <= wdata_p0_i;
            end
        end
    end

    assign rdata1_p0_o = zero1_r ? 32'd0 : (byp1_en ? byp1_data : q1_ram);
    assign rdata2_p0_o = zero2_r ? 32'd0 : (byp2_en ? byp2_data : q2_ram);
    assign rdata1_p1_o = 32'd0;
    assign rdata2_p1_o = 32'd0;
endmodule
