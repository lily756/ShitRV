// RV32C (16-bit Compressed ISA) -> RV32I Combinational Decompressor
// Full RV32C coverage including strict illegal instruction detection for rv32uc-p-rvc.
module zeprv_rvc_dec (
    input  logic [15:0] c_inst,
    output logic [31:0] inst32,
    output logic        is_rvc,
    output logic        illegal
);
    logic [1:0] q;
    logic [2:0] funct3;
    logic [4:0] rd_p, rs1_p, rs2_p;
    logic [4:0] rd_full, rs2_full;

    assign q        = c_inst[1:0];
    assign funct3   = c_inst[15:13];
    assign rd_p     = {2'b01, c_inst[4:2]};
    assign rs1_p    = {2'b01, c_inst[9:7]};
    assign rs2_p    = {2'b01, c_inst[4:2]};
    assign rd_full  = c_inst[11:7];
    assign rs2_full = c_inst[6:2];
    assign is_rvc   = (q != 2'b11);

    // Immediates
    logic [9:0]  nzuimm_addi4spn;
    logic [6:0]  uimm_lwsw;
    logic [5:0]  imm6;
    logic [11:0] imm_j;
    logic [8:0]  imm_b;
    logic [9:0]  imm_addi16sp;
    logic [7:0]  uimm_lwsp;
    logic [7:0]  uimm_swsp;

    assign nzuimm_addi4spn = {c_inst[10:7], c_inst[12:11], c_inst[5], c_inst[6], 2'b00};
    assign uimm_lwsw       = {c_inst[5], c_inst[12:10], c_inst[6], 2'b00};
    assign imm6            = {c_inst[12], c_inst[6:2]};
    assign imm_j           = {c_inst[12], c_inst[8], c_inst[10:9], c_inst[6], c_inst[7],
                              c_inst[2], c_inst[11], c_inst[5:3], 1'b0};
    assign imm_b           = {c_inst[12], c_inst[6:5], c_inst[2], c_inst[11:10], c_inst[4:3], 1'b0};
    assign imm_addi16sp    = {c_inst[12], c_inst[4:3], c_inst[5], c_inst[2], c_inst[6], 4'b0000};
    assign uimm_lwsp       = {c_inst[3:2], c_inst[12], c_inst[6:4], 2'b00};
    assign uimm_swsp       = {c_inst[8:7], c_inst[12:9], 2'b00};

    always_comb begin
        inst32  = 32'h0000_0013; // NOP default
        illegal = 1'b0;

        case (q)
            // -----------------------------------------------------------------
            // Quadrant 0 (2'b00)
            // -----------------------------------------------------------------
            2'b00: begin
                case (funct3)
                    3'b000: begin // C.ADDI4SPN -> addi rd', x2, nzuimm
                        if (nzuimm_addi4spn == 10'd0)
                            illegal = 1'b1;
                        inst32 = {2'b00, nzuimm_addi4spn, 5'd2, 3'b000, rd_p, 7'b0010011};
                    end
                    3'b010: begin // C.LW -> lw rd', uimm(rs1')
                        inst32 = {5'b00000, uimm_lwsw, rs1_p, 3'b010, rd_p, 7'b0000011};
                    end
                    3'b110: begin // C.SW -> sw rs2', uimm(rs1')
                        inst32 = {5'b00000, uimm_lwsw[6:5], rs2_p, rs1_p, 3'b010, uimm_lwsw[4:0], 7'b0100011};
                    end
                    default: illegal = 1'b1;
                endcase
            end

            // -----------------------------------------------------------------
            // Quadrant 1 (2'b01)
            // -----------------------------------------------------------------
            2'b01: begin
                case (funct3)
                    3'b000: begin // C.NOP / C.ADDI -> addi rd, rd, nzimm
                        inst32 = {{6{imm6[5]}}, imm6, rd_full, 3'b000, rd_full, 7'b0010011};
                    end
                    3'b001: begin // C.JAL (RV32) -> jal x1, imm_j
                        inst32 = {imm_j[11], imm_j[10:1], imm_j[11], {8{imm_j[11]}}, 5'd1, 7'b1101111};
                    end
                    3'b010: begin // C.LI -> addi rd, x0, imm
                        inst32 = {{6{imm6[5]}}, imm6, 5'd0, 3'b000, rd_full, 7'b0010011};
                    end
                    3'b011: begin
                        if (rd_full == 5'd2) begin // C.ADDI16SP -> addi x2, x2, nzimm
                            if (imm_addi16sp == 10'd0)
                                illegal = 1'b1;
                            inst32 = {{2{imm_addi16sp[9]}}, imm_addi16sp, 5'd2, 3'b000, 5'd2, 7'b0010011};
                        end else begin // C.LUI -> lui rd, nzimm
                            if (imm6 == 6'd0)
                                illegal = 1'b1;
                            inst32 = {{14{imm6[5]}}, imm6, rd_full, 7'b0110111};
                        end
                    end
                    3'b100: begin
                        case (c_inst[11:10])
                            2'b00: begin // C.SRLI -> srli rd', rd', shamt
                                if (c_inst[12]) illegal = 1'b1; // RV32: shamt[5] must be 0
                                inst32 = {7'b0000000, c_inst[6:2], rs1_p, 3'b101, rs1_p, 7'b0010011};
                            end
                            2'b01: begin // C.SRAI -> srai rd', rd', shamt
                                if (c_inst[12]) illegal = 1'b1;
                                inst32 = {7'b0100000, c_inst[6:2], rs1_p, 3'b101, rs1_p, 7'b0010011};
                            end
                            2'b10: begin // C.ANDI -> andi rd', rd', imm
                                inst32 = {{6{imm6[5]}}, imm6, rs1_p, 3'b111, rs1_p, 7'b0010011};
                            end
                            2'b11: begin
                                if (c_inst[12]) begin
                                    illegal = 1'b1; // Reserved in RV32C
                                end else begin
                                    case (c_inst[6:5])
                                        2'b00: inst32 = {7'b0100000, rs2_p, rs1_p, 3'b000, rs1_p, 7'b0110011}; // C.SUB
                                        2'b01: inst32 = {7'b0000000, rs2_p, rs1_p, 3'b100, rs1_p, 7'b0110011}; // C.XOR
                                        2'b10: inst32 = {7'b0000000, rs2_p, rs1_p, 3'b110, rs1_p, 7'b0110011}; // C.OR
                                        2'b11: inst32 = {7'b0000000, rs2_p, rs1_p, 3'b111, rs1_p, 7'b0110011}; // C.AND
                                    endcase
                                end
                            end
                        endcase
                    end
                    3'b101: begin // C.J -> jal x0, imm_j
                        inst32 = {imm_j[11], imm_j[10:1], imm_j[11], {8{imm_j[11]}}, 5'd0, 7'b1101111};
                    end
                    3'b110: begin // C.BEQZ -> beq rs1', x0, imm_b
                        inst32 = {imm_b[8], {2{imm_b[8]}}, imm_b[8:5], 5'd0, rs1_p, 3'b000, imm_b[4:1], imm_b[8], 7'b1100011};
                    end
                    3'b111: begin // C.BNEZ -> bne rs1', x0, imm_b
                        inst32 = {imm_b[8], {2{imm_b[8]}}, imm_b[8:5], 5'd0, rs1_p, 3'b001, imm_b[4:1], imm_b[8], 7'b1100011};
                    end
                endcase
            end

            // -----------------------------------------------------------------
            // Quadrant 2 (2'b10)
            // -----------------------------------------------------------------
            2'b10: begin
                case (funct3)
                    3'b000: begin // C.SLLI -> slli rd, rd, shamt
                        if (c_inst[12]) illegal = 1'b1; // RV32: shamt[5] must be 0
                        inst32 = {7'b0000000, c_inst[6:2], rd_full, 3'b001, rd_full, 7'b0010011};
                    end
                    3'b010: begin // C.LWSP -> lw rd, uimm(x2)
                        if (rd_full == 5'd0) illegal = 1'b1;
                        inst32 = {4'b0000, uimm_lwsp, 5'd2, 3'b010, rd_full, 7'b0000011};
                    end
                    3'b100: begin
                        if (!c_inst[12]) begin
                            if (rs2_full == 5'd0) begin // C.JR -> jalr x0, 0(rs1)
                                if (rd_full == 5'd0) illegal = 1'b1;
                                inst32 = {12'd0, rd_full, 3'b000, 5'd0, 7'b1100111};
                            end else begin // C.MV -> add rd, x0, rs2
                                inst32 = {7'b0000000, rs2_full, 5'd0, 3'b000, rd_full, 7'b0110011};
                            end
                        end else begin
                            if (rs2_full == 5'd0) begin
                                if (rd_full == 5'd0) begin // C.EBREAK
                                    inst32 = 32'h0010_0073;
                                end else begin // C.JALR -> jalr x1, 0(rs1)
                                    inst32 = {12'd0, rd_full, 3'b000, 5'd1, 7'b1100111};
                                end
                            end else begin // C.ADD -> add rd, rd, rs2
                                inst32 = {7'b0000000, rs2_full, rd_full, 3'b000, rd_full, 7'b0110011};
                            end
                        end
                    end
                    3'b110: begin // C.SWSP -> sw rs2, uimm(x2)
                        inst32 = {4'b0000, uimm_swsp[7:5], rs2_full, 5'd2, 3'b010, uimm_swsp[4:0], 7'b0100011};
                    end
                    default: illegal = 1'b1;
                endcase
            end

            default: begin
                inst32  = 32'h0000_0013;
                illegal = 1'b0;
            end
        endcase
    end
endmodule
