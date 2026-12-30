// ZEP-RV32 Package: RV32IMAC_Zicsr_Zifencei + Sv32 MMU Definitions
`ifndef ZEPRV_PKG_SV
`define ZEPRV_PKG_SV

package zeprv_pkg;

    // -------------------------------------------------------------------------
    // Privilege Modes
    // -------------------------------------------------------------------------
    localparam logic [1:0] PRIV_U = 2'b00;
    localparam logic [1:0] PRIV_S = 2'b01;
    localparam logic [1:0] PRIV_M = 2'b11;

    // -------------------------------------------------------------------------
    // Opcodes (RV32IMA + Zicsr + Zifencei)
    // -------------------------------------------------------------------------
    localparam logic [6:0] OP_LUI     = 7'b0110111;
    localparam logic [6:0] OP_AUIPC   = 7'b0010111;
    localparam logic [6:0] OP_JAL     = 7'b1101111;
    localparam logic [6:0] OP_JALR    = 7'b1100111;
    localparam logic [6:0] OP_BRANCH  = 7'b1100011;
    localparam logic [6:0] OP_LOAD    = 7'b0000011;
    localparam logic [6:0] OP_STORE   = 7'b0100011;
    localparam logic [6:0] OP_OP_IMM  = 7'b0010011;
    localparam logic [6:0] OP_OP      = 7'b0110011;
    localparam logic [6:0] OP_MISC_MEM= 7'b0001111;
    localparam logic [6:0] OP_SYSTEM  = 7'b1110011;
    localparam logic [6:0] OP_AMO     = 7'b0101111;

    // -------------------------------------------------------------------------
    // ALU Operations
    // -------------------------------------------------------------------------
    typedef enum logic [3:0] {
        ALU_ADD  = 4'd0,
        ALU_SUB  = 4'd1,
        ALU_SLL  = 4'd2,
        ALU_SLT  = 4'd3,
        ALU_SLTU = 4'd4,
        ALU_XOR  = 4'd5,
        ALU_SRL  = 4'd6,
        ALU_SRA  = 4'd7,
        ALU_OR   = 4'd8,
        ALU_AND  = 4'd9,
        ALU_PASS = 4'd10  // Pass operand B (LUI)
    } alu_op_t;

    // -------------------------------------------------------------------------
    // M-Extension Operations (funct3)
    // -------------------------------------------------------------------------
    typedef enum logic [2:0] {
        MD_MUL    = 3'd0,
        MD_MULH   = 3'd1,
        MD_MULHSU = 3'd2,
        MD_MULHU  = 3'd3,
        MD_DIV    = 3'd4,
        MD_DIVU   = 3'd5,
        MD_REM    = 3'd6,
        MD_REMU   = 3'd7
    } muldiv_op_t;

    // -------------------------------------------------------------------------
    // A-Extension AMO Operations (funct5)
    // -------------------------------------------------------------------------
    localparam logic [4:0] AMO_LR   = 5'b00010;
    localparam logic [4:0] AMO_SC   = 5'b00011;
    localparam logic [4:0] AMO_SWAP = 5'b00001;
    localparam logic [4:0] AMO_ADD  = 5'b00000;
    localparam logic [4:0] AMO_XOR  = 5'b00100;
    localparam logic [4:0] AMO_AND  = 5'b01100;
    localparam logic [4:0] AMO_OR   = 5'b01000;
    localparam logic [4:0] AMO_MIN  = 5'b10000;
    localparam logic [4:0] AMO_MAX  = 5'b10100;
    localparam logic [4:0] AMO_MINU = 5'b11000;
    localparam logic [4:0] AMO_MAXU = 5'b11100;

    // -------------------------------------------------------------------------
    // Exception & Interrupt Cause Codes
    // -------------------------------------------------------------------------
    localparam logic [3:0] EXC_INST_MISALIGN  = 4'd0;
    localparam logic [3:0] EXC_INST_ACCESS    = 4'd1;
    localparam logic [3:0] EXC_ILLEGAL_INST   = 4'd2;
    localparam logic [3:0] EXC_BREAKPOINT     = 4'd3;
    localparam logic [3:0] EXC_LOAD_MISALIGN  = 4'd4;
    localparam logic [3:0] EXC_LOAD_ACCESS    = 4'd5;
    localparam logic [3:0] EXC_STORE_MISALIGN = 4'd6;
    localparam logic [3:0] EXC_STORE_ACCESS   = 4'd7;
    localparam logic [3:0] EXC_ECALL_U        = 4'd8;
    localparam logic [3:0] EXC_ECALL_S        = 4'd9;
    localparam logic [3:0] EXC_ECALL_M        = 4'd11;
    localparam logic [3:0] EXC_INST_PAGE_FLT  = 4'd12;
    localparam logic [3:0] EXC_LOAD_PAGE_FLT  = 4'd13;
    localparam logic [3:0] EXC_STORE_PAGE_FLT = 4'd15;

    localparam logic [3:0] IRQ_S_SOFT  = 4'd1;
    localparam logic [3:0] IRQ_M_SOFT  = 4'd3;
    localparam logic [3:0] IRQ_S_TIMER = 4'd5;
    localparam logic [3:0] IRQ_M_TIMER = 4'd7;
    localparam logic [3:0] IRQ_S_EXT   = 4'd9;
    localparam logic [3:0] IRQ_M_EXT   = 4'd11;

    // -------------------------------------------------------------------------
    // CSR Addresses (M-mode, S-mode, Counters)
    // -------------------------------------------------------------------------
    localparam logic [11:0] CSR_SSTATUS    = 12'h100;
    localparam logic [11:0] CSR_SIE        = 12'h104;
    localparam logic [11:0] CSR_STVEC      = 12'h105;
    localparam logic [11:0] CSR_SCOUNTEREN = 12'h106;
    localparam logic [11:0] CSR_SSCRATCH   = 12'h140;
    localparam logic [11:0] CSR_SEPC       = 12'h141;
    localparam logic [11:0] CSR_SCAUSE     = 12'h142;
    localparam logic [11:0] CSR_STVAL      = 12'h143;
    localparam logic [11:0] CSR_SIP        = 12'h144;
    localparam logic [11:0] CSR_SATP       = 12'h180;

    localparam logic [11:0] CSR_MSTATUS    = 12'h300;
    localparam logic [11:0] CSR_MISA       = 12'h301;
    localparam logic [11:0] CSR_MEDELEG    = 12'h302;
    localparam logic [11:0] CSR_MIDELEG    = 12'h303;
    localparam logic [11:0] CSR_MIE        = 12'h304;
    localparam logic [11:0] CSR_MTVEC      = 12'h305;
    localparam logic [11:0] CSR_MCOUNTEREN = 12'h306;
    localparam logic [11:0] CSR_MSTATUSH   = 12'h310;
    localparam logic [11:0] CSR_MSCRATCH   = 12'h340;
    localparam logic [11:0] CSR_MEPC       = 12'h341;
    localparam logic [11:0] CSR_MCAUSE     = 12'h342;
    localparam logic [11:0] CSR_MTVAL      = 12'h343;
    localparam logic [11:0] CSR_MIP        = 12'h344;
    localparam logic [11:0] CSR_PMPCFG0    = 12'h3A0;
    localparam logic [11:0] CSR_PMPADDR0   = 12'h3B0;

    localparam logic [11:0] CSR_MCYCLE     = 12'hB00;
    localparam logic [11:0] CSR_MINSTRET   = 12'hB02;
    localparam logic [11:0] CSR_MCYCLEH    = 12'hB80;
    localparam logic [11:0] CSR_MINSTRETH  = 12'hB82;

    localparam logic [11:0] CSR_CYCLE      = 12'hC00;
    localparam logic [11:0] CSR_TIME       = 12'hC01;
    localparam logic [11:0] CSR_INSTRET    = 12'hC02;
    localparam logic [11:0] CSR_CYCLEH     = 12'hC80;
    localparam logic [11:0] CSR_TIMEH      = 12'hC81;
    localparam logic [11:0] CSR_INSTRETH   = 12'hC82;

    localparam logic [11:0] CSR_MVENDORID  = 12'hF11;
    localparam logic [11:0] CSR_MARCHID    = 12'hF12;
    localparam logic [11:0] CSR_MIMPID     = 12'hF13;
    localparam logic [11:0] CSR_MHARTID    = 12'hF14;

    // -------------------------------------------------------------------------
    // 8 MB RAM + 4 MB Flash Single-BSRAM Prefix-Encoded Physical Cache Tag (13-bit Tag)
    //   tag[12] == 1       -> Main RAM  (0x8000_0000..0x807F_FFFF, 8 MB): PA[22:12]
    //   tag[12:11] == 2'b01-> Flash XIP (0x2000_0000..0x203F_FFFF, 4 MB): PA[21:12]
    //   tag[12:11] == 2'b00-> BootROM   (0x0000_0000..0x0000_0FFF, 4 KB)
    // -------------------------------------------------------------------------
    function automatic logic is_cacheable_pa(input logic [31:0] pa);
        // Reserved framebuffers 0x807A_0000..0x807F_FFFF are uncached (pure bit-mask: 5 LUTs!)
        if ((pa[31:19] == 13'h100F) && (pa[18:17] != 2'b00))
            return 1'b0;
        if (pa[31:23] == 9'b1000_0000_0)   // 0x8000_0000..0x807F_FFFF (8 MB SiP PSRAM)
            return 1'b1;
        if (pa[31:22] == 10'b0010_0000_00) // 0x2000_0000..0x203F_FFFF (4 MB Flash XIP)
            return 1'b1;
        if (pa[31:12] == 20'h00000)        // 0x0000_0000..0x0000_0FFF (4 KB BootROM)
            return 1'b1;
        return 1'b0;
    endfunction

    // Zero-gate cacheable tag encoding (exact for BootROM 0x0000_0xxx, Flash 0x20xx_xxxx, PSRAM 0x80xx_xxxx;
    // uncacheable addresses have is_cacheable_pa==0 so tag is don't-care):
    function automatic logic [12:0] encode_ctag(input logic [31:0] pa);
        return {pa[31], pa[29], pa[22:12]};
    endfunction

    // -------------------------------------------------------------------------
    // Shared ALU helper (1 adder/subtractor + 1 reversible barrel shifter!)
    // -------------------------------------------------------------------------
    function automatic logic [31:0] bitrev32(input logic [31:0] x);
        logic [31:0] y;
        for (int i = 0; i < 32; i++) y[i] = x[31 - i];
        return y;
    endfunction

    function automatic logic [31:0] exec_alu(
        input alu_op_t     op,
        input logic [31:0] a,
        input logic [31:0] b
    );
        logic        is_sub, is_left, is_arith, lt_s, lt_u;
        logic [32:0] sum_ext;
        logic [31:0] sh_in, sh_res;
        logic signed [32:0] sh_ext;

        // Single 33-bit add/sub shared across ADD, SUB, SLT, SLTU
        is_sub  = (op == ALU_SUB) || (op == ALU_SLT) || (op == ALU_SLTU);
        sum_ext = {1'b0, a} + {1'b0, is_sub ? ~b : b} + {32'd0, is_sub};
        lt_u    = ~sum_ext[32]; // borrow occurred iff a < b unsigned
        lt_s    = (a[31] != b[31]) ? a[31] : sum_ext[31];

        is_left  = (op == ALU_SLL);
        is_arith = (op == ALU_SRA);
        sh_in    = is_left ? bitrev32(a) : a;
        sh_ext   = $signed({is_arith ? sh_in[31] : 1'b0, sh_in}) >>> b[4:0];
        sh_res   = is_left ? bitrev32(sh_ext[31:0]) : sh_ext[31:0];

        case (op)
            ALU_ADD,
            ALU_SUB:  return sum_ext[31:0];
            ALU_SLL,
            ALU_SRL,
            ALU_SRA:  return sh_res;
            ALU_SLT:  return {31'd0, lt_s};
            ALU_SLTU: return {31'd0, lt_u};
            ALU_XOR:  return a ^ b;
            ALU_OR:   return a | b;
            ALU_AND:  return a & b;
            ALU_PASS: return b;
            default:  return 32'd0;
        endcase
    endfunction

    // -------------------------------------------------------------------------
    // RV32C (16-bit Compressed ISA) -> {illegal, inst32} Pure Combinational Decoder
    // Inlined as package function so GowinSynthesis never sweeps a wrapper module (0 NL0002 WARN!)
    // -------------------------------------------------------------------------
    function automatic logic [32:0] decode_rvc(input logic [15:0] c_inst);
        logic [1:0]  q;
        logic [2:0]  funct3;
        logic [4:0]  rd_p, rs1_p, rs2_p, rd_full, rs2_full;
        logic [9:0]  nzuimm_addi4spn, imm_addi16sp;
        logic [6:0]  uimm_lwsw;
        logic [5:0]  imm6;
        logic [11:0] imm_j;
        logic [8:0]  imm_b;
        logic [7:0]  uimm_lwsp, uimm_swsp;
        logic [31:0] inst32;
        logic        illegal;

        q               = c_inst[1:0];
        funct3          = c_inst[15:13];
        rd_p            = {2'b01, c_inst[4:2]};
        rs1_p           = {2'b01, c_inst[9:7]};
        rs2_p           = {2'b01, c_inst[4:2]};
        rd_full         = c_inst[11:7];
        rs2_full        = c_inst[6:2];
        nzuimm_addi4spn = {c_inst[10:7], c_inst[12:11], c_inst[5], c_inst[6], 2'b00};
        uimm_lwsw       = {c_inst[5], c_inst[12:10], c_inst[6], 2'b00};
        imm6            = {c_inst[12], c_inst[6:2]};
        imm_j           = {c_inst[12], c_inst[8], c_inst[10:9], c_inst[6], c_inst[7],
                           c_inst[2], c_inst[11], c_inst[5:3], 1'b0};
        imm_b           = {c_inst[12], c_inst[6:5], c_inst[2], c_inst[11:10], c_inst[4:3], 1'b0};
        imm_addi16sp    = {c_inst[12], c_inst[4:3], c_inst[5], c_inst[2], c_inst[6], 4'b0000};
        uimm_lwsp       = {c_inst[3:2], c_inst[12], c_inst[6:4], 2'b00};
        uimm_swsp       = {c_inst[8:7], c_inst[12:9], 2'b00};

        inst32  = 32'h0000_0013;
        illegal = 1'b0;

        case (q)
            2'b00: begin
                case (funct3)
                    3'b000: begin
                        if (nzuimm_addi4spn == 10'd0) illegal = 1'b1;
                        inst32 = {2'b00, nzuimm_addi4spn, 5'd2, 3'b000, rd_p, 7'b0010011};
                    end
                    3'b010: inst32 = {5'b00000, uimm_lwsw, rs1_p, 3'b010, rd_p, 7'b0000011};
                    3'b110: inst32 = {5'b00000, uimm_lwsw[6:5], rs2_p, rs1_p, 3'b010, uimm_lwsw[4:0], 7'b0100011};
                    default: illegal = 1'b1;
                endcase
            end
            2'b01: begin
                case (funct3)
                    3'b000: inst32 = {{6{imm6[5]}}, imm6, rd_full, 3'b000, rd_full, 7'b0010011};
                    3'b001: inst32 = {imm_j[11], imm_j[10:1], imm_j[11], {8{imm_j[11]}}, 5'd1, 7'b1101111};
                    3'b010: inst32 = {{6{imm6[5]}}, imm6, 5'd0, 3'b000, rd_full, 7'b0010011};
                    3'b011: begin
                        if (rd_full == 5'd2) begin
                            if (imm_addi16sp == 10'd0) illegal = 1'b1;
                            inst32 = {{2{imm_addi16sp[9]}}, imm_addi16sp, 5'd2, 3'b000, 5'd2, 7'b0010011};
                        end else begin
                            if (imm6 == 6'd0) illegal = 1'b1;
                            inst32 = {{14{imm6[5]}}, imm6, rd_full, 7'b0110111};
                        end
                    end
                    3'b100: begin
                        case (c_inst[11:10])
                            2'b00: begin
                                if (c_inst[12]) illegal = 1'b1;
                                inst32 = {7'b0000000, c_inst[6:2], rs1_p, 3'b101, rs1_p, 7'b0010011};
                            end
                            2'b01: begin
                                if (c_inst[12]) illegal = 1'b1;
                                inst32 = {7'b0100000, c_inst[6:2], rs1_p, 3'b101, rs1_p, 7'b0010011};
                            end
                            2'b10: inst32 = {{6{imm6[5]}}, imm6, rs1_p, 3'b111, rs1_p, 7'b0010011};
                            2'b11: begin
                                if (c_inst[12]) begin
                                    illegal = 1'b1;
                                end else begin
                                    case (c_inst[6:5])
                                        2'b00: inst32 = {7'b0100000, rs2_p, rs1_p, 3'b000, rs1_p, 7'b0110011};
                                        2'b01: inst32 = {7'b0000000, rs2_p, rs1_p, 3'b100, rs1_p, 7'b0110011};
                                        2'b10: inst32 = {7'b0000000, rs2_p, rs1_p, 3'b110, rs1_p, 7'b0110011};
                                        2'b11: inst32 = {7'b0000000, rs2_p, rs1_p, 3'b111, rs1_p, 7'b0110011};
                                    endcase
                                end
                            end
                        endcase
                    end
                    3'b101: inst32 = {imm_j[11], imm_j[10:1], imm_j[11], {8{imm_j[11]}}, 5'd0, 7'b1101111};
                    3'b110: inst32 = {imm_b[8], {2{imm_b[8]}}, imm_b[8:5], 5'd0, rs1_p, 3'b000, imm_b[4:1], imm_b[8], 7'b1100011};
                    3'b111: inst32 = {imm_b[8], {2{imm_b[8]}}, imm_b[8:5], 5'd0, rs1_p, 3'b001, imm_b[4:1], imm_b[8], 7'b1100011};
                endcase
            end
            2'b10: begin
                case (funct3)
                    3'b000: begin
                        if (c_inst[12]) illegal = 1'b1;
                        inst32 = {7'b0000000, c_inst[6:2], rd_full, 3'b001, rd_full, 7'b0010011};
                    end
                    3'b010: begin
                        if (rd_full == 5'd0) illegal = 1'b1;
                        inst32 = {4'b0000, uimm_lwsp, 5'd2, 3'b010, rd_full, 7'b0000011};
                    end
                    3'b100: begin
                        if (!c_inst[12]) begin
                            if (rs2_full == 5'd0) begin
                                if (rd_full == 5'd0) illegal = 1'b1;
                                inst32 = {12'd0, rd_full, 3'b000, 5'd0, 7'b1100111};
                            end else begin
                                inst32 = {7'b0000000, rs2_full, 5'd0, 3'b000, rd_full, 7'b0110011};
                            end
                        end else begin
                            if (rs2_full == 5'd0) begin
                                if (rd_full == 5'd0) inst32 = 32'h0010_0073;
                                else                 inst32 = {12'd0, rd_full, 3'b000, 5'd1, 7'b1100111};
                            end else begin
                                inst32 = {7'b0000000, rs2_full, rd_full, 3'b000, rd_full, 7'b0110011};
                            end
                        end
                    end
                    3'b110: inst32 = {4'b0000, uimm_swsp[7:5], rs2_full, 5'd2, 3'b010, uimm_swsp[4:0], 7'b0100011};
                    default: illegal = 1'b1;
                endcase
            end
            default: ;
        endcase
        return {illegal, inst32};
    endfunction

endpackage
`endif
