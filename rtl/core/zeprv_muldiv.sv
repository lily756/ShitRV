// ZEP-RV32 M-Extension Unit:
// - MUL/MULH/MULHSU/MULHU: 2-cycle pipelined 33x33 multiplier (maps cleanly to Gowin 18x18 DSPs)
// - DIV/DIVU/REM/REMU: 32-cycle restoring iterative divider with exact RISC-V corner cases
module zeprv_muldiv (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        valid_i,
    input  logic        flush_i,
    input  logic [2:0]  op_i,      // funct3: 0..3 MUL, 4..7 DIV/REM
    input  logic [31:0] a_i,
    input  logic [31:0] b_i,
    output logic        ready_o,
    output logic        done_o,
    output logic [31:0] result_o
);
    import zeprv_pkg::*;

    typedef enum logic [1:0] {
        MD_IDLE,
        MD_MUL_S1,
        MD_DIV_RUN,
        MD_DIV_FIN
    } state_t;

    state_t      state;
    logic [2:0]  op_r;
    logic        is_mul_i;
    assign is_mul_i = ~op_i[2];

    // -------------------------------------------------------------------------
    // Pipelined 33x33 Signed Multiplier (2 cycles -> splits cleanly across 18x18 DSPs)
    // -------------------------------------------------------------------------
    logic signed [32:0] mul_a, mul_b;
    logic signed [65:0] mul_prod_r;

    always_comb begin
        case (op_i[1:0])
            2'b00, 2'b01: begin // MUL, MULH (signed x signed)
                mul_a = {a_i[31], a_i};
                mul_b = {b_i[31], b_i};
            end
            2'b10: begin // MULHSU (signed x unsigned)
                mul_a = {a_i[31], a_i};
                mul_b = {1'b0, b_i};
            end
            default: begin // MULHU (unsigned x unsigned)
                mul_a = {1'b0, a_i};
                mul_b = {1'b0, b_i};
            end
        endcase
    end

    // -------------------------------------------------------------------------
    // Iterative 32-bit Restoring Divider
    // -------------------------------------------------------------------------
    logic [31:0] div_rem;
    logic [31:0] div_quot;
    logic [31:0] div_divisor;
    logic [5:0]  div_cnt;
    logic        div_neg_q;
    logic        div_neg_r;
    logic        div_by_zero;
    logic        div_overflow;
    logic [31:0] orig_a;

    logic        a_neg, b_neg;
    logic [31:0] a_abs, b_abs;
    assign a_neg = ~op_i[0] & a_i[31];
    assign b_neg = ~op_i[0] & b_i[31];
    assign a_abs = a_neg ? (~a_i + 32'd1) : a_i;
    assign b_abs = b_neg ? (~b_i + 32'd1) : b_i;

    logic [32:0] rem_shift;
    logic [32:0] rem_sub;
    assign rem_shift = {div_rem, div_quot[31]};
    assign rem_sub   = rem_shift - {1'b0, div_divisor};

    assign ready_o = (state == MD_IDLE);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state        <= MD_IDLE;
            op_r         <= 3'd0;
            mul_prod_r   <= 66'sd0;
            div_rem      <= 32'd0;
            div_quot     <= 32'd0;
            div_divisor  <= 32'd0;
            div_cnt      <= 6'd0;
            div_neg_q    <= 1'b0;
            div_neg_r    <= 1'b0;
            div_by_zero  <= 1'b0;
            div_overflow <= 1'b0;
            orig_a       <= 32'd0;
            done_o       <= 1'b0;
            result_o     <= 32'd0;
        end else begin
            done_o <= 1'b0;
            if (flush_i) begin
                state <= MD_IDLE;
            end else begin
                case (state)
                    MD_IDLE: begin
                        if (valid_i) begin
                            op_r <= op_i;
                            if (is_mul_i) begin
                                mul_prod_r <= mul_a * mul_b;
                                state      <= MD_MUL_S1;
                            end else begin
                                orig_a       <= a_i;
                                div_by_zero  <= (b_i == 32'd0);
                                div_overflow <= (~op_i[0]) && (a_i == 32'h8000_0000) && (b_i == 32'hFFFF_FFFF);
                                div_neg_q    <= a_neg ^ b_neg;
                                div_neg_r    <= a_neg;
                                div_rem      <= 32'd0;
                                div_quot     <= a_abs;
                                div_divisor  <= b_abs;
                                div_cnt      <= 6'd32;
                                if ((b_i == 32'd0) || ((~op_i[0]) && (a_i == 32'h8000_0000) && (b_i == 32'hFFFF_FFFF)))
                                    state <= MD_DIV_FIN;
                                else
                                    state <= MD_DIV_RUN;
                            end
                        end
                    end

                    MD_MUL_S1: begin
                        done_o   <= 1'b1;
                        result_o <= (op_r[1:0] == 2'b00) ? mul_prod_r[31:0] : mul_prod_r[63:32];
                        state    <= MD_IDLE;
                    end

                    MD_DIV_RUN: begin
                        if (!rem_sub[32]) begin
                            div_rem  <= rem_sub[31:0];
                            div_quot <= {div_quot[30:0], 1'b1};
                        end else begin
                            div_rem  <= rem_shift[31:0];
                            div_quot <= {div_quot[30:0], 1'b0};
                        end
                        if (div_cnt == 6'd1) begin
                            state <= MD_DIV_FIN;
                        end else begin
                            div_cnt <= div_cnt - 6'd1;
                        end
                    end

                    MD_DIV_FIN: begin
                        done_o <= 1'b1;
                        if (div_by_zero) begin
                            result_o <= op_r[1] ? orig_a : 32'hFFFF_FFFF; // REM->a, DIV->-1
                        end else if (div_overflow) begin
                            result_o <= op_r[1] ? 32'd0 : 32'h8000_0000;  // REM->0, DIV->INT_MIN
                        end else if (op_r[1]) begin
                            result_o <= div_neg_r ? (~div_rem + 32'd1) : div_rem;
                        end else begin
                            result_o <= div_neg_q ? (~div_quot + 32'd1) : div_quot;
                        end
                        state <= MD_IDLE;
                    end
                endcase
            end
        end
    end
endmodule
