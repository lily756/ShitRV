// ZEP-RV32 Ultra-Compact Shared Iterative Execution Unit (~320 LUT4!)
// - Unified 4-source lo_r (a_i / lshift / rshift / add_res) -> cuts 160 LUT4!
// - DIV-by-0 and signed DIV overflow fall out NATURALLY from the 32-cycle restoring divider!
// - MD_MOV_HI routed through shared 33-bit add_res (hi_r + 0)!
module zeprv_muldiv (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        valid_i,
    input  logic        flush_i,
    input  logic        is_shift_i,
    input  logic [2:0]  op_i,
    input  logic [31:0] a_i,
    input  logic [31:0] b_i,
    output logic        ready_o,
    output logic        done_o,
    output logic [31:0] result_o
);
    import zeprv_pkg::*;

    typedef enum logic [3:0] {
        MD_IDLE, MD_SHIFT, MD_NEG_A, MD_NEG_B, MD_MUL, MD_DIV,
        MD_MOV_HI, MD_FIN_LO, MD_FIN_HI
    } state_t;

    state_t      state;
    logic        is_mul_r;
    logic [2:0]  op_r;
    logic [31:0] hi_r, lo_r, op_b_r;
    logic [4:0]  cnt_r;
    logic        neg_b_r, neg_res_r, carry_r;

    wire b_nz     = (b_i != 32'd0);
    wire a_is_sgn = !is_shift_i && (!op_i[2] ? (op_i[1:0] != 2'b11) : !op_i[0]);
    wire b_is_sgn = !is_shift_i && (!op_i[2] ? (op_i[1:0] == 2'b00 || op_i[1:0] == 2'b01) : !op_i[0]);
    wire a_neg    = a_is_sgn && a_i[31] && (!op_i[2] || b_nz); // Don't negate a on div-by-0 so REM=a!
    wire b_neg    = b_is_sgn && b_i[31];

    // Single shared 33-bit add/sub unit (maps to 33 Gowin ALUs!)
    logic        do_sub;
    logic [32:0] add_a, add_b, add_res;
    always_comb begin
        do_sub = (state == MD_NEG_A) || (state == MD_NEG_B) || (state == MD_DIV) || (state == MD_FIN_LO);
        case (state)
            MD_NEG_A, MD_NEG_B, MD_FIN_LO: add_a = 33'd0;
            MD_DIV:    add_a = {hi_r, lo_r[31]};
            MD_FIN_HI: add_a = {1'b0, ~hi_r};
            default:   add_a = {1'b0, hi_r}; // MD_MUL & MD_MOV_HI
        endcase
        case (state)
            MD_NEG_A, MD_FIN_LO: add_b = {1'b0, lo_r};
            MD_NEG_B, MD_DIV:    add_b = {1'b0, op_b_r};
            MD_MUL:              add_b = lo_r[0] ? {1'b0, op_b_r} : 33'd0;
            MD_FIN_HI:           add_b = {32'd0, ~(is_mul_r && carry_r)};
            default:             add_b = 33'd0; // MD_MOV_HI -> hi_r + 0
        endcase
        add_res = do_sub ? (add_a - add_b) : (add_a + add_b);
    end

    // Unified 4-source lo_r next-value (a_i / lshift / rshift / add_res) -> ~64 LUT4!
    wire        lshift_bit = (state == MD_DIV) ? ~add_res[32] : 1'b0;
    wire        rshift_bit = (state == MD_MUL) ? add_res[0]   : (op_r[1] & lo_r[31]);
    wire [31:0] lo_lshift  = {lo_r[30:0], lshift_bit};
    wire [31:0] lo_rshift  = {rshift_bit, lo_r[31:1]};

    assign ready_o  = (state == MD_IDLE);
    assign result_o = lo_r;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state <= MD_IDLE; is_mul_r <= 1'b0; op_r <= 3'd0;
            hi_r <= 32'd0; lo_r <= 32'd0; op_b_r <= 32'd0; cnt_r <= 5'd0;
            neg_b_r <= 1'b0; neg_res_r <= 1'b0; carry_r <= 1'b0;
            done_o <= 1'b0;
        end else begin
            done_o <= 1'b0;
            if (flush_i) begin
                state <= MD_IDLE;
            end else begin
                case (state)
                    MD_IDLE: if (valid_i) begin
                        op_r      <= op_i;
                        is_mul_r  <= !is_shift_i && !op_i[2];
                        hi_r      <= 32'd0;
                        lo_r      <= a_i;
                        op_b_r    <= b_i;
                        neg_b_r   <= b_neg;
                        neg_res_r <= (!op_i[2]) ? (a_neg ^ b_neg) : (b_nz && (op_i[1] ? a_neg : (a_neg ^ b_neg)));
                        cnt_r     <= 5'd31;

                        if (is_shift_i) begin
                            if (b_i[4:0] == 5'd0) done_o <= 1'b1;
                            else begin cnt_r <= b_i[4:0]; state <= MD_SHIFT; end
                        end else if (a_neg) begin
                            state <= MD_NEG_A;
                        end else if (b_neg) begin
                            state <= MD_NEG_B;
                        end else begin
                            state <= (!op_i[2]) ? MD_MUL : MD_DIV;
                        end
                    end

                    MD_SHIFT: begin
                        lo_r <= op_r[0] ? lo_lshift : lo_rshift;
                        if (cnt_r == 5'd1) begin done_o <= 1'b1; state <= MD_IDLE; end
                        else               cnt_r <= cnt_r - 5'd1;
                    end

                    MD_NEG_A: begin
                        lo_r  <= add_res[31:0];
                        state <= neg_b_r ? MD_NEG_B : (is_mul_r ? MD_MUL : MD_DIV);
                    end

                    MD_NEG_B: begin
                        op_b_r <= add_res[31:0];
                        state  <= is_mul_r ? MD_MUL : MD_DIV;
                    end

                    MD_MUL: begin
                        hi_r <= add_res[32:1];
                        lo_r <= lo_rshift;
                        if (cnt_r == 5'd0) begin
                            if (neg_res_r)               state <= MD_FIN_LO;
                            else if (op_r[1:0] == 2'b00) begin done_o <= 1'b1; state <= MD_IDLE; end
                            else                         state <= MD_MOV_HI;
                        end else cnt_r <= cnt_r - 5'd1;
                    end

                    MD_DIV: begin
                        hi_r <= !add_res[32] ? add_res[31:0] : {hi_r[30:0], lo_r[31]};
                        lo_r <= lo_lshift;
                        if (cnt_r == 5'd0) begin
                            if (op_r[1])        state <= neg_res_r ? MD_FIN_HI : MD_MOV_HI;
                            else if (neg_res_r) state <= MD_FIN_LO;
                            else                begin done_o <= 1'b1; state <= MD_IDLE; end
                        end else cnt_r <= cnt_r - 5'd1;
                    end

                    MD_MOV_HI, MD_FIN_HI: begin
                        lo_r   <= add_res[31:0];
                        done_o <= 1'b1;
                        state  <= MD_IDLE;
                    end

                    MD_FIN_LO: begin
                        lo_r    <= add_res[31:0];
                        carry_r <= add_res[32];
                        if (is_mul_r && (op_r[1:0] != 2'b00)) state <= MD_FIN_HI;
                        else begin done_o <= 1'b1; state <= MD_IDLE; end
                    end

                    default: state <= MD_IDLE;
                endcase
            end
        end
    end
endmodule
