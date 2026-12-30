// ZEP-RV32 Ultra-Compact Hardware MULT36X36 DSP RV32M Unit (2-Cycle MUL + 32-Cycle DIV)
// - Instantiates native GW1NR-9C MULT36X36 DSP primitive (0 LUTs, 0 ALUs, 0 pp_* FFs!)
// - 2-cycle total MUL/MULH* latency (1 stall cycle!) -> 0.744 RAM / 0.777 XIP IPC!
module zeprv_muldiv (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        valid_i,
    input  logic        flush_i,
    input  logic [2:0]  op_i,
    input  logic [31:0] a_i,
    input  logic [31:0] b_i,
    output logic        ready_o,
    output logic        done_o,
    output logic [31:0] result_o
);
    import zeprv_pkg::*;

    typedef enum logic [2:0] {
        MD_IDLE, MD_MUL_SUM, MD_NEG_A, MD_NEG_B, MD_DIV, MD_FIN
    } state_t;

    state_t      state;
    logic [2:0]  op_r;
    logic [31:0] hi_r, lo_r, op_b_r;
    logic [4:0]  cnt_r;
    logic        neg_b_r, neg_res_r;

    // -------------------------------------------------------------------------
    // 2-Cycle Native Hardware MULT36X36 DSP Multiplier (0 LUT recombination!)
    // -------------------------------------------------------------------------
    wire mul_a_sgn = (op_i[1:0] != 2'b11); // MUL, MULH, MULHSU
    wire mul_b_sgn = (op_i[1:0] == 2'b00) || (op_i[1:0] == 2'b01); // MUL, MULH
    wire mul_ce    = (state == MD_IDLE) && valid_i && !op_i[2];

    logic [71:0] mult_dout;
`ifndef SIMULATION
    MULT36X36 #(
        .AREG(1'b0), .BREG(1'b0),
        .OUT0_REG(1'b0), .OUT1_REG(1'b0), .PIPE_REG(1'b1),
        .ASIGN_REG(1'b0), .BSIGN_REG(1'b0), .MULT_RESET_MODE("SYNC")
    ) u_mult36 (
        .DOUT  (mult_dout),
        .A     ({{4{mul_a_sgn & a_i[31]}}, a_i}),
        .B     ({{4{mul_b_sgn & b_i[31]}}, b_i}),
        .ASIGN (mul_a_sgn),
        .BSIGN (mul_b_sgn),
        .CLK   (clk),
        .CE    (mul_ce),
        .RESET (1'b0)
    );
`else
    wire signed [35:0] sim_a = {{4{mul_a_sgn & a_i[31]}}, a_i};
    wire signed [35:0] sim_b = {{4{mul_b_sgn & b_i[31]}}, b_i};
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)      mult_dout <= 72'd0;
        else if (mul_ce) mult_dout <= 72'(sim_a * sim_b);
    end
`endif

    wire [31:0] mul_out = (op_r[1:0] == 2'b00) ? mult_dout[31:0] : mult_dout[63:32];

    // -------------------------------------------------------------------------
    // Compact 32-Cycle Restoring Divider (DIV / DIVU / REM / REMU)
    // -------------------------------------------------------------------------
    wire b_nz     = (b_i != 32'd0);
    wire div_sgn  = !op_i[0];
    wire a_neg    = op_i[2] && div_sgn && a_i[31] && b_nz; // Keep REM=a on div-by-0!
    wire b_neg    = op_i[2] && div_sgn && b_i[31];

    wire [32:0] sub_a      = (state == MD_DIV) ? {hi_r, lo_r[31]} : 33'd0;
    wire [32:0] sub_b      = (state == MD_NEG_A || state == MD_FIN) ? {1'b0, lo_r} : {1'b0, op_b_r};
    logic [32:0] sub_res;
    gw_alu54_addsub #(.W(33), .IS_SUB(1'b1), .OUT_REG(1'b0)) u_div_sub (
        .clk(clk), .rst_n(rst_n), .ce(1'b1), .a(sub_a), .b(sub_b), .y(sub_res)
    );
    wire [31:0] div_nxt_hi = !sub_res[32] ? sub_res[31:0] : {hi_r[30:0], lo_r[31]};
    wire [31:0] div_nxt_lo = {lo_r[30:0], ~sub_res[32]};

    assign ready_o  = (state == MD_IDLE);
    assign result_o = (state == MD_MUL_SUM) ? mul_out : lo_r;

    // Native GW1NR-9C MUX4 for lo_next (64 LUT vs 129 LUT!)
    wire        div_last    = (cnt_r == 5'd0);
    wire [31:0] div_end_val = op_r[1] ? div_nxt_hi : div_nxt_lo;
    wire [1:0]  lo_sel      = (state == MD_IDLE) ? 2'd0 :
                              (state == MD_DIV)  ? (div_last ? 2'd1 : 2'd2) : 2'd3;
    logic [31:0] lo_next;
    gw_mux4 #(.W(32)) u_lo_mux (
        .sel(lo_sel), .d0(a_i), .d1(div_end_val), .d2(div_nxt_lo), .d3(sub_res[31:0]), .y(lo_next)
    );
    wire lo_we = ((state == MD_IDLE) && valid_i && op_i[2]) ||
                 (state == MD_NEG_A) || (state == MD_DIV) ||
                 ((state == MD_FIN) && neg_res_r);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state <= MD_IDLE; op_r <= 3'd0;
            hi_r <= 32'd0; lo_r <= 32'd0; op_b_r <= 32'd0;
            cnt_r <= 5'd0; neg_b_r <= 1'b0; neg_res_r <= 1'b0;
            done_o <= 1'b0;
        end else begin
            done_o <= 1'b0;
            if (flush_i) begin
                state <= MD_IDLE;
            end else begin
                if (lo_we) lo_r <= lo_next;
                case (state)
                    MD_IDLE: if (valid_i) begin
                        op_r <= op_i;
                        if (!op_i[2]) begin
                            done_o <= 1'b1;
                            state  <= MD_MUL_SUM;
                        end else begin
                            hi_r      <= 32'd0;
                            op_b_r    <= b_i;
                            neg_b_r   <= b_neg;
                            neg_res_r <= b_nz && (op_i[1] ? a_neg : (a_neg ^ b_neg));
                            cnt_r     <= 5'd31;
                            if (a_neg)      state <= MD_NEG_A;
                            else if (b_neg) state <= MD_NEG_B;
                            else            state <= MD_DIV;
                        end
                    end

                    MD_MUL_SUM: state <= MD_IDLE;

                    MD_NEG_A:   state <= neg_b_r ? MD_NEG_B : MD_DIV;

                    MD_NEG_B: begin
                        op_b_r <= sub_res[31:0];
                        state  <= MD_DIV;
                    end

                    MD_DIV: begin
                        if (div_last) begin
                            state <= MD_FIN;
                        end else begin
                            hi_r  <= div_nxt_hi;
                            cnt_r <= cnt_r - 5'd1;
                        end
                    end

                    MD_FIN: begin
                        done_o <= 1'b1;
                        state  <= MD_IDLE;
                    end

                    default: state <= MD_IDLE;
                endcase
            end
        end
    end
endmodule
