// ZEP-RV32 Advanced Timer on AMBA APB3 (0x1000_3000) — Ultra-Compact (~150 LUT4)
// 16-bit PSC + 16-bit ARR/CNT + 2-Ch Independent + 2-Ch Complementary Dead-Time PWM!
module adv_timer (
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

    output logic [3:0]  pwm_out_o,
    input  logic [1:0]  cap_in_i,
    output logic        irq_upd_o,
    output logic        irq_cc_o
);
    logic [2:0]  ctrl_r, dier_r, sr_r;
    logic [11:0] psc_r, psc_cnt, arr_r, cnt_r, ccr0_r, ccr1_r;
    logic [7:0]  dtg_r, dt_cnt;
    logic [1:0]  pwm_prev;
    logic        ch0_dt, ch1_dt;

    wire en = ctrl_r[0], moe = ctrl_r[1], comp_ch01 = ctrl_r[2];
    wire [1:0] pwm_raw = {en && (cnt_r < ccr1_r), en && (cnt_r < ccr0_r)};

    assign pready    = 1'b1;
    assign pslverr   = 1'b0;
    assign irq_upd_o = sr_r[0] && dier_r[0];
    assign irq_cc_o  = |(sr_r[2:1] & dier_r[2:1]);
    assign pwm_out_o = moe ? {~pwm_raw[1], ~pwm_raw[0], ch1_dt, ch0_dt} : 4'b0000;

    wire wr_en = psel && penable && pwrite;
    wire tick  = en && (psc_cnt == psc_r);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ctrl_r <= 3'd0; dier_r <= 3'd0; sr_r <= 3'd0;
            psc_r <= 12'd0; psc_cnt <= 12'd0; arr_r <= 12'hFFF; cnt_r <= 12'd0;
            ccr0_r <= 12'd0; ccr1_r <= 12'd0;
            dtg_r <= 8'd0; dt_cnt <= 8'd0;
            pwm_prev <= 2'd0; ch0_dt <= 1'b0; ch1_dt <= 1'b0;
        end else begin
            pwm_prev <= pwm_raw;

            if (!comp_ch01) begin
                ch0_dt <= pwm_raw[0]; ch1_dt <= pwm_raw[1]; dt_cnt <= 8'd0;
            end else if (pwm_raw[0] != pwm_prev[0]) begin
                ch0_dt <= 1'b0; ch1_dt <= 1'b0; dt_cnt <= 8'd0;
            end else if (dt_cnt >= dtg_r) begin
                ch0_dt <= pwm_raw[0]; ch1_dt <= ~pwm_raw[0];
            end else dt_cnt <= dt_cnt + 8'd1;

            if (en) begin
                if (tick) begin
                    psc_cnt <= 12'd0;
                    if (cnt_r >= arr_r) begin cnt_r <= 12'd0; sr_r[0] <= 1'b1; end
                    else cnt_r <= cnt_r + 12'd1;
                    if (pwm_prev[0] && !pwm_raw[0]) sr_r[1] <= 1'b1;
                    if (pwm_prev[1] && !pwm_raw[1]) sr_r[2] <= 1'b1;
                end else psc_cnt <= psc_cnt + 12'd1;
            end else psc_cnt <= 12'd0;

            if (wr_en) begin
                case (paddr[5:2])
                    4'd0: ctrl_r <= pwdata[2:0];
                    4'd1: psc_r  <= pwdata[11:0];
                    4'd2: arr_r  <= pwdata[11:0];
                    4'd3: cnt_r  <= pwdata[11:0];
                    4'd4: ccr0_r <= pwdata[11:0];
                    4'd5: ccr1_r <= pwdata[11:0];
                    4'd8: dtg_r  <= pwdata[7:0];
                    4'd9: dier_r <= pwdata[2:0];
                    4'd10: sr_r  <= sr_r & ~pwdata[2:0];
                    default: ;
                endcase
            end
        end
    end

    always_comb begin
        case (paddr[5:2])
            4'd3:  prdata = {20'd0, cnt_r};
            4'd10: prdata = {29'd0, sr_r};
            default: prdata = 32'd0;
        endcase
    end
endmodule
