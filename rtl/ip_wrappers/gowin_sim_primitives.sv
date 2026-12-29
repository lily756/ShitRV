// Behavioral simulation models for Gowin GW1NR-9C primitives & DVI_TX IP
// Compiled ONLY under -DSIMULATION (Verilator / Icarus).
`ifdef SIMULATION

module rPLL #(
    parameter FCLKIN           = "27",
    parameter DYN_IDIV_SEL     = "false",
    parameter IDIV_SEL         = 0,
    parameter DYN_FBDIV_SEL    = "false",
    parameter FBDIV_SEL        = 0,
    parameter DYN_ODIV_SEL     = "false",
    parameter ODIV_SEL         = 8,
    parameter PSDA_SEL         = "0000",
    parameter DYN_DA_EN        = "false",
    parameter DUTYDA_SEL       = "1000",
    parameter CLKOUT_FT_DIR    = 1'b1,
    parameter CLKOUTP_FT_DIR   = 1'b1,
    parameter CLKOUT_DLY_STEP  = 0,
    parameter CLKOUTP_DLY_STEP = 0,
    parameter CLKFB_SEL        = "internal",
    parameter CLKOUT_BYPASS    = "false",
    parameter CLKOUTP_BYPASS   = "false",
    parameter CLKOUTD_BYPASS   = "false",
    parameter DYN_SDIV_SEL     = 2,
    parameter CLKOUTD_SRC      = "CLKOUT",
    parameter CLKOUTD3_SRC     = "CLKOUT",
    parameter DEVICE           = "GW1NR-9C"
) (
    output logic       CLKOUT,
    output logic       LOCK,
    output logic       CLKOUTP,
    output logic       CLKOUTD,
    output logic       CLKOUTD3,
    input  logic       RESET,
    input  logic       RESET_P,
    input  logic       CLKIN,
    input  logic       CLKFB,
    input  logic [5:0] FBDSEL,
    input  logic [5:0] IDSEL,
    input  logic [5:0] ODSEL,
    input  logic [3:0] PSDA,
    input  logic [3:0] DUTYDA,
    input  logic [3:0] FDLY
);
    // In Verilator fast functional sim, CLKOUT tracks CLKIN directly while
    // CLKOUTD/CLKOUTD3 provide clean synchronous divided clocks.
    logic [3:0] lock_cnt;
    logic [7:0] div_cnt;
    logic [1:0] div3_cnt;

    assign CLKOUT  = CLKIN;
    assign CLKOUTP = CLKIN;

    always_ff @(posedge CLKIN or posedge RESET) begin
        if (RESET) begin
            lock_cnt <= 4'd0;
            LOCK     <= 1'b0;
            div_cnt  <= 8'd0;
            CLKOUTD  <= 1'b0;
            div3_cnt <= 2'd0;
            CLKOUTD3 <= 1'b0;
        end else begin
            if (lock_cnt != 4'd8)
                lock_cnt <= lock_cnt + 4'd1;
            else
                LOCK <= 1'b1;

            if (div_cnt == ((DYN_SDIV_SEL / 2) - 1)) begin
                div_cnt <= 8'd0;
                CLKOUTD <= ~CLKOUTD;
            end else begin
                div_cnt <= div_cnt + 8'd1;
            end

            if (div3_cnt == 2'd2) begin
                div3_cnt <= 2'd0;
                CLKOUTD3 <= ~CLKOUTD3;
            end else begin
                div3_cnt <= div3_cnt + 2'd1;
            end
        end
    end
endmodule

module CLKDIV #(
    parameter DIV_MODE = "5",
    parameter GSREN    = "false"
) (
    output logic CLKOUT,
    input  logic HCLKIN,
    input  logic RESETN,
    input  logic CALIB
);
    localparam int DIV_N = (DIV_MODE == "2") ? 2 :
                           (DIV_MODE == "4") ? 4 :
                           (DIV_MODE == "5") ? 5 : 2;
    logic [3:0] cnt;
    always_ff @(posedge HCLKIN or negedge RESETN) begin
        if (!RESETN) begin
            cnt    <= 4'd0;
            CLKOUT <= 1'b0;
        end else begin
            if (cnt == (DIV_N - 1)) begin
                cnt <= 4'd0;
            end else begin
                cnt <= cnt + 4'd1;
            end
            CLKOUT <= (cnt < (DIV_N / 2));
        end
    end
endmodule

module ODDR #(
    parameter TXCLK_POL = 1'b0,
    parameter INIT      = 1'b0
) (
    output logic Q0,
    output logic Q1,
    input  logic D0,
    input  logic D1,
    input  logic TX,
    input  logic CLK
);
    // Clean behavioral DDR output: Q0 = D0 during CLK high, D1 during CLK low
    logic d0_r, d1_r;
    always_ff @(posedge CLK) begin
        d0_r <= D0;
        d1_r <= D1;
    end
    assign Q0 = CLK ? d0_r : d1_r;
    assign Q1 = TX;
endmodule

module gowin_dvi_tx (
    input  logic       I_rst_n,
    input  logic       I_serial_clk,
    input  logic       I_rgb_clk,
    input  logic       I_rgb_vs,
    input  logic       I_rgb_hs,
    input  logic       I_rgb_de,
    input  logic [7:0] I_rgb_r,
    input  logic [7:0] I_rgb_g,
    input  logic [7:0] I_rgb_b,
    output logic       O_tmds_clk_p,
    output logic       O_tmds_clk_n,
    output logic [2:0] O_tmds_data_p,
    output logic [2:0] O_tmds_data_n
);
    // Expose pixel signals via Verilator public signals / direct outputs for PPM capture
    assign O_tmds_clk_p  = I_rgb_clk;
    assign O_tmds_clk_n  = ~I_rgb_clk;
    assign O_tmds_data_p = {I_rgb_r[7], I_rgb_g[7], I_rgb_b[7]};
    assign O_tmds_data_n = ~O_tmds_data_p;
endmodule

`endif
