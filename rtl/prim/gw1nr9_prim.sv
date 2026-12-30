// GW1NR-9C Native Hardware Primitive Wrappers (Dual-Mode: Behavioral in Verilator, Native Silicon in Gowin!)
// Strictly follows Gowin Official Manuals:
// - UG288-1.1.1 §3.1-3.2: LUT3 + MUX2_LUT5 (2 LUT/bit 4:1 MUX) & MUX2_LUT6 (4 LUT/bit 8:1 MUX)
// - UG287-1.4 §4.1: ALU54D (54-bit Hard DSP Add/Sub & Accumulator/Counter with Load)

// Fast 2-to-1 Late-Arrival Mux: Forces late signal d1 onto fastest LUT3 I2 pin (0.647 ns)
// Prevents GowinSynthesis from refactoring BSRAM outputs back through deep mux trees!
module gw_mux2_fast #(
    parameter int W = 32
) (
    input  logic         sel,
    input  logic [W-1:0] d0, // early FF-driven input
    input  logic [W-1:0] d1, // late BSRAM DO input -> wired to fastest I2 pin!
    output logic [W-1:0] y
);
`ifdef SIMULATION
    assign y = sel ? d1 : d0;
`else
    genvar i;
    generate
        for (i = 0; i < W; i++) begin : g_m2
            LUT3 #(.INIT(8'hE4)) u_m2 (.I0(sel), .I1(d0[i]), .I2(d1[i]), .F(y[i]));
        end
    endgenerate
`endif
endmodule

// Split-Select 4-to-1 Mux: u_lo uses sel_lo (fanout 32), u_hi uses sel_hi (FF-driven), u_m5 uses sel_top!
module gw_mux4_split #(
    parameter int W = 32
) (
    input  logic         sel_top,
    input  logic         sel_lo,
    input  logic         sel_hi,
    input  logic [W-1:0] d0,
    input  logic [W-1:0] d1,
    input  logic [W-1:0] d2,
    input  logic [W-1:0] d3,
    output logic [W-1:0] y
);
`ifdef SIMULATION
    assign y = sel_top ? (sel_hi ? d3 : d2) : (sel_lo ? d1 : d0);
`else
    genvar i;
    generate
        for (i = 0; i < W; i++) begin : g_m4s
            wire m0, m1;
            LUT3 #(.INIT(8'hCA)) u_lo (.I0(d0[i]), .I1(d1[i]), .I2(sel_lo),  .F(m0));
            LUT3 #(.INIT(8'hCA)) u_hi (.I0(d2[i]), .I1(d3[i]), .I2(sel_hi),  .F(m1));
            MUX2_LUT5            u_m5 (.I0(m0),    .I1(m1),    .S0(sel_top), .O(y[i]));
        end
    endgenerate
`endif
endmodule

// 4-to-1 Multiplexer: Guaranteed 2 LUT3 + 1 FREE hard MUX2_LUT5 per bit (saves 33-50% LUTs vs LUT3 trees!)
module gw_mux4 #(
    parameter int W = 32
) (
    input  logic [1:0]   sel,
    input  logic [W-1:0] d0,
    input  logic [W-1:0] d1,
    input  logic [W-1:0] d2,
    input  logic [W-1:0] d3,
    output logic [W-1:0] y
);
`ifdef SIMULATION
    always_comb begin
        unique case (sel)
            2'd0:    y = d0;
            2'd1:    y = d1;
            2'd2:    y = d2;
            default: y = d3;
        endcase
    end
`else
    genvar i;
    generate
        for (i = 0; i < W; i++) begin : g_m4
            wire m0, m1;
            LUT3 #(.INIT(8'hCA)) u_lo (.I0(d0[i]), .I1(d1[i]), .I2(sel[0]), .F(m0));
            LUT3 #(.INIT(8'hCA)) u_hi (.I0(d2[i]), .I1(d3[i]), .I2(sel[0]), .F(m1));
            MUX2_LUT5            u_m5 (.I0(m0),    .I1(m1),    .S0(sel[1]), .O(y[i]));
        end
    endgenerate
`endif
endmodule

// 8-to-1 Multiplexer: Guaranteed 4 LUT3 + 2 FREE MUX2_LUT5 + 1 FREE MUX2_LUT6 per bit (saves 43% LUTs!)
module gw_mux8 #(
    parameter int W = 8
) (
    input  logic [2:0]   sel,
    input  logic [W-1:0] d0,
    input  logic [W-1:0] d1,
    input  logic [W-1:0] d2,
    input  logic [W-1:0] d3,
    input  logic [W-1:0] d4,
    input  logic [W-1:0] d5,
    input  logic [W-1:0] d6,
    input  logic [W-1:0] d7,
    output logic [W-1:0] y
);
`ifdef SIMULATION
    always_comb begin
        unique case (sel)
            3'd0:    y = d0;
            3'd1:    y = d1;
            3'd2:    y = d2;
            3'd3:    y = d3;
            3'd4:    y = d4;
            3'd5:    y = d5;
            3'd6:    y = d6;
            default: y = d7;
        endcase
    end
`else
    genvar i;
    generate
        for (i = 0; i < W; i++) begin : g_m8
            wire m0, m1, m2, m3, q0, q1;
            LUT3 #(.INIT(8'hCA)) u_l0 (.I0(d0[i]), .I1(d1[i]), .I2(sel[0]), .F(m0));
            LUT3 #(.INIT(8'hCA)) u_l1 (.I0(d2[i]), .I1(d3[i]), .I2(sel[0]), .F(m1));
            LUT3 #(.INIT(8'hCA)) u_l2 (.I0(d4[i]), .I1(d5[i]), .I2(sel[0]), .F(m2));
            LUT3 #(.INIT(8'hCA)) u_l3 (.I0(d6[i]), .I1(d7[i]), .I2(sel[0]), .F(m3));
            MUX2_LUT5            u_q0 (.I0(m0),    .I1(m1),    .S0(sel[1]), .O(q0));
            MUX2_LUT5            u_q1 (.I0(m2),    .I1(m3),    .S0(sel[1]), .O(q1));
            MUX2_LUT6            u_m6 (.I0(q0),    .I1(q1),    .S0(sel[2]), .O(y[i]));
        end
    endgenerate
`endif
endmodule

// 54-bit Hard DSP Static Adder / Subtractor (UG287 §4.1 ALU54D ALUD_MODE=0, ACCLOAD=0: DOUT = 0 + A +/- B, isolated from CASI!)
module gw_alu54_addsub #(
    parameter int W       = 32,
    parameter bit IS_SUB  = 1'b0,
    parameter bit OUT_REG = 1'b0
) (
    input  logic         clk,
    input  logic         rst_n,
    input  logic         ce,
    input  logic [W-1:0] a,
    input  logic [W-1:0] b,
    output logic [W-1:0] y
);
`ifdef SIMULATION
    wire [W-1:0] comb_y = IS_SUB ? (a - b) : (a + b);
    generate
        if (OUT_REG) begin : g_reg
            always_ff @(posedge clk or negedge rst_n) begin
                if (!rst_n)  y <= '0;
                else if (ce) y <= comb_y;
            end
        end else begin : g_comb
            assign y = comb_y;
        end
    endgenerate
`else
    logic [53:0] dout_54;
    logic [54:0] caso_unused;
    wire  [53:0] a_ext = {{(54-W){1'b0}}, a};
    wire  [53:0] b_ext = {{(54-W){1'b0}}, b};

    ALU54D #(
        .AREG(1'b0), .BREG(1'b0),
        .ASIGN_REG(1'b0), .BSIGN_REG(1'b0), .ACCLOAD_REG(1'b0),
        .OUT_REG(OUT_REG),
        .B_ADD_SUB(IS_SUB), .C_ADD_SUB(1'b0),
        .ALUD_MODE(0),
        .ALU_RESET_MODE("ASYNC")
    ) u_alu54 (
        .A       (a_ext),
        .B       (b_ext),
        .CASI    (55'd0),
        .ASIGN   (1'b0),
        .BSIGN   (1'b0),
        .ACCLOAD (1'b0),
        .CE      (ce),
        .CLK     (clk),
        .RESET   (!rst_n),
        .DOUT    (dout_54),
        .CASO    (caso_unused)
    );
    assign y = dout_54[W-1:0];
`endif
endmodule

// 54-bit Hard DSP Counter / Accumulator with Synchronous Load (UG287 §4.1 ALU54D ALUMODE=0, OUT_REG=1)
// load_en=1: cnt <= load_val; else if inc_en=1: cnt <= cnt + 1
module gw_alu54_acc #(
    parameter int W = 32
) (
    input  logic         clk,
    input  logic         rst_n,
    input  logic         load_en,
    input  logic [W-1:0] load_val,
    input  logic         inc_en,
    output logic [W-1:0] q
);
`ifdef SIMULATION
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)       q <= '0;
        else if (load_en) q <= load_val;
        else if (inc_en)  q <= q + W'(1);
    end
`else
    logic [53:0] dout_54;
    logic [54:0] caso_unused;
    wire  [53:0] a_in = load_en ? {{(54-W){1'b0}}, load_val} : 54'd1;

    ALU54D #(
        .AREG(1'b0), .BREG(1'b0),
        .ASIGN_REG(1'b0), .BSIGN_REG(1'b0), .ACCLOAD_REG(1'b0),
        .OUT_REG(1'b1),
        .B_ADD_SUB(1'b0), .C_ADD_SUB(1'b0),
        .ALUD_MODE(0),
        .ALU_RESET_MODE("ASYNC")
    ) u_acc (
        .A       (a_in),
        .B       (54'd0),
        .CASI    (55'd0),
        .ASIGN   (1'b0),
        .BSIGN   (1'b0),
        .ACCLOAD (!load_en),
        .CE      (load_en || inc_en),
        .CLK     (clk),
        .RESET   (!rst_n),
        .DOUT    (dout_54),
        .CASO    (caso_unused)
    );
    assign q = dout_54[W-1:0];
`endif
endmodule
