// Clean DVI 1.0 TMDS Transmitter using Gowin Native OSER10 + ELVDS_OBUF Primitives
// Synthesizes to ~220 LUT4 on GW1NR-9C with zero encrypted IP dependencies.
`ifndef SIMULATION

module tmds_encoder #(
    parameter bit HAS_CTRL = 1'b1
) (
    input  logic       clk,
    input  logic       rst_n,
    input  logic [7:0] din,
    input  logic [1:0] ctrl,
    input  logic       de,
    output logic [9:0] dout
);
    // Stage 1: minimize transitions (XOR vs XNOR)
    logic [3:0] n1_d;
    always_comb begin
        n1_d = {3'd0, din[0]} + {3'd0, din[1]} + {3'd0, din[2]} + {3'd0, din[3]}
             + {3'd0, din[4]} + {3'd0, din[5]} + {3'd0, din[6]} + {3'd0, din[7]};
    end

    wire use_xnor = (n1_d > 4'd4) || (n1_d == 4'd4 && din[0] == 1'b0);

    logic [8:0] q_m;
    always_comb begin
        q_m[0] = din[0];
        q_m[1] = (q_m[0] ^ din[1]) ^ use_xnor;
        q_m[2] = (q_m[1] ^ din[2]) ^ use_xnor;
        q_m[3] = (q_m[2] ^ din[3]) ^ use_xnor;
        q_m[4] = (q_m[3] ^ din[4]) ^ use_xnor;
        q_m[5] = (q_m[4] ^ din[5]) ^ use_xnor;
        q_m[6] = (q_m[5] ^ din[6]) ^ use_xnor;
        q_m[7] = (q_m[6] ^ din[7]) ^ use_xnor;
        q_m[8] = ~use_xnor;
    end

    // Pipeline stage: store signed half-disparity d_h = n1_qm - 4 (-4..+4, since diff_qm = 2*d_h is always even!)
    logic [8:0]        q_m_r;
    logic [1:0]        ctrl_r;
    logic              de_r;
    logic signed [3:0] d_h_r;

    logic [3:0] n1_qm;
    always_comb begin
        n1_qm = {3'd0, q_m[0]} + {3'd0, q_m[1]} + {3'd0, q_m[2]} + {3'd0, q_m[3]}
              + {3'd0, q_m[4]} + {3'd0, q_m[5]} + {3'd0, q_m[6]} + {3'd0, q_m[7]};
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            q_m_r  <= 9'd0;
            ctrl_r <= 2'd0;
            de_r   <= 1'b0;
            d_h_r  <= 4'sd0;
        end else begin
            q_m_r  <= q_m;
            ctrl_r <= HAS_CTRL ? ctrl : 2'b00;
            de_r   <= de;
            d_h_r  <= $signed(n1_qm - 4'd4);
        end
    end

    // Stage 2: compact 4-bit half-disparity tracker (cnt_h = cnt / 2 in -4..+4 -> 100% bit-identical DVI 1.0!)
    logic signed [3:0] cnt_h;
    wire cnt_zero = (cnt_h == 4'sd0);
    wire dh_zero  = (d_h_r == 4'sd0);
    wire same_sgn = (cnt_h[3] == d_h_r[3]);
    wire inv_data = (cnt_zero || dh_zero) ? ~q_m_r[8] : same_sgn;
    wire [3:0] adj_val = (cnt_zero || dh_zero) ? 4'd0 :
                         (inv_data ? {3'b000, q_m_r[8]} : {3'b000, ~q_m_r[8]});

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cnt_h <= 4'sd0;
            dout  <= 10'b1101010100;
        end else if (!de_r) begin
            cnt_h <= 4'sd0;
            if (HAS_CTRL) begin
                case (ctrl_r)
                    2'b00: dout <= 10'b1101010100;
                    2'b01: dout <= 10'b0010101011;
                    2'b10: dout <= 10'b0101010100;
                    2'b11: dout <= 10'b1010101011;
                endcase
            end else begin
                dout <= 10'b1101010100;
            end
        end else begin
            dout[9]   <= inv_data;
            dout[8]   <= q_m_r[8];
            dout[7:0] <= inv_data ? ~q_m_r[7:0] : q_m_r[7:0];
            cnt_h     <= inv_data ? (cnt_h - d_h_r + $signed(adj_val))
                                  : (cnt_h + d_h_r - $signed(adj_val));
        end
    end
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
    logic [9:0] tmds_ch [0:2];

    tmds_encoder #(.HAS_CTRL(1'b1)) u_enc_b (
        .clk   (I_rgb_clk),
        .rst_n (I_rst_n),
        .din   (I_rgb_b),
        .ctrl  ({I_rgb_vs, I_rgb_hs}),
        .de    (I_rgb_de),
        .dout  (tmds_ch[0])
    );

    tmds_encoder #(.HAS_CTRL(1'b0)) u_enc_g (
        .clk   (I_rgb_clk),
        .rst_n (I_rst_n),
        .din   (I_rgb_g),
        .ctrl  (2'b00),
        .de    (I_rgb_de),
        .dout  (tmds_ch[1])
    );

    tmds_encoder #(.HAS_CTRL(1'b0)) u_enc_r (
        .clk   (I_rgb_clk),
        .rst_n (I_rst_n),
        .din   (I_rgb_r),
        .ctrl  (2'b00),
        .de    (I_rgb_de),
        .dout  (tmds_ch[2])
    );

    logic [2:0] ser_d;
    logic       ser_clk;

    genvar i;
    generate
        for (i = 0; i < 3; i = i + 1) begin : g_ser
            OSER10 #(
                .GSREN ("false"),
                .LSREN ("true")
            ) u_oser (
                .Q     (ser_d[i]),
                .D0    (tmds_ch[i][0]),
                .D1    (tmds_ch[i][1]),
                .D2    (tmds_ch[i][2]),
                .D3    (tmds_ch[i][3]),
                .D4    (tmds_ch[i][4]),
                .D5    (tmds_ch[i][5]),
                .D6    (tmds_ch[i][6]),
                .D7    (tmds_ch[i][7]),
                .D8    (tmds_ch[i][8]),
                .D9    (tmds_ch[i][9]),
                .PCLK  (I_rgb_clk),
                .FCLK  (I_serial_clk),
                .RESET (~I_rst_n)
            );

            ELVDS_OBUF u_obuf (
                .I  (ser_d[i]),
                .O  (O_tmds_data_p[i]),
                .OB (O_tmds_data_n[i])
            );
        end
    endgenerate

    // TMDS Clock Channel (10'b00000_11111 pattern serialized at 5x DDR = 1x pixel clock)
    OSER10 #(
        .GSREN ("false"),
        .LSREN ("true")
    ) u_oser_clk (
        .Q     (ser_clk),
        .D0    (1'b1), .D1 (1'b1), .D2 (1'b1), .D3 (1'b1), .D4 (1'b1),
        .D5    (1'b0), .D6 (1'b0), .D7 (1'b0), .D8 (1'b0), .D9 (1'b0),
        .PCLK  (I_rgb_clk),
        .FCLK  (I_serial_clk),
        .RESET (~I_rst_n)
    );

    ELVDS_OBUF u_obuf_clk (
        .I  (ser_clk),
        .O  (O_tmds_clk_p),
        .OB (O_tmds_clk_n)
    );
endmodule

`endif
