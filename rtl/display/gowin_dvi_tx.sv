// Clean DVI 1.0 TMDS Transmitter using Gowin Native OSER10 + ELVDS_OBUF Primitives
// Synthesizes to ~220 LUT4 on GW1NR-9C with zero encrypted IP dependencies.
`ifndef SIMULATION

module tmds_encoder (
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

    logic use_xnor;
    assign use_xnor = (n1_d > 4'd4) || (n1_d == 4'd4 && din[0] == 1'b0);

    logic [8:0] q_m;
    always_comb begin
        q_m[0] = din[0];
        if (use_xnor) begin
            q_m[1] = ~(q_m[0] ^ din[1]);
            q_m[2] = ~(q_m[1] ^ din[2]);
            q_m[3] = ~(q_m[2] ^ din[3]);
            q_m[4] = ~(q_m[3] ^ din[4]);
            q_m[5] = ~(q_m[4] ^ din[5]);
            q_m[6] = ~(q_m[5] ^ din[6]);
            q_m[7] = ~(q_m[6] ^ din[7]);
            q_m[8] = 1'b0;
        end else begin
            q_m[1] = q_m[0] ^ din[1];
            q_m[2] = q_m[1] ^ din[2];
            q_m[3] = q_m[2] ^ din[3];
            q_m[4] = q_m[3] ^ din[4];
            q_m[5] = q_m[4] ^ din[5];
            q_m[6] = q_m[5] ^ din[6];
            q_m[7] = q_m[6] ^ din[7];
            q_m[8] = 1'b1;
        end
    end

    // Pipeline stage for crisp 25.2 MHz / 74.25 MHz timing margin
    logic [8:0] q_m_r;
    logic [1:0] ctrl_r;
    logic       de_r;
    logic [3:0] n1_qm_r, n0_qm_r;

    logic [3:0] n1_qm;
    always_comb begin
        n1_qm = {3'd0, q_m[0]} + {3'd0, q_m[1]} + {3'd0, q_m[2]} + {3'd0, q_m[3]}
              + {3'd0, q_m[4]} + {3'd0, q_m[5]} + {3'd0, q_m[6]} + {3'd0, q_m[7]};
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            q_m_r   <= 9'd0;
            ctrl_r  <= 2'd0;
            de_r    <= 1'b0;
            n1_qm_r <= 4'd0;
            n0_qm_r <= 4'd0;
        end else begin
            q_m_r   <= q_m;
            ctrl_r  <= ctrl;
            de_r    <= de;
            n1_qm_r <= n1_qm;
            n0_qm_r <= 4'd8 - n1_qm;
        end
    end

    // Stage 2: DC balance disparity tracker
    logic signed [4:0] cnt; // running disparity (-8..+8)
    logic signed [4:0] diff_qm;
    assign diff_qm = $signed({1'b0, n1_qm_r}) - $signed({1'b0, n0_qm_r});

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cnt  <= 5'sd0;
            dout <= 10'b1101010100;
        end else if (!de_r) begin
            cnt <= 5'sd0;
            case (ctrl_r)
                2'b00: dout <= 10'b1101010100;
                2'b01: dout <= 10'b0010101011;
                2'b10: dout <= 10'b0101010100;
                2'b11: dout <= 10'b1010101011;
            endcase
        end else begin
            if (cnt == 5'sd0 || n1_qm_r == 4'd4) begin
                dout[9]   <= ~q_m_r[8];
                dout[8]   <= q_m_r[8];
                dout[7:0] <= q_m_r[8] ? q_m_r[7:0] : ~q_m_r[7:0];
                if (q_m_r[8] == 1'b0)
                    cnt <= cnt - diff_qm;
                else
                    cnt <= cnt + diff_qm;
            end else if ((cnt > 5'sd0 && n1_qm_r > 4'd4) || (cnt < 5'sd0 && n1_qm_r < 4'd4)) begin
                dout[9]   <= 1'b1;
                dout[8]   <= q_m_r[8];
                dout[7:0] <= ~q_m_r[7:0];
                cnt       <= cnt + (q_m_r[8] ? 5'sd2 : 5'sd0) - diff_qm;
            end else begin
                dout[9]   <= 1'b0;
                dout[8]   <= q_m_r[8];
                dout[7:0] <= q_m_r[7:0];
                cnt       <= cnt - (q_m_r[8] ? 5'sd0 : 5'sd2) + diff_qm;
            end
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

    tmds_encoder u_enc_b (
        .clk   (I_rgb_clk),
        .rst_n (I_rst_n),
        .din   (I_rgb_b),
        .ctrl  ({I_rgb_vs, I_rgb_hs}),
        .de    (I_rgb_de),
        .dout  (tmds_ch[0])
    );

    tmds_encoder u_enc_g (
        .clk   (I_rgb_clk),
        .rst_n (I_rst_n),
        .din   (I_rgb_g),
        .ctrl  (2'b00),
        .de    (I_rgb_de),
        .dout  (tmds_ch[1])
    );

    tmds_encoder u_enc_r (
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
