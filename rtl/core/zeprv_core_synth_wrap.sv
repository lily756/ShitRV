// Synthesis & P&R Evaluation Wrapper for zeprv_core on GW1NR-LV9QN88PC6/I5
// Registers external bus I/Os via a compact LFSR/XOR pin-reduction harness so
// Gowin EDA performs full Place & Route and accurate internal timing analysis
// without exceeding QN88 package I/O pins.
module zeprv_core_synth_wrap #(
    parameter bit DUAL_ISSUE = 1'b0,
    parameter bit ENABLE_BTB = 1'b0
) (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        bus_gnt_i,
    input  logic        bus_rvalid_i,
    input  logic [7:0]  bus_rdata_byte_i,
    input  logic        irq_ext_i,
    output logic        bus_req_o,
    output logic        bus_we_o,
    output logic [7:0]  bus_xor_o,
    output logic [1:0]  perf_retire_o
);
    logic        gnt_r, rvalid_r, irq_r;
    logic [31:0] rdata_r;
    logic [63:0] mtime_r;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            gnt_r    <= 1'b0;
            rvalid_r <= 1'b0;
            irq_r    <= 1'b0;
            rdata_r  <= 32'd0;
            mtime_r  <= 64'd0;
        end else begin
            gnt_r    <= bus_gnt_i;
            rvalid_r <= bus_rvalid_i;
            irq_r    <= irq_ext_i;
            rdata_r  <= {rdata_r[23:0], bus_rdata_byte_i};
            mtime_r  <= mtime_r + 64'd1;
        end
    end

    logic        c_req, c_we, c_halted;
    logic [31:0] c_addr, c_wdata;
    logic [3:0]  c_wstrb;
    logic [2:0]  c_len;
    logic [1:0]  c_retire;
    logic        p_ih, p_im, p_dh, p_dm, p_bm;

    zeprv_core #(
        .RESET_PC   (32'h8000_0000),
        .DUAL_ISSUE (DUAL_ISSUE),
        .ENABLE_BTB (ENABLE_BTB)
    ) u_core (
        .clk               (clk),
        .rst_n             (rst_n),
        .irq_m_soft_i      (1'b0),
        .irq_m_timer_i     (1'b0),
        .irq_m_ext_i       (irq_r),
        .irq_s_ext_i       (1'b0),
        .mtime_i           (mtime_r),
        .dbg_halt_req_i    (1'b0),
        .dbg_halted_o      (c_halted),
        .bus_req_o         (c_req),
        .bus_we_o          (c_we),
        .bus_addr_o        (c_addr),
        .bus_wdata_o       (c_wdata),
        .bus_wstrb_o       (c_wstrb),
        .bus_len_o         (c_len),
        .bus_gnt_i         (gnt_r),
        .bus_rvalid_i      (rvalid_r),
        .bus_rdata_i       (rdata_r),
        .bus_err_i         (1'b0),
        .perf_retire_o     (c_retire),
        .perf_ic_hit_o     (p_ih),
        .perf_ic_miss_o    (p_im),
        .perf_dc_hit_o     (p_dh),
        .perf_dc_miss_o    (p_dm),
        .perf_br_mispred_o (p_bm)
    );

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            bus_req_o     <= 1'b0;
            bus_we_o      <= 1'b0;
            bus_xor_o     <= 8'd0;
            perf_retire_o <= 2'd0;
        end else begin
            bus_req_o     <= c_req;
            bus_we_o      <= c_we;
            bus_xor_o     <= c_addr[7:0] ^ c_addr[15:8] ^ c_addr[23:16] ^ c_addr[31:24] ^
                             c_wdata[7:0] ^ c_wdata[15:8] ^ c_wdata[23:16] ^ c_wdata[31:24] ^
                             {1'b0, c_len, c_wstrb} ^ {3'd0, p_ih, p_im, p_dh, p_dm, p_bm};
            perf_retire_o <= c_retire;
        end
    end
endmodule
