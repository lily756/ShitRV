// ZEP-RV32 4 KB 1-Way VIPT Write-Through Data Cache + A-Ext AMO/LR/SC + Direct PTW
// Ultra-Compact (~300 LUT4):
// - Reuses zeprv_core's shared 33-bit ALU for AMO RMW (eliminates duplicate 230-LUT4 ALU!)
// - Shares single resp_rdata_r across Load, PTW, and AMO old-word hold!
module zeprv_dcache (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        flush_dirty_i,
    output logic        flush_done_o,

    input  logic        req_valid_i,
    input  logic        req_we_i,
    input  logic        req_is_amo_i,
    input  logic [4:0]  req_amo_op_i,
    input  logic [31:0] req_va_i,
    input  logic [31:0] req_wdata_i,
    input  logic [3:0]  req_wstrb_i,
    output logic        resp_valid_o,
    output logic [31:0] resp_rdata_o,
    output logic        resp_fault_o,
    output logic        resp_access_err_o,

    input  logic        lr_clear_i,

    // Shared Core ALU0 port for AMO RMW (eliminates duplicate 33-bit ALU inside D-Cache!)
    output logic        amo_calc_en_o,
    output logic [4:0]  amo_op_o,
    output logic [31:0] amo_old_o,
    output logic [31:0] amo_src_o,
    input  logic [31:0] amo_res_i,

    output logic        dtlb_lookup_en_o,
    output logic        dtlb_lookup_we_o,
    output logic [31:0] dtlb_lookup_va_o,
    output logic        dtlb_req_o,
    output logic        dtlb_is_store_o,
    output logic [31:0] dtlb_va_o,
    input  logic        dtlb_hit_i,
    input  logic [31:0] dtlb_pa_i,
    input  logic [14:0] dtlb_pa_tag_i,
    input  logic        dtlb_cacheable_i,
    input  logic        dtlb_fault_i,

    input  logic        ptw_req_i,
    input  logic [31:0] ptw_addr_i,
    output logic        ptw_gnt_o,
    output logic        ptw_rvalid_o,
    output logic [31:0] ptw_rdata_o,
    output logic        ptw_err_o,
    output logic        ptw_busy_o,

    output logic        mem_req_o,
    output logic        mem_we_o,
    output logic [31:0] mem_addr_o,
    output logic [31:0] mem_wdata_o,
    output logic [3:0]  mem_wstrb_o,
    output logic [2:0]  mem_len_o,
    input  logic        mem_gnt_i,
    input  logic        mem_rvalid_i,
    input  logic [31:0] mem_rdata_i,
    input  logic        mem_err_i,

    output logic        perf_hit_o,
    output logic        perf_miss_o
`ifdef SIMULATION
    ,
    output logic        sim_st_commit_o,
    output logic [31:0] sim_st_pa_o,
    output logic [31:0] sim_st_wdata_o
`endif
);
    import zeprv_pkg::*;

    localparam int NUM_SETS = 256;

    (* ram_style = "block" *) logic [7:0]  data_b0 [0:1023];
    (* ram_style = "block" *) logic [7:0]  data_b1 [0:1023];
    (* ram_style = "block" *) logic [7:0]  data_b2 [0:1023];
    (* ram_style = "block" *) logic [7:0]  data_b3 [0:1023];
    (* ram_style = "block" *) logic [15:0] tag_mem [0:NUM_SETS-1];

    logic        lr_valid;
    logic [29:0] lr_addr;

    typedef enum logic [3:0] {
        DC_INIT, DC_IDLE, DC_TLB, DC_LOOKUP, DC_AMO_CALC,
        DC_REFILL_REQ, DC_REFILL_WAIT,
        DC_WR_REQ, DC_WR_WAIT,
        DC_RD_UC_REQ, DC_RD_UC_WAIT,
        DC_PTW_REQ, DC_PTW_WAIT
    } state_t;

    state_t      state;
    logic        ptw_from_lookup;
    logic        s_we, s_is_amo, s_hit_r, s_amo_wr_r;
    logic [4:0]  s_amo_op;
    logic [31:0] s_va, s_wdata;
    logic [19:0] s_pa_hi;
    logic [3:0]  s_wstrb;
    logic [1:0]  beat_cnt;
    logic [7:0]  init_idx;
    logic        init_is_flush;

    wire [31:0] s_pa     = {s_pa_hi, s_va[11:0]};
    wire [14:0] s_pa_tag = encode_ctag(s_pa);

    logic [31:0] data_q;
    logic [15:0] tag_q;
    logic        d_we, t_we;
    logic [3:0]  d_wstrb;
    logic [9:0]  d_waddr;
    logic [31:0] d_wdata;
    logic [7:0]  t_waddr;
    logic [15:0] t_wdata;

    wire [7:0] cur_set    = s_va[11:4];
    wire       cache_hit  = dtlb_cacheable_i && tag_q[15] && (tag_q[14:0] == dtlb_pa_tag_i);
    wire       is_amo_rmw = s_is_amo && (s_amo_op != AMO_LR) && (s_amo_op != AMO_SC);
    wire       sc_ok      = lr_valid && (lr_addr == dtlb_pa_i[31:2]);

    logic        resp_valid_r, resp_fault_r, resp_err_r;
    logic [31:0] resp_rdata_r;
    logic        ptw_rvalid_r, ptw_err_r;

    assign resp_valid_o      = resp_valid_r;
    assign resp_fault_o      = resp_fault_r;
    assign resp_access_err_o = resp_err_r;
    assign resp_rdata_o      = resp_rdata_r;
    assign ptw_rvalid_o      = ptw_rvalid_r;
    assign ptw_rdata_o       = resp_rdata_r;
    assign ptw_err_o         = ptw_err_r;

    assign amo_calc_en_o = (state == DC_AMO_CALC);
    assign amo_op_o      = s_amo_op;
    assign amo_old_o     = resp_rdata_r;
    assign amo_src_o     = s_wdata;

    wire ptw_accept = ptw_req_i && (
        (state == DC_IDLE && !flush_dirty_i && !req_valid_i) ||
        (state == DC_LOOKUP && !dtlb_hit_i)
    );
    assign ptw_gnt_o  = ptw_accept;
    assign ptw_busy_o = (state == DC_INIT) || (state == DC_PTW_REQ) || (state == DC_PTW_WAIT);

    always_ff @(posedge clk) begin
        if (d_we) begin
            if (d_wstrb[0]) data_b0[d_waddr] <= d_wdata[7:0];
            if (d_wstrb[1]) data_b1[d_waddr] <= d_wdata[15:8];
            if (d_wstrb[2]) data_b2[d_waddr] <= d_wdata[23:16];
            if (d_wstrb[3]) data_b3[d_waddr] <= d_wdata[31:24];
        end
        if (t_we) tag_mem[t_waddr] <= t_wdata;
        data_q <= {data_b3[s_va[11:2]], data_b2[s_va[11:2]], data_b1[s_va[11:2]], data_b0[s_va[11:2]]};
        tag_q  <= tag_mem[cur_set];
    end

    assign dtlb_lookup_en_o = (state == DC_TLB);
    assign dtlb_lookup_we_o = s_we || (s_is_amo && (s_amo_op != AMO_LR));
    assign dtlb_lookup_va_o = s_va;
    assign dtlb_req_o       = (state == DC_LOOKUP) || (ptw_busy_o && ptw_from_lookup);
    assign dtlb_is_store_o  = s_we || (s_is_amo && (s_amo_op != AMO_LR));
    assign dtlb_va_o        = s_va;

    always_comb begin
        d_we    = 1'b0;
        d_wstrb = 4'b0000;
        d_waddr = s_va[11:2];
        d_wdata = s_wdata;
        t_we    = 1'b0;
        t_waddr = cur_set;
        t_wdata = {1'b1, s_pa_tag};

        if (state == DC_INIT) begin
            t_we    = 1'b1;
            t_waddr = init_idx;
            t_wdata = 16'd0;
        end else if (state == DC_LOOKUP && dtlb_hit_i && !dtlb_fault_i && cache_hit) begin
            if ((s_we && !s_is_amo) || (s_is_amo && s_amo_op == AMO_SC && sc_ok)) begin
                d_we    = 1'b1;
                d_wstrb = s_is_amo ? 4'b1111 : s_wstrb;
            end
        end else if (state == DC_WR_REQ && s_amo_wr_r && s_hit_r) begin
            d_we    = 1'b1;
            d_wstrb = 4'b1111;
        end else if (state == DC_REFILL_WAIT && mem_rvalid_i && !mem_err_i) begin
            d_we    = 1'b1;
            d_wstrb = 4'b1111;
            d_waddr = {cur_set, beat_cnt};
            d_wdata = mem_rdata_i;
            if (beat_cnt == 2'd3) t_we = 1'b1;
        end
    end

    always_comb begin
        mem_req_o   = (state == DC_REFILL_REQ) || (state == DC_WR_REQ) ||
                      (state == DC_RD_UC_REQ)  || (state == DC_PTW_REQ);
        mem_we_o    = (state == DC_WR_REQ);
        mem_wdata_o = s_wdata;
        mem_wstrb_o = s_is_amo ? 4'b1111 : s_wstrb;
        mem_len_o   = (state == DC_REFILL_REQ) ? 3'd3 : 3'd0;
        if (state == DC_PTW_REQ)
            mem_addr_o = ptw_addr_i;
        else if (state == DC_REFILL_REQ)
            mem_addr_o = {s_pa[31:4], 4'b0000};
        else
            mem_addr_o = {s_pa[31:2], 2'b00};
    end

    assign perf_hit_o  = (state == DC_LOOKUP) && dtlb_hit_i && !dtlb_fault_i && cache_hit;
    assign perf_miss_o = (state == DC_LOOKUP) && dtlb_hit_i && !dtlb_fault_i && !cache_hit && dtlb_cacheable_i;

`ifdef SIMULATION
    assign sim_st_commit_o = 1'b0;
    assign sim_st_pa_o     = 32'd0;
    assign sim_st_wdata_o  = 32'd0;
`endif

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state <= DC_INIT; init_idx <= 8'd0; init_is_flush <= 1'b0; flush_done_o <= 1'b0;
            lr_valid <= 1'b0; lr_addr <= 30'd0; ptw_from_lookup <= 1'b0;
            s_we <= 1'b0; s_is_amo <= 1'b0; s_amo_op <= 5'd0; s_hit_r <= 1'b0; s_amo_wr_r <= 1'b0;
            s_va <= 32'd0; s_pa_hi <= 20'd0; s_wdata <= 32'd0; s_wstrb <= 4'd0;
            beat_cnt <= 2'd0;
            resp_valid_r <= 1'b0; resp_fault_r <= 1'b0; resp_err_r <= 1'b0; resp_rdata_r <= 32'd0;
            ptw_rvalid_r <= 1'b0; ptw_err_r <= 1'b0;
        end else begin
            flush_done_o <= 1'b0;
            resp_valid_r <= 1'b0; resp_fault_r <= 1'b0; resp_err_r <= 1'b0;
            ptw_rvalid_r <= 1'b0; ptw_err_r <= 1'b0;

            if (lr_clear_i) lr_valid <= 1'b0;

            case (state)
                DC_INIT: begin
                    if (init_idx == 8'hFF) begin
                        flush_done_o <= init_is_flush;
                        state        <= DC_IDLE;
                    end else begin
                        init_idx <= init_idx + 8'd1;
                    end
                end

                DC_IDLE: begin
                    if (flush_dirty_i) begin
                        init_idx <= 8'd0; init_is_flush <= 1'b1; state <= DC_INIT;
                    end else if (ptw_accept) begin
                        ptw_from_lookup <= 1'b0;
                        state           <= DC_PTW_REQ;
                    end else if (req_valid_i) begin
                        s_we <= req_we_i; s_is_amo <= req_is_amo_i; s_amo_op <= req_amo_op_i;
                        s_va <= req_va_i; s_wdata <= req_wdata_i; s_wstrb <= req_wstrb_i;
                        s_amo_wr_r <= 1'b0;
                        state <= DC_TLB;
                    end
                end

                DC_TLB: state <= DC_LOOKUP;

                DC_LOOKUP: begin
                    if (!dtlb_hit_i) begin
                        if (ptw_accept) begin
                            ptw_from_lookup <= 1'b1;
                            state           <= DC_PTW_REQ;
                        end
                    end else if (dtlb_fault_i) begin
                        resp_valid_r <= 1'b1; resp_fault_r <= 1'b1; state <= DC_IDLE;
                    end else begin
                        s_pa_hi  <= dtlb_pa_i[31:12];
                        s_hit_r  <= cache_hit;

                        if (s_is_amo && s_amo_op == AMO_SC) begin
                            lr_valid <= 1'b0;
                            if (!sc_ok) begin
                                resp_valid_r <= 1'b1; resp_rdata_r <= 32'd1; state <= DC_IDLE;
                            end else begin
                                resp_rdata_r <= 32'd0;
                                state        <= DC_WR_REQ;
                            end
                        end else if (is_amo_rmw) begin
                            if (lr_addr == dtlb_pa_i[31:2]) lr_valid <= 1'b0;
                            if (cache_hit) begin
                                resp_rdata_r <= data_q;
                                s_amo_wr_r   <= 1'b1;
                                state        <= DC_AMO_CALC;
                            end else begin
                                state <= DC_RD_UC_REQ;
                            end
                        end else if (s_we) begin
                            if (lr_addr == dtlb_pa_i[31:2]) lr_valid <= 1'b0;
                            state <= DC_WR_REQ;
                        end else begin
                            if (s_is_amo && s_amo_op == AMO_LR) begin
                                lr_valid <= 1'b1; lr_addr <= dtlb_pa_i[31:2];
                            end
                            if (cache_hit) begin
                                resp_valid_r <= 1'b1; resp_rdata_r <= data_q; state <= DC_IDLE;
                            end else if (dtlb_cacheable_i) begin
                                beat_cnt <= 2'd0; state <= DC_REFILL_REQ;
                            end else begin
                                state <= DC_RD_UC_REQ;
                            end
                        end
                    end
                end

                DC_AMO_CALC: begin
                    s_wdata <= amo_res_i;
                    state   <= DC_WR_REQ;
                end

                DC_REFILL_REQ: if (mem_gnt_i) state <= DC_REFILL_WAIT;

                DC_REFILL_WAIT: if (mem_rvalid_i) begin
                    if (mem_err_i) begin
                        resp_valid_r <= 1'b1; resp_err_r <= 1'b1; state <= DC_IDLE;
                    end else begin
                        if (beat_cnt == s_va[3:2]) resp_rdata_r <= mem_rdata_i;
                        if (beat_cnt == 2'd3) begin
                            resp_valid_r <= 1'b1; state <= DC_IDLE;
                        end else begin
                            beat_cnt <= beat_cnt + 2'd1;
                        end
                    end
                end

                DC_WR_REQ: if (mem_gnt_i) state <= DC_WR_WAIT;

                DC_WR_WAIT: if (mem_rvalid_i) begin
                    resp_valid_r <= 1'b1;
                    resp_err_r   <= mem_err_i;
                    s_amo_wr_r   <= 1'b0;
                    state        <= DC_IDLE;
                end

                DC_RD_UC_REQ: if (mem_gnt_i) state <= DC_RD_UC_WAIT;

                DC_RD_UC_WAIT: if (mem_rvalid_i) begin
                    resp_rdata_r <= mem_rdata_i;
                    if (mem_err_i) begin
                        resp_valid_r <= 1'b1; resp_err_r <= 1'b1; state <= DC_IDLE;
                    end else if (is_amo_rmw) begin
                        s_amo_wr_r <= 1'b1; state <= DC_AMO_CALC;
                    end else begin
                        resp_valid_r <= 1'b1; state <= DC_IDLE;
                    end
                end

                DC_PTW_REQ: if (mem_gnt_i) state <= DC_PTW_WAIT;

                DC_PTW_WAIT: if (mem_rvalid_i) begin
                    ptw_rvalid_r <= 1'b1;
                    resp_rdata_r <= mem_rdata_i;
                    ptw_err_r    <= mem_err_i;
                    state        <= ptw_from_lookup ? DC_LOOKUP : DC_IDLE;
                end

                default: state <= DC_IDLE;
            endcase
        end
    end
endmodule
