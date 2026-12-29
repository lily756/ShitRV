// ZEP-RV32 4 KB 1-Way VIPT Write-Back Data Cache + Uncached MMIO Bypass + A-Extension AMO/LR/SC
// - Geometry: 256 sets x 16-byte line (4 words) = 4 KB (12-bit index+offset == Sv32 4 KB page -> ZERO aliasing!)
// - BSRAM Footprint: 2 BSRAM Data (1024 x 32-bit, byte-writable) + 1 BSRAM Tag (256 x 15-bit) = 3 BSRAM total!
// - Full support for LB/LH/LW/LBU/LHU/SB/SH/SW, LR.W, SC.W, and all 9 AMO*.W instructions
// - Clean FENCE.I dirty-line write-back flush so self-modifying code / Linux exec works 100%!
module zeprv_dcache (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        flush_dirty_i,  // Write-back all dirty lines (FENCE.I)
    output logic        flush_done_o,

    // CPU LSU Port
    input  logic        req_valid_i,
    input  logic        req_we_i,       // 1 = store, 0 = load
    input  logic        req_is_amo_i,   // 1 = LR/SC/AMO
    input  logic [4:0]  req_amo_op_i,   // funct5
    input  logic [31:0] req_va_i,
    input  logic [31:0] req_wdata_i,
    input  logic [3:0]  req_wstrb_i,
    output logic        resp_valid_o,
    output logic [31:0] resp_rdata_o,
    output logic        resp_fault_o,
    output logic        resp_access_err_o,

    // Clear LR reservation on trap/MRET/SRET
    input  logic        lr_clear_i,

    // DTLB Interface (parallel VIPT lookup)
    output logic        dtlb_req_o,
    output logic        dtlb_is_store_o,
    output logic [31:0] dtlb_va_o,
    input  logic        dtlb_hit_i,
    input  logic        dtlb_pa_i_unused, // unused placeholder removed below
    input  logic [31:0] dtlb_pa_i,
    input  logic        dtlb_fault_i,

    // 32-bit Burst Memory Read/Write Bus (4-word / 16B refill & writeback, 1-word uncached)
    output logic        mem_req_o,
    output logic        mem_we_o,
    output logic [31:0] mem_addr_o,
    output logic [31:0] mem_wdata_o,
    output logic [3:0]  mem_wstrb_o,
    output logic [2:0]  mem_len_o,      // beats - 1 (3 = 4 words, 0 = 1 word)
    input  logic        mem_gnt_i,
    input  logic        mem_rvalid_i,
    input  logic [31:0] mem_rdata_i,
    input  logic        mem_err_i,

    // Performance counters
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

    localparam int NUM_SETS = 256; // VA[11:4]

    // 2 BSRAM Data (byte-lane arrays for clean byte-write synthesis in Gowin!)
    (* ram_style = "block" *) logic [7:0] data_b0 [0:1023];
    (* ram_style = "block" *) logic [7:0] data_b1 [0:1023];
    (* ram_style = "block" *) logic [7:0] data_b2 [0:1023];
    (* ram_style = "block" *) logic [7:0] data_b3 [0:1023];

    // 1 BSRAM Tag (256 x 15-bit prefix-encoded tag -> covers 64 MB RAM!)
    (* ram_style = "block" *) logic [14:0] tag_mem [0:NUM_SETS-1];

    logic [NUM_SETS-1:0] valid_arr;
    logic [NUM_SETS-1:0] dirty_arr;

    // LR/SC Reservation Register
    logic        lr_valid;
    logic [29:0] lr_addr;

    typedef enum logic [3:0] {
        DC_IDLE,
        DC_LOOKUP,
        DC_WB_READ,
        DC_WB_REQ,
        DC_WB_WAIT,
        DC_REFILL_REQ,
        DC_REFILL_WAIT,
        DC_REFILL_FIN,
        DC_UC_REQ,
        DC_UC_WAIT,
        DC_AMO_UC_RD_REQ,
        DC_AMO_UC_RD_WAIT,
        DC_AMO_UC_WR_REQ,
        DC_AMO_UC_WR_WAIT,
        DC_FLUSH_SCAN
    } state_t;

    state_t      state;
    logic        s_we;
    logic        s_is_amo;
    logic [4:0]  s_amo_op;
    logic [31:0] s_va;
    logic [31:0] s_pa;
    logic [31:0] s_wdata;
    logic [3:0]  s_wstrb;
    logic [1:0]  beat_cnt;
    logic [7:0]  flush_idx;
    logic        in_flush_wb;
    logic [31:0] wb_base_pa;
    logic [31:0] wb_buf [0:3];
    logic [31:0] amo_old_val;
    logic [31:0] amo_new_val;
    logic [31:0] refill_hit_word;

    // BSRAM Read/Write signals
    logic [9:0]  rd_waddr;
    logic [7:0]  rd_saddr;
    logic [31:0] data_q_raw, data_q;
    logic [14:0] tag_q;

    // 1-cycle store-to-load same-word bypass for back-to-back DC_LOOKUP -> DC_LOOKUP hits
    logic [3:0]  fwd_wstrb_q;
    logic [31:0] fwd_wdata_q;

    logic        d_we;
    logic [3:0]  d_wstrb;
    logic [9:0]  d_waddr;
    logic [31:0] d_wdata;
    logic        t_we;
    logic [7:0]  t_waddr;
    logic [14:0] t_wdata;

    logic        accept_new_req;
    assign accept_new_req = (state == DC_IDLE) || fast_hit_resp || fast_sc_fail_resp;

    always_comb begin
        if (accept_new_req) begin
            rd_waddr = req_va_i[11:2];
            rd_saddr = req_va_i[11:4];
        end else if (state == DC_FLUSH_SCAN) begin
            rd_waddr = {flush_idx, 2'b00};
            rd_saddr = flush_idx;
        end else if (state == DC_WB_READ) begin
            rd_waddr = {in_flush_wb ? flush_idx : s_va[11:4], beat_cnt};
            rd_saddr = in_flush_wb ? flush_idx : s_va[11:4];
        end else begin
            rd_waddr = s_va[11:2];
            rd_saddr = s_va[11:4];
        end
    end

    always_ff @(posedge clk) begin
        if (d_we) begin
            if (d_wstrb[0]) data_b0[d_waddr] <= d_wdata[7:0];
            if (d_wstrb[1]) data_b1[d_waddr] <= d_wdata[15:8];
            if (d_wstrb[2]) data_b2[d_waddr] <= d_wdata[23:16];
            if (d_wstrb[3]) data_b3[d_waddr] <= d_wdata[31:24];
        end
        if (t_we) begin
            tag_mem[t_waddr] <= t_wdata;
        end
        data_q_raw <= {data_b3[rd_waddr], data_b2[rd_waddr], data_b1[rd_waddr], data_b0[rd_waddr]};
        tag_q      <= tag_mem[rd_saddr];

        if (d_we && (d_waddr == rd_waddr)) begin
            fwd_wstrb_q <= d_wstrb;
            fwd_wdata_q <= d_wdata;
        end else begin
            fwd_wstrb_q <= 4'b0000;
            fwd_wdata_q <= 32'd0;
        end
    end

    assign data_q = {
        fwd_wstrb_q[3] ? fwd_wdata_q[31:24] : data_q_raw[31:24],
        fwd_wstrb_q[2] ? fwd_wdata_q[23:16] : data_q_raw[23:16],
        fwd_wstrb_q[1] ? fwd_wdata_q[15:8]  : data_q_raw[15:8],
        fwd_wstrb_q[0] ? fwd_wdata_q[7:0]   : data_q_raw[7:0]
    };

    // AMO ALU helper
    function automatic logic [31:0] calc_amo(
        input logic [4:0]  op,
        input logic [31:0] old_v,
        input logic [31:0] src_v
    );
        case (op)
            AMO_SWAP: return src_v;
            AMO_ADD:  return old_v + src_v;
            AMO_XOR:  return old_v ^ src_v;
            AMO_AND:  return old_v & src_v;
            AMO_OR:   return old_v | src_v;
            AMO_MIN:  return ($signed(old_v) < $signed(src_v)) ? old_v : src_v;
            AMO_MAX:  return ($signed(old_v) > $signed(src_v)) ? old_v : src_v;
            AMO_MINU: return (old_v < src_v) ? old_v : src_v;
            AMO_MAXU: return (old_v > src_v) ? old_v : src_v;
            default:  return src_v;
        endcase
    endfunction

    // Tag hit detection in DC_LOOKUP
    logic [7:0]  cur_set;
    logic [14:0] pa_tag;
    logic        cacheable;
    logic        cache_hit;
    assign cur_set   = s_va[11:4];
    assign pa_tag    = encode_ctag(dtlb_pa_i);
    assign cacheable = is_cacheable_pa(dtlb_pa_i);
    assign cache_hit = cacheable && valid_arr[cur_set] && (tag_q == pa_tag);

    // DTLB port (note: AMO & SC require store permission; LR requires load permission)
    assign dtlb_req_o      = (state == DC_LOOKUP);
    assign dtlb_is_store_o = s_we || (s_is_amo && (s_amo_op != AMO_LR));
    assign dtlb_va_o       = s_va;

    // SC reservation check
    logic sc_success;
    assign sc_success = lr_valid && (lr_addr == dtlb_pa_i[31:2]);

    // Combinational data/tag write mux
    always_comb begin
        d_we    = 1'b0;
        d_wstrb = 4'b0000;
        d_waddr = s_va[11:2];
        d_wdata = s_wdata;
        t_we    = 1'b0;
        t_waddr = cur_set;
        t_wdata = encode_ctag(s_pa);

        if (state == DC_LOOKUP && dtlb_hit_i && !dtlb_fault_i && cache_hit) begin
            if (s_is_amo) begin
                if (s_amo_op == AMO_SC && sc_success) begin
                    d_we    = 1'b1;
                    d_wstrb = 4'b1111;
                    d_wdata = s_wdata;
                end else if (s_amo_op != AMO_LR && s_amo_op != AMO_SC) begin
                    d_we    = 1'b1;
                    d_wstrb = 4'b1111;
                    d_wdata = calc_amo(s_amo_op, data_q, s_wdata);
                end
            end else if (s_we) begin
                d_we    = 1'b1;
                d_wstrb = s_wstrb;
                d_wdata = s_wdata;
            end
        end else if (state == DC_REFILL_WAIT && mem_rvalid_i && !mem_err_i) begin
            d_we    = 1'b1;
            d_wstrb = 4'b1111;
            d_waddr = {cur_set, beat_cnt};
            d_wdata = mem_rdata_i;
            if (beat_cnt == 2'd3) begin
                t_we = 1'b1;
            end
        end else if (state == DC_REFILL_FIN) begin
            if (s_is_amo) begin
                if (s_amo_op == AMO_SC && lr_valid && (lr_addr == s_pa[31:2])) begin
                    d_we    = 1'b1;
                    d_wstrb = 4'b1111;
                    d_wdata = s_wdata;
                end else if (s_amo_op != AMO_LR && s_amo_op != AMO_SC) begin
                    d_we    = 1'b1;
                    d_wstrb = 4'b1111;
                    d_wdata = calc_amo(s_amo_op, refill_hit_word, s_wdata);
                end
            end else if (s_we) begin
                d_we    = 1'b1;
                d_wstrb = s_wstrb;
                d_wdata = s_wdata;
            end
        end
    end

    // Memory Bus Request
    always_comb begin
        mem_req_o   = 1'b0;
        mem_we_o    = 1'b0;
        mem_addr_o  = 32'd0;
        mem_wdata_o = 32'd0;
        mem_wstrb_o = 4'b1111;
        mem_len_o   = 3'd0;

        case (state)
            DC_WB_REQ: begin
                mem_req_o   = 1'b1;
                mem_we_o    = 1'b1;
                mem_addr_o  = wb_base_pa + {28'd0, beat_cnt, 2'b00};
                mem_wdata_o = wb_buf[beat_cnt];
                mem_wstrb_o = 4'b1111;
                mem_len_o   = 3'd0; // Single-beat sequential writeback (simple & 100% AXI4-clean!)
            end
            DC_REFILL_REQ: begin
                mem_req_o  = 1'b1;
                mem_we_o   = 1'b0;
                mem_addr_o = {s_pa[31:4], 4'b0000};
                mem_len_o  = 3'd3; // 4-word (16B) burst read
            end
            DC_UC_REQ: begin
                mem_req_o   = 1'b1;
                mem_we_o    = s_we;
                mem_addr_o  = {s_pa[31:2], 2'b00};
                mem_wdata_o = s_wdata;
                mem_wstrb_o = s_we ? s_wstrb : 4'b0000;
                mem_len_o   = 3'd0;
            end
            DC_AMO_UC_RD_REQ: begin
                mem_req_o  = 1'b1;
                mem_we_o   = 1'b0;
                mem_addr_o = {s_pa[31:2], 2'b00};
                mem_len_o  = 3'd0;
            end
            DC_AMO_UC_WR_REQ: begin
                mem_req_o   = 1'b1;
                mem_we_o    = 1'b1;
                mem_addr_o  = {s_pa[31:2], 2'b00};
                mem_wdata_o = amo_new_val;
                mem_wstrb_o = 4'b1111;
                mem_len_o   = 3'd0;
            end
            default: ;
        endcase
    end

    // Fast 1-cycle hit response in DC_LOOKUP
    logic fast_hit_resp, fast_fault_resp, fast_sc_fail_resp;
    assign fast_fault_resp   = (state == DC_LOOKUP) && dtlb_hit_i && dtlb_fault_i;
    assign fast_sc_fail_resp = (state == DC_LOOKUP) && dtlb_hit_i && !dtlb_fault_i &&
                               s_is_amo && (s_amo_op == AMO_SC) && !sc_success;
    assign fast_hit_resp     = (state == DC_LOOKUP) && dtlb_hit_i && !dtlb_fault_i &&
                               cache_hit && !fast_sc_fail_resp;

    logic        slow_resp_valid;
    logic [31:0] slow_resp_rdata;
    logic        slow_resp_err;

    assign resp_valid_o      = fast_hit_resp || fast_fault_resp || fast_sc_fail_resp || slow_resp_valid;
    assign resp_fault_o      = fast_fault_resp;
    assign resp_access_err_o = slow_resp_err;
    assign resp_rdata_o      = fast_sc_fail_resp ? 32'd1 :
                               fast_hit_resp     ? ((s_is_amo && s_amo_op == AMO_SC) ? 32'd0 : data_q) :
                               slow_resp_rdata;

`ifdef SIMULATION
    assign sim_st_commit_o = (fast_hit_resp && s_we && !s_is_amo) ||
                             (state == DC_REFILL_FIN && s_we && !s_is_amo) ||
                             (state == DC_UC_WAIT && mem_rvalid_i && !mem_err_i && s_we);
    assign sim_st_pa_o     = fast_hit_resp ? dtlb_pa_i : s_pa;
    assign sim_st_wdata_o  = s_wdata;
`endif

    logic [1:0] wb_rd_phase;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state           <= DC_IDLE;
            valid_arr       <= '0;
            dirty_arr       <= '0;
            lr_valid        <= 1'b0;
            lr_addr         <= 30'd0;
            s_we            <= 1'b0;
            s_is_amo        <= 1'b0;
            s_amo_op        <= 5'd0;
            s_va            <= 32'd0;
            s_pa            <= 32'd0;
            s_wdata         <= 32'd0;
            s_wstrb         <= 4'd0;
            beat_cnt        <= 2'd0;
            wb_rd_phase     <= 2'd0;
            flush_idx       <= 8'd0;
            in_flush_wb     <= 1'b0;
            wb_base_pa      <= 32'd0;
            amo_old_val     <= 32'd0;
            amo_new_val     <= 32'd0;
            slow_resp_valid <= 1'b0;
            slow_resp_rdata <= 32'd0;
            slow_resp_err   <= 1'b0;
            flush_done_o    <= 1'b0;
            perf_hit_o      <= 1'b0;
            perf_miss_o     <= 1'b0;
        end else begin
            slow_resp_valid <= 1'b0;
            slow_resp_err   <= 1'b0;
            flush_done_o    <= 1'b0;
            perf_hit_o      <= 1'b0;
            perf_miss_o     <= 1'b0;

            if (lr_clear_i) lr_valid <= 1'b0;

            case (state)
                DC_IDLE: begin
                    in_flush_wb <= 1'b0;
                    if (flush_dirty_i) begin
                        flush_idx <= 8'd0;
                        state     <= DC_FLUSH_SCAN;
                    end else if (req_valid_i) begin
                        s_we     <= req_we_i;
                        s_is_amo <= req_is_amo_i;
                        s_amo_op <= req_amo_op_i;
                        s_va     <= req_va_i;
                        s_wdata  <= req_wdata_i;
                        s_wstrb  <= req_wstrb_i;
                        state    <= DC_LOOKUP;
                    end
                end

                DC_LOOKUP: begin
                    if (dtlb_hit_i) begin
                        if (dtlb_fault_i) begin
                            state <= DC_IDLE;
                        end else if (s_is_amo && s_amo_op == AMO_SC && !sc_success) begin
                            // Failed SC.W returns 1 immediately without touching memory
                            lr_valid <= 1'b0;
                            if (req_valid_i) begin
                                s_we     <= req_we_i;
                                s_is_amo <= req_is_amo_i;
                                s_amo_op <= req_amo_op_i;
                                s_va     <= req_va_i;
                                s_wdata  <= req_wdata_i;
                                s_wstrb  <= req_wstrb_i;
                                state    <= DC_LOOKUP;
                            end else begin
                                state    <= DC_IDLE;
                            end
                        end else if (cache_hit) begin
                            perf_hit_o <= 1'b1;
                            if (s_is_amo) begin
                                if (s_amo_op == AMO_LR) begin
                                    lr_valid <= 1'b1;
                                    lr_addr  <= dtlb_pa_i[31:2];
                                end else if (s_amo_op == AMO_SC) begin
                                    lr_valid           <= 1'b0;
                                    dirty_arr[cur_set] <= 1'b1;
                                end else begin
                                    if (lr_addr == dtlb_pa_i[31:2]) lr_valid <= 1'b0;
                                    dirty_arr[cur_set] <= 1'b1;
                                end
                            end else if (s_we) begin
                                if (lr_addr == dtlb_pa_i[31:2]) lr_valid <= 1'b0;
                                dirty_arr[cur_set] <= 1'b1;
                            end
                            // Accept back-to-back LSU request cleanly on 1-cycle hit!
                            if (req_valid_i) begin
                                s_we     <= req_we_i;
                                s_is_amo <= req_is_amo_i;
                                s_amo_op <= req_amo_op_i;
                                s_va     <= req_va_i;
                                s_wdata  <= req_wdata_i;
                                s_wstrb  <= req_wstrb_i;
                                state    <= DC_LOOKUP;
                            end else begin
                                state    <= DC_IDLE;
                            end
                        end else begin
                            perf_miss_o <= 1'b1;
                            s_pa        <= dtlb_pa_i;
                            if (!cacheable) begin
                                if (s_is_amo) begin
                                    if (s_amo_op == AMO_LR) begin
                                        lr_valid <= 1'b1;
                                        lr_addr  <= dtlb_pa_i[31:2];
                                        s_we     <= 1'b0;
                                        state    <= DC_UC_REQ;
                                    end else if (s_amo_op == AMO_SC) begin
                                        lr_valid <= 1'b0;
                                        s_we     <= 1'b1;
                                        s_wstrb  <= 4'b1111;
                                        state    <= DC_UC_REQ;
                                    end else begin
                                        if (lr_addr == dtlb_pa_i[31:2]) lr_valid <= 1'b0;
                                        state <= DC_AMO_UC_RD_REQ;
                                    end
                                end else begin
                                    if (s_we && lr_addr == dtlb_pa_i[31:2]) lr_valid <= 1'b0;
                                    state <= DC_UC_REQ;
                                end
                            end else if (valid_arr[cur_set] && dirty_arr[cur_set]) begin
                                // Evict dirty victim line first!
                                wb_base_pa  <= decode_ctag_pa(tag_q, {cur_set, 4'b0000});
                                beat_cnt    <= 2'd0;
                                wb_rd_phase <= 2'd0;
                                in_flush_wb <= 1'b0;
                                state       <= DC_WB_READ;
                            end else begin
                                beat_cnt <= 2'd0;
                                state    <= DC_REFILL_REQ;
                            end
                        end
                    end
                end

                // Read 4 words from BSRAM into wb_buf before writing out to memory bus
                DC_WB_READ: begin
                    if (wb_rd_phase == 2'd0) begin
                        // First beat address was presented on this cycle; data arrives next cycle
                        wb_rd_phase <= 2'd1;
                        beat_cnt    <= 2'd1;
                    end else begin
                        wb_buf[beat_cnt - 2'd1] <= data_q;
                        if (beat_cnt == 2'd0) begin
                            // Just captured word 3 (beat_cnt wrapped 3->0)
                            beat_cnt <= 2'd0;
                            state    <= DC_WB_REQ;
                        end else begin
                            beat_cnt <= beat_cnt + 2'd1;
                        end
                    end
                end

                DC_WB_REQ: begin
                    if (mem_gnt_i) state <= DC_WB_WAIT;
                end

                DC_WB_WAIT: begin
                    if (mem_rvalid_i) begin
                        if (beat_cnt == 2'd3) begin
                            if (in_flush_wb) begin
                                dirty_arr[flush_idx] <= 1'b0;
                                if (flush_idx == 8'hFF) begin
                                    flush_done_o <= 1'b1;
                                    state        <= DC_IDLE;
                                end else begin
                                    flush_idx <= flush_idx + 8'd1;
                                    state     <= DC_FLUSH_SCAN;
                                end
                            end else begin
                                dirty_arr[cur_set] <= 1'b0;
                                beat_cnt           <= 2'd0;
                                state              <= DC_REFILL_REQ;
                            end
                        end else begin
                            beat_cnt <= beat_cnt + 2'd1;
                            state    <= DC_WB_REQ;
                        end
                    end
                end

                DC_REFILL_REQ: begin
                    if (mem_gnt_i) state <= DC_REFILL_WAIT;
                end

                DC_REFILL_WAIT: begin
                    if (mem_rvalid_i) begin
                        if (mem_err_i) begin
                            slow_resp_valid <= 1'b1;
                            slow_resp_err   <= 1'b1;
                            state           <= DC_IDLE;
                        end else begin
                            if (beat_cnt == s_va[3:2])
                                refill_hit_word <= mem_rdata_i;
                            if (beat_cnt == 2'd3) begin
                                valid_arr[cur_set] <= 1'b1;
                                dirty_arr[cur_set] <= 1'b0;
                                state              <= DC_REFILL_FIN;
                            end else begin
                                beat_cnt <= beat_cnt + 2'd1;
                            end
                        end
                    end
                end

                DC_REFILL_FIN: begin
                    slow_resp_valid <= 1'b1;
                    slow_resp_err   <= 1'b0;
                    if (s_is_amo) begin
                        if (s_amo_op == AMO_LR) begin
                            lr_valid        <= 1'b1;
                            lr_addr         <= s_pa[31:2];
                            slow_resp_rdata <= refill_hit_word;
                        end else if (s_amo_op == AMO_SC) begin
                            if (lr_valid && lr_addr == s_pa[31:2]) begin
                                dirty_arr[cur_set] <= 1'b1;
                                slow_resp_rdata    <= 32'd0;
                            end else begin
                                slow_resp_rdata    <= 32'd1;
                            end
                            lr_valid <= 1'b0;
                        end else begin
                            if (lr_addr == s_pa[31:2]) lr_valid <= 1'b0;
                            dirty_arr[cur_set] <= 1'b1;
                            slow_resp_rdata    <= refill_hit_word;
                        end
                    end else begin
                        if (s_we) begin
                            if (lr_addr == s_pa[31:2]) lr_valid <= 1'b0;
                            dirty_arr[cur_set] <= 1'b1;
                        end
                        slow_resp_rdata <= refill_hit_word;
                    end
                    state <= DC_IDLE;
                end

                DC_UC_REQ: begin
                    if (mem_gnt_i) state <= DC_UC_WAIT;
                end

                DC_UC_WAIT: begin
                    if (mem_rvalid_i) begin
                        slow_resp_valid <= 1'b1;
                        slow_resp_err   <= mem_err_i;
                        slow_resp_rdata <= (s_is_amo && s_amo_op == AMO_SC) ? 32'd0 : mem_rdata_i;
                        state           <= DC_IDLE;
                    end
                end

                DC_AMO_UC_RD_REQ: begin
                    if (mem_gnt_i) state <= DC_AMO_UC_RD_WAIT;
                end

                DC_AMO_UC_RD_WAIT: begin
                    if (mem_rvalid_i) begin
                        if (mem_err_i) begin
                            slow_resp_valid <= 1'b1;
                            slow_resp_err   <= 1'b1;
                            state           <= DC_IDLE;
                        end else begin
                            amo_old_val <= mem_rdata_i;
                            amo_new_val <= calc_amo(s_amo_op, mem_rdata_i, s_wdata);
                            state       <= DC_AMO_UC_WR_REQ;
                        end
                    end
                end

                DC_AMO_UC_WR_REQ: begin
                    if (mem_gnt_i) state <= DC_AMO_UC_WR_WAIT;
                end

                DC_AMO_UC_WR_WAIT: begin
                    if (mem_rvalid_i) begin
                        slow_resp_valid <= 1'b1;
                        slow_resp_err   <= mem_err_i;
                        slow_resp_rdata <= amo_old_val;
                        state           <= DC_IDLE;
                    end
                end

                DC_FLUSH_SCAN: begin
                    if (valid_arr[flush_idx] && dirty_arr[flush_idx]) begin
                        // tag_q reflects tag_mem[flush_idx] after 1 cycle; wait 1 beat via wb_rd_phase
                        if (wb_rd_phase == 2'd0) begin
                            wb_rd_phase <= 2'd1;
                        end else begin
                            wb_base_pa  <= decode_ctag_pa(tag_q, {flush_idx, 4'b0000});
                            beat_cnt    <= 2'd0;
                            wb_rd_phase <= 2'd0;
                            in_flush_wb <= 1'b1;
                            state       <= DC_WB_READ;
                        end
                    end else begin
                        wb_rd_phase <= 2'd0;
                        if (flush_idx == 8'hFF) begin
                            flush_done_o <= 1'b1;
                            state        <= DC_IDLE;
                        end else begin
                            flush_idx <= flush_idx + 8'd1;
                        end
                    end
                end

                default: state <= DC_IDLE;
            endcase
        end
    end
endmodule
