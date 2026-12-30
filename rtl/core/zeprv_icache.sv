// ZEP-RV32 8 KB 2-Way VIPT Alias-Free Instruction Cache (5 BSRAM: 4 Data + 1 Tag!)
// - Geometry: 128 sets x 2 ways x 32-byte line (8 words) = 8 KB (4 KB/way == exact Sv32 page!)
// - NATURALLY ZERO Sv32 Virtual Aliasing (index = va[11:5], zero pa[12] relookup!)
// - 4 BSRAM Data (2 ways x 1024x32) + 1 BSRAM Tag (128x29 SDPX9B) -> frees 4 BSRAMs!
// - 1-cycle pipelined back-to-back hit latency + strict AMBA AXI4 ARVALID hold!
module zeprv_icache #(
    parameter bit WIDE_64 = 1'b0
) (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        fence_i_i,
    input  logic        flush_req_i,

    input  logic        req_valid_i,
    input  logic [31:0] req_va_i,
    output logic        req_ready_o,
    output logic        resp_valid_o,
    output logic [63:0] resp_data_o,
    output logic        resp_fault_o,
    output logic        resp_access_err_o,

    output logic        itlb_lookup_en_o,
    output logic [31:0] itlb_lookup_va_o,
    output logic        itlb_req_o,
    output logic [31:0] itlb_va_o,
    input  logic        itlb_comb_pa12_i,
    input  logic        itlb_hit_i,
    input  logic [31:0] itlb_pa_i,
    input  logic [12:0] itlb_pa_tag_i,
    input  logic        itlb_cacheable_i,
    input  logic        itlb_fault_i,

    output logic        mem_req_o,
    output logic [31:0] mem_addr_o,
    output logic [2:0]  mem_len_o,
    input  logic        mem_gnt_i,
    input  logic        mem_rvalid_i,
    input  logic [31:0] mem_rdata_i,
    input  logic        mem_err_i,

    output logic        perf_hit_o,
    output logic        perf_miss_o
);
    import zeprv_pkg::*;

    localparam int NUM_SETS = 128; // va[11:5] -> 4 KB/way == exact Sv32 page!

    // 4 BSRAM Data (2 ways x 1024 x 32-bit) + 1 BSRAM Tag (128 x 29-bit -> 1x SDPX9B!)
    logic [31:0] data_w0 [0:1023] /* synthesis syn_ramstyle = "block_ram" */;
    logic [31:0] data_w1 [0:1023] /* synthesis syn_ramstyle = "block_ram" */;
    logic [28:0] tag_mem [0:NUM_SETS-1] /* synthesis syn_ramstyle = "block_ram" */;

    typedef enum logic [2:0] {
        IC_FLUSH,
        IC_IDLE,
        IC_LOOKUP,
        IC_REFILL_REQ,
        IC_REFILL_WAIT,
        IC_UNCACHED_REQ,
        IC_UNCACHED_WAIT
    } state_t;

    state_t      state;
    logic [6:0]  flush_idx;
    logic [31:0] saved_va;
    logic        vic_way_r;     // Selected victim way for refill
    logic [28:0] saved_tag_r;   // Preserves surviving way on refill tag update
    logic [2:0]  refill_word;
    logic        req_aborted;
    logic        fence_pend_r;

    wire [31:0] saved_pa     = {itlb_pa_i[31:12], saved_va[11:0]};
    wire [12:0] saved_pa_tag = itlb_pa_tag_i;
    wire [6:0]  cur_set      = saved_va[11:5];

    logic [31:0] data0_q, data1_q;
    logic [28:0] tag_q;

    wire hit0              = tag_q[13] && (tag_q[12:0]  == itlb_pa_tag_i);
    wire hit1              = tag_q[27] && (tag_q[26:14] == itlb_pa_tag_i);
    wire cache_hit         = itlb_cacheable_i && (hit0 || hit1);
    wire lookup_hit_fire   = (state == IC_LOOKUP) && !flush_req_i && itlb_hit_i && !itlb_fault_i && cache_hit;
    wire lookup_fault_fire = (state == IC_LOOKUP) && !flush_req_i && itlb_hit_i &&  itlb_fault_i;
    wire take_new_req      = (state == IC_IDLE) || lookup_hit_fire;

    assign req_ready_o = take_new_req && !fence_i_i && !flush_req_i;

    wire [6:0] rd_set   = take_new_req ? req_va_i[11:5] : saved_va[11:5];
    wire [9:0] rd_waddr = take_new_req ? req_va_i[11:2] : saved_va[11:2];

    wire        fill_we   = (state == IC_REFILL_WAIT) && mem_rvalid_i && !mem_err_i;
    wire        tag_we    = (state == IC_FLUSH) || (fill_we && (refill_word == 3'd7));
    wire [6:0]  tag_waddr = (state == IC_FLUSH) ? flush_idx : cur_set;
    wire [28:0] tag_wdata = (state == IC_FLUSH) ? 29'd0 :
                            (vic_way_r ? {1'b0, 1'b1, saved_pa_tag, saved_tag_r[13:0]}
                                       : {1'b1, saved_tag_r[27:14], 1'b1, saved_pa_tag});

    always_ff @(posedge clk) begin
        if (fill_we && !vic_way_r) data_w0[{cur_set, refill_word}] <= mem_rdata_i;
        if (fill_we &&  vic_way_r) data_w1[{cur_set, refill_word}] <= mem_rdata_i;
        if (tag_we)                tag_mem[tag_waddr]              <= tag_wdata;
        data0_q <= data_w0[rd_waddr];
        data1_q <= data_w1[rd_waddr];
        tag_q   <= tag_mem[rd_set];
    end

    assign itlb_lookup_en_o = take_new_req && req_valid_i && !fence_i_i && !flush_req_i;
    assign itlb_lookup_va_o = req_va_i;
    assign itlb_req_o       = (state == IC_LOOKUP) && !flush_req_i;
    assign itlb_va_o        = saved_va;

    assign mem_req_o  = (state == IC_REFILL_REQ) || (state == IC_UNCACHED_REQ);
    assign mem_len_o  = (state == IC_REFILL_REQ) ? 3'd7 : 3'd0;
    assign mem_addr_o = (state == IC_REFILL_REQ) ? {saved_pa[31:5], 5'b00000} : {saved_pa[31:2], 2'b00};

    logic        refill_resp_valid, refill_resp_err;
    logic [31:0] refill_resp_word;

    wire [31:0] hit_word     = hit1 ? data1_q : data0_q;
    assign resp_valid_o      = lookup_hit_fire || lookup_fault_fire || refill_resp_valid;
    assign resp_fault_o      = lookup_fault_fire;
    assign resp_access_err_o = refill_resp_err;
    assign resp_data_o       = {32'd0, lookup_hit_fire ? hit_word : refill_resp_word};

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state <= IC_FLUSH; flush_idx <= 7'd0;
            saved_va <= 32'd0;
            vic_way_r <= 1'b0; saved_tag_r <= 29'd0;
            refill_word <= 3'd0; req_aborted <= 1'b0; fence_pend_r <= 1'b0;
            refill_resp_valid <= 1'b0; refill_resp_word <= 32'd0; refill_resp_err <= 1'b0;
            perf_hit_o <= 1'b0; perf_miss_o <= 1'b0;
        end else begin
            refill_resp_valid <= 1'b0;
            refill_resp_err   <= 1'b0;
            perf_hit_o        <= 1'b0;
            perf_miss_o       <= 1'b0;
            if (fence_i_i && (state == IC_REFILL_REQ || state == IC_REFILL_WAIT ||
                              state == IC_UNCACHED_REQ || state == IC_UNCACHED_WAIT))
                fence_pend_r <= 1'b1;

            case (state)
                IC_FLUSH: begin
                    fence_pend_r <= 1'b0;
                    if (flush_idx == 7'd127) begin flush_idx <= 7'd0; state <= IC_IDLE; end
                    else                     flush_idx <= flush_idx + 7'd1;
                end

                IC_IDLE: begin
                    req_aborted <= 1'b0;
                    if (fence_i_i) begin flush_idx <= 7'd0; state <= IC_FLUSH; end
                    else if (req_valid_i && !flush_req_i) begin
                        saved_va <= req_va_i;
                        state    <= IC_LOOKUP;
                    end
                end

                IC_LOOKUP: begin
                    if (fence_i_i) begin flush_idx <= 7'd0; state <= IC_FLUSH; end
                    else if (flush_req_i) state <= IC_IDLE;
                    else if (itlb_hit_i) begin
                        if (itlb_fault_i) begin
                            state <= IC_IDLE;
                        end else if (cache_hit) begin
                            perf_hit_o <= 1'b1;
                            if (req_valid_i) begin
                                saved_va <= req_va_i;
                                state    <= IC_LOOKUP;
                            end else begin
                                state <= IC_IDLE;
                            end
                        end else begin
                            perf_miss_o <= 1'b1;
                            saved_tag_r <= tag_q;
                            vic_way_r   <= !tag_q[13] ? 1'b0 : (!tag_q[27] ? 1'b1 : tag_q[28]);
                            refill_word <= 3'd0;
                            req_aborted <= 1'b0;
                            state       <= itlb_cacheable_i ? IC_REFILL_REQ : IC_UNCACHED_REQ;
                        end
                    end
                end

                IC_REFILL_REQ: begin
                    if (flush_req_i || fence_i_i) req_aborted <= 1'b1;
                    if (mem_gnt_i) state <= IC_REFILL_WAIT;
                end

                IC_REFILL_WAIT: begin
                    if (flush_req_i || fence_i_i) req_aborted <= 1'b1;
                    if (mem_rvalid_i) begin
                        if (mem_err_i) begin
                            if (!req_aborted && !flush_req_i && !fence_i_i && !fence_pend_r) begin
                                refill_resp_valid <= 1'b1; refill_resp_err <= 1'b1;
                            end
                            state <= (fence_i_i || fence_pend_r) ? IC_FLUSH : IC_IDLE;
                        end else begin
                            if (refill_word == saved_va[4:2]) refill_resp_word <= mem_rdata_i;
                            if (refill_word == 3'd7) begin
                                if (!req_aborted && !flush_req_i && !fence_i_i && !fence_pend_r)
                                    refill_resp_valid <= 1'b1;
                                state <= (fence_i_i || fence_pend_r) ? IC_FLUSH : IC_IDLE;
                            end else begin
                                refill_word <= refill_word + 3'd1;
                            end
                        end
                    end
                end

                IC_UNCACHED_REQ: begin
                    if (flush_req_i || fence_i_i) req_aborted <= 1'b1;
                    if (mem_gnt_i) state <= IC_UNCACHED_WAIT;
                end

                IC_UNCACHED_WAIT: begin
                    if (flush_req_i || fence_i_i) req_aborted <= 1'b1;
                    if (mem_rvalid_i) begin
                        if (!req_aborted && !flush_req_i && !fence_i_i && !fence_pend_r) begin
                            refill_resp_valid <= 1'b1;
                            refill_resp_word  <= mem_rdata_i;
                            refill_resp_err   <= mem_err_i;
                        end
                        state <= (fence_i_i || fence_pend_r) ? IC_FLUSH : IC_IDLE;
                    end
                end

                default: state <= IC_IDLE;
            endcase
        end
    end
endmodule
