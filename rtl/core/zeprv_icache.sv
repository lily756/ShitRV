// ZEP-RV32 8 KB 2-Way Set-Associative VIPT 64-bit Wide Instruction Cache
// - Geometry: 128 sets x 2 ways x 32-byte line (8 words = 4 double-words) = 8 KB
// - Zero Virtual Aliasing: 4 KB/way (12-bit index+offset == Sv32 4 KB page!)
// - BSRAM Footprint: 4 BSRAM Data (way0 lo/hi + way1 lo/hi -> 64-bit fetch in 1 cycle!)
//                  + 1 BSRAM Tag (30-bit dual 15-bit prefix-encoded tags for 64 MB RAM!)
// - 1-cycle FENCE.I invalidation via compact 256-bit FF valid bitmaps
module zeprv_icache (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        fence_i_i,
    input  logic        flush_req_i,   // Abort in-flight fetch on branch/trap redirect

    // CPU Fetch Port (returns 64-bit aligned double-word at {va[31:3], 3'b000})
    input  logic        req_valid_i,
    input  logic [31:0] req_va_i,
    output logic        req_ready_o,
    output logic        resp_valid_o,
    output logic [63:0] resp_data_o,
    output logic        resp_fault_o,
    output logic        resp_access_err_o,

    // ITLB Interface (parallel VIPT lookup)
    output logic        itlb_req_o,
    output logic [31:0] itlb_va_o,
    input  logic        itlb_hit_i,
    input  logic [31:0] itlb_pa_i,
    input  logic        itlb_fault_i,

    // 32-bit Burst Memory Read Bus (8-word / 32B INCR refill, or 1-word uncached)
    output logic        mem_req_o,
    output logic [31:0] mem_addr_o,
    output logic [2:0]  mem_len_o,     // beats - 1 (7 = 8 words = 32B; 0 = 1 word)
    input  logic        mem_gnt_i,
    input  logic        mem_rvalid_i,
    input  logic [31:0] mem_rdata_i,
    input  logic        mem_err_i,

    // Performance counters
    output logic        perf_hit_o,
    output logic        perf_miss_o
);
    import zeprv_pkg::*;

    localparam int NUM_SETS = 128; // VA[11:5]

    // 4 BSRAM Data Arrays: 512 x 32-bit each (even/odd words for Way 0 & Way 1)
    (* ram_style = "block" *) logic [31:0] data_w0_lo [0:511];
    (* ram_style = "block" *) logic [31:0] data_w0_hi [0:511];
    (* ram_style = "block" *) logic [31:0] data_w1_lo [0:511];
    (* ram_style = "block" *) logic [31:0] data_w1_hi [0:511];

    // 1 BSRAM Tag Array: 128 x 30-bit ({tag_w1[14:0], tag_w0[14:0]})
    (* ram_style = "block" *) logic [29:0] tag_mem [0:NUM_SETS-1];

    // Fast 1-cycle reset/FENCE.I valid & LRU bitmaps (384 FFs total)
    logic [NUM_SETS-1:0] valid_w0;
    logic [NUM_SETS-1:0] valid_w1;
    logic [NUM_SETS-1:0] lru_arr;

    typedef enum logic [2:0] {
        IC_IDLE,
        IC_LOOKUP,
        IC_REFILL_REQ,
        IC_REFILL_WAIT,
        IC_UNCACHED_REQ,
        IC_UNCACHED_WAIT,
        IC_UNCACHED_HI_REQ,
        IC_UNCACHED_HI_WAIT
    } state_t;

    state_t      state;
    logic [31:0] saved_va;
    logic [31:0] saved_pa;
    logic        victim_way;
    logic [2:0]  refill_word; // 0..7
    logic [31:0] refill_lo_tmp;
    logic [63:0] uncached_buf;
    logic        req_aborted;

    // BSRAM Read pipeline registers
    logic [8:0]  rd_dw_addr;
    logic [6:0]  rd_set_addr;
    logic [31:0] w0_lo_q, w0_hi_q, w1_lo_q, w1_hi_q;
    logic [29:0] tag_q;

    logic        take_new_req;
    assign take_new_req = (state == IC_IDLE) || lookup_hit_fire;
    assign req_ready_o  = take_new_req && !fence_i_i && !flush_req_i;
    assign rd_dw_addr   = take_new_req ? req_va_i[11:3]  : saved_va[11:3];
    assign rd_set_addr  = take_new_req ? req_va_i[11:5]  : saved_va[11:5];

    // Write controls for refill
    logic        fill_we_w0_lo, fill_we_w0_hi, fill_we_w1_lo, fill_we_w1_hi;
    logic [8:0]  fill_dw_addr;
    logic        tag_we;
    logic [29:0] tag_wdata;

    assign fill_dw_addr  = {saved_va[11:5], refill_word[2:1]};
    assign fill_we_w0_lo = (state == IC_REFILL_WAIT) && mem_rvalid_i && !mem_err_i && !victim_way && !refill_word[0];
    assign fill_we_w0_hi = (state == IC_REFILL_WAIT) && mem_rvalid_i && !mem_err_i && !victim_way &&  refill_word[0];
    assign fill_we_w1_lo = (state == IC_REFILL_WAIT) && mem_rvalid_i && !mem_err_i &&  victim_way && !refill_word[0];
    assign fill_we_w1_hi = (state == IC_REFILL_WAIT) && mem_rvalid_i && !mem_err_i &&  victim_way &&  refill_word[0];

    always_ff @(posedge clk) begin
        if (fill_we_w0_lo) data_w0_lo[fill_dw_addr] <= mem_rdata_i;
        if (fill_we_w0_hi) data_w0_hi[fill_dw_addr] <= mem_rdata_i;
        if (fill_we_w1_lo) data_w1_lo[fill_dw_addr] <= mem_rdata_i;
        if (fill_we_w1_hi) data_w1_hi[fill_dw_addr] <= mem_rdata_i;
        if (tag_we)        tag_mem[saved_va[11:5]]  <= tag_wdata;

        w0_lo_q <= data_w0_lo[rd_dw_addr];
        w0_hi_q <= data_w0_hi[rd_dw_addr];
        w1_lo_q <= data_w1_lo[rd_dw_addr];
        w1_hi_q <= data_w1_hi[rd_dw_addr];
        tag_q   <= tag_mem[rd_set_addr];
    end

    // Tag compare in IC_LOOKUP
    logic [14:0] pa_tag;
    logic        hit_w0, hit_w1, cache_hit;
    logic [6:0]  cur_set;
    assign cur_set   = saved_va[11:5];
    assign pa_tag    = encode_ctag(itlb_pa_i);
    assign hit_w0    = valid_w0[cur_set] && (tag_q[14:0]  == pa_tag);
    assign hit_w1    = valid_w1[cur_set] && (tag_q[29:15] == pa_tag);
    assign cache_hit = is_cacheable_pa(itlb_pa_i) && (hit_w0 || hit_w1);

    // ITLB request active during IC_LOOKUP
    assign itlb_req_o = (state == IC_LOOKUP) && !flush_req_i;
    assign itlb_va_o  = saved_va;

    // Memory bus request
    always_comb begin
        mem_req_o  = 1'b0;
        mem_addr_o = 32'd0;
        mem_len_o  = 3'd0;
        case (state)
            IC_REFILL_REQ: begin
                mem_req_o  = 1'b1;
                mem_addr_o = {saved_pa[31:5], 5'b00000}; // 32B aligned burst
                mem_len_o  = 3'd7;                       // 8 words
            end
            IC_UNCACHED_REQ: begin
                mem_req_o  = 1'b1;
                mem_addr_o = {saved_pa[31:3], 3'b000};
                mem_len_o  = 3'd0;
            end
            IC_UNCACHED_HI_REQ: begin
                mem_req_o  = 1'b1;
                mem_addr_o = {saved_pa[31:3], 3'b100};
                mem_len_o  = 3'd0;
            end
            default: ;
        endcase
    end

    // Combinational hit response in IC_LOOKUP (1-cycle total latency!)
    logic lookup_hit_fire;
    logic lookup_fault_fire;
    assign lookup_hit_fire   = (state == IC_LOOKUP) && !flush_req_i && itlb_hit_i && !itlb_fault_i && cache_hit;
    assign lookup_fault_fire = (state == IC_LOOKUP) && !flush_req_i && itlb_hit_i &&  itlb_fault_i;

    logic        refill_resp_valid;
    logic [63:0] refill_resp_data;
    logic        refill_resp_err;

    assign resp_valid_o      = lookup_hit_fire || lookup_fault_fire || refill_resp_valid;
    assign resp_fault_o      = lookup_fault_fire;
    assign resp_access_err_o = refill_resp_err;
    assign resp_data_o       = lookup_hit_fire
                               ? (hit_w0 ? {w0_hi_q, w0_lo_q} : {w1_hi_q, w1_lo_q})
                               : refill_resp_data;

    assign tag_we    = (state == IC_REFILL_WAIT) && mem_rvalid_i && !mem_err_i && (refill_word == 3'd7);
    assign tag_wdata = victim_way ? {encode_ctag(saved_pa), tag_q[14:0]}
                                  : {tag_q[29:15], encode_ctag(saved_pa)};

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state             <= IC_IDLE;
            valid_w0          <= '0;
            valid_w1          <= '0;
            lru_arr           <= '0;
            saved_va          <= 32'd0;
            saved_pa          <= 32'd0;
            victim_way        <= 1'b0;
            refill_word       <= 3'd0;
            refill_lo_tmp     <= 32'd0;
            uncached_buf      <= 64'd0;
            req_aborted       <= 1'b0;
            refill_resp_valid <= 1'b0;
            refill_resp_data  <= 64'd0;
            refill_resp_err   <= 1'b0;
            perf_hit_o        <= 1'b0;
            perf_miss_o       <= 1'b0;
        end else begin
            refill_resp_valid <= 1'b0;
            refill_resp_err   <= 1'b0;
            perf_hit_o        <= 1'b0;
            perf_miss_o       <= 1'b0;

            if (fence_i_i) begin
                valid_w0 <= '0;
                valid_w1 <= '0;
            end

            case (state)
                IC_IDLE: begin
                    req_aborted <= 1'b0;
                    if (req_valid_i && !flush_req_i && !fence_i_i) begin
                        saved_va <= req_va_i;
                        state    <= IC_LOOKUP;
                    end
                end

                IC_LOOKUP: begin
                    if (flush_req_i) begin
                        state <= IC_IDLE;
                    end else if (itlb_hit_i) begin
                        if (itlb_fault_i) begin
                            state <= IC_IDLE;
                        end else if (cache_hit) begin
                            perf_hit_o       <= 1'b1;
                            lru_arr[cur_set] <= hit_w0 ? 1'b1 : 1'b0;
                            // Back-to-back streaming fetch!
                            if (req_valid_i && !fence_i_i) begin
                                saved_va <= req_va_i;
                                state    <= IC_LOOKUP;
                            end else begin
                                state <= IC_IDLE;
                            end
                        end else begin
                            perf_miss_o <= 1'b1;
                            saved_pa    <= itlb_pa_i;
                            req_aborted <= 1'b0;
                            if (is_cacheable_pa(itlb_pa_i)) begin
                                // Prefer invalid way first, else LRU
                                if (!valid_w0[cur_set])      victim_way <= 1'b0;
                                else if (!valid_w1[cur_set]) victim_way <= 1'b1;
                                else                         victim_way <= lru_arr[cur_set];
                                refill_word <= 3'd0;
                                state       <= IC_REFILL_REQ;
                            end else begin
                                state <= IC_UNCACHED_REQ;
                            end
                        end
                    end
                end

                IC_REFILL_REQ: begin
                    if (flush_req_i && !mem_gnt_i) begin
                        state <= IC_IDLE;
                    end else begin
                        if (flush_req_i) req_aborted <= 1'b1;
                        if (mem_gnt_i)   state       <= IC_REFILL_WAIT;
                    end
                end

                IC_REFILL_WAIT: begin
                    if (flush_req_i) req_aborted <= 1'b1;
                    if (mem_rvalid_i) begin
                        if (mem_err_i) begin
                            if (!req_aborted && !flush_req_i) begin
                                refill_resp_valid <= 1'b1;
                                refill_resp_err   <= 1'b1;
                            end
                            state <= IC_IDLE;
                        end else begin
                            // Capture requested double-word as it streams through!
                            if (refill_word[2:1] == saved_va[4:3]) begin
                                if (!refill_word[0]) refill_lo_tmp <= mem_rdata_i;
                                else                 refill_resp_data <= {mem_rdata_i, refill_lo_tmp};
                            end
                            if (refill_word == 3'd7) begin
                                if (!victim_way) valid_w0[cur_set] <= 1'b1;
                                else             valid_w1[cur_set] <= 1'b1;
                                lru_arr[cur_set] <= ~victim_way;
                                if (!req_aborted && !flush_req_i) begin
                                    refill_resp_valid <= 1'b1;
                                    refill_resp_err   <= 1'b0;
                                end
                                state <= IC_IDLE;
                            end else begin
                                refill_word <= refill_word + 3'd1;
                            end
                        end
                    end
                end

                IC_UNCACHED_REQ: begin
                    if (flush_req_i && !mem_gnt_i) begin
                        state <= IC_IDLE;
                    end else begin
                        if (flush_req_i) req_aborted <= 1'b1;
                        if (mem_gnt_i)   state       <= IC_UNCACHED_WAIT;
                    end
                end

                IC_UNCACHED_WAIT: begin
                    if (flush_req_i) req_aborted <= 1'b1;
                    if (mem_rvalid_i) begin
                        if (mem_err_i) begin
                            if (!req_aborted && !flush_req_i) begin
                                refill_resp_valid <= 1'b1;
                                refill_resp_err   <= 1'b1;
                            end
                            state <= IC_IDLE;
                        end else begin
                            uncached_buf[31:0] <= mem_rdata_i;
                            state              <= IC_UNCACHED_HI_REQ;
                        end
                    end
                end

                IC_UNCACHED_HI_REQ: begin
                    if (flush_req_i && !mem_gnt_i) begin
                        state <= IC_IDLE;
                    end else begin
                        if (flush_req_i) req_aborted <= 1'b1;
                        if (mem_gnt_i)   state       <= IC_UNCACHED_HI_WAIT;
                    end
                end

                IC_UNCACHED_HI_WAIT: begin
                    if (flush_req_i) req_aborted <= 1'b1;
                    if (mem_rvalid_i) begin
                        if (!req_aborted && !flush_req_i) begin
                            refill_resp_valid <= 1'b1;
                            refill_resp_err   <= mem_err_i;
                            refill_resp_data  <= {mem_rdata_i, uncached_buf[31:0]};
                        end
                        state <= IC_IDLE;
                    end
                end

                default: state <= IC_IDLE;
            endcase
        end
    end
endmodule
