// ZEP-RV32 4 KB 1-Way VIPT Instruction Cache (Ultra-Compact ~125 LUT4 + 3 BSRAM!)
// - Geometry: 128 sets x 1 way x 32-byte line (8 words) = 4 KB
// - ZERO Virtual Aliasing: 128 x 32B = 4,096 B == Sv32 4 KB page!
// - 2 BSRAM Data (1024 x 32-bit) + 1 BSRAM Tag (128 x 16-bit: {valid, tag[14:0]}) = 3 BSRAM!
// - 1-cycle pipelined hit latency (back-to-back 1 word/cycle)!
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
    input  logic        itlb_hit_i,
    input  logic [31:0] itlb_pa_i,
    input  logic [14:0] itlb_pa_tag_i,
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

    localparam int NUM_SETS = 128; // VA[11:5]

    // 2 BSRAM Data (1024 x 32-bit) + 1 BSRAM Tag (128 x 16-bit: {valid, tag[14:0]})
    (* ram_style = "block" *) logic [31:0] data_mem [0:1023];
    (* ram_style = "block" *) logic [15:0] tag_mem  [0:NUM_SETS-1];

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
    logic [19:0] saved_pa_hi;
    logic [2:0]  refill_word;
    logic        req_aborted;

    wire [31:0] saved_pa     = {saved_pa_hi, saved_va[11:0]};
    wire [14:0] saved_pa_tag = encode_ctag(saved_pa);
    wire [6:0]  cur_set      = saved_va[11:5];

    logic [31:0] data_q;
    logic [15:0] tag_q;

    wire cache_hit         = itlb_cacheable_i && tag_q[15] && (tag_q[14:0] == itlb_pa_tag_i);
    wire lookup_hit_fire   = (state == IC_LOOKUP) && !flush_req_i && itlb_hit_i && !itlb_fault_i && cache_hit;
    wire lookup_fault_fire = (state == IC_LOOKUP) && !flush_req_i && itlb_hit_i &&  itlb_fault_i;
    wire take_new_req      = (state == IC_IDLE) || lookup_hit_fire;

    assign req_ready_o = take_new_req && !fence_i_i && !flush_req_i;

    wire [9:0]  rd_waddr   = take_new_req ? req_va_i[11:2] : saved_va[11:2];
    wire [6:0]  rd_set     = take_new_req ? req_va_i[11:5] : cur_set;
    wire        fill_we    = (state == IC_REFILL_WAIT) && mem_rvalid_i && !mem_err_i;
    wire        tag_we     = (state == IC_FLUSH) || (fill_we && (refill_word == 3'd7));
    wire [6:0]  tag_waddr  = (state == IC_FLUSH) ? flush_idx : cur_set;
    wire [15:0] tag_wdata  = (state == IC_FLUSH) ? 16'd0 : {1'b1, saved_pa_tag};

    always_ff @(posedge clk) begin
        if (fill_we) data_mem[{cur_set, refill_word}] <= mem_rdata_i;
        if (tag_we)  tag_mem[tag_waddr]               <= tag_wdata;
        data_q <= data_mem[rd_waddr];
        tag_q  <= tag_mem[rd_set];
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

    assign resp_valid_o      = lookup_hit_fire || lookup_fault_fire || refill_resp_valid;
    assign resp_fault_o      = lookup_fault_fire;
    assign resp_access_err_o = refill_resp_err;
    assign resp_data_o       = {32'd0, lookup_hit_fire ? data_q : refill_resp_word};

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state <= IC_FLUSH; flush_idx <= 7'd0;
            saved_va <= 32'd0; saved_pa_hi <= 20'd0;
            refill_word <= 3'd0; req_aborted <= 1'b0;
            refill_resp_valid <= 1'b0; refill_resp_word <= 32'd0; refill_resp_err <= 1'b0;
            perf_hit_o <= 1'b0; perf_miss_o <= 1'b0;
        end else begin
            refill_resp_valid <= 1'b0;
            refill_resp_err   <= 1'b0;
            perf_hit_o        <= 1'b0;
            perf_miss_o       <= 1'b0;

            case (state)
                IC_FLUSH: begin
                    if (flush_idx == 7'd127) begin flush_idx <= 7'd0; state <= IC_IDLE; end
                    else                     flush_idx <= flush_idx + 7'd1;
                end

                IC_IDLE: begin
                    req_aborted <= 1'b0;
                    if (fence_i_i) begin flush_idx <= 7'd0; state <= IC_FLUSH; end
                    else if (req_valid_i && !flush_req_i) begin saved_va <= req_va_i; state <= IC_LOOKUP; end
                end

                IC_LOOKUP: begin
                    if (fence_i_i) begin flush_idx <= 7'd0; state <= IC_FLUSH; end
                    else if (flush_req_i) state <= IC_IDLE;
                    else if (itlb_hit_i) begin
                        if (itlb_fault_i) begin
                            state <= IC_IDLE;
                        end else if (cache_hit) begin
                            perf_hit_o <= 1'b1;
                            if (req_valid_i) begin saved_va <= req_va_i; state <= IC_LOOKUP; end
                            else             state <= IC_IDLE;
                        end else begin
                            perf_miss_o  <= 1'b1;
                            saved_pa_hi  <= itlb_pa_i[31:12];
                            refill_word  <= 3'd0;
                            req_aborted  <= 1'b0;
                            state        <= itlb_cacheable_i ? IC_REFILL_REQ : IC_UNCACHED_REQ;
                        end
                    end
                end

                IC_REFILL_REQ: begin
                    if (flush_req_i || fence_i_i) req_aborted <= 1'b1;
                    if (mem_gnt_i) state <= IC_REFILL_WAIT;
                    else if (flush_req_i || fence_i_i) state <= fence_i_i ? IC_FLUSH : IC_IDLE;
                end

                IC_REFILL_WAIT: begin
                    if (flush_req_i || fence_i_i) req_aborted <= 1'b1;
                    if (mem_rvalid_i) begin
                        if (mem_err_i) begin
                            if (!req_aborted && !flush_req_i && !fence_i_i) begin
                                refill_resp_valid <= 1'b1; refill_resp_err <= 1'b1;
                            end
                            state <= fence_i_i ? IC_FLUSH : IC_IDLE;
                        end else begin
                            if (refill_word == saved_va[4:2]) refill_resp_word <= mem_rdata_i;
                            if (refill_word == 3'd7) begin
                                if (!req_aborted && !flush_req_i && !fence_i_i)
                                    refill_resp_valid <= 1'b1;
                                state <= fence_i_i ? IC_FLUSH : IC_IDLE;
                            end else begin
                                refill_word <= refill_word + 3'd1;
                            end
                        end
                    end
                end

                IC_UNCACHED_REQ: begin
                    if (flush_req_i || fence_i_i) req_aborted <= 1'b1;
                    if (mem_gnt_i) state <= IC_UNCACHED_WAIT;
                    else if (flush_req_i || fence_i_i) state <= fence_i_i ? IC_FLUSH : IC_IDLE;
                end

                IC_UNCACHED_WAIT: begin
                    if (flush_req_i || fence_i_i) req_aborted <= 1'b1;
                    if (mem_rvalid_i) begin
                        if (!req_aborted && !flush_req_i && !fence_i_i) begin
                            refill_resp_valid <= 1'b1;
                            refill_resp_word  <= mem_rdata_i;
                            refill_resp_err   <= mem_err_i;
                        end
                        state <= fence_i_i ? IC_FLUSH : IC_IDLE;
                    end
                end

                default: state <= IC_IDLE;
            endcase
        end
    end
endmodule
