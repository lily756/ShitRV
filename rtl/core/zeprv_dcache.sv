// ZEP-RV32 8 KB 2-Way VIPT Write-Back + Write-Allocate Data Cache (5 BSRAM: 4 Data + 1 Tag!)
// - Geometry: 128 sets x 2 ways x 32-byte line (8 words) = 8 KB (4 KB/way == Sv32 page -> ZERO alias!)
// - Packs Way 0 + Way 1 bytes into 4x 1024x16-bit SDPB BSRAMs -> reads BOTH ways in 1 cycle!
// - Packs 2-Way Tag+Valid+Dirty+PLRU (35 bits) into ONE 128x36-bit SDPX9B BSRAM!
// - 1-Cycle Hit Latency (0 stall cycles on Load/Store hit in MEM0)!
// - Hardware Address-Window Coherence:
//     * 0x8000_0000..0x8079_FFFF (7.625 MB Main RAM) = Full Write-Back + Write-Allocate
//     * 0x807A_0000..0x807F_FFFF (384 KB Dual-FB0/FB1) = Non-Cacheable / Write-Through (0 stale pixels!)
//     * 0x2000_0000..0x203F_FFFF (Flash .rodata)       = Read-Only Cacheable
// - Coherent WB-aware PTW: checks D-Cache FIRST before PSRAM -> 100% coherent with dirty Sv32 PTEs!
// - Local standalone AMO ALU driven solely by FFs -> severs the -7.25 ns cross-module critical path!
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

    // Legacy ALU ports tied idle (AMO ALU is now local FF-to-FF to sever -7.25 ns timing path!)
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
    input  logic [12:0] dtlb_pa_tag_i,
    input  logic        dtlb_trans_en_i,
    input  logic        dtlb_m1_i,
    input  logic [12:0] dtlb_tag0_i,
    input  logic [12:0] dtlb_tag1_i,
    input  logic        dtlb_cacheable_i,
    input  logic        dtlb_is_wb_ram_i,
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

    localparam int NUM_SETS = 128; // va[11:5]

    // 4x 1024x16-bit SDPB BSRAMs: [7:0]=Way 0 byte, [15:8]=Way 1 byte (reads BOTH ways in 1 cycle!)
    // Direct Gowin SDPB primitive under synthesis guarantees EXACTLY 4 BSRAMs (native ADA[1:0] byte-enables)
    // instead of GowinSynthesis splitting 1024x16 into 8x 1024x8 BSRAMs!
`ifdef SIMULATION
    logic [15:0] data_b0 [0:1023];
    logic [15:0] data_b1 [0:1023];
    logic [15:0] data_b2 [0:1023];
    logic [15:0] data_b3 [0:1023];
`endif

    // 1x 128x31-bit SDPX9B BSRAM:
    //   [12:0]=tag0, [13]=v0, [14]=d0, [27:15]=tag1, [28]=v1, [29]=d1, [30]=plru
    logic [30:0] tag_mem [0:NUM_SETS-1] /* synthesis syn_ramstyle = "block_ram" */;

    // Share Core ALU0 for FF-to-FF AMO RMW (pure registered FF amo_calc_en_r -> severs 13.4 ns fanout-109 path!)
    (* syn_maxfan = 16 *) logic amo_calc_en_r;
    assign amo_calc_en_o = amo_calc_en_r;
    assign amo_op_o      = s_amo_op;
    assign amo_old_o     = resp_rdata_r;
    assign amo_src_o     = s_wdata;

    typedef enum logic [4:0] {
        DC_INIT,
        DC_IDLE,
        DC_TLB,
        DC_LOOKUP,
        DC_AMO_WB,
        DC_EVICT_PRIME,
        DC_EVICT_REQ,
        DC_EVICT_WAIT,
        DC_REFILL_REQ,
        DC_REFILL_WAIT,
        DC_WR_REQ,
        DC_WR_WAIT,
        DC_RD_UC_REQ,
        DC_RD_UC_WAIT,
        DC_PTW_LOOKUP,
        DC_PTW_REQ,
        DC_PTW_WAIT,
        DC_FLUSH_PRIME,
        DC_FLUSH_SCAN
    } state_t;

    state_t      state;
    logic        is_lookup_r, is_ptw_lk_r, is_tlb_r;
    logic        lr_valid;
    logic [20:0] lr_addr; // 8 MB RAM word address [22:2]
    logic        ptw_from_lookup;

    logic        s_we, s_is_amo, s_hit_r, s_way_r;
    logic        s_fast_rd_r, s_fast_wr_r, s_is_lr_r, s_is_sc_r;
    logic [12:0] s_va_tag_r;
    logic        s_va_c_r, s_va_wb_r;
    logic [10:0] ptw_tag_r;
    logic        ptw_c_r;
    logic [10:0] s_pa_hi_r;
    logic        s_sc_wb_r, s_vic_dirty_r;
    logic [4:0]  s_amo_op;
    logic [31:0] s_va, s_wdata;
    logic [3:0]  s_wstrb;

    logic [2:0]  beat_cnt;
    logic [6:0]  scan_set;
    logic        scan_way;
    logic        evict_for_flush;
    logic [30:0] saved_tag_r;
    logic        amo_done_r;
    logic        flush_pend_r;
    wire         flush_req_eff = flush_dirty_i || flush_pend_r;

    logic [15:0] q_b0, q_b1, q_b2, q_b3;
    logic [30:0] tag_q;

    wire [31:0] w0_data_q = {q_b3[7:0],  q_b2[7:0],  q_b1[7:0],  q_b0[7:0]};
    wire [31:0] w1_data_q = {q_b3[15:8], q_b2[15:8], q_b1[15:8], q_b0[15:8]};

    wire [31:0] s_pa      = {dtlb_pa_i[31:12], s_va[11:0]};
    wire [12:0] s_pa_tag  = dtlb_trans_en_i ? dtlb_pa_tag_i : s_va_tag_r;
    wire [6:0]  cur_set   = s_va[11:5];

    // Pure-FF bare-mode tag/cacheability + Sv32 DTLB flags (0-LUT input + local FF beside tag_mem!)
    wire is_rd_cache = dtlb_trans_en_i ? dtlb_cacheable_i : s_va_c_r;
    wire is_wb_ram   = dtlb_trans_en_i ? dtlb_is_wb_ram_i : s_va_wb_r;

    // Parallel Speculative Tag Compare (hides DTLB match behind SDPX9B tag_q tCOAD -> -10.4 ns!)
    wire [12:0] cmp_tag0    = is_ptw_lk_r ? {2'b10, ptw_tag_r} : (dtlb_trans_en_i ? dtlb_tag0_i : s_va_tag_r);
    wire [12:0] cmp_tag1    = dtlb_tag1_i;
    wire        w0_eq0      = (tag_q[12:0]  == cmp_tag0);
    wire        w1_eq0      = (tag_q[27:15] == cmp_tag0);
    wire        w0_eq1      = (tag_q[12:0]  == cmp_tag1);
    wire        w1_eq1      = (tag_q[27:15] == cmp_tag1);
    wire        use_t1      = !is_ptw_lk_r && dtlb_trans_en_i && dtlb_m1_i;
    wire        hit0        = tag_q[13] && (use_t1 ? w0_eq1 : w0_eq0);
    wire        hit1        = tag_q[28] && (use_t1 ? w1_eq1 : w1_eq0);
    wire        cache_hit   = is_rd_cache && (hit0 || hit1);
    wire        hit_way     = hit1;
    wire        evict_way   = evict_for_flush ? scan_way : s_way_r;
    // Separate hit_rd (hit1) from evict_word (pure FF evict_way) -> severs 12.8 ns false path to PSRAM!
    wire [31:0] hit_rd      = hit1      ? w1_data_q : w0_data_q;
    wire [31:0] evict_word  = evict_way ? w1_data_q : w0_data_q;
    wire        is_amo_rmw  = s_is_amo && (s_amo_op != AMO_LR) && (s_amo_op != AMO_SC);
    // Pure FF-to-FF SC reservation check (evaluated in DC_AMO_WB -> severs 17 ns dtlb_pa->state path!)
    wire        sc_ok_ff    = lr_valid && (lr_addr == {s_pa_hi_r, s_va[11:2]});
    // Pure FF page-offset reservation invalidation on normal stores (100% RISC-V legal, 0 dtlb_pa delay!)
    wire        lr_off_hit  = (lr_addr[9:0] == s_va[11:2]);

    // Coherent PTW lookup reuses hit0/hit1/hit_rd directly (local registered ptw_tag_r/ptw_c_r severs u_mmu->u_core!)
    wire        ptw_cache_hit = ptw_c_r && (hit0 || hit1);
    wire [31:0] ptw_hit_data  = hit_rd;

    // 1-Cycle Fast-Path Hit Signals (SC routed to 2-cycle registered path -> removes 21b sc_ok & 4-way mux!)
    wire lk_ready        = is_lookup_r && dtlb_hit_i;
    wire lk_ok           = lk_ready && !dtlb_fault_i;
    wire lk_lr_hit       = lk_ok && s_is_lr_r && cache_hit;
    wire lk_fast_rd_done = lk_ok && s_fast_rd_r && cache_hit;
    wire lk_fast_wr_done = lk_ok && is_wb_ram && cache_hit && s_fast_wr_r;
    wire lk_fast_done    = lk_fast_rd_done || lk_fast_wr_done;

    // Registered response for slow paths (resp_valid_r is a pure FF -> 1-level 2:1 resp_rdata_o!)
    logic        resp_valid_r, resp_fault_r, resp_err_r;
    logic [31:0] resp_rdata_r;
    logic        ptw_rvalid_r, ptw_err_r;

    assign resp_valid_o      = lk_fast_done || resp_valid_r;
    assign resp_fault_o      = resp_fault_r;
    assign resp_access_err_o = resp_err_r;
    assign resp_rdata_o      = resp_valid_r ? resp_rdata_r : hit_rd;

    assign ptw_rvalid_o      = ptw_rvalid_r;
    assign ptw_rdata_o       = resp_rdata_r;
    assign ptw_err_o         = ptw_err_r;

    // AMO RMW result comes directly from shared core ALU0 (pure FF-to-FF during DC_AMO_WB!)
    wire [31:0] amo_new_val = amo_res_i;

    // Note: merge_word removed (Store/SC miss commits in 1-cycle DC_AMO_WB -> -160 LUT4!)

    // PTW acceptance (priority when IDLE or when DC_LOOKUP stalls on DTLB miss!)
    wire ptw_accept = ptw_req_i && (
        (state == DC_IDLE && !flush_req_eff && !req_valid_i) ||
        (state == DC_LOOKUP && !dtlb_hit_i)
    );
    assign ptw_gnt_o  = ptw_accept;
    assign ptw_busy_o = (state == DC_INIT) || (state == DC_PTW_LOOKUP) ||
                        (state == DC_PTW_REQ) || (state == DC_PTW_WAIT);

    // Can we pipeline a brand-new req_valid_i immediately into BSRAM + DTLB this cycle?
    // (Forbid pipelined BSRAM read on lk_fast_wr_done to guarantee ZERO SDPB read-during-write!)
    wire take_imm_req = ((state == DC_IDLE && !flush_req_eff && !ptw_accept) || lk_fast_rd_done) && req_valid_i;

    // Parallel-in-MEM0 DTLB: u_mmu translates directly from pure FF s_va (dtlb_lookup_* unused -> -32 LUTs & -12.5 ns!)
    assign dtlb_lookup_en_o = 1'b0;
    assign dtlb_lookup_we_o = 1'b0;
    assign dtlb_lookup_va_o = 32'd0;
    assign dtlb_req_o       = is_lookup_r || ((state == DC_PTW_LOOKUP || state == DC_PTW_REQ || state == DC_PTW_WAIT) && ptw_from_lookup);
    assign dtlb_is_store_o  = s_we || (s_is_amo && !s_is_lr_r);
    assign dtlb_va_o        = s_va;

    // Compact 4-way BSRAM Read Address Mux (DC_FLUSH_PRIME eliminates tag_q -> rd_set loop & scan_set_p1!)
    wire [6:0]  evict_set     = evict_for_flush ? scan_set : cur_set;
    wire [2:0]  beat_p1       = beat_cnt + 3'd1;
    wire        st_evict_any  = (state == DC_EVICT_PRIME) || (state == DC_EVICT_REQ) || (state == DC_EVICT_WAIT);
    wire [2:0]  evict_rd_word = (state == DC_EVICT_WAIT && mem_rvalid_i && beat_cnt != 3'd7) ? beat_p1 :
                                ((state == DC_EVICT_REQ || state == DC_EVICT_WAIT) ? beat_cnt : 3'd0);

    wire [1:0] rd_asel = ptw_accept ? 2'd0 :
                         (take_imm_req ? 2'd1 :
                          (((state == DC_FLUSH_PRIME) || (state == DC_FLUSH_SCAN) || st_evict_any) ? 2'd2 : 2'd3));
    logic [9:0] rd_waddr;
    gw_mux4 #(.W(10)) u_rd_waddr_mux (
        .sel(rd_asel),
        .d0(ptw_addr_i[11:2]), .d1(req_va_i[11:2]), .d2({evict_set, evict_rd_word}), .d3(s_va[11:2]),
        .y(rd_waddr)
    );
    wire [6:0] rd_set = rd_waddr[9:3];

    // Compact BSRAM Write Control (PURE 2-way d_wdata: mem_rdata_i vs s_wdata -> -95 LUT4 & severs ALU0->SDPB path!)
    wire        is_refill_wr = (state == DC_REFILL_WAIT) && mem_rvalid_i && !mem_err_i;
    wire        is_amo_wr    = (state == DC_AMO_WB) && s_hit_r && ((!is_amo_rmw && !s_is_sc_r) || amo_done_r);
    wire        t_clr_evict  = (state == DC_EVICT_WAIT) && evict_for_flush && mem_rvalid_i && (beat_cnt == 3'd7) && scan_way;
    wire        t_clr_scan   = (state == DC_FLUSH_SCAN) && scan_way && !(tag_q[28] && tag_q[29]);
    wire        t_clr_any    = (state == DC_INIT) || t_clr_evict || t_clr_scan;

    wire        d_we    = lk_fast_wr_done || is_amo_wr || is_refill_wr;
    wire        d_wway  = is_lookup_r ? hit_way : s_way_r;
    wire [3:0]  d_wstrb = (is_refill_wr || s_is_amo) ? 4'b1111 : s_wstrb;
    wire [9:0]  d_waddr = is_refill_wr ? {cur_set, beat_cnt} : s_va[11:2];
    wire [31:0] d_wdata = is_refill_wr ? mem_rdata_i : s_wdata;

    wire        t_we    = t_clr_any || lk_fast_wr_done || is_amo_wr || (is_refill_wr && (beat_cnt == 3'd7));
    wire [6:0]  t_waddr = t_clr_any ? scan_set : cur_set;

    wire [30:0] t_base  = is_lookup_r ? tag_q : saved_tag_r;
    wire [12:0] t_w0_tag = is_refill_wr ? s_pa_tag : t_base[12:0];
    wire [12:0] t_w1_tag = is_refill_wr ? s_pa_tag : t_base[27:15];
    wire        t_w0_d   = is_refill_wr ? 1'b0 : 1'b1;
    wire        t_w1_d   = is_refill_wr ? 1'b0 : 1'b1;
    wire [30:0] t_upd    = d_wway ? {1'b0, t_w1_d, 1'b1, t_w1_tag, t_base[14:0]}
                                  : {1'b1, t_base[29:15], t_w0_d, 1'b1, t_w0_tag};
    wire [30:0] t_wdata  = t_clr_any ? 31'd0 : t_upd;

    wire w0_we0 = d_we && !d_wway && d_wstrb[0];
    wire w0_we1 = d_we && !d_wway && d_wstrb[1];
    wire w0_we2 = d_we && !d_wway && d_wstrb[2];
    wire w0_we3 = d_we && !d_wway && d_wstrb[3];
    wire w1_we0 = d_we &&  d_wway && d_wstrb[0];
    wire w1_we1 = d_we &&  d_wway && d_wstrb[1];
    wire w1_we2 = d_we &&  d_wway && d_wstrb[2];
    wire w1_we3 = d_we &&  d_wway && d_wstrb[3];

    always_ff @(posedge clk) begin
        if (t_we) tag_mem[t_waddr] <= t_wdata;
        tag_q <= tag_mem[rd_set];
    end

`ifdef SIMULATION
    always_ff @(posedge clk) begin
        if (w0_we0) data_b0[d_waddr][7:0]  <= d_wdata[7:0];
        if (w1_we0) data_b0[d_waddr][15:8] <= d_wdata[7:0];
        if (w0_we1) data_b1[d_waddr][7:0]  <= d_wdata[15:8];
        if (w1_we1) data_b1[d_waddr][15:8] <= d_wdata[15:8];
        if (w0_we2) data_b2[d_waddr][7:0]  <= d_wdata[23:16];
        if (w1_we2) data_b2[d_waddr][15:8] <= d_wdata[23:16];
        if (w0_we3) data_b3[d_waddr][7:0]  <= d_wdata[31:24];
        if (w1_we3) data_b3[d_waddr][15:8] <= d_wdata[31:24];
        q_b0 <= data_b0[rd_waddr];
        q_b1 <= data_b1[rd_waddr];
        q_b2 <= data_b2[rd_waddr];
        q_b3 <= data_b3[rd_waddr];
    end
`else
    logic [31:0] sdpb_do0, sdpb_do1, sdpb_do2, sdpb_do3;
    assign q_b0 = sdpb_do0[15:0];
    assign q_b1 = sdpb_do1[15:0];
    assign q_b2 = sdpb_do2[15:0];
    assign q_b3 = sdpb_do3[15:0];

    SDPB #(
        .READ_MODE(1'b0), .BIT_WIDTH_0(16), .BIT_WIDTH_1(16),
        .BLK_SEL_0(3'b000), .BLK_SEL_1(3'b000), .RESET_MODE("SYNC")
    ) u_data_b0 (
        .DO(sdpb_do0), .DI({16'd0, d_wdata[7:0], d_wdata[7:0]}),
        .BLKSELA(3'b000), .BLKSELB(3'b000),
        .ADA({d_waddr, 2'b00, w1_we0, w0_we0}), .ADB({rd_waddr, 4'b0000}),
        .CLKA(clk), .CLKB(clk), .CEA(w0_we0 | w1_we0), .CEB(1'b1), .OCE(1'b0),
        .RESETA(1'b0), .RESETB(1'b0)
    );
    SDPB #(
        .READ_MODE(1'b0), .BIT_WIDTH_0(16), .BIT_WIDTH_1(16),
        .BLK_SEL_0(3'b000), .BLK_SEL_1(3'b000), .RESET_MODE("SYNC")
    ) u_data_b1 (
        .DO(sdpb_do1), .DI({16'd0, d_wdata[15:8], d_wdata[15:8]}),
        .BLKSELA(3'b000), .BLKSELB(3'b000),
        .ADA({d_waddr, 2'b00, w1_we1, w0_we1}), .ADB({rd_waddr, 4'b0000}),
        .CLKA(clk), .CLKB(clk), .CEA(w0_we1 | w1_we1), .CEB(1'b1), .OCE(1'b0),
        .RESETA(1'b0), .RESETB(1'b0)
    );
    SDPB #(
        .READ_MODE(1'b0), .BIT_WIDTH_0(16), .BIT_WIDTH_1(16),
        .BLK_SEL_0(3'b000), .BLK_SEL_1(3'b000), .RESET_MODE("SYNC")
    ) u_data_b2 (
        .DO(sdpb_do2), .DI({16'd0, d_wdata[23:16], d_wdata[23:16]}),
        .BLKSELA(3'b000), .BLKSELB(3'b000),
        .ADA({d_waddr, 2'b00, w1_we2, w0_we2}), .ADB({rd_waddr, 4'b0000}),
        .CLKA(clk), .CLKB(clk), .CEA(w0_we2 | w1_we2), .CEB(1'b1), .OCE(1'b0),
        .RESETA(1'b0), .RESETB(1'b0)
    );
    SDPB #(
        .READ_MODE(1'b0), .BIT_WIDTH_0(16), .BIT_WIDTH_1(16),
        .BLK_SEL_0(3'b000), .BLK_SEL_1(3'b000), .RESET_MODE("SYNC")
    ) u_data_b3 (
        .DO(sdpb_do3), .DI({16'd0, d_wdata[31:24], d_wdata[31:24]}),
        .BLKSELA(3'b000), .BLKSELB(3'b000),
        .ADA({d_waddr, 2'b00, w1_we3, w0_we3}), .ADB({rd_waddr, 4'b0000}),
        .CLKA(clk), .CLKB(clk), .CEA(w0_we3 | w1_we3), .CEB(1'b1), .OCE(1'b0),
        .RESETA(1'b0), .RESETB(1'b0)
    );
`endif

    // Memory Bus Outputs (evict_word uses pure FF evict_way; dirty eviction is RAM-only!)
    wire [10:0] evict_tag  = evict_way ? saved_tag_r[25:15] : saved_tag_r[10:0];
    wire [31:0] evict_pa   = {9'b1000_0000_0, evict_tag, evict_set, 5'd0};

    always_comb begin
        mem_req_o   = (state == DC_EVICT_REQ) || (state == DC_REFILL_REQ) ||
                      (state == DC_WR_REQ)    || (state == DC_RD_UC_REQ)  || (state == DC_PTW_REQ);
        mem_we_o    = (state == DC_EVICT_REQ) || (state == DC_WR_REQ);
        mem_wdata_o = (state == DC_EVICT_REQ || state == DC_EVICT_WAIT) ? evict_word : s_wdata;
        mem_wstrb_o = (state == DC_EVICT_REQ || state == DC_EVICT_WAIT) ? 4'b1111 :
                      (s_is_amo ? 4'b1111 : s_wstrb);
        mem_len_o   = (state == DC_REFILL_REQ || state == DC_EVICT_REQ) ? 3'd7 : 3'd0;
        if (state == DC_PTW_REQ)
            mem_addr_o = ptw_addr_i;
        else if (state == DC_EVICT_REQ)
            mem_addr_o = evict_pa;
        else
            mem_addr_o = {s_pa[31:5], (state == DC_REFILL_REQ) ? 3'b000 : s_pa[4:2], 2'b00};
    end

    assign perf_hit_o  = lk_ready && !dtlb_fault_i && cache_hit;
    assign perf_miss_o = lk_ready && !dtlb_fault_i && !cache_hit && is_rd_cache;

`ifdef SIMULATION
    // Snoop ALL committed stores (WB hit, WB miss-allocate via DC_AMO_WB, AMO WB, or UC write) for HTIF tohost!
    wire sim_st_uc     = (state == DC_WR_WAIT) && mem_rvalid_i && !mem_err_i;
    wire sim_st_amo_wb = is_amo_wr;
    assign sim_st_commit_o = lk_fast_wr_done || sim_st_uc || sim_st_amo_wb;
    assign sim_st_pa_o     = lk_fast_wr_done ? dtlb_pa_i : s_pa;
    assign sim_st_wdata_o  = s_wdata;
`endif

    // Victim selection (evict PA decoded directly from saved_tag_r during DC_EVICT_REQ!)
    wire sel_vic_way   = !tag_q[13] ? 1'b0 : (!tag_q[28] ? 1'b1 : tag_q[30]);
    wire sel_vic_dirty = sel_vic_way ? (tag_q[28] && tag_q[29]) : (tag_q[13] && tag_q[14]);
    wire miss_alloc_wb = (is_amo_rmw || s_we || (s_is_amo && s_amo_op == AMO_SC)) ? is_wb_ram : is_rd_cache;

    wire latch_new_req = ((state == DC_IDLE && !flush_req_eff && !ptw_accept) || lk_fast_done) && req_valid_i;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state <= DC_INIT; is_lookup_r <= 1'b0; is_ptw_lk_r <= 1'b0; is_tlb_r <= 1'b0;
            scan_set <= 7'd0; scan_way <= 1'b0; flush_done_o <= 1'b0;
            evict_for_flush <= 1'b0; saved_tag_r <= 31'd0;
            lr_valid <= 1'b0; lr_addr <= 21'd0; ptw_from_lookup <= 1'b0;
            s_we <= 1'b0; s_is_amo <= 1'b0; s_amo_op <= 5'd0; s_hit_r <= 1'b0; s_way_r <= 1'b0;
            s_fast_rd_r <= 1'b0; s_fast_wr_r <= 1'b0; s_is_lr_r <= 1'b0; s_is_sc_r <= 1'b0;
            s_va_tag_r <= 13'd0; s_va_c_r <= 1'b0; s_va_wb_r <= 1'b0;
            ptw_tag_r <= 11'd0; ptw_c_r <= 1'b0;
            s_pa_hi_r <= 11'd0; s_sc_wb_r <= 1'b0; s_vic_dirty_r <= 1'b0;
            s_va <= 32'd0; s_wdata <= 32'd0; s_wstrb <= 4'd0;
            beat_cnt <= 3'd0; amo_done_r <= 1'b0; amo_calc_en_r <= 1'b0; flush_pend_r <= 1'b0;
            resp_valid_r <= 1'b0; resp_fault_r <= 1'b0; resp_err_r <= 1'b0; resp_rdata_r <= 32'd0;
            ptw_rvalid_r <= 1'b0; ptw_err_r <= 1'b0;
        end else begin
            flush_done_o <= 1'b0;
            resp_valid_r <= 1'b0; resp_fault_r <= 1'b0; resp_err_r <= 1'b0;
            ptw_rvalid_r <= 1'b0; ptw_err_r <= 1'b0;
            is_lookup_r  <= 1'b0;
            is_ptw_lk_r  <= 1'b0;
            is_tlb_r     <= 1'b0;

            if (lr_clear_i) lr_valid <= 1'b0;
            if (flush_dirty_i && state != DC_IDLE) flush_pend_r <= 1'b1;

            if (ptw_accept) begin
                ptw_tag_r <= ptw_addr_i[22:12];
                ptw_c_r   <= is_cacheable_pa(ptw_addr_i);
            end

            // Single unified request latch across DC_IDLE & DC_LOOKUP fast paths!
            if (latch_new_req) begin
                s_we        <= req_we_i;
                s_is_amo    <= req_is_amo_i;
                s_amo_op    <= req_amo_op_i;
                s_va        <= req_va_i;
                s_wdata     <= req_wdata_i;
                s_wstrb     <= req_wstrb_i;
                s_fast_rd_r <= (!req_we_i && !req_is_amo_i) || (req_is_amo_i && (req_amo_op_i == AMO_LR));
                s_fast_wr_r <= req_we_i && !req_is_amo_i;
                s_is_lr_r   <= req_is_amo_i && (req_amo_op_i == AMO_LR);
                s_is_sc_r   <= req_is_amo_i && (req_amo_op_i == AMO_SC);
                s_va_tag_r  <= encode_ctag(req_va_i);
                s_va_c_r    <= is_cacheable_pa(req_va_i);
                s_va_wb_r   <= (req_va_i[31:23] == 9'b1000_0000_0) &&
                               !((req_va_i[31:19] == 13'h100F) && (req_va_i[18:17] != 2'b00));
            end

            case (state)
                DC_INIT: begin
                    if (scan_set == 7'd127) begin
                        scan_set <= 7'd0;
                        state    <= DC_IDLE;
                    end else begin
                        scan_set <= scan_set + 7'd1;
                    end
                end

                DC_IDLE: begin
                    if (flush_req_eff) begin
                        flush_pend_r    <= 1'b0;
                        scan_set        <= 7'd0;
                        scan_way        <= 1'b0;
                        evict_for_flush <= 1'b1;
                        state           <= DC_FLUSH_PRIME;
                    end else if (ptw_accept) begin
                        ptw_from_lookup <= 1'b0;
                        is_ptw_lk_r     <= 1'b1;
                        state           <= DC_PTW_LOOKUP;
                    end else if (req_valid_i) begin
                        is_lookup_r <= 1'b1;
                        state       <= DC_LOOKUP;
                    end
                end

                DC_TLB: begin is_lookup_r <= 1'b1; state <= DC_LOOKUP; end

                DC_LOOKUP: begin
                    // Always capture hit_rd during DC_LOOKUP (unused on fast hit/miss; eliminates 7-level CE path on resp_rdata_r!)
                    resp_rdata_r <= hit_rd;
                    if (!dtlb_hit_i) begin
                        if (ptw_accept) begin
                            ptw_from_lookup <= 1'b1;
                            is_ptw_lk_r     <= 1'b1;
                            state           <= DC_PTW_LOOKUP;
                        end else begin
                            is_lookup_r <= 1'b1;
                        end
                    end else if (dtlb_fault_i) begin
                        resp_valid_r <= 1'b1;
                        resp_fault_r <= 1'b1;
                        state        <= DC_IDLE;
                    end else begin
                        s_hit_r     <= cache_hit;
                        saved_tag_r <= tag_q;

                        if (lk_fast_rd_done) begin
                            if (lk_lr_hit) begin
                                lr_valid <= 1'b1; lr_addr <= dtlb_pa_i[22:2];
                            end
                            is_lookup_r <= req_valid_i;
                            state       <= req_valid_i ? DC_LOOKUP : DC_IDLE;
                        end else if (lk_fast_wr_done) begin
                            if (lr_off_hit) lr_valid <= 1'b0;
                            is_tlb_r <= req_valid_i;
                            state    <= req_valid_i ? DC_TLB : DC_IDLE;
                        end else if (s_is_sc_r) begin
                            // Defer SC reservation check to FF-to-FF DC_AMO_WB -> zero dtlb_pa->state delay!
                            s_pa_hi_r     <= dtlb_pa_i[22:12];
                            s_sc_wb_r     <= is_wb_ram;
                            s_way_r       <= cache_hit ? hit_way : sel_vic_way;
                            s_vic_dirty_r <= sel_vic_dirty;
                            amo_done_r    <= 1'b0;
                            state         <= DC_AMO_WB;
                        end else if (is_amo_rmw && cache_hit && is_wb_ram) begin
                            if (lr_off_hit) lr_valid <= 1'b0;
                            s_way_r       <= hit_way;
                            amo_done_r    <= 1'b0;
                            amo_calc_en_r <= 1'b1;
                            state         <= DC_AMO_WB;
                        end else begin
                            // Unified Miss / Uncached Path
                            if (s_is_amo && s_amo_op == AMO_LR) begin
                                lr_valid <= 1'b1; lr_addr <= dtlb_pa_i[22:2];
                            end else if ((s_we || is_amo_rmw) && lr_off_hit) begin
                                lr_valid <= 1'b0;
                            end
                            if (miss_alloc_wb) begin
                                s_way_r         <= sel_vic_way;
                                evict_for_flush <= 1'b0;
                                beat_cnt        <= 3'd0;
                                state           <= sel_vic_dirty ? DC_EVICT_PRIME : DC_REFILL_REQ;
                            end else if (s_we) begin
                                state <= DC_WR_REQ;
                            end else begin
                                state <= DC_RD_UC_REQ;
                            end
                        end
                    end
                end

                DC_AMO_WB: begin
                    if (s_is_sc_r && !amo_done_r) begin
                        lr_valid <= 1'b0;
                        if (!sc_ok_ff) begin
                            resp_valid_r <= 1'b1;
                            resp_rdata_r <= 32'd1;
                            state        <= DC_IDLE;
                        end else if (s_hit_r && s_sc_wb_r) begin
                            resp_rdata_r <= 32'd0;
                            amo_done_r   <= 1'b1;
                        end else if (s_sc_wb_r) begin
                            resp_rdata_r    <= 32'd0;
                            evict_for_flush <= 1'b0;
                            beat_cnt        <= 3'd0;
                            state           <= s_vic_dirty_r ? DC_EVICT_PRIME : DC_REFILL_REQ;
                        end else begin
                            resp_rdata_r <= 32'd0;
                            state        <= DC_WR_REQ;
                        end
                    end else if (is_amo_rmw && !amo_done_r) begin
                        // Register ALU0 AMO result into s_wdata FF (severs ALU0 -> SDPB path & -95 LUT4!)
                        s_wdata       <= amo_new_val;
                        amo_done_r    <= 1'b1;
                        amo_calc_en_r <= 1'b0;
                        if (!s_hit_r) state <= DC_WR_REQ;
                    end else begin
                        amo_done_r    <= 1'b0;
                        amo_calc_en_r <= 1'b0;
                        resp_valid_r  <= 1'b1;
                        state         <= DC_IDLE;
                    end
                end

                DC_EVICT_PRIME: begin
                    beat_cnt <= 3'd0;
                    state    <= DC_EVICT_REQ;
                end

                DC_EVICT_REQ: begin
                    if (mem_gnt_i) state <= DC_EVICT_WAIT;
                end

                DC_EVICT_WAIT: if (mem_rvalid_i) begin
                    if (beat_cnt == 3'd7) begin
                        beat_cnt <= 3'd0;
                        if (evict_for_flush) begin
                            if (scan_way == 1'b0) begin
                                scan_way <= 1'b1;
                                state    <= DC_FLUSH_PRIME;
                            end else if (scan_set == 7'd127) begin
                                flush_done_o    <= 1'b1;
                                evict_for_flush <= 1'b0;
                                state           <= DC_IDLE;
                            end else begin
                                scan_way <= 1'b0;
                                scan_set <= scan_set + 7'd1;
                                state    <= DC_FLUSH_PRIME;
                            end
                        end else begin
                            state <= DC_REFILL_REQ;
                        end
                    end else begin
                        beat_cnt <= beat_cnt + 3'd1;
                    end
                end

                DC_REFILL_REQ: if (mem_gnt_i) state <= DC_REFILL_WAIT;

                DC_REFILL_WAIT: if (mem_rvalid_i) begin
                    if (mem_err_i) begin
                        resp_valid_r <= 1'b1; resp_err_r <= 1'b1; state <= DC_IDLE;
                    end else begin
                        if (beat_cnt == s_va[4:2] && !(s_is_amo && s_amo_op == AMO_SC))
                            resp_rdata_r <= mem_rdata_i;
                        if (beat_cnt == 3'd7) begin
                            if (s_we || (s_is_amo && s_amo_op != AMO_LR)) begin
                                s_hit_r       <= 1'b1;
                                amo_done_r    <= s_is_sc_r;
                                amo_calc_en_r <= is_amo_rmw;
                                saved_tag_r   <= s_way_r ? {1'b0, 1'b0, 1'b1, s_pa_tag, saved_tag_r[14:0]}
                                                         : {1'b1, saved_tag_r[29:15], 1'b0, 1'b1, s_pa_tag};
                                state         <= DC_AMO_WB;
                            end else begin
                                resp_valid_r <= 1'b1;
                                state        <= DC_IDLE;
                            end
                        end else begin
                            beat_cnt <= beat_cnt + 3'd1;
                        end
                    end
                end

                DC_WR_REQ: if (mem_gnt_i) state <= DC_WR_WAIT;

                DC_WR_WAIT: if (mem_rvalid_i) begin
                    resp_valid_r <= 1'b1;
                    resp_err_r   <= mem_err_i;
                    state        <= DC_IDLE;
                end

                DC_RD_UC_REQ: if (mem_gnt_i) state <= DC_RD_UC_WAIT;

                DC_RD_UC_WAIT: if (mem_rvalid_i) begin
                    resp_rdata_r <= mem_rdata_i;
                    if (mem_err_i) begin
                        resp_valid_r <= 1'b1; resp_err_r <= 1'b1; state <= DC_IDLE;
                    end else if (is_amo_rmw) begin
                        s_hit_r       <= 1'b0;
                        amo_done_r    <= 1'b0;
                        amo_calc_en_r <= 1'b1;
                        state         <= DC_AMO_WB;
                    end else begin
                        resp_valid_r <= 1'b1; state <= DC_IDLE;
                    end
                end

                DC_PTW_LOOKUP: begin
                    resp_rdata_r <= ptw_hit_data;
                    if (ptw_cache_hit) begin
                        // Coherent PTW HIT in WB D-Cache (2 cycles total, 0 PSRAM access!)
                        ptw_rvalid_r <= 1'b1;
                        ptw_err_r    <= 1'b0;
                        is_lookup_r  <= ptw_from_lookup;
                        state        <= ptw_from_lookup ? DC_LOOKUP : DC_IDLE;
                    end else begin
                        state <= DC_PTW_REQ;
                    end
                end

                DC_PTW_REQ: if (mem_gnt_i) state <= DC_PTW_WAIT;

                DC_PTW_WAIT: if (mem_rvalid_i) begin
                    ptw_rvalid_r <= 1'b1;
                    resp_rdata_r <= mem_rdata_i;
                    ptw_err_r    <= mem_err_i;
                    is_lookup_r  <= ptw_from_lookup;
                    state        <= ptw_from_lookup ? DC_LOOKUP : DC_IDLE;
                end

                DC_FLUSH_PRIME: state <= DC_FLUSH_SCAN;

                DC_FLUSH_SCAN: begin
                    // Walk 128 sets x 2 ways, evicting dirty lines only!
                    saved_tag_r <= tag_q;
                    if (scan_way == 1'b0 && tag_q[13] && tag_q[14]) begin
                        beat_cnt <= 3'd0;
                        state    <= DC_EVICT_PRIME;
                    end else if (scan_way == 1'b1 && tag_q[28] && tag_q[29]) begin
                        beat_cnt <= 3'd0;
                        state    <= DC_EVICT_PRIME;
                    end else if (scan_way == 1'b0) begin
                        scan_way <= 1'b1;
                    end else if (scan_set == 7'd127) begin
                        flush_done_o    <= 1'b1;
                        evict_for_flush <= 1'b0;
                        state           <= DC_IDLE;
                    end else begin
                        scan_way <= 1'b0;
                        scan_set <= scan_set + 7'd1;
                        state    <= DC_FLUSH_PRIME;
                    end
                end

                default: state <= DC_IDLE;
            endcase
        end
    end
endmodule
