// ZEP-RV32 High-Performance Parameterized RV32IMAC + Sv32 MMU Processor Core
// - DUAL_ISSUE = 0 (M1): 5-Stage In-Order Pipelined Core (IF/IFQ -> ID/ISS -> EX -> MEM -> WB)
// - DUAL_ISSUE = 1 (M2): 2-Wide Asymmetric In-Order Superscalar (Pipe 0 Full + Pipe 1 Simple ALU/Imm)
// - Split VIPT 8 KB 2-Way 64-bit I-Cache (5 BSRAM) + 4 KB VIPT Write-Back D-Cache (3 BSRAM)
// - Split 4-entry ITLB / DTLB + Hardware Sv32 2-Level PTW
// - Full RV32C 16-bit compressed instructions (8x16-bit halfword IFQ + 1 or 2 RVC decompressors)
// - Compact BTB/BHT Branch Predictor + 2-cycle DSP MUL + 32-cycle DIV + Full A-ext LR/SC/AMO
module zeprv_core #(
    parameter logic [31:0] RESET_PC   = 32'h8000_0000,
    parameter bit          DUAL_ISSUE = 1'b0,
    parameter bit          ENABLE_BTB = 1'b1
) (
    input  logic        clk,
    input  logic        rst_n,

    // External Interrupts & Time (CLINT / PLIC)
    input  logic        irq_m_soft_i,
    input  logic        irq_m_timer_i,
    input  logic        irq_m_ext_i,
    input  logic        irq_s_ext_i,
    input  logic [63:0] mtime_i,

    // Debug Halt / Resume (Phase 2 GW_JTAG DM)
    input  logic        dbg_halt_req_i,
    output logic        dbg_halted_o,

    // Unified 32-bit Burst Memory Bus Master (directly bridges to AMBA AXI4)
    output logic        bus_req_o,
    output logic        bus_we_o,
    output logic [31:0] bus_addr_o,
    output logic [31:0] bus_wdata_o,
    output logic [3:0]  bus_wstrb_o,
    output logic [2:0]  bus_len_o,      // beats - 1 (0=1w, 3=4w, 7=8w)
    input  logic        bus_gnt_i,
    input  logic        bus_rvalid_i,
    input  logic [31:0] bus_rdata_i,
    input  logic        bus_err_i,

    // Performance Counter Pulse Outputs (for Verilator DSE & hardware telemetry)
    output logic [1:0]  perf_retire_o,
    output logic        perf_ic_hit_o,
    output logic        perf_ic_miss_o,
    output logic        perf_dc_hit_o,
    output logic        perf_dc_miss_o,
    output logic        perf_br_mispred_o
`ifdef SIMULATION
    ,
    output logic        sim_st_commit_o,
    output logic [31:0] sim_st_pa_o,
    output logic [31:0] sim_st_wdata_o
`endif
);
    import zeprv_pkg::*;

    // =========================================================================
    // 1. Submodule Interconnects (MMU, I-Cache, D-Cache, Bus Arbiter, CSR, RF)
    // =========================================================================
    logic [1:0]  priv;
    logic [31:0] satp;
    logic        m_sum, m_mxr, m_mprv, m_tvm, m_tsr, m_tw;
    logic [1:0]  m_mpp;
    logic        sfence_vma_pulse;
    logic        fence_i_icache_pulse;
    logic        fence_i_dcache_req;
    logic        fence_i_dcache_done;

    // MMU <-> I-Cache / D-Cache / PTW
    logic        itlb_lookup_en, itlb_req, itlb_comb_pa12, itlb_hit, itlb_fault, itlb_cacheable;
    logic [31:0] itlb_lookup_va, itlb_va, itlb_pa;
    logic [12:0] itlb_pa_tag;
    logic        dtlb_lookup_en, dtlb_lookup_we, dtlb_req, dtlb_is_store, dtlb_hit, dtlb_fault, dtlb_cacheable, dtlb_is_wb_ram;
    logic        dtlb_trans_en, dtlb_m1;
    logic [31:0] dtlb_lookup_va, dtlb_va, dtlb_pa;
    logic [12:0] dtlb_pa_tag, dtlb_tag0, dtlb_tag1;

    logic        ptw_req, ptw_gnt, ptw_rvalid, ptw_err;
    logic [31:0] ptw_addr, ptw_rdata;

    zeprv_mmu u_mmu (
        .clk              (clk),
        .rst_n            (rst_n),
        .satp_i           (satp),
        .priv_i           (priv),
        .mstatus_sum_i    (m_sum),
        .mstatus_mxr_i    (m_mxr),
        .mstatus_mprv_i   (m_mprv),
        .mstatus_mpp_i    (m_mpp),
        .sfence_vma_i     (sfence_vma_pulse),
        .i_lookup_en_i    (itlb_lookup_en),
        .i_lookup_va_i    (itlb_lookup_va),
        .i_req_i          (itlb_req),
        .i_va_i           (itlb_va),
        .i_comb_pa12_o    (itlb_comb_pa12),
        .i_hit_o          (itlb_hit),
        .i_pa_o           (itlb_pa),
        .i_pa_tag_o       (itlb_pa_tag),
        .i_cacheable_o    (itlb_cacheable),
        .i_fault_o        (itlb_fault),
        .d_lookup_en_i    (dtlb_lookup_en),
        .d_lookup_we_i    (dtlb_lookup_we),
        .d_lookup_va_i    (dtlb_lookup_va),
        .d_req_i          (dtlb_req),
        .d_is_store_i     (dtlb_is_store),
        .d_va_i           (dtlb_va),
        .d_hit_o          (dtlb_hit),
        .d_pa_o           (dtlb_pa),
        .d_pa_tag_o       (dtlb_pa_tag),
        .d_trans_en_o     (dtlb_trans_en),
        .d_tlb_m1_o       (dtlb_m1),
        .d_tag0_o         (dtlb_tag0),
        .d_tag1_o         (dtlb_tag1),
        .d_cacheable_o    (dtlb_cacheable),
        .d_is_wb_ram_o    (dtlb_is_wb_ram),
        .d_fault_o        (dtlb_fault),
        .ptw_req_o        (ptw_req),
        .ptw_addr_o       (ptw_addr),
        .ptw_gnt_i        (ptw_gnt),
        .ptw_rvalid_i     (ptw_rvalid),
        .ptw_rdata_i      (ptw_rdata),
        .ptw_err_i        (ptw_err)
    );

    // I-Cache <-> Core & Bus Arbiter
    logic        ic_req_valid, ic_req_ready, ic_resp_valid, ic_resp_fault, ic_resp_err;
    logic [31:0] ic_req_va;
    logic [63:0] ic_resp_data;
    logic        ic_mem_req, ic_mem_gnt, ic_mem_rvalid, ic_mem_err;
    logic [31:0] ic_mem_addr, ic_mem_rdata;
    logic [2:0]  ic_mem_len;
    // Registered redirect breaks the EX -> I-Cache/IFQ critical path (~30 ns speedup!)
    logic        next_redirect_valid, redirect_r;
    logic [31:0] next_redirect_pc,    redirect_pc_r;
    // Registered BTB redirect (flushes ONLY 1 speculative fetch in I-Cache, keeps IFQ/ID/EX!)
    logic        btb_flush_r;
    logic [22:0] btb_redir_lo_r;

    zeprv_icache #(.WIDE_64(DUAL_ISSUE)) u_icache (
        .clk               (clk),
        .rst_n             (rst_n),
        .fence_i_i         (fence_i_icache_pulse),
        .flush_req_i       (redirect_r || (ENABLE_BTB && btb_flush_r)),
        .req_valid_i       (ic_req_valid),
        .req_va_i          (ic_req_va),
        .req_ready_o       (ic_req_ready),
        .resp_valid_o      (ic_resp_valid),
        .resp_data_o       (ic_resp_data),
        .resp_fault_o      (ic_resp_fault),
        .resp_access_err_o (ic_resp_err),
        .itlb_lookup_en_o  (itlb_lookup_en),
        .itlb_lookup_va_o  (itlb_lookup_va),
        .itlb_req_o        (itlb_req),
        .itlb_va_o         (itlb_va),
        .itlb_comb_pa12_i  (itlb_comb_pa12),
        .itlb_hit_i        (itlb_hit),
        .itlb_pa_i         (itlb_pa),
        .itlb_pa_tag_i     (itlb_pa_tag),
        .itlb_cacheable_i  (itlb_cacheable),
        .itlb_fault_i      (itlb_fault),
        .mem_req_o         (ic_mem_req),
        .mem_addr_o        (ic_mem_addr),
        .mem_len_o         (ic_mem_len),
        .mem_gnt_i         (ic_mem_gnt),
        .mem_rvalid_i      (ic_mem_rvalid),
        .mem_rdata_i       (ic_mem_rdata),
        .mem_err_i         (ic_mem_err),
        .perf_hit_o        (perf_ic_hit_o),
        .perf_miss_o       (perf_ic_miss_o)
    );

    // D-Cache <-> Core & Bus Arbiter
    logic        dc_req_valid, dc_req_we, dc_req_is_amo;
    logic [4:0]  dc_req_amo_op;
    logic [31:0] dc_req_va, dc_req_wdata, dc_resp_rdata;
    logic [3:0]  dc_req_wstrb;
    logic        dc_resp_valid, dc_resp_fault, dc_resp_err;
    logic        dc_lr_clear;
    logic        dc_ptw_busy;
    logic        dc_mem_req, dc_mem_we, dc_mem_gnt, dc_mem_rvalid, dc_mem_err;
    logic [31:0] dc_mem_addr, dc_mem_wdata, dc_mem_rdata;
    logic [3:0]  dc_mem_wstrb;
    logic [2:0]  dc_mem_len;

    // Shared Core ALU0 <-> D-Cache AMO RMW signals
    logic        dc_amo_calc_en;
    logic [4:0]  dc_amo_op;
    logic [31:0] dc_amo_old, dc_amo_src, dc_amo_res;

    zeprv_dcache u_dcache (
        .clk               (clk),
        .rst_n             (rst_n),
        .flush_dirty_i     (fence_i_dcache_req),
        .flush_done_o      (fence_i_dcache_done),
        .req_valid_i       (dc_req_valid),
        .req_we_i          (dc_req_we),
        .req_is_amo_i      (dc_req_is_amo),
        .req_amo_op_i      (dc_req_amo_op),
        .req_va_i          (dc_req_va),
        .req_wdata_i       (dc_req_wdata),
        .req_wstrb_i       (dc_req_wstrb),
        .resp_valid_o      (dc_resp_valid),
        .resp_rdata_o      (dc_resp_rdata),
        .resp_fault_o      (dc_resp_fault),
        .resp_access_err_o (dc_resp_err),
        .lr_clear_i        (dc_lr_clear),
        .amo_calc_en_o     (dc_amo_calc_en),
        .amo_op_o          (dc_amo_op),
        .amo_old_o         (dc_amo_old),
        .amo_src_o         (dc_amo_src),
        .amo_res_i         (dc_amo_res),
        .dtlb_lookup_en_o  (dtlb_lookup_en),
        .dtlb_lookup_we_o  (dtlb_lookup_we),
        .dtlb_lookup_va_o  (dtlb_lookup_va),
        .dtlb_req_o        (dtlb_req),
        .dtlb_is_store_o   (dtlb_is_store),
        .dtlb_va_o         (dtlb_va),
        .dtlb_hit_i        (dtlb_hit),
        .dtlb_pa_i         (dtlb_pa),
        .dtlb_pa_tag_i     (dtlb_pa_tag),
        .dtlb_trans_en_i   (dtlb_trans_en),
        .dtlb_m1_i         (dtlb_m1),
        .dtlb_tag0_i       (dtlb_tag0),
        .dtlb_tag1_i       (dtlb_tag1),
        .dtlb_cacheable_i  (dtlb_cacheable),
        .dtlb_is_wb_ram_i  (dtlb_is_wb_ram),
        .dtlb_fault_i      (dtlb_fault),
        .ptw_req_i         (ptw_req),
        .ptw_addr_i        (ptw_addr),
        .ptw_gnt_o         (ptw_gnt),
        .ptw_rvalid_o      (ptw_rvalid),
        .ptw_rdata_o       (ptw_rdata),
        .ptw_err_o         (ptw_err),
        .ptw_busy_o        (dc_ptw_busy),
        .mem_req_o         (dc_mem_req),
        .mem_we_o          (dc_mem_we),
        .mem_addr_o        (dc_mem_addr),
        .mem_wdata_o       (dc_mem_wdata),
        .mem_wstrb_o       (dc_mem_wstrb),
        .mem_len_o         (dc_mem_len),
        .mem_gnt_i         (dc_mem_gnt),
        .mem_rvalid_i      (dc_mem_rvalid),
        .mem_rdata_i       (dc_mem_rdata),
        .mem_err_i         (dc_mem_err),
        .perf_hit_o        (perf_dc_hit_o),
        .perf_miss_o       (perf_dc_miss_o)
`ifdef SIMULATION
        ,
        .sim_st_commit_o   (sim_st_commit_o),
        .sim_st_pa_o       (sim_st_pa_o),
        .sim_st_wdata_o    (sim_st_wdata_o)
`endif
    );

    // -------------------------------------------------------------------------
    // Internal 2-to-1 Bus Arbiter: D-Cache (+ Coherent PTW) > I-Cache
    // -------------------------------------------------------------------------
    typedef enum logic [1:0] { ARB_IDLE, ARB_DC, ARB_IC } arb_owner_t;
    arb_owner_t arb_owner;
    logic [2:0] arb_beats_rem;
    logic       arb_lock_ic; // AMBA AXI4 rule: hold ARADDR stable once IC asserts bus_req_o until gnt!

    always_comb begin
        bus_req_o   = 1'b0;
        bus_we_o    = 1'b0;
        bus_addr_o  = 32'd0;
        bus_wdata_o = 32'd0;
        bus_wstrb_o = 4'd0;
        bus_len_o   = 3'd0;

        dc_mem_gnt = 1'b0;
        ic_mem_gnt = 1'b0;

        if (arb_owner == ARB_IDLE) begin
            if (dc_mem_req && !(arb_lock_ic && ic_mem_req)) begin
                bus_req_o   = 1'b1;
                bus_we_o    = dc_mem_we;
                bus_addr_o  = dc_mem_addr;
                bus_wdata_o = dc_mem_wdata;
                bus_wstrb_o = dc_mem_wstrb;
                bus_len_o   = dc_mem_len;
                dc_mem_gnt  = bus_gnt_i;
            end else if (ic_mem_req) begin
                bus_req_o  = 1'b1;
                bus_we_o   = 1'b0;
                bus_addr_o = ic_mem_addr;
                bus_len_o  = ic_mem_len;
                ic_mem_gnt = bus_gnt_i;
            end
        end else if (arb_owner == ARB_DC) begin
            // Stream multi-beat write data continuously to core_to_axi4 during 32B WB eviction!
            bus_wdata_o = dc_mem_wdata;
            bus_wstrb_o = dc_mem_wstrb;
        end
    end

    assign dc_mem_rvalid = (arb_owner == ARB_DC) && bus_rvalid_i;
    assign ic_mem_rvalid = (arb_owner == ARB_IC) && bus_rvalid_i;
    assign dc_mem_rdata  = bus_rdata_i;
    assign ic_mem_rdata  = bus_rdata_i;
    assign dc_mem_err    = bus_err_i;
    assign ic_mem_err    = bus_err_i;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            arb_owner     <= ARB_IDLE;
            arb_beats_rem <= 3'd0;
            arb_lock_ic   <= 1'b0;
        end else begin
            if (arb_owner == ARB_IDLE) begin
                if (dc_mem_req && !(arb_lock_ic && ic_mem_req) && bus_gnt_i) begin
                    arb_owner     <= ARB_DC;
                    arb_beats_rem <= dc_mem_len;
                    arb_lock_ic   <= 1'b0;
                end else if (ic_mem_req && bus_gnt_i) begin
                    arb_owner     <= ARB_IC;
                    arb_beats_rem <= ic_mem_len;
                    arb_lock_ic   <= 1'b0;
                end else if (ic_mem_req && !dc_mem_req) begin
                    arb_lock_ic   <= 1'b1;
                end else if (!ic_mem_req) begin
                    arb_lock_ic   <= 1'b0;
                end
            end else if (bus_rvalid_i) begin
                if (arb_beats_rem == 3'd0 || bus_err_i) begin
                    arb_owner <= ARB_IDLE;
                end else begin
                    arb_beats_rem <= arb_beats_rem - 3'd1;
                end
            end
        end
    end

    // =========================================================================
    // 2. Frontend: Fetch PC + 4-Word Circular Ring Buffer (0 SSRAM, 0 Write Muxes!)
    //    - Write side: CE-only into fq_d[fq_tail] & pt[pt_tail] (0 LUTs for all 4 slots!)
    //    - Read side: Native GW1NR-9C MUX4 for w0_d (32b=64 LUT) & w1_d_lo (16b=32 LUT)
    //      & pt_head (23b=46 LUT) -> ~145 LUT total vs 405 LUT shift-down / 365+14 SSRAM!
    // =========================================================================
    logic [31:0] fetch_pc;
    logic        fetch_inflight;
    logic [31:0] inflight_pc;
    logic [31:0] fq_pc;

    logic [31:0] fq_d        [0:3];
    logic [3:0]  fq_hi_only, fq_lo_only, fq_fault, fq_err, fq_pred_lo, fq_pred_hi, fq_pred_str;
    logic [1:0]  fq_head, fq_tail;
    logic [2:0]  fq_cnt;
    logic        w0_hi_only_r;

    logic [22:0] pt_mem      [0:3];
    logic [1:0]  pt_head, pt_tail;

    logic        bpu_pred_valid, bpu_pred_strong;
    logic [1:0]  bpu_pred_half;
    logic [31:1] bpu_pred_target;
    logic        bpu_upd_valid, bpu_upd_taken, bpu_upd_pred_taken, bpu_upd_pred_strong;
    logic [29:0] bpu_upd_wpc;
    logic [1:0]  bpu_upd_half;
    logic [31:1] bpu_upd_target;

    logic        fence_i_busy;
    logic        wfi_sleep;
    logic        irq_pending;
    logic [3:0]  irq_cause;
    logic        wfi_wake;

    // Pure-FF backpressure: fq_cnt <= 2 guarantees max 2 + 1(returning) + 1(launched) = 4 <= 4!
    logic can_fetch_req, can_fetch;
    assign can_fetch_req = !redirect_r && !(ENABLE_BTB && btb_flush_r) && !fence_i_busy && !wfi_sleep && !dbg_halt_req_i && (fq_cnt <= 3'd2);
    assign ic_req_valid  = can_fetch_req;
    assign ic_req_va     = fetch_pc;
    assign can_fetch     = can_fetch_req && ic_req_ready;

    generate
        if (ENABLE_BTB) begin : g_bpu
            zeprv_bpu #(.ENABLE_BTB(1'b1), .ENTRIES(128)) u_bpu (
                .clk               (clk),
                .rst_n             (rst_n),
                .flush_all_i       (fence_i_icache_pulse || sfence_vma_pulse),
                .lookup_en_i       (can_fetch),
                .lookup_wpc_i      (fetch_pc[31:2]),
                .pred_valid_o      (bpu_pred_valid),
                .pred_strong_o     (bpu_pred_strong),
                .pred_half_o       (bpu_pred_half),
                .pred_target_o     (bpu_pred_target),
                .upd_valid_i       (bpu_upd_valid),
                .upd_wpc_i         (bpu_upd_wpc),
                .upd_half_i        (bpu_upd_half),
                .upd_taken_i       (bpu_upd_taken),
                .upd_pred_taken_i  (bpu_upd_pred_taken),
                .upd_pred_strong_i (bpu_upd_pred_strong),
                .upd_target_i      (bpu_upd_target)
            );
        end else begin : g_no_bpu
            assign bpu_pred_valid  = 1'b0;
            assign bpu_pred_strong = 1'b0;
            assign bpu_pred_half   = 2'd0;
            assign bpu_pred_target = 31'd0;
        end
    endgenerate

    wire btb_half_in_range = (bpu_pred_half[0] >= inflight_pc[1]);
    wire m1_push_valid     = ic_resp_valid && fetch_inflight && !redirect_r && !(ENABLE_BTB && btb_flush_r);
    wire btb_fire          = ENABLE_BTB && m1_push_valid && !ic_resp_fault && !ic_resp_err &&
                             bpu_pred_valid && btb_half_in_range;

    wire [31:0] next_fetch_pc = {fetch_pc[31:2] + 30'd1, 2'b00};

    // =========================================================================
    // 2B. Circular Ring Read (gw_mux4) & RVC Decompression -> Registered ID Stage
    // =========================================================================
    wire [1:0]  fq_head_p1 = fq_head + 2'd1;
    logic [31:0] w0_d;
    logic [15:0] w1_d_lo;
    logic [22:0] pt_head_lo;
    gw_mux4 #(.W(32)) u_fq_w0_mux  (.sel(fq_head),    .d0(fq_d[0]),       .d1(fq_d[1]),       .d2(fq_d[2]),       .d3(fq_d[3]),       .y(w0_d));
    gw_mux4 #(.W(16)) u_fq_w1_mux  (.sel(fq_head_p1), .d0(fq_d[0][15:0]), .d1(fq_d[1][15:0]), .d2(fq_d[2][15:0]), .d3(fq_d[3][15:0]), .y(w1_d_lo));
    gw_mux4 #(.W(23)) u_pt_rd_mux  (.sel(pt_head),    .d0(pt_mem[0]),     .d1(pt_mem[1]),     .d2(pt_mem[2]),     .d3(pt_mem[3]),     .y(pt_head_lo));

    wire        w0_v       = (fq_cnt != 3'd0);
    wire        w1_v       = (fq_cnt >= 3'd2);
    wire        w0_hi_only = fq_hi_only[fq_head] || w0_hi_only_r;
    wire        w0_lo_only = fq_lo_only[fq_head];
    wire        w1_lo_only = fq_lo_only[fq_head_p1];

    wire [15:0] hw0       = w0_hi_only ? w0_d[31:16] : w0_d[15:0];
    wire [15:0] hw1       = w0_hi_only ? w1_d_lo     : w0_d[31:16];
    wire        hw0_fault = fq_fault[fq_head];
    wire        hw0_err   = fq_err[fq_head];
    wire        hw1_fault = w0_hi_only ? fq_fault[fq_head_p1] : 1'b0;
    wire        hw1_err   = w0_hi_only ? fq_err[fq_head_p1]   : 1'b0;
    wire        hw0_pred  = w0_hi_only ? fq_pred_hi[fq_head]  : fq_pred_lo[fq_head];
    wire        hw1_pred  = w0_hi_only ? fq_pred_lo[fq_head_p1] : fq_pred_hi[fq_head];

    wire [32:0] rvc0_dec     = decode_rvc(hw0);
    wire [31:0] rvc0_inst32  = rvc0_dec[31:0];
    wire        rvc0_illegal = rvc0_dec[32];

    wire        f0_is_c_fast   = (hw0[1:0] != 2'b11);
    wire        f0_btb_bogus   = ENABLE_BTB && !hw0_fault && !hw0_err && !f0_is_c_fast && hw0_pred;
    wire        f0_is_1hw      = hw0_fault || hw0_err || f0_is_c_fast || f0_btb_bogus;
    wire [1:0]  f0_hw_len      = f0_is_1hw ? 2'd1 : 2'd2;
    wire        f0_need_w1     = w0_hi_only && !f0_is_1hw;
    wire        f0_have_hw     = w0_v && (!f0_need_w1 || w1_v);
    wire        f0_ifault_hi   = !hw0_fault && f0_need_w1 && w1_v && hw1_fault;
    wire        f0_ierr_hi     = !hw0_err   && f0_need_w1 && w1_v && hw1_err;
    wire        f0_ifault      = hw0_fault || f0_ifault_hi;
    wire        f0_ierr        = hw0_err   || f0_ierr_hi;
    wire        f0_rvc_ill     = f0_is_c_fast && rvc0_illegal && !f0_ifault && !f0_ierr;
    wire [31:0] f0_inst        = f0_btb_bogus ? 32'h0000_0013 : (f0_is_c_fast ? rvc0_inst32 : {hw1, hw0});

    wire        f0_pred_taken  = ENABLE_BTB && (f0_is_1hw ? hw0_pred : hw1_pred);
    wire        f0_pred_strong = ENABLE_BTB && (f0_need_w1 ? fq_pred_str[fq_head_p1] : fq_pred_str[fq_head]);
    wire [22:0] f0_pred_target = pt_head_lo;

    wire f1_is_rvc = 1'b0, f1_have_hw = 1'b0, f1_ifault = 1'b0, f1_ifault_hi = 1'b0;
    wire f1_ierr = 1'b0, f1_ierr_hi = 1'b0, f1_rvc_ill = 1'b0;
    wire [31:0] f1_inst = 32'd0, f1_raw_inst = 32'd0;

    // Registered ID Stage Buffers (breaks 25-level IFQ->RVC->RV32Dec->IFQ_CNT path into two ~7-level stages!)
    logic        id0_valid, id0_is_rvc, id0_ifault, id0_ifault_hi, id0_ierr, id0_ierr_hi, id0_rvc_ill;
    logic [31:0] id0_pc, id0_inst;
    logic        id0_pred_taken, id0_pred_strong, id0_btb_bogus;
    logic [22:0] id0_pred_target;

    logic        id1_valid, id1_is_rvc, id1_ifault, id1_ifault_hi, id1_ierr, id1_ierr_hi, id1_rvc_ill;
    logic [31:0] id1_pc, id1_inst, id1_raw_inst;

    // Aliases for ID / Issue Stage (reads purely from registered id0/id1 FFs!)
    logic        s0_have_hw, s0_is_rvc, s0_ifault, s0_ifault_hi, s0_ierr, s0_ierr_hi, s0_rvc_ill;
    logic [31:0] s0_pc, s0_inst;
    assign s0_have_hw   = id0_valid;
    assign s0_pc        = id0_pc;
    assign s0_inst      = id0_inst;
    assign s0_is_rvc    = id0_is_rvc;
    assign s0_ifault    = id0_ifault;
    assign s0_ifault_hi = id0_ifault_hi;
    assign s0_ierr      = id0_ierr;
    assign s0_ierr_hi   = id0_ierr_hi;
    assign s0_rvc_ill   = id0_rvc_ill;

    logic        s1_have_hw, s1_is_rvc, s1_ifault, s1_ierr, s1_rvc_ill;
    logic [31:0] s1_pc, s1_inst;
    assign s1_have_hw = DUAL_ISSUE && id1_valid;
    assign s1_pc      = id1_pc;
    assign s1_inst    = id1_inst;
    assign s1_is_rvc  = id1_is_rvc;
    assign s1_ifault  = id1_ifault;
    assign s1_ierr    = id1_ierr;
    assign s1_rvc_ill = id1_rvc_ill;

    // Decode Helper Struct
    typedef struct packed {
        logic [4:0]  rs1;
        logic [4:0]  rs2;
        logic [4:0]  rd;
        logic [31:0] imm;
        alu_op_t     alu_op;
        logic        use_imm;
        logic        use_pc;
        logic        rd_we;
        logic        is_branch;
        logic        is_jal;
        logic        is_jalr;
        logic        is_load;
        logic        is_store;
        logic        is_amo;
        logic        is_muldiv;
        logic        is_csr;
        logic        is_ecall;
        logic        is_ebreak;
        logic        is_mret;
        logic        is_sret;
        logic        is_wfi;
        logic        is_fence_i;
        logic        is_sfence;
        logic        illegal;
        logic        p1_eligible; // Eligible for Dual-Issue Pipe 1!
    } dec_t;

    function automatic dec_t decode_inst(input logic [31:0] ins, input logic rvc_ill);
        dec_t d;
        logic [6:0] op;
        logic [2:0] f3;
        logic [6:0] f7;
        op = ins[6:0];
        f3 = ins[14:12];
        f7 = ins[31:25];

        d         = '0;
        d.rs1     = ins[19:15];
        d.rs2     = ins[24:20];
        d.rd      = ins[11:7];
        d.alu_op  = ALU_ADD;
        d.illegal = rvc_ill;

        if (!rvc_ill) begin
            case (op)
                OP_LUI: begin
                    d.imm         = {ins[31:12], 12'd0};
                    d.alu_op      = ALU_ADD; // rs1=x0 -> 0 + imm == imm!
                    d.use_imm     = 1'b1;
                    d.rd_we       = 1'b1;
                    d.rs1         = 5'd0;
                    d.rs2         = 5'd0;
                    d.p1_eligible = 1'b1;
                end
                OP_AUIPC: begin
                    d.imm         = {ins[31:12], 12'd0};
                    d.alu_op      = ALU_ADD;
                    d.use_pc      = 1'b1;
                    d.use_imm     = 1'b1;
                    d.rd_we       = 1'b1;
                    d.rs1         = 5'd0;
                    d.rs2         = 5'd0;
                    d.p1_eligible = 1'b1;
                end
                OP_JAL: begin
                    d.imm    = {{12{ins[31]}}, ins[19:12], ins[20], ins[30:21], 1'b0};
                    d.is_jal = 1'b1;
                    d.rd_we  = 1'b1;
                    d.rs1    = 5'd0;
                    d.rs2    = 5'd0;
                end
                OP_JALR: begin
                    if (f3 != 3'b000) d.illegal = 1'b1;
                    d.imm     = {{20{ins[31]}}, ins[31:20]};
                    d.is_jalr = 1'b1;
                    d.rd_we   = 1'b1;
                    d.rs2     = 5'd0;
                end
                OP_BRANCH: begin
                    if (f3 == 3'b010 || f3 == 3'b011) d.illegal = 1'b1;
                    d.imm       = {{20{ins[31]}}, ins[7], ins[30:25], ins[11:8], 1'b0};
                    d.alu_op    = ALU_SUB; // Share Pipe 0 ALU subtractor for BLT/BGE/BLTU/BGEU!
                    d.is_branch = 1'b1;
                    d.rd        = 5'd0;
                end
                OP_LOAD: begin
                    if (f3 == 3'b011 || f3 == 3'b110 || f3 == 3'b111) d.illegal = 1'b1;
                    d.imm     = {{20{ins[31]}}, ins[31:20]};
                    d.is_load = 1'b1;
                    d.rd_we   = 1'b1;
                    d.rs2     = 5'd0;
                end
                OP_STORE: begin
                    if (f3 != 3'b000 && f3 != 3'b001 && f3 != 3'b010) d.illegal = 1'b1;
                    d.imm      = {{20{ins[31]}}, ins[31:25], ins[11:7]};
                    d.is_store = 1'b1;
                    d.rd       = 5'd0;
                end
                OP_OP_IMM: begin
                    d.imm         = {{20{ins[31]}}, ins[31:20]};
                    d.use_imm     = 1'b1;
                    d.rd_we       = 1'b1;
                    d.rs2         = 5'd0;
                    d.p1_eligible = 1'b1;
                    case (f3)
                        3'b000: d.alu_op = ALU_ADD;
                        3'b010: d.alu_op = ALU_SLT;
                        3'b011: d.alu_op = ALU_SLTU;
                        3'b100: d.alu_op = ALU_XOR;
                        3'b110: d.alu_op = ALU_OR;
                        3'b111: d.alu_op = ALU_AND;
                        3'b001: begin
                            d.alu_op = ALU_SLL;
                            if (f7 != 7'b0000000) d.illegal = 1'b1;
                        end
                        3'b101: begin
                            if (f7 == 7'b0000000)      d.alu_op = ALU_SRL;
                            else if (f7 == 7'b0100000) d.alu_op = ALU_SRA;
                            else                       d.illegal = 1'b1;
                        end
                    endcase
                end
                OP_OP: begin
                    d.rd_we = 1'b1;
                    if (f7 == 7'b0000001) begin
                        d.is_muldiv = 1'b1;
                    end else if (f7 == 7'b0000000 || f7 == 7'b0100000) begin
                        d.p1_eligible = 1'b1;
                        case ({f7[5], f3})
                            4'b0_000: d.alu_op = ALU_ADD;
                            4'b1_000: d.alu_op = ALU_SUB;
                            4'b0_001: d.alu_op = ALU_SLL;
                            4'b0_010: d.alu_op = ALU_SLT;
                            4'b0_011: d.alu_op = ALU_SLTU;
                            4'b0_100: d.alu_op = ALU_XOR;
                            4'b0_101: d.alu_op = ALU_SRL;
                            4'b1_101: d.alu_op = ALU_SRA;
                            4'b0_110: d.alu_op = ALU_OR;
                            4'b0_111: d.alu_op = ALU_AND;
                            default:  d.illegal = 1'b1;
                        endcase
                    end else begin
                        d.illegal = 1'b1;
                    end
                end
                OP_MISC_MEM: begin
                    d.rs1 = 5'd0; d.rs2 = 5'd0; d.rd = 5'd0;
                    if (f3 == 3'b001)      d.is_fence_i = 1'b1;
                    else if (f3 == 3'b000) ; // FENCE = NOP in in-order single-hart core
                    else                   d.illegal = 1'b1;
                end
                OP_AMO: begin
                    if (f3 != 3'b010) begin
                        d.illegal = 1'b1;
                    end else begin
                        case (ins[31:27])
                            AMO_LR: begin
                                if (d.rs2 != 5'd0) d.illegal = 1'b1;
                                d.is_amo = 1'b1;
                                d.rd_we  = 1'b1;
                            end
                            AMO_SC, AMO_SWAP, AMO_ADD, AMO_XOR, AMO_AND,
                            AMO_OR, AMO_MIN, AMO_MAX, AMO_MINU, AMO_MAXU: begin
                                d.is_amo = 1'b1;
                                d.rd_we  = 1'b1;
                            end
                            default: d.illegal = 1'b1;
                        endcase
                    end
                end
                OP_SYSTEM: begin
                    if (f3 == 3'b000) begin
                        if (ins == 32'h0000_0073)      begin d.is_ecall  = 1'b1; d.rs1 = 5'd0; d.rs2 = 5'd0; d.rd = 5'd0; end
                        else if (ins == 32'h0010_0073) begin d.is_ebreak = 1'b1; d.rs1 = 5'd0; d.rs2 = 5'd0; d.rd = 5'd0; end
                        else if (ins == 32'h3020_0073) begin d.is_mret   = 1'b1; d.rs1 = 5'd0; d.rs2 = 5'd0; d.rd = 5'd0; end
                        else if (ins == 32'h1020_0073) begin d.is_sret   = 1'b1; d.rs1 = 5'd0; d.rs2 = 5'd0; d.rd = 5'd0; end
                        else if (ins == 32'h1050_0073) begin d.is_wfi    = 1'b1; d.rs1 = 5'd0; d.rs2 = 5'd0; d.rd = 5'd0; end
                        else if (f7 == 7'b0001001 && d.rd == 5'd0) begin d.is_sfence = 1'b1; end
                        else d.illegal = 1'b1;
                    end else if (f3 != 3'b100) begin
                        d.is_csr = 1'b1;
                        d.rd_we  = 1'b1;
                        d.imm    = {27'd0, ins[19:15]}; // zimm for CSRRWI/SI/CI
                        if (f3[2]) d.rs1 = 5'd0;
                        d.rs2 = 5'd0;
                    end else begin
                        d.illegal = 1'b1;
                    end
                end
                default: d.illegal = 1'b1;
            endcase
        end
        if (d.illegal) begin
            d.rd_we       = 1'b0;
            d.p1_eligible = 1'b0;
        end
        return d;
    endfunction

    dec_t dec0, dec1;
    assign dec0 = decode_inst(s0_inst, s0_rvc_ill);
    assign dec1 = DUAL_ISSUE ? decode_inst(s1_inst, s1_rvc_ill) : '0;

    // =========================================================================
    // 4. Pipeline Stage Registers (ID->EX, EX->MEM, MEM->WB)
    // =========================================================================
    // EX Stage (Pipe 0 + Optional Pipe 1)
    logic        ex0_valid;
    logic [31:0] ex0_pc;
    logic [11:0] ex0_csr_addr; // Also holds ex0_amo_op = [11:7] -> replaces 32-FF ex0_raw_inst (-90 LUT4)!
    logic        ex0_is_rvc;
    logic [2:0]  ex0_f3;
    logic        ex0_csr_we;
    dec_t        ex0_dec;
    wire [4:0]   ex0_amo_op = ex0_csr_addr[11:7]; // AMO funct5 == inst[31:27] == csr_addr[11:7]!
    logic        ex0_ifault, ex0_ifault_hi, ex0_ierr, ex0_ierr_hi;
    logic        ex0_pred_taken, ex0_pred_strong, ex0_btb_bogus;
    logic [22:0] ex0_pred_target;

    logic        ex1_valid;
    logic [31:0] ex1_pc;
    dec_t        ex1_dec;

    // MEM Stage (Pipe 0 + Optional Pipe 1)
    logic        mem0_valid, mem0_wait_dc;
    logic        mem0_no_instret;
    logic [4:0]  mem0_rd;
    logic        mem0_rd_we;
    logic [31:0] mem0_alu_res;
    logic        mem0_is_load, mem0_is_store, mem0_is_amo, mem0_amo_is_lr;
    logic        mem0_load_misalign, mem0_store_misalign;
    logic [2:0]  mem0_f3;
    logic [1:0]  mem0_addr_lo, mem0_wb_sel;
    logic [31:0] mem0_pc, mem0_va;

    logic        mem1_valid;
    logic [4:0]  mem1_rd;
    logic        mem1_rd_we;
    logic [31:0] mem1_res;

    // WB Stage (Pipe 0 + Optional Pipe 1)
    logic        wb0_valid, wb0_rd_we, wb0_no_instret;
    logic [4:0]  wb0_rd;
    logic [31:0] wb0_wdata;

    logic        wb1_valid, wb1_rd_we;
    logic [4:0]  wb1_rd;
    logic [31:0] wb1_wdata;

    // =========================================================================
    // 5. Register File (Direct raw instruction fields -> ZERO decode_inst delay!)
    // =========================================================================
    logic [4:0]  s0_rs1_raw, s0_rs2_raw, s0_rs1_eff, s0_rs2_eff;
    logic [4:0]  s0_op5;
    logic        s0_uses_rs1, s0_uses_rs2;
    assign s0_rs1_raw  = s0_inst[19:15];
    assign s0_rs2_raw  = s0_inst[24:20];
    assign s0_op5      = s0_inst[6:2];
    assign s0_uses_rs1 = (s0_op5 != 5'b01101) && (s0_op5 != 5'b00101) && (s0_op5 != 5'b11011) &&
                         (s0_op5 != 5'b00011) && !(s0_op5 == 5'b11100 && s0_inst[14]);
    assign s0_uses_rs2 = (s0_op5 == 5'b11000) || (s0_op5 == 5'b01000) ||
                         (s0_op5 == 5'b01100) || (s0_op5 == 5'b01011);
    assign s0_rs1_eff  = s0_uses_rs1 ? s0_rs1_raw : 5'd0;
    assign s0_rs2_eff  = s0_uses_rs2 ? s0_rs2_raw : 5'd0;

    logic [31:0] rf_r1_p0, rf_r2_p0, rf_r1_p1, rf_r2_p1;
    logic [31:0] rf_q1_ram, rf_q2_ram, rf_byp1_data, rf_byp2_data;
    logic        rf_byp1_en, rf_byp2_en;
    logic        stall_id, stall_ex, stall_mem;

    zeprv_rf #(.DUAL_ISSUE(DUAL_ISSUE)) u_rf (
        .clk        (clk),
        .rst_n      (rst_n),
        .rd_en      (!stall_id),
        .rs1_p0_i   (s0_rs1_raw),
        .rs2_p0_i   (s0_rs2_raw),
        .rdata1_p0_o(rf_r1_p0),
        .rdata2_p0_o(rf_r2_p0),
        .q1_ram_o   (rf_q1_ram),
        .q2_ram_o   (rf_q2_ram),
        .byp1_en_o  (rf_byp1_en),
        .byp2_en_o  (rf_byp2_en),
        .byp1_data_o(rf_byp1_data),
        .byp2_data_o(rf_byp2_data),
        .rs1_p1_i   (s1_inst[19:15]),
        .rs2_p1_i   (s1_inst[24:20]),
        .rdata1_p1_o(rf_r1_p1),
        .rdata2_p1_o(rf_r2_p1),
        .we_p0_i    (wb0_valid && wb0_rd_we),
        .waddr_p0_i (wb0_rd),
        .wdata_p0_i (wb0_wdata),
        .we_p1_i    (DUAL_ISSUE && wb1_valid && wb1_rd_we),
        .waddr_p1_i (wb1_rd),
        .wdata_p1_i (wb1_wdata)
    );

    // Effective EX valid (squashed immediately by registered redirect_r!)
    logic ex0_eff_valid, ex1_eff_valid;
    assign ex0_eff_valid = ex0_valid && !redirect_r;
    assign ex1_eff_valid = ex1_valid && !redirect_r;

    // =========================================================================
    // 6. Hazard Detection & Dual-Issue Scoreboard (ID Stage - decoupled from decode_inst!)
    // =========================================================================
    logic ex0_is_load_like;
    assign ex0_is_load_like = ex0_eff_valid && (ex0_dec.is_load || ex0_dec.is_amo || ex0_dec.is_muldiv);

    logic load_use_s0;
    assign load_use_s0 = ex0_is_load_like && ex0_dec.rd_we && (ex0_dec.rd != 5'd0) &&
                         ((s0_rs1_eff == ex0_dec.rd) || (s0_rs2_eff == ex0_dec.rd));

    // Serialize CSR / AMO / FENCE.I / SFENCE.VMA / MRET / SRET / WFI so architectural state & shared ALU0 are clean
    logic s0_is_serial;
    assign s0_is_serial = dec0.is_csr || dec0.is_amo || dec0.is_fence_i || dec0.is_sfence ||
                          dec0.is_mret || dec0.is_sret || dec0.is_wfi ||
                          dec0.is_ecall || dec0.is_ebreak || dec0.illegal || s0_ifault || s0_ierr;

    logic pipe_busy_for_serial;
    assign pipe_busy_for_serial = s0_is_serial && (ex0_eff_valid || mem0_valid || wb0_valid || wb1_valid);

    // Slot 0 can issue? (mem0 load-use stall is already enforced by stall_mem -> stall_ex!)
    logic s0_can_issue;
    assign s0_can_issue = s0_have_hw && !redirect_r && !fence_i_busy && !wfi_sleep &&
                          !dbg_halt_req_i && !load_use_s0 && !pipe_busy_for_serial;

    // Slot 1 Dual-Issue Scoreboard (only when DUAL_ISSUE=1)
    logic s1_raw_s0, s1_waw_s0, s1_load_use;
    assign s1_raw_s0   = dec0.rd_we && (dec0.rd != 5'd0) &&
                         ((dec1.rs1 == dec0.rd) || (dec1.rs2 == dec0.rd));
    assign s1_waw_s0   = dec0.rd_we && dec1.rd_we && (dec0.rd != 5'd0) && (dec1.rd == dec0.rd);
    assign s1_load_use = ex0_is_load_like && ex0_dec.rd_we && (ex0_dec.rd != 5'd0) &&
                         ((dec1.rs1 == ex0_dec.rd) || (dec1.rs2 == ex0_dec.rd));

    logic s0_blocks_pair;
    assign s0_blocks_pair = s0_is_serial || dec0.is_branch || dec0.is_jal || dec0.is_jalr ||
                            dec0.is_muldiv || dec0.is_amo || dec0.is_load || dec0.is_store;

    logic s1_can_issue;
    assign s1_can_issue = DUAL_ISSUE && s0_can_issue && s1_have_hw &&
                          !s0_blocks_pair && dec1.p1_eligible && !dec1.illegal &&
                          !s1_ifault && !s1_ierr && !s1_raw_s0 && !s1_waw_s0 && !s1_load_use;

    // =========================================================================
    // 7. EX Stage: Pre-Computed Forwarding, ALU0/ALU1, Branch/Jump, MulDiv, CSR
    // =========================================================================
    typedef enum logic [2:0] {
        FWD_ZERO = 3'd0,
        FWD_RF   = 3'd1,
        FWD_MEM0 = 3'd2,
        FWD_WB0  = 3'd3,
        FWD_MEM1 = 3'd4,
        FWD_WB1  = 3'd5
    } fwd_sel_t;

    fwd_sel_t ex0_fwd1_r, ex0_fwd2_r, ex1_fwd1_r, ex1_fwd2_r;
    logic     ex0_fwd1_ram_r, ex0_fwd2_ram_r; // Pre-decoded (fwd==FWD_RF && !use_pc/imm) -> 1 LUT3 for alu0_a/b_from_ram!

    function automatic logic [31:0] pick_fwd(
        input fwd_sel_t    sel,
        input logic [31:0] rf_v,
        input logic [31:0] m0_d,
        input logic [31:0] m1_d,
        input logic [31:0] w0_d,
        input logic [31:0] w1_d
    );
        case (sel)
            FWD_ZERO: return 32'd0;
            FWD_MEM0: return m0_d;
            FWD_WB0:  return w0_d;
            FWD_MEM1: return DUAL_ISSUE ? m1_d : rf_v;
            FWD_WB1:  return DUAL_ISSUE ? w1_d : rf_v;
            default:  return rf_v;
        endcase
    endfunction

    // Unified Late-Arrival BSRAM + Native MUX4 Operand Muxes (2 LUT levels instead of 4, -96 LUT & -4.5 ns!)
    // Invariant: use_pc (AUIPC) => rs1=x0 (ex0_fwd1_r==0); use_imm (LUI/AUIPC/OP_IMM) => rs2=x0 (ex0_fwd2_r==0)!
    wire [1:0] alu0_sel1 = dc_amo_calc_en ? 2'd0 : ex0_fwd1_r[1:0];
    wire [1:0] alu0_sel2 = dc_amo_calc_en ? 2'd0 : ex0_fwd2_r[1:0];
    wire [31:0] alu0_a_d0 = dc_amo_calc_en ? dc_amo_old : (ex0_dec.use_pc  ? ex0_pc      : 32'd0);
    wire [31:0] alu0_b_d0 = dc_amo_calc_en ? dc_amo_src : (ex0_dec.use_imm ? ex0_dec.imm : 32'd0);
    wire [31:0] ex1_rs1_v = 32'd0, ex1_rs2_v = 32'd0;

    // Pipe 0 Shared ALU + Branch Compare + D-Cache AMO RMW (late-arrival rf_q*_ram -> 1 LUT3 to ALU!)
    logic [31:0] alu0_a, alu0_b, alu0_res;
    logic        alu0_is_sub, alu0_lt_u, alu0_lt_s;
    logic [32:0] alu0_sum_ext;
    logic        ex0_is_shift, ex0_use_md;

    alu_op_t alu0_op_eff, amo_alu_op;
    always_comb begin
        if (dc_amo_op[4]) amo_alu_op = ALU_SUB;
        else case (dc_amo_op[3:0])
            4'b0000: amo_alu_op = ALU_ADD;
            4'b0100: amo_alu_op = ALU_XOR;
            4'b1100: amo_alu_op = ALU_AND;
            4'b1000: amo_alu_op = ALU_OR;
            default: amo_alu_op = ALU_PASS;
        endcase
    end

    wire        alu0_a_from_ram = !dc_amo_calc_en && ex0_fwd1_ram_r && !rf_byp1_en;
    wire        alu0_b_from_ram = !dc_amo_calc_en && ex0_fwd2_ram_r && !rf_byp2_en;
    logic [31:0] alu0_a_nonram, alu0_b_nonram;
    gw_mux4_split #(.W(32)) u_alu0_a_nonram (
        .sel_top(alu0_sel1[1]), .sel_lo(alu0_sel1[0]), .sel_hi(ex0_fwd1_r[0]),
        .d0(alu0_a_d0), .d1(rf_byp1_data), .d2(mem0_alu_res), .d3(wb0_wdata), .y(alu0_a_nonram)
    );
    gw_mux4_split #(.W(32)) u_alu0_b_nonram (
        .sel_top(alu0_sel2[1]), .sel_lo(alu0_sel2[0]), .sel_hi(ex0_fwd2_r[0]),
        .d0(alu0_b_d0), .d1(rf_byp2_data), .d2(mem0_alu_res), .d3(wb0_wdata), .y(alu0_b_nonram)
    );
    assign alu0_op_eff  = dc_amo_calc_en ? amo_alu_op : ex0_dec.alu_op;
    gw_mux2_fast #(.W(32)) u_alu0_a_mux (.sel(alu0_a_from_ram), .d0(alu0_a_nonram), .d1(rf_q1_ram), .y(alu0_a));
    gw_mux2_fast #(.W(32)) u_alu0_b_mux (.sel(alu0_b_from_ram), .d0(alu0_b_nonram), .d1(rf_q2_ram), .y(alu0_b));
    assign alu0_is_sub  = (dc_amo_calc_en && dc_amo_op[4]) ||
                          (!dc_amo_calc_en && ((ex0_dec.alu_op == ALU_SUB) || (ex0_dec.alu_op == ALU_SLT) || (ex0_dec.alu_op == ALU_SLTU)));
    assign alu0_sum_ext = alu0_is_sub ? ({1'b0, alu0_a} - {1'b0, alu0_b}) : ({1'b0, alu0_a} + {1'b0, alu0_b});
    assign alu0_lt_u    = alu0_sum_ext[32];
    assign alu0_lt_s    = (alu0_a[31] != alu0_b[31]) ? alu0_a[31] : alu0_sum_ext[31];
    assign ex0_is_shift = (ex0_dec.alu_op == ALU_SLL) || (ex0_dec.alu_op == ALU_SRL) || (ex0_dec.alu_op == ALU_SRA);
    assign ex0_use_md   = ex0_dec.is_muldiv;

    // 1-Cycle Unified Behavioral 36x36 DSP Barrel Shifter (0 bitrev32, 0 s16 mux, 0 fmask!)
    // SLL: P[31:0] = rs1 * (1 << shamt); SRL/SRA: P[63:32] = ext(rs1) * (1 << (32 - shamt))
    wire        sh_left    = (ex0_dec.alu_op == ALU_SLL);
    wire        sh_arith   = (ex0_dec.alu_op == ALU_SRA);
    wire [5:0]  sh_amt_eff = sh_left ? {1'b0, alu0_b[4:0]} : (6'd32 - {1'b0, alu0_b[4:0]});
    wire [35:0] sh_pow2    = 36'd1 << sh_amt_eff;
    wire signed [35:0] sh_a = {{4{sh_arith & alu0_a[31]}}, alu0_a};
    wire signed [35:0] sh_b = sh_pow2;
    (* syn_multstyle = "dsp" *) logic signed [71:0] sh_prod;
    assign sh_prod         = sh_a * sh_b;
    wire [31:0] dsp_sh_res = sh_left ? sh_prod[31:0] : sh_prod[63:32];

    // AMO never uses barrel shifter or SLT -> bypass dsp_sh_res completely (severs 8.5 ns DSP->u_dcache false path!)
    wire        amo_lt       = dc_amo_op[3] ? alu0_lt_u : alu0_lt_s;
    wire        amo_pick_old = dc_amo_op[2] ? !amo_lt : amo_lt;
    wire [31:0] amo_alu_res  = (dc_amo_op[3:0] == 4'b0000) ? alu0_sum_ext[31:0] : alu0_logic_res;
    assign dc_amo_res        = dc_amo_op[4] ? (amo_pick_old ? dc_amo_old : dc_amo_src) : amo_alu_res;

    // 1-LUT4-per-bit Logic Unit + Late-Arrival DSP Shifter Mux (1 LUT3 after dsp_sh_res -> -6.6 ns!)
    logic [1:0]  alu0_lop, alu0_grp;
    logic [31:0] alu0_logic_res;
    always_comb begin
        alu0_lop = 2'd0;
        alu0_grp = 2'd0;
        case (alu0_op_eff)
            ALU_ADD, ALU_SUB:   alu0_grp = 2'd0;
            ALU_XOR:            begin alu0_grp = 2'd1; alu0_lop = 2'd0; end
            ALU_OR:             begin alu0_grp = 2'd1; alu0_lop = 2'd1; end
            ALU_AND:            begin alu0_grp = 2'd1; alu0_lop = 2'd2; end
            ALU_PASS:           begin alu0_grp = 2'd1; alu0_lop = 2'd3; end
            ALU_SLL, ALU_SRL,
            ALU_SRA:            alu0_grp = 2'd2;
            default:            alu0_grp = 2'd3; // SLT / SLTU
        endcase
    end
    always_comb begin
        case (alu0_lop)
            2'd0:    alu0_logic_res = alu0_a ^ alu0_b;
            2'd1:    alu0_logic_res = alu0_a | alu0_b;
            2'd2:    alu0_logic_res = alu0_a & alu0_b;
            default: alu0_logic_res = alu0_b;
        endcase
    end
    wire alu0_slt_bit = (alu0_op_eff == ALU_SLT) ? alu0_lt_s : alu0_lt_u;
    always_comb begin
        case (alu0_grp)
            2'd0:    alu0_res = alu0_sum_ext[31:0];
            2'd1:    alu0_res = alu0_logic_res;
            2'd2:    alu0_res = dsp_sh_res;
            default: alu0_res = {31'd0, alu0_slt_bit};
        endcase
    end

    logic [31:0] alu1_a, alu1_b, alu1_res;
    assign alu1_a   = ex1_dec.use_pc  ? ex1_pc      : ex1_rs1_v;
    assign alu1_b   = ex1_dec.use_imm ? ex1_dec.imm : ex1_rs2_v;
    assign alu1_res = DUAL_ISSUE ? exec_alu(ex1_dec.alu_op, alu1_a, alu1_b) : 32'd0;

    // Pipe 0 Branch / Jump Resolver: 1-LUT4 exact branch compare after alu0_sum_ext[32]!
    // Mathematical identity: (a <s b) == (a <u b) ^ (a[31] ^ b[31]) -> pre-computed MSB parity!
    logic br_eq, br_cond;
    assign br_eq = (alu0_a == alu0_b);
    wire br_lt_pol   = ex0_f3[0] ^ (!ex0_f3[1] && (alu0_a[31] ^ alu0_b[31]));
    wire br_lt_taken = alu0_sum_ext[32] ^ br_lt_pol;
    wire br_eq_taken = ex0_f3[0] ^ br_eq;
    assign br_cond   = ex0_f3[2] ? br_lt_taken : br_eq_taken;

    // Shared EX Address Adder (reuses alu0_a directly -> deletes 195+ duplicate LUTs!)
    logic [31:0] ex0_addr_base, ex0_addr_sum;
    assign ex0_addr_base = (ex0_dec.is_branch || ex0_dec.is_jal) ? ex0_pc : alu0_a;
    assign ex0_addr_sum  = ex0_addr_base + ex0_dec.imm;

    // ONE shared 30-bit adder computes ex0_pc+2, ex0_pc+4, & link PC
    wire [29:0]  ex0_pc_hi_p1 = ex0_pc[31:2] + 30'd1;
    logic [31:0] ex0_pc_p2, ex0_link_pc;
    logic [31:0] br_target, jalr_target, ex0_actual_target, ex0_pred_target_full;
    logic        ex0_take_br, ex0_mispred_t, ex0_mispred_nt;
    assign ex0_pc_p2            = ex0_pc[1] ? {ex0_pc_hi_p1, 2'b00} : {ex0_pc[31:2], 2'b10};
    assign ex0_link_pc          = ex0_is_rvc ? ex0_pc_p2 : {ex0_pc_hi_p1, ex0_pc[1:0]};
    assign br_target            = ex0_addr_sum;
    assign jalr_target          = ex0_addr_sum & 32'hFFFF_FFFE;
    assign ex0_actual_target    = ex0_dec.is_jalr ? jalr_target : br_target;
    assign ex0_pred_target_full = {ex0_pc[31:24], ex0_pred_target, 1'b0};
    assign ex0_take_br          = ex0_eff_valid && !ex0_ifault && !ex0_ierr && !ex0_dec.illegal &&
                                  ((ex0_dec.is_branch && br_cond) || ex0_dec.is_jal || ex0_dec.is_jalr);
    assign ex0_mispred_t        = ex0_take_br && (!ENABLE_BTB || !ex0_pred_taken || (ex0_actual_target != ex0_pred_target_full));
    assign ex0_mispred_nt    = ENABLE_BTB && ex0_eff_valid && !ex0_ifault && !ex0_ierr && !ex0_dec.illegal &&
                               ex0_pred_taken && !ex0_take_br &&
                               !(ex0_use_md && !md_done) && !(ex0_dec.is_csr && !csr_done);

    // BPU Update in EX (shares ex0_pc_p2 -> saves 31-bit adder!)
    logic [31:0] bpu_upd_end_pc;
    assign bpu_upd_end_pc      = (ex0_is_rvc || ex0_btb_bogus) ? ex0_pc : ex0_pc_p2;
    assign bpu_upd_valid       = ENABLE_BTB && ex0_eff_valid && !stall_ex && !mem0_trap_fire && !ex0_trap_fire &&
                                 !ex0_ifault && !ex0_ierr && !ex0_dec.illegal &&
                                 (ex0_dec.is_branch || ex0_dec.is_jal || ex0_dec.is_jalr || ex0_pred_taken);
    assign bpu_upd_wpc         = DUAL_ISSUE ? {1'b0, bpu_upd_end_pc[31:3]} : bpu_upd_end_pc[31:2];
    assign bpu_upd_half        = DUAL_ISSUE ? bpu_upd_end_pc[2:1] : {1'b0, bpu_upd_end_pc[1]};
    assign bpu_upd_taken       = ex0_take_br;
    assign bpu_upd_pred_taken  = ex0_pred_taken;
    assign bpu_upd_pred_strong = ex0_pred_strong;
    assign bpu_upd_target      = ex0_actual_target[31:1];

    // Forward-declared trap signals used in EX/MulDiv
    logic        mem0_trap_fire;
    logic [3:0]  mem0_trap_cause;
    logic [31:0] mem0_trap_tval;
    logic        ex0_trap_fire;

    // Shared Iterative Execution Unit (RV32M MulDiv) — gate md_start on !mem0_wait_dc (FF) to sever u_dcache->u_muldiv!
    logic        md_start, md_ready, md_done, md_busy;
    logic [31:0] md_res;
    assign md_start = ex0_eff_valid && ex0_use_md && !md_busy && !mem0_wait_dc && ex0_sys_ready && !ex0_trap_fire;

    zeprv_muldiv u_muldiv (
        .clk        (clk),
        .rst_n      (rst_n),
        .valid_i    (md_start),
        .flush_i    (mem0_trap_fire),
        .op_i       (ex0_f3),
        .a_i        (alu0_a),
        .b_i        (alu0_b),
        .ready_o    (md_ready),
        .done_o     (md_done),
        .result_o   (md_res)
    );

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)            md_busy <= 1'b0;
        else if (mem0_trap_fire || md_done) md_busy <= 1'b0;
        else if (md_start)     md_busy <= 1'b1;
    end

    // Effective LSU Address & Fast 2-bit Misalignment Checks (AMO sets imm=0 -> shares ex0_addr_sum directly!)
    wire [31:0] ex0_lsu_addr = ex0_addr_sum;
    wire [1:0]  ex0_lsu_lo   = alu0_a[1:0] + ex0_dec.imm[1:0];

    wire ex0_ls_bad         = (ex0_f3[1:0] == 2'b01 && ex0_lsu_lo[0]) || (ex0_f3[1:0] == 2'b10 && ex0_lsu_lo != 2'b00);
    wire ex0_amo_bad        = ex0_dec.is_amo && (ex0_lsu_lo != 2'b00);
    wire ex0_load_misalign  = (ex0_dec.is_load  && ex0_ls_bad) || (ex0_amo_bad && (ex0_amo_op == AMO_LR));
    wire ex0_store_misalign = (ex0_dec.is_store && ex0_ls_bad) || (ex0_amo_bad && (ex0_amo_op != AMO_LR));

    // CSR Unit (2-cycle registered read-modify-write)
    logic        csr_en, csr_done, csr_illegal;
    logic [31:0] csr_rdata, csr_wdata;
    logic [31:0] trap_vector, epc_target;
    logic        trap_en, trap_is_irq;
    logic [3:0]  trap_cause;
    logic [31:0] trap_pc, trap_tval;
    logic        mret_fire, sret_fire;

    assign csr_en    = ex0_eff_valid && ex0_dec.is_csr && !ex0_ifault && !ex0_ierr;
    assign csr_wdata = ex0_f3[2] ? ex0_dec.imm : alu0_a;

    // Privilege traps on MRET/SRET/SFENCE.VMA/WFI
    logic ex0_priv_illegal;
    assign ex0_priv_illegal =
        (ex0_dec.is_mret   && (priv != PRIV_M)) ||
        (ex0_dec.is_sret   && ((priv == PRIV_U) || (priv == PRIV_S && m_tsr))) ||
        (ex0_dec.is_sfence && ((priv == PRIV_U) || (priv == PRIV_S && m_tvm))) ||
        (ex0_dec.is_wfi    && (priv != PRIV_M) && m_tw);

    // MEM-stage memory fault / access error / misaligned trap (100% pure FF -> ZERO u_dcache combo loop!)
    assign mem0_trap_fire = mem0_valid && (
                                mem0_load_misalign || mem0_store_misalign ||
                                ((mem0_is_load || mem0_is_store || mem0_is_amo) &&
                                 (dc_resp_fault || dc_resp_err))
                            );
    always_comb begin
        if (mem0_load_misalign)
            mem0_trap_cause = EXC_LOAD_MISALIGN;
        else if (mem0_store_misalign)
            mem0_trap_cause = EXC_STORE_MISALIGN;
        else if (dc_resp_fault)
            mem0_trap_cause = (mem0_is_store || (mem0_is_amo && !mem0_amo_is_lr)) ? EXC_STORE_PAGE_FLT : EXC_LOAD_PAGE_FLT;
        else
            mem0_trap_cause = (mem0_is_store || (mem0_is_amo && !mem0_amo_is_lr)) ? EXC_STORE_ACCESS   : EXC_LOAD_ACCESS;
        mem0_trap_tval = mem0_va;
    end

    // EX-stage synchronous trap or taken interrupt (100% FF-driven -> ZERO RF/ALU dependence!)
    logic        ex0_irq_raw, ex0_sync_trap_raw;
    logic        ex0_irq_take;
    logic [3:0]  ex0_sync_cause;
    logic        ex0_tval_is_pc;
    logic        ex0_trap_raw;

    // Gate async IRQ on !mem0_valid so ALL EX0 traps/mret/sret/CSR are 100% independent of dc_resp_valid (-11.1 ns!)
    wire ex0_sys_ready = !dc_ptw_busy && !fence_i_busy && !mem0_trap_fire;
    assign ex0_irq_raw  = irq_pending && ex0_eff_valid && !md_busy && !mem0_valid;
    assign ex0_irq_take = ex0_irq_raw && ex0_sys_ready;

    // Cross-page fault on 2nd halfword only happens when ex0_pc[11:0] == 0xFFE -> ex0_pc + 2 == next page!
    wire        ex0_fault_hi_any = (ex0_ifault && ex0_ifault_hi) || (!ex0_ifault && ex0_ierr && ex0_ierr_hi);

    always_comb begin
        ex0_sync_trap_raw = 1'b0;
        ex0_sync_cause    = 4'd0;
        ex0_tval_is_pc    = 1'b0;
        if (ex0_eff_valid) begin
            if (ex0_ifault) begin
                ex0_sync_trap_raw = 1'b1;
                ex0_sync_cause    = EXC_INST_PAGE_FLT;
                ex0_tval_is_pc    = 1'b1;
            end else if (ex0_ierr) begin
                ex0_sync_trap_raw = 1'b1;
                ex0_sync_cause    = EXC_INST_ACCESS;
                ex0_tval_is_pc    = 1'b1;
            end else if (ex0_dec.illegal || ex0_priv_illegal || (csr_en && csr_illegal)) begin
                ex0_sync_trap_raw = 1'b1;
                ex0_sync_cause    = EXC_ILLEGAL_INST;
            end else if (ex0_dec.is_ebreak) begin
                ex0_sync_trap_raw = 1'b1;
                ex0_sync_cause    = EXC_BREAKPOINT;
                ex0_tval_is_pc    = 1'b1;
            end else if (ex0_dec.is_ecall) begin
                ex0_sync_trap_raw = 1'b1;
                ex0_sync_cause    = (priv == PRIV_M) ? EXC_ECALL_M :
                                    (priv == PRIV_S) ? EXC_ECALL_S : EXC_ECALL_U;
            end
        end
    end

    logic ex0_mret_raw, ex0_sret_raw;
    assign ex0_mret_raw  = ex0_eff_valid && ex0_dec.is_mret && !ex0_priv_illegal && !ex0_irq_raw;
    assign ex0_sret_raw  = ex0_eff_valid && ex0_dec.is_sret && !ex0_priv_illegal && !ex0_irq_raw;
    assign ex0_trap_raw  = ex0_irq_raw || ex0_sync_trap_raw;
    assign ex0_trap_fire = ex0_trap_raw && ex0_sys_ready;
    assign mret_fire     = ex0_mret_raw && ex0_sys_ready;
    assign sret_fire     = ex0_sret_raw && ex0_sys_ready;

    assign trap_en     = mem0_trap_fire || ex0_trap_fire;
    assign trap_is_irq = !mem0_trap_fire && ex0_irq_raw;
    assign trap_cause  = mem0_trap_fire ? mem0_trap_cause : (ex0_irq_raw ? irq_cause : ex0_sync_cause);
    assign trap_pc     = mem0_trap_fire ? mem0_pc         : ex0_pc;

    // Behavioral trap_tval mux (folds d0=0 cleanly without wasting 32 LUT3!)
    wire [1:0] tval_sel = mem0_trap_fire ? 2'd3 :
                          ((!ex0_irq_raw && ex0_tval_is_pc) ? (ex0_fault_hi_any ? 2'd2 : 2'd1) : 2'd0);
    always_comb begin
        case (tval_sel)
            2'd1:    trap_tval = ex0_pc;
            2'd2:    trap_tval = ex0_pc_p2;
            2'd3:    trap_tval = mem0_va;
            default: trap_tval = 32'd0;
        endcase
    end
    assign dc_lr_clear = trap_en || mret_fire || sret_fire;

    // Retire count (at WB / MEM commit; suppress minstret self-increment on CSR write to minstret/h)
    logic [1:0] retire_cnt, instret_cnt;
    assign retire_cnt    = {1'b0, wb0_valid} + {1'b0, (DUAL_ISSUE && wb1_valid)};
    assign instret_cnt   = {1'b0, (wb0_valid && !wb0_no_instret)} + {1'b0, (DUAL_ISSUE && wb1_valid)};
    assign perf_retire_o = retire_cnt;

    zeprv_csr u_csr (
        .clk           (clk),
        .rst_n         (rst_n),
        .csr_en_i      (csr_en),
        // CSR instructions are serialized by s0_is_serial (mem0_valid==0 guaranteed!) -> zero dc_resp_valid path!
        .csr_commit_i  (!dc_ptw_busy && !fence_i_busy && !mem0_trap_fire && !ex0_irq_raw),
        .csr_addr_i    (ex0_csr_addr),
        .csr_op_i      (ex0_f3),
        .csr_wdata_i   (csr_wdata),
        .csr_we_i      (ex0_csr_we),
        .csr_done_o    (csr_done),
        .csr_rdata_o   (csr_rdata),
        .csr_illegal_o (csr_illegal),
        .trap_en_i     (trap_en),
        .trap_rd_sel_i (mem0_trap_fire || ex0_trap_raw),
        .trap_is_irq_i (trap_is_irq),
        .trap_cause_i  (trap_cause),
        .trap_pc_i     (trap_pc),
        .trap_tval_i   (trap_tval),
        .mret_en_i     (mret_fire),
        .sret_en_i     (sret_fire),
        .mret_rd_sel_i (ex0_mret_raw),
        .sret_rd_sel_i (ex0_sret_raw),
        .trap_vector_o (trap_vector),
        .epc_o         (epc_target),
        .irq_m_soft_i  (irq_m_soft_i),
        .irq_m_timer_i (irq_m_timer_i),
        .irq_m_ext_i   (irq_m_ext_i),
        .irq_s_ext_i   (irq_s_ext_i),
        .mtime_i       (mtime_i),
        .irq_pending_o (irq_pending),
        .irq_cause_o   (irq_cause),
        .wfi_wake_o    (wfi_wake),
        .retire_cnt_i  (instret_cnt),
        .priv_o        (priv),
        .satp_o        (satp),
        .mstatus_sum_o (m_sum),
        .mstatus_mxr_o (m_mxr),
        .mstatus_mprv_o(m_mprv),
        .mstatus_mpp_o (m_mpp),
        .mstatus_tvm_o (m_tvm),
        .mstatus_tsr_o (m_tsr),
        .mstatus_tw_o  (m_tw)
    );

    // SFENCE.VMA & FENCE.I control: serialized by s0_is_serial (mem0_valid==0 guaranteed) -> use ex0_sys_ready (severs dcache->core->dcache loop!)
    logic ex0_satp_wr_raw;
    assign ex0_satp_wr_raw    = csr_en && csr_done && ex0_csr_we && !csr_illegal && !ex0_irq_raw && (ex0_csr_addr == CSR_SATP);
    assign sfence_vma_pulse   = (ex0_eff_valid && ex0_dec.is_sfence && !ex0_priv_illegal && ex0_sys_ready && !ex0_irq_take) ||
                                (ex0_satp_wr_raw && ex0_sys_ready);
    assign fence_i_dcache_req = ex0_eff_valid && ex0_dec.is_fence_i && ex0_sys_ready && !ex0_irq_take;
    assign fence_i_icache_pulse = fence_i_dcache_done;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)                     fence_i_busy <= 1'b0;
        else if (fence_i_dcache_done)   fence_i_busy <= 1'b0;
        else if (fence_i_dcache_req)    fence_i_busy <= 1'b1;
    end

    // WFI low-power wait (wakes immediately on any (mip & mie)!=0 per spec, or debug halt)
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)                                                     wfi_sleep <= 1'b0;
        else if (wfi_wake || irq_pending || dbg_halt_req_i)             wfi_sleep <= 1'b0;
        else if (ex0_eff_valid && ex0_dec.is_wfi && !ex0_priv_illegal && !stall_mem && !mem0_trap_fire)
                                                                        wfi_sleep <= 1'b1;
    end

    assign dbg_halted_o = dbg_halt_req_i && !ex0_eff_valid && !mem0_valid;

    // =========================================================================
    // 8. Redirect & Stall Control
    // =========================================================================
    logic ex0_lsu_misalign;
    assign ex0_lsu_misalign = ex0_load_misalign || ex0_store_misalign;

    logic ex0_lsu_fire;
    assign ex0_lsu_fire = ex0_eff_valid && (ex0_dec.is_load || ex0_dec.is_store || ex0_dec.is_amo) &&
                          !ex0_lsu_misalign && !ex0_trap_fire && !mem0_trap_fire && !stall_mem;

    // Drive D-Cache from EX -> MEM boundary (no !stall_mem -> severs u_dcache->core->u_dcache->u_mmu loop!)
    assign dc_req_valid  = ex0_eff_valid && (ex0_dec.is_load || ex0_dec.is_store || ex0_dec.is_amo) &&
                           !ex0_lsu_misalign && !ex0_trap_raw && !mem0_trap_fire;
    assign dc_req_we     = ex0_dec.is_store;
    assign dc_req_is_amo = ex0_dec.is_amo;
    assign dc_req_amo_op = ex0_amo_op;
    assign dc_req_va     = ex0_lsu_addr;

    always_comb begin
        dc_req_wdata = alu0_b;
        dc_req_wstrb = 4'b1111;
        if (ex0_dec.is_store) begin
            case (ex0_f3[1:0])
                2'b00: begin // SB
                    dc_req_wdata = {4{alu0_b[7:0]}};
                    dc_req_wstrb = 4'b0001 << ex0_lsu_addr[1:0];
                end
                2'b01: begin // SH
                    dc_req_wdata = {2{alu0_b[15:0]}};
                    dc_req_wstrb = ex0_lsu_addr[1] ? 4'b1100 : 4'b0011;
                end
                default: begin // SW
                    dc_req_wdata = alu0_b;
                    dc_req_wstrb = 4'b1111;
                end
            endcase
        end
    end

    // Unified MEM -> WB data mux using native GW1NR-9C MUX4 (1 LUT3 + 1 MUX2_LUT5 -> -4.8 ns & -14 LUT!)
    logic [7:0]  ld_byte;
    logic [15:0] ld_half;
    gw_mux4 #(.W(8)) u_ld_byte_mux (
        .sel(mem0_addr_lo),
        .d0(dc_resp_rdata[7:0]), .d1(dc_resp_rdata[15:8]), .d2(dc_resp_rdata[23:16]), .d3(dc_resp_rdata[31:24]),
        .y(ld_byte)
    );
    assign ld_half = mem0_addr_lo[1] ? dc_resp_rdata[31:16] : dc_resp_rdata[15:0];
    wire ld_b_sgn = !mem0_f3[2] && ld_byte[7];
    wire ld_h_sgn = !mem0_f3[2] && ld_half[15];
    logic [31:0] wb0_wdata_nxt;
    gw_mux4 #(.W(32)) u_wb0_wdata_mux (
        .sel(mem0_wb_sel),
        .d0(mem0_alu_res),
        .d1({{24{ld_b_sgn}}, ld_byte}),
        .d2({{16{ld_h_sgn}}, ld_half}),
        .d3(dc_resp_rdata),
        .y(wb0_wdata_nxt)
    );

    // Pipeline Stalls & Redirects (1-bit FF mem0_wait_dc cuts 3 ns off stall_mem!)
    assign stall_mem = (mem0_wait_dc && !dc_resp_valid) || dc_ptw_busy || fence_i_busy;
    assign stall_ex  = stall_mem ||
                       (ex0_eff_valid && ex0_use_md && !md_done && !ex0_trap_fire) ||
                       (csr_en && !csr_done && !ex0_irq_raw);
    assign stall_id  = stall_ex || !s0_can_issue;

    // Next-cycle Redirect: EX target computed in PARALLEL with D-Cache; final 2:1 mux selects MEM trap!
    logic        ex0_redir_raw;
    logic [31:0] ex0_redir_pc;
    logic        ex0_sfence_raw, ex0_fence_i_raw;
    assign ex0_sfence_raw  = ex0_eff_valid && ex0_dec.is_sfence && !ex0_priv_illegal && !ex0_irq_raw;
    assign ex0_fence_i_raw = ex0_eff_valid && ex0_dec.is_fence_i && !ex0_irq_raw && !fence_i_busy;

    // Unified Redirect PC Mux (trap_en covers BOTH mem0_trap_fire & ex0_trap_fire -> saves 32-bit mux!)
    wire ex0_use_link_redir = ex0_sfence_raw || ex0_fence_i_raw || ex0_satp_wr_raw || ex0_mispred_nt;
    always_comb begin
        ex0_redir_raw     = 1'b0;
        perf_br_mispred_o = 1'b0;
        if (ex0_trap_raw || ex0_mret_raw || ex0_sret_raw || ex0_sfence_raw || ex0_fence_i_raw || ex0_satp_wr_raw) begin
            ex0_redir_raw = 1'b1;
        end else if (ex0_mispred_nt || ex0_mispred_t) begin
            ex0_redir_raw     = 1'b1;
            perf_br_mispred_o = !stall_mem && !mem0_trap_fire;
        end
    end

    // Ultra-fast split-select GW1NR-9C MUX4 for next_redirect_pc!
    // redir_take_br is ONE single LUT4 after alu0_sum_ext[32] and drives ONLY u_lo (fanout 32)!
    assign next_redirect_valid = mem0_trap_fire || (!stall_mem && ex0_redir_raw);
    wire redir_is_csr_jump = mem0_trap_fire || ex0_trap_raw || ex0_mret_raw || ex0_sret_raw;
    wire redir_sel_hi      = redir_is_csr_jump || ex0_btb_bogus;
    wire br_is_lt          = ex0_dec.is_branch && ex0_f3[2];
    wire br_nonlt_tk       = ex0_dec.is_jal || ex0_dec.is_jalr || (ex0_dec.is_branch && !ex0_f3[2] && br_eq_taken);
    (* syn_keep = 1 *) wire redir_take_br = br_is_lt ? (alu0_sum_ext[32] ^ br_lt_pol) : br_nonlt_tk;
    gw_mux4_split #(.W(32)) u_redir_pc_mux (
        .sel_top(redir_sel_hi), .sel_lo(redir_take_br), .sel_hi(redir_is_csr_jump),
        .d0(ex0_link_pc), .d1(ex0_actual_target), .d2(ex0_pc), .d3(trap_vector),
        .y(next_redirect_pc)
    );

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            redirect_r    <= 1'b0;
            redirect_pc_r <= RESET_PC;
        end else begin
            redirect_r    <= next_redirect_valid;
            redirect_pc_r <= next_redirect_pc;
        end
    end

    // =========================================================================
    // 9. Sequential Pipeline Advance (4-Word Circular Ring -> ID -> EX -> MEM -> WB)
    // =========================================================================
    logic id_consume_all, id_shift_1to0;
    assign id_consume_all = !id0_valid || (!stall_ex && s0_can_issue);
    assign id_shift_1to0  = 1'b0;

    // Pre-compute pop_words & fq_cnt_pop/nopop IN PARALLEL with stall_mem -> -7.1 ns off fq_cnt!
    wire f0_pop = !redirect_r && id_consume_all && f0_have_hw;
    wire [1:0] pop_words_raw = (!w0_hi_only && f0_is_1hw && !w0_lo_only) ? 2'd0 :
                               ((w0_hi_only && !f0_is_1hw && w1_lo_only) ? 2'd2 : 2'd1);
    wire [2:0] fq_cnt_nopop  = fq_cnt + {2'd0, m1_push_valid};
    wire [2:0] fq_cnt_pop    = (fq_cnt - {1'b0, pop_words_raw}) + {2'd0, m1_push_valid};
    wire [1:0] fq_head_pop   = fq_head + pop_words_raw;
    wire set_hi_only = f0_pop && ((!w0_hi_only && f0_is_1hw && !w0_lo_only) ||
                                  (w0_hi_only && !f0_is_1hw && !w1_lo_only));
    wire pt_pop      = ENABLE_BTB && f0_pop && f0_pred_taken;

    wire [31:0] fq_pc_next_m1 = {fq_pc[31:1] + {29'd0, f0_hw_len}, 1'b0};

    // CE-only circular writes -> 0 write mux LUTs on all 4x32b fq_d & 4x23b pt_mem slots!
    always_ff @(posedge clk) begin
        if (m1_push_valid) fq_d[fq_tail]   <= ic_resp_data[31:0];
        if (btb_fire)      pt_mem[pt_tail] <= bpu_pred_target[23:1];
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            fetch_pc       <= RESET_PC;
            fetch_inflight <= 1'b0;
            inflight_pc    <= RESET_PC;
            btb_flush_r    <= 1'b0;
            btb_redir_lo_r <= 23'd0;
            fq_pc          <= RESET_PC;
            fq_head        <= 2'd0;
            fq_tail        <= 2'd0;
            fq_cnt         <= 3'd0;
            w0_hi_only_r   <= 1'b0;
            fq_hi_only     <= 4'd0;
            fq_lo_only     <= 4'd0;
            fq_fault       <= 4'd0;
            fq_err         <= 4'd0;
            fq_pred_lo     <= 4'd0;
            fq_pred_hi     <= 4'd0;
            fq_pred_str    <= 4'd0;
            pt_head        <= 2'd0;
            pt_tail        <= 2'd0;

            id0_valid      <= 1'b0; id0_pc <= RESET_PC; id0_inst <= 32'd0;
            id0_is_rvc     <= 1'b0; id0_ifault <= 1'b0; id0_ifault_hi <= 1'b0;
            id0_ierr       <= 1'b0; id0_ierr_hi <= 1'b0; id0_rvc_ill <= 1'b0;
            id0_pred_taken <= 1'b0; id0_pred_strong <= 1'b0; id0_btb_bogus <= 1'b0; id0_pred_target <= 23'd0;
            id1_valid      <= 1'b0; id1_pc <= RESET_PC; id1_inst <= 32'd0; id1_raw_inst <= 32'd0;
            id1_is_rvc     <= 1'b0; id1_ifault <= 1'b0; id1_ifault_hi <= 1'b0;
            id1_ierr       <= 1'b0; id1_ierr_hi <= 1'b0; id1_rvc_ill <= 1'b0;
        end else if (redirect_r) begin
            fetch_pc       <= redirect_pc_r;
            fetch_inflight <= 1'b0;
            btb_flush_r    <= 1'b0;
            fq_pc          <= redirect_pc_r;
            fq_head        <= 2'd0;
            fq_tail        <= 2'd0;
            fq_cnt         <= 3'd0;
            w0_hi_only_r   <= 1'b0;
            pt_head        <= 2'd0;
            pt_tail        <= 2'd0;
            id0_valid      <= 1'b0;
            id1_valid      <= 1'b0;
        end else begin
            if (ENABLE_BTB && btb_flush_r) begin
                fetch_pc       <= {inflight_pc[31:24], btb_redir_lo_r, 1'b0};
                fetch_inflight <= 1'b0;
                btb_flush_r    <= 1'b0;
            end else begin
                if (can_fetch) begin
                    inflight_pc    <= fetch_pc;
                    fetch_pc       <= next_fetch_pc;
                    fetch_inflight <= 1'b1;
                end else if (ic_resp_valid) begin
                    fetch_inflight <= 1'b0;
                end
                if (btb_fire) begin
                    btb_flush_r    <= 1'b1;
                    btb_redir_lo_r <= bpu_pred_target[23:1];
                end
            end

            if (m1_push_valid) begin
                fq_hi_only[fq_tail]  <= !ic_resp_fault && !ic_resp_err && inflight_pc[1];
                fq_lo_only[fq_tail]  <= ic_resp_fault || ic_resp_err || (btb_fire && !bpu_pred_half[0]);
                fq_fault[fq_tail]    <= ic_resp_fault;
                fq_err[fq_tail]      <= ic_resp_err;
                fq_pred_lo[fq_tail]  <= btb_fire && !bpu_pred_half[0];
                fq_pred_hi[fq_tail]  <= btb_fire &&  bpu_pred_half[0];
                fq_pred_str[fq_tail] <= bpu_pred_strong;
                fq_tail              <= fq_tail + 2'd1;
            end

            if (ENABLE_BTB) begin
                if (btb_fire) pt_tail <= pt_tail + 2'd1;
                if (pt_pop)   pt_head <= pt_head + 2'd1;
            end

            if (f0_pop) begin
                fq_head      <= fq_head_pop;
                w0_hi_only_r <= set_hi_only;
                fq_pc        <= f0_pred_taken ? {fq_pc[31:24], f0_pred_target, 1'b0} : fq_pc_next_m1;
            end

            // Single 2:1 mux selects pre-computed fq_cnt_pop vs fq_cnt_nopop (1 LUT after stall_mem!)
            fq_cnt <= f0_pop ? fq_cnt_pop : fq_cnt_nopop;

            if (id_consume_all) begin
                id0_valid       <= f0_have_hw;
                id0_pc          <= fq_pc;
                id0_inst        <= f0_inst;
                id0_is_rvc      <= f0_is_c_fast;
                id0_ifault      <= f0_ifault;
                id0_ifault_hi   <= f0_ifault_hi;
                id0_ierr        <= f0_ierr;
                id0_ierr_hi     <= f0_ierr_hi;
                id0_rvc_ill     <= f0_rvc_ill;
                id0_pred_taken  <= f0_have_hw && f0_pred_taken;
                id0_pred_strong <= f0_pred_strong;
                id0_btb_bogus   <= f0_have_hw && f0_btb_bogus;
                id0_pred_target <= f0_pred_target;
                id1_valid       <= 1'b0;
            end
        end
    end

    // Helper for ID->EX pre-computed forwarding select
    logic ex0_will_wb, ex1_will_wb, mem0_will_wb, mem1_will_wb;
    assign ex0_will_wb  = ex0_eff_valid && !ex0_trap_fire && ex0_dec.rd_we && (ex0_dec.rd != 5'd0) &&
                          !ex0_dec.is_load && !ex0_dec.is_amo;
    assign ex1_will_wb  = DUAL_ISSUE && ex1_eff_valid && !ex0_trap_fire && !ex0_take_br &&
                          !mret_fire && !sret_fire && ex1_dec.rd_we && (ex1_dec.rd != 5'd0);
    assign mem0_will_wb = mem0_valid && !mem0_trap_fire && mem0_rd_we && (mem0_rd != 5'd0);
    assign mem1_will_wb = DUAL_ISSUE && mem1_valid && !mem0_trap_fire && mem1_rd_we && (mem1_rd != 5'd0);

    function automatic fwd_sel_t calc_fwd_sel(
        input logic [4:0] rs,
        input logic e0_w, input logic [4:0] e0_rd,
        input logic e1_w, input logic [4:0] e1_rd,
        input logic m0_w, input logic [4:0] m0_rd,
        input logic m1_w, input logic [4:0] m1_rd
    );
        if (rs == 5'd0)                 return FWD_ZERO;
        else if (e1_w && e1_rd == rs)   return FWD_MEM1;
        else if (e0_w && e0_rd == rs)   return FWD_MEM0;
        else if (m1_w && m1_rd == rs)   return FWD_WB1;
        else if (m0_w && m0_rd == rs)   return FWD_WB0;
        else                            return FWD_RF;
    endfunction

    function automatic fwd_sel_t age_fwd_sel(input fwd_sel_t cur, input logic mem_stalled);
        if (mem_stalled) begin
            // MEM holds, WB retires into u_rf held_rs*
            return (cur == FWD_WB0 || cur == FWD_WB1) ? FWD_RF : cur;
        end else begin
            // MEM advances to WB, WB retires into u_rf held_rs*
            case (cur)
                FWD_MEM0: return FWD_WB0;
                FWD_MEM1: return FWD_WB1;
                FWD_WB0,
                FWD_WB1:  return FWD_RF;
                default:  return cur;
            endcase
        end
    endfunction

    wire fwd_sel_t id0_nxt_fwd1  = calc_fwd_sel(s0_rs1_eff, ex0_will_wb, ex0_dec.rd, ex1_will_wb, ex1_dec.rd,
                                                mem0_will_wb, mem0_rd, mem1_will_wb, mem1_rd);
    wire fwd_sel_t id0_nxt_fwd2  = calc_fwd_sel(s0_rs2_eff, ex0_will_wb, ex0_dec.rd, ex1_will_wb, ex1_dec.rd,
                                                mem0_will_wb, mem0_rd, mem1_will_wb, mem1_rd);
    wire fwd_sel_t ex0_aged_fwd1 = age_fwd_sel(ex0_fwd1_r, stall_mem);
    wire fwd_sel_t ex0_aged_fwd2 = age_fwd_sel(ex0_fwd2_r, stall_mem);

    // ID -> EX Register
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ex0_valid     <= 1'b0;
            ex0_pc        <= 32'd0;
            ex0_csr_addr  <= 12'd0;
            ex0_is_rvc    <= 1'b0;
            ex0_f3        <= 3'd0;
            ex0_csr_we    <= 1'b0;
            ex0_dec       <= '0;
            ex0_ifault      <= 1'b0;
            ex0_ifault_hi   <= 1'b0;
            ex0_ierr        <= 1'b0;
            ex0_ierr_hi     <= 1'b0;
            ex0_pred_taken  <= 1'b0;
            ex0_pred_strong <= 1'b0;
            ex0_btb_bogus   <= 1'b0;
            ex0_pred_target <= 23'd0;
            ex0_fwd1_r      <= FWD_ZERO;
            ex0_fwd2_r      <= FWD_ZERO;
            ex0_fwd1_ram_r  <= 1'b0;
            ex0_fwd2_ram_r  <= 1'b0;
            ex1_valid     <= 1'b0;
            ex1_pc        <= 32'd0;
            ex1_dec       <= '0;
            ex1_fwd1_r    <= FWD_ZERO;
            ex1_fwd2_r    <= FWD_ZERO;
        end else if (redirect_r) begin
            ex0_valid <= 1'b0;
            ex1_valid <= 1'b0;
        end else if (!stall_ex) begin
            if (s0_can_issue) begin
                ex0_valid     <= 1'b1;
                ex0_pc        <= s0_pc;
                ex0_csr_addr  <= s0_inst[31:20];
                ex0_is_rvc    <= s0_is_rvc;
                ex0_f3        <= s0_inst[14:12];
                ex0_csr_we    <= (s0_inst[13:12] == 2'b01) || (s0_inst[19:15] != 5'd0);
                ex0_dec       <= dec0;
                ex0_ifault      <= s0_ifault;
                ex0_ifault_hi   <= s0_ifault_hi;
                ex0_ierr        <= s0_ierr;
                ex0_ierr_hi     <= s0_ierr_hi;
                ex0_pred_taken  <= id0_pred_taken;
                ex0_pred_strong <= id0_pred_strong;
                ex0_btb_bogus   <= id0_btb_bogus;
                ex0_pred_target <= id0_pred_target;
                ex0_fwd1_r      <= id0_nxt_fwd1;
                ex0_fwd2_r      <= id0_nxt_fwd2;
                ex0_fwd1_ram_r  <= (id0_nxt_fwd1 == FWD_RF) && !dec0.use_pc;
                ex0_fwd2_ram_r  <= (id0_nxt_fwd2 == FWD_RF) && !dec0.use_imm;
            end else begin
                ex0_valid <= 1'b0;
            end

            if (s1_can_issue) begin
                ex1_valid  <= 1'b1;
                ex1_pc     <= s1_pc;
                ex1_dec    <= dec1;
                ex1_fwd1_r <= calc_fwd_sel(dec1.rs1, ex0_will_wb, ex0_dec.rd, ex1_will_wb, ex1_dec.rd,
                                           mem0_will_wb, mem0_rd, mem1_will_wb, mem1_rd);
                ex1_fwd2_r <= calc_fwd_sel(dec1.rs2, ex0_will_wb, ex0_dec.rd, ex1_will_wb, ex1_dec.rd,
                                           mem0_will_wb, mem0_rd, mem1_will_wb, mem1_rd);
            end else begin
                ex1_valid <= 1'b0;
            end
        end else begin
            // Age forwarding selects cleanly while EX is stalled
            ex0_fwd1_r     <= ex0_aged_fwd1;
            ex0_fwd2_r     <= ex0_aged_fwd2;
            ex0_fwd1_ram_r <= (ex0_aged_fwd1 == FWD_RF) && !ex0_dec.use_pc;
            ex0_fwd2_ram_r <= (ex0_aged_fwd2 == FWD_RF) && !ex0_dec.use_imm;
            if (DUAL_ISSUE) begin
                ex1_fwd1_r <= age_fwd_sel(ex1_fwd1_r, stall_mem);
                ex1_fwd2_r <= age_fwd_sel(ex1_fwd2_r, stall_mem);
            end
        end
    end

    // Native GW1NR-9C MUX4 for ex0_final_res (64 LUT vs 162 LUT!)
    wire [1:0] ex0_res_sel = ex0_dec.is_csr ? 2'd3 :
                             (ex0_use_md ? 2'd2 : ((ex0_dec.is_jal || ex0_dec.is_jalr) ? 2'd1 : 2'd0));
    logic [31:0] ex0_final_res;
    gw_mux4 #(.W(32)) u_ex0_res_mux (
        .sel(ex0_res_sel), .d0(alu0_res), .d1(ex0_link_pc), .d2(md_res), .d3(csr_rdata), .y(ex0_final_res)
    );

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            mem0_valid          <= 1'b0;
            mem0_wait_dc        <= 1'b0;
            mem0_no_instret     <= 1'b0;
            mem0_rd             <= 5'd0;
            mem0_rd_we          <= 1'b0;
            mem0_alu_res        <= 32'd0;
            mem0_is_load        <= 1'b0;
            mem0_is_store       <= 1'b0;
            mem0_is_amo         <= 1'b0;
            mem0_amo_is_lr      <= 1'b0;
            mem0_load_misalign  <= 1'b0;
            mem0_store_misalign <= 1'b0;
            mem0_f3             <= 3'd0;
            mem0_addr_lo        <= 2'd0;
            mem0_wb_sel         <= 2'd0;
            mem0_pc             <= 32'd0;
            mem0_va             <= 32'd0;
            mem1_valid          <= 1'b0;
            mem1_rd             <= 5'd0;
            mem1_rd_we          <= 1'b0;
            mem1_res            <= 32'd0;
        end else if (mem0_trap_fire) begin
            mem0_valid   <= 1'b0;
            mem0_wait_dc <= 1'b0;
            mem1_valid   <= 1'b0;
        end else if (!stall_mem) begin
            if (ex0_eff_valid && !ex0_btb_bogus && !ex0_trap_fire && !(ex0_use_md && !md_done) && !(ex0_dec.is_csr && !csr_done)) begin
                mem0_valid          <= 1'b1;
                mem0_wait_dc        <= ex0_lsu_fire;
                mem0_no_instret     <= ex0_dec.is_csr && ex0_csr_we &&
                                       (ex0_csr_addr == CSR_MINSTRET || ex0_csr_addr == CSR_MINSTRETH);
                mem0_rd             <= ex0_dec.rd;
                mem0_rd_we          <= ex0_dec.rd_we && (ex0_dec.rd != 5'd0);
                mem0_alu_res        <= ex0_final_res;
                mem0_is_load        <= ex0_dec.is_load;
                mem0_is_store       <= ex0_dec.is_store;
                mem0_is_amo         <= ex0_dec.is_amo;
                mem0_amo_is_lr      <= (ex0_amo_op == AMO_LR);
                mem0_load_misalign  <= ex0_load_misalign;
                mem0_store_misalign <= ex0_store_misalign;
                mem0_f3             <= ex0_f3;
                mem0_addr_lo        <= ex0_lsu_addr[1:0];
                mem0_wb_sel         <= ex0_dec.is_load ? ((ex0_f3[1:0] == 2'b00) ? 2'd1 : ((ex0_f3[1:0] == 2'b01) ? 2'd2 : 2'd3))
                                                       : (ex0_dec.is_amo ? 2'd3 : 2'd0);
                mem0_pc             <= ex0_pc;
                mem0_va             <= ex0_lsu_addr;
            end else begin
                mem0_valid   <= 1'b0;
                mem0_wait_dc <= 1'b0;
            end

            // Squash Slot 1 if Slot 0 trapped or redirected! (Precise in-order commit)
            if (DUAL_ISSUE && ex1_eff_valid && !ex0_trap_fire && !ex0_mispred_t && !ex0_mispred_nt && !mret_fire && !sret_fire) begin
                mem1_valid <= 1'b1;
                mem1_rd    <= ex1_dec.rd;
                mem1_rd_we <= ex1_dec.rd_we && (ex1_dec.rd != 5'd0);
                mem1_res   <= alu1_res;
            end else begin
                mem1_valid <= 1'b0;
            end
        end
    end

    // MEM -> WB Register
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wb0_valid <= 1'b0; wb0_rd_we <= 1'b0; wb0_no_instret <= 1'b0; wb0_rd <= 5'd0; wb0_wdata <= 32'd0;
            wb1_valid <= 1'b0; wb1_rd_we <= 1'b0; wb1_rd <= 5'd0; wb1_wdata <= 32'd0;
        end else if (stall_mem || mem0_trap_fire) begin
            wb0_valid <= 1'b0;
            wb1_valid <= 1'b0;
        end else begin
            wb0_valid      <= mem0_valid;
            wb0_rd_we      <= mem0_rd_we;
            wb0_no_instret <= mem0_no_instret;
            wb0_rd         <= mem0_rd;
            wb0_wdata <= wb0_wdata_nxt;

            wb1_valid <= DUAL_ISSUE && mem1_valid;
            wb1_rd_we <= DUAL_ISSUE && mem1_rd_we;
            wb1_rd    <= mem1_rd;
            wb1_wdata <= mem1_res;
        end
    end

`ifdef SIMULATION
    // =========================================================================
    // Simulation-Only Closed-Loop CPI Stack Profiler & Dynamic Trace Telemetry
    // (100% guarded by `ifdef SIMULATION -> ZERO synthesis/FPGA impact!)
    // =========================================================================
    logic        sim_tr_valid     /* verilator public_flat_rd */;
    logic [31:0] sim_tr_pc        /* verilator public_flat_rd */;
    logic [31:0] sim_tr_mem_va    /* verilator public_flat_rd */;
    logic [31:0] sim_tr_br_tgt    /* verilator public_flat_rd */;
    logic [15:0] sim_tr_flags     /* verilator public_flat_rd */;
    logic [4:0]  sim_tr_rd        /* verilator public_flat_rd */;
    logic [4:0]  sim_tr_rs1       /* verilator public_flat_rd */;
    logic [4:0]  sim_tr_rs2       /* verilator public_flat_rd */;
    logic [4:0]  sim_tr_shamt     /* verilator public_flat_rd */;
    logic [1:0]  sim_tr_priv      /* verilator public_flat_rd */;
    logic [31:0] sim_tr_satp      /* verilator public_flat_rd */;

    logic [31:0] sim_m0_br_tgt;
    logic [15:0] sim_m0_flags;
    logic [4:0]  sim_m0_rs1, sim_m0_rs2, sim_m0_shamt;

    logic [63:0] sim_cyc_total         /* verilator public_flat_rd */;
    logic [63:0] sim_cyc_retire        /* verilator public_flat_rd */;
    logic [63:0] sim_cyc_dc_wt_write   /* verilator public_flat_rd */;
    logic [63:0] sim_cyc_dc_rd_miss    /* verilator public_flat_rd */;
    logic [63:0] sim_cyc_dc_hit_oh     /* verilator public_flat_rd */;
    logic [63:0] sim_cyc_tlb_ptw       /* verilator public_flat_rd */;
    logic [63:0] sim_cyc_fence_i       /* verilator public_flat_rd */;
    logic [63:0] sim_cyc_muldiv        /* verilator public_flat_rd */;
    logic [63:0] sim_cyc_shift         /* verilator public_flat_rd */;
    logic [63:0] sim_cyc_csr           /* verilator public_flat_rd */;
    logic [63:0] sim_cyc_load_use      /* verilator public_flat_rd */;
    logic [63:0] sim_cyc_ic_miss_xip   /* verilator public_flat_rd */;
    logic [63:0] sim_cyc_ic_miss_ram   /* verilator public_flat_rd */;
    logic [63:0] sim_cyc_br_trap_flush /* verilator public_flat_rd */;
    logic [63:0] sim_cyc_fe_other      /* verilator public_flat_rd */;

    logic [2:0]  sim_redir_bub;

    wire [15:0] sim_ex0_flags_w = {
        (ex0_dec.rd_we && (ex0_dec.rd != 5'd0)),          // [15] rd_we
        (ex0_dec.is_mret || ex0_dec.is_sret),             // [14] xret
        ex0_dec.is_csr,                                   // [13] csr
        ex0_dec.is_sfence,                                // [12] sfence
        ex0_dec.is_fence_i,                               // [11] fence_i
        ex0_is_shift,                                     // [10] shift
        (ex0_dec.is_muldiv &&  ex0_f3[2]),                // [9]  div/rem
        (ex0_dec.is_muldiv && !ex0_f3[2]),                // [8]  mul
        ex0_take_br,                                      // [7]  br_taken
        ex0_dec.is_jalr,                                  // [6]  jalr
        ex0_dec.is_jal,                                   // [5]  jal
        ex0_dec.is_branch,                                // [4]  branch
        ex0_dec.is_amo,                                   // [3]  amo
        ex0_dec.is_store,                                 // [2]  store
        ex0_dec.is_load,                                  // [1]  load
        ex0_is_rvc                                        // [0]  rvc
    };

    wire sim_ic_is_miss = (u_icache.state == 3'd4) || (u_icache.state == 3'd5) ||
                          (u_icache.state == 3'd6) || (u_icache.state == 3'd7);
    wire sim_ic_is_xip  = (itlb_pa[31:22] == 10'h080); // 0x2000_0000..0x203F_FFFF
    wire sim_dc_is_wt   = (u_dcache.state == 5'd10) || (u_dcache.state == 5'd11); // DC_WR_REQ/WAIT
    wire sim_dc_is_rdm  = (u_dcache.state == 5'd5) || (u_dcache.state == 5'd6) ||
                          (u_dcache.state == 5'd7) || (u_dcache.state == 5'd8) ||
                          (u_dcache.state == 5'd9) || (u_dcache.state == 5'd12) ||
                          (u_dcache.state == 5'd13); // EVICT/REFILL/UC

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sim_tr_valid <= 1'b0;
            sim_tr_pc <= 32'd0; sim_tr_mem_va <= 32'd0; sim_tr_br_tgt <= 32'd0;
            sim_tr_flags <= 16'd0; sim_tr_rd <= 5'd0; sim_tr_rs1 <= 5'd0; sim_tr_rs2 <= 5'd0;
            sim_tr_shamt <= 5'd0; sim_tr_priv <= 2'd3; sim_tr_satp <= 32'd0;
            sim_m0_br_tgt <= 32'd0; sim_m0_flags <= 16'd0;
            sim_m0_rs1 <= 5'd0; sim_m0_rs2 <= 5'd0; sim_m0_shamt <= 5'd0;
            sim_cyc_total <= 64'd0; sim_cyc_retire <= 64'd0;
            sim_cyc_dc_wt_write <= 64'd0; sim_cyc_dc_rd_miss <= 64'd0;
            sim_cyc_dc_hit_oh <= 64'd0; sim_cyc_tlb_ptw <= 64'd0;
            sim_cyc_fence_i <= 64'd0; sim_cyc_muldiv <= 64'd0;
            sim_cyc_shift <= 64'd0; sim_cyc_csr <= 64'd0;
            sim_cyc_load_use <= 64'd0; sim_cyc_ic_miss_xip <= 64'd0;
            sim_cyc_ic_miss_ram <= 64'd0; sim_cyc_br_trap_flush <= 64'd0;
            sim_cyc_fe_other <= 64'd0; sim_redir_bub <= 3'd0;
        end else begin
            // Shadow EX0 -> MEM0 metadata
            if (!stall_mem && !mem0_trap_fire) begin
                if (ex0_eff_valid && !ex0_btb_bogus && !ex0_trap_fire &&
                    !(ex0_use_md && !md_done) && !(ex0_dec.is_csr && !csr_done)) begin
                    sim_m0_br_tgt <= ex0_actual_target;
                    sim_m0_flags  <= sim_ex0_flags_w;
                    sim_m0_rs1    <= ex0_dec.rs1;
                    sim_m0_rs2    <= ex0_dec.rs2;
                    sim_m0_shamt  <= alu0_b[4:0];
                end
            end

            // Emit retired instruction record on MEM0 -> WB0 commit
            if (mem0_valid && !stall_mem && !mem0_trap_fire) begin
                sim_tr_valid  <= 1'b1;
                sim_tr_pc     <= mem0_pc;
                sim_tr_mem_va <= mem0_va;
                sim_tr_br_tgt <= sim_m0_br_tgt;
                sim_tr_flags  <= sim_m0_flags;
                sim_tr_rd     <= mem0_rd;
                sim_tr_rs1    <= sim_m0_rs1;
                sim_tr_rs2    <= sim_m0_rs2;
                sim_tr_shamt  <= sim_m0_shamt;
                sim_tr_priv   <= priv;
                sim_tr_satp   <= satp;
            end else begin
                sim_tr_valid  <= 1'b0;
            end

            if (redirect_r)             sim_redir_bub <= 3'd4;
            else if (sim_redir_bub != 0 && !sim_ic_is_miss && !stall_mem) sim_redir_bub <= sim_redir_bub - 3'd1;

            // Closed-loop cycle attribution (100% sum == sim_cyc_total)
            sim_cyc_total <= sim_cyc_total + 64'd1;
            if (mem0_valid && !stall_mem && !mem0_trap_fire) begin
                sim_cyc_retire <= sim_cyc_retire + 64'd1;
            end else if (stall_mem) begin
                if (dc_ptw_busy)                      sim_cyc_tlb_ptw     <= sim_cyc_tlb_ptw + 64'd1;
                else if (fence_i_busy)                sim_cyc_fence_i     <= sim_cyc_fence_i + 64'd1;
                else if (mem0_wait_dc && sim_dc_is_wt)  sim_cyc_dc_wt_write <= sim_cyc_dc_wt_write + 64'd1;
                else if (mem0_wait_dc && sim_dc_is_rdm) sim_cyc_dc_rd_miss  <= sim_cyc_dc_rd_miss + 64'd1;
                else                                  sim_cyc_dc_hit_oh   <= sim_cyc_dc_hit_oh + 64'd1;
            end else if (stall_ex) begin
                if (ex0_eff_valid && ex0_use_md && !md_done) begin
                    if (ex0_is_shift) sim_cyc_shift  <= sim_cyc_shift + 64'd1;
                    else              sim_cyc_muldiv <= sim_cyc_muldiv + 64'd1;
                end else begin
                    sim_cyc_csr <= sim_cyc_csr + 64'd1;
                end
            end else if (id0_valid && !s0_can_issue) begin
                sim_cyc_load_use <= sim_cyc_load_use + 64'd1;
            end else if (sim_ic_is_miss) begin
                if (sim_ic_is_xip) sim_cyc_ic_miss_xip <= sim_cyc_ic_miss_xip + 64'd1;
                else               sim_cyc_ic_miss_ram <= sim_cyc_ic_miss_ram + 64'd1;
            end else if (mem0_trap_fire || redirect_r || sim_redir_bub != 3'd0) begin
                sim_cyc_br_trap_flush <= sim_cyc_br_trap_flush + 64'd1;
            end else begin
                sim_cyc_fe_other <= sim_cyc_fe_other + 64'd1;
            end
        end
    end
`endif
endmodule
