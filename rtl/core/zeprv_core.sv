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
    logic        itlb_lookup_en, itlb_req, itlb_hit, itlb_fault, itlb_cacheable;
    logic [31:0] itlb_lookup_va, itlb_va, itlb_pa;
    logic [14:0] itlb_pa_tag;
    logic        dtlb_lookup_en, dtlb_lookup_we, dtlb_req, dtlb_is_store, dtlb_hit, dtlb_fault, dtlb_cacheable;
    logic [31:0] dtlb_lookup_va, dtlb_va, dtlb_pa;
    logic [14:0] dtlb_pa_tag;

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
        .d_cacheable_o    (dtlb_cacheable),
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
    logic [31:0] btb_redir_pc_r;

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
        .dtlb_cacheable_i  (dtlb_cacheable),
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
    // 2. Frontend: Fetch PC + 8x16-bit Halfword Align Queue (IFQ) + RVC Stage
    //    - M1 (DUAL_ISSUE=0): Even-Odd Banked 4x16 RAM16SDP4 SSRAM (~96 LUT4 vs ~750 LUT4!)
    //    - M2 (DUAL_ISSUE=1): 8-halfword circular FF buffer (supports 4-hw push + 4-hw pop)
    // =========================================================================
    localparam int IFQ_DEPTH    = 8;
    localparam int IFQ_AW       = 3;
    localparam int IFQ_MAX_PUSH = DUAL_ISSUE ? 4 : 2;

    logic [31:0] fetch_pc;
    logic        fetch_inflight;
    logic [31:0] inflight_pc;

    logic [15:0]          ifq_hw    [0:IFQ_DEPTH-1];
    logic [15:0]          ifq_even  [0:3] /* synthesis syn_ramstyle = "distributed_ram" */;
    logic [15:0]          ifq_odd   [0:3] /* synthesis syn_ramstyle = "distributed_ram" */;
    logic [IFQ_DEPTH-1:0] ifq_fault;
    logic [IFQ_DEPTH-1:0] ifq_err;
    logic [IFQ_DEPTH-1:0] ifq_pred;
    logic [IFQ_DEPTH-1:0] ifq_pred_strong;
    logic [IFQ_AW-1:0]    ifq_head;
    logic [IFQ_AW-1:0]    ifq_tail;
    logic [3:0]           ifq_cnt;
    logic [31:0]          fq_pc;

    // Compact 4-entry Predicted Target FIFO (ONLY instantiated when ENABLE_BTB=1 -> 0 SSRAM when 0!)
    logic [31:0] pt_head_pc;
    logic [1:0]  pt_head, pt_tail;
    logic [2:0]  pt_cnt;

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

    // Decoupled IFQ room check (for M1, 100% pure FF -> ZERO ic_resp_valid -> ic_req_valid loop!)
    logic [3:0] ifq_post_push_cnt;
    assign ifq_post_push_cnt = ifq_cnt + {1'b0, push_hw_cnt};
    logic ifq_has_room;
    assign ifq_has_room = DUAL_ISSUE ? (ifq_post_push_cnt <= (IFQ_DEPTH - IFQ_MAX_PUSH))
                                     : (ifq_cnt <= 4'd4);
    logic can_fetch_req, can_fetch;
    assign can_fetch_req = !redirect_r && !(ENABLE_BTB && btb_flush_r) && !fence_i_busy && !wfi_sleep && !dbg_halt_req_i && ifq_has_room;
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
                .lookup_wpc_i      (DUAL_ISSUE ? {1'b0, fetch_pc[31:3]} : fetch_pc[31:2]),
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
            logic [30:0] pred_tgt_q [0:3] /* synthesis syn_ramstyle = "distributed_ram" */;
            always_ff @(posedge clk) begin
                if (btb_fire) pred_tgt_q[pt_tail] <= bpu_pred_target;
            end
            assign pt_head_pc = {pred_tgt_q[pt_head], 1'b0};
        end else begin : g_no_bpu
            assign bpu_pred_valid  = 1'b0;
            assign bpu_pred_strong = 1'b0;
            assign bpu_pred_half   = 2'd0;
            assign bpu_pred_target = 31'd0;
            assign pt_head_pc      = 32'd0;
        end
    endgenerate

    // BTB hit validation on returning I-Cache packet
    logic btb_half_in_range, btb_fire;
    assign btb_half_in_range = DUAL_ISSUE ? (bpu_pred_half >= inflight_pc[2:1])
                                          : (bpu_pred_half[0] >= inflight_pc[1]);
    assign btb_fire          = ENABLE_BTB && ic_resp_valid && fetch_inflight && !redirect_r && !btb_flush_r &&
                               !ic_resp_fault && !ic_resp_err && bpu_pred_valid && btb_half_in_range &&
                               (pt_cnt < 3'd4);

    // Number of halfwords produced by current fetch packet (truncated at BTB predicted branch end!)
    logic [2:0]  push_hw_cnt;
    always_comb begin
        if (!ic_resp_valid || !fetch_inflight || redirect_r || (ENABLE_BTB && btb_flush_r)) begin
            push_hw_cnt = 3'd0;
        end else if (ic_resp_fault || ic_resp_err) begin
            push_hw_cnt = 3'd1;
        end else if (btb_fire) begin
            if (DUAL_ISSUE)
                push_hw_cnt = ({1'b0, bpu_pred_half} - {1'b0, inflight_pc[2:1]}) + 3'd1;
            else
                push_hw_cnt = ({2'd0, bpu_pred_half[0]} - {2'd0, inflight_pc[1]}) + 3'd1;
        end else if (DUAL_ISSUE) begin
            case (inflight_pc[2:1])
                2'd0: push_hw_cnt = 3'd4;
                2'd1: push_hw_cnt = 3'd3;
                2'd2: push_hw_cnt = 3'd2;
                2'd3: push_hw_cnt = 3'd1;
            endcase
        end else begin
            push_hw_cnt = inflight_pc[1] ? 3'd1 : 3'd2;
        end
    end

    logic [31:0] next_fetch_pc;
    assign next_fetch_pc = DUAL_ISSUE ? {fetch_pc[31:3] + 29'd1, 3'b000}
                                      : {fetch_pc[31:2] + 30'd1, 2'b00};

    // =========================================================================
    // 2B. IFQ Head Extraction & RVC Decompression -> Registered ID Stage!
    //     M1 reads Even/Odd RAM16SDP4 SSRAM banks; M2 reads 8-entry FF array.
    // =========================================================================
    logic [IFQ_AW-1:0] idx0, idx1;
    assign idx0 = ifq_head;
    assign idx1 = ifq_head + IFQ_AW'(1);

    logic [1:0]  even_raddr, odd_raddr;
    logic [15:0] even_q, odd_q;
    assign even_raddr = ifq_head[2:1] + {1'b0, ifq_head[0]};
    assign odd_raddr  = ifq_head[2:1];
    assign even_q     = ifq_even[even_raddr];
    assign odd_q      = ifq_odd[odd_raddr];

    logic [15:0] hw0 /* synthesis syn_keep = 1 */;
    logic [15:0] hw1 /* synthesis syn_keep = 1 */;
    assign hw0 = DUAL_ISSUE ? ifq_hw[idx0] : (ifq_head[0] ? odd_q  : even_q);
    assign hw1 = DUAL_ISSUE ? ifq_hw[idx1] : (ifq_head[0] ? even_q : odd_q);

    logic hw0_fault, hw1_fault, hw0_err, hw1_err;
    assign hw0_fault = ifq_fault[idx0];
    assign hw1_fault = ifq_fault[idx1];
    assign hw0_err   = ifq_err[idx0];
    assign hw1_err   = ifq_err[idx1];

    logic [31:0] rvc0_inst32;
    logic        rvc0_is_c, rvc0_illegal;
    zeprv_rvc_dec u_rvc0 (
        .c_inst  (hw0),
        .inst32  (rvc0_inst32),
        .is_rvc  (rvc0_is_c),
        .illegal (rvc0_illegal)
    );

    logic        f0_is_c_fast, f0_have_hw, f0_btb_bogus;
    logic [1:0]  f0_hw_len;
    logic [31:0] f0_inst, f0_raw_inst;
    logic        f0_ifault, f0_ifault_hi, f0_ierr, f0_ierr_hi, f0_rvc_ill;

    assign f0_is_c_fast = (hw0[1:0] != 2'b11);
    // Catch BTB alias landing on the 1st halfword of a 32-bit instruction -> safe 1-hw recovery to ex0_pc!
    assign f0_btb_bogus = ENABLE_BTB && !hw0_fault && !hw0_err && !f0_is_c_fast && ifq_pred[idx0];
    assign f0_hw_len    = (hw0_fault || hw0_err || f0_is_c_fast || f0_btb_bogus) ? 2'd1 : 2'd2;
    assign f0_have_hw   = (ifq_cnt >= {2'd0, f0_hw_len});
    assign f0_ifault_hi = !hw0_fault && !f0_is_c_fast && !f0_btb_bogus && (ifq_cnt >= 4'd2) && hw1_fault;
    assign f0_ierr_hi   = !hw0_err   && !f0_is_c_fast && !f0_btb_bogus && (ifq_cnt >= 4'd2) && hw1_err;
    assign f0_ifault    = hw0_fault || f0_ifault_hi;
    assign f0_ierr      = hw0_err   || f0_ierr_hi;
    assign f0_rvc_ill   = f0_is_c_fast && rvc0_illegal && !f0_ifault && !f0_ierr;
    assign f0_inst      = f0_btb_bogus ? 32'h0000_0013 : (f0_is_c_fast ? rvc0_inst32 : {hw1, hw0});
    assign f0_raw_inst  = f0_is_c_fast ? {16'd0, hw0} : {hw1, hw0};

    logic f0_pred_taken, f0_pred_strong;
    assign f0_pred_taken  = ENABLE_BTB && ((f0_hw_len == 2'd1) ? ifq_pred[idx0] : (ifq_pred[idx0] || ifq_pred[idx1]));
    assign f0_pred_strong = ENABLE_BTB && ((f0_hw_len == 2'd1) ? ifq_pred_strong[idx0] : (ifq_pred[idx0] ? ifq_pred_strong[idx0] : ifq_pred_strong[idx1]));

    // Optional Slot 1 extraction from IFQ (ONLY when DUAL_ISSUE=1!)
    logic [1:0]  f1_hw_len;
    logic        f1_have_hw;
    logic [31:0] f1_inst, f1_raw_inst;
    logic        f1_is_rvc, f1_ifault, f1_ifault_hi, f1_ierr, f1_ierr_hi, f1_rvc_ill;

    generate
        if (DUAL_ISSUE) begin : g_f1_fetch
            logic [IFQ_AW-1:0] f1_idx0, f1_idx1;
            logic [15:0]       f1_hw0, f1_hw1;
            logic [31:0]       rvc1_inst32;
            logic              rvc1_is_c, rvc1_illegal;
            logic              f1_is_c_fast;

            assign f1_idx0      = ifq_head + IFQ_AW'(f0_hw_len);
            assign f1_idx1      = f1_idx0 + IFQ_AW'(1);
            assign f1_hw0       = ifq_hw[f1_idx0];
            assign f1_hw1       = ifq_hw[f1_idx1];
            assign f1_is_c_fast = (f1_hw0[1:0] != 2'b11);

            zeprv_rvc_dec u_rvc1 (
                .c_inst  (f1_hw0),
                .inst32  (rvc1_inst32),
                .is_rvc  (rvc1_is_c),
                .illegal (rvc1_illegal)
            );

            logic f1_pred_any;
            assign f1_pred_any  = ENABLE_BTB && ((f1_hw_len == 2'd1) ? ifq_pred[f1_idx0] : (ifq_pred[f1_idx0] || ifq_pred[f1_idx1]));
            assign f1_is_rvc    = f1_is_c_fast;
            assign f1_hw_len    = (ifq_fault[f1_idx0] || ifq_err[f1_idx0] || f1_is_c_fast) ? 2'd1 : 2'd2;
            assign f1_have_hw   = !f0_ifault && !f0_ierr && !f0_pred_taken && !f1_pred_any && (ifq_cnt >= ({2'd0, f0_hw_len} + {2'd0, f1_hw_len}));
            assign f1_ifault_hi = !ifq_fault[f1_idx0] && !f1_is_c_fast && ifq_fault[f1_idx1];
            assign f1_ierr_hi   = !ifq_err[f1_idx0]   && !f1_is_c_fast && ifq_err[f1_idx1];
            assign f1_ifault    = ifq_fault[f1_idx0] || f1_ifault_hi;
            assign f1_ierr      = ifq_err[f1_idx0]   || f1_ierr_hi;
            assign f1_rvc_ill   = f1_is_c_fast && rvc1_illegal && !f1_ifault && !f1_ierr;
            assign f1_inst      = f1_is_c_fast ? rvc1_inst32 : {f1_hw1, f1_hw0};
            assign f1_raw_inst  = f1_is_c_fast ? {16'd0, f1_hw0} : {f1_hw1, f1_hw0};
        end else begin : g_no_f1_fetch
            assign f1_is_rvc    = 1'b0;
            assign f1_hw_len    = 2'd0;
            assign f1_have_hw   = 1'b0;
            assign f1_ifault    = 1'b0;
            assign f1_ifault_hi = 1'b0;
            assign f1_ierr      = 1'b0;
            assign f1_ierr_hi   = 1'b0;
            assign f1_rvc_ill   = 1'b0;
            assign f1_inst      = 32'd0;
            assign f1_raw_inst  = 32'd0;
        end
    endgenerate

    // Registered ID Stage Buffers (breaks 25-level IFQ->RVC->RV32Dec->IFQ_CNT path into two ~7-level stages!)
    logic        id0_valid, id0_is_rvc, id0_ifault, id0_ifault_hi, id0_ierr, id0_ierr_hi, id0_rvc_ill;
    logic [31:0] id0_pc, id0_inst, id0_raw_inst;
    logic        id0_pred_taken, id0_pred_strong, id0_btb_bogus;
    logic [31:0] id0_pred_target;

    logic        id1_valid, id1_is_rvc, id1_ifault, id1_ifault_hi, id1_ierr, id1_ierr_hi, id1_rvc_ill;
    logic [31:0] id1_pc, id1_inst, id1_raw_inst;

    // Aliases for ID / Issue Stage (reads purely from registered id0/id1 FFs!)
    logic        s0_have_hw, s0_is_rvc, s0_ifault, s0_ifault_hi, s0_ierr, s0_ierr_hi, s0_rvc_ill;
    logic [31:0] s0_pc, s0_inst, s0_raw_inst;
    assign s0_have_hw   = id0_valid;
    assign s0_pc        = id0_pc;
    assign s0_inst      = id0_inst;
    assign s0_raw_inst  = id0_raw_inst;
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
                    d.alu_op      = ALU_PASS;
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
    logic [31:0] ex0_pc, ex0_raw_inst;
    logic        ex0_is_rvc;
    logic [2:0]  ex0_f3;
    logic        ex0_csr_we;
    dec_t        ex0_dec;
    wire [4:0]   ex0_amo_op   = ex0_raw_inst[31:27]; // AMO is never compressed
    wire [11:0]  ex0_csr_addr = ex0_raw_inst[31:20]; // CSR is never compressed
    logic        ex0_ifault, ex0_ifault_hi, ex0_ierr, ex0_ierr_hi;
    logic        ex0_pred_taken, ex0_pred_strong, ex0_btb_bogus;
    logic [31:0] ex0_pred_target;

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
    logic [1:0]  mem0_addr_lo;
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
    logic        stall_id, stall_ex, stall_mem;

    zeprv_rf #(.DUAL_ISSUE(DUAL_ISSUE)) u_rf (
        .clk        (clk),
        .rst_n      (rst_n),
        .rd_en      (!stall_id),
        .rs1_p0_i   (s0_rs1_raw),
        .rs2_p0_i   (s0_rs2_raw),
        .rdata1_p0_o(rf_r1_p0),
        .rdata2_p0_o(rf_r2_p0),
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

    // Also stall if MEM0 has an in-flight load/amo whose rd is needed by ID (waiting for WB!)
    logic mem_load_use_s0;
    assign mem_load_use_s0 = mem0_valid && (mem0_is_load || mem0_is_amo) && !dc_resp_valid &&
                             mem0_rd_we && (mem0_rd != 5'd0) &&
                             ((s0_rs1_eff == mem0_rd) || (s0_rs2_eff == mem0_rd));

    // Serialize CSR / AMO / FENCE.I / SFENCE.VMA / MRET / SRET / WFI so architectural state & shared ALU0 are clean
    logic s0_is_serial;
    assign s0_is_serial = dec0.is_csr || dec0.is_amo || dec0.is_fence_i || dec0.is_sfence ||
                          dec0.is_mret || dec0.is_sret || dec0.is_wfi ||
                          dec0.is_ecall || dec0.is_ebreak || dec0.illegal || s0_ifault || s0_ierr;

    logic pipe_busy_for_serial;
    assign pipe_busy_for_serial = s0_is_serial && (ex0_eff_valid || mem0_valid || wb0_valid || wb1_valid);

    // Slot 0 can issue?
    logic s0_can_issue;
    assign s0_can_issue = s0_have_hw && !redirect_r && !fence_i_busy && !wfi_sleep &&
                          !dbg_halt_req_i && !load_use_s0 && !mem_load_use_s0 && !pipe_busy_for_serial;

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

    // Zero 5-bit register comparators in EX -> clean 4:1 mux for M1 (64 LUT4 each instead of 97!)
    logic [31:0] ex0_rs1_v /* synthesis syn_keep = 1 */;
    logic [31:0] ex0_rs2_v /* synthesis syn_keep = 1 */;
    logic [31:0] ex1_rs1_v, ex1_rs2_v;
    generate
        if (DUAL_ISSUE) begin : g_fwd_m2
            assign ex0_rs1_v = pick_fwd(ex0_fwd1_r, rf_r1_p0, mem0_alu_res, mem1_res, wb0_wdata, wb1_wdata);
            assign ex0_rs2_v = pick_fwd(ex0_fwd2_r, rf_r2_p0, mem0_alu_res, mem1_res, wb0_wdata, wb1_wdata);
            assign ex1_rs1_v = pick_fwd(ex1_fwd1_r, rf_r1_p1, mem0_alu_res, mem1_res, wb0_wdata, wb1_wdata);
            assign ex1_rs2_v = pick_fwd(ex1_fwd2_r, rf_r2_p1, mem0_alu_res, mem1_res, wb0_wdata, wb1_wdata);
        end else begin : g_fwd_m1
            always_comb begin
                case (ex0_fwd1_r[1:0])
                    2'd0:    ex0_rs1_v = 32'd0;
                    2'd2:    ex0_rs1_v = mem0_alu_res;
                    2'd3:    ex0_rs1_v = wb0_wdata;
                    default: ex0_rs1_v = rf_r1_p0;
                endcase
                case (ex0_fwd2_r[1:0])
                    2'd0:    ex0_rs2_v = 32'd0;
                    2'd2:    ex0_rs2_v = mem0_alu_res;
                    2'd3:    ex0_rs2_v = wb0_wdata;
                    default: ex0_rs2_v = rf_r2_p0;
                endcase
            end
            assign ex1_rs1_v = 32'd0;
            assign ex1_rs2_v = 32'd0;
        end
    endgenerate

    // Pipe 0 Shared ALU + Branch Compare + Link PC + D-Cache AMO RMW (ONE unified alu0_res!)
    logic [31:0] alu0_a, alu0_b;
    logic [31:0] alu0_res /* synthesis syn_keep = 1 */;
    logic        alu0_is_sub, alu0_lt_u, alu0_lt_s;
    logic [32:0] alu0_sum_ext;
    logic        ex0_is_shift, ex0_use_md, ex0_use_link;

    alu_op_t alu0_op_eff;
    always_comb begin
        if (dc_amo_calc_en) begin
            case (dc_amo_op)
                AMO_ADD:  alu0_op_eff = ALU_ADD;
                AMO_XOR:  alu0_op_eff = ALU_XOR;
                AMO_AND:  alu0_op_eff = ALU_AND;
                AMO_OR:   alu0_op_eff = ALU_OR;
                default:  alu0_op_eff = ALU_PASS; // SWAP
            endcase
        end else if (ex0_use_link) begin
            alu0_op_eff = ALU_ADD;
        end else begin
            alu0_op_eff = ex0_dec.alu_op;
        end
    end

    assign ex0_use_link  = !ENABLE_BTB && (ex0_dec.is_jal || ex0_dec.is_jalr || ex0_dec.is_sfence || ex0_dec.is_fence_i || ex0_dec.is_csr);
    assign alu0_a        = dc_amo_calc_en ? dc_amo_old : ((ex0_dec.use_pc || ex0_use_link) ? ex0_pc : ex0_rs1_v);
    assign alu0_b        = dc_amo_calc_en ? dc_amo_src : (ex0_use_link ? (ex0_is_rvc ? 32'd2 : 32'd4) : (ex0_dec.use_imm ? ex0_dec.imm : ex0_rs2_v));
    assign alu0_is_sub   = dc_amo_calc_en ? dc_amo_op[4] : (!ex0_use_link && ((ex0_dec.alu_op == ALU_SUB) || (ex0_dec.alu_op == ALU_SLT) || (ex0_dec.alu_op == ALU_SLTU)));
    assign alu0_sum_ext  = {1'b0, alu0_a} + {1'b0, alu0_is_sub ? ~alu0_b : alu0_b} + {32'd0, alu0_is_sub};
    assign alu0_lt_u     = ~alu0_sum_ext[32];
    assign alu0_lt_s     = (alu0_a[31] != alu0_b[31]) ? alu0_a[31] : alu0_sum_ext[31];
    assign ex0_is_shift  = (ex0_dec.alu_op == ALU_SLL) || (ex0_dec.alu_op == ALU_SRL) || (ex0_dec.alu_op == ALU_SRA);
    assign ex0_use_md    = ex0_dec.is_muldiv || ex0_is_shift;

    // MIN/MAX/MINU/MAXU reuse alu0_lt_s/u; ADD/XOR/AND/OR/SWAP reuse alu0_res directly!
    wire amo_cmp    = dc_amo_op[3] ? alu0_lt_u : alu0_lt_s;
    wire amo_pick_a = dc_amo_op[2] ? ~amo_cmp : amo_cmp;
    assign dc_amo_res = dc_amo_op[4] ? (amo_pick_a ? alu0_a : alu0_b) : alu0_res;

    always_comb begin
        case (alu0_op_eff)
            ALU_ADD,
            ALU_SUB:  alu0_res = alu0_sum_ext[31:0];
            ALU_SLT:  alu0_res = {31'd0, alu0_lt_s};
            ALU_SLTU: alu0_res = {31'd0, alu0_lt_u};
            ALU_XOR:  alu0_res = alu0_a ^ alu0_b;
            ALU_OR:   alu0_res = alu0_a | alu0_b;
            ALU_AND:  alu0_res = alu0_a & alu0_b;
            ALU_PASS: alu0_res = alu0_b;
            default:  alu0_res = 32'd0;
        endcase
    end

    logic [31:0] alu1_a, alu1_b, alu1_res;
    assign alu1_a   = ex1_dec.use_pc  ? ex1_pc      : ex1_rs1_v;
    assign alu1_b   = ex1_dec.use_imm ? ex1_dec.imm : ex1_rs2_v;
    assign alu1_res = DUAL_ISSUE ? exec_alu(ex1_dec.alu_op, alu1_a, alu1_b) : 32'd0;

    // Pipe 0 Branch / Jump Resolver (reuses alu0_lt_s/alu0_lt_u + parallel br_eq!)
    logic br_eq, br_cond;
    assign br_eq = (ex0_rs1_v == ex0_rs2_v);
    always_comb begin
        case (ex0_f3)
            3'b000:  br_cond =  br_eq;
            3'b001:  br_cond = ~br_eq;
            3'b100:  br_cond =  alu0_lt_s;
            3'b101:  br_cond = ~alu0_lt_s;
            3'b110:  br_cond =  alu0_lt_u;
            3'b111:  br_cond = ~alu0_lt_u;
            default: br_cond = 1'b0;
        endcase
    end

    // Shared EX Address Adder (reused by Branch, JAL, JALR, Load, Store -> eliminates 2x 32-bit adders!)
    logic [31:0] ex0_addr_base, ex0_addr_sum;
    assign ex0_addr_base = (ex0_dec.is_branch || ex0_dec.is_jal) ? ex0_pc : ex0_rs1_v;
    assign ex0_addr_sum  = ex0_addr_base + ex0_dec.imm;

    logic [31:0] ex0_link_pc;
    logic [31:0] br_target, jalr_target, ex0_actual_target;
    logic        ex0_take_br, ex0_mispred_t, ex0_mispred_nt;
    assign ex0_link_pc       = ENABLE_BTB ? (ex0_pc + (ex0_is_rvc ? 32'd2 : 32'd4)) : alu0_sum_ext[31:0];
    assign br_target         = ex0_addr_sum;
    assign jalr_target       = ex0_addr_sum & 32'hFFFF_FFFE;
    assign ex0_actual_target = ex0_dec.is_jalr ? jalr_target : br_target;
    assign ex0_take_br       = ex0_eff_valid && !ex0_ifault && !ex0_ierr && !ex0_dec.illegal &&
                               ((ex0_dec.is_branch && br_cond) || ex0_dec.is_jal || ex0_dec.is_jalr);
    assign ex0_mispred_t     = ex0_take_br && (!ENABLE_BTB || !ex0_pred_taken || (ex0_actual_target != ex0_pred_target));
    assign ex0_mispred_nt    = ENABLE_BTB && ex0_eff_valid && !ex0_ifault && !ex0_ierr && !ex0_dec.illegal &&
                               ex0_pred_taken && !ex0_take_br &&
                               !(ex0_use_md && !md_done) && !(ex0_dec.is_csr && !csr_done);

    // BPU Update in EX
    logic [31:0] bpu_upd_end_pc;
    assign bpu_upd_end_pc      = (ex0_is_rvc || ex0_btb_bogus) ? ex0_pc : (ex0_pc + 32'd2);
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

    // Shared Iterative Execution Unit (RV32M MulDiv + 4-bit/cycle Shifter!)
    logic        md_start, md_ready, md_done, md_busy;
    logic [31:0] md_res;
    assign md_start = ex0_eff_valid && ex0_use_md && !md_busy && !stall_mem && !ex0_trap_fire;

    zeprv_muldiv u_muldiv (
        .clk        (clk),
        .rst_n      (rst_n),
        .valid_i    (md_start),
        .flush_i    (mem0_trap_fire),
        .is_shift_i (ex0_is_shift),
        .op_i       (ex0_is_shift ? {1'b0, (ex0_dec.alu_op == ALU_SRA), (ex0_dec.alu_op == ALU_SLL)} : ex0_f3),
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
    wire [1:0]  ex0_lsu_lo   = ex0_rs1_v[1:0] + ex0_dec.imm[1:0];

    logic ex0_load_misalign, ex0_store_misalign;
    always_comb begin
        ex0_load_misalign  = 1'b0;
        ex0_store_misalign = 1'b0;
        if (ex0_dec.is_load) begin
            if ((ex0_f3[1:0] == 2'b01) && ex0_lsu_lo[0])          ex0_load_misalign = 1'b1;
            if ((ex0_f3[1:0] == 2'b10) && (ex0_lsu_lo != 2'b00))  ex0_load_misalign = 1'b1;
        end
        if (ex0_dec.is_store) begin
            if ((ex0_f3[1:0] == 2'b01) && ex0_lsu_lo[0])          ex0_store_misalign = 1'b1;
            if ((ex0_f3[1:0] == 2'b10) && (ex0_lsu_lo != 2'b00))  ex0_store_misalign = 1'b1;
        end
        if (ex0_dec.is_amo && (ex0_lsu_lo != 2'b00)) begin
            if (ex0_amo_op == AMO_LR) ex0_load_misalign  = 1'b1;
            else                      ex0_store_misalign = 1'b1;
        end
    end

    // CSR Unit (2-cycle registered read-modify-write)
    logic        csr_en, csr_done, csr_illegal;
    logic [31:0] csr_rdata, csr_wdata;
    logic [31:0] trap_vector, epc_target;
    logic        trap_en, trap_is_irq;
    logic [3:0]  trap_cause;
    logic [31:0] trap_pc, trap_tval;
    logic        mret_fire, sret_fire;

    assign csr_en    = ex0_eff_valid && ex0_dec.is_csr && !ex0_ifault && !ex0_ierr;
    assign csr_wdata = ex0_f3[2] ? ex0_dec.imm : ex0_rs1_v;

    // Privilege traps on MRET/SRET/SFENCE.VMA/WFI
    logic ex0_priv_illegal;
    assign ex0_priv_illegal =
        (ex0_dec.is_mret   && (priv != PRIV_M)) ||
        (ex0_dec.is_sret   && ((priv == PRIV_U) || (priv == PRIV_S && m_tsr))) ||
        (ex0_dec.is_sfence && ((priv == PRIV_U) || (priv == PRIV_S && m_tvm))) ||
        (ex0_dec.is_wfi    && (priv != PRIV_M) && m_tw);

    // MEM-stage memory fault / access error / misaligned trap (100% FF-driven -> ZERO RF->trap_cause path!)
    assign mem0_trap_fire = mem0_valid && (
                                mem0_load_misalign || mem0_store_misalign ||
                                ((mem0_is_load || mem0_is_store || mem0_is_amo) &&
                                 dc_resp_valid && (dc_resp_fault || dc_resp_err))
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
    logic [31:0] ex0_sync_tval;
    logic        ex0_trap_raw;

    assign ex0_irq_raw  = irq_pending && ex0_eff_valid && !md_busy;
    assign ex0_irq_take = ex0_irq_raw && !stall_mem && !mem0_trap_fire;

    // Cross-page fault on 2nd halfword only happens when ex0_pc[11:0] == 0xFFE -> 20-bit page increment!
    wire [31:0] ex0_next_page_pc = {ex0_pc[31:12] + 20'd1, 12'h000};

    always_comb begin
        ex0_sync_trap_raw = 1'b0;
        ex0_sync_cause    = 4'd0;
        ex0_sync_tval     = 32'd0;
        if (ex0_eff_valid) begin
            if (ex0_ifault) begin
                ex0_sync_trap_raw = 1'b1;
                ex0_sync_cause    = EXC_INST_PAGE_FLT;
                ex0_sync_tval     = ex0_ifault_hi ? ex0_next_page_pc : ex0_pc;
            end else if (ex0_ierr) begin
                ex0_sync_trap_raw = 1'b1;
                ex0_sync_cause    = EXC_INST_ACCESS;
                ex0_sync_tval     = ex0_ierr_hi ? ex0_next_page_pc : ex0_pc;
            end else if (ex0_dec.illegal || ex0_priv_illegal || (csr_en && csr_illegal)) begin
                ex0_sync_trap_raw = 1'b1;
                ex0_sync_cause    = EXC_ILLEGAL_INST;
                ex0_sync_tval     = ex0_raw_inst;
            end else if (ex0_dec.is_ebreak) begin
                ex0_sync_trap_raw = 1'b1;
                ex0_sync_cause    = EXC_BREAKPOINT;
                ex0_sync_tval     = ex0_pc;
            end else if (ex0_dec.is_ecall) begin
                ex0_sync_trap_raw = 1'b1;
                ex0_sync_cause    = (priv == PRIV_M) ? EXC_ECALL_M :
                                    (priv == PRIV_S) ? EXC_ECALL_S : EXC_ECALL_U;
                ex0_sync_tval     = 32'd0;
            end
        end
    end

    assign ex0_trap_raw  = ex0_irq_raw || ex0_sync_trap_raw;
    assign ex0_trap_fire = ex0_trap_raw && !stall_mem && !mem0_trap_fire;
    assign mret_fire     = ex0_eff_valid && ex0_dec.is_mret && !ex0_priv_illegal && !stall_mem && !mem0_trap_fire && !ex0_irq_raw;
    assign sret_fire     = ex0_eff_valid && ex0_dec.is_sret && !ex0_priv_illegal && !stall_mem && !mem0_trap_fire && !ex0_irq_raw;

    assign trap_en     = mem0_trap_fire || ex0_trap_fire;
    assign trap_is_irq = !mem0_trap_fire && ex0_irq_raw;
    assign trap_cause  = mem0_trap_fire ? mem0_trap_cause : (ex0_irq_raw ? irq_cause : ex0_sync_cause);
    assign trap_pc     = mem0_trap_fire ? mem0_pc         : ex0_pc;
    assign trap_tval   = mem0_trap_fire ? mem0_trap_tval  : (ex0_irq_raw ? 32'd0 : ex0_sync_tval);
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
        .csr_commit_i  (!stall_mem && !mem0_trap_fire && !ex0_irq_raw),
        .csr_addr_i    (ex0_csr_addr),
        .csr_op_i      (ex0_f3),
        .csr_wdata_i   (csr_wdata),
        .csr_we_i      (ex0_csr_we),
        .csr_done_o    (csr_done),
        .csr_rdata_o   (csr_rdata),
        .csr_illegal_o (csr_illegal),
        .trap_en_i     (trap_en),
        .trap_is_irq_i (trap_is_irq),
        .trap_cause_i  (trap_cause),
        .trap_pc_i     (trap_pc),
        .trap_tval_i   (trap_tval),
        .mret_en_i     (mret_fire),
        .sret_en_i     (sret_fire),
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

    // SFENCE.VMA & FENCE.I control (SATP write also flushes pipeline + 1-entry TLBs for clean Sv32 switch!)
    logic ex0_satp_wr_raw;
    assign ex0_satp_wr_raw    = csr_en && csr_done && ex0_csr_we && !csr_illegal && !ex0_irq_raw && (ex0_csr_addr == CSR_SATP);
    assign sfence_vma_pulse   = (ex0_eff_valid && ex0_dec.is_sfence && !ex0_priv_illegal && !stall_mem && !mem0_trap_fire && !ex0_irq_take) ||
                                (ex0_satp_wr_raw && !stall_mem && !mem0_trap_fire);
    assign fence_i_dcache_req = ex0_eff_valid && ex0_dec.is_fence_i && !stall_mem && !mem0_trap_fire && !ex0_irq_take && !fence_i_busy;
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

    // Drive D-Cache from EX -> MEM boundary
    assign dc_req_valid  = ex0_lsu_fire;
    assign dc_req_we     = ex0_dec.is_store;
    assign dc_req_is_amo = ex0_dec.is_amo;
    assign dc_req_amo_op = ex0_amo_op;
    assign dc_req_va     = ex0_lsu_addr;

    always_comb begin
        dc_req_wdata = ex0_rs2_v;
        dc_req_wstrb = 4'b1111;
        if (ex0_dec.is_store) begin
            case (ex0_f3[1:0])
                2'b00: begin // SB
                    dc_req_wdata = {4{ex0_rs2_v[7:0]}};
                    dc_req_wstrb = 4'b0001 << ex0_lsu_addr[1:0];
                end
                2'b01: begin // SH
                    dc_req_wdata = {2{ex0_rs2_v[15:0]}};
                    dc_req_wstrb = ex0_lsu_addr[1] ? 4'b1100 : 4'b0011;
                end
                default: begin // SW
                    dc_req_wdata = ex0_rs2_v;
                    dc_req_wstrb = 4'b1111;
                end
            endcase
        end
    end

    // Load data sign/zero extraction (MEM stage)
    logic [31:0] wb0_load_formatted;
    logic [7:0]  ld_byte;
    logic [15:0] ld_half;
    assign ld_byte = dc_resp_rdata >> {mem0_addr_lo, 3'b000};
    assign ld_half = mem0_addr_lo[1] ? dc_resp_rdata[31:16] : dc_resp_rdata[15:0];
    always_comb begin
        if (mem0_is_amo) begin
            wb0_load_formatted = dc_resp_rdata;
        end else begin
            case (mem0_f3)
                3'b000:  wb0_load_formatted = {{24{ld_byte[7]}}, ld_byte}; // LB
                3'b001:  wb0_load_formatted = {{16{ld_half[15]}}, ld_half}; // LH
                3'b010:  wb0_load_formatted = dc_resp_rdata;                // LW
                3'b100:  wb0_load_formatted = {24'd0, ld_byte};             // LBU
                3'b101:  wb0_load_formatted = {16'd0, ld_half};             // LHU
                default: wb0_load_formatted = dc_resp_rdata;
            endcase
        end
    end

    // Pipeline Stalls & Redirects (1-bit FF mem0_wait_dc cuts 3 ns off stall_mem!)
    assign stall_mem = (mem0_wait_dc && !dc_resp_valid) || dc_ptw_busy || fence_i_busy;
    assign stall_ex  = stall_mem ||
                       (ex0_eff_valid && ex0_use_md && !md_done && !ex0_trap_fire) ||
                       (csr_en && !csr_done && !ex0_irq_raw);
    assign stall_id  = stall_ex || !s0_can_issue;

    // Next-cycle Redirect: EX target computed in PARALLEL with D-Cache; final 2:1 mux selects MEM trap!
    logic        ex0_redir_raw;
    logic [31:0] ex0_redir_pc;
    logic        ex0_mret_raw, ex0_sret_raw, ex0_sfence_raw, ex0_fence_i_raw;
    assign ex0_mret_raw    = ex0_eff_valid && ex0_dec.is_mret   && !ex0_priv_illegal && !ex0_irq_raw;
    assign ex0_sret_raw    = ex0_eff_valid && ex0_dec.is_sret   && !ex0_priv_illegal && !ex0_irq_raw;
    assign ex0_sfence_raw  = ex0_eff_valid && ex0_dec.is_sfence && !ex0_priv_illegal && !ex0_irq_raw;
    assign ex0_fence_i_raw = ex0_eff_valid && ex0_dec.is_fence_i && !ex0_irq_raw && !fence_i_busy;

    always_comb begin
        ex0_redir_raw     = 1'b0;
        // Default to branch/jump target directly from FF ex0_dec.is_jalr -> ZERO br_cond fanout to 32-bit redirect_pc_r!
        ex0_redir_pc      = ex0_actual_target;
        perf_br_mispred_o = 1'b0;
        if (ex0_trap_raw) begin
            ex0_redir_raw = 1'b1;
            ex0_redir_pc  = trap_vector;
        end else if (ex0_mret_raw || ex0_sret_raw) begin
            ex0_redir_raw = 1'b1;
            ex0_redir_pc  = epc_target;
        end else if (ex0_sfence_raw || ex0_fence_i_raw || ex0_satp_wr_raw) begin
            ex0_redir_raw = 1'b1;
            ex0_redir_pc  = ex0_link_pc;
        end else if (ex0_mispred_nt) begin
            ex0_redir_raw     = 1'b1;
            ex0_redir_pc      = ex0_btb_bogus ? ex0_pc : ex0_link_pc;
            perf_br_mispred_o = !stall_mem && !mem0_trap_fire;
        end else if (ex0_mispred_t) begin
            ex0_redir_raw     = 1'b1;
            perf_br_mispred_o = !stall_mem && !mem0_trap_fire;
        end
    end

    assign next_redirect_valid = mem0_trap_fire || (!stall_mem && ex0_redir_raw);
    assign next_redirect_pc    = mem0_trap_fire ? trap_vector : ex0_redir_pc;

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
    // 9. Sequential Pipeline Advance (IF/IFQ -> ID -> EX -> MEM -> WB)
    // =========================================================================
    logic id_consume_all, id_shift_1to0;
    assign id_consume_all = !id0_valid || (!stall_ex && s0_can_issue && (!id1_valid || s1_can_issue));
    assign id_shift_1to0  = DUAL_ISSUE && id0_valid && id1_valid && !stall_ex && s0_can_issue && !s1_can_issue;

    logic [2:0] pop_hw_cnt;
    assign pop_hw_cnt = (id_consume_all && f0_have_hw)
                        ? ({1'b0, f0_hw_len} + ((DUAL_ISSUE && f1_have_hw) ? {1'b0, f1_hw_len} : 3'd0))
                        : 3'd0;

    // Pre-align incoming I-Cache response (16-bit 2-to-1 mux for M1; 64-bit 4-to-1 for M2)
    logic [15:0] aligned_hw [0:IFQ_MAX_PUSH-1];
    generate
        if (DUAL_ISSUE) begin : g_align64
            always_comb begin
                case (inflight_pc[2:1])
                    2'd0: begin
                        aligned_hw[0] = ic_resp_data[15:0];
                        aligned_hw[1] = ic_resp_data[31:16];
                        aligned_hw[2] = ic_resp_data[47:32];
                        aligned_hw[3] = ic_resp_data[63:48];
                    end
                    2'd1: begin
                        aligned_hw[0] = ic_resp_data[31:16];
                        aligned_hw[1] = ic_resp_data[47:32];
                        aligned_hw[2] = ic_resp_data[63:48];
                        aligned_hw[3] = 16'd0;
                    end
                    2'd2: begin
                        aligned_hw[0] = ic_resp_data[47:32];
                        aligned_hw[1] = ic_resp_data[63:48];
                        aligned_hw[2] = 16'd0;
                        aligned_hw[3] = 16'd0;
                    end
                    default: begin
                        aligned_hw[0] = ic_resp_data[63:48];
                        aligned_hw[1] = 16'd0;
                        aligned_hw[2] = 16'd0;
                        aligned_hw[3] = 16'd0;
                    end
                endcase
            end
        end else begin : g_align32
            assign aligned_hw[0] = inflight_pc[1] ? ic_resp_data[31:16] : ic_resp_data[15:0];
            assign aligned_hw[1] = ic_resp_data[31:16];
        end
    endgenerate

    // Dedicated Even/Odd RAM16SDP4 SSRAM write block for M1 (no async reset -> pure SSRAM!)
    logic        even_we, odd_we;
    logic [1:0]  even_waddr, odd_waddr;
    logic [15:0] even_wdata, odd_wdata, w0_hw, w1_hw;
    assign w0_hw      = aligned_hw[0];
    assign w1_hw      = aligned_hw[1];
    assign even_we    = !DUAL_ISSUE && !redirect_r && (ifq_tail[0] ? (push_hw_cnt == 3'd2) : (push_hw_cnt != 3'd0));
    assign odd_we     = !DUAL_ISSUE && !redirect_r && (ifq_tail[0] ? (push_hw_cnt != 3'd0) : (push_hw_cnt == 3'd2));
    assign even_waddr = ifq_tail[0] ? (ifq_tail[2:1] + 2'd1) : ifq_tail[2:1];
    assign odd_waddr  = ifq_tail[2:1];
    assign even_wdata = ifq_tail[0] ? w1_hw : w0_hw;
    assign odd_wdata  = ifq_tail[0] ? w0_hw : w1_hw;

    always_ff @(posedge clk) begin
        if (even_we) ifq_even[even_waddr] <= even_wdata;
        if (odd_we)  ifq_odd[odd_waddr]   <= odd_wdata;
    end

    logic pt_pop;
    assign pt_pop = ENABLE_BTB && !redirect_r && id_consume_all && f0_have_hw && f0_pred_taken;

    // Pre-computed 31-bit FQ PC adder for M1 (depends ONLY on FF fq_pc & f0_hw_len -> ZERO stall_id/s0_can_issue delay!)
    logic [31:0] fq_pc_next_m1, fq_pc_p2, fq_pc_p4, fq_pc_p6, fq_pc_p8;
    assign fq_pc_next_m1 = {fq_pc[31:1] + {29'd0, f0_hw_len}, 1'b0};
    assign fq_pc_p2 = DUAL_ISSUE ? (fq_pc + 32'd2) : 32'd0;
    assign fq_pc_p4 = DUAL_ISSUE ? (fq_pc + 32'd4) : 32'd0;
    assign fq_pc_p6 = DUAL_ISSUE ? (fq_pc + 32'd6) : 32'd0;
    assign fq_pc_p8 = DUAL_ISSUE ? (fq_pc + 32'd8) : 32'd0;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            fetch_pc       <= RESET_PC;
            fetch_inflight <= 1'b0;
            inflight_pc    <= RESET_PC;
            btb_flush_r    <= 1'b0;
            btb_redir_pc_r <= RESET_PC;
            fq_pc          <= RESET_PC;
            ifq_head       <= '0;
            ifq_tail       <= '0;
            ifq_cnt        <= 4'd0;
            ifq_fault      <= '0;
            ifq_err        <= '0;
            ifq_pred       <= '0;
            ifq_pred_strong<= '0;
            pt_head        <= 2'd0;
            pt_tail        <= 2'd0;
            pt_cnt         <= 3'd0;
            for (int k = 0; k < IFQ_DEPTH; k++) ifq_hw[k] <= 16'd0;

            id0_valid     <= 1'b0; id0_pc <= RESET_PC; id0_inst <= 32'd0; id0_raw_inst <= 32'd0;
            id0_is_rvc    <= 1'b0; id0_ifault <= 1'b0; id0_ifault_hi <= 1'b0;
            id0_ierr      <= 1'b0; id0_ierr_hi <= 1'b0; id0_rvc_ill <= 1'b0;
            id0_pred_taken <= 1'b0; id0_pred_strong <= 1'b0; id0_btb_bogus <= 1'b0; id0_pred_target <= 32'd0;
            id1_valid     <= 1'b0; id1_pc <= RESET_PC; id1_inst <= 32'd0; id1_raw_inst <= 32'd0;
            id1_is_rvc    <= 1'b0; id1_ifault <= 1'b0; id1_ifault_hi <= 1'b0;
            id1_ierr      <= 1'b0; id1_ierr_hi <= 1'b0; id1_rvc_ill <= 1'b0;
        end else if (redirect_r) begin
            fetch_pc       <= redirect_pc_r;
            fetch_inflight <= 1'b0;
            btb_flush_r    <= 1'b0;
            fq_pc          <= redirect_pc_r;
            ifq_head       <= '0;
            ifq_tail       <= '0;
            ifq_cnt        <= 4'd0;
            ifq_pred       <= '0;
            pt_head        <= 2'd0;
            pt_tail        <= 2'd0;
            pt_cnt         <= 3'd0;
            id0_valid      <= 1'b0;
            id1_valid      <= 1'b0;
        end else begin
            if (ENABLE_BTB && btb_flush_r) begin
                fetch_pc       <= btb_redir_pc_r;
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
                    btb_redir_pc_r <= {bpu_pred_target, 1'b0};
                end
            end

            if (ENABLE_BTB) begin
                if (btb_fire) pt_tail <= pt_tail + 2'd1;
                if (pt_pop)   pt_head <= pt_head + 2'd1;
                pt_cnt <= pt_cnt + {2'd0, btb_fire} - {2'd0, pt_pop};
            end

            if (DUAL_ISSUE) begin
                if (push_hw_cnt != 3'd0) begin
                    for (int s = 0; s < IFQ_DEPTH; s++) begin
                        logic [IFQ_AW-1:0] off;
                        off = IFQ_AW'(s) - ifq_tail;
                        if ({1'b0, off} < push_hw_cnt) begin
                            if (ic_resp_fault || ic_resp_err) begin
                                ifq_hw[s]          <= 16'd0;
                                ifq_fault[s]       <= ic_resp_fault;
                                ifq_err[s]         <= ic_resp_err;
                                ifq_pred[s]        <= 1'b0;
                                ifq_pred_strong[s] <= 1'b0;
                            end else begin
                                ifq_hw[s]          <= aligned_hw[off[1:0]];
                                ifq_fault[s]       <= 1'b0;
                                ifq_err[s]         <= 1'b0;
                                ifq_pred[s]        <= btb_fire && ({1'b0, off} == (push_hw_cnt - 3'd1));
                                ifq_pred_strong[s] <= bpu_pred_strong;
                            end
                        end
                    end
                end
            end else begin
                // M1 fault/err/pred flags only (data lives in 8x RAM16SDP4 SSRAM!)
                if (push_hw_cnt != 3'd0) begin
                    ifq_fault[ifq_tail]       <= ic_resp_fault;
                    ifq_err[ifq_tail]         <= ic_resp_err;
                    ifq_pred[ifq_tail]        <= btb_fire && (push_hw_cnt == 3'd1);
                    ifq_pred_strong[ifq_tail] <= bpu_pred_strong;
                    if (push_hw_cnt == 3'd2) begin
                        ifq_fault[ifq_tail + 3'd1]       <= 1'b0;
                        ifq_err[ifq_tail + 3'd1]         <= 1'b0;
                        ifq_pred[ifq_tail + 3'd1]        <= btb_fire;
                        ifq_pred_strong[ifq_tail + 3'd1] <= bpu_pred_strong;
                    end
                end
            end

            if (pt_pop) begin
                fq_pc <= pt_head_pc;
            end else if (DUAL_ISSUE) begin
                case (pop_hw_cnt)
                    3'd1: fq_pc <= fq_pc_p2;
                    3'd2: fq_pc <= fq_pc_p4;
                    3'd3: fq_pc <= fq_pc_p6;
                    3'd4: fq_pc <= fq_pc_p8;
                    default: ;
                endcase
            end else if (id_consume_all && f0_have_hw) begin
                fq_pc <= fq_pc_next_m1;
            end

            ifq_tail <= ifq_tail + IFQ_AW'(push_hw_cnt);
            ifq_head <= ifq_head + IFQ_AW'(pop_hw_cnt);
            ifq_cnt  <= ifq_cnt + {1'b0, push_hw_cnt} - {1'b0, pop_hw_cnt};

            // Latch IFQ -> ID stage registers
            if (id_shift_1to0) begin
                id0_valid       <= 1'b1;
                id0_pc          <= id1_pc;
                id0_inst        <= id1_inst;
                id0_raw_inst    <= id1_raw_inst;
                id0_is_rvc      <= id1_is_rvc;
                id0_ifault      <= id1_ifault;
                id0_ifault_hi   <= id1_ifault_hi;
                id0_ierr        <= id1_ierr;
                id0_ierr_hi     <= id1_ierr_hi;
                id0_rvc_ill     <= id1_rvc_ill;
                id0_pred_taken  <= 1'b0;
                id0_pred_strong <= 1'b0;
                id0_btb_bogus   <= 1'b0;
                id0_pred_target <= 32'd0;
                id1_valid       <= 1'b0;
            end else if (id_consume_all) begin
                id0_valid       <= f0_have_hw;
                id0_pc          <= fq_pc;
                id0_inst        <= f0_inst;
                id0_raw_inst    <= f0_raw_inst;
                id0_is_rvc      <= f0_is_c_fast;
                id0_ifault      <= f0_ifault;
                id0_ifault_hi   <= f0_ifault_hi;
                id0_ierr        <= f0_ierr;
                id0_ierr_hi     <= f0_ierr_hi;
                id0_rvc_ill     <= f0_rvc_ill;
                id0_pred_taken  <= f0_have_hw && f0_pred_taken;
                id0_pred_strong <= f0_pred_strong;
                id0_btb_bogus   <= f0_have_hw && f0_btb_bogus;
                id0_pred_target <= pt_head_pc;

                if (DUAL_ISSUE) begin
                    id1_valid     <= f0_have_hw && f1_have_hw;
                    id1_pc        <= f0_is_c_fast ? fq_pc_p2 : fq_pc_p4;
                    id1_inst      <= f1_inst;
                    id1_raw_inst  <= f1_raw_inst;
                    id1_is_rvc    <= f1_is_rvc;
                    id1_ifault    <= f1_ifault;
                    id1_ifault_hi <= f1_ifault_hi;
                    id1_ierr      <= f1_ierr;
                    id1_ierr_hi   <= f1_ierr_hi;
                    id1_rvc_ill   <= f1_rvc_ill;
                end else begin
                    id1_valid <= 1'b0;
                end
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

    // ID -> EX Register
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ex0_valid     <= 1'b0;
            ex0_pc        <= 32'd0;
            ex0_raw_inst  <= 32'd0;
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
            ex0_pred_target <= 32'd0;
            ex0_fwd1_r      <= FWD_ZERO;
            ex0_fwd2_r    <= FWD_ZERO;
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
                ex0_raw_inst  <= s0_raw_inst;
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
                ex0_fwd1_r      <= calc_fwd_sel(s0_rs1_eff, ex0_will_wb, ex0_dec.rd, ex1_will_wb, ex1_dec.rd,
                                              mem0_will_wb, mem0_rd, mem1_will_wb, mem1_rd);
                ex0_fwd2_r    <= calc_fwd_sel(s0_rs2_eff, ex0_will_wb, ex0_dec.rd, ex1_will_wb, ex1_dec.rd,
                                              mem0_will_wb, mem0_rd, mem1_will_wb, mem1_rd);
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
            ex0_fwd1_r <= age_fwd_sel(ex0_fwd1_r, stall_mem);
            ex0_fwd2_r <= age_fwd_sel(ex0_fwd2_r, stall_mem);
            if (DUAL_ISSUE) begin
                ex1_fwd1_r <= age_fwd_sel(ex1_fwd1_r, stall_mem);
                ex1_fwd2_r <= age_fwd_sel(ex1_fwd2_r, stall_mem);
            end
        end
    end

    // EX -> MEM Register (when !ENABLE_BTB, alu0_res ALREADY computes link PC for JAL/JALR!)
    logic [31:0] ex0_final_res;
    always_comb begin
        if (ENABLE_BTB && (ex0_dec.is_jal || ex0_dec.is_jalr)) ex0_final_res = ex0_link_pc;
        else if (ex0_dec.is_csr)                               ex0_final_res = csr_rdata;
        else if (ex0_use_md)                                   ex0_final_res = md_res;
        else                                                   ex0_final_res = alu0_res;
    end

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
            wb0_wdata <= (mem0_is_load || mem0_is_amo) ? wb0_load_formatted : mem0_alu_res;

            wb1_valid <= DUAL_ISSUE && mem1_valid;
            wb1_rd_we <= DUAL_ISSUE && mem1_rd_we;
            wb1_rd    <= mem1_rd;
            wb1_wdata <= mem1_res;
        end
    end
endmodule
