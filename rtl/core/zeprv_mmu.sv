// ZEP-RV32 Sv32 MMU: Split 4-entry ITLB + 4-entry DTLB + Shared Hardware 2-Level PTW
// Full RISC-V Privileged Spec 1.12 Sv32 support: 4 KB pages, 4 MB superpages,
// ASID, Global, SUM, MXR, MPRV, A/D fault checks, and SFENCE.VMA.
module zeprv_mmu #(
    parameter int ITLB_ENTRIES = 4,
    parameter int DTLB_ENTRIES = 4
) (
    input  logic        clk,
    input  logic        rst_n,

    // CSR state
    input  logic [31:0] satp_i,
    input  logic [1:0]  priv_i,
    input  logic        mstatus_sum_i,
    input  logic        mstatus_mxr_i,
    input  logic        mstatus_mprv_i,
    input  logic [1:0]  mstatus_mpp_i,
    input  logic        sfence_vma_i,

    // Instruction translation port (VIPT fast lookup)
    input  logic        i_req_i,
    input  logic [31:0] i_va_i,
    output logic        i_hit_o,
    output logic [31:0] i_pa_o,
    output logic        i_fault_o,

    // Data translation port (VIPT fast lookup)
    input  logic        d_req_i,
    input  logic        d_is_store_i,
    input  logic [31:0] d_va_i,
    output logic        d_hit_o,
    output logic [31:0] d_pa_o,
    output logic        d_fault_o,

    // Hardware PTW 32-bit read-only memory bus port
    output logic        ptw_req_o,
    output logic [31:0] ptw_addr_o,
    input  logic        ptw_gnt_i,
    input  logic        ptw_rvalid_i,
    input  logic [31:0] ptw_rdata_i,
    input  logic        ptw_err_i
);
    import zeprv_pkg::*;

    logic        sv32_en;
    logic [8:0]  cur_asid;
    logic [21:0] root_ppn;
    assign sv32_en  = satp_i[31];
    assign cur_asid = satp_i[30:22];
    assign root_ppn = satp_i[21:0];

    // Effective privilege for instruction fetch vs data load/store (MPRV affects data only)
    logic [1:0] i_priv, d_priv;
    assign i_priv = priv_i;
    assign d_priv = (priv_i == PRIV_M && mstatus_mprv_i) ? mstatus_mpp_i : priv_i;

    logic i_trans_en, d_trans_en;
    assign i_trans_en = sv32_en && (i_priv != PRIV_M);
    assign d_trans_en = sv32_en && (d_priv != PRIV_M);

    // -------------------------------------------------------------------------
    // TLB Entry Storage
    // -------------------------------------------------------------------------
    typedef struct packed {
        logic        valid;
        logic        superpage; // 1 = 4 MB megapage
        logic        global_p;
        logic [8:0]  asid;
        logic [19:0] vpn;       // VA[31:12]
        logic [19:0] ppn;       // PA[31:12] (32-bit PA space)
        logic        perm_r;
        logic        perm_w;
        logic        perm_x;
        logic        perm_u;
        logic        perm_a;
        logic        perm_d;
    } tlb_entry_t;

    tlb_entry_t itlb [0:ITLB_ENTRIES-1];
    tlb_entry_t dtlb [0:DTLB_ENTRIES-1];
    logic [$clog2(ITLB_ENTRIES)-1:0] itlb_repl;
    logic [$clog2(DTLB_ENTRIES)-1:0] dtlb_repl;

    // Permission check helper (returns 1 if fault!)
    function automatic logic check_perm_fault(
        input logic       is_fetch,
        input logic       is_store,
        input logic [1:0] eff_priv,
        input logic       r, w, x, u, a, d,
        input logic       sum, mxr
    );
        // Accessed bit must be 1; Dirty bit must be 1 for stores
        if (!a) return 1'b1;
        if (is_store && !d) return 1'b1;

        if (is_fetch) begin
            if (!x) return 1'b1;
            if (eff_priv == PRIV_U && !u) return 1'b1;
            if (eff_priv == PRIV_S &&  u) return 1'b1; // S-mode cannot fetch from U pages
        end else if (is_store) begin
            if (!w) return 1'b1;
            if (eff_priv == PRIV_U && !u) return 1'b1;
            if (eff_priv == PRIV_S &&  u && !sum) return 1'b1;
        end else begin
            // Load
            if (!(r || (mxr && x))) return 1'b1;
            if (eff_priv == PRIV_U && !u) return 1'b1;
            if (eff_priv == PRIV_S &&  u && !sum) return 1'b1;
        end
        return 1'b0;
    endfunction

    // -------------------------------------------------------------------------
    // Combinational ITLB Lookup
    // -------------------------------------------------------------------------
    logic        itlb_match;
    tlb_entry_t  itlb_hit_ent;
    always_comb begin
        itlb_match   = 1'b0;
        itlb_hit_ent = '0;
        for (int k = 0; k < ITLB_ENTRIES; k++) begin
            if (itlb[k].valid && (itlb[k].global_p || itlb[k].asid == cur_asid)) begin
                if (itlb[k].superpage) begin
                    if (itlb[k].vpn[19:10] == i_va_i[31:22]) begin
                        itlb_match   = 1'b1;
                        itlb_hit_ent = itlb[k];
                    end
                end else begin
                    if (itlb[k].vpn == i_va_i[31:12]) begin
                        itlb_match   = 1'b1;
                        itlb_hit_ent = itlb[k];
                    end
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // Combinational DTLB Lookup
    // -------------------------------------------------------------------------
    logic        dtlb_match;
    tlb_entry_t  dtlb_hit_ent;
    always_comb begin
        dtlb_match   = 1'b0;
        dtlb_hit_ent = '0;
        for (int k = 0; k < DTLB_ENTRIES; k++) begin
            if (dtlb[k].valid && (dtlb[k].global_p || dtlb[k].asid == cur_asid)) begin
                if (dtlb[k].superpage) begin
                    if (dtlb[k].vpn[19:10] == d_va_i[31:22]) begin
                        dtlb_match   = 1'b1;
                        dtlb_hit_ent = dtlb[k];
                    end
                end else begin
                    if (dtlb[k].vpn == d_va_i[31:12]) begin
                        dtlb_match   = 1'b1;
                        dtlb_hit_ent = dtlb[k];
                    end
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // Shared Hardware Sv32 Page Table Walker (PTW)
    // -------------------------------------------------------------------------
    typedef enum logic [2:0] {
        PTW_IDLE,
        PTW_L1_REQ,
        PTW_L1_WAIT,
        PTW_L0_REQ,
        PTW_L0_WAIT,
        PTW_FAULT
    } ptw_state_t;

    ptw_state_t  ptw_st;
    logic        ptw_is_data;
    logic        ptw_is_store;
    logic [1:0]  ptw_priv;
    logic [31:0] ptw_va;
    logic [31:0] ptw_l0_addr;

    logic        ptw_fault_i, ptw_fault_d;
    assign ptw_fault_i = (ptw_st == PTW_FAULT) && !ptw_is_data && (ptw_va[31:12] == i_va_i[31:12]);
    assign ptw_fault_d = (ptw_st == PTW_FAULT) &&  ptw_is_data && (ptw_va[31:12] == d_va_i[31:12]);

    // Output resolution
    always_comb begin
        if (!i_trans_en) begin
            i_hit_o   = 1'b1;
            i_pa_o    = i_va_i;
            i_fault_o = 1'b0;
        end else if (ptw_fault_i) begin
            i_hit_o   = 1'b1;
            i_pa_o    = 32'd0;
            i_fault_o = 1'b1;
        end else if (itlb_match) begin
            i_hit_o   = 1'b1;
            i_pa_o    = itlb_hit_ent.superpage
                        ? {itlb_hit_ent.ppn[19:10], i_va_i[21:0]}
                        : {itlb_hit_ent.ppn,        i_va_i[11:0]};
            i_fault_o = check_perm_fault(1'b1, 1'b0, i_priv,
                            itlb_hit_ent.perm_r, itlb_hit_ent.perm_w, itlb_hit_ent.perm_x,
                            itlb_hit_ent.perm_u, itlb_hit_ent.perm_a, itlb_hit_ent.perm_d,
                            mstatus_sum_i, mstatus_mxr_i);
        end else begin
            i_hit_o   = 1'b0;
            i_pa_o    = 32'd0;
            i_fault_o = 1'b0;
        end

        if (!d_trans_en) begin
            d_hit_o   = 1'b1;
            d_pa_o    = d_va_i;
            d_fault_o = 1'b0;
        end else if (ptw_fault_d) begin
            d_hit_o   = 1'b1;
            d_pa_o    = 32'd0;
            d_fault_o = 1'b1;
        end else if (dtlb_match) begin
            d_hit_o   = 1'b1;
            d_pa_o    = dtlb_hit_ent.superpage
                        ? {dtlb_hit_ent.ppn[19:10], d_va_i[21:0]}
                        : {dtlb_hit_ent.ppn,        d_va_i[11:0]};
            d_fault_o = check_perm_fault(1'b0, d_is_store_i, d_priv,
                            dtlb_hit_ent.perm_r, dtlb_hit_ent.perm_w, dtlb_hit_ent.perm_x,
                            dtlb_hit_ent.perm_u, dtlb_hit_ent.perm_a, dtlb_hit_ent.perm_d,
                            mstatus_sum_i, mstatus_mxr_i);
        end else begin
            d_hit_o   = 1'b0;
            d_pa_o    = 32'd0;
            d_fault_o = 1'b0;
        end
    end

    // PTW Bus interface
    assign ptw_req_o  = (ptw_st == PTW_L1_REQ) || (ptw_st == PTW_L0_REQ);
    assign ptw_addr_o = (ptw_st == PTW_L1_REQ)
                        ? {root_ppn[19:0], ptw_va[31:22], 2'b00}
                        : ptw_l0_addr;

    // Decode incoming PTE bits
    logic pte_v, pte_r, pte_w, pte_x, pte_u, pte_g, pte_a, pte_d;
    assign pte_v = ptw_rdata_i[0];
    assign pte_r = ptw_rdata_i[1];
    assign pte_w = ptw_rdata_i[2];
    assign pte_x = ptw_rdata_i[3];
    assign pte_u = ptw_rdata_i[4];
    assign pte_g = ptw_rdata_i[5];
    assign pte_a = ptw_rdata_i[6];
    assign pte_d = ptw_rdata_i[7];

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ptw_st       <= PTW_IDLE;
            ptw_is_data  <= 1'b0;
            ptw_is_store <= 1'b0;
            ptw_priv     <= PRIV_M;
            ptw_va       <= 32'd0;
            ptw_l0_addr  <= 32'd0;
            itlb_repl    <= '0;
            dtlb_repl    <= '0;
            for (int k = 0; k < ITLB_ENTRIES; k++) itlb[k] <= '0;
            for (int k = 0; k < DTLB_ENTRIES; k++) dtlb[k] <= '0;
        end else if (sfence_vma_i) begin
            ptw_st <= PTW_IDLE;
            for (int k = 0; k < ITLB_ENTRIES; k++) itlb[k].valid <= 1'b0;
            for (int k = 0; k < DTLB_ENTRIES; k++) dtlb[k].valid <= 1'b0;
        end else begin
            case (ptw_st)
                PTW_IDLE: begin
                    // Priority: Data TLB miss > Instruction TLB miss
                    if (d_req_i && d_trans_en && !dtlb_match) begin
                        ptw_is_data  <= 1'b1;
                        ptw_is_store <= d_is_store_i;
                        ptw_priv     <= d_priv;
                        ptw_va       <= d_va_i;
                        ptw_st       <= PTW_L1_REQ;
                    end else if (i_req_i && i_trans_en && !itlb_match) begin
                        ptw_is_data  <= 1'b0;
                        ptw_is_store <= 1'b0;
                        ptw_priv     <= i_priv;
                        ptw_va       <= i_va_i;
                        ptw_st       <= PTW_L1_REQ;
                    end
                end

                PTW_L1_REQ: begin
                    if (ptw_gnt_i) ptw_st <= PTW_L1_WAIT;
                end

                PTW_L1_WAIT: begin
                    if (ptw_rvalid_i) begin
                        if (ptw_err_i || !pte_v || (!pte_r && pte_w)) begin
                            ptw_st <= PTW_FAULT;
                        end else if (pte_r || pte_x) begin
                            // Leaf at Level 1 -> 4 MB Superpage
                            if ((ptw_rdata_i[19:10] != 10'd0) || (ptw_rdata_i[31:30] != 2'b00) ||
                                check_perm_fault(!ptw_is_data, ptw_is_store, ptw_priv,
                                                 pte_r, pte_w, pte_x, pte_u, pte_a, pte_d,
                                                 mstatus_sum_i, mstatus_mxr_i)) begin
                                ptw_st <= PTW_FAULT;
                            end else begin
                                if (ptw_is_data) begin
                                    dtlb[dtlb_repl] <= '{
                                        valid: 1'b1, superpage: 1'b1, global_p: pte_g, asid: cur_asid,
                                        vpn: ptw_va[31:12], ppn: ptw_rdata_i[29:10],
                                        perm_r: pte_r, perm_w: pte_w, perm_x: pte_x,
                                        perm_u: pte_u, perm_a: pte_a, perm_d: pte_d
                                    };
                                    dtlb_repl <= dtlb_repl + 1'b1;
                                end else begin
                                    itlb[itlb_repl] <= '{
                                        valid: 1'b1, superpage: 1'b1, global_p: pte_g, asid: cur_asid,
                                        vpn: ptw_va[31:12], ppn: ptw_rdata_i[29:10],
                                        perm_r: pte_r, perm_w: pte_w, perm_x: pte_x,
                                        perm_u: pte_u, perm_a: pte_a, perm_d: pte_d
                                    };
                                    itlb_repl <= itlb_repl + 1'b1;
                                end
                                ptw_st <= PTW_IDLE;
                            end
                        end else begin
                            // Non-leaf pointer to Level 0 (D, A, U must be 0 per Sv32 spec)
                            if (pte_d || pte_a || pte_u || (ptw_rdata_i[31:30] != 2'b00)) begin
                                ptw_st <= PTW_FAULT;
                            end else begin
                                ptw_l0_addr <= {ptw_rdata_i[29:10], ptw_va[21:12], 2'b00};
                                ptw_st      <= PTW_L0_REQ;
                            end
                        end
                    end
                end

                PTW_L0_REQ: begin
                    if (ptw_gnt_i) ptw_st <= PTW_L0_WAIT;
                end

                PTW_L0_WAIT: begin
                    if (ptw_rvalid_i) begin
                        if (ptw_err_i || !pte_v || (!pte_r && pte_w) || (!pte_r && !pte_x) ||
                            (ptw_rdata_i[31:30] != 2'b00) ||
                            check_perm_fault(!ptw_is_data, ptw_is_store, ptw_priv,
                                             pte_r, pte_w, pte_x, pte_u, pte_a, pte_d,
                                             mstatus_sum_i, mstatus_mxr_i)) begin
                            ptw_st <= PTW_FAULT;
                        end else begin
                            if (ptw_is_data) begin
                                dtlb[dtlb_repl] <= '{
                                    valid: 1'b1, superpage: 1'b0, global_p: pte_g, asid: cur_asid,
                                    vpn: ptw_va[31:12], ppn: ptw_rdata_i[29:10],
                                    perm_r: pte_r, perm_w: pte_w, perm_x: pte_x,
                                    perm_u: pte_u, perm_a: pte_a, perm_d: pte_d
                                };
                                dtlb_repl <= dtlb_repl + 1'b1;
                            end else begin
                                itlb[itlb_repl] <= '{
                                    valid: 1'b1, superpage: 1'b0, global_p: pte_g, asid: cur_asid,
                                    vpn: ptw_va[31:12], ppn: ptw_rdata_i[29:10],
                                    perm_r: pte_r, perm_w: pte_w, perm_x: pte_x,
                                    perm_u: pte_u, perm_a: pte_a, perm_d: pte_d
                                };
                                itlb_repl <= itlb_repl + 1'b1;
                            end
                            ptw_st <= PTW_IDLE;
                        end
                    end
                end

                PTW_FAULT: begin
                    // Hold 1 cycle so pipeline latches fault, then return to IDLE
                    ptw_st <= PTW_IDLE;
                end

                default: ptw_st <= PTW_IDLE;
            endcase
        end
    end
endmodule
