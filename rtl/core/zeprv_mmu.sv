// ZEP-RV32 Ultra-Compact Sv32 MMU: 1-entry ITLB + 1-entry DTLB + Unified Hardware PTW (~230 LUT4!)
// Computes encode_ctag / is_cacheable_pa directly from registered i_pa_r/d_pa_r (saves 113 LUT4 + 32 FF!).
module zeprv_mmu #(
    parameter int ITLB_ENTRIES = 1,
    parameter int DTLB_ENTRIES = 1
) (
    input  logic        clk,
    input  logic        rst_n,

    input  logic [31:0] satp_i,
    input  logic [1:0]  priv_i,
    input  logic        mstatus_sum_i,
    input  logic        mstatus_mxr_i,
    input  logic        mstatus_mprv_i,
    input  logic [1:0]  mstatus_mpp_i,
    input  logic        sfence_vma_i,

    input  logic        i_lookup_en_i,
    input  logic [31:0] i_lookup_va_i,
    input  logic        i_req_i,
    input  logic [31:0] i_va_i,
    output logic        i_hit_o,
    output logic [31:0] i_pa_o,
    output logic [14:0] i_pa_tag_o,
    output logic        i_cacheable_o,
    output logic        i_fault_o,

    input  logic        d_lookup_en_i,
    input  logic        d_lookup_we_i,
    input  logic [31:0] d_lookup_va_i,
    input  logic        d_req_i,
    input  logic        d_is_store_i,
    input  logic [31:0] d_va_i,
    output logic        d_hit_o,
    output logic [31:0] d_pa_o,
    output logic [14:0] d_pa_tag_o,
    output logic        d_cacheable_o,
    output logic        d_fault_o,

    output logic        ptw_req_o,
    output logic [31:0] ptw_addr_o,
    input  logic        ptw_gnt_i,
    input  logic        ptw_rvalid_i,
    input  logic [31:0] ptw_rdata_i,
    input  logic        ptw_err_i
);
    import zeprv_pkg::*;

    wire        sv32_en    = satp_i[31];
    wire [19:0] root_ppn   = satp_i[19:0];
    wire [1:0]  i_priv     = priv_i;
    wire [1:0]  d_priv     = (priv_i == PRIV_M && mstatus_mprv_i) ? mstatus_mpp_i : priv_i;
    wire        i_trans_en = sv32_en && (i_priv != PRIV_M);
    wire        d_trans_en = sv32_en && (d_priv != PRIV_M);

    typedef struct packed {
        logic        valid;
        logic        superpage;
        logic [19:0] vpn;
        logic [19:0] ppn;
        logic        perm_r, perm_w, perm_x, perm_u, perm_a, perm_d;
    } tlb_entry_t;

    tlb_entry_t itlb, dtlb;

    function automatic logic check_perm_fault(
        input logic       is_fetch,
        input logic       is_store,
        input logic [1:0] eff_priv,
        input logic       r, w, x, u, a, d,
        input logic       sum, mxr
    );
        if (!a) return 1'b1;
        if (is_store && !d) return 1'b1;
        if (eff_priv == PRIV_U && !u) return 1'b1;
        if (is_fetch)      return !x || (eff_priv == PRIV_S && u);
        else if (is_store) return !w || (eff_priv == PRIV_S && u && !sum);
        else               return !(r || (mxr && x)) || (eff_priv == PRIV_S && u && !sum);
    endfunction

    wire itlb_match = itlb.valid && (itlb.vpn[19:10] == i_lookup_va_i[31:22]) &&
                      (itlb.superpage || (itlb.vpn[9:0] == i_lookup_va_i[21:12]));
    wire dtlb_match = dtlb.valid && (dtlb.vpn[19:10] == d_lookup_va_i[31:22]) &&
                      (dtlb.superpage || (dtlb.vpn[9:0] == d_lookup_va_i[21:12]));

    logic        i_hit_r, i_fault_r, d_hit_r, d_fault_r;
    logic [31:0] i_pa_r, d_pa_r;

    assign i_hit_o       = i_hit_r;
    assign i_pa_o        = i_pa_r;
    assign i_pa_tag_o    = encode_ctag(i_pa_r);
    assign i_cacheable_o = is_cacheable_pa(i_pa_r);
    assign i_fault_o     = i_fault_r;

    assign d_hit_o       = d_hit_r;
    assign d_pa_o        = d_pa_r;
    assign d_pa_tag_o    = encode_ctag(d_pa_r);
    assign d_cacheable_o = is_cacheable_pa(d_pa_r);
    assign d_fault_o     = d_fault_r;

    wire [31:0] i_lk_pa = !i_trans_en ? i_lookup_va_i :
                          {itlb.ppn[19:10], itlb.superpage ? i_lookup_va_i[21:12] : itlb.ppn[9:0], i_lookup_va_i[11:0]};
    wire [31:0] d_lk_pa = !d_trans_en ? d_lookup_va_i :
                          {dtlb.ppn[19:10], dtlb.superpage ? d_lookup_va_i[21:12] : dtlb.ppn[9:0], d_lookup_va_i[11:0]};

    typedef enum logic [2:0] {
        PTW_IDLE, PTW_L1_REQ, PTW_L1_WAIT, PTW_L0_REQ, PTW_L0_WAIT
    } ptw_state_t;

    ptw_state_t  ptw_st;
    logic        ptw_is_data, ptw_is_store;
    logic [1:0]  ptw_priv;
    logic [19:0] ptw_vpn, ptw_l0_ppn;

    assign ptw_req_o  = (ptw_st == PTW_L1_REQ) || (ptw_st == PTW_L0_REQ);
    assign ptw_addr_o = (ptw_st == PTW_L1_REQ || ptw_st == PTW_L1_WAIT)
                        ? {root_ppn, ptw_vpn[19:10], 2'b00}
                        : {ptw_l0_ppn, ptw_vpn[9:0], 2'b00};

    wire pte_v = ptw_rdata_i[0], pte_r = ptw_rdata_i[1], pte_w = ptw_rdata_i[2];
    wire pte_x = ptw_rdata_i[3], pte_u = ptw_rdata_i[4], pte_a = ptw_rdata_i[6], pte_d = ptw_rdata_i[7];

    wire ptw_is_l1    = (ptw_st == PTW_L1_WAIT);
    wire ptw_leaf     = pte_r || pte_x;
    wire ptw_perm_bad = check_perm_fault(!ptw_is_data, ptw_is_store, ptw_priv,
                                         pte_r, pte_w, pte_x, pte_u, pte_a, pte_d,
                                         mstatus_sum_i, mstatus_mxr_i);
    wire ptw_base_bad = ptw_err_i || !pte_v || (!pte_r && pte_w) || (ptw_rdata_i[31:30] != 2'b00);
    wire ptw_do_next  = ptw_is_l1 && !ptw_base_bad && !ptw_leaf && !pte_d && !pte_a && !pte_u;
    wire ptw_do_fill  = !ptw_base_bad && ptw_leaf && !(ptw_is_l1 && (ptw_rdata_i[19:10] != 10'd0)) && !ptw_perm_bad;
    wire ptw_do_fault = !ptw_do_next && !ptw_do_fill;

    wire [11:0] active_va_lo = ptw_is_data ? d_va_i[11:0] : i_va_i[11:0];
    wire [31:0] ptw_fill_pa  = {ptw_rdata_i[29:20], ptw_is_l1 ? ptw_vpn[9:0] : ptw_rdata_i[19:10], active_va_lo};
    wire        d_ptw_match  = d_req_i && !d_hit_r && (ptw_vpn == d_va_i[31:12]);
    wire        i_ptw_match  = i_req_i && !i_hit_r && (ptw_vpn == i_va_i[31:12]);

    tlb_entry_t ptw_new_ent;
    assign ptw_new_ent = '{
        valid: 1'b1, superpage: ptw_is_l1, vpn: ptw_vpn, ppn: ptw_rdata_i[29:10],
        perm_r: pte_r, perm_w: pte_w, perm_x: pte_x, perm_u: pte_u, perm_a: pte_a, perm_d: pte_d
    };

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ptw_st <= PTW_IDLE; ptw_is_data <= 1'b0; ptw_is_store <= 1'b0;
            ptw_priv <= PRIV_M; ptw_vpn <= 20'd0; ptw_l0_ppn <= 20'd0;
            i_hit_r <= 1'b0; i_pa_r <= 32'd0; i_fault_r <= 1'b0;
            d_hit_r <= 1'b0; d_pa_r <= 32'd0; d_fault_r <= 1'b0;
            itlb <= '0; dtlb <= '0;
        end else if (sfence_vma_i) begin
            ptw_st <= PTW_IDLE;
            i_hit_r <= 1'b0; i_fault_r <= 1'b0;
            d_hit_r <= 1'b0; d_fault_r <= 1'b0;
            itlb.valid <= 1'b0; dtlb.valid <= 1'b0;
        end else begin
            if (i_lookup_en_i) begin
                if (!i_trans_en || itlb_match) begin
                    i_hit_r   <= 1'b1;
                    i_pa_r    <= i_lk_pa;
                    i_fault_r <= i_trans_en && check_perm_fault(1'b1, 1'b0, i_priv,
                                     itlb.perm_r, itlb.perm_w, itlb.perm_x,
                                     itlb.perm_u, itlb.perm_a, itlb.perm_d,
                                     mstatus_sum_i, mstatus_mxr_i);
                end else begin
                    i_hit_r <= 1'b0; i_fault_r <= 1'b0;
                end
            end

            if (d_lookup_en_i) begin
                if (!d_trans_en || dtlb_match) begin
                    d_hit_r   <= 1'b1;
                    d_pa_r    <= d_lk_pa;
                    d_fault_r <= d_trans_en && check_perm_fault(1'b0, d_lookup_we_i, d_priv,
                                     dtlb.perm_r, dtlb.perm_w, dtlb.perm_x,
                                     dtlb.perm_u, dtlb.perm_a, dtlb.perm_d,
                                     mstatus_sum_i, mstatus_mxr_i);
                end else begin
                    d_hit_r <= 1'b0; d_fault_r <= 1'b0;
                end
            end

            case (ptw_st)
                PTW_IDLE: begin
                    if (d_req_i && !d_hit_r && d_trans_en) begin
                        ptw_is_data <= 1'b1; ptw_is_store <= d_is_store_i;
                        ptw_priv <= d_priv; ptw_vpn <= d_va_i[31:12]; ptw_st <= PTW_L1_REQ;
                    end else if (i_req_i && !i_hit_r && i_trans_en) begin
                        ptw_is_data <= 1'b0; ptw_is_store <= 1'b0;
                        ptw_priv <= i_priv; ptw_vpn <= i_va_i[31:12]; ptw_st <= PTW_L1_REQ;
                    end
                end

                PTW_L1_REQ: if (ptw_gnt_i) ptw_st <= PTW_L1_WAIT;
                PTW_L0_REQ: if (ptw_gnt_i) ptw_st <= PTW_L0_WAIT;

                PTW_L1_WAIT, PTW_L0_WAIT: if (ptw_rvalid_i) begin
                    if (ptw_do_next) begin
                        ptw_l0_ppn <= ptw_rdata_i[29:10];
                        ptw_st     <= PTW_L0_REQ;
                    end else begin
                        if (ptw_do_fill) begin
                            if (ptw_is_data) dtlb <= ptw_new_ent;
                            else             itlb <= ptw_new_ent;
                        end
                        if (ptw_is_data && d_ptw_match) begin
                            d_hit_r <= 1'b1; d_fault_r <= ptw_do_fault; d_pa_r <= ptw_fill_pa;
                        end else if (!ptw_is_data && i_ptw_match) begin
                            i_hit_r <= 1'b1; i_fault_r <= ptw_do_fault; i_pa_r <= ptw_fill_pa;
                        end
                        ptw_st <= PTW_IDLE;
                    end
                end

                default: ptw_st <= PTW_IDLE;
            endcase
        end
    end
endmodule
