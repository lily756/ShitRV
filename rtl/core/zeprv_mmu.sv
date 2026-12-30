// ZEP-RV32 Compact Sv32 MMU: 1-Entry ITLB + 2-Entry DTLB + Unified Hardware PTW (~190 LUT4!)
// - Deletes 40 redundant ALU_MODE=3 comparators (d_ptw_match/i_ptw_match -> 1-bit ptw_i_aborted_r!)
// - Unifies ITLB refill with normal lookup (deletes duplicate i_ptw_fill_pa / encode_ctag / is_cacheable_pa!)
// - Parallel-in-MEM0 combinational DTLB driven by pure FF d_va_i (0 extra hit cycles!)
module zeprv_mmu #(
    parameter int ITLB_ENTRIES = 1,
    parameter int DTLB_ENTRIES = 2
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
    output logic        i_comb_pa12_o,
    output logic        i_hit_o,
    output logic [31:0] i_pa_o,
    output logic [12:0] i_pa_tag_o,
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
    output logic [12:0] d_pa_tag_o,
    output logic        d_trans_en_o,
    output logic        d_tlb_m1_o,
    output logic [12:0] d_tag0_o,
    output logic [12:0] d_tag1_o,
    output logic        d_cacheable_o,
    output logic        d_is_wb_ram_o,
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
    // Registered d_trans_en_r: priv/mprv/mpp/satp ONLY change on serialized CSR/trap/xret (>=1 cycle before MEM0!)
    // Eliminates m_mprv -> d_trans_en -> cmp_tag0 (-4.4 ns on MEM0 critical path!)
    logic       d_trans_en_r;
    wire        d_trans_en = d_trans_en_r;

    typedef struct packed {
        logic        valid;
        logic        superpage;
        logic [19:0] vpn;
        logic [19:0] ppn;
        logic        is_ram;     // ppn[19:11] == 9'b1000_0000_0 (0x8000_0000..0x807F_FFFF)
        logic        is_flash;   // ppn[19:10] == 10'b0010_0000_00 (0x2000_0000..0x203F_FFFF)
        logic        is_bootrom; // ppn[19:0]  == 20'h00000
        logic        is_fb_hi;   // ppn[19:7]  == 13'h100F (0x8078_0000..0x807F_FFFF)
        logic        perm_r, perm_w, perm_x, perm_u, perm_a, perm_d;
    } tlb_entry_t;

    tlb_entry_t itlb;
    tlb_entry_t dtlb0, dtlb1;
    logic       dtlb_lru;

    typedef enum logic [2:0] {
        PTW_IDLE, PTW_L1_REQ, PTW_L1_WAIT, PTW_L0_REQ, PTW_L0_WAIT
    } ptw_state_t;

    ptw_state_t  ptw_st;
    logic        ptw_is_data, ptw_is_store, ptw_i_aborted_r, i_ptw_refill_r;
    logic [1:0]  ptw_priv;
    logic [19:0] ptw_vpn, ptw_l0_ppn;

    wire ptw_is_l1 = (ptw_st == PTW_L1_WAIT);

    // Unified ITLB lookup VA: i_ptw_refill_r is a pure FF (severs u_icache->can_fetch->i_eff_va 13.5 ns path!)
    wire        i_do_lk   = i_lookup_en_i || (i_ptw_refill_r && i_req_i);
    wire [31:0] i_eff_va  = i_ptw_refill_r ? i_va_i : i_lookup_va_i;
    wire [19:0] i_cmp_vpn = i_eff_va[31:12];
    wire [19:0] d_cmp_vpn = d_va_i[31:12];

    wire itlb_match = itlb.valid && (itlb.vpn[19:10] == i_cmp_vpn[19:10]) &&
                      (itlb.superpage || (itlb.vpn[9:0] == i_cmp_vpn[9:0]));
    wire dtlb_m0    = dtlb0.valid && (dtlb0.vpn[19:10] == d_cmp_vpn[19:10]) &&
                      (dtlb0.superpage || (dtlb0.vpn[9:0] == d_cmp_vpn[9:0]));
    wire dtlb_m1    = dtlb1.valid && (dtlb1.vpn[19:10] == d_cmp_vpn[19:10]) &&
                      (dtlb1.superpage || (dtlb1.vpn[9:0] == d_cmp_vpn[9:0]));
    wire dtlb_match = dtlb_m0 || dtlb_m1;
    wire dtlb_repl  = !dtlb0.valid ? 1'b0 : (!dtlb1.valid ? 1'b1 : dtlb_lru);

    tlb_entry_t dtlb_sel;
    assign dtlb_sel = dtlb_m1 ? dtlb1 : dtlb0;

    wire [31:0] i_lk_pa = !i_trans_en ? i_eff_va :
                          {itlb.ppn[19:10], itlb.superpage ? i_eff_va[21:12] : itlb.ppn[9:0], i_eff_va[11:0]};
    wire [31:0] d_lk_pa = !d_trans_en ? d_va_i :
                          {dtlb_sel.ppn[19:10], dtlb_sel.superpage ? d_va_i[21:12] : dtlb_sel.ppn[9:0], d_va_i[11:0]};

    wire [12:0] i_va_tag  = encode_ctag(i_eff_va);
    wire        i_va_c    = is_cacheable_pa(i_eff_va);
    wire [9:0]  i_tlb_lo  = itlb.superpage ? i_eff_va[21:12] : itlb.ppn[9:0];
    wire [12:0] i_tlb_tag = {itlb.is_ram, itlb.is_flash, itlb.is_ram && itlb.ppn[10], i_tlb_lo};
    wire        i_tlb_fb  = itlb.superpage ? (itlb.is_ram && i_eff_va[21:19] == 3'b111 && i_eff_va[18:17] != 2'b00)
                                           : (itlb.is_fb_hi && itlb.ppn[6:5] != 2'b00);
    wire        i_tlb_c   = (itlb.is_ram && !i_tlb_fb) || itlb.is_flash || itlb.is_bootrom;
    wire [12:0] i_lk_tag  = i_trans_en ? i_tlb_tag : i_va_tag;
    wire        i_lk_c    = i_trans_en ? i_tlb_c   : i_va_c;

    // Cacheable TLB tag encoding: uncacheable entries have is_rd_cache==0 (tag don't-care -> -1 LUT level & -26 LUT!)
    wire [9:0]  d_lo0     = dtlb0.superpage ? d_va_i[21:12] : dtlb0.ppn[9:0];
    wire [9:0]  d_lo1     = dtlb1.superpage ? d_va_i[21:12] : dtlb1.ppn[9:0];
    wire [12:0] d_tag0    = {dtlb0.is_ram, dtlb0.is_flash, dtlb0.is_ram && dtlb0.ppn[10], d_lo0};
    wire [12:0] d_tag1    = {dtlb1.is_ram, dtlb1.is_flash, dtlb1.is_ram && dtlb1.ppn[10], d_lo1};
    wire [12:0] d_lk_tag  = dtlb_m1 ? d_tag1 : d_tag0;

    assign i_comb_pa12_o = 1'b0;

    wire i_perm_bad = !itlb.perm_a || !itlb.perm_x ||
                      (i_priv == PRIV_U && !itlb.perm_u) ||
                      (i_priv == PRIV_S &&  itlb.perm_u);

    wire d_u_bad0   = (d_priv == PRIV_U && !dtlb0.perm_u) ||
                      (d_priv == PRIV_S &&  dtlb0.perm_u && !mstatus_sum_i);
    wire d_u_bad1   = (d_priv == PRIV_U && !dtlb1.perm_u) ||
                      (d_priv == PRIV_S &&  dtlb1.perm_u && !mstatus_sum_i);
    wire d_perm_b0  = !dtlb0.perm_a || d_u_bad0 ||
                      (d_is_store_i ? (!dtlb0.perm_d || !dtlb0.perm_w)
                                    : !(dtlb0.perm_r || (mstatus_mxr_i && dtlb0.perm_x)));
    wire d_perm_b1  = !dtlb1.perm_a || d_u_bad1 ||
                      (d_is_store_i ? (!dtlb1.perm_d || !dtlb1.perm_w)
                                    : !(dtlb1.perm_r || (mstatus_mxr_i && dtlb1.perm_x)));
    wire d_perm_bad = dtlb_m1 ? d_perm_b1 : d_perm_b0;

    wire d_va_is_fb = (d_va_i[21:19] == 3'b111) && (d_va_i[18:17] != 2'b00);
    wire d_fb0      = dtlb0.superpage ? (dtlb0.is_ram && d_va_is_fb) : (dtlb0.is_fb_hi && dtlb0.ppn[6:5] != 2'b00);
    wire d_fb1      = dtlb1.superpage ? (dtlb1.is_ram && d_va_is_fb) : (dtlb1.is_fb_hi && dtlb1.ppn[6:5] != 2'b00);
    wire d_wb0      = dtlb0.is_ram && !d_fb0;
    wire d_wb1      = dtlb1.is_ram && !d_fb1;
    wire d_c0       = d_wb0 || dtlb0.is_flash || dtlb0.is_bootrom;
    wire d_c1       = d_wb1 || dtlb1.is_flash || dtlb1.is_bootrom;
    wire d_lk_wb    = dtlb_m1 ? d_wb1 : d_wb0;
    wire d_lk_c     = dtlb_m1 ? d_c1  : d_c0;

    logic        i_hit_r, i_fault_r, d_ptw_fault_r;
    logic [31:0] i_pa_r;
    logic [12:0] i_pa_tag_r;
    logic        i_cacheable_r;

    assign i_hit_o       = i_hit_r;
    assign i_pa_o        = i_pa_r;
    assign i_pa_tag_o    = i_pa_tag_r;
    assign i_cacheable_o = i_cacheable_r;
    assign i_fault_o     = i_fault_r;

    wire   d_hit_comb    = !d_trans_en || dtlb_match;
    assign d_hit_o       = d_hit_comb || d_ptw_fault_r;
    assign d_pa_o        = d_lk_pa;
    assign d_pa_tag_o    = d_lk_tag;
    assign d_trans_en_o  = d_trans_en;
    assign d_tlb_m1_o    = dtlb_m1;
    assign d_tag0_o      = d_tag0;
    assign d_tag1_o      = d_tag1;
    assign d_cacheable_o = d_lk_c;
    assign d_is_wb_ram_o = d_lk_wb;
    assign d_fault_o     = d_ptw_fault_r || (d_trans_en && dtlb_match && d_perm_bad);

    assign ptw_req_o  = (ptw_st == PTW_L1_REQ) || (ptw_st == PTW_L0_REQ);
    assign ptw_addr_o = (ptw_st == PTW_L1_REQ || ptw_st == PTW_L1_WAIT)
                        ? {root_ppn, ptw_vpn[19:10], 2'b00}
                        : {ptw_l0_ppn, ptw_vpn[9:0], 2'b00};

    wire pte_v = ptw_rdata_i[0], pte_r = ptw_rdata_i[1], pte_w = ptw_rdata_i[2];
    wire pte_x = ptw_rdata_i[3], pte_u = ptw_rdata_i[4], pte_a = ptw_rdata_i[6], pte_d = ptw_rdata_i[7];

    wire ptw_leaf     = pte_r || pte_x;
    wire ptw_u_bad    = (ptw_priv == PRIV_U && !pte_u) ||
                        (ptw_priv == PRIV_S &&  pte_u && (!ptw_is_data || !mstatus_sum_i));
    wire ptw_perm_bad = !pte_a || ptw_u_bad ||
                        (!ptw_is_data ? !pte_x :
                         (ptw_is_store ? (!pte_d || !pte_w) : !(pte_r || (mstatus_mxr_i && pte_x))));
    wire ptw_base_bad = ptw_err_i || !pte_v || (!pte_r && pte_w) || (ptw_rdata_i[31:30] != 2'b00);
    wire ptw_do_next  = ptw_is_l1 && !ptw_base_bad && !ptw_leaf && !pte_d && !pte_a && !pte_u;
    wire ptw_do_fill  = !ptw_base_bad && ptw_leaf && !(ptw_is_l1 && (ptw_rdata_i[19:10] != 10'd0)) && !ptw_perm_bad;
    wire ptw_do_fault = !ptw_do_next && !ptw_do_fill;

    wire [19:0] ptw_ppn_raw = ptw_rdata_i[29:10];
    wire        ptw_is_ram  = (ptw_ppn_raw[19:11] == 9'b1000_0000_0);
    wire        ptw_is_fls  = (ptw_ppn_raw[19:10] == 10'b0010_0000_00);
    wire        ptw_is_rom  = (ptw_ppn_raw == 20'h00000);
    wire        ptw_is_fbh  = (ptw_ppn_raw[19:7] == 13'h100F);

    tlb_entry_t ptw_new_ent;
    assign ptw_new_ent = '{
        valid: 1'b1, superpage: ptw_is_l1, vpn: ptw_vpn, ppn: ptw_ppn_raw,
        is_ram: ptw_is_ram, is_flash: ptw_is_fls, is_bootrom: ptw_is_rom, is_fb_hi: ptw_is_fbh,
        perm_r: pte_r, perm_w: pte_w, perm_x: pte_x, perm_u: pte_u, perm_a: pte_a, perm_d: pte_d
    };

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ptw_st <= PTW_IDLE; ptw_is_data <= 1'b0; ptw_is_store <= 1'b0;
            ptw_i_aborted_r <= 1'b0; i_ptw_refill_r <= 1'b0;
            ptw_priv <= PRIV_M; ptw_vpn <= 20'd0; ptw_l0_ppn <= 20'd0;
            i_hit_r <= 1'b0; i_pa_r <= 32'd0; i_pa_tag_r <= 13'd0; i_cacheable_r <= 1'b0; i_fault_r <= 1'b0;
            d_ptw_fault_r <= 1'b0;
            itlb     <= '0;
            dtlb0    <= '0;
            dtlb1    <= '0;
            dtlb_lru <= 1'b0;
            d_trans_en_r <= 1'b0;
        end else if (sfence_vma_i) begin
            d_trans_en_r <= sv32_en && (d_priv != PRIV_M);
            ptw_st <= PTW_IDLE;
            ptw_i_aborted_r <= 1'b0; i_ptw_refill_r <= 1'b0;
            i_hit_r <= 1'b0; i_fault_r <= 1'b0;
            d_ptw_fault_r <= 1'b0;
            itlb.valid  <= 1'b0;
            dtlb0.valid <= 1'b0;
            dtlb1.valid <= 1'b0;
            dtlb_lru    <= 1'b0;
        end else begin
            d_trans_en_r <= sv32_en && (d_priv != PRIV_M);
            i_ptw_refill_r <= 1'b0;
            if (!d_req_i) d_ptw_fault_r <= 1'b0;
            if (ptw_st != PTW_IDLE && !ptw_is_data && (!i_req_i || i_lookup_en_i))
                ptw_i_aborted_r <= 1'b1;

            if (i_do_lk) begin
                i_hit_r       <= !i_trans_en || itlb_match;
                i_pa_r        <= i_lk_pa;
                i_pa_tag_r    <= i_lk_tag;
                i_cacheable_r <= i_lk_c;
                i_fault_r     <= i_trans_en && itlb_match && i_perm_bad;
            end

            if (d_req_i && d_trans_en && dtlb_match)
                dtlb_lru <= dtlb_m0;

            case (ptw_st)
                PTW_IDLE: begin
                    if (d_req_i && !d_hit_o && d_trans_en) begin
                        ptw_is_data <= 1'b1; ptw_is_store <= d_is_store_i;
                        ptw_priv <= d_priv; ptw_vpn <= d_va_i[31:12]; ptw_st <= PTW_L1_REQ;
                    end else if (i_req_i && !i_hit_r && !i_ptw_refill_r && i_trans_en) begin
                        ptw_is_data <= 1'b0; ptw_is_store <= 1'b0; ptw_i_aborted_r <= 1'b0;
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
                            if (ptw_is_data) begin
                                if (dtlb_repl) dtlb1 <= ptw_new_ent;
                                else           dtlb0 <= ptw_new_ent;
                                dtlb_lru <= ~dtlb_repl;
                            end else begin
                                itlb <= ptw_new_ent;
                            end
                        end
                        if (ptw_is_data && d_req_i && ptw_do_fault) begin
                            d_ptw_fault_r <= 1'b1;
                        end else if (!ptw_is_data && i_req_i && !i_lookup_en_i && !ptw_i_aborted_r) begin
                            if (ptw_do_fault) begin
                                i_hit_r   <= 1'b1;
                                i_fault_r <= 1'b1;
                            end else begin
                                // Re-run normal ITLB lookup on next cycle (reuses i_lk_pa/tag/c!)
                                i_ptw_refill_r <= 1'b1;
                            end
                        end
                        ptw_st <= PTW_IDLE;
                    end
                end

                default: ptw_st <= PTW_IDLE;
            endcase
        end
    end
endmodule
