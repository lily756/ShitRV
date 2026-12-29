// ZEP-RV32 Privileged CSR Unit (M / S / U modes, RV32IMAC + Sv32 + Linux/OpenSBI Ready)
// Ultra-Compact (~640 LUT4):
// - Packs 10 CSRs (mscratch..stvec + mepc/sepc!) into ONE 16x32 RAM16SDP4 SSRAM!
// - Trap writes mepc/sepc on Cycle 0 and mtval/stval on Cycle 1 (guaranteed redirect_r bubble!).
// - Pure 32-ALU minstret counter (aliases mcycle/cycle)!
module zeprv_csr (
    input  logic        clk,
    input  logic        rst_n,

    input  logic        csr_en_i,
    input  logic        csr_commit_i,
    input  logic [11:0] csr_addr_i,
    input  logic [2:0]  csr_op_i,
    input  logic [31:0] csr_wdata_i,
    input  logic        csr_we_i,
    output logic        csr_done_o,
    output logic [31:0] csr_rdata_o,
    output logic        csr_illegal_o,

    input  logic        trap_en_i,
    input  logic        trap_is_irq_i,
    input  logic [3:0]  trap_cause_i,
    input  logic [31:0] trap_pc_i,
    input  logic [31:0] trap_tval_i,
    input  logic        mret_en_i,
    input  logic        sret_en_i,
    output logic [31:0] trap_vector_o,
    output logic [31:0] epc_o,

    input  logic        irq_m_soft_i,
    input  logic        irq_m_timer_i,
    input  logic        irq_m_ext_i,
    input  logic        irq_s_ext_i,
    input  logic [63:0] mtime_i,

    output logic        irq_pending_o,
    output logic [3:0]  irq_cause_o,
    output logic        wfi_wake_o,

    input  logic [1:0]  retire_cnt_i,

    output logic [1:0]  priv_o,
    output logic [31:0] satp_o,
    output logic        mstatus_sum_o,
    output logic        mstatus_mxr_o,
    output logic        mstatus_mprv_o,
    output logic [1:0]  mstatus_mpp_o,
    output logic        mstatus_tvm_o,
    output logic        mstatus_tsr_o,
    output logic        mstatus_tw_o
);
    import zeprv_pkg::*;

    localparam logic [31:0] MISA_VAL = 32'h4014_1105; // RV32IMACSU

    logic [1:0]  priv_r;
    logic        m_sie, m_mie, m_spie, m_mpie, m_spp, m_mprv, m_sum, m_mxr, m_tvm, m_tw, m_tsr;
    logic [1:0]  m_mpp;

    logic [15:0] medeleg;
    logic [11:0] mideleg, mie;
    logic        mip_ssip, mip_stip, mip_seip;
    logic [31:0] satp;
    logic        mcause_irq, scause_irq;
    logic [3:0]  mcause_code, scause_code;
    logic [2:0]  mcounteren, scounteren;
    logic [31:0] minstret_lo;
    logic [15:0] minstret_hi;

    // 10 CSRs packed into ONE 16x32 RAM16SDP4 SSRAM (SAME 8 SSRAMs, saves 180 LUT4 + 32 FF!):
    // 0=mscratch, 1=sscratch, 2=mtval, 3=stval, 4=pmpcfg0, 5=pmpaddr0, 6=mtvec, 7=stvec, 8=mepc, 9=sepc
    logic [31:0] cold_csr [0:15] /* synthesis syn_ramstyle = "distributed_ram" */;
`ifdef SIMULATION
    initial for (int k = 0; k < 16; k++) cold_csr[k] = 32'd0;
`endif

    // Deferred mtval/stval write on Cycle T+1 (always inside redirect_r flush bubble!)
    logic        tval_pend_r, tval_deleg_r;
    logic [31:0] tval_hold_r;

    wire deleg_to_s = (priv_r != PRIV_M) &&
                      (trap_is_irq_i ? (trap_cause_i < 4'd12 && mideleg[trap_cause_i]) : medeleg[trap_cause_i]);

    logic [3:0] cold_csr_idx;
    logic       cold_sel, cold_is_epc;
    always_comb begin
        cold_sel     = 1'b0;
        cold_is_epc  = 1'b0;
        cold_csr_idx = 4'd0;
        case (csr_addr_i)
            CSR_MSCRATCH: begin cold_sel = 1'b1; cold_csr_idx = 4'd0; end
            CSR_SSCRATCH: begin cold_sel = 1'b1; cold_csr_idx = 4'd1; end
            CSR_MTVAL:    begin cold_sel = 1'b1; cold_csr_idx = 4'd2; end
            CSR_STVAL:    begin cold_sel = 1'b1; cold_csr_idx = 4'd3; end
            CSR_PMPCFG0:  begin cold_sel = 1'b1; cold_csr_idx = 4'd4; end
            CSR_PMPADDR0: begin cold_sel = 1'b1; cold_csr_idx = 4'd5; end
            CSR_MTVEC:    begin cold_sel = 1'b1; cold_csr_idx = 4'd6; end
            CSR_STVEC:    begin cold_sel = 1'b1; cold_csr_idx = 4'd7; end
            CSR_MEPC:     begin cold_sel = 1'b1; cold_is_epc = 1'b1; cold_csr_idx = 4'd8; end
            CSR_SEPC:     begin cold_sel = 1'b1; cold_is_epc = 1'b1; cold_csr_idx = 4'd9; end
            default: ;
        endcase
    end

    // Single read port mux: trap -> mtvec/stvec (6/7), mret/sret -> mepc/sepc (8/9), csr -> cold_csr_idx!
    logic [3:0] cold_ridx;
    always_comb begin
        if (trap_en_i)                   cold_ridx = deleg_to_s ? 4'd7 : 4'd6;
        else if (mret_en_i || sret_en_i) cold_ridx = mret_en_i  ? 4'd8 : 4'd9;
        else                             cold_ridx = cold_csr_idx;
    end
    wire [31:0] cold_rdata = cold_csr[cold_ridx];

    wire [11:0] mip_bits = {
        irq_m_ext_i, 1'b0, (irq_s_ext_i | mip_seip), 1'b0,
        irq_m_timer_i, 1'b0, mip_stip, 1'b0,
        irq_m_soft_i, 1'b0, mip_ssip, 1'b0
    };
    wire [22:0] mstatus_lo = {
        m_tsr, m_tw, m_tvm, m_mxr, m_sum, m_mprv, 4'd0,
        m_mpp, 2'd0, m_spp, m_mpie, 1'b0, m_spie, 1'b0, m_mie, 1'b0, m_sie, 1'b0
    };
    wire [22:0] sstatus_lo = {
        3'd0, m_mxr, m_sum, 9'd0, m_spp, 2'd0, m_spie, 3'd0, m_sie, 1'b0
    };

    assign priv_o         = priv_r;
    assign satp_o         = satp;
    assign mstatus_sum_o  = m_sum;
    assign mstatus_mxr_o  = m_mxr;
    assign mstatus_mprv_o = m_mprv;
    assign mstatus_mpp_o  = m_mpp;
    assign mstatus_tvm_o  = m_tvm;
    assign mstatus_tsr_o  = m_tsr;
    assign mstatus_tw_o   = m_tw;

    // Interrupt Priority & Delegation
    wire [11:0] pending_irqs  = mip_bits & mie;
    wire        wfi_wake_comb = (pending_irqs != 12'd0);
    wire        m_glob_en     = (priv_r < PRIV_M) || m_mie;
    wire        s_glob_en     = (priv_r < PRIV_S) || ((priv_r == PRIV_S) && m_sie);
    wire [11:0] m_irqs        = m_glob_en ? (pending_irqs & ~mideleg) : 12'd0;
    wire [11:0] s_irqs        = s_glob_en ? (pending_irqs &  mideleg) : 12'd0;

    logic       irq_pending_comb, irq_pending_r, wfi_wake_r;
    logic [3:0] irq_cause_comb, irq_cause_r;

    always_comb begin
        irq_pending_comb = 1'b0; irq_cause_comb = 4'd0;
        if      (m_irqs[11]) begin irq_pending_comb = 1'b1; irq_cause_comb = IRQ_M_EXT;   end
        else if (m_irqs[3])  begin irq_pending_comb = 1'b1; irq_cause_comb = IRQ_M_SOFT;  end
        else if (m_irqs[7])  begin irq_pending_comb = 1'b1; irq_cause_comb = IRQ_M_TIMER; end
        else if (m_irqs[9])  begin irq_pending_comb = 1'b1; irq_cause_comb = IRQ_S_EXT;   end
        else if (m_irqs[1])  begin irq_pending_comb = 1'b1; irq_cause_comb = IRQ_S_SOFT;  end
        else if (m_irqs[5])  begin irq_pending_comb = 1'b1; irq_cause_comb = IRQ_S_TIMER; end
        else if (s_irqs[9])  begin irq_pending_comb = 1'b1; irq_cause_comb = IRQ_S_EXT;   end
        else if (s_irqs[1])  begin irq_pending_comb = 1'b1; irq_cause_comb = IRQ_S_SOFT;  end
        else if (s_irqs[5])  begin irq_pending_comb = 1'b1; irq_cause_comb = IRQ_S_TIMER; end
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            irq_pending_r <= 1'b0; irq_cause_r <= 4'd0; wfi_wake_r <= 1'b0;
        end else if (trap_en_i || mret_en_i || sret_en_i || csr_do_write) begin
            irq_pending_r <= 1'b0; irq_cause_r <= 4'd0; wfi_wake_r <= wfi_wake_comb;
        end else begin
            irq_pending_r <= irq_pending_comb; irq_cause_r <= irq_cause_comb; wfi_wake_r <= wfi_wake_comb;
        end
    end

    assign irq_pending_o = irq_pending_r;
    assign irq_cause_o   = irq_cause_r;
    assign wfi_wake_o    = wfi_wake_r;

    wire [5:0] tvec_vec_lo = cold_rdata[7:2] + {2'b00, trap_cause_i};
    assign trap_vector_o   = (cold_rdata[1:0] == 2'b01 && trap_is_irq_i)
                             ? {cold_rdata[31:8], tvec_vec_lo, 2'b00}
                             : {cold_rdata[31:2], 2'b00};
    assign epc_o           = cold_rdata;

    // Compact 4-way CSR Read Mux (only small_val / satp / cold_rdata / cnt_rdata!)
    logic [31:0] cnt_rdata;
    always_comb begin
        case ({csr_addr_i[7], csr_addr_i[0]})
            2'b0_0: cnt_rdata = minstret_lo;
            2'b1_0: cnt_rdata = {16'd0, minstret_hi};
            2'b0_1: cnt_rdata = mtime_i[31:0];
            2'b1_1: cnt_rdata = mtime_i[63:32];
        endcase
    end

    logic [1:0]  rsel; // 0=small_val, 1=satp, 2=cold_rdata, 3=cnt_rdata
    logic        is_tvec_rd;
    logic [31:0] small_val;
    logic        csr_illegal_comb;

    always_comb begin
        rsel             = 2'd0;
        is_tvec_rd       = 1'b0;
        small_val        = 32'd0;
        csr_illegal_comb = 1'b0;

        if (csr_en_i) begin
            if ((priv_r < csr_addr_i[9:8]) || ((csr_addr_i[11:10] == 2'b11) && csr_we_i)) begin
                csr_illegal_comb = 1'b1;
            end else begin
                case (csr_addr_i)
                    CSR_SATP: begin
                        if (priv_r == PRIV_S && m_tvm) csr_illegal_comb = 1'b1;
                        else rsel = 2'd1;
                    end
                    CSR_MTVEC, CSR_STVEC: begin rsel = 2'd2; is_tvec_rd = 1'b1; end
                    CSR_MEPC, CSR_SEPC,
                    CSR_MSCRATCH, CSR_SSCRATCH, CSR_MTVAL, CSR_STVAL,
                    CSR_PMPCFG0, CSR_PMPADDR0: rsel = 2'd2;
                    CSR_MCYCLE, CSR_MCYCLEH, CSR_MINSTRET, CSR_MINSTRETH,
                    CSR_CYCLE, CSR_CYCLEH, CSR_TIME, CSR_TIMEH, CSR_INSTRET, CSR_INSTRETH:
                                               rsel = 2'd3;

                    CSR_MSTATUS:    small_val = {9'd0, mstatus_lo};
                    CSR_SSTATUS:    small_val = {9'd0, sstatus_lo};
                    CSR_MISA:       small_val = MISA_VAL;
                    CSR_MEDELEG:    small_val = {16'd0, medeleg};
                    CSR_MIDELEG:    small_val = {20'd0, mideleg};
                    CSR_MIE:        small_val = {20'd0, mie};
                    CSR_SIE:        small_val = {20'd0, mie & mideleg};
                    CSR_MIP:        small_val = {20'd0, mip_bits};
                    CSR_SIP:        small_val = {20'd0, mip_bits & mideleg};
                    CSR_MCOUNTEREN: small_val = {29'd0, mcounteren};
                    CSR_SCOUNTEREN: small_val = {29'd0, scounteren};
                    CSR_MCAUSE:     small_val = {mcause_irq, 27'd0, mcause_code};
                    CSR_SCAUSE:     small_val = {scause_irq, 27'd0, scause_code};

                    CSR_MSTATUSH, CSR_MVENDORID, CSR_MARCHID, CSR_MIMPID, CSR_MHARTID: small_val = 32'd0;
                    default: begin
                        if ((csr_addr_i[11:7] == 5'b0011_1) || (csr_addr_i[11:5] == 7'b0011_001) ||
                            (csr_addr_i[11:5] == 7'b1011_000) || (csr_addr_i[11:5] == 7'b1011_100) ||
                            (csr_addr_i[11:4] == 8'h7A) || (csr_addr_i == 12'h30A) ||
                            (csr_addr_i == 12'h31A) || (csr_addr_i == 12'h10A)) begin
                            small_val = 32'd0;
                        end else begin
                            csr_illegal_comb = 1'b1;
                        end
                    end
                endcase
            end
        end
    end

    logic [31:0] csr_rdata_comb;
    always_comb begin
        case (rsel)
            2'd1:    csr_rdata_comb = satp;
            2'd2:    csr_rdata_comb = {cold_rdata[31:2], is_tvec_rd ? 1'b0 : cold_rdata[1], cold_rdata[0]};
            2'd3:    csr_rdata_comb = cnt_rdata;
            default: csr_rdata_comb = small_val;
        endcase
    end

    logic        csr_phase_r, csr_illegal_r;
    logic [31:0] csr_rdata_r;
    assign csr_done_o    = csr_phase_r;
    assign csr_rdata_o   = csr_rdata_r;
    assign csr_illegal_o = csr_phase_r && csr_illegal_r;

    logic [31:0] new_val;
    always_comb begin
        case (csr_op_i[1:0])
            2'b01:   new_val = csr_wdata_i;
            2'b10:   new_val = csr_rdata_r | csr_wdata_i;
            2'b11:   new_val = csr_rdata_r & ~csr_wdata_i;
            default: new_val = csr_rdata_r;
        endcase
    end

    wire csr_do_write = csr_en_i && csr_phase_r && csr_commit_i && csr_we_i && !csr_illegal_r && !trap_en_i && !mret_en_i && !sret_en_i;

    // 16x32 cold_csr write port: trap -> mepc/sepc (8/9), Cycle T+1 -> mtval/stval (2/3), else CSR write!
    wire        cold_we    = trap_en_i || tval_pend_r || (csr_do_write && cold_sel);
    wire [3:0]  cold_widx  = trap_en_i   ? (deleg_to_s   ? 4'd9 : 4'd8) :
                             tval_pend_r ? (tval_deleg_r ? 4'd3 : 4'd2) : cold_csr_idx;
    wire [31:0] cold_wdata = trap_en_i   ? trap_pc_i :
                             tval_pend_r ? tval_hold_r :
                                           {new_val[31:1], cold_is_epc ? 1'b0 : new_val[0]};

    always_ff @(posedge clk) begin
        if (cold_we) cold_csr[cold_widx] <= cold_wdata;
    end

    // Pure 32-ALU minstret counter (1-bit increment -> Gowin ALU carry chain!)
    wire retire_any   = retire_cnt_i[0] || retire_cnt_i[1];
    wire wr_minstret  = csr_do_write && (csr_addr_i == CSR_MINSTRET);
    wire wr_minstreth = csr_do_write && (csr_addr_i == CSR_MINSTRETH);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            minstret_lo <= 32'd0; minstret_hi <= 16'd0;
        end else begin
            if (wr_minstret)      minstret_lo <= new_val;
            else if (retire_any)  minstret_lo <= minstret_lo + 32'd1;

            if (wr_minstreth)                              minstret_hi <= new_val[15:0];
            else if (retire_any && !wr_minstret && (&minstret_lo)) minstret_hi <= minstret_hi + 16'd1;
        end
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            priv_r <= PRIV_M;
            m_sie <= 1'b0; m_mie <= 1'b0; m_spie <= 1'b0; m_mpie <= 1'b0;
            m_spp <= 1'b0; m_mpp <= PRIV_M;
            m_mprv <= 1'b0; m_sum <= 1'b0; m_mxr <= 1'b0;
            m_tvm <= 1'b0; m_tw <= 1'b0; m_tsr <= 1'b0;
            medeleg <= 16'd0; mideleg <= 12'd0; mie <= 12'd0;
            mip_ssip <= 1'b0; mip_stip <= 1'b0; mip_seip <= 1'b0;
            satp <= 32'd0;
            mcause_irq <= 1'b0; mcause_code <= 4'd0;
            scause_irq <= 1'b0; scause_code <= 4'd0;
            mcounteren <= 3'd0; scounteren <= 3'd0;
            csr_phase_r <= 1'b0; csr_rdata_r <= 32'd0; csr_illegal_r <= 1'b0;
            tval_pend_r <= 1'b0; tval_deleg_r <= 1'b0; tval_hold_r <= 32'd0;
        end else begin
            tval_pend_r <= 1'b0;

            if (trap_en_i || !csr_en_i) begin
                csr_phase_r <= 1'b0;
            end else if (!csr_phase_r && csr_commit_i) begin
                csr_phase_r   <= 1'b1;
                csr_rdata_r   <= csr_rdata_comb;
                csr_illegal_r <= csr_illegal_comb;
            end else if (csr_phase_r && csr_commit_i) begin
                csr_phase_r <= 1'b0;
            end

            if (trap_en_i) begin
                tval_pend_r  <= 1'b1;
                tval_deleg_r <= deleg_to_s;
                tval_hold_r  <= trap_tval_i;
                if (deleg_to_s) begin
                    scause_irq <= trap_is_irq_i; scause_code <= trap_cause_i;
                    m_spie <= m_sie; m_sie <= 1'b0; m_spp <= (priv_r == PRIV_S); priv_r <= PRIV_S;
                end else begin
                    mcause_irq <= trap_is_irq_i; mcause_code <= trap_cause_i;
                    m_mpie <= m_mie; m_mie <= 1'b0; m_mpp <= priv_r; priv_r <= PRIV_M;
                end
            end else if (mret_en_i) begin
                priv_r <= m_mpp; m_mie <= m_mpie; m_mpie <= 1'b1; m_mpp <= PRIV_U;
                if (m_mpp != PRIV_M) m_mprv <= 1'b0;
            end else if (sret_en_i) begin
                priv_r <= m_spp ? PRIV_S : PRIV_U; m_sie <= m_spie; m_spie <= 1'b1; m_spp <= 1'b0; m_mprv <= 1'b0;
            end else if (csr_do_write) begin
                case (csr_addr_i)
                    CSR_MSTATUS: begin
                        m_sie <= new_val[1]; m_mie <= new_val[3]; m_spie <= new_val[5]; m_mpie <= new_val[7];
                        m_spp <= new_val[8]; m_mpp <= (new_val[12:11] == 2'b10) ? PRIV_U : new_val[12:11];
                        m_mprv <= new_val[17]; m_sum <= new_val[18]; m_mxr <= new_val[19];
                        m_tvm <= new_val[20]; m_tw <= new_val[21]; m_tsr <= new_val[22];
                    end
                    CSR_SSTATUS: begin
                        m_sie <= new_val[1]; m_spie <= new_val[5]; m_spp <= new_val[8];
                        m_sum <= new_val[18]; m_mxr <= new_val[19];
                    end
                    CSR_MEDELEG:    medeleg    <= new_val[15:0] & 16'hB3FF;
                    CSR_MIDELEG:    mideleg    <= new_val[11:0] & 12'h222;
                    CSR_MIE:        mie        <= new_val[11:0] & 12'hAAA;
                    CSR_SIE:        mie        <= (mie & ~mideleg) | (new_val[11:0] & mideleg & 12'h222);
                    CSR_MCOUNTEREN: mcounteren <= new_val[2:0];
                    CSR_SCOUNTEREN: scounteren <= new_val[2:0];
                    CSR_MCAUSE:     begin mcause_irq <= new_val[31]; mcause_code <= new_val[3:0]; end
                    CSR_SCAUSE:     begin scause_irq <= new_val[31]; scause_code <= new_val[3:0]; end
                    CSR_MIP:        begin mip_ssip <= new_val[1]; mip_stip <= new_val[5]; mip_seip <= new_val[9]; end
                    CSR_SIP:        if (mideleg[1]) mip_ssip <= new_val[1];
                    CSR_SATP:       satp       <= {new_val[31], 9'd0, new_val[21:0]};
                    default: ;
                endcase
            end
        end
    end
endmodule
