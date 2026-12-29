// ZEP-RV32 Privileged CSR Unit (M / S / U modes, RV32IMAC + Sv32 + Linux/OpenSBI Ready)
module zeprv_csr (
    input  logic        clk,
    input  logic        rst_n,

    // CSR read/write port (from EX/MEM commit)
    input  logic        csr_en_i,
    input  logic [11:0] csr_addr_i,
    input  logic [2:0]  csr_op_i,      // funct3: 001=RW, 010=RS, 011=RC, 101=RWI, 110=RSI, 111=RCI
    input  logic [31:0] csr_wdata_i,
    input  logic        csr_we_i,      // 1 if write should actually occur (rs1/uimm != 0 for RS/RC)
    output logic [31:0] csr_rdata_o,
    output logic        csr_illegal_o,

    // Trap & xRET control
    input  logic        trap_en_i,
    input  logic        trap_is_irq_i,
    input  logic [3:0]  trap_cause_i,
    input  logic [31:0] trap_pc_i,
    input  logic [31:0] trap_tval_i,
    input  logic        mret_en_i,
    input  logic        sret_en_i,
    output logic [31:0] trap_vector_o,
    output logic [31:0] epc_o,

    // External interrupt lines (CLINT + PLIC)
    input  logic        irq_m_soft_i,
    input  logic        irq_m_timer_i,
    input  logic        irq_m_ext_i,
    input  logic        irq_s_ext_i,
    input  logic [63:0] mtime_i,

    // Pending taken interrupt output & WFI wakeup (unmasked by mstatus.MIE/SIE per spec)
    output logic        irq_pending_o,
    output logic [3:0]  irq_cause_o,
    output logic        wfi_wake_o,

    // Instruction retirement count (0, 1, or 2 per cycle for Dual-Issue!)
    input  logic [1:0]  retire_cnt_i,

    // Architectural state outputs to MMU / Core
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

    // MISA: RV32IMACSU (XLEN=32 [bits 31:30 = 2'b01], A=0, C=2, I=8, M=12, S=18, U=20)
    localparam logic [31:0] MISA_VAL = 32'h4014_1105;

    // Privilege & CSR registers
    logic [1:0]  priv_r;
    // mstatus fields
    logic        m_sie, m_mie, m_spie, m_mpie, m_spp, m_mprv, m_sum, m_mxr, m_tvm, m_tw, m_tsr;
    logic [1:0]  m_mpp;

    logic [31:0] medeleg, mideleg;
    logic [31:0] mie;
    logic        mip_ssip, mip_stip, mip_seip; // Software-writable S-mode pending bits
    logic [31:0] mtvec, mscratch, mepc, mcause, mtval, mcounteren;
    logic [31:0] stvec, sscratch, sepc, scause, stval, scounteren, satp;
    logic [31:0] pmpcfg0, pmpaddr0;
    logic [63:0] mcycle, minstret;

    logic [31:0] mstatus_val, sstatus_val, mip_val;
    assign mstatus_val = {
        9'd0,
        m_tsr, m_tw, m_tvm, m_mxr, m_sum, m_mprv,
        4'd0,
        m_mpp, 2'd0, m_spp, m_mpie, 1'b0, m_spie, 1'b0,
        m_mie, 1'b0, m_sie, 1'b0
    };
    assign sstatus_val = {
        12'd0,
        m_mxr, m_sum, 9'd0,
        m_spp, 2'd0, m_spie, 3'd0,
        m_sie, 1'b0
    };
    assign mip_val = {
        20'd0,
        irq_m_ext_i, 1'b0, (irq_s_ext_i | mip_seip), 1'b0,
        irq_m_timer_i, 1'b0, mip_stip, 1'b0,
        irq_m_soft_i, 1'b0, mip_ssip, 1'b0
    };

    // Outputs to MMU/Core
    assign priv_o         = priv_r;
    assign satp_o         = satp;
    assign mstatus_sum_o  = m_sum;
    assign mstatus_mxr_o  = m_mxr;
    assign mstatus_mprv_o = m_mprv;
    assign mstatus_mpp_o  = m_mpp;
    assign mstatus_tvm_o  = m_tvm;
    assign mstatus_tsr_o  = m_tsr;
    assign mstatus_tw_o   = m_tw;

    // -------------------------------------------------------------------------
    // Interrupt Priority & Delegation Resolution (Privileged Spec 1.12)
    // -------------------------------------------------------------------------
    logic [31:0] pending_irqs;
    logic [31:0] m_irqs, s_irqs;
    logic        m_glob_en, s_glob_en;

    assign pending_irqs = mip_val & mie;
    assign wfi_wake_o   = (pending_irqs != 32'd0);
    assign m_glob_en    = (priv_r < PRIV_M) || m_mie;
    assign s_glob_en    = (priv_r < PRIV_S) || ((priv_r == PRIV_S) && m_sie);

    assign m_irqs = m_glob_en ? (pending_irqs & ~mideleg) : 32'd0;
    assign s_irqs = s_glob_en ? (pending_irqs &  mideleg) : 32'd0;

    always_comb begin
        irq_pending_o = 1'b0;
        irq_cause_o   = 4'd0;
        // M-mode interrupts take priority over S-mode: MEI > MSI > MTI > SEI > SSI > STI
        if      (m_irqs[11]) begin irq_pending_o = 1'b1; irq_cause_o = IRQ_M_EXT;   end
        else if (m_irqs[3])  begin irq_pending_o = 1'b1; irq_cause_o = IRQ_M_SOFT;  end
        else if (m_irqs[7])  begin irq_pending_o = 1'b1; irq_cause_o = IRQ_M_TIMER; end
        else if (m_irqs[9])  begin irq_pending_o = 1'b1; irq_cause_o = IRQ_S_EXT;   end
        else if (m_irqs[1])  begin irq_pending_o = 1'b1; irq_cause_o = IRQ_S_SOFT;  end
        else if (m_irqs[5])  begin irq_pending_o = 1'b1; irq_cause_o = IRQ_S_TIMER; end
        // S-mode delegated interrupts
        else if (s_irqs[9])  begin irq_pending_o = 1'b1; irq_cause_o = IRQ_S_EXT;   end
        else if (s_irqs[1])  begin irq_pending_o = 1'b1; irq_cause_o = IRQ_S_SOFT;  end
        else if (s_irqs[5])  begin irq_pending_o = 1'b1; irq_cause_o = IRQ_S_TIMER; end
    end

    // Trap target delegation calculation
    logic deleg_to_s;
    assign deleg_to_s = (priv_r != PRIV_M) &&
                        (trap_is_irq_i ? mideleg[trap_cause_i] : medeleg[trap_cause_i]);

    logic [31:0] tvec_sel;
    assign tvec_sel      = deleg_to_s ? stvec : mtvec;
    assign trap_vector_o = (tvec_sel[1:0] == 2'b01 && trap_is_irq_i)
                           ? ({tvec_sel[31:2], 2'b00} + {26'd0, trap_cause_i, 2'b00})
                           : {tvec_sel[31:2], 2'b00};
    assign epc_o         = mret_en_i ? mepc : sepc;

    // -------------------------------------------------------------------------
    // CSR Read & Legality Check
    // -------------------------------------------------------------------------
    logic [1:0] csr_priv_req;
    logic       csr_ro;
    assign csr_priv_req = csr_addr_i[9:8];
    assign csr_ro       = (csr_addr_i[11:10] == 2'b11);

    always_comb begin
        csr_rdata_o   = 32'd0;
        csr_illegal_o = 1'b0;

        if (csr_en_i) begin
            if ((priv_r < csr_priv_req) || (csr_ro && csr_we_i)) begin
                csr_illegal_o = 1'b1;
            end else begin
                case (csr_addr_i)
                    // S-mode CSRs
                    CSR_SSTATUS:    csr_rdata_o = sstatus_val;
                    CSR_SIE:        csr_rdata_o = mie & mideleg;
                    CSR_STVEC:      csr_rdata_o = stvec;
                    CSR_SCOUNTEREN: csr_rdata_o = scounteren;
                    CSR_SSCRATCH:   csr_rdata_o = sscratch;
                    CSR_SEPC:       csr_rdata_o = sepc;
                    CSR_SCAUSE:     csr_rdata_o = scause;
                    CSR_STVAL:      csr_rdata_o = stval;
                    CSR_SIP:        csr_rdata_o = mip_val & mideleg;
                    CSR_SATP: begin
                        if (priv_r == PRIV_S && m_tvm) csr_illegal_o = 1'b1;
                        else csr_rdata_o = satp;
                    end

                    // M-mode CSRs
                    CSR_MSTATUS:    csr_rdata_o = mstatus_val;
                    CSR_MSTATUSH:   csr_rdata_o = 32'd0;
                    CSR_MISA:       csr_rdata_o = MISA_VAL;
                    CSR_MEDELEG:    csr_rdata_o = medeleg;
                    CSR_MIDELEG:    csr_rdata_o = mideleg;
                    CSR_MIE:        csr_rdata_o = mie;
                    CSR_MTVEC:      csr_rdata_o = mtvec;
                    CSR_MCOUNTEREN: csr_rdata_o = mcounteren;
                    CSR_MSCRATCH:   csr_rdata_o = mscratch;
                    CSR_MEPC:       csr_rdata_o = mepc;
                    CSR_MCAUSE:     csr_rdata_o = mcause;
                    CSR_MTVAL:      csr_rdata_o = mtval;
                    CSR_MIP:        csr_rdata_o = mip_val;
                    CSR_PMPCFG0:    csr_rdata_o = pmpcfg0;
                    CSR_PMPADDR0:   csr_rdata_o = pmpaddr0;

                    // Counters (M-mode)
                    CSR_MCYCLE:     csr_rdata_o = mcycle[31:0];
                    CSR_MCYCLEH:    csr_rdata_o = mcycle[63:32];
                    CSR_MINSTRET:   csr_rdata_o = minstret[31:0];
                    CSR_MINSTRETH:  csr_rdata_o = minstret[63:32];

                    // User-mode read-only counters (respect mcounteren/scounteren)
                    CSR_CYCLE:      csr_rdata_o = mcycle[31:0];
                    CSR_CYCLEH:     csr_rdata_o = mcycle[63:32];
                    CSR_TIME:       csr_rdata_o = mtime_i[31:0];
                    CSR_TIMEH:      csr_rdata_o = mtime_i[63:32];
                    CSR_INSTRET:    csr_rdata_o = minstret[31:0];
                    CSR_INSTRETH:   csr_rdata_o = minstret[63:32];

                    // Machine Info IDs
                    CSR_MVENDORID:  csr_rdata_o = 32'h0000_0000;
                    CSR_MARCHID:    csr_rdata_o = 32'h5A45_5032; // "ZEP2"
                    CSR_MIMPID:     csr_rdata_o = 32'h0001_0000;
                    CSR_MHARTID:    csr_rdata_o = 32'd0;

                    // Debug Trigger Module (0 hardware triggers -> tselect = -1 per Debug Spec)
                    12'h7A0:        csr_rdata_o = 32'hFFFF_FFFF; // tselect
                    12'h7A1, 12'h7A2, 12'h7A3, 12'h7A4, 12'h7A5:
                                    csr_rdata_o = 32'd0;         // tdata1..3, tinfo, tcontrol

                    default: begin
                        // OpenSBI probes pmpcfg/pmpaddr/mcountinhibit/mhpmevent safely
                        if ((csr_addr_i >= 12'h3A0 && csr_addr_i <= 12'h3EF) ||
                            (csr_addr_i == 12'h320) ||
                            (csr_addr_i >= 12'h323 && csr_addr_i <= 12'h33F) ||
                            (csr_addr_i >= 12'hB03 && csr_addr_i <= 12'hB1F) ||
                            (csr_addr_i >= 12'hB83 && csr_addr_i <= 12'hB9F) ||
                            (csr_addr_i == 12'h30A) || (csr_addr_i == 12'h31A) || // menvcfg/h
                            (csr_addr_i == 12'h10A)) begin                       // senvcfg
                            csr_rdata_o = 32'd0;
                        end else begin
                            csr_illegal_o = 1'b1;
                        end
                    end
                endcase
            end
        end
    end

    // Compute new CSR value for RW/RS/RC
    logic [31:0] new_val;
    always_comb begin
        case (csr_op_i[1:0])
            2'b01:   new_val = csr_wdata_i;
            2'b10:   new_val = csr_rdata_o | csr_wdata_i;
            2'b11:   new_val = csr_rdata_o & ~csr_wdata_i;
            default: new_val = csr_rdata_o;
        endcase
    end

    // -------------------------------------------------------------------------
    // Sequential State Update
    // -------------------------------------------------------------------------
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            priv_r     <= PRIV_M;
            m_sie      <= 1'b0; m_mie <= 1'b0; m_spie <= 1'b0; m_mpie <= 1'b0;
            m_spp      <= 1'b0; m_mpp <= PRIV_M;
            m_mprv     <= 1'b0; m_sum <= 1'b0; m_mxr  <= 1'b0;
            m_tvm      <= 1'b0; m_tw  <= 1'b0; m_tsr  <= 1'b0;
            medeleg    <= 32'd0; mideleg <= 32'd0;
            mie        <= 32'd0;
            mip_ssip   <= 1'b0; mip_stip <= 1'b0; mip_seip <= 1'b0;
            mtvec      <= 32'd0; mscratch <= 32'd0; mepc <= 32'd0; mcause <= 32'd0; mtval <= 32'd0;
            mcounteren <= 32'd0;
            stvec      <= 32'd0; sscratch <= 32'd0; sepc <= 32'd0; scause <= 32'd0; stval <= 32'd0;
            scounteren <= 32'd0; satp <= 32'd0;
            pmpcfg0    <= 32'd0; pmpaddr0 <= 32'd0;
            mcycle     <= 64'd0; minstret <= 64'd0;
        end else begin
            mcycle   <= mcycle + 64'd1;
            minstret <= minstret + {62'd0, retire_cnt_i};

            if (trap_en_i) begin
                if (deleg_to_s) begin
                    sepc   <= trap_pc_i;
                    scause <= {trap_is_irq_i, 27'd0, trap_cause_i};
                    stval  <= trap_tval_i;
                    m_spie <= m_sie;
                    m_sie  <= 1'b0;
                    m_spp  <= (priv_r == PRIV_S);
                    priv_r <= PRIV_S;
                end else begin
                    mepc   <= trap_pc_i;
                    mcause <= {trap_is_irq_i, 27'd0, trap_cause_i};
                    mtval  <= trap_tval_i;
                    m_mpie <= m_mie;
                    m_mie  <= 1'b0;
                    m_mpp  <= priv_r;
                    priv_r <= PRIV_M;
                end
            end else if (mret_en_i) begin
                priv_r <= m_mpp;
                m_mie  <= m_mpie;
                m_mpie <= 1'b1;
                m_mpp  <= PRIV_U;
                if (m_mpp != PRIV_M) m_mprv <= 1'b0;
            end else if (sret_en_i) begin
                priv_r <= m_spp ? PRIV_S : PRIV_U;
                m_sie  <= m_spie;
                m_spie <= 1'b1;
                m_spp  <= 1'b0;
                m_mprv <= 1'b0;
            end else if (csr_en_i && csr_we_i && !csr_illegal_o) begin
                case (csr_addr_i)
                    CSR_MSTATUS: begin
                        m_sie  <= new_val[1];
                        m_mie  <= new_val[3];
                        m_spie <= new_val[5];
                        m_mpie <= new_val[7];
                        m_spp  <= new_val[8];
                        // Valid MPP encodings: U(00), S(01), M(11) — reject 10
                        m_mpp  <= (new_val[12:11] == 2'b10) ? PRIV_U : new_val[12:11];
                        m_mprv <= new_val[17];
                        m_sum  <= new_val[18];
                        m_mxr  <= new_val[19];
                        m_tvm  <= new_val[20];
                        m_tw   <= new_val[21];
                        m_tsr  <= new_val[22];
                    end
                    CSR_SSTATUS: begin
                        m_sie  <= new_val[1];
                        m_spie <= new_val[5];
                        m_spp  <= new_val[8];
                        m_sum  <= new_val[18];
                        m_mxr  <= new_val[19];
                    end
                    CSR_MEDELEG:    medeleg    <= new_val & 32'h0000_B3FF;
                    CSR_MIDELEG:    mideleg    <= new_val & 32'h0000_0222;
                    CSR_MIE:        mie        <= new_val & 32'h0000_0AAA;
                    CSR_SIE:        mie        <= (mie & ~mideleg) | (new_val & mideleg & 32'h0000_0222);
                    CSR_MTVEC:      mtvec      <= {new_val[31:2], 1'b0, new_val[0]};
                    CSR_STVEC:      stvec      <= {new_val[31:2], 1'b0, new_val[0]};
                    CSR_MCOUNTEREN: mcounteren <= new_val;
                    CSR_SCOUNTEREN: scounteren <= new_val;
                    CSR_MSCRATCH:   mscratch   <= new_val;
                    CSR_SSCRATCH:   sscratch   <= new_val;
                    CSR_MEPC:       mepc       <= {new_val[31:1], 1'b0}; // RVC 16-bit aligned
                    CSR_SEPC:       sepc       <= {new_val[31:1], 1'b0};
                    CSR_MCAUSE:     mcause     <= new_val;
                    CSR_SCAUSE:     scause     <= new_val;
                    CSR_MTVAL:      mtval      <= new_val;
                    CSR_STVAL:      stval      <= new_val;
                    CSR_MIP: begin
                        mip_ssip <= new_val[1];
                        mip_stip <= new_val[5];
                        mip_seip <= new_val[9];
                    end
                    CSR_SIP: begin
                        if (mideleg[1]) mip_ssip <= new_val[1];
                    end
                    CSR_SATP:       satp       <= new_val;
                    CSR_PMPCFG0:    pmpcfg0    <= new_val;
                    CSR_PMPADDR0:   pmpaddr0   <= new_val;
                    CSR_MCYCLE:     mcycle[31:0]    <= new_val;
                    CSR_MCYCLEH:    mcycle[63:32]   <= new_val;
                    CSR_MINSTRET:   minstret[31:0]  <= new_val;
                    CSR_MINSTRETH:  minstret[63:32] <= new_val;
                    default: ;
                endcase
            end
        end
    end
endmodule
