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
    logic        itlb_req, itlb_hit, itlb_fault;
    logic [31:0] itlb_va, itlb_pa;
    logic        dtlb_req, dtlb_is_store, dtlb_hit, dtlb_fault;
    logic [31:0] dtlb_va, dtlb_pa;

    logic        ptw_req, ptw_gnt, ptw_rvalid, ptw_err;
    logic [31:0] ptw_addr, ptw_rdata;

    zeprv_mmu u_mmu (
        .clk           (clk),
        .rst_n         (rst_n),
        .satp_i        (satp),
        .priv_i        (priv),
        .mstatus_sum_i (m_sum),
        .mstatus_mxr_i (m_mxr),
        .mstatus_mprv_i(m_mprv),
        .mstatus_mpp_i (m_mpp),
        .sfence_vma_i  (sfence_vma_pulse),
        .i_req_i       (itlb_req),
        .i_va_i        (itlb_va),
        .i_hit_o       (itlb_hit),
        .i_pa_o        (itlb_pa),
        .i_fault_o     (itlb_fault),
        .d_req_i       (dtlb_req),
        .d_is_store_i  (dtlb_is_store),
        .d_va_i        (dtlb_va),
        .d_hit_o       (dtlb_hit),
        .d_pa_o        (dtlb_pa),
        .d_fault_o     (dtlb_fault),
        .ptw_req_o     (ptw_req),
        .ptw_addr_o    (ptw_addr),
        .ptw_gnt_i     (ptw_gnt),
        .ptw_rvalid_i  (ptw_rvalid),
        .ptw_rdata_i   (ptw_rdata),
        .ptw_err_i     (ptw_err)
    );

    // I-Cache <-> Core & Bus Arbiter
    logic        ic_req_valid, ic_req_ready, ic_resp_valid, ic_resp_fault, ic_resp_err;
    logic [31:0] ic_req_va;
    logic [63:0] ic_resp_data;
    logic        ic_mem_req, ic_mem_gnt, ic_mem_rvalid, ic_mem_err;
    logic [31:0] ic_mem_addr, ic_mem_rdata;
    logic [2:0]  ic_mem_len;
    logic        redirect_valid;
    logic [31:0] redirect_pc;

    zeprv_icache u_icache (
        .clk               (clk),
        .rst_n             (rst_n),
        .fence_i_i         (fence_i_icache_pulse),
        .flush_req_i       (redirect_valid),
        .req_valid_i       (ic_req_valid),
        .req_va_i          (ic_req_va),
        .req_ready_o       (ic_req_ready),
        .resp_valid_o      (ic_resp_valid),
        .resp_data_o       (ic_resp_data),
        .resp_fault_o      (ic_resp_fault),
        .resp_access_err_o (ic_resp_err),
        .itlb_req_o        (itlb_req),
        .itlb_va_o         (itlb_va),
        .itlb_hit_i        (itlb_hit),
        .itlb_pa_i         (itlb_pa),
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
    logic        dc_mem_req, dc_mem_we, dc_mem_gnt, dc_mem_rvalid, dc_mem_err;
    logic [31:0] dc_mem_addr, dc_mem_wdata, dc_mem_rdata;
    logic [3:0]  dc_mem_wstrb;
    logic [2:0]  dc_mem_len;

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
        .dtlb_req_o        (dtlb_req),
        .dtlb_is_store_o   (dtlb_is_store),
        .dtlb_va_o         (dtlb_va),
        .dtlb_hit_i        (dtlb_hit),
        .dtlb_pa_i         (dtlb_pa),
        .dtlb_fault_i      (dtlb_fault),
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
    // Internal 3-to-1 Bus Arbiter: D-Cache (highest) > Sv32 PTW > I-Cache
    // -------------------------------------------------------------------------
    typedef enum logic [1:0] { ARB_IDLE, ARB_DC, ARB_PTW, ARB_IC } arb_owner_t;
    arb_owner_t arb_owner;
    logic [2:0] arb_beats_rem;

    always_comb begin
        bus_req_o   = 1'b0;
        bus_we_o    = 1'b0;
        bus_addr_o  = 32'd0;
        bus_wdata_o = 32'd0;
        bus_wstrb_o = 4'd0;
        bus_len_o   = 3'd0;

        dc_mem_gnt = 1'b0;
        ptw_gnt    = 1'b0;
        ic_mem_gnt = 1'b0;

        if (arb_owner == ARB_IDLE) begin
            if (dc_mem_req) begin
                bus_req_o   = 1'b1;
                bus_we_o    = dc_mem_we;
                bus_addr_o  = dc_mem_addr;
                bus_wdata_o = dc_mem_wdata;
                bus_wstrb_o = dc_mem_wstrb;
                bus_len_o   = dc_mem_len;
                dc_mem_gnt  = bus_gnt_i;
            end else if (ptw_req) begin
                bus_req_o  = 1'b1;
                bus_we_o   = 1'b0;
                bus_addr_o = ptw_addr;
                bus_len_o  = 3'd0;
                ptw_gnt    = bus_gnt_i;
            end else if (ic_mem_req) begin
                bus_req_o  = 1'b1;
                bus_we_o   = 1'b0;
                bus_addr_o = ic_mem_addr;
                bus_len_o  = ic_mem_len;
                ic_mem_gnt = bus_gnt_i;
            end
        end
    end

    assign dc_mem_rvalid = (arb_owner == ARB_DC)  && bus_rvalid_i;
    assign ptw_rvalid    = (arb_owner == ARB_PTW) && bus_rvalid_i;
    assign ic_mem_rvalid = (arb_owner == ARB_IC)  && bus_rvalid_i;
    assign dc_mem_rdata  = bus_rdata_i;
    assign ptw_rdata     = bus_rdata_i;
    assign ic_mem_rdata  = bus_rdata_i;
    assign dc_mem_err    = bus_err_i;
    assign ptw_err       = bus_err_i;
    assign ic_mem_err    = bus_err_i;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            arb_owner     <= ARB_IDLE;
            arb_beats_rem <= 3'd0;
        end else begin
            if (arb_owner == ARB_IDLE) begin
                if (dc_mem_req && bus_gnt_i) begin
                    arb_owner     <= ARB_DC;
                    arb_beats_rem <= dc_mem_len;
                end else if (ptw_req && bus_gnt_i) begin
                    arb_owner     <= ARB_PTW;
                    arb_beats_rem <= 3'd0;
                end else if (ic_mem_req && bus_gnt_i) begin
                    arb_owner     <= ARB_IC;
                    arb_beats_rem <= ic_mem_len;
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
    // 2. Frontend: Fetch PC + 8x16-bit Halfword Align Queue (IFQ) + RVC Decode
    // =========================================================================
    logic [31:0] fetch_pc;
    logic        fetch_inflight;
    logic [31:0] inflight_pc;

    // 8-entry 16-bit Halfword FIFO
    logic [15:0] ifq_hw    [0:7];
    logic [31:0] ifq_pc    [0:7];
    logic        ifq_fault [0:7];
    logic        ifq_err   [0:7];
    logic [2:0]  ifq_head;
    logic [2:0]  ifq_tail;
    logic [3:0]  ifq_cnt;   // 0..8 halfwords currently buffered

    logic        fence_i_busy;
    logic        wfi_sleep;
    logic        irq_pending;
    logic [3:0]  irq_cause;

    // Issue when post-push/pop IFQ has room for up to 4 incoming halfwords (ifq_next_cnt <= 4)
    logic [3:0] ifq_next_cnt;
    assign ifq_next_cnt = ifq_cnt + {1'b0, push_hw_cnt} - {1'b0, pop_hw_cnt};
    logic can_fetch;
    assign can_fetch    = !redirect_valid && !fence_i_busy && !wfi_sleep && !dbg_halt_req_i &&
                          (ifq_next_cnt <= 4'd4) && (!fetch_inflight || ic_resp_valid) && ic_req_ready;
    assign ic_req_valid = can_fetch;
    assign ic_req_va    = fetch_pc;

    // Number of halfwords produced by current 64-bit fetch packet
    logic [2:0]  push_hw_cnt;
    always_comb begin
        if (!ic_resp_valid || !fetch_inflight || redirect_valid) begin
            push_hw_cnt = 3'd0;
        end else if (ic_resp_fault || ic_resp_err) begin
            push_hw_cnt = 3'd1; // Push 1 fault marker halfword
        end else begin
            case (inflight_pc[2:1])
                2'd0: push_hw_cnt = 3'd4;
                2'd1: push_hw_cnt = 3'd3;
                2'd2: push_hw_cnt = 3'd2;
                2'd3: push_hw_cnt = 3'd1;
            endcase
        end
    end

    logic [31:0] next_fetch_pc;
    assign next_fetch_pc = {fetch_pc[31:3] + 29'd1, 3'b000};

    // =========================================================================
    // 3. ID / Issue Stage: Slot 0 (Full) + Optional Slot 1 (Simple ALU/Imm)
    // =========================================================================
    logic [2:0]  idx0, idx1, idx2, idx3;
    assign idx0 = ifq_head;
    assign idx1 = ifq_head + 3'd1;
    assign idx2 = ifq_head + 3'd2;
    assign idx3 = ifq_head + 3'd3;

    logic [15:0] hw0, hw1;
    assign hw0 = ifq_hw[idx0];
    assign hw1 = ifq_hw[idx1];

    logic [31:0] rvc0_inst32;
    logic        rvc0_is_c, rvc0_illegal;
    zeprv_rvc_dec u_rvc0 (
        .c_inst  (hw0),
        .inst32  (rvc0_inst32),
        .is_rvc  (rvc0_is_c),
        .illegal (rvc0_illegal)
    );

    logic        s0_have_hw;
    logic [1:0]  s0_hw_len;   // 1 (16-bit RVC) or 2 (32-bit RV32)
    logic [31:0] s0_pc;
    logic [31:0] s0_inst;
    logic [31:0] s0_raw_inst;
    logic        s0_is_rvc;
    logic        s0_ifault;
    logic        s0_ierr;
    logic        s0_rvc_ill;

    assign s0_is_rvc   = rvc0_is_c;
    assign s0_hw_len   = (ifq_fault[idx0] || ifq_err[idx0] || rvc0_is_c) ? 2'd1 : 2'd2;
    assign s0_have_hw  = (ifq_cnt >= {2'd0, s0_hw_len});
    assign s0_pc       = ifq_pc[idx0];
    assign s0_ifault   = ifq_fault[idx0] || (!rvc0_is_c && (ifq_cnt >= 4'd2) && ifq_fault[idx1]);
    assign s0_ierr     = ifq_err[idx0]   || (!rvc0_is_c && (ifq_cnt >= 4'd2) && ifq_err[idx1]);
    assign s0_rvc_ill  = rvc0_is_c && rvc0_illegal && !s0_ifault && !s0_ierr;
    assign s0_inst     = rvc0_is_c ? rvc0_inst32 : {hw1, hw0};
    assign s0_raw_inst = rvc0_is_c ? {16'd0, hw0} : {hw1, hw0};

    // Slot 1 extraction (used only when DUAL_ISSUE=1)
    logic [2:0]  s1_idx0, s1_idx1;
    assign s1_idx0 = ifq_head + {1'b0, s0_hw_len};
    assign s1_idx1 = s1_idx0 + 3'd1;

    logic [15:0] s1_hw0, s1_hw1;
    assign s1_hw0 = ifq_hw[s1_idx0];
    assign s1_hw1 = ifq_hw[s1_idx1];

    logic [31:0] rvc1_inst32;
    logic        rvc1_is_c, rvc1_illegal;
    zeprv_rvc_dec u_rvc1 (
        .c_inst  (s1_hw0),
        .inst32  (rvc1_inst32),
        .is_rvc  (rvc1_is_c),
        .illegal (rvc1_illegal)
    );

    logic [1:0]  s1_hw_len;
    logic        s1_have_hw;
    logic [31:0] s1_pc, s1_inst;
    logic        s1_is_rvc, s1_ifault, s1_ierr;

    assign s1_is_rvc  = rvc1_is_c;
    assign s1_hw_len  = rvc1_is_c ? 2'd1 : 2'd2;
    assign s1_have_hw = DUAL_ISSUE && (ifq_cnt >= ({2'd0, s0_hw_len} + {2'd0, s1_hw_len}));
    assign s1_pc      = ifq_pc[s1_idx0];
    assign s1_ifault  = ifq_fault[s1_idx0] || (!rvc1_is_c && ifq_fault[s1_idx1]);
    assign s1_ierr    = ifq_err[s1_idx0]   || (!rvc1_is_c && ifq_err[s1_idx1]);
    assign s1_inst    = rvc1_is_c ? rvc1_inst32 : {s1_hw1, s1_hw0};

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
    assign dec1 = decode_inst(s1_inst, rvc1_is_c && rvc1_illegal);

    // =========================================================================
    // 4. Pipeline Stage Registers (ID->EX, EX->MEM, MEM->WB)
    // =========================================================================
    // EX Stage (Pipe 0 + Optional Pipe 1)
    logic        ex0_valid;
    logic [31:0] ex0_pc, ex0_raw_inst;
    logic        ex0_is_rvc;
    logic [2:0]  ex0_f3;
    logic [4:0]  ex0_amo_op;
    logic [11:0] ex0_csr_addr;
    logic        ex0_csr_we;
    dec_t        ex0_dec;
    logic        ex0_ifault, ex0_ierr;

    logic        ex1_valid;
    logic [31:0] ex1_pc;
    dec_t        ex1_dec;

    // MEM Stage (Pipe 0 + Optional Pipe 1)
    logic        mem0_valid;
    logic [4:0]  mem0_rd;
    logic        mem0_rd_we;
    logic [31:0] mem0_alu_res;
    logic        mem0_is_load, mem0_is_store, mem0_is_amo, mem0_amo_is_lr;
    logic [2:0]  mem0_f3;
    logic [1:0]  mem0_addr_lo;
    logic [31:0] mem0_pc, mem0_va;

    logic        mem1_valid;
    logic [4:0]  mem1_rd;
    logic        mem1_rd_we;
    logic [31:0] mem1_res;

    // WB Stage (Pipe 0 + Optional Pipe 1)
    logic        wb0_valid, wb0_rd_we;
    logic [4:0]  wb0_rd;
    logic [31:0] wb0_wdata;

    logic        wb1_valid, wb1_rd_we;
    logic [4:0]  wb1_rd;
    logic [31:0] wb1_wdata;

    // =========================================================================
    // 5. Register File (Synchronous Read in ID -> Data Ready in EX)
    // =========================================================================
    logic [31:0] rf_r1_p0, rf_r2_p0, rf_r1_p1, rf_r2_p1;
    logic        stall_id, stall_ex, stall_mem;

    zeprv_rf #(.DUAL_ISSUE(DUAL_ISSUE)) u_rf (
        .clk        (clk),
        .rst_n      (rst_n),
        .rd_en      (!stall_id),
        .rs1_p0_i   (dec0.rs1),
        .rs2_p0_i   (dec0.rs2),
        .rdata1_p0_o(rf_r1_p0),
        .rdata2_p0_o(rf_r2_p0),
        .rs1_p1_i   (dec1.rs1),
        .rs2_p1_i   (dec1.rs2),
        .rdata1_p1_o(rf_r1_p1),
        .rdata2_p1_o(rf_r2_p1),
        .we_p0_i    (wb0_valid && wb0_rd_we),
        .waddr_p0_i (wb0_rd),
        .wdata_p0_i (wb0_wdata),
        .we_p1_i    (DUAL_ISSUE && wb1_valid && wb1_rd_we),
        .waddr_p1_i (wb1_rd),
        .wdata_p1_i (wb1_wdata)
    );

    // =========================================================================
    // 6. Hazard Detection & Dual-Issue Scoreboard (ID Stage)
    // =========================================================================
    logic ex0_is_load_like;
    assign ex0_is_load_like = ex0_valid && (ex0_dec.is_load || ex0_dec.is_amo || ex0_dec.is_muldiv);

    logic load_use_s0;
    assign load_use_s0 = ex0_is_load_like && ex0_dec.rd_we && (ex0_dec.rd != 5'd0) &&
                         ((dec0.rs1 == ex0_dec.rd) || (dec0.rs2 == ex0_dec.rd));

    // Also stall if MEM0 has an in-flight load/amo whose rd is needed by ID (waiting for dc_resp)
    logic mem_load_use_s0;
    assign mem_load_use_s0 = mem0_valid && (mem0_is_load || mem0_is_amo) && !dc_resp_valid &&
                             mem0_rd_we && (mem0_rd != 5'd0) &&
                             ((dec0.rs1 == mem0_rd) || (dec0.rs2 == mem0_rd));

    // Serialize CSR / FENCE.I / SFENCE.VMA / MRET / SRET / WFI so architectural state is clean
    logic s0_is_serial;
    assign s0_is_serial = dec0.is_csr || dec0.is_fence_i || dec0.is_sfence ||
                          dec0.is_mret || dec0.is_sret || dec0.is_wfi ||
                          dec0.is_ecall || dec0.is_ebreak || dec0.illegal || s0_ifault || s0_ierr;

    logic pipe_busy_for_serial;
    assign pipe_busy_for_serial = s0_is_serial && (ex0_valid || mem0_valid);

    // Slot 0 can issue?
    logic s0_can_issue;
    assign s0_can_issue = s0_have_hw && !redirect_valid && !fence_i_busy && !wfi_sleep &&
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
    // 7. EX Stage: Forwarding, ALU0/ALU1, Branch/Jump, MulDiv, CSR, Trap
    // =========================================================================
    function automatic logic [31:0] fwd_val(
        input logic [4:0]  rs,
        input logic [31:0] rf_v,
        input logic        m0_v, input logic m0_we, input logic [4:0] m0_rd, input logic [31:0] m0_d,
        input logic        m1_v, input logic m1_we, input logic [4:0] m1_rd, input logic [31:0] m1_d,
        input logic        w0_v, input logic w0_we, input logic [4:0] w0_rd, input logic [31:0] w0_d,
        input logic        w1_v, input logic w1_we, input logic [4:0] w1_rd, input logic [31:0] w1_d
    );
        if (rs == 5'd0)                              return 32'd0;
        else if (DUAL_ISSUE && m1_v && m1_we && m1_rd == rs) return m1_d;
        else if (m0_v && m0_we && m0_rd == rs)       return m0_d;
        else if (DUAL_ISSUE && w1_v && w1_we && w1_rd == rs) return w1_d;
        else if (w0_v && w0_we && w0_rd == rs)       return w0_d;
        else                                         return rf_v;
    endfunction

    logic [31:0] mem0_fwd_data;
    assign mem0_fwd_data = (mem0_is_load || mem0_is_amo) ? wb0_load_formatted : mem0_alu_res;

    logic [31:0] ex0_rs1_v, ex0_rs2_v, ex1_rs1_v, ex1_rs2_v;
    assign ex0_rs1_v = fwd_val(ex0_dec.rs1, rf_r1_p0,
                               mem0_valid, mem0_rd_we, mem0_rd, mem0_fwd_data,
                               mem1_valid, mem1_rd_we, mem1_rd, mem1_res,
                               wb0_valid,  wb0_rd_we,  wb0_rd,  wb0_wdata,
                               wb1_valid,  wb1_rd_we,  wb1_rd,  wb1_wdata);
    assign ex0_rs2_v = fwd_val(ex0_dec.rs2, rf_r2_p0,
                               mem0_valid, mem0_rd_we, mem0_rd, mem0_fwd_data,
                               mem1_valid, mem1_rd_we, mem1_rd, mem1_res,
                               wb0_valid,  wb0_rd_we,  wb0_rd,  wb0_wdata,
                               wb1_valid,  wb1_rd_we,  wb1_rd,  wb1_wdata);
    assign ex1_rs1_v = fwd_val(ex1_dec.rs1, rf_r1_p1,
                               mem0_valid, mem0_rd_we, mem0_rd, mem0_fwd_data,
                               mem1_valid, mem1_rd_we, mem1_rd, mem1_res,
                               wb0_valid,  wb0_rd_we,  wb0_rd,  wb0_wdata,
                               wb1_valid,  wb1_rd_we,  wb1_rd,  wb1_wdata);
    assign ex1_rs2_v = fwd_val(ex1_dec.rs2, rf_r2_p1,
                               mem0_valid, mem0_rd_we, mem0_rd, mem0_fwd_data,
                               mem1_valid, mem1_rd_we, mem1_rd, mem1_res,
                               wb0_valid,  wb0_rd_we,  wb0_rd,  wb0_wdata,
                               wb1_valid,  wb1_rd_we,  wb1_rd,  wb1_wdata);

    // Pipe 0 ALU & Pipe 1 ALU
    logic [31:0] alu0_a, alu0_b, alu0_res;
    assign alu0_a   = ex0_dec.use_pc  ? ex0_pc      : ex0_rs1_v;
    assign alu0_b   = ex0_dec.use_imm ? ex0_dec.imm : ex0_rs2_v;
    assign alu0_res = exec_alu(ex0_dec.alu_op, alu0_a, alu0_b);

    logic [31:0] alu1_a, alu1_b, alu1_res;
    assign alu1_a   = ex1_dec.use_pc  ? ex1_pc      : ex1_rs1_v;
    assign alu1_b   = ex1_dec.use_imm ? ex1_dec.imm : ex1_rs2_v;
    assign alu1_res = DUAL_ISSUE ? exec_alu(ex1_dec.alu_op, alu1_a, alu1_b) : 32'd0;

    // Pipe 0 Branch / Jump Resolver
    logic        br_cond;
    always_comb begin
        case (ex0_f3)
            3'b000:  br_cond = (ex0_rs1_v == ex0_rs2_v);
            3'b001:  br_cond = (ex0_rs1_v != ex0_rs2_v);
            3'b100:  br_cond = ($signed(ex0_rs1_v) <  $signed(ex0_rs2_v));
            3'b101:  br_cond = ($signed(ex0_rs1_v) >= $signed(ex0_rs2_v));
            3'b110:  br_cond = (ex0_rs1_v <  ex0_rs2_v);
            3'b111:  br_cond = (ex0_rs1_v >= ex0_rs2_v);
            default: br_cond = 1'b0;
        endcase
    end

    logic [31:0] ex0_link_pc;
    logic [31:0] br_target, jalr_target;
    logic        ex0_take_br;
    assign ex0_link_pc = ex0_pc + (ex0_is_rvc ? 32'd2 : 32'd4);
    assign br_target   = ex0_pc + ex0_dec.imm;
    assign jalr_target = (ex0_rs1_v + ex0_dec.imm) & 32'hFFFF_FFFE;
    assign ex0_take_br = ex0_valid && !ex0_ifault && !ex0_ierr && !ex0_dec.illegal &&
                         ((ex0_dec.is_branch && br_cond) || ex0_dec.is_jal || ex0_dec.is_jalr);

    // MulDiv Unit
    logic        md_start, md_ready, md_done, md_busy;
    logic [31:0] md_res;
    assign md_start = ex0_valid && ex0_dec.is_muldiv && !md_busy && !stall_mem && !ex0_trap_fire;

    zeprv_muldiv u_muldiv (
        .clk      (clk),
        .rst_n    (rst_n),
        .valid_i  (md_start),
        .flush_i  (mem0_trap_fire),
        .op_i     (ex0_f3),
        .a_i      (ex0_rs1_v),
        .b_i      (ex0_rs2_v),
        .ready_o  (md_ready),
        .done_o   (md_done),
        .result_o (md_res)
    );

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)            md_busy <= 1'b0;
        else if (mem0_trap_fire || md_done) md_busy <= 1'b0;
        else if (md_start)     md_busy <= 1'b1;
    end

    // Effective LSU Address & Misalignment Checks
    logic [31:0] ex0_lsu_addr;
    assign ex0_lsu_addr = ex0_dec.is_amo ? ex0_rs1_v : (ex0_rs1_v + ex0_dec.imm);

    logic ex0_load_misalign, ex0_store_misalign;
    always_comb begin
        ex0_load_misalign  = 1'b0;
        ex0_store_misalign = 1'b0;
        if (ex0_dec.is_load) begin
            if ((ex0_f3[1:0] == 2'b01) && ex0_lsu_addr[0])          ex0_load_misalign = 1'b1;
            if ((ex0_f3[1:0] == 2'b10) && (ex0_lsu_addr[1:0] != 0)) ex0_load_misalign = 1'b1;
        end
        if (ex0_dec.is_store) begin
            if ((ex0_f3[1:0] == 2'b01) && ex0_lsu_addr[0])          ex0_store_misalign = 1'b1;
            if ((ex0_f3[1:0] == 2'b10) && (ex0_lsu_addr[1:0] != 0)) ex0_store_misalign = 1'b1;
        end
        if (ex0_dec.is_amo && (ex0_lsu_addr[1:0] != 2'b00)) begin
            if (ex0_amo_op == AMO_LR) ex0_load_misalign  = 1'b1;
            else                      ex0_store_misalign = 1'b1;
        end
    end

    // CSR Unit
    logic        csr_en, csr_illegal;
    logic [31:0] csr_rdata, csr_wdata;
    logic [31:0] trap_vector, epc_target;
    logic        trap_en, trap_is_irq;
    logic [3:0]  trap_cause;
    logic [31:0] trap_pc, trap_tval;
    logic        mret_fire, sret_fire;

    assign csr_en    = ex0_valid && ex0_dec.is_csr && !stall_mem && !mem0_trap_fire && !ex0_ifault && !ex0_ierr;
    assign csr_wdata = ex0_f3[2] ? ex0_dec.imm : ex0_rs1_v;

    // Privilege traps on MRET/SRET/SFENCE.VMA/WFI
    logic ex0_priv_illegal;
    assign ex0_priv_illegal =
        (ex0_dec.is_mret   && (priv != PRIV_M)) ||
        (ex0_dec.is_sret   && ((priv == PRIV_U) || (priv == PRIV_S && m_tsr))) ||
        (ex0_dec.is_sfence && ((priv == PRIV_U) || (priv == PRIV_S && m_tvm))) ||
        (ex0_dec.is_wfi    && (priv != PRIV_M) && m_tw);

    // MEM-stage memory fault / access error (takes highest trap priority!)
    logic        mem0_trap_fire;
    logic [3:0]  mem0_trap_cause;
    logic [31:0] mem0_trap_tval;
    assign mem0_trap_fire = mem0_valid && (mem0_is_load || mem0_is_store || mem0_is_amo) &&
                            dc_resp_valid && (dc_resp_fault || dc_resp_err);
    always_comb begin
        if (dc_resp_fault)
            mem0_trap_cause = (mem0_is_store || (mem0_is_amo && !mem0_amo_is_lr)) ? EXC_STORE_PAGE_FLT : EXC_LOAD_PAGE_FLT;
        else
            mem0_trap_cause = (mem0_is_store || (mem0_is_amo && !mem0_amo_is_lr)) ? EXC_STORE_ACCESS   : EXC_LOAD_ACCESS;
        mem0_trap_tval = mem0_va;
    end

    // EX-stage synchronous trap or taken interrupt
    logic        ex0_irq_take;
    logic        ex0_sync_trap;
    logic [3:0]  ex0_sync_cause;
    logic [31:0] ex0_sync_tval;
    logic        ex0_trap_fire;

    assign ex0_irq_take = irq_pending && ex0_valid && !stall_mem && !mem0_trap_fire && !md_busy;

    always_comb begin
        ex0_sync_trap  = 1'b0;
        ex0_sync_cause = 4'd0;
        ex0_sync_tval  = 32'd0;
        if (ex0_valid && !stall_mem && !mem0_trap_fire) begin
            if (ex0_ifault) begin
                ex0_sync_trap  = 1'b1;
                ex0_sync_cause = EXC_INST_PAGE_FLT;
                ex0_sync_tval  = ex0_pc;
            end else if (ex0_ierr) begin
                ex0_sync_trap  = 1'b1;
                ex0_sync_cause = EXC_INST_ACCESS;
                ex0_sync_tval  = ex0_pc;
            end else if (ex0_dec.illegal || ex0_priv_illegal || (csr_en && csr_illegal)) begin
                ex0_sync_trap  = 1'b1;
                ex0_sync_cause = EXC_ILLEGAL_INST;
                ex0_sync_tval  = ex0_raw_inst;
            end else if (ex0_dec.is_ebreak) begin
                ex0_sync_trap  = 1'b1;
                ex0_sync_cause = EXC_BREAKPOINT;
                ex0_sync_tval  = ex0_pc;
            end else if (ex0_dec.is_ecall) begin
                ex0_sync_trap  = 1'b1;
                ex0_sync_cause = (priv == PRIV_M) ? EXC_ECALL_M :
                                 (priv == PRIV_S) ? EXC_ECALL_S : EXC_ECALL_U;
                ex0_sync_tval  = 32'd0;
            end else if (ex0_load_misalign) begin
                ex0_sync_trap  = 1'b1;
                ex0_sync_cause = EXC_LOAD_MISALIGN;
                ex0_sync_tval  = ex0_lsu_addr;
            end else if (ex0_store_misalign) begin
                ex0_sync_trap  = 1'b1;
                ex0_sync_cause = EXC_STORE_MISALIGN;
                ex0_sync_tval  = ex0_lsu_addr;
            end
        end
    end

    assign ex0_trap_fire = ex0_irq_take || ex0_sync_trap;
    assign mret_fire     = ex0_valid && ex0_dec.is_mret && !ex0_priv_illegal && !stall_mem && !mem0_trap_fire && !ex0_irq_take;
    assign sret_fire     = ex0_valid && ex0_dec.is_sret && !ex0_priv_illegal && !stall_mem && !mem0_trap_fire && !ex0_irq_take;

    assign trap_en     = mem0_trap_fire || ex0_trap_fire;
    assign trap_is_irq = !mem0_trap_fire && ex0_irq_take;
    assign trap_cause  = mem0_trap_fire ? mem0_trap_cause : (ex0_irq_take ? irq_cause : ex0_sync_cause);
    assign trap_pc     = mem0_trap_fire ? mem0_pc         : ex0_pc;
    assign trap_tval   = mem0_trap_fire ? mem0_trap_tval  : (ex0_irq_take ? 32'd0 : ex0_sync_tval);
    assign dc_lr_clear = trap_en || mret_fire || sret_fire;

    // Retire count (at WB / MEM commit)
    logic [1:0] retire_cnt;
    assign retire_cnt    = {1'b0, wb0_valid} + {1'b0, (DUAL_ISSUE && wb1_valid)};
    assign perf_retire_o = retire_cnt;

    zeprv_csr u_csr (
        .clk           (clk),
        .rst_n         (rst_n),
        .csr_en_i      (csr_en && !ex0_irq_take),
        .csr_addr_i    (ex0_csr_addr),
        .csr_op_i      (ex0_f3),
        .csr_wdata_i   (csr_wdata),
        .csr_we_i      (ex0_csr_we),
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
        .retire_cnt_i  (retire_cnt),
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

    // SFENCE.VMA & FENCE.I control
    assign sfence_vma_pulse   = ex0_valid && ex0_dec.is_sfence && !ex0_priv_illegal && !stall_mem && !mem0_trap_fire && !ex0_irq_take;
    assign fence_i_dcache_req = ex0_valid && ex0_dec.is_fence_i && !stall_mem && !mem0_trap_fire && !ex0_irq_take && !fence_i_busy;
    assign fence_i_icache_pulse = fence_i_dcache_done;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)                     fence_i_busy <= 1'b0;
        else if (fence_i_dcache_done)   fence_i_busy <= 1'b0;
        else if (fence_i_dcache_req)    fence_i_busy <= 1'b1;
    end

    // WFI low-power wait (wakes immediately on any pending interrupt or debug halt)
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)                                                     wfi_sleep <= 1'b0;
        else if (irq_pending || dbg_halt_req_i)                         wfi_sleep <= 1'b0;
        else if (ex0_valid && ex0_dec.is_wfi && !ex0_priv_illegal && !stall_mem && !mem0_trap_fire)
                                                                        wfi_sleep <= 1'b1;
    end

    assign dbg_halted_o = dbg_halt_req_i && !ex0_valid && !mem0_valid;

    // =========================================================================
    // 8. Redirect & Stall Control
    // =========================================================================
    logic ex0_lsu_fire;
    assign ex0_lsu_fire = ex0_valid && (ex0_dec.is_load || ex0_dec.is_store || ex0_dec.is_amo) &&
                          !ex0_trap_fire && !mem0_trap_fire && !stall_mem;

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

    // Pipeline Stalls & Redirects
    assign stall_mem = (mem0_valid && (mem0_is_load || mem0_is_store || mem0_is_amo) && !dc_resp_valid) || fence_i_busy;
    assign stall_ex  = stall_mem || (ex0_valid && ex0_dec.is_muldiv && !md_done && !ex0_trap_fire);
    assign stall_id  = stall_ex || !s0_can_issue;

    // Redirect (priority: Trap > xRET > SFENCE/FENCE.I refetch > Branch/Jump)
    always_comb begin
        redirect_valid    = 1'b0;
        redirect_pc       = 32'd0;
        perf_br_mispred_o = 1'b0;
        if (trap_en) begin
            redirect_valid = 1'b1;
            redirect_pc    = trap_vector;
        end else if (mret_fire || sret_fire) begin
            redirect_valid = 1'b1;
            redirect_pc    = epc_target;
        end else if (sfence_vma_pulse || fence_i_dcache_req) begin
            // Refetch next instruction under new translation / cache state
            redirect_valid = 1'b1;
            redirect_pc    = ex0_link_pc;
        end else if (ex0_take_br && !stall_mem) begin
            redirect_valid    = 1'b1;
            redirect_pc       = ex0_dec.is_jalr ? jalr_target : br_target;
            perf_br_mispred_o = 1'b1;
        end
    end

    // =========================================================================
    // 9. Sequential Pipeline Advance (IF/IFQ, ID->EX, EX->MEM, MEM->WB)
    // =========================================================================
    logic [2:0] pop_hw_cnt;
    assign pop_hw_cnt = (!stall_ex && s0_can_issue)
                        ? ({1'b0, s0_hw_len} + (s1_can_issue ? {1'b0, s1_hw_len} : 3'd0))
                        : 3'd0;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            fetch_pc       <= RESET_PC;
            fetch_inflight <= 1'b0;
            inflight_pc    <= RESET_PC;
            ifq_head       <= 3'd0;
            ifq_tail       <= 3'd0;
            ifq_cnt        <= 4'd0;
            for (int k = 0; k < 8; k++) begin
                ifq_hw[k]    <= 16'd0;
                ifq_pc[k]    <= 32'd0;
                ifq_fault[k] <= 1'b0;
                ifq_err[k]   <= 1'b0;
            end
        end else if (redirect_valid) begin
            fetch_pc       <= redirect_pc;
            fetch_inflight <= 1'b0;
            ifq_head       <= 3'd0;
            ifq_tail       <= 3'd0;
            ifq_cnt        <= 4'd0;
        end else begin
            // Fetch PC & inflight tracking
            if (can_fetch) begin
                inflight_pc    <= fetch_pc;
                fetch_pc       <= next_fetch_pc;
                fetch_inflight <= 1'b1;
            end else if (ic_resp_valid) begin
                fetch_inflight <= 1'b0;
            end

            // Push incoming halfwords into IFQ
            if (push_hw_cnt != 3'd0) begin
                if (ic_resp_fault || ic_resp_err) begin
                    ifq_hw[ifq_tail]    <= 16'd0;
                    ifq_pc[ifq_tail]    <= inflight_pc;
                    ifq_fault[ifq_tail] <= ic_resp_fault;
                    ifq_err[ifq_tail]   <= ic_resp_err;
                end else begin
                    for (int k = 0; k < 4; k++) begin
                        if (k < push_hw_cnt) begin
                            logic [2:0] slot;
                            logic [1:0] hw_sel;
                            slot   = ifq_tail + k[2:0];
                            hw_sel = inflight_pc[2:1] + k[1:0];
                            case (hw_sel)
                                2'd0: ifq_hw[slot] <= ic_resp_data[15:0];
                                2'd1: ifq_hw[slot] <= ic_resp_data[31:16];
                                2'd2: ifq_hw[slot] <= ic_resp_data[47:32];
                                2'd3: ifq_hw[slot] <= ic_resp_data[63:48];
                            endcase
                            ifq_pc[slot]    <= inflight_pc + {29'd0, k[1:0], 1'b0};
                            ifq_fault[slot] <= 1'b0;
                            ifq_err[slot]   <= 1'b0;
                        end
                    end
                end
            end

            ifq_tail <= ifq_tail + push_hw_cnt;
            ifq_head <= ifq_head + pop_hw_cnt;
            ifq_cnt  <= ifq_cnt + {1'b0, push_hw_cnt} - {1'b0, pop_hw_cnt};
        end
    end

    // ID -> EX Register
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ex0_valid    <= 1'b0;
            ex0_pc       <= 32'd0;
            ex0_raw_inst <= 32'd0;
            ex0_is_rvc   <= 1'b0;
            ex0_f3       <= 3'd0;
            ex0_amo_op   <= 5'd0;
            ex0_csr_addr <= 12'd0;
            ex0_csr_we   <= 1'b0;
            ex0_dec      <= '0;
            ex0_ifault   <= 1'b0;
            ex0_ierr     <= 1'b0;
            ex1_valid    <= 1'b0;
            ex1_pc       <= 32'd0;
            ex1_dec      <= '0;
        end else if (redirect_valid) begin
            ex0_valid <= 1'b0;
            ex1_valid <= 1'b0;
        end else if (!stall_ex) begin
            if (s0_can_issue) begin
                ex0_valid    <= 1'b1;
                ex0_pc       <= s0_pc;
                ex0_raw_inst <= s0_raw_inst;
                ex0_is_rvc   <= s0_is_rvc;
                ex0_f3       <= s0_inst[14:12];
                ex0_amo_op   <= s0_inst[31:27];
                ex0_csr_addr <= s0_inst[31:20];
                // CSRRS/CSRRC with rs1/uimm==0 does NOT write CSR (per spec!)
                ex0_csr_we   <= (s0_inst[13:12] == 2'b01) || (s0_inst[19:15] != 5'd0);
                ex0_dec      <= dec0;
                ex0_ifault   <= s0_ifault;
                ex0_ierr     <= s0_ierr;
            end else begin
                ex0_valid <= 1'b0;
            end

            if (s1_can_issue) begin
                ex1_valid <= 1'b1;
                ex1_pc    <= s1_pc;
                ex1_dec   <= dec1;
            end else begin
                ex1_valid <= 1'b0;
            end
        end
    end

    // EX -> MEM Register
    logic [31:0] ex0_final_res;
    always_comb begin
        if (ex0_dec.is_jal || ex0_dec.is_jalr) ex0_final_res = ex0_link_pc;
        else if (ex0_dec.is_csr)               ex0_final_res = csr_rdata;
        else if (ex0_dec.is_muldiv)            ex0_final_res = md_res;
        else                                   ex0_final_res = alu0_res;
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            mem0_valid    <= 1'b0;
            mem0_rd       <= 5'd0;
            mem0_rd_we    <= 1'b0;
            mem0_alu_res  <= 32'd0;
            mem0_is_load  <= 1'b0;
            mem0_is_store <= 1'b0;
            mem0_is_amo   <= 1'b0;
            mem0_amo_is_lr<= 1'b0;
            mem0_f3       <= 3'd0;
            mem0_addr_lo  <= 2'd0;
            mem0_pc       <= 32'd0;
            mem0_va       <= 32'd0;
            mem1_valid    <= 1'b0;
            mem1_rd       <= 5'd0;
            mem1_rd_we    <= 1'b0;
            mem1_res      <= 32'd0;
        end else if (mem0_trap_fire) begin
            mem0_valid <= 1'b0;
            mem1_valid <= 1'b0;
        end else if (!stall_mem) begin
            if (ex0_valid && !ex0_trap_fire && !(ex0_dec.is_muldiv && !md_done)) begin
                mem0_valid    <= 1'b1;
                mem0_rd       <= ex0_dec.rd;
                mem0_rd_we    <= ex0_dec.rd_we && (ex0_dec.rd != 5'd0);
                mem0_alu_res  <= ex0_final_res;
                mem0_is_load  <= ex0_dec.is_load;
                mem0_is_store <= ex0_dec.is_store;
                mem0_is_amo   <= ex0_dec.is_amo;
                mem0_amo_is_lr<= (ex0_amo_op == AMO_LR);
                mem0_f3       <= ex0_f3;
                mem0_addr_lo  <= ex0_lsu_addr[1:0];
                mem0_pc       <= ex0_pc;
                mem0_va       <= ex0_lsu_addr;
            end else begin
                mem0_valid <= 1'b0;
            end

            // Squash Slot 1 if Slot 0 trapped or redirected! (Precise in-order commit)
            if (DUAL_ISSUE && ex1_valid && !ex0_trap_fire && !ex0_take_br && !mret_fire && !sret_fire) begin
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
            wb0_valid <= 1'b0; wb0_rd_we <= 1'b0; wb0_rd <= 5'd0; wb0_wdata <= 32'd0;
            wb1_valid <= 1'b0; wb1_rd_we <= 1'b0; wb1_rd <= 5'd0; wb1_wdata <= 32'd0;
        end else if (stall_mem || mem0_trap_fire) begin
            wb0_valid <= 1'b0;
            wb1_valid <= 1'b0;
        end else begin
            wb0_valid <= mem0_valid;
            wb0_rd_we <= mem0_rd_we;
            wb0_rd    <= mem0_rd;
            wb0_wdata <= (mem0_is_load || mem0_is_amo) ? wb0_load_formatted : mem0_alu_res;

            wb1_valid <= DUAL_ISSUE && mem1_valid;
            wb1_rd_we <= DUAL_ISSUE && mem1_rd_we;
            wb1_rd    <= mem1_rd;
            wb1_wdata <= mem1_res;
        end
    end
endmodule
