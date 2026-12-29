// ZEP-RV32 RISC-V Debug Module (0.13) over Gowin GW_JTAG ER1/ER2 Tunnel (~180 LUT4)
// - Uses native GW_JTAG hard primitive (NEVER touches use_jtag_as_gpio -> unbrickable BL702!).
// - ER1 (0x42): 32-bit DTMCS/IDCODE; ER2 (0x43): 41-bit DMI (7b addr + 32b data + 2b op).
// - Supports OpenOCD/GDB Halt, Resume, NDMReset, and hart status via single onboard USB-C BL702!
module riscv_dm (
    input  logic        clk,
    input  logic        rst_n,

    // Core Debug Interface
    output logic        dbg_halt_req_o,
    output logic        dbg_ndmreset_o,
    input  logic        dbg_halted_i,

    // Direct JTAG BSCAN pins (driven by GW_JTAG in hardware, or testbench in SIMULATION)
    input  logic        jtag_tck_i,
    input  logic        jtag_tdi_i,
    input  logic        jtag_shift_i,
    input  logic        jtag_capture_i,
    input  logic        jtag_update_i,
    input  logic        jtag_sel_er1_i,
    input  logic        jtag_sel_er2_i,
    output logic        jtag_tdo_er1_o,
    output logic        jtag_tdo_er2_o
);
    // TCK Domain: ER1 = 32-bit DTMCS (version=1, abits=7), ER2 = 41-bit DMI shift register
    logic [31:0] er1_sh;
    logic [40:0] er2_sh;
    logic        dmi_req_tog_tck;
    logic [6:0]  dmi_addr_tck;
    logic [31:0] dmi_wdata_tck;
    logic [1:0]  dmi_op_tck;

    // Crossed response back from sys_clk
    logic [31:0] dmi_rdata_sys;
    logic [1:0]  dmi_resp_sys;

    assign jtag_tdo_er1_o = er1_sh[0];
    assign jtag_tdo_er2_o = er2_sh[0];

    always_ff @(posedge jtag_tck_i or negedge rst_n) begin
        if (!rst_n) begin
            er1_sh          <= 32'h0000_0071; // DTMCS: abits=7, version=1
            er2_sh          <= 41'd0;
            dmi_req_tog_tck <= 1'b0;
            dmi_addr_tck    <= 7'd0;
            dmi_wdata_tck   <= 32'd0;
            dmi_op_tck      <= 2'd0;
        end else begin
            if (jtag_sel_er1_i) begin
                if (jtag_capture_i)      er1_sh <= 32'h0000_0071;
                else if (jtag_shift_i)   er1_sh <= {jtag_tdi_i, er1_sh[31:1]};
            end
            if (jtag_sel_er2_i) begin
                if (jtag_capture_i)      er2_sh <= {dmi_addr_tck, dmi_rdata_sys, dmi_resp_sys};
                else if (jtag_shift_i)   er2_sh <= {jtag_tdi_i, er2_sh[40:1]};
                else if (jtag_update_i) begin
                    if (er2_sh[1:0] != 2'b00) begin
                        dmi_addr_tck    <= er2_sh[40:34];
                        dmi_wdata_tck   <= er2_sh[33:2];
                        dmi_op_tck      <= er2_sh[1:0];
                        dmi_req_tog_tck <= ~dmi_req_tog_tck;
                    end
                end
            end
        end
    end

    // CDC Synchronizer: TCK -> sys_clk
    logic [2:0] req_sync;
    wire req_pulse = req_sync[2] ^ req_sync[1];

    // DM Registers (RISC-V Debug Spec 0.13)
    logic dmactive_r, ndmreset_r, haltreq_r, resumeack_r;
    assign dbg_halt_req_o = dmactive_r && haltreq_r;
    assign dbg_ndmreset_o = dmactive_r && ndmreset_r;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            req_sync      <= 3'd0;
            dmactive_r    <= 1'b0;
            ndmreset_r    <= 1'b0;
            haltreq_r     <= 1'b0;
            resumeack_r   <= 1'b0;
            dmi_rdata_sys <= 32'd0;
            dmi_resp_sys  <= 2'd0;
        end else begin
            req_sync <= {req_sync[1:0], dmi_req_tog_tck};

            if (req_pulse) begin
                dmi_resp_sys <= 2'b00; // OK
                if (dmi_op_tck == 2'b10) begin
                    // DMI Write
                    case (dmi_addr_tck)
                        7'h10: begin // DMCONTROL
                            dmactive_r <= dmi_wdata_tck[0];
                            ndmreset_r <= dmi_wdata_tck[1];
                            if (dmi_wdata_tck[30]) begin // resumereq
                                haltreq_r   <= 1'b0;
                                resumeack_r <= 1'b1;
                            end else begin
                                haltreq_r <= dmi_wdata_tck[31];
                                if (dmi_wdata_tck[31]) resumeack_r <= 1'b0;
                            end
                        end
                        default: ;
                    endcase
                end else if (dmi_op_tck == 2'b01) begin
                    // DMI Read
                    case (dmi_addr_tck)
                        7'h10: dmi_rdata_sys <= {haltreq_r, 29'd0, ndmreset_r, dmactive_r};
                        7'h11: begin // DMSTATUS (authenticated=1, version=2 [0.13])
                            dmi_rdata_sys <= {
                                14'd0,
                                resumeack_r, resumeack_r, // all/anyresumeack
                                2'b00,                    // non nonexistent
                                2'b00,                    // unavail
                                !dbg_halted_i, !dbg_halted_i, // all/anyrunning
                                dbg_halted_i,  dbg_halted_i,  // all/anyhalted
                                1'b1,                     // authenticated
                                3'd0,
                                4'd2                      // version 0.13
                            };
                        end
                        7'h12: dmi_rdata_sys <= 32'h0000_0000; // HARTINFO
                        default: dmi_rdata_sys <= 32'd0;
                    endcase
                end
            end
        end
    end
endmodule
