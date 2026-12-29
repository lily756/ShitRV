// ZEP-RV32 Hardware UART Rescue Bridge (~160 LUT4)
// Shares BL702 UART0 (Pin 17/18) seamlessly with Linux ttyS0 / BootROM.
// When host sends the 4-byte magic escape 0x5A 0x45 0x52 0x53 ("ZERS"), hardware
// intercepts UART0 and allows direct AXI4 M3 read/write + CPU halt/reset/resume
// even if CPU is crashed or Flash is blank! Sending CMD 0xFF exits cleanly back to ttyS0.
module uart_boot_bridge (
    input  logic        clk,
    input  logic        rst_n,

    // Tap from uart_16550
    input  logic        rx_valid_i,
    input  logic [7:0]  rx_byte_i,
    output logic        rescue_active_o,
    output logic        tx_valid_o,
    output logic [7:0]  tx_byte_o,
    input  logic        tx_ready_i,

    // CPU Rescue Control
    output logic        cpu_halt_req_o,
    output logic        cpu_rst_req_o,

    // AXI4 Master Port (M3 - single-word R/W)
    output logic        m_axi_awvalid,
    input  logic        m_axi_awready,
    output logic [31:0] m_axi_awaddr,
    output logic [7:0]  m_axi_awlen,
    output logic [2:0]  m_axi_awsize,
    output logic [1:0]  m_axi_awburst,
    output logic        m_axi_wvalid,
    input  logic        m_axi_wready,
    output logic [31:0] m_axi_wdata,
    output logic [3:0]  m_axi_wstrb,
    output logic        m_axi_wlast,
    input  logic        m_axi_bvalid,
    output logic        m_axi_bready,
    input  logic [1:0]  m_axi_bresp,

    output logic        m_axi_arvalid,
    input  logic        m_axi_arready,
    output logic [31:0] m_axi_araddr,
    output logic [7:0]  m_axi_arlen,
    output logic [2:0]  m_axi_arsize,
    output logic [1:0]  m_axi_arburst,
    input  logic        m_axi_rvalid,
    output logic        m_axi_rready,
    input  logic [31:0] m_axi_rdata,
    input  logic [1:0]  m_axi_rresp,
    input  logic        m_axi_rlast
);
    // Compact Rescue Frame (once active):
    //   CMD = 0x01: PING   -> replies 0x4F 0x4B ("OK")
    //   CMD = 0x02: RD32   + ADDR(4B LE) -> replies 0x4F + DATA(4B LE)
    //   CMD = 0x03: WR32   + ADDR(4B LE) + DATA(4B LE) -> replies 0x4F
    //   CMD = 0x09: CPUCTL + VAL(1B: bit0=halt, bit1=rst) -> replies 0x4F
    //   CMD = 0xFF: EXIT   -> replies 0x4F and releases UART0 back to CPU/Linux!
    typedef enum logic [3:0] {
        ST_PASS,       // Transparent passthrough; watch for 0x5A 0x45 0x52 0x53 ("ZERS")
        ST_CMD,        // Wait for 1-byte command
        ST_ADDR,       // Receive 4-byte LE address
        ST_DATA,       // Receive 4-byte LE write data
        ST_CPUCTL,     // Receive 1-byte CPU control
        ST_AXI_AR,
        ST_AXI_R,
        ST_AXI_AW,
        ST_AXI_W,
        ST_AXI_B,
        ST_TX_HDR,
        ST_TX_DATA
    } st_t;

    st_t         st;
    logic [1:0]  esc_cnt;
    logic [7:0]  cmd_r;
    logic [2:0]  byte_idx;
    logic [31:0] addr_r, data_r;
    logic        exit_after_tx;
    logic [7:0]  tx_hdr_r;
    logic        tx_has_data;

    assign rescue_active_o = (st != ST_PASS);

    assign m_axi_awvalid = (st == ST_AXI_AW);
    assign m_axi_awaddr  = addr_r;
    assign m_axi_awlen   = 8'd0;
    assign m_axi_awsize  = 3'b010;
    assign m_axi_awburst = 2'b01;

    assign m_axi_wvalid  = (st == ST_AXI_W);
    assign m_axi_wdata   = data_r;
    assign m_axi_wstrb   = 4'b1111;
    assign m_axi_wlast   = 1'b1;
    assign m_axi_bready  = (st == ST_AXI_B);

    assign m_axi_arvalid = (st == ST_AXI_AR);
    assign m_axi_araddr  = addr_r;
    assign m_axi_arlen   = 8'd0;
    assign m_axi_arsize  = 3'b010;
    assign m_axi_arburst = 2'b01;
    assign m_axi_rready  = (st == ST_AXI_R);

    assign tx_valid_o = (st == ST_TX_HDR) || (st == ST_TX_DATA);
    assign tx_byte_o  = (st == ST_TX_HDR) ? tx_hdr_r : data_r[7:0];

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st             <= ST_PASS;
            esc_cnt        <= 2'd0;
            cmd_r          <= 8'd0;
            byte_idx       <= 3'd0;
            addr_r         <= 32'd0;
            data_r         <= 32'd0;
            exit_after_tx  <= 1'b0;
            tx_hdr_r       <= 8'h4F;
            tx_has_data    <= 1'b0;
            cpu_halt_req_o <= 1'b0;
            cpu_rst_req_o  <= 1'b0;
        end else begin
            case (st)
                ST_PASS: begin
                    if (rx_valid_i) begin
                        case (esc_cnt)
                            2'd0: esc_cnt <= (rx_byte_i == 8'h5A) ? 2'd1 : 2'd0;
                            2'd1: esc_cnt <= (rx_byte_i == 8'h45) ? 2'd2 : ((rx_byte_i == 8'h5A) ? 2'd1 : 2'd0);
                            2'd2: esc_cnt <= (rx_byte_i == 8'h52) ? 2'd3 : ((rx_byte_i == 8'h5A) ? 2'd1 : 2'd0);
                            2'd3: begin
                                esc_cnt <= 2'd0;
                                if (rx_byte_i == 8'h53) begin
                                    tx_hdr_r      <= 8'h4F; // 'O'
                                    tx_has_data   <= 1'b0;
                                    exit_after_tx <= 1'b0;
                                    st            <= ST_TX_HDR;
                                end
                            end
                        endcase
                    end
                end

                ST_CMD: begin
                    if (rx_valid_i) begin
                        cmd_r    <= rx_byte_i;
                        byte_idx <= 3'd0;
                        case (rx_byte_i)
                            8'h01: begin tx_hdr_r <= 8'h4F; tx_has_data <= 1'b0; exit_after_tx <= 1'b0; st <= ST_TX_HDR; end
                            8'h02,
                            8'h03: st <= ST_ADDR;
                            8'h09: st <= ST_CPUCTL;
                            8'hFF: begin tx_hdr_r <= 8'h4F; tx_has_data <= 1'b0; exit_after_tx <= 1'b1; st <= ST_TX_HDR; end
                            default: begin tx_hdr_r <= 8'h45; tx_has_data <= 1'b0; exit_after_tx <= 1'b0; st <= ST_TX_HDR; end
                        endcase
                    end
                end

                ST_ADDR: begin
                    if (rx_valid_i) begin
                        addr_r <= {rx_byte_i, addr_r[31:8]};
                        if (byte_idx == 3'd3) begin
                            byte_idx <= 3'd0;
                            st       <= (cmd_r == 8'h03) ? ST_DATA : ST_AXI_AR;
                        end else begin
                            byte_idx <= byte_idx + 3'd1;
                        end
                    end
                end

                ST_DATA: begin
                    if (rx_valid_i) begin
                        data_r <= {rx_byte_i, data_r[31:8]};
                        if (byte_idx == 3'd3) begin
                            byte_idx <= 3'd0;
                            st       <= ST_AXI_AW;
                        end else begin
                            byte_idx <= byte_idx + 3'd1;
                        end
                    end
                end

                ST_CPUCTL: begin
                    if (rx_valid_i) begin
                        cpu_halt_req_o <= rx_byte_i[0];
                        cpu_rst_req_o  <= rx_byte_i[1];
                        tx_hdr_r       <= 8'h4F;
                        tx_has_data    <= 1'b0;
                        exit_after_tx  <= 1'b0;
                        st             <= ST_TX_HDR;
                    end
                end

                ST_AXI_AR: if (m_axi_arready) st <= ST_AXI_R;
                ST_AXI_R: begin
                    if (m_axi_rvalid) begin
                        data_r        <= m_axi_rdata;
                        tx_hdr_r      <= (m_axi_rresp == 2'b00) ? 8'h4F : 8'h45;
                        tx_has_data   <= 1'b1;
                        exit_after_tx <= 1'b0;
                        byte_idx      <= 3'd0;
                        st            <= ST_TX_HDR;
                    end
                end

                ST_AXI_AW: if (m_axi_awready) st <= ST_AXI_W;
                ST_AXI_W:  if (m_axi_wready)  st <= ST_AXI_B;
                ST_AXI_B: begin
                    if (m_axi_bvalid) begin
                        tx_hdr_r      <= (m_axi_bresp == 2'b00) ? 8'h4F : 8'h45;
                        tx_has_data   <= 1'b0;
                        exit_after_tx <= 1'b0;
                        st            <= ST_TX_HDR;
                    end
                end

                ST_TX_HDR: begin
                    if (tx_ready_i) begin
                        if (tx_has_data)       st <= ST_TX_DATA;
                        else if (exit_after_tx) st <= ST_PASS;
                        else                   st <= ST_CMD;
                    end
                end

                ST_TX_DATA: begin
                    if (tx_ready_i) begin
                        data_r <= {8'd0, data_r[31:8]};
                        if (byte_idx == 3'd3) st <= ST_CMD;
                        else                  byte_idx <= byte_idx + 3'd1;
                    end
                end

                default: st <= ST_PASS;
            endcase
        end
    end
endmodule
