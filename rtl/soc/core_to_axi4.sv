// Core Unified Burst Bus -> Standard AMBA AXI4 Master Bridge (~55 LUT4)
module core_to_axi4 (
    input  logic        clk,
    input  logic        rst_n,

    // zeprv_core unified burst port
    input  logic        bus_req_i,
    input  logic        bus_we_i,
    input  logic [31:0] bus_addr_i,
    input  logic [31:0] bus_wdata_i,
    input  logic [3:0]  bus_wstrb_i,
    input  logic [2:0]  bus_len_i,      // beats - 1 (0..7)
    output logic        bus_gnt_o,
    output logic        bus_rvalid_o,
    output logic [31:0] bus_rdata_o,
    output logic        bus_err_o,

    // Standard AMBA AXI4 Master (32-bit, Single-ID In-Order)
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
    typedef enum logic [2:0] {
        ST_IDLE,
        ST_RD_WAIT,
        ST_WR_DATA,
        ST_WR_RESP
    } st_t;

    st_t         st;
    logic [31:0] wdata_r;
    logic [3:0]  wstrb_r;

    assign m_axi_awvalid = (st == ST_IDLE) && bus_req_i &&  bus_we_i;
    assign m_axi_awaddr  = bus_addr_i;
    assign m_axi_awlen   = {5'd0, bus_len_i};
    assign m_axi_awsize  = 3'b010; // 4 bytes
    assign m_axi_awburst = 2'b01;  // INCR

    // Drive W channel on same cycle as AW if accepted, or hold in ST_WR_DATA
    assign m_axi_wvalid  = (st == ST_WR_DATA) || ((st == ST_IDLE) && bus_req_i && bus_we_i && m_axi_awready);
    assign m_axi_wdata   = (st == ST_WR_DATA) ? wdata_r : bus_wdata_i;
    assign m_axi_wstrb   = (st == ST_WR_DATA) ? wstrb_r : bus_wstrb_i;
    assign m_axi_wlast   = 1'b1; // zeprv_core issues single-word writes (WB streams 1w at a time)
    assign m_axi_bready  = (st == ST_WR_RESP);

    assign m_axi_arvalid = (st == ST_IDLE) && bus_req_i && !bus_we_i;
    assign m_axi_araddr  = bus_addr_i;
    assign m_axi_arlen   = {5'd0, bus_len_i};
    assign m_axi_arsize  = 3'b010;
    assign m_axi_arburst = 2'b01;
    assign m_axi_rready  = (st == ST_RD_WAIT);

    assign bus_gnt_o     = (st == ST_IDLE) && bus_req_i && (bus_we_i ? m_axi_awready : m_axi_arready);
    assign bus_rvalid_o  = ((st == ST_RD_WAIT) && m_axi_rvalid) || ((st == ST_WR_RESP) && m_axi_bvalid);
    assign bus_rdata_o   = m_axi_rdata;
    assign bus_err_o     = ((st == ST_RD_WAIT) && m_axi_rvalid && (m_axi_rresp != 2'b00)) ||
                           ((st == ST_WR_RESP) && m_axi_bvalid && (m_axi_bresp != 2'b00));

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st      <= ST_IDLE;
            wdata_r <= 32'd0;
            wstrb_r <= 4'd0;
        end else begin
            case (st)
                ST_IDLE: begin
                    if (bus_req_i) begin
                        if (bus_we_i) begin
                            if (m_axi_awready) begin
                                wdata_r <= bus_wdata_i;
                                wstrb_r <= bus_wstrb_i;
                                st      <= m_axi_wready ? ST_WR_RESP : ST_WR_DATA;
                            end
                        end else begin
                            if (m_axi_arready) begin
                                st <= ST_RD_WAIT;
                            end
                        end
                    end
                end
                ST_RD_WAIT: begin
                    if (m_axi_rvalid && m_axi_rlast)
                        st <= ST_IDLE;
                end
                ST_WR_DATA: begin
                    if (m_axi_wready)
                        st <= ST_WR_RESP;
                end
                ST_WR_RESP: begin
                    if (m_axi_bvalid)
                        st <= ST_IDLE;
                end
                default: st <= ST_IDLE;
            endcase
        end
    end
endmodule
