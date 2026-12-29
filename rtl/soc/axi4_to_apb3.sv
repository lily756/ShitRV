// Standard AMBA AXI4 Slave -> AMBA APB3 Master Bridge (~75 LUT4)
module axi4_to_apb3 (
    input  logic        clk,
    input  logic        rst_n,

    // AXI4 Slave Port
    input  logic        s_axi_awvalid,
    output logic        s_axi_awready,
    input  logic [31:0] s_axi_awaddr,
    input  logic [7:0]  s_axi_awlen,
    input  logic [2:0]  s_axi_awsize,
    input  logic [1:0]  s_axi_awburst,

    input  logic        s_axi_wvalid,
    output logic        s_axi_wready,
    input  logic [31:0] s_axi_wdata,
    input  logic [3:0]  s_axi_wstrb,
    input  logic        s_axi_wlast,

    output logic        s_axi_bvalid,
    input  logic        s_axi_bready,
    output logic [1:0]  s_axi_bresp,

    input  logic        s_axi_arvalid,
    output logic        s_axi_arready,
    input  logic [31:0] s_axi_araddr,
    input  logic [7:0]  s_axi_arlen,
    input  logic [2:0]  s_axi_arsize,
    input  logic [1:0]  s_axi_arburst,

    output logic        s_axi_rvalid,
    input  logic        s_axi_rready,
    output logic [31:0] s_axi_rdata,
    output logic [1:0]  s_axi_rresp,
    output logic        s_axi_rlast,

    // APB3 Master Port
    output logic [31:0] m_apb_paddr,
    output logic        m_apb_psel,
    output logic        m_apb_penable,
    output logic        m_apb_pwrite,
    output logic [31:0] m_apb_pwdata,
    output logic [3:0]  m_apb_pstrb,
    input  logic [31:0] m_apb_prdata,
    input  logic        m_apb_pready,
    input  logic        m_apb_pslverr
);
    typedef enum logic [2:0] {
        ST_IDLE,
        ST_WR_WAIT_W,
        ST_APB_SETUP,
        ST_APB_ACCESS,
        ST_AXI_B,
        ST_AXI_R
    } st_t;

    st_t         st;
    logic [31:0] addr_r, wdata_r, rdata_r;
    logic [3:0]  strb_r;
    logic        is_wr_r, err_r;

    assign s_axi_awready = (st == ST_IDLE) && s_axi_awvalid;
    assign s_axi_arready = (st == ST_IDLE) && !s_axi_awvalid && s_axi_arvalid;
    assign s_axi_wready  = (st == ST_WR_WAIT_W);
    assign s_axi_bvalid  = (st == ST_AXI_B);
    assign s_axi_bresp   = err_r ? 2'b10 : 2'b00;
    assign s_axi_rvalid  = (st == ST_AXI_R);
    assign s_axi_rdata   = rdata_r;
    assign s_axi_rresp   = err_r ? 2'b10 : 2'b00;
    assign s_axi_rlast   = 1'b1;

    assign m_apb_paddr   = addr_r;
    assign m_apb_psel    = (st == ST_APB_SETUP) || (st == ST_APB_ACCESS);
    assign m_apb_penable = (st == ST_APB_ACCESS);
    assign m_apb_pwrite  = is_wr_r;
    assign m_apb_pwdata  = wdata_r;
    assign m_apb_pstrb   = strb_r;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st      <= ST_IDLE;
            addr_r  <= 32'd0;
            wdata_r <= 32'd0;
            rdata_r <= 32'd0;
            strb_r  <= 4'd0;
            is_wr_r <= 1'b0;
            err_r   <= 1'b0;
        end else begin
            case (st)
                ST_IDLE: begin
                    if (s_axi_awvalid) begin
                        addr_r  <= s_axi_awaddr;
                        is_wr_r <= 1'b1;
                        st      <= ST_WR_WAIT_W;
                    end else if (s_axi_arvalid) begin
                        addr_r  <= s_axi_araddr;
                        is_wr_r <= 1'b0;
                        strb_r  <= 4'b0000;
                        st      <= ST_APB_SETUP;
                    end
                end
                ST_WR_WAIT_W: begin
                    if (s_axi_wvalid) begin
                        wdata_r <= s_axi_wdata;
                        strb_r  <= s_axi_wstrb;
                        st      <= ST_APB_SETUP;
                    end
                end
                ST_APB_SETUP: begin
                    st <= ST_APB_ACCESS;
                end
                ST_APB_ACCESS: begin
                    if (m_apb_pready) begin
                        rdata_r <= m_apb_prdata;
                        err_r   <= m_apb_pslverr;
                        st      <= is_wr_r ? ST_AXI_B : ST_AXI_R;
                    end
                end
                ST_AXI_B: begin
                    if (s_axi_bready) st <= ST_IDLE;
                end
                ST_AXI_R: begin
                    if (s_axi_rready) st <= ST_IDLE;
                end
                default: st <= ST_IDLE;
            endcase
        end
    end
endmodule
