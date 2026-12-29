// ZEP-RV32 Standard AMBA AXI4 Sparse Crossbar (Registered Address ~290 LUT4!)
// - Registers cur_addr_r in XB_IDLE -> ZERO combinational address muxes into all 5 slaves!
// - M0 (HDMI) read-only (0x80xx_xxxx), M2 (CPU) awaddr==araddr, max burst 8w (len[2:0])!
module axi4_xbar #(
    parameter int NM = 3,
    parameter int NS = 5
) (
    input  logic        clk,
    input  logic        rst_n,

    input  logic [NM-1:0]       m_awvalid,
    output logic [NM-1:0]       m_awready,
    input  logic [NM-1:0][31:0] m_awaddr,
    input  logic [NM-1:0][7:0]  m_awlen,
    input  logic [NM-1:0][2:0]  m_awsize,
    input  logic [NM-1:0][1:0]  m_awburst,

    input  logic [NM-1:0]       m_wvalid,
    output logic [NM-1:0]       m_wready,
    input  logic [NM-1:0][31:0] m_wdata,
    input  logic [NM-1:0][3:0]  m_wstrb,
    input  logic [NM-1:0]       m_wlast,

    output logic [NM-1:0]       m_bvalid,
    input  logic [NM-1:0]       m_bready,
    output logic [NM-1:0][1:0]  m_bresp,

    input  logic [NM-1:0]       m_arvalid,
    output logic [NM-1:0]       m_arready,
    input  logic [NM-1:0][31:0] m_araddr,
    input  logic [NM-1:0][7:0]  m_arlen,
    input  logic [NM-1:0][2:0]  m_arsize,
    input  logic [NM-1:0][1:0]  m_arburst,

    output logic [NM-1:0]       m_rvalid,
    input  logic [NM-1:0]       m_rready,
    output logic [NM-1:0][31:0] m_rdata,
    output logic [NM-1:0][1:0]  m_rresp,
    output logic [NM-1:0]       m_rlast,

    output logic [NS-1:0]       s_awvalid,
    input  logic [NS-1:0]       s_awready,
    output logic [31:0]         s_awaddr,
    output logic [7:0]          s_awlen,
    output logic [2:0]          s_awsize,
    output logic [1:0]          s_awburst,

    output logic [NS-1:0]       s_wvalid,
    input  logic [NS-1:0]       s_wready,
    output logic [31:0]         s_wdata,
    output logic [3:0]          s_wstrb,
    output logic                s_wlast,

    input  logic [NS-1:0]       s_bvalid,
    output logic [NS-1:0]       s_bready,
    input  logic [NS-1:0][1:0]  s_bresp,

    output logic [NS-1:0]       s_arvalid,
    input  logic [NS-1:0]       s_arready,
    output logic [31:0]         s_araddr,
    output logic [7:0]          s_arlen,
    output logic [2:0]          s_arsize,
    output logic [1:0]          s_arburst,

    input  logic [NS-1:0]       s_rvalid,
    output logic [NS-1:0]       s_rready,
    input  logic [NS-1:0][31:0] s_rdata,
    input  logic [NS-1:0][1:0]  s_rresp,
    input  logic [NS-1:0]       s_rlast
);
    import soc_cfg_pkg::*;

    function automatic logic [2:0] decode_slave(input logic [31:12] addr_hi);
        if (addr_hi == 20'h00000)
            return 3'(AXI_S_BOOTROM);
        else if (addr_hi[31:22] == 10'b0010_0000_00)
            return 3'(AXI_S_FLASH_XIP);
        else if (addr_hi[31:23] == 9'b1000_0000_0)
            return 3'(AXI_S_PSRAM_INT);
        else if ((addr_hi[31:25] == 7'b1000_000 && addr_hi[24:23] != 2'b00) ||
                 (addr_hi[31:24] == 8'h82 && !addr_hi[23]))
            return 3'(AXI_S_PSRAM_EXT);
        else
            return 3'(AXI_S_APB_BRIDGE);
    endfunction

    typedef enum logic [2:0] {
        XB_IDLE, XB_RD_ADDR, XB_RD_DATA, XB_WR_ADDR, XB_WR_DATA, XB_WR_RESP
    } xb_st_t;

    xb_st_t      st;
    logic [1:0]  cur_m;
    logic [2:0]  cur_s;
    logic [2:0]  hi_streak;
    logic [31:0] cur_addr_r;
    logic [2:0]  cur_len_r;

    logic        req_any, req_is_wr;
    logic [1:0]  arb_m;
    logic [NM-1:0] m_req;
    always_comb begin
        m_req[0] = m_arvalid[0];
        m_req[1] = m_arvalid[1] || m_awvalid[1];
        m_req[2] = m_arvalid[2] || m_awvalid[2];
        req_any  = |m_req;
        if (hi_streak[2] && m_req[2]) arb_m = 2'd2;
        else if (m_req[0])            arb_m = 2'd0;
        else if (m_req[1])            arb_m = 2'd1;
        else                          arb_m = 2'd2;
        req_is_wr = (arb_m != 2'd0) && m_awvalid[arb_m];
    end

    wire [31:0] m1_addr  = req_is_wr ? m_awaddr[1] : m_araddr[1];
    wire [31:0] arb_addr = (arb_m == 2'd0) ? m_araddr[0] : (arb_m[1] ? m_araddr[2] : m1_addr);
    wire [2:0]  arb_len  = (arb_m == 2'd0) ? m_arlen[0][2:0] :
                           (arb_m[1] ? (req_is_wr ? m_awlen[2][2:0] : m_arlen[2][2:0])
                                     : (req_is_wr ? m_awlen[1][2:0] : m_arlen[1][2:0]));
    wire [2:0]  dec_s    = decode_slave(arb_addr[31:12]);

    logic [31:0] cur_srdata;
    always_comb begin
        case (cur_s)
            3'd0:    cur_srdata = s_rdata[0];
            3'd1:    cur_srdata = s_rdata[1];
            3'd2:    cur_srdata = s_rdata[2];
            3'd3:    cur_srdata = s_rdata[3];
            default: cur_srdata = s_rdata[4];
        endcase
    end

    always_comb begin
        m_awready = '0; m_wready = '0; m_bvalid = '0;
        m_arready = '0; m_rvalid = '0;
        for (int i = 0; i < NM; i++) begin
            m_rdata[i] = cur_srdata;
            m_rresp[i] = s_rresp[cur_s];
            m_rlast[i] = s_rlast[cur_s];
            m_bresp[i] = s_bresp[cur_s];
        end

        // Direct FF outputs to ALL 5 slaves -> ZERO combinational address/len mux fanout!
        s_awvalid = '0; s_awaddr = cur_addr_r; s_awsize = 3'b010; s_awlen = {5'd0, cur_len_r}; s_awburst = 2'b01;
        s_wvalid  = '0;
        s_wdata   = cur_m[1] ? m_wdata[2] : m_wdata[1];
        s_wstrb   = cur_m[1] ? m_wstrb[2] : m_wstrb[1];
        s_wlast   = cur_m[1] ? m_wlast[2] : m_wlast[1];
        s_bready  = '0;

        s_arvalid = '0; s_araddr = cur_addr_r; s_arsize = 3'b010; s_arlen = {5'd0, cur_len_r}; s_arburst = 2'b01;
        s_rready  = '0;

        case (st)
            XB_RD_ADDR: begin s_arvalid[cur_s] = m_arvalid[cur_m]; m_arready[cur_m] = s_arready[cur_s]; end
            XB_RD_DATA: begin m_rvalid[cur_m]  = s_rvalid[cur_s];  s_rready[cur_s]  = m_rready[cur_m];  end
            XB_WR_ADDR: begin s_awvalid[cur_s] = m_awvalid[cur_m]; m_awready[cur_m] = s_awready[cur_s]; end
            XB_WR_DATA: begin s_wvalid[cur_s]  = m_wvalid[cur_m];  m_wready[cur_m]  = s_wready[cur_s];  end
            XB_WR_RESP: begin m_bvalid[cur_m]  = s_bvalid[cur_s];  s_bready[cur_s]  = m_bready[cur_m];  end
            default: ;
        endcase
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= XB_IDLE; cur_m <= 2'd0; cur_s <= 3'd0; hi_streak <= 3'd0;
            cur_addr_r <= 32'd0; cur_len_r <= 3'd0;
        end else begin
            case (st)
                XB_IDLE: if (req_any) begin
                    cur_m      <= arb_m;
                    cur_s      <= dec_s;
                    cur_addr_r <= arb_addr;
                    cur_len_r  <= arb_len;
                    hi_streak  <= (arb_m <= 2'd1) ? (hi_streak[2] ? 3'd4 : (hi_streak + 3'd1)) : 3'd0;
                    st         <= req_is_wr ? XB_WR_ADDR : XB_RD_ADDR;
                end
                XB_RD_ADDR: if (!m_arvalid[cur_m]) st <= XB_IDLE; else if (s_arready[cur_s]) st <= XB_RD_DATA;
                XB_RD_DATA: if (s_rvalid[cur_s] && m_rready[cur_m] && s_rlast[cur_s]) st <= XB_IDLE;
                XB_WR_ADDR: if (!m_awvalid[cur_m]) st <= XB_IDLE; else if (s_awready[cur_s]) st <= XB_WR_DATA;
                XB_WR_DATA: if (m_wvalid[cur_m] && s_wready[cur_s] && m_wlast[cur_m]) st <= XB_WR_RESP;
                XB_WR_RESP: if (s_bvalid[cur_s] && m_bready[cur_m]) st <= XB_IDLE;
                default: st <= XB_IDLE;
            endcase
        end
    end
endmodule
