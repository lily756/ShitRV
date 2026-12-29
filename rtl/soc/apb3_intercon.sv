// Parameterized Standard AMBA APB3 Interconnect Decoder (Ultra-Compact Split-Width MUX!)
// - Upper [31:16] ONLY used by CLINT (mtime/mtimecmp) & PSRAM_EXT (id_lo) -> 16 LUT4s!
// - Middle [15:8] ONLY used by CLINT, PLIC, SYS_CTRL, GPIO, ADV_TIMER, SPI1_SD, PSRAM_EXT!
module apb3_intercon #(
    parameter int N = soc_cfg_pkg::N_APB_SLAVES
) (
    input  logic [31:0]        m_paddr,
    input  logic               m_psel,
    input  logic               m_penable,
    input  logic               m_pwrite,
    input  logic [31:0]        m_pwdata,
    input  logic [3:0]         m_pstrb,
    output logic [31:0]        m_prdata,
    output logic               m_pready,
    output logic               m_pslverr,

    output logic [N-1:0]       s_psel,
    output logic [31:0]        s_paddr,
    output logic               s_penable,
    output logic               s_pwrite,
    output logic [31:0]        s_pwdata,
    output logic [3:0]         s_pstrb,
    input  logic [N-1:0][31:0] s_prdata,
    input  logic [N-1:0]       s_pready,
    input  logic [N-1:0]       s_pslverr
);
    import soc_cfg_pkg::*;

    assign s_paddr   = m_paddr;
    assign s_penable = m_penable;
    assign s_pwrite  = m_pwrite;
    assign s_pwdata  = m_pwdata;
    assign s_pstrb   = m_pstrb;
    assign m_pready  = 1'b1;
    assign m_pslverr = 1'b0;

    logic [3:0] sid;
    always_comb begin
        sid = 4'd15;
        if (m_psel) begin
            if (m_paddr[28]) begin
                case (m_paddr[15:12])
                    4'h0: sid = 4'(APB_S_UART0);
                    4'h1: sid = 4'(APB_S_SYS_CTRL);
                    4'h2: sid = 4'(APB_S_GPIO);
                    4'h3: sid = 4'(APB_S_ADV_TIMER);
                    4'h4: sid = 4'(APB_S_SPI0_XIP_CTRL);
                    4'h5: sid = 4'(APB_S_SPI1_SD);
                    4'h6: sid = 4'(APB_S_SPI2_LCD);
                    4'h8: sid = 4'(APB_S_DMA);
                    4'h9: sid = 4'(APB_S_DISP_CTRL);
                    4'hA: sid = 4'(APB_S_PSRAM_EXT_CTRL);
                    default: sid = 4'd15;
                endcase
            end else if (m_paddr[26]) begin
                sid = 4'(APB_S_PLIC);
            end else begin
                sid = 4'(APB_S_CLINT);
            end
        end
    end

    always_comb begin
        s_psel = '0;
        if (sid < 4'(N)) s_psel[sid] = 1'b1;
    end

    logic [7:0] g0_b0, g1_b0, g2_b0;
    logic [7:0] g0_b1, g1_b1;
    always_comb begin
        case (sid[1:0])
            2'd0: begin g0_b0 = s_prdata[0][7:0];  g0_b1 = s_prdata[0][15:8];  end // CLINT
            2'd1: begin g0_b0 = s_prdata[1][7:0];  g0_b1 = s_prdata[1][15:8];  end // PLIC
            2'd2: begin g0_b0 = s_prdata[2][7:0];  g0_b1 = 8'd0;               end // UART0
            2'd3: begin g0_b0 = s_prdata[3][7:0];  g0_b1 = s_prdata[3][15:8];  end // SYS_CTRL
        endcase
        case (sid[1:0])
            2'd0: begin g1_b0 = s_prdata[4][7:0];  g1_b1 = s_prdata[4][15:8];  end // GPIO
            2'd1: begin g1_b0 = s_prdata[5][7:0];  g1_b1 = s_prdata[5][15:8];  end // ADV_TIMER
            2'd2: begin g1_b0 = s_prdata[6][7:0];  g1_b1 = 8'd0;               end // SPI0_XIP
            2'd3: begin g1_b0 = s_prdata[7][7:0];  g1_b1 = s_prdata[7][15:8];  end // SPI1_SD
        endcase
        case (sid[1:0])
            2'd0: g2_b0 = s_prdata[8][7:0];  // SPI2_LCD
            2'd1: g2_b0 = s_prdata[9][7:0];  // DMA
            2'd2: g2_b0 = s_prdata[10][7:0]; // DISP_CTRL
            2'd3: g2_b0 = s_prdata[11][7:0]; // PSRAM_EXT
        endcase

        case (sid[3:2])
            2'd0: m_prdata[7:0] = g0_b0;
            2'd1: m_prdata[7:0] = g1_b0;
            2'd2: m_prdata[7:0] = g2_b0;
            default: m_prdata[7:0] = 8'd0;
        endcase

        case (sid[3:2])
            2'd0: m_prdata[15:8] = g0_b1;
            2'd1: m_prdata[15:8] = g1_b1;
            2'd2: m_prdata[15:8] = (sid[1:0] == 2'd3) ? s_prdata[11][15:8] : 8'd0;
            default: m_prdata[15:8] = 8'd0;
        endcase

        // ONLY CLINT (0) and PSRAM_EXT (11) have non-zero upper 16 bits!
        if (sid == 4'd0)       m_prdata[31:16] = s_prdata[0][31:16];
        else if (sid == 4'd11) m_prdata[31:16] = s_prdata[11][31:16];
        else                   m_prdata[31:16] = 16'd0;
    end
endmodule
