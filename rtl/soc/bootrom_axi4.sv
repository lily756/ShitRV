// ZEP-RV32 2 KB BSRAM BootROM on Standard AMBA AXI4 (1 pROM BSRAM, ~35 LUT4)
// Supports full INCR burst reads for 32B I-Cache refills; returns SLVERR on writes.
module bootrom_axi4 #(
    parameter string INIT_HEX = ""
) (
    input  logic        clk,
    input  logic        rst_n,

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
    output logic        s_axi_rlast
);
    // 512 x 32-bit ROM (1 Gowin 18Kb pROM BSRAM!)
    logic [31:0] rom_mem [0:511] /* synthesis syn_ramstyle = "block_ram" */;

    generate
        if (INIT_HEX != "") begin : g_hex
            initial $readmemh(INIT_HEX, rom_mem);
        end else begin : g_nop
            initial begin
                for (int i = 0; i < 512; i++) rom_mem[i] = 32'h0000_0013;
            end
        end
    endgenerate

    // Read Burst FSM
    logic        rd_active;
    logic [8:0]  rd_word_addr;
    logic [7:0]  rd_beats_rem;
    logic [31:0] rom_q;

    logic [8:0]  next_raddr;
    assign s_axi_arready = !rd_active;
    assign next_raddr    = (!rd_active) ? s_axi_araddr[10:2] :
                           (s_axi_rready ? (rd_word_addr + 9'd1) : rd_word_addr);

    always_ff @(posedge clk) begin
        rom_q <= rom_mem[next_raddr];
    end

    assign s_axi_rvalid = rd_active;
    assign s_axi_rdata  = rom_q;
    assign s_axi_rresp  = 2'b00;
    assign s_axi_rlast  = (rd_beats_rem == 8'd0);

    // Write drain -> SLVERR
    logic [1:0] wr_st; // 0=idle, 1=drain_w, 2=bresp
    assign s_axi_awready = (wr_st == 2'd0);
    assign s_axi_wready  = (wr_st == 2'd1);
    assign s_axi_bvalid  = (wr_st == 2'd2);
    assign s_axi_bresp   = 2'b10; // SLVERR (read-only)

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rd_active    <= 1'b0;
            rd_word_addr <= 9'd0;
            rd_beats_rem <= 8'd0;
            wr_st        <= 2'd0;
        end else begin
            if (!rd_active) begin
                if (s_axi_arvalid) begin
                    rd_active    <= 1'b1;
                    rd_word_addr <= s_axi_araddr[10:2];
                    rd_beats_rem <= s_axi_arlen;
                end
            end else if (s_axi_rready) begin
                if (rd_beats_rem == 8'd0) begin
                    rd_active <= 1'b0;
                end else begin
                    rd_word_addr <= rd_word_addr + 9'd1;
                    rd_beats_rem <= rd_beats_rem - 8'd1;
                end
            end

            case (wr_st)
                2'd0: if (s_axi_awvalid) wr_st <= 2'd1;
                2'd1: if (s_axi_wvalid && s_axi_wlast) wr_st <= 2'd2;
                2'd2: if (s_axi_bready) wr_st <= 2'd0;
                default: wr_st <= 2'd0;
            endcase
        end
    end
endmodule
