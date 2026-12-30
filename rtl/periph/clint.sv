// ZEP-RV32 Standard RISC-V CLINT on AMBA APB3 (0x0200_0000) — GW1NR-9C Hard ALU54D (~35 LUT4!)
// Offloads 40-bit monotonic mtime accumulator + 40-bit mtime>=mtimecmp comparator to 2x ALU54D DSPs (-79 ALU!)
module clint #(
    parameter int TICK_DIV = 36
) (
    input  logic        clk,
    input  logic        rst_n,

    input  logic        psel,
    input  logic        penable,
    input  logic        pwrite,
    input  logic [31:0] paddr,
    input  logic [31:0] pwdata,
    input  logic [3:0]  pstrb,
    output logic [31:0] prdata,
    output logic        pready,
    output logic        pslverr,

    output logic [63:0] mtime_o,
    output logic        irq_m_soft_o,
    output logic        irq_m_timer_o
);
    logic        msip;
    logic [39:0] mtime;
    logic [39:0] mtimecmp;
    logic [5:0]  div_cnt;

    wire wr_en     = psel && penable && pwrite;
    wire tick_fire = (div_cnt == 6'(TICK_DIV - 1));

    // Hard ALU54D #1: 40-bit monotonic 1 MHz timebase counter (0 CFU ALUs!)
    gw_alu54_acc #(.W(40)) u_mtime_acc (
        .clk      (clk),
        .rst_n    (rst_n),
        .load_en  (1'b0),
        .load_val (40'd0),
        .inc_en   (tick_fire),
        .q        (mtime)
    );

    // Hard ALU54D #2: Registered 41-bit unsigned compare (mtime - mtimecmp >= 0 -> !diff[40])
    logic [40:0] cmp_diff_r;
    gw_alu54_addsub #(.W(41), .IS_SUB(1'b1), .OUT_REG(1'b1)) u_mtime_cmp (
        .clk   (clk),
        .rst_n (rst_n),
        .ce    (1'b1),
        .a     ({1'b0, mtime}),
        .b     ({1'b0, mtimecmp}),
        .y     (cmp_diff_r)
    );

    // Gate timer IRQ off on cycle 0 after reset (while cmp_diff_r initializes to 0)
    logic cmp_valid_r;
    assign pready        = 1'b1;
    assign pslverr       = 1'b0;
    assign mtime_o       = {24'd0, mtime};
    assign irq_m_soft_o  = msip;
    assign irq_m_timer_o = cmp_valid_r && !cmp_diff_r[40];

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            msip        <= 1'b0;
            mtimecmp    <= 40'hFF_FFFF_FFFF;
            div_cnt     <= 6'd0;
            cmp_valid_r <= 1'b0;
        end else begin
            cmp_valid_r <= 1'b1;
            div_cnt     <= tick_fire ? 6'd0 : (div_cnt + 6'd1);

            if (wr_en) begin
                if      (!paddr[15] && !paddr[14])              msip            <= pwdata[0];
                else if (!paddr[15] &&  paddr[14] && !paddr[2]) mtimecmp[31:0]  <= pwdata;
                else if (!paddr[15] &&  paddr[14] &&  paddr[2]) mtimecmp[39:32] <= pwdata[7:0];
            end
        end
    end

    always_comb begin
        if      (!paddr[15] && !paddr[14])              prdata = {31'd0, msip};
        else if (!paddr[15] &&  paddr[14] && !paddr[2]) prdata = mtimecmp[31:0];
        else if (!paddr[15] &&  paddr[14] &&  paddr[2]) prdata = {24'd0, mtimecmp[39:32]};
        else if ( paddr[15] && !paddr[2])               prdata = mtime[31:0];
        else                                            prdata = {24'd0, mtime[39:32]};
    end
endmodule
