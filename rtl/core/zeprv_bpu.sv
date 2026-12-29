// ZEP-RV32 Packet-Aligned 128-Entry BTB + True 2-Bit Saturating BHT
// Maps cleanly to 2 Gowin SDPB BSRAMs (~35 LUT4 total, ZERO valid/BHT FF arrays!).
// - Indexed by word PC (fetch_pc[8:2]), partial tag fetch_pc[18:9] (10 bits).
// - Stores ending halfword selector (half_sel = end_pc[1]) for exact RV32C support.
// - True 2-bit saturating BHT with zero extra read port using 1-bit pred_strong carry!
module zeprv_bpu #(
    parameter bit ENABLE_BTB = 1'b1,
    parameter int ENTRIES    = 128
) (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        flush_all_i,

    // Synchronous Lookup (presented in IF in parallel with I-Cache BSRAM read)
    input  logic        lookup_en_i,
    input  logic [29:0] lookup_wpc_i,   // Packet PC (M1: pc[31:2], M2: {0, pc[31:3]})
    output logic        pred_valid_o,   // 1 = BTB hit & BHT predicts taken
    output logic        pred_strong_o,  // 1 = strongly taken (2'b11), 0 = weakly taken (2'b10)
    output logic [1:0]  pred_half_o,    // Ending halfword in packet (M1: {0, pc[1]}, M2: pc[2:1])
    output logic [31:1] pred_target_o,  // Predicted target[31:1]

    // Update from EX when branch/JAL/JALR resolves
    input  logic        upd_valid_i,
    input  logic [29:0] upd_wpc_i,      // Ending halfword's packet PC
    input  logic [1:0]  upd_half_i,     // Ending halfword's offset within packet
    input  logic        upd_taken_i,
    input  logic        upd_pred_taken_i,
    input  logic        upd_pred_strong_i,
    input  logic [31:1] upd_target_i
);
    localparam int IDX_W = $clog2(ENTRIES);
    localparam int TAG_W = 14; // {pc[31:28], pc[18:9]} -> 14b tag + 4b ctrl = 18b exact 1-BSRAM fit!

    generate
        if (!ENABLE_BTB) begin : g_no_bpu
            assign pred_valid_o  = 1'b0;
            assign pred_strong_o = 1'b0;
            assign pred_half_o   = 2'd0;
            assign pred_target_o = 31'd0;
        end else begin : g_bpu
            // 2 SDPB BSRAMs:
            //   btb_tag_mem: {valid(1), bht(2), half_hi(1), tag(10)} = 14 bits
            //   btb_tgt_mem: {half_lo(1), target[31:1](31)} = 32 bits
            (* ram_style = "block" *) logic [TAG_W+3:0] btb_tag_mem [0:ENTRIES-1];
            (* ram_style = "block" *) logic [31:0]      btb_tgt_mem [0:ENTRIES-1];

            logic             flushing;
            logic [IDX_W-1:0] flush_idx;

            logic [IDX_W-1:0] l_idx, u_idx;
            logic [TAG_W-1:0] l_tag, u_tag;
            assign l_idx = lookup_wpc_i[IDX_W-1:0];
            assign l_tag = {lookup_wpc_i[29:26], lookup_wpc_i[IDX_W+9:IDX_W]};
            assign u_idx = upd_wpc_i[IDX_W-1:0];
            assign u_tag = {upd_wpc_i[29:26], upd_wpc_i[IDX_W+9:IDX_W]};

            // Write control: flush sweep OR EX branch update
            logic             do_upd;
            logic [1:0]       new_bht;
            assign do_upd = !flushing && upd_valid_i && (upd_taken_i || upd_pred_taken_i);
            always_comb begin
                if (upd_taken_i)
                    new_bht = upd_pred_taken_i ? 2'b11 : 2'b10;
                else
                    new_bht = upd_pred_strong_i ? 2'b10 : 2'b01;
            end

            logic             tag_we, tgt_we;
            logic [IDX_W-1:0] w_idx;
            logic [TAG_W+3:0] tag_wdata;
            logic [31:0]      tgt_wdata;

            assign tag_we    = flushing || do_upd;
            assign tgt_we    = !flushing && upd_valid_i && upd_taken_i;
            assign w_idx     = flushing ? flush_idx : u_idx;
            assign tag_wdata = flushing ? '0 : {1'b1, new_bht, upd_half_i[1], u_tag};
            assign tgt_wdata = {upd_half_i[0], upd_target_i};

            logic [TAG_W+3:0] rd_tag_q;
            logic [31:0]      rd_tgt_q;
            logic [TAG_W-1:0] l_tag_r;
            logic             rd_en_r;

            always_ff @(posedge clk) begin
                if (tag_we) btb_tag_mem[w_idx] <= tag_wdata;
                if (tgt_we) btb_tgt_mem[w_idx] <= tgt_wdata;
                if (lookup_en_i) begin
                    rd_tag_q <= btb_tag_mem[l_idx];
                    rd_tgt_q <= btb_tgt_mem[l_idx];
                end
            end

            always_ff @(posedge clk or negedge rst_n) begin
                if (!rst_n) begin
                    flushing  <= 1'b1;
                    flush_idx <= '0;
                    l_tag_r   <= '0;
                    rd_en_r   <= 1'b0;
                end else begin
                    if (flush_all_i) begin
                        flushing  <= 1'b1;
                        flush_idx <= '0;
                    end else if (flushing) begin
                        if (flush_idx == IDX_W'(ENTRIES - 1))
                            flushing <= 1'b0;
                        else
                            flush_idx <= flush_idx + IDX_W'(1);
                    end

                    if (lookup_en_i) begin
                        l_tag_r <= l_tag;
                        rd_en_r <= !flushing;
                    end
                end
            end

            logic        hit_valid, hit_half_hi;
            logic [1:0]  hit_bht;
            logic [TAG_W-1:0] hit_tag;
            assign hit_valid     = rd_tag_q[TAG_W+3];
            assign hit_bht       = rd_tag_q[TAG_W+2:TAG_W+1];
            assign hit_half_hi   = rd_tag_q[TAG_W];
            assign hit_tag       = rd_tag_q[TAG_W-1:0];

            assign pred_valid_o  = rd_en_r && !flushing && hit_valid && hit_bht[1] && (hit_tag == l_tag_r);
            assign pred_strong_o = hit_bht[0];
            assign pred_half_o   = {hit_half_hi, rd_tgt_q[31]};
            assign pred_target_o = rd_tgt_q[30:0];
        end
    endgenerate
endmodule
