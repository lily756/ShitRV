// ZEP-RV32 Packet-Aligned 128-Entry BTB + True 2-Bit Saturating BHT
// Ultra-Compact 1-BSRAM Design (ONE 128x36-bit SDPX9B BSRAM, ~30 LUT4, 0 DFF arrays!):
// - Indexed by word PC (fetch_pc[8:2]), 9-bit tag {pc[31:30], pc[15:9]}.
// - Stores 23-bit intra-16MB target[23:1] (reuses lookup pc[31:24]; skips cross-16MB jumps).
//   Covers 100% of 4 MB Flash XIP (0x2000_0000), 8 MB RAM (0x8000_0000), and Sv32 text segments!
// - Stores ending halfword selector (half = end_pc[1]) for exact RV32C support.
module zeprv_bpu #(
    parameter bit ENABLE_BTB = 1'b1,
    parameter int ENTRIES    = 128
) (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        flush_all_i,

    // Synchronous Lookup (presented in IF in parallel with I-Cache BSRAM read)
    input  logic        lookup_en_i,
    input  logic [29:0] lookup_wpc_i,   // Packet PC (M1: pc[31:2])
    output logic        pred_valid_o,   // 1 = BTB hit & BHT predicts taken
    output logic        pred_strong_o,  // 1 = strongly taken (2'b11), 0 = weakly taken (2'b10)
    output logic [1:0]  pred_half_o,    // Ending halfword in packet (M1: {0, pc[1]})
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
    localparam int IDX_W = $clog2(ENTRIES); // 7
    localparam int TAG_W = 9;               // {pc[31:30], pc[15:9]}

    generate
        if (!ENABLE_BTB) begin : g_no_bpu
            assign pred_valid_o  = 1'b0;
            assign pred_strong_o = 1'b0;
            assign pred_half_o   = 2'd0;
            assign pred_target_o = 31'd0;
        end else begin : g_bpu
            // ONE 128x36-bit SDPX9B BSRAM:
            //   [35]=valid, [34:33]=bht, [32]=half, [31:23]=tag(9), [22:0]=target[23:1]
            logic [35:0] btb_mem [0:ENTRIES-1] /* synthesis syn_ramstyle = "block_ram" */;

            logic             flushing;
            logic [IDX_W-1:0] flush_idx;

            wire [IDX_W-1:0]  l_idx = lookup_wpc_i[IDX_W-1:0];
            wire [TAG_W-1:0]  l_tag = {lookup_wpc_i[29:28], lookup_wpc_i[IDX_W+6:IDX_W]};
            wire [7:0]        l_seg = lookup_wpc_i[29:22]; // pc[31:24]

            wire [IDX_W-1:0]  u_idx = upd_wpc_i[IDX_W-1:0];
            wire [TAG_W-1:0]  u_tag = {upd_wpc_i[29:28], upd_wpc_i[IDX_W+6:IDX_W]};
            wire              u_same_seg = (upd_target_i[31:24] == upd_wpc_i[29:22]);

            // Registered 1-cycle BTB write pipeline (pure FF inputs into SDPX9B -> severs u_rf->ALU->BTB path!)
            wire              do_upd_taken = !flushing && upd_valid_i &&  upd_taken_i && u_same_seg;
            wire              do_upd_nt    = !flushing && upd_valid_i && !upd_taken_i && upd_pred_taken_i;
            wire              btb_we_nxt   = flushing || do_upd_taken || do_upd_nt;
            wire [IDX_W-1:0]  w_idx_nxt    = flushing ? flush_idx : u_idx;

            logic [1:0]       new_bht;
            always_comb begin
                if (upd_taken_i)
                    new_bht = upd_pred_taken_i ? 2'b11 : 2'b10;
                else
                    new_bht = (upd_pred_strong_i && u_same_seg) ? 2'b10 : 2'b01;
            end

            wire              w_valid_nxt  = !flushing && (do_upd_taken || (do_upd_nt && u_same_seg));
            wire [35:0]       w_data_nxt   = flushing ? 36'd0 :
                                             {w_valid_nxt, new_bht, upd_half_i[0], u_tag, upd_target_i[23:1]};

            logic             btb_we_r;
            logic [IDX_W-1:0] w_idx_r;
            logic [35:0]      w_data_r;

            logic [35:0]      rd_q;
            logic [TAG_W-1:0] l_tag_r;
            logic [7:0]       l_seg_r;
            logic             rd_en_r;

            always_ff @(posedge clk) begin
                if (btb_we_r)    btb_mem[w_idx_r] <= w_data_r;
                if (lookup_en_i) rd_q             <= btb_mem[l_idx];
            end

            always_ff @(posedge clk or negedge rst_n) begin
                if (!rst_n) begin
                    flushing  <= 1'b1;
                    flush_idx <= '0;
                    btb_we_r  <= 1'b0;
                    w_idx_r   <= '0;
                    w_data_r  <= 36'd0;
                    l_tag_r   <= '0;
                    l_seg_r   <= '0;
                    rd_en_r   <= 1'b0;
                end else begin
                    btb_we_r <= btb_we_nxt;
                    w_idx_r  <= w_idx_nxt;
                    w_data_r <= w_data_nxt;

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
                        l_seg_r <= l_seg;
                        rd_en_r <= !flushing;
                    end
                end
            end

            wire             hit_valid = rd_q[35];
            wire [1:0]       hit_bht   = rd_q[34:33];
            wire             hit_half  = rd_q[32];
            wire [TAG_W-1:0] hit_tag   = rd_q[31:23];
            wire [22:0]      hit_tgt   = rd_q[22:0];

            assign pred_valid_o  = rd_en_r && !flushing && hit_valid && hit_bht[1] && (hit_tag == l_tag_r);
            assign pred_strong_o = hit_bht[0];
            assign pred_half_o   = {1'b0, hit_half};
            assign pred_target_o = {l_seg_r, hit_tgt};
        end
    endgenerate
endmodule
