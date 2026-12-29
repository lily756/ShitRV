// ZEP-RV32 Compact Branch Prediction Unit (BTB + 2-bit BHT)
// Maps cleanly to 1 Gowin BSRAM (128 entries) when ENABLE_BTB=1.
module zeprv_bpu #(
    parameter bit ENABLE_BTB = 1'b1,
    parameter int ENTRIES    = 64
) (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        flush_all_i,

    // Lookup (combinational address presented in IF, registered result aligns with I-Cache)
    input  logic [31:0] lookup_pc_i,
    output logic        pred_taken_o,
    output logic [31:0] pred_target_o,

    // Update from EX when branch/jump resolves
    input  logic        upd_valid_i,
    input  logic [31:0] upd_pc_i,
    input  logic        upd_taken_i,
    input  logic [31:0] upd_target_i
);
    localparam int IDX_W = $clog2(ENTRIES);
    localparam int TAG_W = 12; // Partial PC tag [IDX_W+TAG_W : IDX_W+1] (compact & high hit rate)

    generate
        if (!ENABLE_BTB) begin : g_no_bpu
            assign pred_taken_o  = 1'b0;
            assign pred_target_o = 32'd0;
        end else begin : g_bpu
            // Entry: {valid(1), bht(2), tag(TAG_W), target[31:1](31)} = 46 bits -> compact BSRAM/SSRAM
            logic [ENTRIES-1:0]       valid_arr;
            logic [1:0]               bht_arr [0:ENTRIES-1];
            logic [TAG_W+30:0]        btb_mem [0:ENTRIES-1];

            logic [IDX_W-1:0] l_idx, u_idx;
            logic [TAG_W-1:0] l_tag, u_tag;
            assign l_idx = lookup_pc_i[IDX_W:1];
            assign l_tag = lookup_pc_i[IDX_W+TAG_W:IDX_W+1];
            assign u_idx = upd_pc_i[IDX_W:1];
            assign u_tag = upd_pc_i[IDX_W+TAG_W:IDX_W+1];

            logic [TAG_W+30:0] rd_entry;
            logic              rd_valid;
            logic [1:0]        rd_bht;
            logic [TAG_W-1:0]  l_tag_r;

            always_ff @(posedge clk or negedge rst_n) begin
                if (!rst_n) begin
                    valid_arr <= '0;
                    rd_valid  <= 1'b0;
                    rd_bht    <= 2'b01;
                    rd_entry  <= '0;
                    l_tag_r   <= '0;
                end else begin
                    // Synchronous read
                    rd_entry <= btb_mem[l_idx];
                    rd_valid <= valid_arr[l_idx];
                    rd_bht   <= bht_arr[l_idx];
                    l_tag_r  <= l_tag;

                    if (flush_all_i) begin
                        valid_arr <= '0;
                    end else if (upd_valid_i) begin
                        if (upd_taken_i) begin
                            valid_arr[u_idx] <= 1'b1;
                            btb_mem[u_idx]   <= {u_tag, upd_target_i[31:1]};
                            if (!valid_arr[u_idx] || (btb_mem[u_idx][TAG_W+30:31] != u_tag))
                                bht_arr[u_idx] <= 2'b10; // Weakly taken on new allocation
                            else if (bht_arr[u_idx] != 2'b11)
                                bht_arr[u_idx] <= bht_arr[u_idx] + 2'b01;
                        end else if (valid_arr[u_idx] && (btb_mem[u_idx][TAG_W+30:31] == u_tag)) begin
                            if (bht_arr[u_idx] != 2'b00)
                                bht_arr[u_idx] <= bht_arr[u_idx] - 2'b01;
                        end
                    end
                end
            end

            assign pred_taken_o  = rd_valid && (rd_entry[TAG_W+30:31] == l_tag_r) && rd_bht[1];
            assign pred_target_o = {rd_entry[30:0], 1'b0};
        end
    endgenerate
endmodule
