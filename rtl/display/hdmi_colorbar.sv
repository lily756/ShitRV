// CEA-861 640x480 @ 60 Hz HDMI Colorbar Generator (25.2 MHz pixel clock)
module hdmi_colorbar (
    input  logic       clk_pix,
    input  logic       rst_n,
    output logic       hsync,
    output logic       vsync,
    output logic       de,
    output logic [7:0] rgb_r,
    output logic [7:0] rgb_g,
    output logic [7:0] rgb_b,
    output logic       frame_tick
);
    // 640x480@60Hz: H = 640 + 16 + 96 + 48 = 800, V = 480 + 10 + 2 + 33 = 525
    localparam int H_ACTIVE = 640;
    localparam int H_FP     = 16;
    localparam int H_SYNC   = 96;
    localparam int H_TOTAL  = 800;

    localparam int V_ACTIVE = 480;
    localparam int V_FP     = 10;
    localparam int V_SYNC   = 2;
    localparam int V_TOTAL  = 525;

    logic [9:0] h_cnt;
    logic [9:0] v_cnt;
    logic [7:0] frame_cnt;

    always_ff @(posedge clk_pix or negedge rst_n) begin
        if (!rst_n) begin
            h_cnt      <= 10'd0;
            v_cnt      <= 10'd0;
            frame_cnt  <= 8'd0;
            frame_tick <= 1'b0;
        end else begin
            frame_tick <= 1'b0;
            if (h_cnt == H_TOTAL - 1) begin
                h_cnt <= 10'd0;
                if (v_cnt == V_TOTAL - 1) begin
                    v_cnt      <= 10'd0;
                    frame_cnt  <= frame_cnt + 8'd1;
                    frame_tick <= 1'b1;
                end else begin
                    v_cnt <= v_cnt + 10'd1;
                end
            end else begin
                h_cnt <= h_cnt + 10'd1;
            end
        end
    end

    // Negative polarity sync pulses per CEA-861 640x480
    assign hsync = ~((h_cnt >= (H_ACTIVE + H_FP)) && (h_cnt < (H_ACTIVE + H_FP + H_SYNC)));
    assign vsync = ~((v_cnt >= (V_ACTIVE + V_FP)) && (v_cnt < (V_ACTIVE + V_FP + V_SYNC)));
    assign de    = (h_cnt < H_ACTIVE) && (v_cnt < V_ACTIVE);

    // 8 SMPTE-style vertical colorbars + 16px white border + animated horizontal bar
    logic [2:0] bar_idx;
    always_comb begin
        if (h_cnt < 80)       bar_idx = 3'd0;
        else if (h_cnt < 160) bar_idx = 3'd1;
        else if (h_cnt < 240) bar_idx = 3'd2;
        else if (h_cnt < 320) bar_idx = 3'd3;
        else if (h_cnt < 400) bar_idx = 3'd4;
        else if (h_cnt < 480) bar_idx = 3'd5;
        else if (h_cnt < 560) bar_idx = 3'd6;
        else                  bar_idx = 3'd7;
    end

    logic is_border;
    logic is_anim_stripe;
    assign is_border      = (h_cnt < 8) || (h_cnt >= H_ACTIVE - 8) || (v_cnt < 8) || (v_cnt >= V_ACTIVE - 8);
    assign is_anim_stripe = (v_cnt >= {1'b0, frame_cnt, 1'b0}) && (v_cnt < ({1'b0, frame_cnt, 1'b0} + 10'd12));

    always_comb begin
        if (!de) begin
            {rgb_r, rgb_g, rgb_b} = 24'h000000;
        end else if (is_border) begin
            {rgb_r, rgb_g, rgb_b} = 24'hFFFFFF;
        end else if (is_anim_stripe) begin
            {rgb_r, rgb_g, rgb_b} = 24'h10F0A0;
        end else begin
            case (bar_idx)
                3'd0: {rgb_r, rgb_g, rgb_b} = 24'hEBEBEB; // White
                3'd1: {rgb_r, rgb_g, rgb_b} = 24'hEBEB10; // Yellow
                3'd2: {rgb_r, rgb_g, rgb_b} = 24'h10EBEB; // Cyan
                3'd3: {rgb_r, rgb_g, rgb_b} = 24'h10EB10; // Green
                3'd4: {rgb_r, rgb_g, rgb_b} = 24'hEB10EB; // Magenta
                3'd5: {rgb_r, rgb_g, rgb_b} = 24'hEB1010; // Red
                3'd6: {rgb_r, rgb_g, rgb_b} = 24'h1010EB; // Blue
                3'd7: {rgb_r, rgb_g, rgb_b} = 24'h181828; // Dark Navy
            endcase
        end
    end
endmodule
