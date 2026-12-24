`timescale 1ns/1ps
`default_nettype none

module stream_router (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        host_pkt_en,
    input  wire        host_pkt_we,
    input  wire [8:0]  host_pkt_addr,
    input  wire [15:0] host_pkt_wdata,
    output wire [15:0] host_pkt_rdata,
    input  wire [3:0]  lane_pkt_req,
    input  wire [3:0]  lane_pkt_we,
    input  wire [35:0] lane_pkt_addr,
    input  wire [63:0] lane_pkt_wdata,
    output wire [3:0]  lane_pkt_ack,
    output wire [15:0] lane_pkt_rdata,
    input  wire [7:0]  pipe_dst,
    input  wire [3:0]  pipe_rx_en,
    input  wire [3:0]  pipe_tx_en,
    input  wire [3:0]  lane_rx_empty,
    input  wire [63:0] lane_rx_head,
    input  wire [3:0]  lane_tx_full,
    input  wire [3:0]  lane_send_req,
    input  wire [7:0]  lane_send_dst,
    input  wire [63:0] lane_send_data,
    output wire [3:0]  lane_send_ack,
    output wire [3:0]  lane_rx_pipe_pop,
    output wire [3:0]  lane_tx_ext_push,
    output wire [63:0] lane_tx_ext_data,
    input  wire [3:0]  host_trig_force,
    input  wire [3:0]  lane_trig_req,
    input  wire [7:0]  lane_trig_dst,
    output wire [3:0]  lane_trig_set
);

    // -------------------------------------------------------------------------
    // Port B round-robin arbiter state
    // -------------------------------------------------------------------------
    reg [1:0] rr_ptr;
    reg       rd_pending;
    reg [1:0] rd_lane;

    reg        arb_grant;
    reg [1:0]  arb_lane;
    reg        b_men;
    reg        b_wen;
    reg        b_ren;
    reg [8:0]  b_addr;
    reg [15:0] b_din;
    reg [3:0]  lane_pkt_ack_r;

    integer i;
    reg [1:0] cand;
    reg       found;

    always @* begin
        arb_grant      = 1'b0;
        arb_lane       = 2'd0;
        b_men          = 1'b0;
        b_wen          = 1'b0;
        b_ren          = 1'b0;
        b_addr         = 9'd0;
        b_din          = 16'd0;
        lane_pkt_ack_r = 4'b0000;
        cand           = 2'd0;
        found          = 1'b0;

        if (rd_pending) begin
            lane_pkt_ack_r = 4'b0001 << rd_lane;
        end else if (lane_pkt_req != 4'b0000) begin
            for (i = 0; i < 4; i = i + 1) begin
                cand = rr_ptr + i[1:0];
                if (!found && lane_pkt_req[cand]) begin
                    found     = 1'b1;
                    arb_grant = 1'b1;
                    arb_lane  = cand;
                end
            end

            if (arb_grant) begin
                b_men  = 1'b1;
                b_addr = lane_pkt_addr[arb_lane*9 +: 9];
                b_din  = lane_pkt_wdata[arb_lane*16 +: 16];
                b_wen  = lane_pkt_we[arb_lane];
                b_ren  = ~lane_pkt_we[arb_lane];
                if (lane_pkt_we[arb_lane]) begin
                    lane_pkt_ack_r = 4'b0001 << arb_lane;
                end
            end
        end
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            rr_ptr     <= 2'd0;
            rd_pending <= 1'b0;
            rd_lane    <= 2'd0;
        end else begin
            if (rd_pending) begin
                rd_pending <= 1'b0;
            end else if (arb_grant) begin
                rr_ptr <= arb_lane + 2'd1;
                if (!lane_pkt_we[arb_lane]) begin
                    rd_pending <= 1'b1;
                    rd_lane    <= arb_lane;
                end
            end
        end
    end

    assign lane_pkt_ack = lane_pkt_ack_r;

    // -------------------------------------------------------------------------
    // Shared 512x16 dual-port SRAM macro
    // -------------------------------------------------------------------------
    wire [15:0] b_dout;

    RM_IHPSG13_2P_512x16_c2_bm_bist u_pkt_sram (
        .A_DIN       (host_pkt_wdata),
        .A_BIST_DIN  (16'd0),
        .A_BM        (16'hFFFF),
        .A_BIST_BM   (16'd0),
        .A_DOUT      (host_pkt_rdata),
        .B_DIN       (b_din),
        .B_BIST_DIN  (16'd0),
        .B_BM        (16'hFFFF),
        .B_BIST_BM   (16'd0),
        .B_DOUT      (b_dout),
        .A_ADDR      (host_pkt_addr),
        .A_BIST_ADDR (9'd0),
        .B_ADDR      (b_addr),
        .B_BIST_ADDR (9'd0),
        .A_CLK       (clk),
        .A_REN       (~host_pkt_we),
        .A_WEN       (host_pkt_we),
        .A_MEN       (host_pkt_en),
        .A_DLY       (1'b1),
        .B_CLK       (clk),
        .B_REN       (b_ren),
        .B_WEN       (b_wen),
        .B_MEN       (b_men),
        .B_DLY       (1'b1),
        .A_BIST_EN   (1'b0),
        .A_BIST_CLK  (1'b0),
        .A_BIST_REN  (1'b0),
        .A_BIST_WEN  (1'b0),
        .A_BIST_MEN  (1'b0),
        .B_BIST_EN   (1'b0),
        .B_BIST_CLK  (1'b0),
        .B_BIST_REN  (1'b0),
        .B_BIST_WEN  (1'b0),
        .B_BIST_MEN  (1'b0)
    );

    assign lane_pkt_rdata = b_dout;

    // -------------------------------------------------------------------------
    // Combinational inter-lane streaming (explicit SEND then background pipe)
    // -------------------------------------------------------------------------
    reg [3:0]  lane_send_ack_r;
    reg [3:0]  lane_rx_pipe_pop_r;
    reg [3:0]  lane_tx_ext_push_r;
    reg [63:0] lane_tx_ext_data_r;
    reg [3:0]  dst_claimed;
    reg [1:0]  d_idx;
    integer    src;

    always @* begin
        lane_send_ack_r    = 4'b0000;
        lane_rx_pipe_pop_r = 4'b0000;
        lane_tx_ext_push_r = 4'b0000;
        lane_tx_ext_data_r = 64'd0;
        dst_claimed        = 4'b0000;
        d_idx              = 2'd0;

        // Explicit SEND requests first (src = 0..3)
        for (src = 0; src < 4; src = src + 1) begin
            d_idx = lane_send_dst[src*2 +: 2];
            if (lane_send_req[src] && !lane_tx_full[d_idx] && !dst_claimed[d_idx]) begin
                dst_claimed[d_idx]                = 1'b1;
                lane_send_ack_r[src]              = 1'b1;
                lane_tx_ext_push_r[d_idx]         = 1'b1;
                lane_tx_ext_data_r[d_idx*16 +: 16] = lane_send_data[src*16 +: 16];
            end
        end

        // Background hardware FIFO pipes next (src = 0..3)
        for (src = 0; src < 4; src = src + 1) begin
            d_idx = pipe_dst[src*2 +: 2];
            if (pipe_rx_en[src] && !lane_rx_empty[src] &&
                pipe_tx_en[d_idx] && !lane_tx_full[d_idx] && !dst_claimed[d_idx]) begin
                dst_claimed[d_idx]                = 1'b1;
                lane_rx_pipe_pop_r[src]           = 1'b1;
                lane_tx_ext_push_r[d_idx]         = 1'b1;
                lane_tx_ext_data_r[d_idx*16 +: 16] = lane_rx_head[src*16 +: 16];
            end
        end
    end

    assign lane_send_ack    = lane_send_ack_r;
    assign lane_rx_pipe_pop = lane_rx_pipe_pop_r;
    assign lane_tx_ext_push = lane_tx_ext_push_r;
    assign lane_tx_ext_data = lane_tx_ext_data_r;

    // -------------------------------------------------------------------------
    // Combinational trigger distribution
    // -------------------------------------------------------------------------
    reg [3:0] lane_trig_set_r;
    integer   d;
    integer   s;

    always @* begin
        lane_trig_set_r = host_trig_force;
        for (s = 0; s < 4; s = s + 1) begin
            if (lane_trig_req[s]) begin
                for (d = 0; d < 4; d = d + 1) begin
                    if (lane_trig_dst[s*2 +: 2] == d[1:0]) begin
                        lane_trig_set_r[d] = 1'b1;
                    end
                end
            end
        end
    end

    assign lane_trig_set = lane_trig_set_r;

endmodule

`default_nettype wire
