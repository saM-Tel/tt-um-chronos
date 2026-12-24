`timescale 1ns/1ps
`default_nettype none

module pin_matrix (
    input  wire        clk,
    input  wire        rst_n,
    input  wire [7:0]  ui_in,
    input  wire [7:0]  uio_in,
    output wire [5:0]  uo_out_hi,
    output wire [7:0]  uio_out,
    output wire [7:0]  uio_oe,
    output wire        host_cs_n_s,
    output wire        host_sck_s,
    output wire        host_mosi_s,
    input  wire [7:0]  loopback_en,
    input  wire        time_wr_en,
    input  wire [15:0] time_wr_data,
    output reg  [15:0] time_now,
    output wire [15:0] pin_live,
    input  wire [63:0] lane_pin_map,
    input  wire [15:0] lane_pin_out,
    input  wire [15:0] lane_pin_oe,
    output wire [15:0] lane_pin_in
);

    reg [7:0] ui_in_s1, ui_in_s2;
    reg [7:0] uio_in_s1, uio_in_s2;
    reg [7:0] loopback_val;
    reg [2:0] uo_rb;

    // 2-stage rising-edge input synchronizers
    always @(posedge clk) begin
        if (!rst_n) begin
            ui_in_s1  <= 8'h01;
            ui_in_s2  <= 8'h01;
            uio_in_s1 <= 8'h00;
            uio_in_s2 <= 8'h00;
        end else begin
            ui_in_s1  <= ui_in;
            ui_in_s2  <= ui_in_s1;
            uio_in_s1 <= uio_in;
            uio_in_s2 <= uio_in_s1;
        end
    end

    assign host_cs_n_s = ui_in_s2[0];
    assign host_sck_s  = ui_in_s2[1];
    assign host_mosi_s = ui_in_s2[2];

    // Combinational wired-AND output resolution across all 16 lane slots
    reg [7:0] uio_oe_r;
    reg [7:0] uio_out_r;
    reg [5:0] uo_out_hi_r;

    integer k, s;
    reg       any_oe;
    reg       any_low;
    reg [3:0] idx;
    reg       oe_s;
    reg       val_s;

    always @* begin
        uio_oe_r    = 8'h00;
        uio_out_r   = 8'h00;
        uo_out_hi_r = 6'h00;

        for (k = 0; k < 8; k = k + 1) begin
            any_oe  = 1'b0;
            any_low = 1'b0;
            for (s = 0; s < 16; s = s + 1) begin
                idx   = lane_pin_map[s*4 +: 4];
                oe_s  = lane_pin_oe[s];
                val_s = lane_pin_out[s];
                if (oe_s && (idx == k[3:0])) begin
                    any_oe = 1'b1;
                    if (!val_s) begin
                        any_low = 1'b1;
                    end
                end
            end
            uio_oe_r[k]  = any_oe;
            uio_out_r[k] = any_oe ? ~any_low : 1'b0;
        end

        for (k = 8; k < 14; k = k + 1) begin
            any_oe  = 1'b0;
            any_low = 1'b0;
            for (s = 0; s < 16; s = s + 1) begin
                idx   = lane_pin_map[s*4 +: 4];
                oe_s  = lane_pin_oe[s];
                val_s = lane_pin_out[s];
                if (oe_s && (idx == k[3:0])) begin
                    any_oe = 1'b1;
                    if (!val_s) begin
                        any_low = 1'b1;
                    end
                end
            end
            uo_out_hi_r[k - 8] = any_oe ? ~any_low : 1'b0;
        end
    end

    assign uio_oe    = uio_oe_r;
    assign uio_out   = uio_out_r;
    assign uo_out_hi = uo_out_hi_r;

    // Loopback, dedicated output readback, and 16-bit global cycle counter
    always @(posedge clk) begin
        if (!rst_n) begin
            loopback_val <= 8'hFF;
            uo_rb        <= 3'b000;
            time_now     <= 16'h0000;
        end else begin
            loopback_val <= ~(uio_oe & ~uio_out);
            uo_rb        <= uo_out_hi[2:0];
            if (time_wr_en) begin
                time_now <= time_wr_data;
            end else begin
                time_now <= time_now + 16'd1;
            end
        end
    end

    // Resolved 16-bit logical input bus
    assign pin_live[7:0]   = (loopback_en & loopback_val) | (~loopback_en & uio_in_s2);
    assign pin_live[12:8]  = ui_in_s2[7:3];
    assign pin_live[15:13] = uo_rb[2:0];

    // 4-lane x 4-pin input muxing
    genvar g;
    generate
        for (g = 0; g < 16; g = g + 1) begin : gen_lane_in
            assign lane_pin_in[g] = pin_live[lane_pin_map[g*4 +: 4]];
        end
    endgenerate

endmodule

`default_nettype wire
