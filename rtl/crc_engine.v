`timescale 1ns/1ps
`default_nettype none

module crc_engine (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        soft_rst,
    input  wire        crc_dir,
    input  wire [4:0]  crc_width,
    input  wire        step_en,
    input  wire        step_bit,
    input  wire        wr_poly_lo,
    input  wire        wr_poly_hi,
    input  wire        wr_state_lo,
    input  wire        wr_state_hi,
    input  wire [15:0] wdata,
    output reg  [31:0] poly,
    output reg  [31:0] state
);

    wire        fb_lsb;
    wire        fb_msb;
    wire [31:0] msb_mask;
    wire [31:0] next_state_lsb;
    wire [31:0] next_state_msb;

    assign fb_lsb         = state[0] ^ step_bit;
    assign fb_msb         = state[crc_width] ^ step_bit;
    assign msb_mask       = 32'hFFFF_FFFF >> (5'd31 - crc_width);
    assign next_state_lsb = {1'b0, state[31:1]} ^ (fb_lsb ? poly : 32'd0);
    assign next_state_msb = ({state[30:0], 1'b0} ^ (fb_msb ? poly : 32'd0)) & msb_mask;

    always @(posedge clk) begin
        if (!rst_n || soft_rst) begin
            poly  <= 32'd0;
            state <= 32'd0;
        end else begin
            if (wr_poly_lo) begin
                poly[15:0] <= wdata;
            end
            if (wr_poly_hi) begin
                poly[31:16] <= wdata;
            end

            if (wr_state_lo || wr_state_hi) begin
                if (wr_state_lo) begin
                    state[15:0] <= wdata;
                end
                if (wr_state_hi) begin
                    state[31:16] <= wdata;
                end
            end else if (step_en) begin
                state <= crc_dir ? next_state_lsb : next_state_msb;
            end
        end
    end

endmodule

`default_nettype wire
