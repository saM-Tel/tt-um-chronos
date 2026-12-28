`timescale 1ns/1ps
`default_nettype none
module host9_tb;
  reg clk = 0;
  reg [65:0] rows [0:101999];
  reg [65:0] row = 0;
  integer i, cycle = 0;
  reg rst_n = 1;
  wire [7:0] ui_in = row[64:57];
  wire [7:0] uio_in = row[56:49];
  wire ena = row[48:48];
  wire [7:0] uo_out, uio_out, uio_oe;
  tt_um_chronos dut (.clk(clk), .rst_n(rst_n), .ui_in(ui_in), .uio_in(uio_in), .ena(ena),
                     .uo_out(uo_out), .uio_out(uio_out), .uio_oe(uio_oe));
  always #5 clk = ~clk;
  initial begin
    $readmemh("drive.hex", rows);
    for (i = 0; i < 102000; i = i + 1) begin
      if (rows[i][65]) begin
        cycle = 0; rst_n = 1; #1 rst_n = 0; row = rows[i];
        repeat (3) @(negedge clk); rst_n = 1;
      end else begin
        @(negedge clk); cycle = cycle + 1;
      end
      row = rows[i];
      #4;
      if (cycle >= 1436 && cycle <= 1448)
        $display("cyc=%0d ui=%h uio=%h uo=%h pcs=%0d,%0d,%0d,%0d pinout=%h,%h,%h,%h run=%b",
          cycle, ui_in, uio_in, uo_out,
          dut.g_lane[0].u_lane.pc_out, dut.g_lane[1].u_lane.pc_out,
          dut.g_lane[2].u_lane.pc_out, dut.g_lane[3].u_lane.pc_out,
          dut.g_lane[0].u_lane.pin_out, dut.g_lane[1].u_lane.pin_out,
          dut.g_lane[2].u_lane.pin_out, dut.g_lane[3].u_lane.pin_out,
          dut.u_host_if.lane_run);
    end
    $finish;
  end
endmodule
`default_nettype wire
