`timescale 1ns/1ps
// Written by chip: gives tt_um_chronos the inputs that sw/model.py was given, and compares.
module tt_um_chronos_same;
  reg clk = 0;
  reg [65:0] rows [0:113999];
  reg [65:0] row = 0;
  integer i, round = 0, cycle = 0, bad = 0, was = 0;
  reg rst_n = 1;
  wire [7:0] ui_in = row[64:57];
  wire [7:0] uio_in = row[56:49];
  wire ena = row[48:48];
  wire [7:0] uo_out;
  wire [7:0] uo_out_want = row[47:40];
  wire [7:0] uo_out_care = row[39:32];
  wire [7:0] uio_out;
  wire [7:0] uio_out_want = row[31:24];
  wire [7:0] uio_out_care = row[23:16];
  wire [7:0] uio_oe;
  wire [7:0] uio_oe_want = row[15:8];
  wire [7:0] uio_oe_care = row[7:0];
  tt_um_chronos dut (.clk(clk), .rst_n(rst_n), .ui_in(ui_in), .uio_in(uio_in), .ena(ena), .uo_out(uo_out), .uio_out(uio_out), .uio_oe(uio_oe));
  always #5 clk = ~clk;
  initial begin
    $readmemh("drive.hex", rows);
    for (i = 0; i < 114000; i = i + 1) begin
      if (rows[i][65]) begin
        round = round + 1;
        cycle = 0;
        rst_n = 1;
        #1 rst_n = 0;
        row = rows[i];
        repeat (3) @(negedge clk);
        rst_n = 1;
      end else begin
        @(negedge clk);
        cycle = cycle + 1;
      end
      row = rows[i];
      was = bad;
      #4;
      if ((uo_out & uo_out_care) !== (uo_out_want & uo_out_care)) begin
        bad = bad + 1;
        if (bad <= 8) $display("FAIL %0d ns round %0d, cycle %0d: uo_out is %h, and the model says %h", $time, round, cycle, uo_out, uo_out_want);
      end
      if ((uio_out & uio_out_care) !== (uio_out_want & uio_out_care)) begin
        bad = bad + 1;
        if (bad <= 8) $display("FAIL %0d ns round %0d, cycle %0d: uio_out is %h, and the model says %h", $time, round, cycle, uio_out, uio_out_want);
      end
      if ((uio_oe & uio_oe_care) !== (uio_oe_want & uio_oe_care)) begin
        bad = bad + 1;
        if (bad <= 8) $display("FAIL %0d ns round %0d, cycle %0d: uio_oe is %h, and the model says %h", $time, round, cycle, uio_oe, uio_oe_want);
      end
      if (bad > was && bad <= 8) $display("  with ui_in=%h uio_in=%h ena=%h", ui_in, uio_in, ena);
      if (bad > 8) begin
        $display("FAIL and more, so the rest is not tried");
        $finish;
      end
    end
    if (bad == 0) $display("PASS the design does what the model does, for %0d rounds of random inputs", round);
    $finish;
  end
endmodule
