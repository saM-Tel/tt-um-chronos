`timescale 1ns/1ps
module diag_same;
  reg clk = 0;
  reg [65:0] rows [0:101999];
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
  reg [4:0] prev_bc = 0;
  always @(posedge clk) begin
    if (dut.g_lane[2].u_lane.u_phy.rx_bit_cnt !== prev_bc && $time > 67000 && dut.g_lane[2].u_lane.u_phy.sync_hit) begin
      $display("FAIL BC %0d ns bc=%0d cnt=%0d ph=%0d mw=%h se0=%b", $time, dut.g_lane[2].u_lane.u_phy.rx_bit_cnt, dut.g_lane[2].u_lane.u_phy.rx_cnt, dut.g_lane[2].u_lane.u_phy.rx_phase, dut.g_lane[2].u_lane.u_phy.match_win, dut.g_lane[2].u_lane.u_phy.se0_det);
      prev_bc = dut.g_lane[2].u_lane.u_phy.rx_bit_cnt;
    end
  end
  initial begin
    $readmemh("drive.hex", rows);
    for (i = 0; i < 102000; i = i + 1) begin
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
        if (bad <= 8) $display("FAIL %0d ns round %0d, cycle %0d: uo_out is %h, and the model says %h L2 pc=%0d rxcnt=%0d matchwin=%h sync=%b pinout=%h pinoe=%h pinmap=%h", $time, round, cycle, uo_out, uo_out_want, dut.g_lane[2].u_lane.u_core.pc_out, dut.g_lane[2].u_lane.u_phy.rx_count, dut.g_lane[2].u_lane.u_phy.match_win, dut.g_lane[2].u_lane.u_phy.sync_hit, dut.g_lane[2].u_lane.u_core.gpio_out, dut.g_lane[2].u_lane.u_core.gpio_oe, dut.g_lane[2].u_lane.u_core.pin_map);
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
      if (bad > was && bad <= 8) $display("  DUMP L2 pc=%0d rxcnt=%0d matchwin=%h sync=%b pinout=%h pinoe=%h pinmap=%h", dut.g_lane[2].u_lane.u_core.pc_out, dut.g_lane[2].u_lane.u_phy.rx_count, dut.g_lane[2].u_lane.u_phy.match_win, dut.g_lane[2].u_lane.u_phy.sync_hit, dut.g_lane[2].u_lane.u_core.gpio_out, dut.g_lane[2].u_lane.u_core.gpio_oe, dut.g_lane[2].u_lane.u_core.pin_map);
      if (bad > 1) begin
        $display("FAIL and more, so the rest is not tried");
        $finish;
      end
    end
    if (bad == 0) $display("PASS the design does what the model does, for %0d rounds of random inputs", round);
    $finish;
  end
endmodule
