`timescale 1ns/1ps
module diag_host9;
  reg clk = 0;
  reg [65:0] rows [0:101999];
  reg [65:0] row = 0;
  integer i, round = 0, cycle = 0;
  reg rst_n = 1;
  wire [7:0] ui_in = row[64:57];
  wire [7:0] uio_in = row[56:49];
  wire ena = row[48:48];
  wire [7:0] uo_out;
  wire [7:0] uo_out_want = row[47:40];
  wire [7:0] uio_out;
  wire [7:0] uio_oe;
  tt_um_chronos dut (.clk(clk), .rst_n(rst_n), .ui_in(ui_in), .uio_in(uio_in), .ena(ena), .uo_out(uo_out), .uio_out(uio_out), .uio_oe(uio_oe));
  always #5 clk = ~clk;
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
      #4;
      if (round == 1 && cycle >= 2715 && cycle <= 2732)
        $display("FAIL R9 cyc=%0d rawui=%h want=%h uo=%h miso=%b bc=%0d wi=%0d sck_s=%b sck_prev=%b cs_s=%b tx=%h next=%h cur=%0d reg=%0d wr=%b sync1=%h sync2=%h", cycle, ui_in, uo_out_want, uo_out, dut.u_host_if.miso_o, dut.u_host_if.bit_cnt, dut.u_host_if.word_idx, dut.host_sck_s, dut.u_host_if.sck_prev, dut.host_cs_n_s, dut.u_host_if.tx_shift, dut.u_host_if.next_tx_word, dut.u_host_if.cur_addr, dut.u_host_if.cmd_reg, dut.u_host_if.cmd_wr, dut.u_pin_matrix.ui_in_s1, dut.u_pin_matrix.ui_in_s2);
      if (round == 1 && cycle > 2732) begin
        $display("FAIL done");
        $finish;
      end
    end
    $display("FAIL end");
    $finish;
  end
endmodule
