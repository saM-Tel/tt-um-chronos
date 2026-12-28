`timescale 1ns/1ps
`default_nettype none

// Directed arbitration for model p25 PIN capture.
// Loads lane 0 IMEM: PIN read pin 0 mask 1 -> DL capture via CSRW CSR14,
// then SYS halt. Writes global LANE_RUN (region 0 addr 0 = 1). Applies a
// uio_in[0] 0->1 change K cycles after the CS-rise cycle of the LANE_RUN
// write, then reads CSR 14 back. Prints DL for each K in 0..8.
// Usage: vvp sim +K=3 (single run per simulation).
module pin_capture_tb;
    reg clk = 0;
    always #8.333 clk = ~clk;
    reg rst_n = 0;
    reg [7:0] ui_in = 8'h01;
    reg [7:0] uio_in = 8'h00;
    wire [7:0] uo_out, uio_out, uio_oe;

    tt_um_chronos dut (.ui_in(ui_in), .uo_out(uo_out), .uio_in(uio_in),
        .uio_out(uio_out), .uio_oe(uio_oe), .ena(1'b1), .clk(clk), .rst_n(rst_n));

    integer K;
    initial begin
        if (!$value$plusargs("K=%d", K)) K = 2;
    end

    // Drive one SPI bit: MOSI stable 2 cycles SCK low, 2 cycles SCK high.
    task spi_bit(input mosi);
        begin
            ui_in[2] = mosi; ui_in[1] = 0; repeat (2) @(posedge clk);
            ui_in[1] = 1; repeat (2) @(posedge clk);
        end
    endtask

    // One CS transaction: begin, clock words, end. host_if commits on CS rise.
    task spi_begin;
        begin
            ui_in[0] = 0; repeat (4) @(posedge clk);
        end
    endtask
    task spi_word(input [15:0] w);
        integer b;
        begin
            for (b = 15; b >= 0; b = b - 1) spi_bit(w[b]);
        end
    endtask
    task spi_end;
        begin
            ui_in[1] = 0; repeat (2) @(posedge clk);
            ui_in[0] = 1; repeat (2) @(posedge clk);
        end
    endtask

    // Clock one word while capturing MISO during the high half of each
    // bit (sampled just after the posedge that raises SCK).
    task spi_word_capture(input [15:0] w, output [15:0] got);
        integer b;
        begin
            for (b = 15; b >= 0; b = b - 1) begin
                ui_in[2] = w[b]; ui_in[1] = 0; repeat (2) @(posedge clk);
                ui_in[1] = 1; @(posedge clk); #1;
                got[b] = uo_out[0];
                repeat (1) @(posedge clk);
            end
            ui_in[1] = 0;
        end
    endtask

    // Read CSR 14 (lane 0, region 1 addr 14): cmd, turnaround, data.
    task spi_read_csr14(output [15:0] got);
        reg [15:0] junk;
        begin
            spi_begin;
            spi_word(16'h100E);
            spi_word(16'h0000);
            spi_word_capture(16'h0000, junk);
            spi_word_capture(16'h0000, got);
            spi_end;
            $display("  K=%0d first_capture=%h second_capture=%h", K, junk, got);
        end
    endtask

    always @(dut.u_host_if.lane_run) $display("t=%0t lane_run -> %b", $time, dut.u_host_if.lane_run);
    always @(dut.u_host_if.cmd_reg) $display("t=%0t cmd_reg -> %0d (bit_cnt=%0d word_idx=%0d)", $time, dut.u_host_if.cmd_reg, dut.u_host_if.bit_cnt, dut.u_host_if.word_idx);
    always @(posedge clk) if (dut.u_host_if.sck_rise && dut.u_host_if.bit_cnt == 15)
        $display("t=%0t WORD COMMIT word_idx=%0d rx_word=%h cmd_wr=%b cmd_reg=%0d addr=%h", $time, dut.u_host_if.word_idx, dut.u_host_if.rx_word, dut.u_host_if.cmd_wr, dut.u_host_if.cmd_reg, dut.u_host_if.cur_addr);

    reg [15:0] dl;
    integer cyc;
    initial begin
        repeat (4) @(posedge clk);
        rst_n = 1;
        // PIN read: i_pin(0,0,3,0b0001,0) = 0x3310
        // CSRW: i_csrw(0,0,14) = 0x68E0
        // SYS halt: i_sys(1) = 0xB400
        // IMEM lane 0 = region 4, start 0.
        spi_begin;
        spi_word(16'hC800); // cmd write region 4 addr 0 (is_write=1)
        spi_word(16'h3310);
        spi_word(16'h68E0);
        spi_word(16'hB400);
        spi_end;
        // Global LANE_RUN: region 0 addr 0, value 1. K counts posedges
        // BEFORE the commit posedge (last-bit sck_rise detection); K<0
        // means -K posedges after it. The change is applied inside the
        // last data bit so the lane's PIN read (commit+2/3) sees it.
        spi_begin;
        spi_word(16'h8000); // cmd write region 0 addr 0 (is_write=1)
        // Clock 15 bits of 0x0001 normally.
        begin : last_word
            integer b;
            for (b = 15; b >= 1; b = b - 1) spi_bit(0);
            // Last bit (bit 0 = 1).
            ui_in[2] = 1; ui_in[1] = 0; repeat (2) @(posedge clk);
            ui_in[1] = 1;
            if (K >= 2) begin
                uio_in = 8'h01; // before first posedge: s1 then, s2 at detection
                @(posedge clk); @(posedge clk);
            end else if (K == 1) begin
                @(posedge clk); @(posedge clk); uio_in = 8'h01;
            end else begin
                @(posedge clk); @(posedge clk); // detection posedge
                if (K == -1) uio_in = 8'h01;
                @(posedge clk);
                if (K == -2) uio_in = 8'h01;
            end
        end
        ui_in[1] = 0; repeat (2) @(posedge clk);
        ui_in[0] = 1; repeat (2) @(posedge clk);
        $display("after LANE_RUN: lane_run=%b halted=%b pc0=%h imem0=%h", dut.u_host_if.lane_run, dut.u_host_if.halted_inst, dut.g_lane[0].u_lane.pc_out, dut.g_lane[0].u_lane.imem_dout);
        // Wait for the lane to halt (allow 20 cycles), then read CSR 14 (DL).
        repeat (20) @(posedge clk);
        spi_read_csr14(dl);
        $display("K=%0d DL=%h", K, dl);
        // Validate the read path: global CHIP_ID (region 0 addr 0xA) = 0xC405.
        begin : id_read
            reg [15:16] dummy;
            reg [15:0] id1, id2;
            spi_begin;
            spi_word(16'h000A); // read region 0 addr 0xA
            spi_word(16'h0000);
            spi_word_capture(16'h0000, id1);
            spi_word_capture(16'h0000, id2);
            spi_end;
            $display("  K=%0d CHIP_ID captures: first=%h second=%h", K, id1, id2);
        end
        $finish;
    end
endmodule
`default_nettype wire
