`timescale 1ns/1ps

module crc_engine_tb;
    reg         clk;
    reg         rst_n;
    reg         soft_rst;
    reg         crc_dir;
    reg  [4:0]  crc_width;
    reg         step_en;
    reg         step_bit;
    reg         wr_poly_lo;
    reg         wr_poly_hi;
    reg         wr_state_lo;
    reg         wr_state_hi;
    reg  [15:0] wdata;
    wire [31:0] poly;
    wire [31:0] state;

    crc_engine dut (
        .clk         (clk),
        .rst_n       (rst_n),
        .soft_rst    (soft_rst),
        .crc_dir     (crc_dir),
        .crc_width   (crc_width),
        .step_en     (step_en),
        .step_bit    (step_bit),
        .wr_poly_lo  (wr_poly_lo),
        .wr_poly_hi  (wr_poly_hi),
        .wr_state_lo (wr_state_lo),
        .wr_state_hi (wr_state_hi),
        .wdata       (wdata),
        .poly        (poly),
        .state       (state)
    );

    reg [31:0] ref_poly;
    reg [31:0] ref_state;
    reg        err_flag;
    integer    i, j;
    integer    seed;
    reg [7:0]  msg [0:8];
    reg [31:0] fcs;
    reg [31:0] fb_ref;
    reg [31:0] mask_ref;
    reg [10:0] usb5_data;
    reg [4:0]  usb5_crc;
    reg [15:0] usb16_crc;
    reg [15:0] rand_wdata;
    reg        rand_bit;

    initial clk = 1'b0;
    always #5 clk = ~clk;

    // Watchdog timeout
    initial begin
        #200000;
        $display("FAIL %0d ns watchdog timeout", $time);
        $finish;
    end

    task clear_inputs;
        begin
            soft_rst    = 1'b0;
            crc_dir     = 1'b0;
            crc_width   = 5'd31;
            step_en     = 1'b0;
            step_bit    = 1'b0;
            wr_poly_lo  = 1'b0;
            wr_poly_hi  = 1'b0;
            wr_state_lo = 1'b0;
            wr_state_hi = 1'b0;
            wdata       = 16'd0;
        end
    endtask

    task apply_cycle;
        begin
            @(negedge clk);
            #4;
        end
    endtask

    task write_poly;
        input [31:0] val;
        begin
            @(negedge clk);
            clear_inputs;
            wr_poly_lo = 1'b1;
            wdata      = val[15:0];
            @(negedge clk);
            wr_poly_lo = 1'b0;
            wr_poly_hi = 1'b1;
            wdata      = val[31:16];
            @(negedge clk);
            wr_poly_hi = 1'b0;
            wdata      = 16'd0;
        end
    endtask

    task write_state;
        input [31:0] val;
        begin
            @(negedge clk);
            clear_inputs;
            wr_state_lo = 1'b1;
            wdata       = val[15:0];
            @(negedge clk);
            wr_state_lo = 1'b0;
            wr_state_hi = 1'b1;
            wdata       = val[31:16];
            @(negedge clk);
            wr_state_hi = 1'b0;
            wdata       = 16'd0;
        end
    endtask

    task do_step;
        input       dir;
        input [4:0] width;
        input       bit_in;
        begin
            @(negedge clk);
            clear_inputs;
            crc_dir   = dir;
            crc_width = width;
            step_en   = 1'b1;
            step_bit  = bit_in;
        end
    endtask

    task ref_step;
        input       dir;
        input [4:0] width;
        input       bit_in;
        input [31:0] p_in;
        input [31:0] s_in;
        output [31:0] s_out;
        begin
            if (dir) begin
                fb_ref = s_in[0] ^ bit_in;
                s_out  = {1'b0, s_in[31:1]} ^ (fb_ref[0] ? p_in : 32'd0);
            end else begin
                fb_ref   = s_in[width] ^ bit_in;
                mask_ref = 32'hFFFF_FFFF >> (5'd31 - width);
                s_out    = ({s_in[30:0], 1'b0} ^ (fb_ref[0] ? p_in : 32'd0)) & mask_ref;
            end
        end
    endtask

    initial begin
        seed = 32'h12345678;
        rst_n = 1'b1;
        clear_inputs;

        // Reset edge: start rst_n=1, lower after #1, hold low for 2 clock cycles
        #1;
        rst_n = 1'b0;
        @(negedge clk);
        @(negedge clk);
        #4; // just before next posedge

        // ============================================================
        // Promise 1: Reset (rst_n == 0 or soft_rst == 1)
        // ============================================================
        err_flag = 1'b0;
        if (poly !== 32'd0 || state !== 32'd0) begin
            $display("FAIL %0d ns p1 initial reset poly=%h state=%h", $time, poly, state);
            err_flag = 1'b1;
        end

        @(negedge clk);
        rst_n = 1'b1;
        write_poly(32'hDEAD_BEEF);
        write_state(32'hCAFE_BABE);
        // Reset in the middle with soft_rst
        @(negedge clk);
        clear_inputs;
        soft_rst = 1'b1;
        #4; // wait until just before posedge? no, wait one full cycle
        @(negedge clk);
        #4;
        if (poly !== 32'd0 || state !== 32'd0) begin
            $display("FAIL %0d ns p1 soft_rst poly=%h state=%h", $time, poly, state);
            err_flag = 1'b1;
        end

        @(negedge clk);
        clear_inputs;
        write_poly(32'h1234_5678);
        write_state(32'h9ABC_DEF0);
        // Reset in the middle with rst_n=0
        @(negedge clk);
        clear_inputs;
        rst_n = 1'b0;
        @(negedge clk);
        #4;
        if (poly !== 32'd0 || state !== 32'd0) begin
            $display("FAIL %0d ns p1 mid-run rst_n poly=%h state=%h", $time, poly, state);
            err_flag = 1'b1;
        end
        @(negedge clk);
        rst_n = 1'b1;
        clear_inputs;

        if (!err_flag)
            $display("PASS p1");

        // ============================================================
        // Promise 2: Polynomial writes (lo, hi, both)
        // ============================================================
        err_flag = 1'b0;
        @(negedge clk);
        clear_inputs;
        wr_poly_lo = 1'b1;
        wdata      = 16'hA55A;
        @(negedge clk);
        #4;
        if (poly !== 32'h0000_A55A) begin
            $display("FAIL %0d ns p2 wr_poly_lo poly=%h exp=0000a55a", $time, poly);
            err_flag = 1'b1;
        end

        @(negedge clk);
        clear_inputs;
        wr_poly_hi = 1'b1;
        wdata      = 16'h5AA5;
        @(negedge clk);
        #4;
        if (poly !== 32'h5AA5_A55A) begin
            $display("FAIL %0d ns p2 wr_poly_hi poly=%h exp=5aa5a55a", $time, poly);
            err_flag = 1'b1;
        end

        // Both asserted together
        @(negedge clk);
        clear_inputs;
        wr_poly_lo = 1'b1;
        wr_poly_hi = 1'b1;
        wdata      = 16'h1357;
        @(negedge clk);
        #4;
        if (poly !== 32'h1357_1357) begin
            $display("FAIL %0d ns p2 both wr_poly poly=%h exp=13571357", $time, poly);
            err_flag = 1'b1;
        end

        if (!err_flag)
            $display("PASS p2");

        // ============================================================
        // Promise 3: Single-cycle stepping (LSB-first & MSB-first)
        //            plus random runs vs reference model
        // ============================================================
        err_flag = 1'b0;
        ref_poly  = 32'hEDB8_8320;
        ref_state = 32'hFFFF_FFFF;
        write_poly(ref_poly);
        write_state(ref_state);

        // Random LSB-first steps
        for (i = 0; i < 64; i = i + 1) begin
            rand_bit = $random(seed);
            do_step(1'b1, 5'd31, rand_bit);
            ref_step(1'b1, 5'd31, rand_bit, ref_poly, ref_state, ref_state);
            @(negedge clk);
            clear_inputs;
            #4;
            if (state !== ref_state) begin
                $display("FAIL %0d ns p3 lsb step %0d state=%h exp=%h", $time, i, state, ref_state);
                err_flag = 1'b1;
            end
        end

        // Random MSB-first steps across various widths
        ref_poly  = 32'h04C1_1DB7;
        ref_state = 32'h1234_5678;
        write_poly(ref_poly);
        write_state(ref_state);
        for (i = 0; i < 64; i = i + 1) begin
            rand_bit = $random(seed);
            do_step(1'b0, i[4:0], rand_bit);
            ref_step(1'b0, i[4:0], rand_bit, ref_poly, ref_state, ref_state);
            @(negedge clk);
            clear_inputs;
            #4;
            if (state !== ref_state) begin
                $display("FAIL %0d ns p3 msb step %0d w=%0d state=%h exp=%h", $time, i, i[4:0], state, ref_state);
                err_flag = 1'b1;
            end
        end

        if (!err_flag)
            $display("PASS p3");

        // ============================================================
        // Promise 4: Explicit state writes take priority over step_en
        // ============================================================
        err_flag = 1'b0;
        write_poly(32'hEDB8_8320);
        write_state(32'h1122_3344);

        // wr_state_lo + step_en: lo gets wdata, hi holds prior value
        @(negedge clk);
        clear_inputs;
        wr_state_lo = 1'b1;
        step_en     = 1'b1;
        step_bit    = 1'b1;
        crc_dir     = 1'b1;
        wdata       = 16'hAABB;
        @(negedge clk);
        #4;
        if (state !== 32'h1122_AABB) begin
            $display("FAIL %0d ns p4 wr_state_lo+step state=%h exp=1122aabb", $time, state);
            err_flag = 1'b1;
        end

        // wr_state_hi + step_en: hi gets wdata, lo holds prior value
        @(negedge clk);
        clear_inputs;
        wr_state_hi = 1'b1;
        step_en     = 1'b1;
        step_bit    = 1'b1;
        crc_dir     = 1'b0;
        crc_width   = 5'd31;
        wdata       = 16'hCCDD;
        @(negedge clk);
        #4;
        if (state !== 32'hCCDD_AABB) begin
            $display("FAIL %0d ns p4 wr_state_hi+step state=%h exp=ccddaabb", $time, state);
            err_flag = 1'b1;
        end

        // both wr_state_lo + wr_state_hi + step_en
        @(negedge clk);
        clear_inputs;
        wr_state_lo = 1'b1;
        wr_state_hi = 1'b1;
        step_en     = 1'b1;
        step_bit    = 1'b1;
        wdata       = 16'h5566;
        @(negedge clk);
        #4;
        if (state !== 32'h5566_5566) begin
            $display("FAIL %0d ns p4 both wr_state+step state=%h exp=55665566", $time, state);
            err_flag = 1'b1;
        end

        if (!err_flag)
            $display("PASS p4");

        // ============================================================
        // Promise 5: Hold when step_en == 0 and no write enable
        // ============================================================
        err_flag = 1'b0;
        write_poly(32'h0F1E_2D3C);
        write_state(32'h4B5A_6978);
        @(negedge clk);
        clear_inputs;
        for (i = 0; i < 5; i = i + 1) begin
            @(negedge clk);
            #4;
            if (poly !== 32'h0F1E_2D3C || state !== 32'h4B5A_6978) begin
                $display("FAIL %0d ns p5 hold poly=%h state=%h", $time, poly, state);
                err_flag = 1'b1;
            end
        end
        if (!err_flag)
            $display("PASS p5");

        // ============================================================
        // Promise 6: Standard protocol check values
        // ============================================================
        err_flag = 1'b0;

        // 6a: IEEE 802.3 CRC-32 ("123456789")
        msg[0] = "1"; msg[1] = "2"; msg[2] = "3";
        msg[3] = "4"; msg[4] = "5"; msg[5] = "6";
        msg[6] = "7"; msg[7] = "8"; msg[8] = "9";
        write_poly(32'hEDB8_8320);
        write_state(32'hFFFF_FFFF);
        for (i = 0; i < 9; i = i + 1) begin
            for (j = 0; j < 8; j = j + 1) begin
                do_step(1'b1, 5'd31, msg[i][j]);
            end
        end
        @(negedge clk);
        clear_inputs;
        #4;
        if ((~state) !== 32'hCBF4_3926) begin
            $display("FAIL %0d ns p6 crc32 ~state=%h exp=cbf43926", $time, ~state);
            err_flag = 1'b1;
        end
        fcs = ~state;
        for (i = 0; i < 4; i = i + 1) begin
            for (j = 0; j < 8; j = j + 1) begin
                do_step(1'b1, 5'd31, fcs[i*8 + j]);
            end
        end
        @(negedge clk);
        clear_inputs;
        #4;
        if (state !== 32'hDEBB_20E3) begin
            $display("FAIL %0d ns p6 crc32 residue state=%h exp=debb20e3", $time, state);
            err_flag = 1'b1;
        end

        // 6b: USB CRC-5
        usb5_data = 11'b0101_1100_011;
        write_poly(32'h0000_0014);
        write_state(32'h0000_001F);
        for (i = 0; i < 11; i = i + 1) begin
            do_step(1'b1, 5'd4, usb5_data[i]);
        end
        @(negedge clk);
        clear_inputs;
        #4;
        usb5_crc = ~state[4:0];
        for (i = 0; i < 5; i = i + 1) begin
            do_step(1'b1, 5'd4, usb5_crc[i]);
        end
        @(negedge clk);
        clear_inputs;
        #4;
        if (state !== 32'h0000_0006) begin
            $display("FAIL %0d ns p6 usb crc5 residue state=%h exp=00000006", $time, state);
            err_flag = 1'b1;
        end

        // 6c: USB CRC-16
        write_poly(32'h0000_A001);
        write_state(32'h0000_FFFF);
        for (i = 0; i < 9; i = i + 1) begin
            for (j = 0; j < 8; j = j + 1) begin
                do_step(1'b1, 5'd15, msg[i][j]);
            end
        end
        @(negedge clk);
        clear_inputs;
        #4;
        usb16_crc = ~state[15:0];
        for (i = 0; i < 16; i = i + 1) begin
            do_step(1'b1, 5'd15, usb16_crc[i]);
        end
        @(negedge clk);
        clear_inputs;
        #4;
        if (state !== 32'h0000_B001) begin
            $display("FAIL %0d ns p6 usb crc16 residue state=%h exp=0000b001", $time, state);
            err_flag = 1'b1;
        end

        // 6d: CAN CRC-15 masking (bits above 14 stay 0) and width=0 / width=31
        write_poly(32'h0000_4599);
        write_state(32'h0000_0000);
        for (i = 0; i < 32; i = i + 1) begin
            rand_bit = $random(seed);
            do_step(1'b0, 5'd14, rand_bit);
            @(negedge clk);
            clear_inputs;
            #4;
            if (state[31:15] !== 17'd0) begin
                $display("FAIL %0d ns p6 can crc15 upper bits nonzero state=%h", $time, state);
                err_flag = 1'b1;
            end
        end

        // width == 0 (1-bit CRC)
        write_poly(32'h0000_0001);
        write_state(32'h0000_0000);
        do_step(1'b0, 5'd0, 1'b1);
        @(negedge clk);
        clear_inputs;
        #4;
        if (state !== 32'h0000_0001) begin
            $display("FAIL %0d ns p6 width0 state=%h exp=00000001", $time, state);
            err_flag = 1'b1;
        end

        // width == 31 (32-bit MSB-first CRC)
        ref_poly  = 32'h04C1_1DB7;
        ref_state = 32'hFFFF_FFFF;
        write_poly(ref_poly);
        write_state(ref_state);
        do_step(1'b0, 5'd31, 1'b0);
        ref_step(1'b0, 5'd31, 1'b0, ref_poly, ref_state, ref_state);
        @(negedge clk);
        clear_inputs;
        #4;
        if (state !== ref_state) begin
            $display("FAIL %0d ns p6 width31 state=%h exp=%h", $time, state, ref_state);
            err_flag = 1'b1;
        end

        if (!err_flag)
            $display("PASS p6");

        $finish;
    end
endmodule
