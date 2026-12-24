`timescale 1ns/1ps

module lane_phy_tb;
    reg         clk;
    reg         rst_n;
    reg         soft_rst;
    reg         core_csr_rd;
    reg         core_csr_wr;
    reg  [3:0]  core_csr_addr;
    reg  [15:0] core_csr_wdata;
    wire [15:0] core_csr_rdata;
    reg         host_csr_rd;
    reg         host_csr_wr;
    reg  [3:0]  host_csr_addr;
    reg  [15:0] host_csr_wdata;
    wire [15:0] host_csr_rdata;
    reg         crc_step_en;
    reg         crc_step_bit;
    reg  [3:0]  pin_in;
    reg  [3:0]  pin_rise;
    reg  [3:0]  pin_fall;
    reg         idle_p0;
    reg         late_flag;
    wire        clr_late;
    wire [9:0]  phy_status;
    wire        pipe_tx_en;
    wire        pipe_rx_en;
    wire [15:0] rx_head;
    reg         rx_pipe_pop;
    reg         tx_ext_push;
    reg  [15:0] tx_ext_data;
    wire        phy_p0_drv;
    wire        phy_p0_val;
    wire        phy_p0_oe;
    wire        phy_p1_drv;
    wire        phy_p1_val;
    wire        phy_p1_oe;

    lane_phy dut (
        .clk            (clk),
        .rst_n          (rst_n),
        .soft_rst       (soft_rst),
        .core_csr_rd    (core_csr_rd),
        .core_csr_wr    (core_csr_wr),
        .core_csr_addr  (core_csr_addr),
        .core_csr_wdata (core_csr_wdata),
        .core_csr_rdata (core_csr_rdata),
        .host_csr_rd    (host_csr_rd),
        .host_csr_wr    (host_csr_wr),
        .host_csr_addr  (host_csr_addr),
        .host_csr_wdata (host_csr_wdata),
        .host_csr_rdata (host_csr_rdata),
        .crc_step_en    (crc_step_en),
        .crc_step_bit   (crc_step_bit),
        .pin_in         (pin_in),
        .pin_rise       (pin_rise),
        .pin_fall       (pin_fall),
        .idle_p0        (idle_p0),
        .late_flag      (late_flag),
        .clr_late       (clr_late),
        .phy_status     (phy_status),
        .pipe_tx_en     (pipe_tx_en),
        .pipe_rx_en     (pipe_rx_en),
        .rx_head        (rx_head),
        .rx_pipe_pop    (rx_pipe_pop),
        .tx_ext_push    (tx_ext_push),
        .tx_ext_data    (tx_ext_data),
        .phy_p0_drv     (phy_p0_drv),
        .phy_p0_val     (phy_p0_val),
        .phy_p0_oe      (phy_p0_oe),
        .phy_p1_drv     (phy_p1_drv),
        .phy_p1_val     (phy_p1_val),
        .phy_p1_oe      (phy_p1_oe)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    integer i, j, k, m, cyc, cyc_cnt;
    integer p1_err, p2_err, p3_err, p4_err, p5_err, p6_tx_err, p6_rx_err, p7_err, p8_err;
    reg [15:0] rd_val, rd_val2, tmp16, exp16;
    reg [15:0] crc_lo_ref, crc_hi_ref, crc_lo_got, crc_hi_got;
    reg [15:0] crc_lo_a, crc_hi_a, crc_lo_b, crc_hi_b;
    reg [3:0]  cur_pin_in;
    reg [63:0] bit_vec;
    reg [127:0] exp_syms;
    reg [15:0] spi_rx_cap, spi_tx_word, spi_slave_word;
    reg        prev_sck, cur_sck, lead_edge, trail_edge;
    integer    spi_tx_idx, spi_rx_idx;
    reg        tx_started;
    reg        p0_d1, p1_d1;
    reg [15:0] w0, w1, w2, w3;

    // Golden model state for Promise 8 random test
    reg [15:0] m_csr3, m_csr4, m_csr5, m_csr7;
    reg        m_tx_en, m_rx_en, m_pipe_tx, m_pipe_rx;
    reg [15:0] m_tx_fifo [0:3];
    reg [15:0] m_rx_fifo [0:3];
    reg [1:0]  m_tx_rd, m_tx_wr, m_rx_rd, m_rx_wr;
    reg [2:0]  m_tx_cnt, m_rx_cnt;
    reg        m_rx_ovf, m_se0_det;
    reg        r_cwr, r_crd, r_hwr, r_hrd, r_ext, r_pop, r_srst, r_late, r_idle;
    reg [3:0]  r_caddr, r_haddr, r_pin;
    reg [15:0] r_cwdata, r_hwdata, r_extdata;
    reg        m_clr_late;
    reg [15:0] m_exp_crd, m_exp_hrd, m_exp_head;
    reg        tx_push_en, rx_push_en, rx_pop_en;
    reg [15:0] tx_push_val, rx_push_val;
    reg        eff_wr;
    reg [3:0]  eff_addr;
    reg [15:0] eff_wdata;
    reg [31:0] rng;

    task clear_inputs;
        begin
            soft_rst       = 1'b0;
            core_csr_rd    = 1'b0;
            core_csr_wr    = 1'b0;
            core_csr_addr  = 4'd0;
            core_csr_wdata = 16'd0;
            host_csr_rd    = 1'b0;
            host_csr_wr    = 1'b0;
            host_csr_addr  = 4'd0;
            host_csr_wdata = 16'd0;
            crc_step_en    = 1'b0;
            crc_step_bit   = 1'b0;
            pin_in         = 4'b0000;
            pin_rise       = 4'b0000;
            pin_fall       = 4'b0000;
            cur_pin_in     = 4'b0000;
            idle_p0        = 1'b1;
            late_flag      = 1'b0;
            rx_pipe_pop    = 1'b0;
            tx_ext_push    = 1'b0;
            tx_ext_data    = 16'd0;
        end
    endtask

    task do_init_reset;
        begin
            rst_n = 1'b1;
            clear_inputs;
            #1;
            rst_n = 1'b0;
            repeat (2) @(posedge clk);
            @(negedge clk);
            rst_n = 1'b1;
        end
    endtask

    task do_reset;
        begin
            @(negedge clk);
            clear_inputs;
            rst_n = 1'b0;
            repeat (2) @(posedge clk);
            @(negedge clk);
            rst_n = 1'b1;
        end
    endtask

    task do_soft_rst;
        begin
            @(negedge clk);
            soft_rst = 1'b1;
            @(posedge clk);
            @(negedge clk);
            soft_rst = 1'b0;
        end
    endtask

    task core_write;
        input [3:0]  addr;
        input [15:0] data;
        begin
            @(negedge clk);
            core_csr_wr    = 1'b1;
            core_csr_addr  = addr;
            core_csr_wdata = data;
            @(posedge clk);
            @(negedge clk);
            core_csr_wr    = 1'b0;
        end
    endtask

    task host_write;
        input [3:0]  addr;
        input [15:0] data;
        begin
            @(negedge clk);
            host_csr_wr    = 1'b1;
            host_csr_addr  = addr;
            host_csr_wdata = data;
            @(posedge clk);
            @(negedge clk);
            host_csr_wr    = 1'b0;
        end
    endtask

    task core_read;
        input  [3:0]  addr;
        output [15:0] data;
        begin
            @(negedge clk);
            core_csr_rd   = 1'b1;
            core_csr_addr = addr;
            #4;
            data = core_csr_rdata;
            @(posedge clk);
            @(negedge clk);
            core_csr_rd   = 1'b0;
        end
    endtask

    task host_read;
        input  [3:0]  addr;
        output [15:0] data;
        begin
            @(negedge clk);
            host_csr_rd   = 1'b1;
            host_csr_addr = addr;
            #4;
            data = host_csr_rdata;
            @(posedge clk);
            @(negedge clk);
            host_csr_rd   = 1'b0;
        end
    endtask

    task step_pin;
        input [3:0] new_pin;
        begin
            @(negedge clk);
            pin_in     = new_pin;
            pin_rise   = new_pin & (~cur_pin_in);
            pin_fall   = (~new_pin) & cur_pin_in;
            cur_pin_in = new_pin;
            @(posedge clk);
        end
    endtask

    task hold_pin_cycles;
        input [3:0] new_pin;
        input integer ncyc;
        integer c;
        begin
            for (c = 0; c < ncyc; c = c + 1) begin
                step_pin(new_pin);
            end
        end
    endtask

    task clear_pin_edges;
        begin
            @(negedge clk);
            pin_rise = 4'b0000;
            pin_fall = 4'b0000;
        end
    endtask

    // Drive a 1-bit symbol on pin_sel (0=P0, 2=P2), optional diff on P1=~P0
    task rx_drive_level;
        input        lvl;
        input        use_p0;
        input        is_diff;
        input integer ncyc;
        reg [3:0] pv;
        begin
            pv = cur_pin_in;
            if (is_diff) begin
                pv[0] = lvl;
                pv[1] = ~lvl;
                pv[2] = ~lvl; // distractor on P2
            end else if (use_p0) begin
                pv[0] = lvl;
                pv[2] = ~lvl; // distractor on P2
            end else begin
                pv[2] = lvl;
                pv[0] = ~lvl; // distractor on P0
            end
            hold_pin_cycles(pv, ncyc);
        end
    endtask

    // Send 1 bit in SYNC_MODE=3 (external clock P1) with distractor on non-sample edge
    task rx_send_spi_bit;
        input bval;
        input cpol;
        input cpha;
        input use_p0;
        reg [3:0] pv;
        begin
            pv = cur_pin_in;
            if (cpha == 1'b0) begin
                // Sample on leading edge (cpol -> ~cpol), distractor on trailing edge (~cpol -> cpol)
                pv[1] = cpol;
                if (use_p0) begin pv[0] = bval; pv[2] = ~bval; end
                else        begin pv[2] = bval; pv[0] = ~bval; end
                step_pin(pv);
                pv[1] = ~cpol; // leading edge
                step_pin(pv);
                if (use_p0) begin pv[0] = ~bval; pv[2] = bval; end
                else        begin pv[2] = ~bval; pv[0] = bval; end
                step_pin(pv);
                pv[1] = cpol; // trailing edge with distractor
                step_pin(pv);
            end else begin
                // Sample on trailing edge (~cpol -> cpol), distractor on leading edge (cpol -> ~cpol)
                pv[1] = cpol;
                if (use_p0) begin pv[0] = ~bval; pv[2] = bval; end
                else        begin pv[2] = ~bval; pv[0] = bval; end
                step_pin(pv);
                pv[1] = ~cpol; // leading edge with distractor
                step_pin(pv);
                if (use_p0) begin pv[0] = bval; pv[2] = ~bval; end
                else        begin pv[2] = bval; pv[0] = ~bval; end
                step_pin(pv);
                pv[1] = cpol; // trailing edge samples bval
                step_pin(pv);
            end
        end
    endtask

    // Send an N-bit word over SYNC_MODE=3
    task rx_send_spi_word;
        input [15:0] word;
        input integer nbits;
        input lsb_first;
        input cpol;
        input cpha;
        input use_p0;
        integer idx;
        reg b;
        begin
            for (idx = 0; idx < nbits; idx = idx + 1) begin
                if (lsb_first) b = word[idx];
                else           b = word[nbits - 1 - idx];
                rx_send_spi_bit(b, cpol, cpha, use_p0);
            end
        end
    endtask

    // Wait for TX to start (tx_count drops from init_cnt) and verify exact sub-phase stream
    task verify_tx_symbols;
        input integer init_cnt;
        input integer num_syms;
        input [127:0] syms;
        input integer eff_period;
        input [3:0]   frac_val;
        input [1:0]   pdrive;
        input integer err_tag;
        integer s_idx, sub_c, lim, wait_c;
        reg [3:0] f_acc;
        reg [4:0] f_sum;
        reg       exp_s, exp_p0_v, exp_p0_o, exp_p1_d, exp_p1_v, exp_p1_o;
        reg       started;
        begin
            started = 1'b0;
            wait_c  = 0;
            while (!started && wait_c < 8) begin
                @(negedge clk);
                core_csr_rd   = 1'b1;
                core_csr_addr = 4'd12;
                #4;
                if (core_csr_rdata[2:0] < init_cnt[2:0]) begin
                    started = 1'b1;
                end else begin
                    @(posedge clk);
                    wait_c = wait_c + 1;
                end
            end
            core_csr_rd = 1'b0;
            if (!started) begin
                $display("FAIL %0d ns TX did not start (tag=%0d)", $time, err_tag);
                p6_tx_err = p6_tx_err + 1;
            end else begin
                f_acc = 4'd0;
                lim   = eff_period - 1;
                for (s_idx = 0; s_idx < num_syms; s_idx = s_idx + 1) begin
                    exp_s = syms[s_idx];
                    if (pdrive == 2'd0) begin
                        exp_p0_v = exp_s; exp_p0_o = 1'b1;
                        exp_p1_d = 1'b0;  exp_p1_v = 1'b0; exp_p1_o = 1'b0;
                    end else if (pdrive == 2'd1) begin
                        exp_p0_v = 1'b0;  exp_p0_o = ~exp_s;
                        exp_p1_d = 1'b0;  exp_p1_v = 1'b0; exp_p1_o = 1'b0;
                    end else begin
                        exp_p0_v = exp_s;  exp_p0_o = 1'b1;
                        exp_p1_d = 1'b1;   exp_p1_v = ~exp_s; exp_p1_o = 1'b1;
                    end
                    for (sub_c = 0; sub_c <= lim; sub_c = sub_c + 1) begin
                        if (!(s_idx == 0 && sub_c == 0)) begin
                            @(negedge clk);
                            #4;
                        end
                        if (phy_status[0] !== 1'b1) begin
                            $display("FAIL %0d ns tag=%0d sym=%0d c=%0d tx_busy=%b exp 1", $time, err_tag, s_idx, sub_c, phy_status[0]);
                            p6_tx_err = p6_tx_err + 1;
                        end
                        if (phy_p0_drv !== 1'b1 || phy_p0_val !== exp_p0_v || phy_p0_oe !== exp_p0_o) begin
                            $display("FAIL %0d ns tag=%0d sym=%0d c=%0d P0 drv/val/oe=%b%b%b exp 1%b%b",
                                     $time, err_tag, s_idx, sub_c, phy_p0_drv, phy_p0_val, phy_p0_oe, exp_p0_v, exp_p0_o);
                            p6_tx_err = p6_tx_err + 1;
                        end
                        if (phy_p1_drv !== exp_p1_d) begin
                            $display("FAIL %0d ns tag=%0d sym=%0d c=%0d P1 drv=%b exp %b",
                                     $time, err_tag, s_idx, sub_c, phy_p1_drv, exp_p1_d);
                            p6_tx_err = p6_tx_err + 1;
                        end
                        if (exp_p1_d && (phy_p1_val !== exp_p1_v || phy_p1_oe !== exp_p1_o)) begin
                            $display("FAIL %0d ns tag=%0d sym=%0d c=%0d P1 val/oe=%b%b exp %b%b",
                                     $time, err_tag, s_idx, sub_c, phy_p1_val, phy_p1_oe, exp_p1_v, exp_p1_o);
                            p6_tx_err = p6_tx_err + 1;
                        end
                        @(posedge clk);
                    end
                    f_sum = {1'b0, f_acc} + {1'b0, frac_val};
                    f_acc = f_sum[3:0];
                    lim   = (eff_period - 1) + f_sum[4];
                end
                // Next cycle after last symbol must be idle (tx_busy == 0)
                @(negedge clk);
                #4;
                if (phy_status[0] !== 1'b0) begin
                    $display("FAIL %0d ns tag=%0d tx_busy still 1 after %0d syms", $time, err_tag, num_syms);
                    p6_tx_err = p6_tx_err + 1;
                end
            end
        end
    endtask

    // Run TX->RX loopback for N cycles via P0 (and P1=~P0 if diff)
    task run_loopback;
        input integer max_cyc;
        input         use_p0;
        input         is_diff;
        integer c;
        reg [3:0] pv;
        begin
            for (c = 0; c < max_cyc; c = c + 1) begin
                @(negedge clk);
                pv = cur_pin_in;
                if (is_diff) begin
                    pv[0] = phy_p0_val;
                    pv[1] = phy_p1_val;
                    pv[2] = ~phy_p0_val;
                end else if (use_p0) begin
                    pv[0] = phy_p0_val;
                    pv[2] = ~phy_p0_val;
                end else begin
                    pv[2] = phy_p0_val;
                    pv[0] = ~phy_p0_val;
                end
                pin_in     = pv;
                pin_rise   = pv & (~cur_pin_in);
                pin_fall   = (~pv) & cur_pin_in;
                cur_pin_in = pv;
                @(posedge clk);
            end
            clear_pin_edges;
        end
    endtask

    // Step manual CRC for nbits from bit_vec[0..nbits-1]
    task run_manual_crc;
        input [63:0] bits;
        input integer nbits;
        output [15:0] lo_out;
        output [15:0] hi_out;
        integer idx;
        begin
            for (idx = 0; idx < nbits; idx = idx + 1) begin
                @(negedge clk);
                crc_step_en  = 1'b1;
                crc_step_bit = bits[idx];
                @(posedge clk);
            end
            @(negedge clk);
            crc_step_en  = 1'b0;
            crc_step_bit = 1'b0;
            core_read(4'd10, lo_out);
            core_read(4'd11, hi_out);
        end
    endtask

    // Timeout guard
    initial begin
        #1500000;
        $display("FAIL %0d ns timeout", $time);
        $finish;
    end

    initial begin
        p1_err    = 0;
        p2_err    = 0;
        p3_err    = 0;
        p4_err    = 0;
        p5_err    = 0;
        p6_tx_err = 0;
        p6_rx_err = 0;
        p7_err    = 0;
        p8_err    = 0;

        // ============================================================
        // PROMISE 2: Reset (rst_n and soft_rst), including mid-operation
        // ============================================================
        do_init_reset;
        core_read(4'd3, rd_val);
        if (rd_val !== 16'h0010) begin
            $display("FAIL %0d ns rst_n CSR3=%h exp 0010", $time, rd_val);
            p2_err = p2_err + 1;
        end
        for (i = 4; i <= 11; i = i + 1) begin
            core_read(i[3:0], rd_val);
            if (i == 6) begin
                if (rd_val !== 16'h0030) begin
                    $display("FAIL %0d ns rst_n CSR6=%h exp 0030", $time, rd_val);
                    p2_err = p2_err + 1;
                end
            end else begin
                if (rd_val !== 16'h0000) begin
                    $display("FAIL %0d ns rst_n CSR%0d=%h exp 0000", $time, i, rd_val);
                    p2_err = p2_err + 1;
                end
            end
        end
        core_read(4'd12, rd_val);
        if (rd_val !== 16'h0000 || phy_status !== 10'b0000001100 || rx_head !== 16'h0000 ||
            pipe_tx_en !== 1'b0 || pipe_rx_en !== 1'b0 || clr_late !== 1'b0 ||
            phy_p0_drv !== 1'b0 || phy_p1_drv !== 1'b0) begin
            $display("FAIL %0d ns rst_n outputs status=%b head=%h pipe=%b%b drv=%b%b",
                     $time, phy_status, rx_head, pipe_tx_en, pipe_rx_en, phy_p0_drv, phy_p1_drv);
            p2_err = p2_err + 1;
        end

        // Dirty every register, FIFO, sticky flag, active TX, then test soft_rst
        core_write(4'd3, 16'h0045);
        core_write(4'd4, 16'h6090); // DIFF_RX=1, RX_ON_P0=1, PIN_DRIVE=2, LSB_FIRST=1
        core_write(4'd5, 16'h7FFF);
        core_write(4'd7, 16'hABCD);
        core_write(4'd8, 16'h1021);
        core_write(4'd9, 16'h04C1);
        core_write(4'd10, 16'hDEAD);
        core_write(4'd11, 16'hBEEF);
        core_write(4'd12, 16'hCAFE);
        core_write(4'd12, 16'hBABE);
        core_write(4'd13, 16'h1111);
        core_write(4'd13, 16'h2222);
        core_write(4'd13, 16'h3333);
        core_write(4'd13, 16'h4444);
        core_write(4'd13, 16'h5555); // sets rx_ovf
        core_write(4'd6, 16'h00C3);  // TX_EN, RX_EN, PIPE_TX_EN, PIPE_RX_EN
        hold_pin_cycles(4'b0000, 3); // sets se0_det and lets TX become active
        do_soft_rst;
        core_read(4'd3, rd_val);
        if (rd_val !== 16'h0010) begin
            $display("FAIL %0d ns soft_rst CSR3=%h exp 0010", $time, rd_val);
            p2_err = p2_err + 1;
        end
        for (i = 4; i <= 12; i = i + 1) begin
            core_read(i[3:0], rd_val);
            exp16 = (i == 6) ? 16'h0030 : 16'h0000;
            if (rd_val !== exp16) begin
                $display("FAIL %0d ns soft_rst CSR%0d=%h exp %h", $time, i, rd_val, exp16);
                p2_err = p2_err + 1;
            end
        end
        if (phy_status !== 10'b0000001100 || rx_head !== 16'h0000 ||
            pipe_tx_en !== 1'b0 || pipe_rx_en !== 1'b0 ||
            phy_p0_drv !== 1'b0 || phy_p1_drv !== 1'b0) begin
            $display("FAIL %0d ns soft_rst state status=%b head=%h", $time, phy_status, rx_head);
            p2_err = p2_err + 1;
        end

        // Also test hard rst_n mid-operation
        core_write(4'd3, 16'h0123);
        core_write(4'd4, 16'h0010);
        core_write(4'd12, 16'hA5A5);
        core_write(4'd6, 16'h00C1);
        repeat (3) @(posedge clk);
        do_reset;
        core_read(4'd3, rd_val);
        if (rd_val !== 16'h0010 || phy_status !== 10'b0000001100 || pipe_tx_en !== 1'b0) begin
            $display("FAIL %0d ns mid-op rst_n CSR3=%h status=%b", $time, rd_val, phy_status);
            p2_err = p2_err + 1;
        end
        if (p2_err == 0) $display("PASS promise 2 reset and soft_rst");

        // ============================================================
        // PROMISE 3: CSRs 3..13, out-of-range, combinational dual-read,
        //            core-beats-host collision, CSR5[15]=0, CSR6/PHY_RST/CLR_ERR
        // ============================================================
        do_reset;
        // Out-of-range reads & writes
        core_write(4'd0, 16'hFFFF);
        core_write(4'd1, 16'hFFFF);
        core_write(4'd2, 16'hFFFF);
        core_write(4'd14, 16'hFFFF);
        host_write(4'd15, 16'hFFFF);
        for (i = 0; i < 16; i = i + 1) begin
            if (i < 3 || i > 13) begin
                core_read(i[3:0], rd_val);
                host_read(i[3:0], rd_val2);
                if (rd_val !== 16'h0000 || rd_val2 !== 16'h0000) begin
                    $display("FAIL %0d ns OOR CSR%0d core=%h host=%h", $time, i, rd_val, rd_val2);
                    p3_err = p3_err + 1;
                end
            end
        end

        // CSR 5 bit 15 must always read 0
        core_write(4'd5, 16'hFFFF);
        core_read(4'd5, rd_val);
        host_read(4'd5, rd_val2);
        if (rd_val !== 16'h7FFF || rd_val2 !== 16'h7FFF) begin
            $display("FAIL %0d ns CSR5 bit15 mask core=%h host=%h exp 7FFF", $time, rd_val, rd_val2);
            p3_err = p3_err + 1;
        end
        host_write(4'd5, 16'h8000);
        core_read(4'd5, rd_val);
        if (rd_val !== 16'h0000) begin
            $display("FAIL %0d ns host CSR5 bit15 got %h exp 0000", $time, rd_val);
            p3_err = p3_err + 1;
        end

        // Simultaneous combinational reads on core & host at different addresses
        core_write(4'd3, 16'h1234);
        host_write(4'd4, 16'h05A5);
        core_write(4'd7, 16'hBEEF);
        host_write(4'd8, 16'h1122);
        core_write(4'd9, 16'h3344);
        host_write(4'd10, 16'h5566);
        core_write(4'd11, 16'h7788);
        @(negedge clk);
        core_csr_rd   = 1'b1; core_csr_addr = 4'd3;
        host_csr_rd   = 1'b1; host_csr_addr = 4'd11;
        #4;
        if (core_csr_rdata !== 16'h1234 || host_csr_rdata !== 16'h7788) begin
            $display("FAIL %0d ns dual comb read core=%h host=%h", $time, core_csr_rdata, host_csr_rdata);
            p3_err = p3_err + 1;
        end
        core_csr_addr = 4'd8;
        host_csr_addr = 4'd9;
        #1; // still before posedge
        if (core_csr_rdata !== 16'h1122 || host_csr_rdata !== 16'h3344) begin
            $display("FAIL %0d ns dual comb read2 core=%h host=%h", $time, core_csr_rdata, host_csr_rdata);
            p3_err = p3_err + 1;
        end
        @(posedge clk);
        @(negedge clk);
        core_csr_rd = 1'b0;
        host_csr_rd = 1'b0;

        // Write collision (core beats host) on all RW CSRs 3,4,5,7,8,9,10,11
        for (i = 3; i <= 11; i = i + 1) begin
            if (i != 6) begin
                @(negedge clk);
                core_csr_wr    = 1'b1;
                core_csr_addr  = i[3:0];
                core_csr_wdata = (i == 5) ? 16'h5A5A : (16'hA500 | i[15:0]);
                host_csr_wr    = 1'b1;
                host_csr_addr  = i[3:0];
                host_csr_wdata = (i == 5) ? 16'h2525 : (16'h5A00 | i[15:0]);
                @(posedge clk);
                @(negedge clk);
                core_csr_wr = 1'b0;
                host_csr_wr = 1'b0;
                host_read(i[3:0], rd_val);
                exp16 = (i == 5) ? 16'h5A5A : (16'hA500 | i[15:0]);
                if (rd_val !== exp16) begin
                    $display("FAIL %0d ns collision CSR%0d got %h exp %h", $time, i, rd_val, exp16);
                    p3_err = p3_err + 1;
                end
            end
        end

        // CSR 6: core/host write, pipe_tx_en/pipe_rx_en, late_flag, clr_late pulse via core & host
        do_reset;
        host_write(4'd6, 16'h00C3);
        if (pipe_tx_en !== 1'b1 || pipe_rx_en !== 1'b1) begin
            $display("FAIL %0d ns host CSR6 pipe=%b%b exp 11", $time, pipe_tx_en, pipe_rx_en);
            p3_err = p3_err + 1;
        end
        // Collision on CSR 6: core writes 0x0041, host writes 0x0082 -> core wins
        @(negedge clk);
        core_csr_wr = 1'b1; core_csr_addr = 4'd6; core_csr_wdata = 16'h0041;
        host_csr_wr = 1'b1; host_csr_addr = 4'd6; host_csr_wdata = 16'h0082;
        @(posedge clk);
        @(negedge clk);
        core_csr_wr = 1'b0; host_csr_wr = 1'b0;
        core_read(4'd6, rd_val);
        if (pipe_tx_en !== 1'b1 || pipe_rx_en !== 1'b0 || rd_val[1:0] !== 2'b01) begin
            $display("FAIL %0d ns CSR6 collision pipe=%b%b en=%b", $time, pipe_tx_en, pipe_rx_en, rd_val[1:0]);
            p3_err = p3_err + 1;
        end

        // late_flag reflected in CSR 6[12]
        @(negedge clk);
        late_flag = 1'b1;
        core_csr_rd = 1'b1; core_csr_addr = 4'd6;
        #4;
        if (core_csr_rdata[12] !== 1'b1 || core_csr_rdata[11:2] !== phy_status) begin
            $display("FAIL %0d ns CSR6 late/status=%h phy_status=%b", $time, core_csr_rdata, phy_status);
            p3_err = p3_err + 1;
        end
        @(posedge clk);
        @(negedge clk);
        core_csr_rd = 1'b0;
        late_flag   = 1'b0;

        // clr_late via core CSR 6[5]
        @(negedge clk);
        core_csr_wr = 1'b1; core_csr_addr = 4'd6; core_csr_wdata = 16'h0020;
        #4;
        if (clr_late !== 1'b1) begin
            $display("FAIL %0d ns core CLR_ERR did not assert clr_late", $time);
            p3_err = p3_err + 1;
        end
        @(posedge clk);
        @(negedge clk);
        core_csr_wr = 1'b0;
        #4;
        if (clr_late !== 1'b0) begin
            $display("FAIL %0d ns clr_late stuck high after core CLR_ERR", $time);
            p3_err = p3_err + 1;
        end

        // clr_late via host CSR 6[5]
        @(negedge clk);
        host_csr_wr = 1'b1; host_csr_addr = 4'd6; host_csr_wdata = 16'h0020;
        #4;
        if (clr_late !== 1'b1) begin
            $display("FAIL %0d ns host CLR_ERR did not assert clr_late", $time);
            p3_err = p3_err + 1;
        end
        @(posedge clk);
        @(negedge clk);
        host_csr_wr = 1'b0;
        // Write bit 5 to CSR 7 must NOT assert clr_late
        @(negedge clk);
        core_csr_wr = 1'b1; core_csr_addr = 4'd7; core_csr_wdata = 16'h0020;
        #4;
        if (clr_late !== 1'b0) begin
            $display("FAIL %0d ns CSR7 write falsely asserted clr_late", $time);
            p3_err = p3_err + 1;
        end
        @(posedge clk);
        @(negedge clk);
        core_csr_wr = 1'b0;

        // PHY_RST (CSR 6[2]) stops active TX and self-clears
        do_reset;
        core_write(4'd3, 16'h0080); // PERIOD=8 (long word: 16*16=256 cycles)
        core_write(4'd5, 16'h00F0); // WORD_BITS=15 (16 bits)
        core_write(4'd12, 16'hA55A);
        core_write(4'd6, 16'h0001); // TX_EN=1
        repeat (5) @(posedge clk);
        if (phy_status[0] !== 1'b1 || phy_status[2] !== 1'b1) begin
            $display("FAIL %0d ns pre-PHY_RST tx_busy=%b tx_empty=%b", $time, phy_status[0], phy_status[2]);
            p3_err = p3_err + 1;
        end
        core_write(4'd6, 16'h0004); // PHY_RST=1, TX_EN=0
        @(negedge clk); #4;
        if (phy_status[0] !== 1'b0) begin
            $display("FAIL %0d ns PHY_RST did not clear tx_active/tx_busy", $time);
            p3_err = p3_err + 1;
        end
        // Verify PHY_RST self-cleared by starting a short TX
        core_write(4'd3, 16'h0010);
        core_write(4'd5, 16'h0030);
        core_write(4'd12, 16'h0005);
        core_write(4'd6, 16'h0001);
        repeat (16) @(posedge clk);
        if (phy_status[0] !== 1'b0 || phy_status[2] !== 1'b1) begin
            $display("FAIL %0d ns post-PHY_RST TX did not complete", $time);
            p3_err = p3_err + 1;
        end

        // PHY_RST mid-RX clears partial bit counter
        do_reset;
        core_write(4'd4, 16'h0060); // SYNC_MODE=3 (ext clk P1), NRZ, MSB-first
        core_write(4'd5, 16'h0070); // 8 bits
        core_write(4'd6, 16'h0002); // RX_EN=1
        rx_send_spi_word(16'h000F, 4, 1'b0, 1'b0, 1'b0, 1'b0); // 4 partial bits
        core_write(4'd6, 16'h0006); // PHY_RST | RX_EN
        rx_send_spi_word(16'h00A5, 8, 1'b0, 1'b0, 1'b0, 1'b0); // full 8-bit word
        if (phy_status[3] !== 1'b0 || rx_head !== 16'h00A5) begin
            $display("FAIL %0d ns PHY_RST mid-RX head=%h exp 00A5", $time, rx_head);
            p3_err = p3_err + 1;
        end
        if (p3_err == 0) $display("PASS promise 3 CSRs collision and CSR6 controls");

        // ============================================================
        // PROMISE 4: TX/RX 4x16 FIFOs, priorities, full/empty/ovf, flush, wrap
        // ============================================================
        do_reset;
        // TX_FIFO push priority: core > tx_ext_push > host
        @(negedge clk);
        core_csr_wr = 1'b1; core_csr_addr = 4'd12; core_csr_wdata = 16'h1001;
        tx_ext_push = 1'b1; tx_ext_data   = 16'h2002;
        host_csr_wr = 1'b1; host_csr_addr = 4'd12; host_csr_wdata = 16'h3003;
        @(posedge clk);
        @(negedge clk);
        core_csr_wr = 1'b0; tx_ext_push = 1'b0; host_csr_wr = 1'b0;
        core_read(4'd12, rd_val);
        // tx_busy must be 1 because tx_count == 1 even though tx_en == 0
        if (rd_val !== 16'd1 || phy_status[0] !== 1'b1 || phy_status[2] !== 1'b0) begin
            $display("FAIL %0d ns TX prio1 cnt=%0d status=%b", $time, rd_val, phy_status);
            p4_err = p4_err + 1;
        end

        // tx_ext_push beats host
        @(negedge clk);
        tx_ext_push = 1'b1; tx_ext_data   = 16'h2002;
        host_csr_wr = 1'b1; host_csr_addr = 4'd12; host_csr_wdata = 16'h4004;
        @(posedge clk);
        @(negedge clk);
        tx_ext_push = 1'b0; host_csr_wr = 1'b0;
        core_read(4'd12, rd_val);
        if (rd_val !== 16'd2) begin
            $display("FAIL %0d ns TX prio2 cnt=%0d exp 2", $time, rd_val);
            p4_err = p4_err + 1;
        end

        // Host push alone -> count 3; core push -> count 4 (full)
        host_write(4'd12, 16'h3003);
        core_write(4'd12, 16'h4004);
        core_read(4'd12, rd_val);
        if (rd_val !== 16'd4 || phy_status[1] !== 1'b1 || phy_status[2] !== 1'b0) begin
            $display("FAIL %0d ns TX full cnt=%0d status=%b", $time, rd_val, phy_status);
            p4_err = p4_err + 1;
        end
        // Extra pushes when full must be ignored without corrupting FIFO
        core_write(4'd12, 16'h9999);
        host_write(4'd12, 16'h8888);
        @(negedge clk); tx_ext_push = 1'b1; tx_ext_data = 16'h7777;
        @(posedge clk); @(negedge clk); tx_ext_push = 1'b0;
        core_read(4'd12, rd_val);
        if (rd_val !== 16'd4) begin
            $display("FAIL %0d ns TX over-push cnt=%0d exp 4", $time, rd_val);
            p4_err = p4_err + 1;
        end

        // Transmit all 4 words via TX->RX loopback to verify exact FIFO order & contents!
        core_write(4'd3, 16'h0020); // PERIOD=2
        core_write(4'd4, 16'h40A0); // RX_ON_P0=1, SYNC_MODE=1, NRZ, MSB-first
        core_write(4'd5, 16'h00F0); // 16 bits
        core_write(4'd6, 16'h0003); // TX_EN=1, RX_EN=1
        run_loopback(280, 1'b1, 1'b0);
        core_read(4'd13, w0);
        core_read(4'd13, w1);
        core_read(4'd13, w2);
        core_read(4'd13, w3);
        if (w0 !== 16'h1001 || w1 !== 16'h2002 || w2 !== 16'h3003 || w3 !== 16'h4004) begin
            $display("FAIL %0d ns TX FIFO order got %h %h %h %h exp 1001 2002 3003 4004", $time, w0, w1, w2, w3);
            p4_err = p4_err + 1;
        end

        // TX_FLUSH via host
        core_write(4'd6, 16'h0000);
        core_write(4'd12, 16'hAAAA);
        core_write(4'd12, 16'hBBBB);
        host_write(4'd6, 16'h0008); // TX_FLUSH
        core_read(4'd12, rd_val);
        if (rd_val !== 16'd0 || phy_status[2] !== 1'b1 || phy_status[0] !== 1'b0) begin
            $display("FAIL %0d ns host TX_FLUSH cnt=%0d status=%b", $time, rd_val, phy_status);
            p4_err = p4_err + 1;
        end

        // RX_FIFO: count 0..4 in CSR 6[15:13], pop priority (core > pipe > host), wrap-around, flush, ovf
        do_reset;
        core_write(4'd13, 16'hA101);
        host_write(4'd13, 16'hB202);
        core_write(4'd13, 16'hC303);
        host_write(4'd13, 16'hD404);
        core_read(4'd6, rd_val);
        if (rd_val[15:13] !== 3'd4 || phy_status[4] !== 1'b1 || phy_status[3] !== 1'b0 || rx_head !== 16'hA101) begin
            $display("FAIL %0d ns RX fill CSR6=%h head=%h", $time, rd_val, rx_head);
            p4_err = p4_err + 1;
        end
        // Overflow push must set rx_ovf and NOT overwrite existing entries
        core_write(4'd13, 16'hE505);
        if (phy_status[9] !== 1'b1 || rx_head !== 16'hA101) begin
            $display("FAIL %0d ns RX ovf status=%b head=%h", $time, phy_status, rx_head);
            p4_err = p4_err + 1;
        end
        // Simultaneous pop: core + rx_pipe_pop + host -> ONLY 1 pop (core wins)!
        @(negedge clk);
        core_csr_rd = 1'b1; core_csr_addr = 4'd13;
        rx_pipe_pop = 1'b1;
        host_csr_rd = 1'b1; host_csr_addr = 4'd13;
        #4;
        rd_val = core_csr_rdata;
        @(posedge clk);
        @(negedge clk);
        core_csr_rd = 1'b0; rx_pipe_pop = 1'b0; host_csr_rd = 1'b0;
        core_read(4'd6, rd_val2);
        if (rd_val !== 16'hA101 || rd_val2[15:13] !== 3'd3 || rx_head !== 16'hB202) begin
            $display("FAIL %0d ns RX pop prio1 rd=%h cnt=%0d head=%h", $time, rd_val, rd_val2[15:13], rx_head);
            p4_err = p4_err + 1;
        end
        // Simultaneous pop: rx_pipe_pop + host -> ONLY 1 pop (pipe wins)!
        @(negedge clk);
        rx_pipe_pop = 1'b1;
        host_csr_rd = 1'b1; host_csr_addr = 4'd13;
        @(posedge clk);
        @(negedge clk);
        rx_pipe_pop = 1'b0; host_csr_rd = 1'b0;
        core_read(4'd6, rd_val2);
        if (rd_val2[15:13] !== 3'd2 || rx_head !== 16'hC303) begin
            $display("FAIL %0d ns RX pop prio2 cnt=%0d head=%h", $time, rd_val2[15:13], rx_head);
            p4_err = p4_err + 1;
        end
        // Host pop -> gets C303, count -> 1, head -> D404
        host_read(4'd13, rd_val);
        core_read(4'd6, rd_val2);
        if (rd_val !== 16'hC303 || rd_val2[15:13] !== 3'd1 || rx_head !== 16'hD404) begin
            $display("FAIL %0d ns RX host pop rd=%h cnt=%0d head=%h", $time, rd_val, rd_val2[15:13], rx_head);
            p4_err = p4_err + 1;
        end
        // Wrap-around push/pop 10 times
        for (i = 0; i < 10; i = i + 1) begin
            core_write(4'd13, 16'h5000 | i[15:0]);
            core_read(4'd13, rd_val);
            exp16 = (i == 0) ? 16'hD404 : (16'h5000 | (i - 1));
            if (rd_val !== exp16) begin
                $display("FAIL %0d ns RX wrap i=%0d got %h exp %h", $time, i, rd_val, exp16);
                p4_err = p4_err + 1;
            end
        end
        // Host RX_FLUSH
        host_write(4'd6, 16'h0010);
        core_read(4'd6, rd_val);
        if (rd_val[15:13] !== 3'd0 || phy_status[3] !== 1'b1 || rx_head !== 16'h0000) begin
            $display("FAIL %0d ns RX_FLUSH CSR6=%h head=%h", $time, rd_val, rx_head);
            p4_err = p4_err + 1;
        end
        // Pop on empty via core, pipe, host must not underflow
        core_read(4'd13, rd_val);
        host_read(4'd13, rd_val2);
        @(negedge clk); rx_pipe_pop = 1'b1; @(posedge clk); @(negedge clk); rx_pipe_pop = 1'b0;
        core_read(4'd6, tmp16);
        if (rd_val !== 16'h0000 || rd_val2 !== 16'h0000 || tmp16[15:13] !== 3'd0 || phy_status[3] !== 1'b1) begin
            $display("FAIL %0d ns RX empty pop rd=%h/%h CSR6=%h", $time, rd_val, rd_val2, tmp16);
            p4_err = p4_err + 1;
        end
        if (p4_err == 0) $display("PASS promise 4 FIFO depth priority wrap and flush");

        // ============================================================
        // PROMISE 5: Pin ownership, FORCE_SE0, and idle levels across all PIN_DRIVE
        // ============================================================
        do_reset;
        // tx_en=0, force_se0=0 across all pin_drive 0..3 -> drv=0
        for (i = 0; i < 4; i = i + 1) begin
            core_write(4'd4, {11'd0, i[1:0], 3'd0});
            @(negedge clk); #4;
            if (phy_p0_drv !== 1'b0 || phy_p1_drv !== 1'b0) begin
                $display("FAIL %0d ns tx_en=0 pdrive=%0d drv=%b%b exp 00", $time, i, phy_p0_drv, phy_p1_drv);
                p5_err = p5_err + 1;
            end
        end
        // pin_drive=2 && force_se0=1 -> P0=0, P1=0, oe=1, drv=1 (both tx_en=0 and tx_en=1)
        core_write(4'd4, 16'h8010); // FORCE_SE0=1, PIN_DRIVE=2
        @(negedge clk); #4;
        if (phy_p0_drv !== 1'b1 || phy_p0_val !== 1'b0 || phy_p0_oe !== 1'b1 ||
            phy_p1_drv !== 1'b1 || phy_p1_val !== 1'b0 || phy_p1_oe !== 1'b1) begin
            $display("FAIL %0d ns FORCE_SE0 tx_en=0 P0=%b%b%b P1=%b%b%b",
                     $time, phy_p0_drv, phy_p0_val, phy_p0_oe, phy_p1_drv, phy_p1_val, phy_p1_oe);
            p5_err = p5_err + 1;
        end
        core_write(4'd6, 16'h0001); // tx_en=1 with force_se0=1
        @(negedge clk); #4;
        if (phy_p0_drv !== 1'b1 || phy_p0_val !== 1'b0 || phy_p0_oe !== 1'b1 ||
            phy_p1_drv !== 1'b1 || phy_p1_val !== 1'b0 || phy_p1_oe !== 1'b1) begin
            $display("FAIL %0d ns FORCE_SE0 tx_en=1 P0=%b%b%b P1=%b%b%b",
                     $time, phy_p0_drv, phy_p0_val, phy_p0_oe, phy_p1_drv, phy_p1_val, phy_p1_oe);
            p5_err = p5_err + 1;
        end

        // Idle levels (tx_en=1, !tx_active, force_se0=0) for all pin_drive x idle_p0 x cpol
        for (i = 0; i < 4; i = i + 1) begin
            for (j = 0; j < 2; j = j + 1) begin // cpol
                core_write(4'd4, {7'd0, j[0], 3'd0, i[1:0], 3'd0});
                for (k = 0; k < 2; k = k + 1) begin // idle_p0
                    @(negedge clk);
                    idle_p0 = k[0];
                    #4;
                    if (phy_p0_drv !== 1'b1) begin
                        $display("FAIL %0d ns idle pdrive=%0d p0_drv=0", $time, i);
                        p5_err = p5_err + 1;
                    end
                    if (i == 0) begin
                        if (phy_p0_val !== k[0] || phy_p0_oe !== 1'b1 || phy_p1_drv !== 1'b0) begin
                            $display("FAIL %0d ns idle pd0 id=%b P0=%b%b P1d=%b", $time, k[0], phy_p0_val, phy_p0_oe, phy_p1_drv);
                            p5_err = p5_err + 1;
                        end
                    end else if (i == 1) begin
                        if (phy_p0_val !== 1'b0 || phy_p0_oe !== ~k[0] || phy_p1_drv !== 1'b0) begin
                            $display("FAIL %0d ns idle pd1 id=%b P0=%b%b P1d=%b", $time, k[0], phy_p0_val, phy_p0_oe, phy_p1_drv);
                            p5_err = p5_err + 1;
                        end
                    end else if (i == 2) begin
                        if (phy_p0_val !== k[0] || phy_p0_oe !== 1'b1 ||
                            phy_p1_drv !== 1'b1 || phy_p1_val !== ~k[0] || phy_p1_oe !== 1'b1) begin
                            $display("FAIL %0d ns idle pd2 id=%b P0=%b%b P1=%b%b%b",
                                     $time, k[0], phy_p0_val, phy_p0_oe, phy_p1_drv, phy_p1_val, phy_p1_oe);
                            p5_err = p5_err + 1;
                        end
                    end else begin
                        if (phy_p0_val !== k[0] || phy_p0_oe !== 1'b1 ||
                            phy_p1_drv !== 1'b1 || phy_p1_val !== j[0] || phy_p1_oe !== 1'b1) begin
                            $display("FAIL %0d ns idle pd3 id=%b cpol=%b P0=%b%b P1=%b%b%b",
                                     $time, k[0], j[0], phy_p0_val, phy_p0_oe, phy_p1_drv, phy_p1_val, phy_p1_oe);
                            p5_err = p5_err + 1;
                        end
                    end
                    @(posedge clk);
                end
            end
        end
        if (p5_err == 0) $display("PASS promise 5 pin ownership FORCE_SE0 and idle");

        // ============================================================
        // PROMISE 6 (TX): DPLL (PERIOD=0,1,2,4; FRAC=0,8,15), LINE_MODE 0..7,
        //                 LSB/MSB, WORD_BITS, stuffing, PIN_DRIVE 0..3 + SPI DUPLEX
        // ============================================================
        // 6T-1: NRZ, PERIOD=0 (treated as 1), LSB_FIRST=1, WORD_BITS=3 (4 bits: 4'b1010 -> 0,1,0,1)
        do_reset;
        core_write(4'd3, 16'h0000); // PERIOD=0 -> EFF_PERIOD=1
        core_write(4'd4, 16'h0080); // NRZ, push-pull, LSB_FIRST=1
        core_write(4'd5, 16'h0030); // WORD_BITS=3 (4 bits)
        core_write(4'd12, 16'h000A); // bits: 0, 1, 0, 1 -> syms: 0,0, 1,1, 0,0, 1,1
        exp_syms = 128'd0;
        exp_syms[7:0] = 8'b11_00_11_00;
        core_write(4'd6, 16'h0001);
        verify_tx_symbols(1, 8, exp_syms, 1, 4'd0, 2'd0, 1);

        // 6T-2: NRZ, CPOL=1 (inverted!), MSB-first, PIN_DRIVE=1 (open-drain), back-to-back 2x4-bit words
        do_reset;
        core_write(4'd3, 16'h0020); // PERIOD=2, FRAC=0
        core_write(4'd4, 16'h0108); // CPOL=1, PIN_DRIVE=1 (open-drain), NRZ, MSB-first
        core_write(4'd5, 16'h0030); // 4 bits
        core_write(4'd12, 16'h000C); // 1,1,0,0 -> inv: 0,0,1,1
        core_write(4'd12, 16'h0005); // 0,1,0,1 -> inv: 1,0,1,0
        exp_syms = 128'd0;
        exp_syms[15:0] = 16'b00_11_00_11_11_11_00_00;
        core_write(4'd6, 16'h0001);
        verify_tx_symbols(2, 16, exp_syms, 2, 4'd0, 2'd1, 2);

        // 6T-3: Fractional DPLL (PERIOD=2, FRAC=8) & LINE_MODE=6 and 7 as NRZ, PIN_DRIVE=2 (diff)
        do_reset;
        core_write(4'd3, 16'h0028); // PERIOD=2, FRAC=8
        core_write(4'd4, 16'h0096); // LINE_MODE=6 (as NRZ), PIN_DRIVE=2 (diff), LSB_FIRST=1
        core_write(4'd5, 16'h0070); // 8 bits
        core_write(4'd12, 16'h00A5); // LSB->MSB: 1,0,1,0,0,1,0,1
        exp_syms = 128'd0;
        exp_syms[15:0] = 16'b11_00_11_00_00_11_00_11;
        core_write(4'd6, 16'h0001);
        verify_tx_symbols(1, 16, exp_syms, 2, 4'd8, 2'd2, 3);

        // LINE_MODE=7 + FRAC=15 + WORD_BITS=0 (1-bit word!)
        do_reset;
        core_write(4'd3, 16'h001F); // PERIOD=1, FRAC=15
        core_write(4'd4, 16'h0007); // LINE_MODE=7 (as NRZ), push-pull
        core_write(4'd5, 16'h0000); // WORD_BITS=0 (1 bit!)
        core_write(4'd12, 16'h0001); // bit 1
        core_write(4'd12, 16'h0000); // bit 0
        core_write(4'd12, 16'h0001); // bit 1
        exp_syms = 128'd0;
        exp_syms[5:0] = 6'b11_00_11;
        core_write(4'd6, 16'h0001);
        verify_tx_symbols(3, 6, exp_syms, 1, 4'd15, 2'd0, 4);

        // 6T-4: NRZI-0 (toggle on 0, hold on 1) with idle_p0=1 and idle_p0=0
        do_reset;
        idle_p0 = 1'b1;
        core_write(4'd3, 16'h0010); // PERIOD=1
        core_write(4'd4, 16'h0081); // LINE_MODE=1 (NRZI-0), LSB_FIRST=1
        core_write(4'd5, 16'h0050); // 6 bits
        // bits (LSB->MSB): 0,1,0,0,1,0 -> start st=1: 0->0, 1->0, 0->1, 0->0, 1->0, 0->1
        core_write(4'd12, 16'h0012); // 6'b010010
        exp_syms = 128'd0;
        exp_syms[11:0] = 12'b11_00_00_11_00_00;
        core_write(4'd6, 16'h0001);
        verify_tx_symbols(1, 12, exp_syms, 1, 4'd0, 2'd0, 5);

        // NRZI-0 with idle_p0=0 -> exact complement!
        core_write(4'd6, 16'h0000);
        @(negedge clk); idle_p0 = 1'b0; @(posedge clk);
        core_write(4'd12, 16'h0012);
        exp_syms = 128'd0;
        exp_syms[11:0] = 12'b00_11_11_00_11_11;
        core_write(4'd6, 16'h0001);
        verify_tx_symbols(1, 12, exp_syms, 1, 4'd0, 2'd0, 6);

        // 6T-5: NRZI-1 (toggle on 1, hold on 0) with idle_p0=0
        do_reset;
        idle_p0 = 1'b0;
        core_write(4'd3, 16'h0010);
        core_write(4'd4, 16'h0002); // LINE_MODE=2 (NRZI-1), MSB-first
        core_write(4'd5, 16'h0050); // 6 bits
        // bits (MSB->LSB): 1,0,1,1,0,1 -> start st=0: 1->1, 0->1, 1->0, 1->1, 0->1, 1->0
        core_write(4'd12, 16'h002D); // 6'b101101
        exp_syms = 128'd0;
        exp_syms[11:0] = 12'b00_11_11_00_11_11;
        core_write(4'd6, 16'h0001);
        verify_tx_symbols(1, 12, exp_syms, 1, 4'd0, 2'd0, 7);

        // 6T-6: Manchester (sym0=(~e)^cpol, sym1=e^cpol) with CPOL=0 and CPOL=1
        do_reset;
        core_write(4'd3, 16'h0020); // PERIOD=2
        core_write(4'd4, 16'h0003); // LINE_MODE=3 (Manchester), CPOL=0, MSB-first
        core_write(4'd5, 16'h0030); // 4 bits
        // bits: 1,0,1,1 -> CPOL=0: (0,1), (1,0), (0,1), (0,1)
        core_write(4'd12, 16'h000B);
        exp_syms = 128'd0;
        exp_syms[7:0] = 8'b10_10_01_10;
        core_write(4'd6, 16'h0001);
        verify_tx_symbols(1, 8, exp_syms, 2, 4'd0, 2'd0, 8);

        core_write(4'd6, 16'h0000);
        core_write(4'd4, 16'h0103); // Manchester, CPOL=1
        // bits: 1,0,1,1 -> CPOL=1: (1,0), (0,1), (1,0), (1,0)
        core_write(4'd12, 16'h000B);
        exp_syms = 128'd0;
        exp_syms[7:0] = 8'b01_01_10_01;
        core_write(4'd6, 16'h0001);
        verify_tx_symbols(1, 8, exp_syms, 2, 4'd0, 2'd0, 9);

        // 6T-7: Diff-Manchester (sym0=~st, sym1=(e==0)?st:sym0) with idle_p0=1
        do_reset;
        idle_p0 = 1'b1;
        core_write(4'd3, 16'h0010);
        core_write(4'd4, 16'h0004); // LINE_MODE=4 (Diff-Manchester), MSB-first
        core_write(4'd5, 16'h0030); // 4 bits
        // bits: 0,1,1,0, start st=1:
        // b0=0: sym0=0, sym1=1 (st=1)
        // b1=1: sym0=0, sym1=0 (st=0)
        // b2=1: sym0=1, sym1=1 (st=1)
        // b3=0: sym0=0, sym1=1 (st=1)
        core_write(4'd12, 16'h0006); // 4'b0110
        exp_syms = 128'd0;
        exp_syms[7:0] = 8'b10_11_00_10;
        core_write(4'd6, 16'h0001);
        verify_tx_symbols(1, 8, exp_syms, 1, 4'd0, 2'd0, 10);

        // 6T-8: PWM-3slot (sym0=1^cpol, sym1=e^cpol, sym2=0^cpol) with CPOL=0 and CPOL=1
        do_reset;
        core_write(4'd3, 16'h0010);
        core_write(4'd4, 16'h0005); // LINE_MODE=5 (PWM-3slot), CPOL=0, MSB-first
        core_write(4'd5, 16'h0030); // 4 bits
        // bits: 1,0,1,0 -> (1,1,0), (1,0,0), (1,1,0), (1,0,0)
        core_write(4'd12, 16'h000A);
        exp_syms = 128'd0;
        exp_syms[11:0] = 12'b001_011_001_011;
        core_write(4'd6, 16'h0001);
        verify_tx_symbols(1, 12, exp_syms, 1, 4'd0, 2'd0, 11);

        core_write(4'd6, 16'h0000);
        core_write(4'd4, 16'h0105); // PWM-3slot, CPOL=1
        // bits: 1,0,1,0 -> (0,0,1), (0,1,1), (0,0,1), (0,1,1)
        core_write(4'd12, 16'h000A);
        exp_syms = 128'd0;
        exp_syms[11:0] = 12'b110_100_110_100;
        core_write(4'd6, 16'h0001);
        verify_tx_symbols(1, 12, exp_syms, 1, 4'd0, 2'd0, 12);

        // 6T-9: TX bit-stuffing STUFF_MODE=0 (ones-only, STUFF_LEN=3)
        do_reset;
        core_write(4'd3, 16'h0010);
        core_write(4'd4, 16'h0000); // NRZ, MSB-first
        core_write(4'd5, 16'h0073); // WORD_BITS=7 (8 bits), STUFF_MODE=0, STUFF_LEN=3
        // Data 8'b1111_0000 -> bits: 1,1,1,[0],1,0,0,0,0 (9 bits = 18 syms; 0s NOT stuffed!)
        core_write(4'd12, 16'h00F0);
        exp_syms = 128'd0;
        exp_syms[17:0] = 18'b00_00_00_00_11_00_11_11_11;
        core_write(4'd6, 16'h0001);
        verify_tx_symbols(1, 18, exp_syms, 1, 4'd0, 2'd0, 13);

        // 6T-10: TX bit-stuffing STUFF_MODE=1 (same-bit, STUFF_LEN=3)
        do_reset;
        core_write(4'd3, 16'h0010);
        core_write(4'd4, 16'h0000); // NRZ, MSB-first
        core_write(4'd5, 16'h00BB); // WORD_BITS=11 (12 bits), STUFF_MODE=1, STUFF_LEN=3
        // Data 12'b0000_1011_1101 -> bits: 0,0,0,[1],0, 1,0, 1,1,1,[0],1, 0,1 (14 bits = 28 syms)
        core_write(4'd12, 16'h00BD);
        exp_syms = 128'd0;
        exp_syms[27:0] = 28'b11_00_11_00_11_11_11_00_11_00_11_00_00_00;
        core_write(4'd6, 16'h0001);
        verify_tx_symbols(1, 28, exp_syms, 1, 4'd0, 2'd0, 14);

        // 6T-11: PIN_DRIVE=3 SPI Master modes 0..3 with DUPLEX=1 (MOSI on P0, SCK on P1, MISO on P2)
        for (i = 0; i < 4; i = i + 1) begin // i[1]=CPOL, i[0]=CPHA
            do_reset;
            core_write(4'd3, 16'h0040); // PERIOD=4 (4 cycles per half-bit)
            // DUPLEX=1 (bit10), CPOL=i[1] (bit8), CPHA=i[0] (bit9), PIN_DRIVE=3 (bits4:3), NRZ, MSB-first
            core_write(4'd4, {5'd0, 1'b1, i[0], i[1], 3'd0, 2'd3, 3'd0});
            core_write(4'd5, 16'h0070); // 8 bits
            spi_tx_word    = 16'h00A5 ^ {14'd0, i[1:0]};
            spi_slave_word = 16'h005C ^ {12'd0, i[1:0], 2'd0};
            core_write(4'd12, spi_tx_word);
            // Preload MISO bit 7 for CPHA=0
            @(negedge clk);
            if (i[0] == 1'b0) pin_in = {1'b0, spi_slave_word[7], 2'b00};
            else              pin_in = 4'b0000;
            cur_pin_in = pin_in;
            @(posedge clk);
            core_write(4'd6, 16'h0003); // TX_EN=1, RX_EN=1
            prev_sck   = i[1];
            spi_rx_cap = 16'd0;
            spi_rx_idx = 0;
            spi_tx_idx = (i[0] == 1'b0) ? 1 : 0;
            for (cyc = 0; cyc < 80; cyc = cyc + 1) begin
                @(negedge clk);
                #4;
                cur_sck    = phy_p1_val;
                lead_edge  = (i[1] == 1'b0) ? (!prev_sck && cur_sck) : (prev_sck && !cur_sck);
                trail_edge = (i[1] == 1'b0) ? (prev_sck && !cur_sck) : (!prev_sck && cur_sck);
                if (i[0] == 1'b0) begin
                    if (lead_edge && spi_rx_idx < 8) begin
                        spi_rx_cap = {spi_rx_cap[14:0], phy_p0_val};
                        spi_rx_idx = spi_rx_idx + 1;
                    end
                    if (trail_edge && spi_tx_idx < 8) begin
                        pin_in[2]  = spi_slave_word[7 - spi_tx_idx];
                        cur_pin_in = pin_in;
                        spi_tx_idx = spi_tx_idx + 1;
                    end
                end else begin
                    if (lead_edge && spi_tx_idx < 8) begin
                        pin_in[2]  = spi_slave_word[7 - spi_tx_idx];
                        cur_pin_in = pin_in;
                        spi_tx_idx = spi_tx_idx + 1;
                    end
                    if (trail_edge && spi_rx_idx < 8) begin
                        spi_rx_cap = {spi_rx_cap[14:0], phy_p0_val};
                        spi_rx_idx = spi_rx_idx + 1;
                    end
                end
                prev_sck = cur_sck;
                @(posedge clk);
            end
            core_read(4'd13, rd_val);
            if (spi_rx_idx !== 8 || spi_rx_cap !== spi_tx_word) begin
                $display("FAIL %0d ns SPI master mode=%0d MOSI cnt=%0d got=%h exp=%h",
                         $time, i, spi_rx_idx, spi_rx_cap, spi_tx_word);
                p6_tx_err = p6_tx_err + 1;
            end
            if (rd_val !== spi_slave_word) begin
                $display("FAIL %0d ns SPI duplex mode=%0d MISO got=%h exp=%h",
                         $time, i, rd_val, spi_slave_word);
                p6_tx_err = p6_tx_err + 1;
            end
        end
        if (p6_tx_err == 0) $display("PASS promise 6 TX DPLL codecs stuffing and SPI duplex");

        // ============================================================
        // PROMISE 6 (RX): Input mux, SYNC_MODE 0/1/2/3, RX codecs, CDR drift, code_err
        // ============================================================
        // 6R-1: SYNC_MODE=3 external clock P1 across all 4 (CPOL, CPHA) modes + input mux (P2 vs P0)
        for (i = 0; i < 4; i = i + 1) begin // i[1]=CPOL, i[0]=CPHA
            do_reset;
            // RX_ON_P0 = i[0], SYNC_MODE=3, CPOL=i[1], CPHA=i[0], LSB_FIRST=i[1]
            core_write(4'd4, {1'b0, i[0], 4'd0, i[0], i[1], i[1], 2'd3, 5'd0});
            core_write(4'd5, 16'h0070); // 8 bits
            // Set initial P1 to idle CPOL before enabling RX
            cur_pin_in = {2'b00, i[1], 1'b0};
            pin_in     = cur_pin_in;
            core_write(4'd6, 16'h0002); // RX_EN=1
            exp16 = 16'h0096 ^ {12'd0, i[1:0], 2'd0};
            rx_send_spi_word(exp16, 8, i[1], i[1], i[0], i[0]);
            clear_pin_edges;
            core_read(4'd13, rd_val);
            if (rd_val !== exp16) begin
                $display("FAIL %0d ns SYNC_MODE=3 mode=%0d got=%h exp=%h", $time, i, rd_val, exp16);
                p6_rx_err = p6_rx_err + 1;
            end
        end

        // 6R-2: SYNC_MODE=3 TX slave shift (CPHA=0, CPOL=0 and CPOL=1)
        for (i = 0; i < 2; i = i + 1) begin // i[0]=CPOL
            do_reset;
            core_write(4'd4, {7'd0, i[0], 1'b0, 2'd3, 5'd0}); // SYNC_MODE=3, CPOL=i[0], CPHA=0, MSB-first
            core_write(4'd5, 16'h0070); // 8 bits
            cur_pin_in = {2'b00, i[0], 1'b0};
            pin_in     = cur_pin_in;
            exp16      = (i == 0) ? 16'h00A5 : 16'h005C;
            core_write(4'd12, exp16);
            core_write(4'd6, 16'h0003); // TX_EN=1, RX_EN=1
            hold_pin_cycles({2'b00, i[0], 1'b0}, 2);
            spi_rx_cap = 16'd0;
            for (j = 0; j < 8; j = j + 1) begin
                // Leading edge: sample P0
                @(negedge clk);
                pin_in     = {2'b00, ~i[0], 1'b0};
                pin_rise   = pin_in & (~cur_pin_in);
                pin_fall   = (~pin_in) & cur_pin_in;
                cur_pin_in = pin_in;
                #4;
                spi_rx_cap = {spi_rx_cap[14:0], phy_p0_val};
                @(posedge clk);
                // Trailing edge: TX shifts
                step_pin({2'b00, i[0], 1'b0});
            end
            clear_pin_edges;
            if (spi_rx_cap !== exp16) begin
                $display("FAIL %0d ns SYNC_MODE=3 TX slave cpol=%0d got=%h exp=%h", $time, i, spi_rx_cap, exp16);
                p6_rx_err = p6_rx_err + 1;
            end
        end

        // 6R-3: SYNC_MODE=1 edge-reset CDR with NRZ, NRZI-0, NRZI-1 + DIFF_RX mux + phase drift!
        // NRZ with phase drift (7 cycles/bit instead of nominal 8 cycles/bit at PERIOD=4)
        do_reset;
        core_write(4'd3, 16'h0040); // PERIOD=4 (8 cyc/bit nominal)
        core_write(4'd4, 16'h2020); // DIFF_RX=1 (uses P0, ignores P2), SYNC_MODE=1, NRZ, MSB-first
        core_write(4'd5, 16'h00F0); // 16 bits
        cur_pin_in = 4'b0010; pin_in = 4'b0010; // P0=0, P1=1 (non-SE0)
        core_write(4'd6, 16'h0002); // RX_EN=1
        // Wait 1 cycle, then send 16-bit 0xA965 with 7 cycles/bit (drift!)
        exp16 = 16'hA965;
        for (j = 15; j >= 0; j = j - 1) begin
            rx_drive_level(exp16[j], 1'b1, 1'b1, 7);
        end
        clear_pin_edges;
        core_read(4'd13, rd_val);
        if (rd_val !== exp16 || phy_status[8] !== 1'b0) begin
            $display("FAIL %0d ns SYNC_MODE=1 drift got=%h exp=%h se0=%b", $time, rd_val, exp16, phy_status[8]);
            p6_rx_err = p6_rx_err + 1;
        end

        // NRZI-0 loopback with SYNC_MODE=1, PERIOD=3, FRAC=8, STUFF_LEN=5 (USB-like!)
        do_reset;
        core_write(4'd3, 16'h0038); // PERIOD=3, FRAC=8
        core_write(4'd4, 16'h40A1); // RX_ON_P0=1, LSB_FIRST=1, SYNC_MODE=1, LINE_MODE=1 (NRZI-0)
        core_write(4'd5, 16'h4075); // MATCH_EN=1, WORD_BITS=7 (8 bits), STUFF_MODE=0, STUFF_LEN=5
        core_write(4'd7, 16'hFF5A); // MATCH_MASK=FF, MATCH_VAL=5A (ends in 0 -> tx_run_cnt==0)
        core_write(4'd12, 16'h005A); // sync byte (no stuffing triggered, ends in 0)
        core_write(4'd12, 16'h00FF); // triggers stuffing!
        core_write(4'd12, 16'h005A);
        @(negedge clk);
        idle_p0    = 1'b0; // matches reset rx_prev_sym == 0
        cur_pin_in = 4'b0000;
        pin_in     = 4'b0000;
        @(posedge clk);
        core_write(4'd6, 16'h0003); // TX_EN=1, RX_EN=1
        run_loopback(182, 1'b1, 1'b0);
        core_read(4'd13, w0);
        core_read(4'd13, w1);
        if (w0 !== 16'h00FF || w1 !== 16'h005A || phy_status[5] !== 1'b1 || phy_status[6] !== 1'b0) begin
            $display("FAIL %0d ns NRZI-0 USB loopback w0=%h w1=%h status=%b", $time, w0, w1, phy_status);
            p6_rx_err = p6_rx_err + 1;
        end

        // NRZI-1 loopback with SYNC_MODE=1, PERIOD=2, RX on P2
        do_reset;
        core_write(4'd3, 16'h0020);
        core_write(4'd4, 16'h0022); // RX on P2, SYNC_MODE=1, LINE_MODE=2 (NRZI-1), MSB-first
        core_write(4'd5, 16'h4070); // MATCH_EN=1, 8 bits
        core_write(4'd7, 16'hFFA5);
        core_write(4'd12, 16'h00A5);
        core_write(4'd12, 16'h003C);
        core_write(4'd12, 16'h00C3);
        @(negedge clk);
        idle_p0    = 1'b0; // matches reset rx_prev_sym == 0
        cur_pin_in = 4'b0000;
        pin_in     = 4'b0000;
        @(posedge clk);
        core_write(4'd6, 16'h0003);
        run_loopback(160, 1'b0, 1'b0);
        core_read(4'd13, w0);
        core_read(4'd13, w1);
        if (w0 !== 16'h003C || w1 !== 16'h00C3) begin
            $display("FAIL %0d ns NRZI-1 loopback w0=%h w1=%h", $time, w0, w1);
            p6_rx_err = p6_rx_err + 1;
        end

        // 6R-4: SYNC_MODE=2 Manchester mid-bit CDR (CPOL=0 & CPOL=1, early/late mid-bit edges, code_err)
        for (i = 0; i < 2; i = i + 1) begin // i[0] = CPOL
            do_reset;
            core_write(4'd3, 16'h0040); // PERIOD=4 (4 cyc/half-bit)
            core_write(4'd4, {7'd0, i[0], 1'b0, 2'd2, 2'd0, 3'd3}); // CPOL=i[0], SYNC_MODE=2, Manchester, P2
            core_write(4'd5, 16'h4070); // MATCH_EN=1, 8 bits
            core_write(4'd7, 16'hFF5A); // Sync byte 0x5A
            // Start idle on P2 = 1 ^ cpol (matches sym0 of bit 0 when bit 0 has sym0=1^cpol)
            cur_pin_in = {1'b0, ~i[0], 2'b00};
            pin_in     = cur_pin_in;
            core_write(4'd6, 16'h0002); // RX_EN=1
            // Preamble bit 0 (sym0=1^cpol, sym1=0^cpol): first edge is mid-bit -> locks CDR!
            rx_drive_level(~i[0], 1'b0, 1'b0, 4);
            rx_drive_level(i[0],  1'b0, 1'b0, 4);
            // Sync byte 0x5A (0101_1010) with slight jitter: alternate 3/5 and 5/3 half-bits to hit BOTH CDR windows!
            bit_vec = 64'h0000_0000_0000_5AC3;
            for (j = 15; j >= 0; j = j - 1) begin
                // sym0 = (~e)^cpol, sym1 = e^cpol
                if (j[0] == 1'b0) begin
                    rx_drive_level((~bit_vec[j]) ^ i[0], 1'b0, 1'b0, 3); // early mid-bit edge (phase0, cnt>limit>>1)
                    rx_drive_level(bit_vec[j] ^ i[0],    1'b0, 1'b0, 4);
                end else begin
                    rx_drive_level((~bit_vec[j]) ^ i[0], 1'b0, 1'b0, 5); // late mid-bit edge (phase1, cnt<=limit>>1)
                    rx_drive_level(bit_vec[j] ^ i[0],    1'b0, 1'b0, 4);
                end
            end
            clear_pin_edges;
            core_read(4'd13, rd_val);
            if (rd_val !== 16'h00C3 || phy_status[5] !== 1'b1 || phy_status[7] !== 1'b0) begin
                $display("FAIL %0d ns Manchester CDR cpol=%0d got=%h status=%b", $time, i, rd_val, phy_status);
                p6_rx_err = p6_rx_err + 1;
            end
            // Now inject Manchester violation (h0 == h1: hold constant for 8 cycles) -> code_err must assert!
            rx_drive_level(1'b1, 1'b0, 1'b0, 10);
            clear_pin_edges;
            if (phy_status[7] !== 1'b1) begin
                $display("FAIL %0d ns Manchester violation cpol=%0d did not set code_err", $time, i);
                p6_rx_err = p6_rx_err + 1;
            end
            // CLR_ERR clears code_err
            core_write(4'd6, 16'h0022);
            @(negedge clk); #4;
            if (phy_status[7] !== 1'b0) begin
                $display("FAIL %0d ns CLR_ERR did not clear code_err", $time);
                p6_rx_err = p6_rx_err + 1;
            end
        end

        // 6R-5: SYNC_MODE=0 free-run Diff-Manchester (LINE_MODE=4)
        do_reset;
        core_write(4'd3, 16'h0040); // PERIOD=4
        core_write(4'd4, 16'h4004); // RX_ON_P0=1, SYNC_MODE=0, LINE_MODE=4 (Diff-Manchester), MSB-first
        core_write(4'd5, 16'h0070); // 8 bits
        cur_pin_in = 4'b0001; pin_in = 4'b0001;
        core_write(4'd6, 16'h0002); // RX_EN=1
        // Send 8'hB4 (1011_0100) starting from st=1
        exp16 = 16'h00B4;
        p0_d1 = 1'b1; // st
        for (j = 7; j >= 0; j = j - 1) begin
            p0_d1 = ~p0_d1; // sym0 = ~st
            rx_drive_level(p0_d1, 1'b1, 1'b0, 4);
            if (exp16[j] == 1'b0) p0_d1 = ~p0_d1; // sym1 = st if e==0 else sym0
            rx_drive_level(p0_d1, 1'b1, 1'b0, 4);
        end
        clear_pin_edges;
        core_read(4'd13, rd_val);
        if (rd_val !== exp16) begin
            $display("FAIL %0d ns Diff-Manchester RX got=%h exp=%h", $time, rd_val, exp16);
            p6_rx_err = p6_rx_err + 1;
        end

        // 6R-6: SYNC_MODE=0 free-run PWM-3slot (LINE_MODE=5) with CPOL=0 and CPOL=1
        for (i = 0; i < 2; i = i + 1) begin
            do_reset;
            core_write(4'd3, 16'h0040); // PERIOD=4 (4 cyc/slot, 12 cyc/bit)
            core_write(4'd4, {1'b0, 1'b1, 5'd0, i[0], 5'd0, 3'd5}); // RX_ON_P0=1, CPOL=i[0], SYNC_MODE=0, PWM-3slot
            core_write(4'd5, 16'h0070); // 8 bits
            core_write(4'd6, 16'h0002); // RX_EN=1
            exp16 = (i == 0) ? 16'h006D : 16'h0093;
            for (j = 7; j >= 0; j = j - 1) begin
                rx_drive_level(1'b1 ^ i[0],       1'b1, 1'b0, 4); // sym0
                rx_drive_level(exp16[j] ^ i[0],   1'b1, 1'b0, 4); // sym1
                rx_drive_level(1'b0 ^ i[0],       1'b1, 1'b0, 4); // sym2
            end
            clear_pin_edges;
            core_read(4'd13, rd_val);
            if (rd_val !== exp16) begin
                $display("FAIL %0d ns PWM-3slot RX cpol=%0d got=%h exp=%h", $time, i, rd_val, exp16);
                p6_rx_err = p6_rx_err + 1;
            end
        end

        // 6R-7: SYNC_MODE=0 NRZ CPOL=1 & LINE_MODE=6/7 RX
        do_reset;
        core_write(4'd3, 16'h0020); // PERIOD=2
        core_write(4'd4, 16'h4106); // RX_ON_P0=1, CPOL=1, LINE_MODE=6 (as NRZ), SYNC_MODE=0
        core_write(4'd5, 16'h0070);
        core_write(4'd6, 16'h0002);
        exp16 = 16'h00E3;
        for (j = 7; j >= 0; j = j - 1) begin
            rx_drive_level(exp16[j] ^ 1'b1, 1'b1, 1'b0, 4);
        end
        clear_pin_edges;
        core_read(4'd13, rd_val);
        if (rd_val !== exp16) begin
            $display("FAIL %0d ns SYNC_MODE=0 NRZ CPOL=1 got=%h exp=%h", $time, rd_val, exp16);
            p6_rx_err = p6_rx_err + 1;
        end
        if (p6_rx_err == 0) $display("PASS promise 6 RX mux CDR codecs and ext clk");

        // ============================================================
        // PROMISE 7: SE0, sync matcher (MSB/LSB/mask/reset cnts),
        //            unstuffing (mode 0/1 & stuff_err), WORD_BITS right-align, PHY RX ovf
        // ============================================================
        // 7-1: SE0 detection negative cases & positive case + RX shift suppression + sticky/CLR_ERR
        do_reset;
        core_write(4'd3, 16'h0010); // PERIOD=1 (2 cyc/bit)
        core_write(4'd4, 16'h0000); // DIFF_RX=0
        core_write(4'd5, 16'h0030); // 4 bits
        core_write(4'd6, 16'h0002); // RX_EN=1
        hold_pin_cycles(4'b0000, 4); // diff_rx=0 -> must NOT set se0_det
        if (phy_status[8] !== 1'b0) begin
            $display("FAIL %0d ns se0_det set when diff_rx=0", $time);
            p7_err = p7_err + 1;
        end
        core_write(4'd6, 16'h0000); // RX_EN=0
        core_write(4'd4, 16'h2000); // DIFF_RX=1
        hold_pin_cycles(4'b0000, 4); // rx_en=0 -> must NOT set se0_det
        if (phy_status[8] !== 1'b0) begin
            $display("FAIL %0d ns se0_det set when rx_en=0", $time);
            p7_err = p7_err + 1;
        end
        // Non-SE0 states (01, 10, 11) with diff_rx=1, rx_en=1
        cur_pin_in = 4'b0001; pin_in = 4'b0001;
        core_write(4'd6, 16'h0012); // RX_FLUSH | RX_EN=1
        hold_pin_cycles(4'b0001, 2);
        hold_pin_cycles(4'b0010, 2);
        hold_pin_cycles(4'b0011, 2);
        if (phy_status[8] !== 1'b0) begin
            $display("FAIL %0d ns se0_det falsely set on non-00 pins", $time);
            p7_err = p7_err + 1;
        end
        // Now flush RX and hold SE0 (pin_in[1:0]==2'b00) for 16 cycles -> se0_det=1 AND RX shifting suppressed!
        core_write(4'd6, 16'h0012); // RX_FLUSH | RX_EN=1
        hold_pin_cycles(4'b0000, 16);
        if (phy_status[8] !== 1'b1 || phy_status[3] !== 1'b1) begin
            $display("FAIL %0d ns SE0 det/suppress status=%b (exp se0=1 rx_empty=1)", $time, phy_status);
            p7_err = p7_err + 1;
        end
        // End SE0 -> se0_det stays sticky=1, CLR_ERR clears it
        hold_pin_cycles(4'b0010, 2);
        if (phy_status[8] !== 1'b1) begin
            $display("FAIL %0d ns se0_det not sticky", $time);
            p7_err = p7_err + 1;
        end
        core_write(4'd6, 16'h0022); // CLR_ERR | RX_EN
        @(negedge clk); #4;
        if (phy_status[8] !== 1'b0) begin
            $display("FAIL %0d ns CLR_ERR did not clear se0_det", $time);
            p7_err = p7_err + 1;
        end

        // 7-2: Sync matcher (MSB-first with partial mask, rx_bit_cnt & rx_run_cnt reset, auto-clear MATCH_EN)
        do_reset;
        core_write(4'd4, 16'h0060); // SYNC_MODE=3, MSB-first, P2
        core_write(4'd5, 16'h4073); // MATCH_EN=1, WORD_BITS=7 (8 bits), STUFF_MODE=0, STUFF_LEN=3
        core_write(4'd7, 16'h3F3F); // MATCH_MASK=0x3F, MATCH_VAL=0x3F (6 ones -> tests rx_run_cnt reset!)
        core_write(4'd6, 16'h0002); // RX_EN=1
        // Send 3 junk bits (0,1,0), then 8'b10_111111 (masked top 2 bits differ from 00 -> STILL matches!)
        rx_send_spi_word(16'h0002, 3, 1'b0, 1'b0, 1'b0, 1'b0);
        if (phy_status[5] !== 1'b0 || phy_status[3] !== 1'b1) begin
            $display("FAIL %0d ns sync pre-match status=%b", $time, phy_status);
            p7_err = p7_err + 1;
        end
        rx_send_spi_word(16'h00BF, 8, 1'b0, 1'b0, 1'b0, 1'b0);
        core_read(4'd5, rd_val);
        if (phy_status[5] !== 1'b1 || rd_val[14] !== 1'b0 || phy_status[3] !== 1'b1) begin
            $display("FAIL %0d ns sync match MSB status=%b CSR5=%h", $time, phy_status, rd_val);
            p7_err = p7_err + 1;
        end
        // Immediately send 1,1,1,[0],0,1,0,1,0 -> payload 8'b1110_1010 = 0xEA
        // First bit is '1' right after six '1's in sync -> MUST NOT trigger stuff_err because rx_run_cnt reset!
        rx_send_spi_bit(1'b1, 1'b0, 1'b0, 1'b0);
        rx_send_spi_bit(1'b1, 1'b0, 1'b0, 1'b0);
        rx_send_spi_bit(1'b1, 1'b0, 1'b0, 1'b0);
        rx_send_spi_bit(1'b0, 1'b0, 1'b0, 1'b0); // stuffed 0 -> stripped!
        rx_send_spi_bit(1'b0, 1'b0, 1'b0, 1'b0);
        rx_send_spi_bit(1'b1, 1'b0, 1'b0, 1'b0);
        rx_send_spi_bit(1'b0, 1'b0, 1'b0, 1'b0);
        rx_send_spi_bit(1'b1, 1'b0, 1'b0, 1'b0);
        rx_send_spi_bit(1'b0, 1'b0, 1'b0, 1'b0);
        core_read(4'd13, rd_val);
        if (rd_val !== 16'h00EA || phy_status[6] !== 1'b0) begin
            $display("FAIL %0d ns post-sync unstuff got=%h exp 00EA stuff_err=%b", $time, rd_val, phy_status[6]);
            p7_err = p7_err + 1;
        end

        // 7-3: Sync matcher LSB-first + partial mask
        do_reset;
        core_write(4'd4, 16'h00E0); // SYNC_MODE=3, LSB_FIRST=1, P2
        core_write(4'd5, 16'h4070); // MATCH_EN=1, 8 bits
        core_write(4'd7, 16'hF0A0); // MATCH_MASK=0xF0, MATCH_VAL=0xA0 (top 4 bits = 1010)
        core_write(4'd6, 16'h0002);
        // Send LSB-first: 0xA3 (lower nibble differs from 0 -> still matches mask F0!), then payload 0x5C
        rx_send_spi_word(16'h00A3, 8, 1'b1, 1'b0, 1'b0, 1'b0);
        core_read(4'd5, rd_val);
        if (phy_status[5] !== 1'b1 || rd_val[14] !== 1'b0 || phy_status[3] !== 1'b1) begin
            $display("FAIL %0d ns sync match LSB status=%b CSR5=%h", $time, phy_status, rd_val);
            p7_err = p7_err + 1;
        end
        rx_send_spi_word(16'h005C, 8, 1'b1, 1'b0, 1'b0, 1'b0);
        core_read(4'd13, rd_val);
        if (rd_val !== 16'h005C) begin
            $display("FAIL %0d ns post-sync LSB payload got=%h exp 005C", $time, rd_val);
            p7_err = p7_err + 1;
        end
        // CLR_ERR clears sync_hit
        core_write(4'd6, 16'h0022);
        @(negedge clk); #4;
        if (phy_status[5] !== 1'b0) begin
            $display("FAIL %0d ns CLR_ERR did not clear sync_hit", $time);
            p7_err = p7_err + 1;
        end

        // 7-4: Unstuffing violations (STUFF_MODE=0 ones violation, STUFF_MODE=1 valid + 0s violation + 1s violation)
        do_reset;
        core_write(4'd4, 16'h0060); // SYNC_MODE=3, MSB-first
        core_write(4'd5, 16'h0073); // 8 bits, STUFF_MODE=0, STUFF_LEN=3
        core_write(4'd6, 16'h0002);
        // Four 0s must NOT set stuff_err in STUFF_MODE=0
        rx_send_spi_word(16'h0000, 4, 1'b0, 1'b0, 1'b0, 1'b0);
        if (phy_status[6] !== 1'b0) begin
            $display("FAIL %0d ns STUFF_MODE=0 false stuff_err on 0s", $time);
            p7_err = p7_err + 1;
        end
        // Four 1s MUST set stuff_err
        rx_send_spi_word(16'h000F, 4, 1'b0, 1'b0, 1'b0, 1'b0);
        if (phy_status[6] !== 1'b1) begin
            $display("FAIL %0d ns STUFF_MODE=0 missed stuff_err on 1s", $time);
            p7_err = p7_err + 1;
        end
        core_write(4'd6, 16'h0022); // CLR_ERR
        @(negedge clk); #4;
        if (phy_status[6] !== 1'b0) begin
            $display("FAIL %0d ns CLR_ERR did not clear stuff_err", $time);
            p7_err = p7_err + 1;
        end

        // STUFF_MODE=1 (same-bit, STUFF_LEN=3): valid unstuff of both 0-run and 1-run
        do_reset;
        core_write(4'd4, 16'h0060); // SYNC_MODE=3, MSB-first
        core_write(4'd5, 16'h00BB); // WORD_BITS=11 (12 bits), STUFF_MODE=1, STUFF_LEN=3
        core_write(4'd6, 16'h0002);
        // Send 0,0,0,[1],0, 1,0, 1,1,1,[0],1, 0,1 -> unstuffed 12'b0000_1011_1101 = 0x00BD
        bit_vec = 64'h0;
        bit_vec[13:0] = 14'b000_1_0_10_111_0_1_01;
        for (j = 13; j >= 0; j = j - 1) begin
            rx_send_spi_bit(bit_vec[j], 1'b0, 1'b0, 1'b0);
        end
        core_read(4'd13, rd_val);
        if (rd_val !== 16'h00BD || phy_status[6] !== 1'b0) begin
            $display("FAIL %0d ns STUFF_MODE=1 valid unstuff got=%h exp 00BD stuff_err=%b", $time, rd_val, phy_status[6]);
            p7_err = p7_err + 1;
        end
        // STUFF_MODE=1 violation on 0s (four 0s)
        rx_send_spi_word(16'h0000, 4, 1'b0, 1'b0, 1'b0, 1'b0);
        if (phy_status[6] !== 1'b1) begin
            $display("FAIL %0d ns STUFF_MODE=1 missed stuff_err on 0s", $time);
            p7_err = p7_err + 1;
        end
        core_write(4'd6, 16'h0026); // PHY_RST | CLR_ERR | RX_EN
        // STUFF_MODE=1 violation on 1s (four 1s)
        rx_send_spi_word(16'h000F, 4, 1'b0, 1'b0, 1'b0, 1'b0);
        if (phy_status[6] !== 1'b1) begin
            $display("FAIL %0d ns STUFF_MODE=1 missed stuff_err on 1s", $time);
            p7_err = p7_err + 1;
        end

        // 7-5: Right-aligned WORD_BITS (16 -> 4 -> 1 -> 12) for both MSB-first and LSB-first (upper bits zeroed!)
        for (i = 0; i < 2; i = i + 1) begin // i=0 MSB, i=1 LSB
            do_reset;
            core_write(4'd4, {8'd0, i[0], 2'd3, 5'd0}); // SYNC_MODE=3, LSB_FIRST=i[0]
            core_write(4'd6, 16'h0002);
            // First receive 16-bit 0xFFFF to dirty all 16 bits of rx_shreg
            core_write(4'd5, 16'h00F0); // 16 bits
            rx_send_spi_word(16'hFFFF, 16, i[0], 1'b0, 1'b0, 1'b0);
            core_read(4'd13, rd_val);
            if (rd_val !== 16'hFFFF) begin
                $display("FAIL %0d ns WORD_BITS=15 lsb=%0d got=%h exp FFFF", $time, i, rd_val);
                p7_err = p7_err + 1;
            end
            // Switch to WORD_BITS=3 (4 bits) -> upper 12 bits MUST be 0!
            core_write(4'd5, 16'h0030);
            rx_send_spi_word(16'h0005, 4, i[0], 1'b0, 1'b0, 1'b0);
            core_read(4'd13, rd_val);
            if (rd_val !== 16'h0005) begin
                $display("FAIL %0d ns WORD_BITS=3 lsb=%0d got=%h exp 0005", $time, i, rd_val);
                p7_err = p7_err + 1;
            end
            // Switch to WORD_BITS=0 (1 bit) -> upper 15 bits MUST be 0!
            core_write(4'd5, 16'h0000);
            rx_send_spi_word(16'h0001, 1, i[0], 1'b0, 1'b0, 1'b0);
            rx_send_spi_word(16'h0000, 1, i[0], 1'b0, 1'b0, 1'b0);
            core_read(4'd13, w0);
            core_read(4'd13, w1);
            if (w0 !== 16'h0001 || w1 !== 16'h0000) begin
                $display("FAIL %0d ns WORD_BITS=0 lsb=%0d got=%h,%h exp 0001,0000", $time, i, w0, w1);
                p7_err = p7_err + 1;
            end
            // Switch to WORD_BITS=11 (12 bits)
            core_write(4'd5, 16'h00B0);
            rx_send_spi_word(16'h0A5C, 12, i[0], 1'b0, 1'b0, 1'b0);
            core_read(4'd13, rd_val);
            if (rd_val !== 16'h0A5C) begin
                $display("FAIL %0d ns WORD_BITS=11 lsb=%0d got=%h exp 0A5C", $time, i, rd_val);
                p7_err = p7_err + 1;
            end
        end

        // 7-6: PHY RX push overflow sets sticky rx_ovf without corrupting first 4 words
        do_reset;
        core_write(4'd4, 16'h0060); // SYNC_MODE=3, MSB-first
        core_write(4'd5, 16'h0070); // 8 bits
        core_write(4'd6, 16'h0002);
        rx_send_spi_word(16'h0011, 8, 1'b0, 1'b0, 1'b0, 1'b0);
        rx_send_spi_word(16'h0022, 8, 1'b0, 1'b0, 1'b0, 1'b0);
        rx_send_spi_word(16'h0033, 8, 1'b0, 1'b0, 1'b0, 1'b0);
        rx_send_spi_word(16'h0044, 8, 1'b0, 1'b0, 1'b0, 1'b0);
        if (phy_status[4] !== 1'b1 || phy_status[9] !== 1'b0) begin
            $display("FAIL %0d ns PHY RX 4-word status=%b", $time, phy_status);
            p7_err = p7_err + 1;
        end
        rx_send_spi_word(16'h0055, 8, 1'b0, 1'b0, 1'b0, 1'b0); // 5th word overflows!
        if (phy_status[9] !== 1'b1) begin
            $display("FAIL %0d ns PHY RX 5th word did not set rx_ovf", $time);
            p7_err = p7_err + 1;
        end
        core_read(4'd13, w0);
        core_read(4'd13, w1);
        core_read(4'd13, w2);
        core_read(4'd13, w3);
        if (w0 !== 16'h0011 || w1 !== 16'h0022 || w2 !== 16'h0033 || w3 !== 16'h0044) begin
            $display("FAIL %0d ns PHY RX ovf corrupted FIFO %h %h %h %h", $time, w0, w1, w2, w3);
            p7_err = p7_err + 1;
        end
        if (p7_err == 0) $display("PASS promise 7 SE0 sync matcher unstuffing and RX framing");

        // ============================================================
        // PROMISE 1: crc_engine integration (manual, dir/width/poly/state,
        //            auto_crc_tx, auto_crc_rx with match_en, stuffing, priority)
        // ============================================================
        // 1-1: Verify crc_dir=0 (MSB-first) vs crc_dir=1 (LSB-first), 32-bit poly & state, crc_width
        do_reset;
        core_write(4'd5, 16'h1000); // crc_width=8, crc_dir=0
        core_write(4'd8, 16'h0007); // poly_lo
        core_write(4'd9, 16'h0000); // poly_hi
        core_write(4'd10, 16'h0000);
        core_write(4'd11, 16'h0000);
        bit_vec = 64'h1;
        run_manual_crc(bit_vec, 1, crc_lo_a, crc_hi_a);
        if (crc_lo_a !== 16'h0007 || crc_hi_a !== 16'h0000) begin
            $display("FAIL %0d ns CRC-8 dir=0 1-bit got=%h_%h exp 0000_0007", $time, crc_hi_a, crc_lo_a);
            p1_err = p1_err + 1;
        end

        // crc_dir=1 (LSB-first reflected CRC-32) with full 32-bit poly 0xEDB88320
        core_write(4'd5, 16'h0100); // crc_dir=1, crc_width=0 (32)
        core_write(4'd8, 16'h8320); // poly_lo
        core_write(4'd9, 16'hEDB8); // poly_hi
        core_write(4'd10, 16'h0000);
        core_write(4'd11, 16'h0000);
        bit_vec = 64'h1;
        run_manual_crc(bit_vec, 1, crc_lo_b, crc_hi_b);
        if (crc_lo_b !== 16'h8320 || crc_hi_b !== 16'hEDB8) begin
            $display("FAIL %0d ns CRC-32 dir=1 1-bit got=%h_%h exp EDB8_8320", $time, crc_hi_b, crc_lo_b);
            p1_err = p1_err + 1;
        end

        // Verify crc_width wiring changes result (width=8 vs width=16 for 16-bit sequence with MSB-first poly)
        core_write(4'd5, 16'h1000); // width=8, dir=0
        core_write(4'd8, 16'h1021); core_write(4'd9, 16'h0000);
        core_write(4'd10, 16'hFFFF); core_write(4'd11, 16'h0000);
        bit_vec = 64'h0000_0000_0000_A55A;
        run_manual_crc(bit_vec, 16, crc_lo_a, crc_hi_a);
        core_write(4'd5, 16'h2000); // width=16, dir=0
        core_write(4'd10, 16'hFFFF); core_write(4'd11, 16'h0000);
        run_manual_crc(bit_vec, 16, crc_lo_b, crc_hi_b);
        if (crc_lo_a === crc_lo_b) begin
            $display("FAIL %0d ns crc_width 8 vs 16 gave identical CRC %h", $time, crc_lo_a);
            p1_err = p1_err + 1;
        end

        // 1-2: auto_crc_tx matches manual crc_step_en WITH bit-stuffing (stuffed bits NOT stepped!)
        //      and with non-NRZ line encoding (NRZI-0 -> logical bits stepped, NOT encoded line bits!)
        do_reset;
        core_write(4'd5, 16'h20F3); // width=16, dir=0, WORD_BITS=15 (16 bits), STUFF_MODE=0, STUFF_LEN=3
        core_write(4'd8, 16'h1021); core_write(4'd9, 16'h0000);
        core_write(4'd10, 16'hFFFF); core_write(4'd11, 16'h0000);
        // 16-bit word 0xF1E8 sent LSB-first -> bits 0..15 of 0xF1E8 (has runs of 1s -> triggers stuffing!)
        bit_vec = 64'h0000_0000_0000_F1E8;
        run_manual_crc(bit_vec, 16, crc_lo_ref, crc_hi_ref);
        // Now reload state=0xFFFF and TX 0xF1E8 with AUTO_CRC_TX=1, NRZI-0, LSB_FIRST=1, STUFF_LEN=3
        core_write(4'd10, 16'hFFFF); core_write(4'd11, 16'h0000);
        core_write(4'd3, 16'h0010);
        core_write(4'd4, 16'h0881); // AUTO_CRC_TX=1 (bit11), LSB_FIRST=1, LINE_MODE=1 (NRZI-0)
        core_write(4'd12, 16'hF1E8);
        core_write(4'd6, 16'h0001); // TX_EN=1
        repeat (60) @(posedge clk);
        core_read(4'd10, crc_lo_got);
        core_read(4'd11, crc_hi_got);
        if (crc_lo_got !== crc_lo_ref || crc_hi_got !== crc_hi_ref) begin
            $display("FAIL %0d ns auto_crc_tx got=%h_%h exp=%h_%h",
                     $time, crc_hi_got, crc_lo_got, crc_hi_ref, crc_lo_ref);
            p1_err = p1_err + 1;
        end
        // Verify AUTO_CRC_TX=0 does NOT change CRC
        core_write(4'd6, 16'h0000);
        core_write(4'd10, 16'h1234); core_write(4'd11, 16'h5678);
        core_write(4'd4, 16'h0081); // AUTO_CRC_TX=0
        core_write(4'd12, 16'hF1E8);
        core_write(4'd6, 16'h0001);
        repeat (60) @(posedge clk);
        core_read(4'd10, crc_lo_got);
        core_read(4'd11, crc_hi_got);
        if (crc_lo_got !== 16'h1234 || crc_hi_got !== 16'h5678) begin
            $display("FAIL %0d ns AUTO_CRC_TX=0 modified CRC to %h_%h", $time, crc_hi_got, crc_lo_got);
            p1_err = p1_err + 1;
        end

        // 1-3: auto_crc_rx matches manual crc_step_en (suppressed during MATCH_EN=1, active after match, unstuffed only!)
        do_reset;
        core_write(4'd5, 16'h0173); // width=0(32), dir=1, WORD_BITS=7 (8 bits), STUFF_MODE=0, STUFF_LEN=3
        core_write(4'd8, 16'h8320); core_write(4'd9, 16'hEDB8);
        core_write(4'd10, 16'hFFFF); core_write(4'd11, 16'hFFFF);
        // Payload byte 0xF5 sent LSB-first -> 1,0,1,0,1,1,1,1 (has four 1s -> stuffed!)
        bit_vec = 64'h0000_0000_0000_00F5;
        run_manual_crc(bit_vec, 8, crc_lo_ref, crc_hi_ref);

        // Reload CRC=0xFFFFFFFF, enable MATCH_EN=1 (sync=0x5A), AUTO_CRC_RX=1, SYNC_MODE=3, LSB_FIRST=1
        core_write(4'd10, 16'hFFFF); core_write(4'd11, 16'hFFFF);
        core_write(4'd4, 16'h10E0); // AUTO_CRC_RX=1 (bit12), LSB_FIRST=1, SYNC_MODE=3
        core_write(4'd5, 16'h4173); // MATCH_EN=1, dir=1, width=0, 8 bits, STUFF_LEN=3
        core_write(4'd7, 16'hFF5A);
        core_write(4'd6, 16'h0002); // RX_EN=1
        // Send sync byte 0x5A (LSB-first) -> must NOT step CRC!
        rx_send_spi_word(16'h005A, 8, 1'b1, 1'b0, 1'b0, 1'b0);
        core_read(4'd10, crc_lo_got);
        core_read(4'd11, crc_hi_got);
        if (crc_lo_got !== 16'hFFFF || crc_hi_got !== 16'hFFFF) begin
            $display("FAIL %0d ns auto_crc_rx stepped during MATCH_EN got=%h_%h", $time, crc_hi_got, crc_lo_got);
            p1_err = p1_err + 1;
        end
        // Now send 0xF5 LSB-first with stuffed 0 after 3 ones: 1,0,1,0, 1,1,1,[0],1
        rx_send_spi_bit(1'b1, 1'b0, 1'b0, 1'b0);
        rx_send_spi_bit(1'b0, 1'b0, 1'b0, 1'b0);
        rx_send_spi_bit(1'b1, 1'b0, 1'b0, 1'b0);
        rx_send_spi_bit(1'b0, 1'b0, 1'b0, 1'b0);
        rx_send_spi_bit(1'b1, 1'b0, 1'b0, 1'b0);
        rx_send_spi_bit(1'b1, 1'b0, 1'b0, 1'b0);
        rx_send_spi_bit(1'b1, 1'b0, 1'b0, 1'b0);
        rx_send_spi_bit(1'b0, 1'b0, 1'b0, 1'b0); // stuffed 0
        rx_send_spi_bit(1'b1, 1'b0, 1'b0, 1'b0);
        core_read(4'd13, rd_val);
        core_read(4'd10, crc_lo_got);
        core_read(4'd11, crc_hi_got);
        if (rd_val !== 16'h00F5 || crc_lo_got !== crc_lo_ref || crc_hi_got !== crc_hi_ref) begin
            $display("FAIL %0d ns auto_crc_rx rd=%h crc=%h_%h exp=%h_%h",
                     $time, rd_val, crc_hi_got, crc_lo_got, crc_hi_ref, crc_lo_ref);
            p1_err = p1_err + 1;
        end

        // 1-4: crc_step_en priority over auto_crc_tx and auto_crc_rx
        // Priority over auto_crc_rx on exact RX sample cycle:
        do_reset;
        core_write(4'd5, 16'h1000); // width=8, dir=0, WORD_BITS=0 (1 bit)
        core_write(4'd8, 16'h0007); core_write(4'd9, 16'h0000);
        core_write(4'd10, 16'h0000); core_write(4'd11, 16'h0000);
        core_write(4'd4, 16'h1060); // AUTO_CRC_RX=1, SYNC_MODE=3
        core_write(4'd6, 16'h0002); // RX_EN=1
        // Send 1 bit of '0' on P2, while asserting crc_step_en=1, crc_step_bit=1 on the leading edge!
        @(negedge clk);
        pin_in = 4'b0000; pin_rise = 4'b0000; pin_fall = 4'b0000; cur_pin_in = 4'b0000;
        @(posedge clk);
        @(negedge clk);
        pin_in       = 4'b0010; // P1 rising (leading edge), P2=0 (auto_crc_rx wants to step 0!)
        pin_rise     = 4'b0010;
        pin_fall     = 4'b0000;
        cur_pin_in   = 4'b0010;
        crc_step_en  = 1'b1;
        crc_step_bit = 1'b1;    // manual step wants to step 1 -> MUST WIN!
        @(posedge clk);
        @(negedge clk);
        crc_step_en  = 1'b0;
        crc_step_bit = 1'b0;
        pin_rise     = 4'b0000;
        core_read(4'd10, crc_lo_got);
        if (crc_lo_got !== 16'h0007) begin
            $display("FAIL %0d ns crc_step_en prio over auto_crc_rx got=%h exp 0007", $time, crc_lo_got);
            p1_err = p1_err + 1;
        end

        // Priority over auto_crc_tx: 1-bit TX of '0' while crc_step_en=1, crc_step_bit=1 for 4 cycles
        // Must equal 4 manual steps of '1'!
        do_reset;
        core_write(4'd5, 16'h1000); // width=8, dir=0, WORD_BITS=0 (1 bit)
        core_write(4'd8, 16'h0007); core_write(4'd9, 16'h0000);
        core_write(4'd10, 16'h0000); core_write(4'd11, 16'h0000);
        bit_vec = 64'h0000_0000_0000_000F; // four 1s
        run_manual_crc(bit_vec, 4, crc_lo_ref, crc_hi_ref);
        core_write(4'd10, 16'h0000); core_write(4'd11, 16'h0000);
        core_write(4'd3, 16'h0010); // PERIOD=1 (1 bit takes 2 cycles)
        core_write(4'd4, 16'h0800); // AUTO_CRC_TX=1
        core_write(4'd12, 16'h0000); // logical bit 0
        core_write(4'd6, 16'h0001); // TX_EN=1
        for (j = 0; j < 4; j = j + 1) begin
            @(negedge clk);
            crc_step_en  = 1'b1;
            crc_step_bit = 1'b1;
            @(posedge clk);
        end
        @(negedge clk);
        crc_step_en  = 1'b0;
        crc_step_bit = 1'b0;
        core_read(4'd10, crc_lo_got);
        if (crc_lo_got !== crc_lo_ref) begin
            $display("FAIL %0d ns crc_step_en prio over auto_crc_tx got=%h exp=%h", $time, crc_lo_got, crc_lo_ref);
            p1_err = p1_err + 1;
        end
        if (p1_err == 0) $display("PASS promise 1 crc_engine manual auto and priority");

        // ============================================================
        // PROMISE 8: Long randomized golden-model CSR/FIFO/Status check (512 cycles)
        //            + randomized TX->RX loopback packets
        // ============================================================
        do_reset;
        m_csr3 = 16'h0010; m_csr4 = 16'h0000; m_csr5 = 16'h0000; m_csr7 = 16'h0000;
        m_tx_en = 1'b0; m_rx_en = 1'b0; m_pipe_tx = 1'b0; m_pipe_rx = 1'b0;
        m_tx_rd = 2'd0; m_tx_wr = 2'd0; m_tx_cnt = 3'd0;
        m_rx_rd = 2'd0; m_rx_wr = 2'd0; m_rx_cnt = 3'd0;
        m_rx_ovf = 1'b0; m_se0_det = 1'b0;
        rng = 32'h1357_9BDF;

        for (i = 0; i < 512; i = i + 1) begin
            rng = {rng[30:0], rng[31] ^ rng[21] ^ rng[1] ^ rng[0]};
            r_srst    = (rng[7:0] < 8'd6); // ~2.3% soft_rst
            r_cwr     = rng[8];
            r_crd     = rng[9];
            r_hwr     = rng[10];
            r_hrd     = rng[11];
            r_ext     = rng[12];
            r_pop     = rng[13];
            r_late    = rng[14];
            r_idle    = rng[15];
            r_caddr   = rng[19:16];
            r_haddr   = rng[23:20];
            r_cwdata  = {rng[15:8], rng[31:24]};
            r_hwdata  = {rng[27:20], rng[11:4]};
            r_extdata = {rng[23:16], rng[7:0]};
            r_pin     = rng[27:24];
            // Keep TX_EN=0 and RX_EN=0 in CSR6 writes during pure CSR/FIFO golden check so FIFOs are deterministic
            if (r_caddr == 4'd6) r_cwdata[1:0] = 2'b00;
            if (r_haddr == 4'd6) r_hwdata[1:0] = 2'b00;
            // When both core and host write in same cycle, make them same-address collision (contract: core beats host)
            if (r_cwr && r_hwr) r_haddr = r_caddr;
            // Avoid unspecified simultaneous flush+ext_push or full/empty simultaneous push+pop
            eff_wr    = (r_cwr && r_caddr == 4'd6) || (!r_cwr && r_hwr && r_haddr == 4'd6);
            eff_wdata = (r_cwr && r_caddr == 4'd6) ? r_cwdata : r_hwdata;
            if (eff_wr && eff_wdata[3]) r_ext = 1'b0;
            rx_push_en = (r_cwr && r_caddr == 4'd13) || (!r_cwr && r_hwr && r_haddr == 4'd13);
            if (rx_push_en && (m_rx_cnt == 3'd4 || m_rx_cnt == 3'd0)) begin
                r_pop = 1'b0;
                if (r_caddr == 4'd13) r_crd = 1'b0;
                if (r_haddr == 4'd13) r_hrd = 1'b0;
            end
            m_clr_late = (!r_srst) && eff_wr && eff_wdata[5];

            @(negedge clk);
            soft_rst       = r_srst;
            core_csr_wr    = r_cwr;
            core_csr_rd    = r_crd;
            core_csr_addr  = r_caddr;
            core_csr_wdata = r_cwdata;
            host_csr_wr    = r_hwr;
            host_csr_rd    = r_hrd;
            host_csr_addr  = r_haddr;
            host_csr_wdata = r_hwdata;
            tx_ext_push    = r_ext;
            tx_ext_data    = r_extdata;
            rx_pipe_pop    = r_pop;
            late_flag      = r_late;
            idle_p0        = r_idle;
            pin_in         = r_pin;
            pin_rise       = r_pin & (~cur_pin_in);
            pin_fall       = (~r_pin) & cur_pin_in;
            cur_pin_in     = r_pin;
            #4;

            // Check combinational outputs BEFORE posedge
            if (^phy_status === 1'bx || ^core_csr_rdata === 1'bx || ^host_csr_rdata === 1'bx ||
                ^rx_head === 1'bx || clr_late === 1'bx || pipe_tx_en === 1'bx || pipe_rx_en === 1'bx ||
                phy_p0_drv === 1'bx || phy_p1_drv === 1'bx) begin
                $display("FAIL %0d ns rand cyc=%0d X/Z detected", $time, i);
                p8_err = p8_err + 1;
            end
            m_exp_head = (m_rx_cnt > 3'd0) ? m_rx_fifo[m_rx_rd] : 16'h0000;
            if (rx_head !== m_exp_head) begin
                $display("FAIL %0d ns rand cyc=%0d rx_head=%h exp=%h", $time, i, rx_head, m_exp_head);
                p8_err = p8_err + 1;
            end
            if (!r_srst && (clr_late !== m_clr_late)) begin
                $display("FAIL %0d ns rand cyc=%0d clr_late=%b exp=%b", $time, i, clr_late, m_clr_late);
                p8_err = p8_err + 1;
            end
            if (pipe_tx_en !== m_pipe_tx || pipe_rx_en !== m_pipe_rx) begin
                $display("FAIL %0d ns rand cyc=%0d pipe=%b%b exp=%b%b", $time, i, pipe_tx_en, pipe_rx_en, m_pipe_tx, m_pipe_rx);
                p8_err = p8_err + 1;
            end
            if (phy_status[0] !== (m_tx_cnt != 3'd0) ||
                phy_status[1] !== (m_tx_cnt == 3'd4) ||
                phy_status[2] !== (m_tx_cnt == 3'd0) ||
                phy_status[3] !== (m_rx_cnt == 3'd0) ||
                phy_status[4] !== (m_rx_cnt == 3'd4) ||
                phy_status[9] !== m_rx_ovf) begin
                $display("FAIL %0d ns rand cyc=%0d status=%b txc=%0d rxc=%0d ovf=%b",
                         $time, i, phy_status, m_tx_cnt, m_rx_cnt, m_rx_ovf);
                p8_err = p8_err + 1;
            end
            // Check core_csr_rdata when reading CSR 0..7, 12..15
            if (r_crd) begin
                case (r_caddr)
                    4'd3:  m_exp_crd = m_csr3;
                    4'd4:  m_exp_crd = m_csr4;
                    4'd5:  m_exp_crd = m_csr5;
                    4'd6:  m_exp_crd = {m_rx_cnt, r_late, m_rx_ovf, 1'b0, 1'b0, 1'b0, 1'b0,
                                        (m_rx_cnt == 3'd4), (m_rx_cnt == 3'd0),
                                        (m_tx_cnt == 3'd0), (m_tx_cnt == 3'd4),
                                        (m_tx_cnt != 3'd0), 1'b0, 1'b0};
                    4'd7:  m_exp_crd = m_csr7;
                    4'd12: m_exp_crd = {13'd0, m_tx_cnt};
                    4'd13: m_exp_crd = m_exp_head;
                    default: m_exp_crd = 16'h0000;
                endcase
                if (r_caddr < 4'd8 || r_caddr >= 4'd12) begin
                    if (core_csr_rdata !== m_exp_crd) begin
                        $display("FAIL %0d ns rand cyc=%0d core_rd[%0d]=%h exp=%h",
                                 $time, i, r_caddr, core_csr_rdata, m_exp_crd);
                        p8_err = p8_err + 1;
                    end
                end
            end
            // Check host_csr_rdata when reading CSR 0..7, 12..15
            if (r_hrd) begin
                case (r_haddr)
                    4'd3:  m_exp_hrd = m_csr3;
                    4'd4:  m_exp_hrd = m_csr4;
                    4'd5:  m_exp_hrd = m_csr5;
                    4'd6:  m_exp_hrd = {m_rx_cnt, r_late, m_rx_ovf, 1'b0, 1'b0, 1'b0, 1'b0,
                                        (m_rx_cnt == 3'd4), (m_rx_cnt == 3'd0),
                                        (m_tx_cnt == 3'd0), (m_tx_cnt == 3'd4),
                                        (m_tx_cnt != 3'd0), 1'b0, 1'b0};
                    4'd7:  m_exp_hrd = m_csr7;
                    4'd12: m_exp_hrd = {13'd0, m_tx_cnt};
                    4'd13: m_exp_hrd = m_exp_head;
                    default: m_exp_hrd = 16'h0000;
                endcase
                if (r_haddr < 4'd8 || r_haddr >= 4'd12) begin
                    if (host_csr_rdata !== m_exp_hrd) begin
                        $display("FAIL %0d ns rand cyc=%0d host_rd[%0d]=%h exp=%h",
                                 $time, i, r_haddr, host_csr_rdata, m_exp_hrd);
                        p8_err = p8_err + 1;
                    end
                end
            end

            @(posedge clk);

            // Update golden model state
            if (r_srst) begin
                m_csr3 = 16'h0010; m_csr4 = 16'h0000; m_csr5 = 16'h0000; m_csr7 = 16'h0000;
                m_pipe_tx = 1'b0; m_pipe_rx = 1'b0;
                m_tx_rd = 2'd0; m_tx_wr = 2'd0; m_tx_cnt = 3'd0;
                m_rx_rd = 2'd0; m_rx_wr = 2'd0; m_rx_cnt = 3'd0;
                m_rx_ovf = 1'b0;
            end else begin
                // CSR writes: only allow non-colliding different-addr if we don't assume dual-write;
                // wait: to stay 100% compatible with either single-port or per-reg CSR write mux,
                // only drive host_csr_wr on same addr OR when !core_csr_wr!
                // Wait: above we drove both freely -> let's handle exact model next cycle by gating below!
                if (r_cwr && r_caddr == 4'd3) m_csr3 = r_cwdata;
                else if (r_hwr && r_haddr == 4'd3 && !r_cwr) m_csr3 = r_hwdata;

                if (r_cwr && r_caddr == 4'd4) m_csr4 = r_cwdata;
                else if (r_hwr && r_haddr == 4'd4 && !r_cwr) m_csr4 = r_hwdata;

                if (r_cwr && r_caddr == 4'd5) m_csr5 = {1'b0, r_cwdata[14:0]};
                else if (r_hwr && r_haddr == 4'd5 && !r_cwr) m_csr5 = {1'b0, r_hwdata[14:0]};

                if (r_cwr && r_caddr == 4'd7) m_csr7 = r_cwdata;
                else if (r_hwr && r_haddr == 4'd7 && !r_cwr) m_csr7 = r_hwdata;

                // CSR 6 control writes
                eff_wr = (r_cwr && r_caddr == 4'd6) || (!r_cwr && r_hwr && r_haddr == 4'd6);
                eff_wdata = (r_cwr && r_caddr == 4'd6) ? r_cwdata : r_hwdata;
                if (eff_wr) begin
                    m_pipe_tx = eff_wdata[6];
                    m_pipe_rx = eff_wdata[7];
                    if (eff_wdata[5]) m_rx_ovf = 1'b0;
                    if (eff_wdata[3]) begin m_tx_rd = 2'd0; m_tx_wr = 2'd0; m_tx_cnt = 3'd0; end
                    if (eff_wdata[4]) begin m_rx_rd = 2'd0; m_rx_wr = 2'd0; m_rx_cnt = 3'd0; end
                end

                // TX FIFO push (if not flushed)
                if (!(eff_wr && eff_wdata[3])) begin
                    tx_push_en = 1'b0; tx_push_val = 16'd0;
                    if (r_cwr && r_caddr == 4'd12) begin
                        tx_push_en = 1'b1; tx_push_val = r_cwdata;
                    end else if (r_ext) begin
                        tx_push_en = 1'b1; tx_push_val = r_extdata;
                    end else if (r_hwr && r_haddr == 4'd12 && !r_cwr) begin
                        tx_push_en = 1'b1; tx_push_val = r_hwdata;
                    end
                    if (tx_push_en && m_tx_cnt < 3'd4) begin
                        m_tx_fifo[m_tx_wr] = tx_push_val;
                        m_tx_wr = m_tx_wr + 2'd1;
                        m_tx_cnt = m_tx_cnt + 3'd1;
                    end
                end

                // RX FIFO push & pop (if not flushed)
                if (!(eff_wr && eff_wdata[4])) begin
                    rx_push_en = 1'b0; rx_push_val = 16'd0;
                    if (r_cwr && r_caddr == 4'd13) begin
                        rx_push_en = 1'b1; rx_push_val = r_cwdata;
                    end else if (r_hwr && r_haddr == 4'd13 && !r_cwr) begin
                        rx_push_en = 1'b1; rx_push_val = r_hwdata;
                    end
                    rx_pop_en = (r_crd && r_caddr == 4'd13) || r_pop || (r_hrd && r_haddr == 4'd13);
                    if (rx_push_en && rx_pop_en && m_rx_cnt > 3'd0 && m_rx_cnt < 3'd4) begin
                        m_rx_fifo[m_rx_wr] = rx_push_val;
                        m_rx_wr = m_rx_wr + 2'd1;
                        m_rx_rd = m_rx_rd + 2'd1;
                    end else begin
                        if (rx_push_en) begin
                            if (m_rx_cnt < 3'd4) begin
                                m_rx_fifo[m_rx_wr] = rx_push_val;
                                m_rx_wr = m_rx_wr + 2'd1;
                                m_rx_cnt = m_rx_cnt + 3'd1;
                            end else if (!rx_pop_en) begin
                                m_rx_ovf = 1'b1;
                            end
                        end
                        if (rx_pop_en && m_rx_cnt > 3'd0) begin
                            m_rx_rd = m_rx_rd + 2'd1;
                            m_rx_cnt = m_rx_cnt - 3'd1;
                        end
                    end
                end
            end
        end
        clear_inputs;

        // Randomized TX->RX loopback packets (8 random frames across NRZ/NRZI-0/NRZI-1/Manchester)
        for (i = 0; i < 8; i = i + 1) begin
            do_reset;
            rng = {rng[30:0], rng[31] ^ rng[21] ^ rng[1] ^ rng[0]};
            if (i[1:0] == 2'd3) begin
                // Manchester + SYNC_MODE=2 requires EFF_PERIOD >= 3 (base_limit >= 2)
                core_write(4'd3, {8'd0, (4'd3 + {2'd0, rng[2:1]}), rng[5:4], 2'b00});
                // Manchester + SYNC_MODE=2, CPOL=rng[6], RX_ON_P0=1, LSB=rng[0]
                core_write(4'd4, {1'b0, 1'b1, 5'd0, rng[6], rng[0], 2'd2, 2'd0, 3'd3});
                core_write(4'd5, 16'h4070); // MATCH_EN=1, 8 bits
                core_write(4'd7, 16'hFF5A);
                core_write(4'd12, 16'h0000); // preamble bit(s) for CDR lock
                core_write(4'd12, 16'h005A);
                w0 = {8'd0, rng[15:8]};
                w1 = {8'd0, rng[23:16]};
                core_write(4'd12, w0);
                core_write(4'd12, w1);
                @(negedge clk);
                idle_p0    = ~rng[6]; // matches sym0 of bit 0 so first edge is mid-bit
                cur_pin_in = {3'b000, ~rng[6]};
                pin_in     = cur_pin_in;
                @(posedge clk);
                core_write(4'd6, 16'h0003);
                run_loopback(480, 1'b1, 1'b0);
            end else begin
                // NRZ/NRZI-0/NRZI-1 + SYNC_MODE=1, period in 2..5, frac in {0,4,8,12}, RX_ON_P0=1, LSB=rng[0]
                core_write(4'd3, {8'd0, (4'd2 + {2'd0, rng[2:1]}), rng[5:4], 2'b00});
                core_write(4'd4, {1'b0, 1'b1, 6'd0, rng[0], 2'd1, 2'd0, 1'b0, i[1:0]});
                core_write(4'd5, 16'h4074); // MATCH_EN=1, 8 bits, STUFF_LEN=4
                core_write(4'd7, 16'hFF5A); // final bit is 0 in both MSB-first and LSB-first
                core_write(4'd12, 16'h005A);
                w0 = {8'd0, rng[15:8]};
                w1 = {8'd0, rng[23:16]};
                core_write(4'd12, w0);
                core_write(4'd12, w1);
                @(negedge clk);
                idle_p0    = 1'b0; // matches reset rx_prev_sym == 0
                cur_pin_in = 4'b0000;
                pin_in     = 4'b0000;
                @(posedge clk);
                core_write(4'd6, 16'h0003);
                run_loopback(420, 1'b1, 1'b0);
            end
            core_read(4'd13, rd_val);
            core_read(4'd13, rd_val2);
            if (rd_val !== w0 || rd_val2 !== w1) begin
                $display("FAIL %0d ns rand loopback i=%0d lm=%0d got=%h,%h exp=%h,%h",
                         $time, i, i[1:0], rd_val, rd_val2, w0, w1);
                p8_err = p8_err + 1;
            end
        end
        if (p8_err == 0) $display("PASS promise 8 random golden model and loopback");

        $finish;
    end
endmodule
