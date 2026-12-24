`timescale 1ns/1ps

module lane_tb;
    reg         clk;
    reg         rst_n;
    reg         soft_rst;
    reg         run_en;
    reg         host_pc_wr;
    reg  [8:0]  host_pc_wdata;
    wire [8:0]  pc_out;
    wire        halted_pulse;
    wire        sw_irq_pulse;
    reg         host_imem_en;
    reg         host_imem_we;
    reg  [8:0]  host_imem_addr;
    reg  [15:0] host_imem_wdata;
    wire [15:0] host_imem_rdata;
    reg         host_csr_rd;
    reg         host_csr_wr;
    reg  [3:0]  host_csr_addr;
    reg  [15:0] host_csr_wdata;
    wire [15:0] host_csr_rdata;
    reg  [15:0] time_now;
    reg  [3:0]  pin_in;
    wire [15:0] pin_map;
    wire [3:0]  pin_out;
    wire [3:0]  pin_oe;
    wire        tx_busy;
    wire        tx_full;
    wire        rx_empty;
    wire        pipe_tx_en;
    wire        pipe_rx_en;
    wire [15:0] rx_head;
    reg         rx_pipe_pop;
    reg         tx_ext_push;
    reg  [15:0] tx_ext_data;
    wire        pkt_req;
    wire        pkt_we;
    wire [8:0]  pkt_addr;
    wire [15:0] pkt_wdata;
    reg         pkt_ack;
    reg  [15:0] pkt_rdata;
    wire        send_req;
    wire [1:0]  send_dst;
    wire [15:0] send_data;
    reg         send_ack;
    wire        trig_req;
    wire [1:0]  trig_dst;
    reg         trig_set;

    lane dut (
        .clk             (clk),
        .rst_n           (rst_n),
        .soft_rst        (soft_rst),
        .run_en          (run_en),
        .host_pc_wr      (host_pc_wr),
        .host_pc_wdata   (host_pc_wdata),
        .pc_out          (pc_out),
        .halted_pulse    (halted_pulse),
        .sw_irq_pulse    (sw_irq_pulse),
        .host_imem_en    (host_imem_en),
        .host_imem_we    (host_imem_we),
        .host_imem_addr  (host_imem_addr),
        .host_imem_wdata (host_imem_wdata),
        .host_imem_rdata (host_imem_rdata),
        .host_csr_rd     (host_csr_rd),
        .host_csr_wr     (host_csr_wr),
        .host_csr_addr   (host_csr_addr),
        .host_csr_wdata  (host_csr_wdata),
        .host_csr_rdata  (host_csr_rdata),
        .time_now        (time_now),
        .pin_in          (pin_in),
        .pin_map         (pin_map),
        .pin_out         (pin_out),
        .pin_oe          (pin_oe),
        .tx_busy         (tx_busy),
        .tx_full         (tx_full),
        .rx_empty        (rx_empty),
        .pipe_tx_en      (pipe_tx_en),
        .pipe_rx_en      (pipe_rx_en),
        .rx_head         (rx_head),
        .rx_pipe_pop     (rx_pipe_pop),
        .tx_ext_push     (tx_ext_push),
        .tx_ext_data     (tx_ext_data),
        .pkt_req         (pkt_req),
        .pkt_we          (pkt_we),
        .pkt_addr        (pkt_addr),
        .pkt_wdata       (pkt_wdata),
        .pkt_ack         (pkt_ack),
        .pkt_rdata       (pkt_rdata),
        .send_req        (send_req),
        .send_dst        (send_dst),
        .send_data       (send_data),
        .send_ack        (send_ack),
        .trig_req        (trig_req),
        .trig_dst        (trig_dst),
        .trig_set        (trig_set)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    initial begin
        #2000000;
        $display("FAIL %0d ns timeout", $time);
        $finish;
    end

    // =========================================================================
    // Instruction encoder functions (strict Verilog-2001)
    // =========================================================================
    function [15:0] ins_alu;
        input [1:0] rd;
        input [1:0] rs;
        input [3:0] fn;
        input [3:0] imm4;
        begin
            ins_alu = {4'h0, rd, rs, fn, imm4};
        end
    endfunction

    function [15:0] ins_ldi;
        input [1:0] rd;
        input [1:0] hi;
        input [7:0] imm8;
        begin
            ins_ldi = {4'h1, rd, hi, imm8};
        end
    endfunction

    function [15:0] ins_time;
        input [1:0] rd;
        input [1:0] mode;
        input [7:0] imm8;
        begin
            ins_time = {4'h2, rd, mode, imm8};
        end
    endfunction

    function [15:0] ins_pin;
        input       at_dl;
        input       is_oe;
        input [1:0] pmode;
        input [3:0] mask;
        input [3:0] val;
        begin
            ins_pin = {4'h3, at_dl, is_oe, pmode, mask, val};
        end
    endfunction

    function [15:0] ins_wait_ev;
        input       to_en;
        input [1:0] pol;
        input [3:0] src;
        input [4:0] opt;
        begin
            ins_wait_ev = {4'h4, to_en, pol, src, opt};
        end
    endfunction

    function [15:0] ins_csr_r;
        input [1:0] rd;
        input [3:0] csr;
        begin
            ins_csr_r = {4'h5, rd, 2'b00, csr, 4'b0000};
        end
    endfunction

    function [15:0] ins_csr_w;
        input [1:0] rs;
        input       imm_en;
        input [3:0] csr;
        input [3:0] imm4;
        begin
            ins_csr_w = {4'h6, rs, imm_en, 1'b0, csr, imm4};
        end
    endfunction

    function [15:0] ins_pkt;
        input       is_wr;
        input       auto_inc;
        input [1:0] rd;
        input [1:0] addr_r;
        begin
            ins_pkt = {4'h7, is_wr, auto_inc, rd, addr_r, 6'b000000};
        end
    endfunction

    function [15:0] ins_fifo;
        input [1:0] fn;
        input [1:0] rd;
        input [1:0] tgt;
        input [5:0] imm6;
        begin
            ins_fifo = {4'h8, fn, rd, tgt, imm6};
        end
    endfunction

    function [15:0] ins_jmp;
        input [8:0] addr;
        begin
            ins_jmp = {4'h9, 3'b000, addr};
        end
    endfunction

    function [15:0] ins_call;
        input [8:0] addr;
        begin
            ins_call = {4'hA, 3'b000, addr};
        end
    endfunction

    function [15:0] ins_sys;
        input [1:0] fn;
        begin
            ins_sys = {4'hB, fn, 10'd0};
        end
    endfunction

    function [15:0] ins_bcc;
        input [2:0] cond;
        input [8:0] off9;
        begin
            ins_bcc = {4'hC, cond, off9};
        end
    endfunction

    function [15:0] ins_djnz;
        input [1:0] rd;
        input [8:0] addr;
        begin
            ins_djnz = {4'hD, rd, 1'b0, addr};
        end
    endfunction

    function [15:0] ins_bpin;
        input [1:0] pin;
        input       pol;
        input [8:0] addr;
        begin
            ins_bpin = {4'hE, pin, pol, addr};
        end
    endfunction

    function [15:0] ins_bstat;
        input [2:0] flag;
        input [8:0] addr;
        begin
            ins_bstat = {4'hF, flag, addr};
        end
    endfunction

    function [31:0] crc_step_ref;
        input [31:0] st_in;
        input [31:0] poly_in;
        input        dir;
        input [4:0]  width;
        input        bit_in;
        reg          fb;
        reg [31:0]   mask;
        begin
            if (dir) begin
                fb = st_in[0] ^ bit_in;
                crc_step_ref = {1'b0, st_in[31:1]} ^ (fb ? poly_in : 32'd0);
            end else begin
                fb = st_in[width] ^ bit_in;
                mask = 32'hFFFF_FFFF >> (5'd31 - width);
                crc_step_ref = ({st_in[30:0], 1'b0} ^ (fb ? poly_in : 32'd0)) & mask;
            end
        end
    endfunction

    function [15:0] crc16_byte;
        input [15:0] st_in;
        input [7:0]  din;
        integer k_i;
        reg [15:0] st;
        reg fb;
        begin
            st = st_in;
            for (k_i = 0; k_i < 8; k_i = k_i + 1) begin
                fb = st[0] ^ din[k_i];
                st = {1'b0, st[15:1]} ^ (fb ? 16'hA001 : 16'h0000);
            end
            crc16_byte = st;
        end
    endfunction

    // =========================================================================
    // Module-scope variables (strict Verilog-2001)
    // =========================================================================
    integer i, j, k, batch;
    integer errs;
    integer cyc;
    integer seed;
    reg        got_halt;
    reg [15:0] rd_val;
    reg [15:0] rd_val2;
    reg [15:0] exp_val;
    reg [15:0] rand_val;
    reg [8:0]  r_addr;
    reg [3:0]  r_csr;
    reg [15:0] model_mem [0:511];
    reg [8:0]  addr_list [0:12];
    reg [3:0]  rw_csr_list [0:8];
    reg [15:0] exp_crc;
    reg [31:0] crc32_ref;
    reg [31:0] crc32_got;
    reg [15:0] crc_lo_got, crc_hi_got;
    reg [15:0] w0, w1, w2, w3;
    reg [127:0] exp_syms;
    reg [15:0] cap_words [0:3];
    integer    cap_cnt;
    reg [15:0] spi_tx_word, spi_slave_word, spi_rx_cap;
    reg        prev_sck, cur_sck, lead_edge, trail_edge;
    integer    spi_rx_idx, spi_tx_idx;
    reg        saw_irq;
    reg        saw_pkt_wr;
    reg        saw_pkt_rd;
    reg        saw_send1;
    reg        saw_send2;
    reg        saw_trig1;
    reg        saw_trig2;
    reg        saw_pin_at_early;
    reg        saw_pin_at_exact;
    reg        saw_tx_active_empty;
    integer    stall_cnt;
    integer    run_iter;
    reg [15:0] prog_copy [0:35];
    integer    prog_len;
    reg [15:0] saved_val;
    reg [8:0]  tmp_addr;
    reg [7:0]  ascii_123456789 [0:8];
    reg [7:0]  b_tmp;
    reg [3:0]  cur_pin_in;

    // Random Host CSR / FIFO / Pin-Override golden model (Promise 3)
    reg [15:0] ph_csr0, ph_csr1, ph_csr3, ph_csr4, ph_csr5, ph_csr7;
    reg [15:0] ph_csr8, ph_csr9, ph_csr10, ph_csr11, ph_csr14;
    reg [3:0]  ph_pin_prev, ph_rise_st, ph_fall_st;
    reg        ph_pipe_tx, ph_pipe_rx;
    reg [15:0] ph_tx_fifo [0:3];
    reg [15:0] ph_rx_fifo [0:3];
    reg [1:0]  ph_tx_rd, ph_tx_wr, ph_rx_rd, ph_rx_wr;
    reg [2:0]  ph_tx_cnt, ph_rx_cnt;
    reg [31:0] ph_rng;
    reg        r_srst, r_hwr, r_hrd, r_ext, r_pop;
    reg [3:0]  r_haddr, r_pin;
    reg [15:0] r_hwdata, r_extdata;
    reg [15:0] ph_exp_hrd, ph_exp_head;
    reg        ph_p0_drv, ph_p1_drv, ph_p0_val, ph_p0_oe, ph_p1_val, ph_p1_oe;
    reg [3:0]  ph_exp_out, ph_exp_oe;
    reg [3:0]  ph_pr, ph_pf, ph_clr_r, ph_clr_f;
    reg        ph_tx_push_en, ph_rx_push_en, ph_rx_pop_en;
    reg [15:0] ph_tx_push_val;

    // Randomized lane_core + IMEM + Host CSR golden model (Promise 6b)
    reg [8:0]  m_pc;
    reg [15:0] m_r [0:3];
    reg [15:0] m_dl;
    reg [15:0] m_stamp;
    reg        m_z, m_c, m_n, m_late;
    reg [1:0]  m_sp;
    reg [8:0]  m_stack [0:3];
    reg        m_trig;
    reg [15:0] m_pin_map;
    reg [3:0]  m_gpio_out, m_gpio_oe;
    reg [3:0]  m_pin_prev, m_rise_st, m_fall_st;
    reg [1:0]  m_state;
    reg        m_stalled_prev;
    reg        m_halted_pulse, m_sw_irq_pulse;
    reg [15:0] m_imem_dout;
    reg [15:0] gen_inst;

    // Combinational outputs / scratch for mc_comb & mc_seq
    reg        e_imem_ren;
    reg [8:0]  e_imem_addr;
    reg [3:0]  e_pin_rise, e_pin_fall;
    reg [15:0] e_host_csr_rdata;
    reg        e_pkt_req, e_pkt_we;
    reg [8:0]  e_pkt_addr;
    reg [15:0] e_pkt_wdata;
    reg        e_send_req;
    reg [1:0]  e_send_dst;
    reg [15:0] e_send_data;
    reg        e_trig_req;
    reg [1:0]  e_trig_dst;

    reg [3:0]  mc_op, mc_fn, mc_imm4, mc_mask, mc_val, mc_src, mc_csr;
    reg [1:0]  mc_rd, mc_rs, mc_hi, mc_mode, mc_pmode, mc_pol, mc_addr_r, mc_f8, mc_tgt;
    reg [7:0]  mc_imm8;
    reg [4:0]  mc_opt;
    reg [5:0]  mc_imm6;
    reg [8:0]  mc_addr9, mc_off9, mc_pc_next;
    reg [2:0]  mc_cond, mc_flag;
    reg        mc_at_dl, mc_is_oe, mc_to_en, mc_imm_en, mc_is_wr, mc_auto_inc, mc_pol1;
    reg [15:0] mc_diff, mc_rrd, mc_rrs, mc_raddr, mc_rval, mc_r98;
    reg        mc_dl_reached, mc_already_late;
    reg        mc_stall, mc_do_halt, mc_do_irq, mc_ev_hit;
    reg        mc_clr_trig, mc_clr_late;
    reg        mc_lane_csr_wr;
    reg [3:0]  mc_lane_csr_waddr;
    reg [15:0] mc_lane_csr_wdata, mc_csr_wval, mc_csr_rval;
    reg [15:0] mc_res, mc_next_cnt;
    reg [16:0] mc_add_tmp;
    reg [3:0]  mc_sh;
    reg [8:0]  mc_old_pc;
    reg [15:0] mc_old_pin_map, mc_old_dl;
    reg [3:0]  mc_old_gpio_out, mc_old_gpio_oe, mc_old_rise_st, mc_old_fall_st;
    reg        mc_old_late, mc_old_stalled_prev;
    reg [3:0]  mc_clr_r, mc_clr_f;
    integer    mc_bit;

    // =========================================================================
    // Helper tasks
    // =========================================================================
    task idle_inputs;
        begin
            soft_rst        = 1'b0;
            run_en          = 1'b0;
            host_pc_wr      = 1'b0;
            host_pc_wdata   = 9'd0;
            host_imem_en    = 1'b0;
            host_imem_we    = 1'b0;
            host_imem_addr  = 9'd0;
            host_imem_wdata = 16'd0;
            host_csr_rd     = 1'b0;
            host_csr_wr     = 1'b0;
            host_csr_addr   = 4'd0;
            host_csr_wdata  = 16'd0;
            time_now        = 16'd0;
            pin_in          = 4'd0;
            cur_pin_in      = 4'd0;
            rx_pipe_pop     = 1'b0;
            tx_ext_push     = 1'b0;
            tx_ext_data     = 16'd0;
            pkt_ack         = 1'b0;
            pkt_rdata       = 16'd0;
            send_ack        = 1'b0;
            trig_set        = 1'b0;
        end
    endtask

    task do_hard_reset;
        begin
            @(negedge clk);
            idle_inputs;
            rst_n = 1'b0;
            repeat (2) @(posedge clk);
            @(negedge clk);
            rst_n = 1'b1;
            #4;
        end
    endtask

    task do_soft_reset;
        begin
            @(negedge clk);
            run_en          = 1'b0;
            host_pc_wr      = 1'b0;
            host_imem_en    = 1'b0;
            host_imem_we    = 1'b0;
            host_csr_rd     = 1'b0;
            host_csr_wr     = 1'b0;
            rx_pipe_pop     = 1'b0;
            tx_ext_push     = 1'b0;
            pkt_ack         = 1'b0;
            send_ack        = 1'b0;
            trig_set        = 1'b0;
            pin_in          = 4'd0;
            cur_pin_in      = 4'd0;
            soft_rst        = 1'b1;
            @(posedge clk);
            @(negedge clk);
            soft_rst        = 1'b0;
            #4;
        end
    endtask

    task set_pc;
        input [8:0] pc_val;
        begin
            @(negedge clk);
            host_pc_wr    = 1'b1;
            host_pc_wdata = pc_val;
            @(posedge clk);
            @(negedge clk);
            host_pc_wr    = 1'b0;
            #4;
        end
    endtask

    task imem_write;
        input [8:0]  addr;
        input [15:0] data;
        begin
            @(negedge clk);
            host_imem_en    = 1'b1;
            host_imem_we    = 1'b1;
            host_imem_addr  = addr;
            host_imem_wdata = data;
            @(posedge clk);
            @(negedge clk);
            host_imem_en    = 1'b0;
            host_imem_we    = 1'b0;
            #4;
        end
    endtask

    task imem_read;
        input  [8:0]  addr;
        output [15:0] data;
        begin
            @(negedge clk);
            host_imem_en    = 1'b1;
            host_imem_we    = 1'b0;
            host_imem_addr  = addr;
            @(posedge clk);
            @(negedge clk);
            host_imem_en    = 1'b0;
            #4;
            data = host_imem_rdata;
        end
    endtask

    task csr_write;
        input [3:0]  addr;
        input [15:0] data;
        begin
            @(negedge clk);
            host_csr_wr    = 1'b1;
            host_csr_rd    = 1'b0;
            host_csr_addr  = addr;
            host_csr_wdata = data;
            @(posedge clk);
            @(negedge clk);
            host_csr_wr    = 1'b0;
            #4;
        end
    endtask

    task csr_read;
        input  [3:0]  addr;
        output [15:0] data;
        begin
            @(negedge clk);
            host_csr_rd   = 1'b1;
            host_csr_wr   = 1'b0;
            host_csr_addr = addr;
            #4;
            data = host_csr_rdata;
            @(posedge clk);
            @(negedge clk);
            host_csr_rd   = 1'b0;
            #4;
        end
    endtask

    task csr_peek;
        input  [3:0]  addr;
        output [15:0] data;
        begin
            @(negedge clk);
            host_csr_rd   = 1'b0;
            host_csr_wr   = 1'b0;
            host_csr_addr = addr;
            #4;
            data = host_csr_rdata;
        end
    endtask

    task step_pin;
        input [3:0] new_pin;
        begin
            @(negedge clk);
            pin_in     = new_pin;
            cur_pin_in = new_pin;
            @(posedge clk);
        end
    endtask

    task hold_pin_cycles;
        input [3:0]   new_pin;
        input integer ncyc;
        integer c;
        begin
            for (c = 0; c < ncyc; c = c + 1) begin
                step_pin(new_pin);
            end
        end
    endtask

    // Capture N 16-bit MSB-first words transmitted on P0 with SCK on P1 (PIN_DRIVE=3, CPOL=0, CPHA=0)
    task capture_spi0_words;
        input integer nwords;
        input integer max_cyc;
        integer c, bit_cnt, w_idx;
        reg p_sck, c_sck;
        reg [15:0] cur_w;
        begin
            cap_cnt = 0;
            bit_cnt = 0;
            w_idx   = 0;
            cur_w   = 16'd0;
            p_sck   = 1'b0;
            for (c = 0; c < max_cyc; c = c + 1) begin
                @(negedge clk);
                #4;
                c_sck = pin_out[1];
                if (!p_sck && c_sck && w_idx < nwords) begin
                    cur_w   = {cur_w[14:0], pin_out[0]};
                    bit_cnt = bit_cnt + 1;
                    if (bit_cnt == 16) begin
                        cap_words[w_idx] = cur_w;
                        w_idx   = w_idx + 1;
                        cap_cnt = w_idx;
                        bit_cnt = 0;
                        cur_w   = 16'd0;
                    end
                end
                p_sck = c_sck;
                @(posedge clk);
                if (w_idx == nwords && tx_busy === 1'b0) c = max_cyc;
            end
        end
    endtask

    task rx_send_spi_bit;
        input bval;
        input cpol;
        input cpha;
        input use_p0;
        reg [3:0] pv;
        begin
            pv = cur_pin_in;
            if (cpha == 1'b0) begin
                pv[1] = cpol;
                if (use_p0) begin pv[0] = bval; pv[2] = ~bval; end
                else        begin pv[2] = bval; pv[0] = ~bval; end
                step_pin(pv);
                pv[1] = ~cpol;
                step_pin(pv);
                if (use_p0) begin pv[0] = ~bval; pv[2] = bval; end
                else        begin pv[2] = ~bval; pv[0] = bval; end
                step_pin(pv);
                pv[1] = cpol;
                step_pin(pv);
            end else begin
                pv[1] = cpol;
                if (use_p0) begin pv[0] = ~bval; pv[2] = bval; end
                else        begin pv[2] = ~bval; pv[0] = bval; end
                step_pin(pv);
                pv[1] = ~cpol;
                step_pin(pv);
                if (use_p0) begin pv[0] = bval; pv[2] = ~bval; end
                else        begin pv[2] = bval; pv[0] = ~bval; end
                step_pin(pv);
                pv[1] = cpol;
                step_pin(pv);
            end
        end
    endtask

    task rx_send_spi_word;
        input [15:0]  word;
        input integer nbits;
        input         lsb_first;
        input         cpol;
        input         cpha;
        input         use_p0;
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

    task verify_tx_symbols;
        input integer init_cnt;
        input integer num_syms;
        input [127:0] syms;
        input integer eff_period;
        input [3:0]   frac_val;
        input [1:0]   pdrive;
        input [3:0]   exp_gpio_out;
        input [3:0]   exp_gpio_oe;
        input integer err_tag;
        integer s_idx, sub_c, lim, wait_c;
        reg [3:0] f_acc;
        reg [4:0] f_sum;
        reg       started;
        reg       exp_s;
        reg [3:0] exp_out, exp_oe;
        begin
            started = 1'b0;
            wait_c  = 0;
            while (!started && wait_c < 20) begin
                @(negedge clk);
                host_csr_rd   = 1'b0;
                host_csr_wr   = 1'b0;
                host_csr_addr = 4'd12;
                #4;
                if (host_csr_rdata[2:0] < init_cnt[2:0]) begin
                    started = 1'b1;
                end else begin
                    @(posedge clk);
                    wait_c = wait_c + 1;
                end
            end
            if (!started) begin
                $display("FAIL %0d ns p4 TX did not start tag=%0d", $time, err_tag);
                errs = errs + 1;
            end else begin
                f_acc = 4'd0;
                lim   = eff_period - 1;
                for (s_idx = 0; s_idx < num_syms; s_idx = s_idx + 1) begin
                    exp_s   = syms[s_idx];
                    exp_out = exp_gpio_out;
                    exp_oe  = exp_gpio_oe;
                    if (pdrive == 2'd0) begin
                        exp_out[0] = exp_s;
                        exp_oe[0]  = 1'b1;
                    end else if (pdrive == 2'd1) begin
                        exp_out[0] = 1'b0;
                        exp_oe[0]  = ~exp_s;
                    end else begin
                        exp_out[0] = exp_s;
                        exp_oe[0]  = 1'b1;
                        exp_out[1] = ~exp_s;
                        exp_oe[1]  = 1'b1;
                    end
                    for (sub_c = 0; sub_c <= lim; sub_c = sub_c + 1) begin
                        if (!(s_idx == 0 && sub_c == 0)) begin
                            @(negedge clk);
                            #4;
                        end
                        if (tx_busy !== 1'b1) begin
                            $display("FAIL %0d ns p4 tag=%0d sym=%0d c=%0d tx_busy=%b exp 1", $time, err_tag, s_idx, sub_c, tx_busy);
                            errs = errs + 1;
                        end
                        if (pin_out !== exp_out || pin_oe !== exp_oe) begin
                            $display("FAIL %0d ns p4 tag=%0d sym=%0d c=%0d out=%b oe=%b exp %b %b",
                                $time, err_tag, s_idx, sub_c, pin_out, pin_oe, exp_out, exp_oe);
                            errs = errs + 1;
                        end
                        @(posedge clk);
                    end
                    f_sum = {1'b0, f_acc} + {1'b0, frac_val};
                    f_acc = f_sum[3:0];
                    lim   = (eff_period - 1) + f_sum[4];
                end
                @(negedge clk);
                #4;
                if (tx_busy !== 1'b0) begin
                    $display("FAIL %0d ns p4 tag=%0d tx_busy still 1 after %0d syms", $time, err_tag, num_syms);
                    errs = errs + 1;
                end
            end
        end
    endtask

    task run_until_halt;
        input  integer max_cyc;
        output integer cyc_used;
        output         got_h;
        integer c;
        begin
            got_h    = 1'b0;
            cyc_used = 0;
            @(negedge clk);
            run_en = 1'b1;
            for (c = 0; c < max_cyc; c = c + 1) begin
                @(posedge clk);
                @(negedge clk);
                cyc_used = c + 1;
                if (halted_pulse === 1'b1) begin
                    got_h  = 1'b1;
                    run_en = 1'b0;
                    #4;
                    c = max_cyc;
                end
            end
            if (!got_h) begin
                @(negedge clk);
                run_en = 1'b0;
                #4;
            end
        end
    endtask

    // =========================================================================
    // Cycle-accurate lane_core + IMEM + CSR golden model (Promise 6b)
    // =========================================================================
    task mc_comb;
        begin
            e_pin_rise = pin_in & (~m_pin_prev);
            e_pin_fall = (~pin_in) & m_pin_prev;

            // Host CSR readback (PHY idle: CSR3=0010, CSR6={3'd0, m_late, 12'h030})
            case (host_csr_addr)
                4'd0:    e_host_csr_rdata = m_pin_map;
                4'd1:    e_host_csr_rdata = {8'd0, m_gpio_oe, m_gpio_out};
                4'd2:    e_host_csr_rdata = {4'd0, m_fall_st, m_rise_st, pin_in};
                4'd3:    e_host_csr_rdata = 16'h0010;
                4'd6:    e_host_csr_rdata = {3'd0, m_late, 12'h030};
                4'd14:   e_host_csr_rdata = m_dl;
                4'd15:   e_host_csr_rdata = m_stamp;
                default: e_host_csr_rdata = 16'h0000;
            endcase

            e_imem_ren        = 1'b0;
            e_imem_addr       = m_pc;
            e_pkt_req         = 1'b0;
            e_pkt_we          = 1'b0;
            e_pkt_addr        = 9'd0;
            e_pkt_wdata       = 16'd0;
            e_send_req        = 1'b0;
            e_send_dst        = 2'd0;
            e_send_data       = 16'd0;
            e_trig_req        = 1'b0;
            e_trig_dst        = 2'd0;

            mc_stall          = 1'b0;
            mc_do_halt        = 1'b0;
            mc_do_irq         = 1'b0;
            mc_ev_hit         = 1'b0;
            mc_clr_trig       = 1'b0;
            mc_clr_late       = 1'b0;
            mc_lane_csr_wr    = 1'b0;
            mc_lane_csr_waddr = 4'd0;
            mc_lane_csr_wdata = 16'd0;
            mc_pc_next        = m_pc;

            mc_diff         = time_now - m_dl;
            mc_dl_reached   = ~mc_diff[15];
            mc_already_late = (~mc_diff[15]) && (mc_diff != 16'd0);

            mc_op       = m_imem_dout[15:12];
            mc_rd       = m_imem_dout[11:10];
            mc_rs       = m_imem_dout[9:8];
            mc_fn       = m_imem_dout[7:4];
            mc_imm4     = m_imem_dout[3:0];
            mc_hi       = m_imem_dout[9:8];
            mc_imm8     = m_imem_dout[7:0];
            mc_mode     = m_imem_dout[9:8];
            mc_at_dl    = m_imem_dout[11];
            mc_is_oe    = m_imem_dout[10];
            mc_pmode    = m_imem_dout[9:8];
            mc_mask     = m_imem_dout[7:4];
            mc_val      = m_imem_dout[3:0];
            mc_to_en    = m_imem_dout[11];
            mc_pol      = m_imem_dout[10:9];
            mc_src      = m_imem_dout[8:5];
            mc_opt      = m_imem_dout[4:0];
            mc_csr      = m_imem_dout[7:4];
            mc_imm_en   = m_imem_dout[9];
            mc_is_wr    = m_imem_dout[11];
            mc_auto_inc = m_imem_dout[10];
            mc_addr_r   = m_imem_dout[7:6];
            mc_f8       = m_imem_dout[11:10];
            mc_tgt      = m_imem_dout[7:6];
            mc_imm6     = m_imem_dout[5:0];
            mc_addr9    = m_imem_dout[8:0];
            mc_off9     = m_imem_dout[8:0];
            mc_cond     = m_imem_dout[11:9];
            mc_pol1     = m_imem_dout[9];
            mc_flag     = m_imem_dout[11:9];

            mc_rrd   = m_r[mc_rd];
            mc_rrs   = m_r[mc_rs];
            mc_raddr = m_r[mc_addr_r];
            mc_rval  = m_r[mc_val[1:0]];
            mc_r98   = m_r[m_imem_dout[9:8]];

            if (!run_en) begin
                e_imem_ren  = 1'b0;
                e_imem_addr = m_pc;
            end else if (m_state == 2'd0) begin
                e_imem_ren  = 1'b0;
                e_imem_addr = m_pc;
            end else if (m_state == 2'd1) begin
                e_imem_ren  = 1'b1;
                e_imem_addr = m_pc;
            end else if (m_state == 2'd2) begin
                mc_pc_next = m_pc + 9'd1;
                case (mc_op)
                    4'h2: begin
                        if (mc_mode == 2'd3 && mc_rd == 2'd0) begin
                            if (!m_stalled_prev && mc_already_late) begin
                                mc_stall = 1'b0;
                            end else if (!mc_dl_reached) begin
                                mc_stall   = 1'b1;
                                mc_pc_next = m_pc;
                            end
                        end
                    end
                    4'h3: begin
                        if (mc_at_dl) begin
                            if (!m_stalled_prev && mc_already_late) begin
                                mc_stall = 1'b0;
                            end else if (!mc_dl_reached) begin
                                mc_stall   = 1'b1;
                                mc_pc_next = m_pc;
                            end
                        end
                    end
                    4'h4: begin
                        case (mc_src)
                            4'd0, 4'd1, 4'd2, 4'd3: begin
                                if (mc_opt[0])
                                    mc_ev_hit = e_pin_rise[mc_src[1:0]] || e_pin_fall[mc_src[1:0]];
                                else begin
                                    case (mc_pol)
                                        2'd0: mc_ev_hit = ~pin_in[mc_src[1:0]];
                                        2'd1: mc_ev_hit =  pin_in[mc_src[1:0]];
                                        2'd2: mc_ev_hit =  e_pin_rise[mc_src[1:0]];
                                        2'd3: mc_ev_hit =  e_pin_fall[mc_src[1:0]];
                                    endcase
                                end
                            end
                            4'd4:  mc_ev_hit = (~pin_in[0]) && (~pin_in[1]);
                            4'd5:  mc_ev_hit = 1'b0;
                            4'd6:  mc_ev_hit = 1'b1;
                            4'd7:  mc_ev_hit = 1'b1;
                            4'd8:  mc_ev_hit = 1'b0;
                            4'd9:  mc_ev_hit = 1'b0;
                            4'd10: mc_ev_hit = 1'b0;
                            4'd11: mc_ev_hit = m_trig;
                            4'd12: mc_ev_hit = 1'b0;
                            default: mc_ev_hit = 1'b1;
                        endcase
                        if (!(mc_ev_hit || (mc_to_en && mc_dl_reached))) begin
                            mc_stall   = 1'b1;
                            mc_pc_next = m_pc;
                        end else if (mc_src == 4'd11 && mc_ev_hit) begin
                            mc_clr_trig = 1'b1;
                        end
                    end
                    4'h6: begin
                        mc_csr_wval = mc_imm_en ? {12'd0, mc_imm4} : mc_rrd;
                        if (mc_csr == 4'd6) begin
                            if (mc_csr_wval[5]) mc_clr_late = 1'b1;
                        end else if (mc_csr == 4'd0 || mc_csr == 4'd1 || mc_csr == 4'd2 || mc_csr == 4'd14) begin
                            mc_lane_csr_wr    = 1'b1;
                            mc_lane_csr_waddr = mc_csr;
                            mc_lane_csr_wdata = mc_csr_wval;
                        end
                    end
                    4'h7: begin
                        e_pkt_req   = 1'b1;
                        e_pkt_we    = mc_is_wr;
                        e_pkt_addr  = mc_raddr[8:0];
                        e_pkt_wdata = mc_r98;
                        if (!pkt_ack) begin
                            mc_stall   = 1'b1;
                            mc_pc_next = m_pc;
                        end
                    end
                    4'h8: begin
                        case (mc_f8)
                            2'd1: begin
                                if (mc_imm6[0]) begin
                                    mc_stall   = 1'b1;
                                    mc_pc_next = m_pc;
                                end
                            end
                            2'd2: begin
                                e_trig_req = ~mc_imm6[1];
                                e_trig_dst = mc_tgt;
                                if (mc_imm6[0]) mc_do_irq = 1'b1;
                            end
                            2'd3: begin
                                e_send_req  = 1'b1;
                                e_send_dst  = mc_tgt;
                                e_send_data = mc_r98;
                                if (mc_imm6[0] && !send_ack) begin
                                    mc_stall   = 1'b1;
                                    mc_pc_next = m_pc;
                                end
                            end
                            default: ;
                        endcase
                    end
                    4'h9: mc_pc_next = mc_addr9;
                    4'hA: mc_pc_next = mc_addr9;
                    4'hB: begin
                        case (mc_rd)
                            2'd0: begin
                                case (m_sp)
                                    2'd1:    mc_pc_next = m_stack[0];
                                    2'd2:    mc_pc_next = m_stack[1];
                                    2'd3:    mc_pc_next = m_stack[2];
                                    default: mc_pc_next = m_stack[3];
                                endcase
                            end
                            2'd1: begin mc_do_halt = 1'b1; mc_pc_next = m_pc + 9'd1; end
                            2'd2: ;
                            2'd3: mc_do_irq = 1'b1;
                        endcase
                    end
                    4'hC: begin
                        case (mc_cond)
                            3'd0: if ( m_z) mc_pc_next = m_pc + mc_off9;
                            3'd1: if (!m_z) mc_pc_next = m_pc + mc_off9;
                            3'd2: if ( m_c) mc_pc_next = m_pc + mc_off9;
                            3'd3: if (!m_c) mc_pc_next = m_pc + mc_off9;
                            3'd4: if ( m_n) mc_pc_next = m_pc + mc_off9;
                            3'd5: if (!m_n) mc_pc_next = m_pc + mc_off9;
                            3'd6: ;
                            3'd7: mc_pc_next = m_pc + mc_off9;
                        endcase
                    end
                    4'hD: begin
                        mc_next_cnt = mc_rrd - 16'd1;
                        if (mc_next_cnt != 16'd0) mc_pc_next = mc_addr9;
                    end
                    4'hE: begin
                        if (pin_in[mc_rd] == mc_pol1) mc_pc_next = mc_addr9;
                    end
                    4'hF: begin
                        case (mc_flag)
                            3'd0: if (m_late)        mc_pc_next = mc_addr9;
                            3'd6: if (mc_dl_reached) mc_pc_next = mc_addr9;
                            3'd7: if (m_trig) begin  mc_pc_next = mc_addr9; mc_clr_trig = 1'b1; end
                            default: ;
                        endcase
                    end
                    default: ;
                endcase
                if (mc_do_halt) begin
                    e_imem_ren  = 1'b0;
                    e_imem_addr = mc_pc_next;
                end else begin
                    e_imem_ren  = 1'b1;
                    e_imem_addr = mc_pc_next;
                end
            end
        end
    endtask

    task mc_seq;
        begin
            if (!rst_n || soft_rst) begin
                m_pc           = 9'd0;
                m_r[0]         = 16'd0;
                m_r[1]         = 16'd0;
                m_r[2]         = 16'd0;
                m_r[3]         = 16'd0;
                m_dl           = 16'd0;
                m_stamp        = 16'd0;
                m_z            = 1'b0;
                m_c            = 1'b0;
                m_n            = 1'b0;
                m_late         = 1'b0;
                m_sp           = 2'd0;
                m_stack[0]     = 9'd0;
                m_stack[1]     = 9'd0;
                m_stack[2]     = 9'd0;
                m_stack[3]     = 9'd0;
                m_trig         = 1'b0;
                m_pin_map      = 16'd0;
                m_gpio_out     = 4'd0;
                m_gpio_oe      = 4'd0;
                m_pin_prev     = 4'd0;
                m_rise_st      = 4'd0;
                m_fall_st      = 4'd0;
                m_state        = 2'd0;
                m_stalled_prev = 1'b0;
                m_halted_pulse = 1'b0;
                m_sw_irq_pulse = 1'b0;
            end else begin
                mc_old_pc       = m_pc;
                mc_old_pin_map  = m_pin_map;
                mc_old_gpio_out = m_gpio_out;
                mc_old_gpio_oe  = m_gpio_oe;
                mc_old_rise_st  = m_rise_st;
                mc_old_fall_st  = m_fall_st;
                mc_old_dl           = m_dl;
                mc_old_late         = m_late;
                mc_old_stalled_prev = m_stalled_prev;

                // Edge tracking
                mc_clr_r = 4'd0;
                mc_clr_f = 4'd0;
                if (mc_lane_csr_wr && mc_lane_csr_waddr == 4'd2) begin
                    mc_clr_r = mc_lane_csr_wdata[7:4];
                    mc_clr_f = mc_lane_csr_wdata[11:8];
                end else if (host_csr_wr && host_csr_addr == 4'd2) begin
                    mc_clr_r = host_csr_wdata[7:4];
                    mc_clr_f = host_csr_wdata[11:8];
                end
                m_pin_prev = pin_in;
                m_rise_st  = (mc_old_rise_st & (~mc_clr_r)) | e_pin_rise;
                m_fall_st  = (mc_old_fall_st & (~mc_clr_f)) | e_pin_fall;

                // Host CSR writes (lane write overrides below if simultaneous)
                if (host_csr_wr) begin
                    case (host_csr_addr)
                        4'd0:  m_pin_map = host_csr_wdata;
                        4'd1:  begin m_gpio_out = host_csr_wdata[3:0]; m_gpio_oe = host_csr_wdata[7:4]; end
                        4'd14: m_dl = host_csr_wdata;
                        default: ;
                    endcase
                end

                // Late clear (host CLR_ERR via phy_clr_late or lane CSR_W 6[5])
                if (mc_clr_late || (host_csr_wr && host_csr_addr == 4'd6 && host_csr_wdata[5])) begin
                    m_late = 1'b0;
                end

                // Sticky trig_flag (trig_set wins over clear)
                if (trig_set)         m_trig = 1'b1;
                else if (mc_clr_trig) m_trig = 1'b0;

                m_halted_pulse = 1'b0;
                m_sw_irq_pulse = 1'b0;

                if (!run_en) begin
                    m_state        = 2'd0;
                    m_stalled_prev = 1'b0;
                    if (host_pc_wr) m_pc = host_pc_wdata;
                end else if (m_state == 2'd0) begin
                    m_state        = 2'd1;
                    m_stalled_prev = 1'b0;
                end else if (m_state == 2'd1) begin
                    m_state        = 2'd2;
                    m_stalled_prev = 1'b0;
                end else if (m_state == 2'd2) begin
                    m_pc = mc_pc_next;
                    if (mc_do_halt) begin
                        m_halted_pulse = 1'b1;
                        m_sw_irq_pulse = 1'b1;
                        m_state        = 2'd0;
                        m_stalled_prev = 1'b0;
                    end else begin
                        m_stalled_prev = mc_stall;
                        if (mc_do_irq) m_sw_irq_pulse = 1'b1;
                        case (mc_op)
                            4'h0: begin
                                mc_res = mc_rrd;
                                case (mc_fn)
                                    4'h0: mc_res = mc_rrs;
                                    4'h1: begin mc_add_tmp = {1'b0, mc_rrd} + {1'b0, mc_rrs}; mc_res = mc_add_tmp[15:0]; m_c = mc_add_tmp[16]; end
                                    4'h2: begin mc_add_tmp = {1'b0, mc_rrd} + {1'b0, ~mc_rrs} + 17'd1; mc_res = mc_add_tmp[15:0]; m_c = mc_add_tmp[16]; end
                                    4'h3: mc_res = mc_rrd & mc_rrs;
                                    4'h4: mc_res = mc_rrd | mc_rrs;
                                    4'h5: mc_res = mc_rrd ^ mc_rrs;
                                    4'h6: mc_res = ~mc_rrs;
                                    4'h7: begin mc_add_tmp = {1'b0, mc_rrd} + {1'b0, ~mc_rrs} + 17'd1; mc_res = mc_add_tmp[15:0]; m_c = mc_add_tmp[16]; end
                                    4'h8: begin
                                        mc_sh  = (mc_imm4 == 4'd0) ? mc_rrs[3:0] : mc_imm4;
                                        mc_res = mc_rrd << mc_sh;
                                        if (mc_sh != 4'd0) m_c = mc_rrd[5'd16 - {1'b0, mc_sh}];
                                    end
                                    4'h9: begin
                                        mc_sh  = (mc_imm4 == 4'd0) ? mc_rrs[3:0] : mc_imm4;
                                        mc_res = mc_rrd >> mc_sh;
                                        if (mc_sh != 4'd0) m_c = mc_rrd[mc_sh - 4'd1];
                                    end
                                    4'hA: begin mc_add_tmp = {1'b0, mc_rrd} + {13'd0, mc_imm4}; mc_res = mc_add_tmp[15:0]; m_c = mc_add_tmp[16]; end
                                    4'hB: begin mc_add_tmp = {1'b0, mc_rrd} + {1'b0, ~{12'd0, mc_imm4}} + 17'd1; mc_res = mc_add_tmp[15:0]; m_c = mc_add_tmp[16]; end
                                    4'hC: mc_res = mc_rrd & {12'd0, mc_imm4};
                                    4'hD: mc_res = mc_rrd | {12'd0, mc_imm4};
                                    4'hE: ;
                                    4'hF: begin
                                        if (mc_imm4[0] == 1'b0) begin
                                            mc_res = {mc_rrs[7:0], mc_rrs[15:8]};
                                        end else begin
                                            for (mc_bit = 0; mc_bit < 16; mc_bit = mc_bit + 1)
                                                mc_res[mc_bit] = mc_rrs[15 - mc_bit];
                                        end
                                    end
                                endcase
                                if (mc_fn != 4'hE) begin
                                    if (mc_fn != 4'h7) m_r[mc_rd] = mc_res;
                                    m_z = (mc_res == 16'd0);
                                    m_n = mc_res[15];
                                end
                            end
                            4'h1: begin
                                case (mc_hi)
                                    2'd0: mc_res = {8'h00, mc_imm8};
                                    2'd1: mc_res = {mc_imm8, mc_rrd[7:0]};
                                    2'd2: mc_res = {8'hFF, mc_imm8};
                                    2'd3: begin mc_add_tmp = {1'b0, mc_rrd} + {9'd0, mc_imm8}; mc_res = mc_add_tmp[15:0]; m_c = mc_add_tmp[16]; end
                                endcase
                                m_r[mc_rd] = mc_res;
                                m_z = (mc_res == 16'd0);
                                m_n = mc_res[15];
                            end
                            4'h2: begin
                                case (mc_mode)
                                    2'd0: m_r[mc_rd] = time_now;
                                    2'd1: m_dl = (mc_imm8 == 8'd0) ? mc_rrd : (time_now + {8'd0, mc_imm8});
                                    2'd2: m_dl = mc_old_dl + ((mc_imm8 == 8'd0) ? mc_rrd : {8'd0, mc_imm8});
                                    2'd3: begin
                                        case (mc_rd)
                                            2'd0: begin
                                                if (!mc_old_stalled_prev && mc_already_late) begin
                                                    m_late = 1'b1;
                                                end
                                            end
                                            2'd1: m_dl = time_now;
                                            2'd2: begin
                                                mc_res = time_now - mc_old_dl;
                                                m_r[0] = mc_res;
                                                m_z    = (mc_res == 16'd0);
                                                m_n    = mc_res[15];
                                            end
                                            2'd3: begin
                                                m_r[0] = m_stamp;
                                                m_z    = (m_stamp == 16'd0);
                                                m_n    = m_stamp[15];
                                            end
                                        endcase
                                    end
                                endcase
                            end
                            4'h3: begin
                                if (mc_at_dl && !mc_old_stalled_prev && mc_already_late) begin
                                    m_late = 1'b1;
                                end
                                if (!mc_stall) begin
                                    case (mc_pmode)
                                        2'd0: begin
                                            for (mc_bit = 0; mc_bit < 4; mc_bit = mc_bit + 1) begin
                                                if (mc_mask[mc_bit]) begin
                                                    if (!mc_is_oe) begin
                                                        m_gpio_oe[mc_bit]  = 1'b1;
                                                        m_gpio_out[mc_bit] = mc_val[mc_bit];
                                                    end else begin
                                                        if (mc_val[mc_bit] == 1'b0) begin
                                                            m_gpio_oe[mc_bit]  = 1'b1;
                                                            m_gpio_out[mc_bit] = 1'b0;
                                                        end else begin
                                                            m_gpio_oe[mc_bit]  = 1'b0;
                                                        end
                                                    end
                                                end
                                            end
                                        end
                                        2'd1: begin
                                            for (mc_bit = 0; mc_bit < 4; mc_bit = mc_bit + 1)
                                                if (mc_mask[mc_bit]) m_gpio_oe[mc_bit] = mc_val[mc_bit];
                                        end
                                        2'd2: begin
                                            if (!mc_is_oe) begin
                                                m_gpio_oe[0]  = 1'b1;
                                                m_gpio_out[0] = mc_rval[0];
                                            end else begin
                                                m_gpio_oe[0]  = ~mc_rval[0];
                                                m_gpio_out[0] = 1'b0;
                                            end
                                            if (mc_mask[0]) m_r[mc_val[1:0]] = {1'b0, mc_rval[15:1]};
                                        end
                                        2'd3: begin
                                            mc_res = {12'd0, pin_in & mc_mask};
                                            m_r[mc_val[1:0]] = mc_res;
                                            m_z = (mc_res == 16'd0);
                                            m_n = 1'b0;
                                        end
                                    endcase
                                end
                            end
                            4'h4: begin
                                if (!mc_stall) begin
                                    m_stamp = time_now;
                                    if (mc_opt[1]) m_dl = time_now;
                                    m_z = (~mc_ev_hit && mc_to_en && mc_dl_reached);
                                end
                            end
                            4'h5: begin
                                case (mc_csr)
                                    4'd0:    mc_csr_rval = mc_old_pin_map;
                                    4'd1:    mc_csr_rval = {8'd0, mc_old_gpio_oe, mc_old_gpio_out};
                                    4'd2:    mc_csr_rval = {4'd0, mc_old_fall_st, mc_old_rise_st, pin_in};
                                    4'd3:    mc_csr_rval = 16'h0010;
                                    4'd6:    mc_csr_rval = {3'd0, mc_old_late, 12'h030};
                                    4'd14:   mc_csr_rval = mc_old_dl;
                                    4'd15:   mc_csr_rval = m_stamp;
                                    default: mc_csr_rval = 16'h0000;
                                endcase
                                m_r[mc_rd] = mc_csr_rval;
                                m_z = (mc_csr_rval == 16'd0);
                                m_n = mc_csr_rval[15];
                            end
                            4'h6: begin
                                if (mc_lane_csr_wr) begin
                                    case (mc_lane_csr_waddr)
                                        4'd0:  m_pin_map = mc_lane_csr_wdata;
                                        4'd1:  begin m_gpio_out = mc_lane_csr_wdata[3:0]; m_gpio_oe = mc_lane_csr_wdata[7:4]; end
                                        4'd14: m_dl = mc_lane_csr_wdata;
                                        default: ;
                                    endcase
                                end
                            end
                            4'h7: begin
                                if (pkt_ack) begin
                                    if (!mc_is_wr) begin
                                        m_r[mc_rs] = pkt_rdata;
                                        m_z = (pkt_rdata == 16'd0);
                                        m_n = pkt_rdata[15];
                                    end
                                    if (mc_auto_inc && (mc_is_wr || mc_addr_r != mc_rs))
                                        m_r[mc_addr_r] = mc_raddr + 16'd1;
                                end
                            end
                            4'h8: begin
                                if (mc_f8 == 2'd1 && !mc_stall) begin
                                    m_r[mc_rs] = 16'd0;
                                    m_z = 1'b1;
                                    m_n = 1'b0;
                                end
                            end
                            4'hA: begin
                                m_stack[m_sp] = mc_old_pc + 9'd1;
                                m_sp = m_sp + 2'd1;
                            end
                            4'hB: begin
                                if (mc_rd == 2'd0) m_sp = m_sp - 2'd1;
                            end
                            4'hD: begin
                                mc_next_cnt = mc_rrd - 16'd1;
                                m_r[mc_rd]  = mc_next_cnt;
                                m_z = (mc_next_cnt == 16'd0);
                                m_n = mc_next_cnt[15];
                            end
                            default: ;
                        endcase
                    end
                end
            end

            // SRAM reads whenever run_en && e_imem_ren (SRAM has no reset)
            if (run_en && e_imem_ren) begin
                m_imem_dout = model_mem[e_imem_addr];
            end
        end
    endtask

    // =========================================================================
    // Main test sequence
    // =========================================================================
    initial begin
        seed = 32'h1357_2468;

        addr_list[0]  = 9'd0;
        addr_list[1]  = 9'd1;
        addr_list[2]  = 9'd2;
        addr_list[3]  = 9'd4;
        addr_list[4]  = 9'd8;
        addr_list[5]  = 9'd16;
        addr_list[6]  = 9'd32;
        addr_list[7]  = 9'd64;
        addr_list[8]  = 9'd128;
        addr_list[9]  = 9'd256;
        addr_list[10] = 9'd511;
        addr_list[11] = 9'h155;
        addr_list[12] = 9'h0AA;

        rw_csr_list[0] = 4'd0;
        rw_csr_list[1] = 4'd1;
        rw_csr_list[2] = 4'd3;
        rw_csr_list[3] = 4'd7;
        rw_csr_list[4] = 4'd8;
        rw_csr_list[5] = 4'd9;
        rw_csr_list[6] = 4'd10;
        rw_csr_list[7] = 4'd11;
        rw_csr_list[8] = 4'd14;

        ascii_123456789[0] = 8'h31;
        ascii_123456789[1] = 8'h32;
        ascii_123456789[2] = 8'h33;
        ascii_123456789[3] = 8'h34;
        ascii_123456789[4] = 8'h35;
        ascii_123456789[5] = 8'h36;
        ascii_123456789[6] = 8'h37;
        ascii_123456789[7] = 8'h38;
        ascii_123456789[8] = 8'h39;

        // Start with rst_n = 1, lower after #1 for 2 clock cycles
        rst_n = 1'b1;
        idle_inputs;
        #1;
        rst_n = 1'b0;
        repeat (2) @(posedge clk);
        @(negedge clk);
        rst_n = 1'b1;
        #4;

        // =====================================================================
        // PROMISE 1: Instantiation, reset state, and all passthrough interfaces
        // =====================================================================
        errs = 0;
        if (pc_out !== 9'd0 || halted_pulse !== 1'b0 || sw_irq_pulse !== 1'b0 ||
            pin_map !== 16'd0 || pin_out !== 4'd0 || pin_oe !== 4'd0 ||
            tx_busy !== 1'b0 || tx_full !== 1'b0 || rx_empty !== 1'b1 ||
            pipe_tx_en !== 1'b0 || pipe_rx_en !== 1'b0 || rx_head !== 16'd0 ||
            pkt_req !== 1'b0 || send_req !== 1'b0 || trig_req !== 1'b0) begin
            $display("FAIL %0d ns p1 reset outputs pc=%h halt=%b irq=%b map=%h out=%h oe=%h busy=%b full=%b empty=%b ptx=%b prx=%b rxh=%h pkt=%b snd=%b trg=%b",
                $time, pc_out, halted_pulse, sw_irq_pulse, pin_map, pin_out, pin_oe,
                tx_busy, tx_full, rx_empty, pipe_tx_en, pipe_rx_en, rx_head,
                pkt_req, send_req, trig_req);
            errs = errs + 1;
        end

        for (i = 0; i < 16; i = i + 1) begin
            csr_peek(i[3:0], rd_val);
            if (i == 3)      exp_val = 16'h0010;
            else if (i == 6) exp_val = 16'h0030;
            else             exp_val = 16'h0000;
            if (rd_val !== exp_val) begin
                $display("FAIL %0d ns p1 reset csr[%0d]=%h exp=%h", $time, i, rd_val, exp_val);
                errs = errs + 1;
            end
        end

        // host_pc_wr & pc_out across all 9 bits
        set_pc(9'h155);
        if (pc_out !== 9'h155) begin $display("FAIL %0d ns p1 pc 155 got=%h", $time, pc_out); errs = errs + 1; end
        set_pc(9'h0AA);
        if (pc_out !== 9'h0AA) begin $display("FAIL %0d ns p1 pc 0AA got=%h", $time, pc_out); errs = errs + 1; end
        set_pc(9'h1FF);
        if (pc_out !== 9'h1FF) begin $display("FAIL %0d ns p1 pc 1FF got=%h", $time, pc_out); errs = errs + 1; end
        set_pc(9'h000);
        if (pc_out !== 9'h000) begin $display("FAIL %0d ns p1 pc 000 got=%h", $time, pc_out); errs = errs + 1; end

        // pipe_tx_en, pipe_rx_en, rx_head, rx_pipe_pop
        csr_write(4'd6, 16'h0040);
        if (pipe_tx_en !== 1'b1 || pipe_rx_en !== 1'b0) begin
            $display("FAIL %0d ns p1 pipe=%b%b exp=10", $time, pipe_tx_en, pipe_rx_en);
            errs = errs + 1;
        end
        csr_write(4'd6, 16'h0080);
        if (pipe_tx_en !== 1'b0 || pipe_rx_en !== 1'b1) begin
            $display("FAIL %0d ns p1 pipe=%b%b exp=01", $time, pipe_tx_en, pipe_rx_en);
            errs = errs + 1;
        end
        csr_write(4'd6, 16'h00C0);
        if (pipe_tx_en !== 1'b1 || pipe_rx_en !== 1'b1) begin
            $display("FAIL %0d ns p1 pipe=%b%b exp=11", $time, pipe_tx_en, pipe_rx_en);
            errs = errs + 1;
        end

        csr_write(4'd13, 16'hA55A);
        csr_write(4'd13, 16'h5AA5);
        if (rx_empty !== 1'b0 || rx_head !== 16'hA55A) begin
            $display("FAIL %0d ns p1 rx_head=%h empty=%b", $time, rx_head, rx_empty);
            errs = errs + 1;
        end
        @(negedge clk); rx_pipe_pop = 1'b1; @(posedge clk);
        @(negedge clk); rx_pipe_pop = 1'b0; #4;
        if (rx_empty !== 1'b0 || rx_head !== 16'h5AA5) begin
            $display("FAIL %0d ns p1 rx_pipe_pop1 head=%h empty=%b", $time, rx_head, rx_empty);
            errs = errs + 1;
        end
        @(negedge clk); rx_pipe_pop = 1'b1; @(posedge clk);
        @(negedge clk); rx_pipe_pop = 1'b0; #4;
        if (rx_empty !== 1'b1 || rx_head !== 16'h0000) begin
            $display("FAIL %0d ns p1 rx_pipe_pop2 head=%h empty=%b", $time, rx_head, rx_empty);
            errs = errs + 1;
        end

        // tx_ext_push & tx_ext_data verified cleanly via PIN_DRIVE=3 SPI Master capture
        @(negedge clk); tx_ext_push = 1'b1; tx_ext_data = 16'hA55A; @(posedge clk);
        @(negedge clk); tx_ext_push = 1'b1; tx_ext_data = 16'h5AA5; @(posedge clk);
        @(negedge clk); tx_ext_push = 1'b0; tx_ext_data = 16'd0; #4;
        csr_peek(4'd12, rd_val);
        if (rd_val !== 16'd2 || tx_busy !== 1'b1) begin
            $display("FAIL %0d ns p1 tx_ext_push cnt=%h busy=%b", $time, rd_val, tx_busy);
            errs = errs + 1;
        end
        csr_write(4'd3, 16'h0020); // PERIOD=2
        csr_write(4'd4, 16'h0018); // PIN_DRIVE=3 (clocked SPI mode 0), NRZ, MSB-first
        csr_write(4'd5, 16'h00F0); // 16 bits
        csr_write(4'd6, 16'h0001); // TX_EN=1
        capture_spi0_words(2, 200);
        csr_write(4'd6, 16'h0000);
        if (cap_cnt !== 2 || cap_words[0] !== 16'hA55A || cap_words[1] !== 16'h5AA5) begin
            $display("FAIL %0d ns p1 tx_ext_data spi cap cnt=%0d got=%h,%h exp=A55A,5AA5",
                $time, cap_cnt, cap_words[0], cap_words[1]);
            errs = errs + 1;
        end

        // Mid-run hard reset check
        csr_write(4'd0, 16'hBEEF);
        csr_write(4'd3, 16'h1234);
        set_pc(9'h123);
        do_hard_reset;
        csr_peek(4'd0, rd_val);
        csr_peek(4'd3, rd_val2);
        if (pc_out !== 9'd0 || pin_map !== 16'd0 || rd_val !== 16'd0 || rd_val2 !== 16'h0010) begin
            $display("FAIL %0d ns p1 mid-run hard reset pc=%h map=%h c0=%h c3=%h",
                $time, pc_out, pin_map, rd_val, rd_val2);
            errs = errs + 1;
        end

        // Core passthrough program: time_now, pkt_*, send_*, trig_*, sw_irq_pulse, host_pc_wr ignored when run_en=1
        imem_write(9'd0,  ins_time(2'd0, 2'd0, 8'd0));          // R0 = time_now
        imem_write(9'd1,  ins_csr_w(2'd0, 1'b0, 4'd0, 4'd0));   // PIN_MAP = R0
        imem_write(9'd2,  ins_ldi(2'd1, 2'd0, 8'h55));          // R1 = 0x0155 (pkt addr)
        imem_write(9'd3,  ins_ldi(2'd1, 2'd1, 8'h01));
        imem_write(9'd4,  ins_ldi(2'd2, 2'd0, 8'h34));          // R2 = 0x1234 (pkt wdata)
        imem_write(9'd5,  ins_ldi(2'd2, 2'd1, 8'h12));
        imem_write(9'd6,  ins_pkt(1'b1, 1'b1, 2'd2, 2'd1));     // PKT WR [R1++] = R2
        imem_write(9'd7,  ins_pkt(1'b0, 1'b0, 2'd3, 2'd1));     // PKT RD R3 = [R1] (0x156)
        imem_write(9'd8,  ins_fifo(2'd3, 2'd3, 2'd1, 6'd1));    // SEND blocking dst=1 R3
        imem_write(9'd9,  ins_fifo(2'd3, 2'd2, 2'd3, 6'd1));    // SEND blocking dst=3 R2
        imem_write(9'd10, ins_fifo(2'd2, 2'd0, 2'd2, 6'd1));    // TRIG dst=2 + sw_irq
        imem_write(9'd11, ins_wait_ev(1'b0, 2'd0, 4'd11, 5'd0));// WAIT_EV trig_flag
        imem_write(9'd12, ins_csr_w(2'd3, 1'b0, 4'd0, 4'd0));   // PIN_MAP = R3 (pkt_rdata)
        imem_write(9'd13, ins_sys(2'd1));                       // HALT

        set_pc(9'd0);
        saw_pkt_wr = 1'b0; saw_pkt_rd = 1'b0;
        saw_send1  = 1'b0; saw_send2  = 1'b0;
        saw_trig1  = 1'b0; saw_trig2  = 1'b0;
        saw_irq    = 1'b0; got_halt   = 1'b0;
        stall_cnt  = 0;
        rd_val     = 16'd0;

        @(negedge clk);
        run_en        = 1'b1;
        time_now      = 16'hA53C;
        host_pc_wr    = 1'b1;
        host_pc_wdata = 9'h1FF; // must be ignored while run_en == 1
        for (i = 0; i < 60; i = i + 1) begin
            #1;
            if (pkt_req === 1'b1 && pkt_we === 1'b1) begin
                if (pkt_addr !== 9'h155 || pkt_wdata !== 16'h1234) begin
                    $display("FAIL %0d ns p1 pkt_wr addr=%h wdata=%h", $time, pkt_addr, pkt_wdata);
                    errs = errs + 1;
                end
                if (stall_cnt < 2) begin
                    stall_cnt = stall_cnt + 1;
                    pkt_ack   = 1'b0;
                end else begin
                    saw_pkt_wr = 1'b1;
                    pkt_ack    = 1'b1;
                    stall_cnt  = 0;
                end
            end else if (pkt_req === 1'b1 && pkt_we === 1'b0) begin
                if (pkt_addr !== 9'h156) begin
                    $display("FAIL %0d ns p1 pkt_rd addr=%h", $time, pkt_addr);
                    errs = errs + 1;
                end
                saw_pkt_rd = 1'b1;
                pkt_ack    = 1'b1;
                pkt_rdata  = 16'hCAFE;
            end else begin
                pkt_ack = 1'b0;
            end

            if (send_req === 1'b1) begin
                if (send_dst === 2'd1 && send_data === 16'hCAFE) begin
                    saw_send1 = 1'b1;
                    send_ack  = 1'b1;
                end else if (send_dst === 2'd3 && send_data === 16'h1234) begin
                    saw_send2 = 1'b1;
                    send_ack  = 1'b1;
                end else begin
                    $display("FAIL %0d ns p1 send dst=%0d data=%h", $time, send_dst, send_data);
                    errs = errs + 1;
                    send_ack = 1'b1;
                end
            end else begin
                send_ack = 1'b0;
            end

            if (trig_req === 1'b1 && trig_dst === 2'd2) begin
                saw_trig1 = 1'b1;
            end
            if (saw_trig1 && !saw_trig2 && pc_out === 9'd11) begin
                trig_set  = 1'b1;
                saw_trig2 = 1'b1;
            end else begin
                trig_set = 1'b0;
            end

            #3;
            if (sw_irq_pulse === 1'b1 && halted_pulse === 1'b0) saw_irq = 1'b1;
            if (pc_out === 9'd2 && pin_map === 16'hA53C) begin
                rd_val = pin_map;
            end

            @(posedge clk);
            @(negedge clk);
            if (halted_pulse === 1'b1) begin
                got_halt   = 1'b1;
                run_en     = 1'b0;
                host_pc_wr = 1'b0;
                if (sw_irq_pulse !== 1'b1) begin
                    $display("FAIL %0d ns p1 halt sw_irq=%b", $time, sw_irq_pulse);
                    errs = errs + 1;
                end
                i = 60;
            end
        end
        idle_inputs;
        if (!got_halt || rd_val !== 16'hA53C || pin_map !== 16'hCAFE || pc_out !== 9'd14 ||
            !saw_pkt_wr || !saw_pkt_rd || !saw_send1 || !saw_send2 ||
            !saw_trig1 || !saw_trig2 || !saw_irq) begin
            $display("FAIL %0d ns p1 passthrough halt=%b time=%h map=%h pc=%h pwr=%b prd=%b s1=%b s2=%b t1=%b t2=%b irq=%b",
                $time, got_halt, rd_val, pin_map, pc_out, saw_pkt_wr, saw_pkt_rd,
                saw_send1, saw_send2, saw_trig1, saw_trig2, saw_irq);
            errs = errs + 1;
        end

        if (errs == 0) $display("PASS 1 instantiation reset and passthrough");

        // =====================================================================
        // PROMISE 2: Instruction SRAM Port A muxing
        // =====================================================================
        do_soft_reset;
        errs = 0;

        imem_write(9'd0, 16'h0000); imem_read(9'd0, rd_val);
        if (rd_val !== 16'h0000) begin $display("FAIL %0d ns p2 imem0=%h", $time, rd_val); errs = errs + 1; end
        imem_write(9'd0, 16'hFFFF); imem_read(9'd0, rd_val);
        if (rd_val !== 16'hFFFF) begin $display("FAIL %0d ns p2 imem0=%h", $time, rd_val); errs = errs + 1; end
        imem_write(9'd0, 16'hA55A); imem_read(9'd0, rd_val);
        if (rd_val !== 16'hA55A) begin $display("FAIL %0d ns p2 imem0=%h", $time, rd_val); errs = errs + 1; end

        // A_REN = ~host_imem_we: writing addr 1 must NOT overwrite host_imem_rdata
        imem_write(9'd1, 16'h5AA5);
        if (host_imem_rdata !== 16'hA55A) begin
            $display("FAIL %0d ns p2 write changed rdata=%h", $time, host_imem_rdata);
            errs = errs + 1;
        end

        // host_imem_en == 0 blocks write and read
        @(negedge clk);
        host_imem_en = 1'b0; host_imem_we = 1'b1; host_imem_addr = 9'd0; host_imem_wdata = 16'hDEAD;
        @(posedge clk);
        @(negedge clk);
        host_imem_we = 1'b0; host_imem_addr = 9'd1;
        @(posedge clk);
        @(negedge clk); #4;
        if (host_imem_rdata !== 16'hA55A) begin
            $display("FAIL %0d ns p2 en=0 changed rdata=%h", $time, host_imem_rdata);
            errs = errs + 1;
        end
        imem_read(9'd0, rd_val);
        if (rd_val !== 16'hA55A) begin
            $display("FAIL %0d ns p2 en=0 corrupted imem0=%h", $time, rd_val);
            errs = errs + 1;
        end

        for (i = 0; i < 13; i = i + 1) begin
            tmp_addr = addr_list[i];
            exp_val  = 16'hC000 ^ {7'd0, tmp_addr} ^ {tmp_addr[7:0], tmp_addr[7:0]};
            model_mem[tmp_addr] = exp_val;
            imem_write(tmp_addr, exp_val);
        end
        for (i = 0; i < 13; i = i + 1) begin
            tmp_addr = addr_list[i];
            imem_read(tmp_addr, rd_val);
            if (rd_val !== model_mem[tmp_addr]) begin
                $display("FAIL %0d ns p2 boundary imem[%0d]=%h exp=%h", $time, tmp_addr, rd_val, model_mem[tmp_addr]);
                errs = errs + 1;
            end
        end

        for (i = 0; i < 64; i = i + 1) begin
            r_addr   = {i[5:0], 3'b101};
            rand_val = $random(seed);
            model_mem[r_addr] = rand_val;
            imem_write(r_addr, rand_val);
        end
        for (i = 0; i < 64; i = i + 1) begin
            r_addr = {i[5:0], 3'b101};
            imem_read(r_addr, rd_val);
            if (rd_val !== model_mem[r_addr]) begin
                $display("FAIL %0d ns p2 rand imem[%0d]=%h exp=%h", $time, r_addr, rd_val, model_mem[r_addr]);
                errs = errs + 1;
            end
        end

        // Core JMP chain across all 9 address bits while host attempts IMEM writes
        imem_write(9'd0,    ins_jmp(9'd1));
        imem_write(9'd1,    ins_jmp(9'd2));
        imem_write(9'd2,    ins_jmp(9'd4));
        imem_write(9'd4,    ins_jmp(9'd8));
        imem_write(9'd8,    ins_jmp(9'd16));
        imem_write(9'd16,   ins_jmp(9'd32));
        imem_write(9'd32,   ins_jmp(9'd64));
        imem_write(9'd64,   ins_jmp(9'd128));
        imem_write(9'd128,  ins_jmp(9'd256));
        imem_write(9'd256,  ins_jmp(9'd511));
        imem_write(9'd511,  ins_jmp(9'h155));
        imem_write(9'h155,  ins_jmp(9'h0AA));
        imem_write(9'h0AA,  ins_ldi(2'd0, 2'd0, 8'h77));
        imem_write(9'h0AB,  ins_csr_w(2'd0, 1'b0, 4'd0, 4'd0));
        imem_write(9'h0AC,  ins_sys(2'd1));
        imem_write(9'h0AD,  16'hBEEF);

        set_pc(9'd0);
        got_halt = 1'b0;
        @(negedge clk);
        run_en = 1'b1; host_imem_en = 1'b1; host_imem_we = 1'b1;
        host_imem_addr = 9'd511; host_imem_wdata = 16'hDEAD;
        for (i = 0; i < 40; i = i + 1) begin
            @(posedge clk);
            @(negedge clk);
            host_imem_addr = (i[0]) ? 9'd0 : 9'd511;
            if (halted_pulse === 1'b1) begin
                got_halt = 1'b1; run_en = 1'b0; host_imem_en = 1'b0; host_imem_we = 1'b0;
                #4;
                if (host_imem_rdata !== 16'hB400) begin
                    $display("FAIL %0d ns p2 after HALT rdata=%h exp=B400", $time, host_imem_rdata);
                    errs = errs + 1;
                end
                i = 40;
            end
        end
        if (!got_halt || pc_out !== 9'h0AD || pin_map !== 16'h0077) begin
            $display("FAIL %0d ns p2 jmp chain halt=%b pc=%h map=%h", $time, got_halt, pc_out, pin_map);
            errs = errs + 1;
        end
        imem_read(9'd0, rd_val);
        imem_read(9'd511, rd_val2);
        if (rd_val !== ins_jmp(9'd1) || rd_val2 !== ins_jmp(9'h155)) begin
            $display("FAIL %0d ns p2 run_en=1 corrupted imem %h %h", $time, rd_val, rd_val2);
            errs = errs + 1;
        end

        if (errs == 0) $display("PASS 2 imem muxing");

        // =====================================================================
        // PROMISE 3: Host CSR muxing, Core-vs-Host Collision, PHY_RST, FIFOs,
        //            and 400-cycle Random Host CSR/FIFO/Pin Golden Model
        // =====================================================================
        do_soft_reset;
        errs = 0;

        // Directed read/write across all 16 CSRs
        csr_write(4'd0, 16'hA53C); csr_read(4'd0, rd_val);
        if (rd_val !== 16'hA53C || pin_map !== 16'hA53C) begin $display("FAIL %0d ns p3 csr0=%h", $time, rd_val); errs = errs + 1; end
        csr_write(4'd0, 16'h5AC3); csr_read(4'd0, rd_val);
        if (rd_val !== 16'h5AC3 || pin_map !== 16'h5AC3) begin $display("FAIL %0d ns p3 csr0=%h", $time, rd_val); errs = errs + 1; end

        csr_write(4'd1, 16'h00A5); csr_read(4'd1, rd_val);
        if (rd_val !== 16'h00A5 || pin_oe !== 4'hA || pin_out !== 4'h5) begin $display("FAIL %0d ns p3 csr1=%h", $time, rd_val); errs = errs + 1; end
        csr_write(4'd1, 16'h005A); csr_read(4'd1, rd_val);
        if (rd_val !== 16'h005A || pin_oe !== 4'h5 || pin_out !== 4'hA) begin $display("FAIL %0d ns p3 csr1=%h", $time, rd_val); errs = errs + 1; end

        step_pin(4'b1010);
        step_pin(4'b0101);
        csr_read(4'd2, rd_val);
        if (rd_val !== 16'h0AF5) begin $display("FAIL %0d ns p3 csr2=%h exp=0AF5", $time, rd_val); errs = errs + 1; end
        csr_write(4'd2, 16'h0AF0);
        csr_read(4'd2, rd_val);
        if (rd_val !== 16'h0005) begin $display("FAIL %0d ns p3 csr2 clr=%h", $time, rd_val); errs = errs + 1; end
        step_pin(4'b0000);

        csr_write(4'd3, 16'h1234); csr_read(4'd3, rd_val);
        if (rd_val !== 16'h1234) begin $display("FAIL %0d ns p3 csr3=%h", $time, rd_val); errs = errs + 1; end
        csr_write(4'd3, 16'hEDC5); csr_read(4'd3, rd_val);
        if (rd_val !== 16'hEDC5) begin $display("FAIL %0d ns p3 csr3=%h", $time, rd_val); errs = errs + 1; end

        csr_write(4'd4, 16'h5A5A); csr_read(4'd4, rd_val);
        if (rd_val !== 16'h5A5A) begin $display("FAIL %0d ns p3 csr4=%h", $time, rd_val); errs = errs + 1; end
        csr_write(4'd4, 16'h25A5); csr_read(4'd4, rd_val);
        if (rd_val !== 16'h25A5) begin $display("FAIL %0d ns p3 csr4=%h", $time, rd_val); errs = errs + 1; end
        csr_write(4'd4, 16'h0000);

        csr_write(4'd5, 16'hFA55); csr_read(4'd5, rd_val);
        if (rd_val !== 16'h7A55) begin $display("FAIL %0d ns p3 csr5=%h", $time, rd_val); errs = errs + 1; end
        csr_write(4'd5, 16'h05AA); csr_read(4'd5, rd_val);
        if (rd_val !== 16'h05AA) begin $display("FAIL %0d ns p3 csr5=%h", $time, rd_val); errs = errs + 1; end

        csr_write(4'd6, 16'h00C3); csr_read(4'd6, rd_val);
        if (rd_val !== 16'h0033 || pipe_tx_en !== 1'b1 || pipe_rx_en !== 1'b1) begin
            $display("FAIL %0d ns p3 csr6=%h p=%b%b", $time, rd_val, pipe_tx_en, pipe_rx_en);
            errs = errs + 1;
        end
        csr_write(4'd6, 16'h0000);

        csr_write(4'd7,  16'hA53C); csr_read(4'd7,  rd_val); if (rd_val !== 16'hA53C) begin $display("FAIL %0d ns p3 csr7=%h",  $time, rd_val); errs = errs + 1; end
        csr_write(4'd8,  16'h8320); csr_read(4'd8,  rd_val); if (rd_val !== 16'h8320) begin $display("FAIL %0d ns p3 csr8=%h",  $time, rd_val); errs = errs + 1; end
        csr_write(4'd9,  16'hEDB8); csr_read(4'd9,  rd_val); if (rd_val !== 16'hEDB8) begin $display("FAIL %0d ns p3 csr9=%h",  $time, rd_val); errs = errs + 1; end
        csr_write(4'd10, 16'hCAFE); csr_read(4'd10, rd_val); if (rd_val !== 16'hCAFE) begin $display("FAIL %0d ns p3 csr10=%h", $time, rd_val); errs = errs + 1; end
        csr_write(4'd11, 16'hBEEF); csr_read(4'd11, rd_val); if (rd_val !== 16'hBEEF) begin $display("FAIL %0d ns p3 csr11=%h", $time, rd_val); errs = errs + 1; end

        csr_write(4'd12, 16'h1111); csr_read(4'd12, rd_val); if (rd_val !== 16'd1) begin $display("FAIL %0d ns p3 csr12=%h", $time, rd_val); errs = errs + 1; end
        csr_write(4'd12, 16'h2222); csr_read(4'd12, rd_val); if (rd_val !== 16'd2) begin $display("FAIL %0d ns p3 csr12=%h", $time, rd_val); errs = errs + 1; end
        csr_write(4'd6, 16'h0008); // TX_FLUSH

        // CSR 13 peek (rd=0) vs pop (rd=1)
        csr_write(4'd13, 16'hDEAD);
        csr_write(4'd13, 16'hBEEF);
        @(negedge clk); host_csr_rd = 1'b0; host_csr_wr = 1'b0; host_csr_addr = 4'd13; #4;
        if (host_csr_rdata !== 16'hDEAD) begin $display("FAIL %0d ns p3 csr13 peek=%h", $time, host_csr_rdata); errs = errs + 1; end
        @(posedge clk); @(negedge clk); #4;
        if (rx_head !== 16'hDEAD) begin $display("FAIL %0d ns p3 csr13 popped when rd=0", $time); errs = errs + 1; end
        csr_read(4'd13, rd_val);
        if (rd_val !== 16'hDEAD || rx_head !== 16'hBEEF) begin $display("FAIL %0d ns p3 csr13 pop1=%h", $time, rd_val); errs = errs + 1; end
        csr_read(4'd13, rd_val);
        if (rd_val !== 16'hBEEF || rx_empty !== 1'b1) begin $display("FAIL %0d ns p3 csr13 pop2=%h", $time, rd_val); errs = errs + 1; end

        csr_write(4'd14, 16'h5A3C); csr_read(4'd14, rd_val);
        if (rd_val !== 16'h5A3C) begin $display("FAIL %0d ns p3 csr14=%h", $time, rd_val); errs = errs + 1; end

        // CSR 15 (STAMP) read-only check
        imem_write(9'd0, ins_wait_ev(1'b0, 2'd0, 4'd13, 5'd0));
        imem_write(9'd1, ins_sys(2'd1));
        set_pc(9'd0);
        @(negedge clk); time_now = 16'hCAFE;
        run_until_halt(20, cyc, got_halt);
        csr_read(4'd15, rd_val);
        if (!got_halt || rd_val !== 16'hCAFE) begin $display("FAIL %0d ns p3 csr15=%h", $time, rd_val); errs = errs + 1; end
        csr_write(4'd15, 16'h1234); csr_read(4'd15, rd_val);
        if (rd_val !== 16'hCAFE) begin $display("FAIL %0d ns p3 csr15 wrote=%h", $time, rd_val); errs = errs + 1; end

        // host_csr_wr == 0 must not write
        @(negedge clk); host_csr_wr = 1'b0; host_csr_addr = 4'd0; host_csr_wdata = 16'hFFFF; @(posedge clk);
        csr_read(4'd0, rd_val);
        if (rd_val !== 16'h5AC3) begin $display("FAIL %0d ns p3 wr=0 corrupted csr0=%h", $time, rd_val); errs = errs + 1; end

        // Core vs Host simultaneous CSR write collision (core MUST win on both core & PHY CSRs)
        do_soft_reset;
        for (i = 0; i < 9; i = i + 1) begin
            r_csr   = rw_csr_list[i];
            exp_val = (r_csr == 4'd1) ? 16'h00A5 : 16'hA55A;
            imem_write(9'd0, ins_ldi(2'd0, 2'd0, exp_val[7:0]));
            imem_write(9'd1, ins_ldi(2'd0, 2'd1, exp_val[15:8]));
            imem_write(9'd2, ins_csr_w(2'd0, 1'b0, r_csr, 4'd0));
            imem_write(9'd3, ins_sys(2'd1));
            set_pc(9'd0);
            @(negedge clk); run_en = 1'b1;
            for (j = 0; j < 10; j = j + 1) begin
                @(posedge clk);
                @(negedge clk);
                if (pc_out === 9'd2 && j >= 2) begin
                    host_csr_wr    = 1'b1;
                    host_csr_addr  = r_csr;
                    host_csr_wdata = (r_csr == 4'd1) ? 16'h005A : 16'h5AA5;
                    @(posedge clk);
                    @(negedge clk);
                    host_csr_wr = 1'b0;
                    @(posedge clk);
                    @(negedge clk);
                    run_en = 1'b0;
                    j = 10;
                end
            end
            csr_peek(r_csr, rd_val);
            if (rd_val !== exp_val) begin
                $display("FAIL %0d ns p3 collision csr[%0d]=%h exp=%h", $time, r_csr, rd_val, exp_val);
                errs = errs + 1;
            end
        end

        // PHY_RST mid-TX and mid-RX
        do_soft_reset;
        csr_write(4'd3, 16'h0080);
        csr_write(4'd5, 16'h00F0);
        csr_write(4'd12, 16'hA5A5);
        csr_write(4'd6, 16'h0001);
        repeat (6) @(posedge clk);
        csr_write(4'd6, 16'h0004); // PHY_RST=1, TX_EN=0
        if (tx_busy !== 1'b0) begin
            $display("FAIL %0d ns p3 PHY_RST did not clear tx_busy", $time);
            errs = errs + 1;
        end
        csr_write(4'd3, 16'h0010);
        csr_write(4'd5, 16'h0030);
        csr_write(4'd12, 16'h0005);
        csr_write(4'd6, 16'h0001);
        repeat (16) @(posedge clk);
        @(negedge clk); #4;
        if (tx_busy !== 1'b0) begin
            $display("FAIL %0d ns p3 post-PHY_RST TX hung", $time);
            errs = errs + 1;
        end
        do_soft_reset;
        csr_write(4'd4, 16'h0060); // SYNC_MODE=3, MSB-first, P2
        csr_write(4'd5, 16'h0070); // 8 bits
        csr_write(4'd6, 16'h0002); // RX_EN=1
        rx_send_spi_word(16'h000F, 4, 1'b0, 1'b0, 1'b0, 1'b0);
        csr_write(4'd6, 16'h0006); // PHY_RST | RX_EN
        rx_send_spi_word(16'h00A5, 8, 1'b0, 1'b0, 1'b0, 1'b0);
        step_pin(cur_pin_in);
        if (rx_empty !== 1'b0 || rx_head !== 16'h00A5) begin
            $display("FAIL %0d ns p3 PHY_RST mid-RX head=%h empty=%b", $time, rx_head, rx_empty);
            errs = errs + 1;
        end

        // TX FIFO push priority: core PUSH > tx_ext_push > host CSR 12 (verified via SPI Master capture)
        do_soft_reset;
        imem_write(9'd0, ins_ldi(2'd0, 2'd0, 8'h01));
        imem_write(9'd1, ins_ldi(2'd0, 2'd1, 8'h10));
        imem_write(9'd2, ins_fifo(2'd0, 2'd0, 2'd0, 6'd0)); // PUSH R0 (1001)
        imem_write(9'd3, ins_sys(2'd1));
        set_pc(9'd0);
        @(negedge clk); run_en = 1'b1;
        for (j = 0; j < 10; j = j + 1) begin
            @(posedge clk); @(negedge clk);
            if (pc_out === 9'd2 && j >= 2) begin
                tx_ext_push = 1'b1; tx_ext_data = 16'h2002;
                host_csr_wr = 1'b1; host_csr_addr = 4'd12; host_csr_wdata = 16'h3003;
                @(posedge clk); @(negedge clk);
                tx_ext_push = 1'b0; host_csr_wr = 1'b0;
                @(posedge clk); @(negedge clk);
                run_en = 1'b0;
                j = 10;
            end
        end
        // tx_ext_push > host CSR 12
        @(negedge clk);
        tx_ext_push = 1'b1; tx_ext_data = 16'h2002;
        host_csr_wr = 1'b1; host_csr_addr = 4'd12; host_csr_wdata = 16'h4004;
        @(posedge clk); @(negedge clk);
        tx_ext_push = 1'b0; host_csr_wr = 1'b0;
        // Host push #3, #4, over-push #5 ignored
        csr_write(4'd12, 16'h3003);
        csr_write(4'd12, 16'h4004);
        csr_write(4'd12, 16'h9999);
        @(negedge clk); tx_ext_push = 1'b1; tx_ext_data = 16'h8888;
        @(posedge clk); @(negedge clk); tx_ext_push = 1'b0;
        csr_peek(4'd12, rd_val);
        if (rd_val !== 16'd4 || tx_full !== 1'b1) begin
            $display("FAIL %0d ns p3 tx fifo prio cnt=%h full=%b", $time, rd_val, tx_full);
            errs = errs + 1;
        end
        // Shift out all 4 words in SPI mode 0 and verify exact FIFO order (1001, 2002, 3003, 4004)
        csr_write(4'd3, 16'h0020); // PERIOD=2
        csr_write(4'd4, 16'h0018); // PIN_DRIVE=3, CPOL=0, CPHA=0, MSB-first
        csr_write(4'd5, 16'h00F0); // 16 bits
        csr_write(4'd6, 16'h0001); // TX_EN=1
        capture_spi0_words(4, 350);
        csr_write(4'd6, 16'h0000);
        if (cap_cnt !== 4 || cap_words[0] !== 16'h1001 || cap_words[1] !== 16'h2002 ||
            cap_words[2] !== 16'h3003 || cap_words[3] !== 16'h4004) begin
            $display("FAIL %0d ns p3 tx fifo order cnt=%0d got=%h,%h,%h,%h",
                $time, cap_cnt, cap_words[0], cap_words[1], cap_words[2], cap_words[3]);
            errs = errs + 1;
        end

        // RX FIFO pop priority: preload via CSR 13, then test core POP > rx_pipe_pop > host CSR 13
        csr_write(4'd13, 16'h1001);
        csr_write(4'd13, 16'h2002);
        csr_write(4'd13, 16'h3003);
        csr_write(4'd13, 16'h4004);
        imem_write(9'd0, ins_fifo(2'd1, 2'd0, 2'd0, 6'd0)); // POP R0
        imem_write(9'd1, ins_csr_w(2'd0, 1'b0, 4'd0, 4'd0)); // PIN_MAP <= R0
        imem_write(9'd2, ins_sys(2'd1));
        set_pc(9'd0);
        @(negedge clk); run_en = 1'b1;
        // Cycle 0: HALT->PREFETCH, Cycle 1: PREFETCH->RUN, Cycle 2: POP executes
        @(posedge clk); @(negedge clk);
        @(posedge clk); @(negedge clk);
        rx_pipe_pop = 1'b1; host_csr_rd = 1'b1; host_csr_addr = 4'd13;
        @(posedge clk); @(negedge clk);
        rx_pipe_pop = 1'b0; host_csr_rd = 1'b0;
        @(posedge clk); @(negedge clk);
        @(posedge clk); @(negedge clk);
        run_en = 1'b0;
        #4;
        if (pin_map !== 16'h1001 || rx_head !== 16'h2002) begin
            $display("FAIL %0d ns p3 rx pop prio1 map=%h head=%h exp=1001,2002", $time, pin_map, rx_head);
            errs = errs + 1;
        end
        // rx_pipe_pop > host CSR 13
        @(negedge clk); rx_pipe_pop = 1'b1; host_csr_rd = 1'b1; host_csr_addr = 4'd13;
        @(posedge clk); @(negedge clk); rx_pipe_pop = 1'b0; host_csr_rd = 1'b0; #4;
        if (rx_head !== 16'h3003) begin
            $display("FAIL %0d ns p3 rx pop prio2 head=%h exp=3003", $time, rx_head);
            errs = errs + 1;
        end
        csr_read(4'd13, w2);
        csr_read(4'd13, w3);
        csr_read(4'd13, rd_val);
        if (w2 !== 16'h3003 || w3 !== 16'h4004 || rd_val !== 16'h0000 || rx_empty !== 1'b1) begin
            $display("FAIL %0d ns p3 rx drain %h %h %h empty=%b", $time, w2, w3, rd_val, rx_empty);
            errs = errs + 1;
        end

        // 400-cycle Random Host CSR / FIFO / Pin-Override Golden Model
        do_soft_reset;
        ph_csr0 = 16'd0; ph_csr1 = 16'd0; ph_csr3 = 16'h0010; ph_csr4 = 16'd0;
        ph_csr5 = 16'd0; ph_csr7 = 16'd0; ph_csr8 = 16'd0; ph_csr9 = 16'd0;
        ph_csr10 = 16'd0; ph_csr11 = 16'd0; ph_csr14 = 16'd0;
        ph_pin_prev = 4'd0; ph_rise_st = 4'd0; ph_fall_st = 4'd0;
        ph_pipe_tx = 1'b0; ph_pipe_rx = 1'b0;
        ph_tx_rd = 2'd0; ph_tx_wr = 2'd0; ph_tx_cnt = 3'd0;
        ph_rx_rd = 2'd0; ph_rx_wr = 2'd0; ph_rx_cnt = 3'd0;
        ph_rng = 32'hACE1_1357;

        for (i = 0; i < 400; i = i + 1) begin
            ph_rng    = {ph_rng[30:0], ph_rng[31] ^ ph_rng[21] ^ ph_rng[1] ^ ph_rng[0]};
            r_srst    = (ph_rng[7:0] < 8'd6);
            r_hwr     = ph_rng[8];
            r_hrd     = ph_rng[9];
            r_ext     = ph_rng[10];
            r_pop     = ph_rng[11];
            r_haddr   = ph_rng[15:12];
            r_hwdata  = {ph_rng[23:16], ph_rng[31:24]};
            r_extdata = {ph_rng[27:20], ph_rng[19:12]};
            r_pin     = ph_rng[3:0];

            if (r_haddr == 4'd6) r_hwdata[1:0] = 2'b00;
            if (r_hwr && r_haddr == 4'd6 && r_hwdata[3]) r_ext = 1'b0;
            if (r_hwr && r_haddr == 4'd6 && r_hwdata[4]) r_pop = 1'b0;
            if (r_hwr && r_haddr == 4'd13 && ph_rx_cnt == 3'd4) r_hwr = 1'b0;
            if (r_hwr && r_haddr == 4'd13 && ph_rx_cnt == 3'd0) begin
                r_pop = 1'b0;
                r_hrd = 1'b0;
            end
            if (r_hwr && r_haddr == 4'd13) r_hrd = 1'b0;

            @(negedge clk);
            soft_rst       = r_srst;
            host_csr_wr    = r_hwr;
            host_csr_rd    = r_hrd;
            host_csr_addr  = r_haddr;
            host_csr_wdata = r_hwdata;
            tx_ext_push    = r_ext;
            tx_ext_data    = r_extdata;
            rx_pipe_pop    = r_pop;
            pin_in         = r_pin;
            cur_pin_in     = r_pin;
            #4;

            ph_exp_head = (ph_rx_cnt > 3'd0) ? ph_rx_fifo[ph_rx_rd] : 16'h0000;
            case (r_haddr)
                4'd0:  ph_exp_hrd = ph_csr0;
                4'd1:  ph_exp_hrd = {8'd0, ph_csr1[7:0]};
                4'd2:  ph_exp_hrd = {4'd0, ph_fall_st, ph_rise_st, r_pin};
                4'd3:  ph_exp_hrd = ph_csr3;
                4'd4:  ph_exp_hrd = ph_csr4;
                4'd5:  ph_exp_hrd = {1'b0, ph_csr5[14:0]};
                4'd6:  ph_exp_hrd = {ph_rx_cnt, 6'd0, (ph_rx_cnt == 3'd4), (ph_rx_cnt == 3'd0),
                                     (ph_tx_cnt == 3'd0), (ph_tx_cnt == 3'd4), (ph_tx_cnt != 3'd0), 2'b00};
                4'd7:  ph_exp_hrd = ph_csr7;
                4'd8:  ph_exp_hrd = ph_csr8;
                4'd9:  ph_exp_hrd = ph_csr9;
                4'd10: ph_exp_hrd = ph_csr10;
                4'd11: ph_exp_hrd = ph_csr11;
                4'd12: ph_exp_hrd = {13'd0, ph_tx_cnt};
                4'd13: ph_exp_hrd = ph_exp_head;
                4'd14: ph_exp_hrd = ph_csr14;
                4'd15: ph_exp_hrd = 16'h0000;
            endcase

            ph_p0_drv  = (ph_csr4[4:3] == 2'd2) && ph_csr4[15];
            ph_p1_drv  = (ph_csr4[4:3] == 2'd2) && ph_csr4[15];
            ph_p0_val  = 1'b0; ph_p0_oe = 1'b1;
            ph_p1_val  = 1'b0; ph_p1_oe = 1'b1;
            ph_exp_out = {ph_csr1[3:2], (ph_p1_drv ? ph_p1_val : ph_csr1[1]), (ph_p0_drv ? ph_p0_val : ph_csr1[0])};
            ph_exp_oe  = {ph_csr1[7:6], (ph_p1_drv ? ph_p1_oe  : ph_csr1[5]), (ph_p0_drv ? ph_p0_oe  : ph_csr1[4])};

            if (host_csr_rdata !== ph_exp_hrd || rx_head !== ph_exp_head ||
                pipe_tx_en !== ph_pipe_tx || pipe_rx_en !== ph_pipe_rx ||
                tx_busy !== (ph_tx_cnt != 3'd0) || tx_full !== (ph_tx_cnt == 3'd4) ||
                rx_empty !== (ph_rx_cnt == 3'd0) || pin_map !== ph_csr0 ||
                pin_out !== ph_exp_out || pin_oe !== ph_exp_oe) begin
                $display("FAIL %0d ns p3 rand i=%0d a=%0d rd=%h/%h head=%h/%h out=%b/%b oe=%b/%b",
                    $time, i, r_haddr, host_csr_rdata, ph_exp_hrd, rx_head, ph_exp_head,
                    pin_out, ph_exp_out, pin_oe, ph_exp_oe);
                errs = errs + 1;
            end

            @(posedge clk);

            if (r_srst) begin
                ph_csr0 = 16'd0; ph_csr1 = 16'd0; ph_csr3 = 16'h0010; ph_csr4 = 16'd0;
                ph_csr5 = 16'd0; ph_csr7 = 16'd0; ph_csr8 = 16'd0; ph_csr9 = 16'd0;
                ph_csr10 = 16'd0; ph_csr11 = 16'd0; ph_csr14 = 16'd0;
                ph_pin_prev = 4'd0; ph_rise_st = 4'd0; ph_fall_st = 4'd0;
                ph_pipe_tx = 1'b0; ph_pipe_rx = 1'b0;
                ph_tx_rd = 2'd0; ph_tx_wr = 2'd0; ph_tx_cnt = 3'd0;
                ph_rx_rd = 2'd0; ph_rx_wr = 2'd0; ph_rx_cnt = 3'd0;
            end else begin
                ph_pr = r_pin & (~ph_pin_prev);
                ph_pf = (~r_pin) & ph_pin_prev;
                ph_clr_r = (r_hwr && r_haddr == 4'd2) ? r_hwdata[7:4]  : 4'd0;
                ph_clr_f = (r_hwr && r_haddr == 4'd2) ? r_hwdata[11:8] : 4'd0;
                ph_pin_prev = r_pin;
                ph_rise_st  = (ph_rise_st & (~ph_clr_r)) | ph_pr;
                ph_fall_st  = (ph_fall_st & (~ph_clr_f)) | ph_pf;

                if (r_hwr) begin
                    case (r_haddr)
                        4'd0:  ph_csr0  = r_hwdata;
                        4'd1:  ph_csr1  = {8'd0, r_hwdata[7:0]};
                        4'd3:  ph_csr3  = r_hwdata;
                        4'd4:  ph_csr4  = r_hwdata;
                        4'd5:  ph_csr5  = {1'b0, r_hwdata[14:0]};
                        4'd6:  begin ph_pipe_tx = r_hwdata[6]; ph_pipe_rx = r_hwdata[7]; end
                        4'd7:  ph_csr7  = r_hwdata;
                        4'd8:  ph_csr8  = r_hwdata;
                        4'd9:  ph_csr9  = r_hwdata;
                        4'd10: ph_csr10 = r_hwdata;
                        4'd11: ph_csr11 = r_hwdata;
                        4'd14: ph_csr14 = r_hwdata;
                        default: ;
                    endcase
                end

                if (r_hwr && r_haddr == 4'd6 && r_hwdata[3]) begin
                    ph_tx_rd = 2'd0; ph_tx_wr = 2'd0; ph_tx_cnt = 3'd0;
                end else begin
                    ph_tx_push_en  = r_ext || (r_hwr && r_haddr == 4'd12);
                    ph_tx_push_val = r_ext ? r_extdata : r_hwdata;
                    if (ph_tx_push_en && ph_tx_cnt < 3'd4) begin
                        ph_tx_fifo[ph_tx_wr] = ph_tx_push_val;
                        ph_tx_wr  = ph_tx_wr + 2'd1;
                        ph_tx_cnt = ph_tx_cnt + 3'd1;
                    end
                end

                if (r_hwr && r_haddr == 4'd6 && r_hwdata[4]) begin
                    ph_rx_rd = 2'd0; ph_rx_wr = 2'd0; ph_rx_cnt = 3'd0;
                end else begin
                    ph_rx_push_en = (r_hwr && r_haddr == 4'd13);
                    ph_rx_pop_en  = (r_pop || (r_hrd && r_haddr == 4'd13));
                    if (ph_rx_push_en && ph_rx_cnt < 3'd4) begin
                        ph_rx_fifo[ph_rx_wr] = r_hwdata;
                        ph_rx_wr  = ph_rx_wr + 2'd1;
                        ph_rx_cnt = ph_rx_cnt + 3'd1;
                    end
                    if (ph_rx_pop_en && ph_rx_cnt > 3'd0) begin
                        ph_rx_rd  = ph_rx_rd + 2'd1;
                        ph_rx_cnt = ph_rx_cnt - 3'd1;
                    end
                end
            end
        end
        @(negedge clk);
        idle_inputs;

        if (errs == 0) $display("PASS 3 host csr muxing");

        // =====================================================================
        // PROMISE 4: Pin override resolution & active PHY TX / SPI duplex
        // =====================================================================
        do_soft_reset;
        errs = 0;

        // 4a. GPIO passthrough when PHY idle
        csr_write(4'd1, 16'h00A5);
        if (pin_oe !== 4'b1010 || pin_out !== 4'b0101) begin $display("FAIL %0d ns p4 gpio A5", $time); errs = errs + 1; end
        csr_write(4'd1, 16'h005A);
        if (pin_oe !== 4'b0101 || pin_out !== 4'b1010) begin $display("FAIL %0d ns p4 gpio 5A", $time); errs = errs + 1; end
        csr_write(4'd1, 16'h00FF);
        if (pin_oe !== 4'b1111 || pin_out !== 4'b1111) begin $display("FAIL %0d ns p4 gpio FF", $time); errs = errs + 1; end

        // 4b. Push-pull (PIN_DRIVE=0) idle_p0 override (P0 overridden, P3:1 pass through)
        csr_write(4'd4, 16'h0000); // PIN_DRIVE=0
        csr_write(4'd6, 16'h0001); // TX_EN=1
        csr_write(4'd1, 16'h00A5); // gpio_oe=1010, gpio_out=0101 (idle_p0=1)
        if (pin_oe !== 4'b1011 || pin_out !== 4'b0101) begin $display("FAIL %0d ns p4 pp idle=1 oe=%b out=%b", $time, pin_oe, pin_out); errs = errs + 1; end
        csr_write(4'd1, 16'h004A); // gpio_oe=0100, gpio_out=1010 (idle_p0=0)
        if (pin_oe !== 4'b0101 || pin_out !== 4'b1010) begin $display("FAIL %0d ns p4 pp idle=0 oe=%b out=%b", $time, pin_oe, pin_out); errs = errs + 1; end

        // 4c. Open-drain (PIN_DRIVE=1) idle_p0 override
        csr_write(4'd4, 16'h0008); // PIN_DRIVE=1
        csr_write(4'd1, 16'h00FF);
        if (pin_oe !== 4'b1110 || pin_out !== 4'b1110) begin $display("FAIL %0d ns p4 od idle=1 oe=%b out=%b", $time, pin_oe, pin_out); errs = errs + 1; end
        csr_write(4'd1, 16'h0000);
        if (pin_oe !== 4'b0001 || pin_out !== 4'b0000) begin $display("FAIL %0d ns p4 od idle=0 oe=%b out=%b", $time, pin_oe, pin_out); errs = errs + 1; end

        // 4d. Differential (PIN_DRIVE=2) idle_p0 & FORCE_SE0
        csr_write(4'd6, 16'h0000);
        csr_write(4'd4, 16'h0010); // PIN_DRIVE=2
        csr_write(4'd6, 16'h0001); // TX_EN=1
        csr_write(4'd1, 16'h0089); // P3:2 oe=10,out=10; idle_p0=1 -> P0=1,P1=0,oe=11
        if (pin_oe !== 4'b1011 || pin_out !== 4'b1001) begin $display("FAIL %0d ns p4 diff idle=1 oe=%b out=%b", $time, pin_oe, pin_out); errs = errs + 1; end
        csr_write(4'd1, 16'h0044); // P3:2 oe=01,out=01; idle_p0=0 -> P0=0,P1=1,oe=11
        if (pin_oe !== 4'b0111 || pin_out !== 4'b0110) begin $display("FAIL %0d ns p4 diff idle=0 oe=%b out=%b", $time, pin_oe, pin_out); errs = errs + 1; end
        csr_write(4'd6, 16'h0000);
        csr_write(4'd4, 16'h8010); // FORCE_SE0=1, PIN_DRIVE=2, TX_EN=0
        csr_write(4'd1, 16'h000F);
        if (pin_oe !== 4'b0011 || pin_out !== 4'b1100) begin $display("FAIL %0d ns p4 se0 #1 oe=%b out=%b", $time, pin_oe, pin_out); errs = errs + 1; end
        csr_write(4'd1, 16'h00C7);
        if (pin_oe !== 4'b1111 || pin_out !== 4'b0100) begin $display("FAIL %0d ns p4 se0 #2 oe=%b out=%b", $time, pin_oe, pin_out); errs = errs + 1; end

        // 4e. Clocked (PIN_DRIVE=3) idle CPOL=0 & CPOL=1
        csr_write(4'd4, 16'h0018); csr_write(4'd6, 16'h0001); csr_write(4'd1, 16'h0086);
        if (pin_oe !== 4'b1011 || pin_out !== 4'b0100) begin $display("FAIL %0d ns p4 clk cpol=0 oe=%b out=%b", $time, pin_oe, pin_out); errs = errs + 1; end
        csr_write(4'd4, 16'h0118); csr_write(4'd1, 16'h0049);
        if (pin_oe !== 4'b0111 || pin_out !== 4'b1011) begin $display("FAIL %0d ns p4 clk cpol=1 oe=%b out=%b", $time, pin_oe, pin_out); errs = errs + 1; end

        // 4f. Active TX symbol verification across PIN_DRIVE 0, 1, 2 preserving GPIO P3:2
        do_soft_reset;
        csr_write(4'd1, 16'h00A6); // gpio_oe=1010, gpio_out=0110
        csr_write(4'd3, 16'h0000); // PERIOD=0 -> eff 1
        csr_write(4'd4, 16'h0080); // NRZ, push-pull, LSB
        csr_write(4'd5, 16'h0030); // 4 bits
        csr_write(4'd12, 16'h000A);
        exp_syms = 128'd0; exp_syms[7:0] = 8'b11_00_11_00;
        csr_write(4'd6, 16'h0001);
        verify_tx_symbols(1, 8, exp_syms, 1, 4'd0, 2'd0, 4'b0110, 4'b1010, 1);

        do_soft_reset;
        csr_write(4'd1, 16'h00C9); // gpio_oe=1100, gpio_out=1001
        csr_write(4'd3, 16'h0020); // PERIOD=2
        csr_write(4'd4, 16'h0108); // CPOL=1, open-drain, NRZ, MSB
        csr_write(4'd5, 16'h0030); // 4 bits
        csr_write(4'd12, 16'h000C);
        exp_syms = 128'd0; exp_syms[7:0] = 8'b11_11_00_00;
        csr_write(4'd6, 16'h0001);
        verify_tx_symbols(1, 8, exp_syms, 2, 4'd0, 2'd1, 4'b1001, 4'b1100, 2);

        do_soft_reset;
        csr_write(4'd1, 16'h0084); // gpio_oe=1000, gpio_out=0100
        csr_write(4'd3, 16'h0028); // PERIOD=2, FRAC=8
        csr_write(4'd4, 16'h0013); // Manchester, diff (PIN_DRIVE=2), MSB, CPOL=0
        csr_write(4'd5, 16'h0030); // 4 bits
        csr_write(4'd12, 16'h000B); // 1011 -> sym0=~e, sym1=e -> 01, 10, 01, 01 (index 0..7)
        exp_syms = 128'd0; exp_syms[7:0] = 8'b10_10_01_10;
        csr_write(4'd6, 16'h0001);
        verify_tx_symbols(1, 8, exp_syms, 2, 4'd8, 2'd2, 4'b0100, 4'b1000, 3);

        // 4g. SPI Master PIN_DRIVE=3, DUPLEX=1 across ALL 4 (CPOL, CPHA) modes + live P3:2 GPIO check
        for (i = 0; i < 4; i = i + 1) begin
            do_soft_reset;
            csr_write(4'd1, 16'h00C4); // P3:2 oe=11, out=01
            csr_write(4'd3, 16'h0040); // PERIOD=4
            csr_write(4'd4, {5'd0, 1'b1, i[0], i[1], 3'd0, 2'd3, 3'd0});
            csr_write(4'd5, 16'h0070); // 8 bits
            spi_tx_word    = 16'h00A5 ^ {14'd0, i[1:0]};
            spi_slave_word = 16'h005C ^ {12'd0, i[1:0], 2'd0};
            csr_write(4'd12, spi_tx_word);
            @(negedge clk);
            if (i[0] == 1'b0) pin_in = {1'b0, spi_slave_word[7], 2'b00};
            else              pin_in = 4'b0000;
            cur_pin_in = pin_in;
            @(posedge clk);
            csr_write(4'd6, 16'h0003); // TX_EN=1, RX_EN=1
            prev_sck   = i[1];
            spi_rx_cap = 16'd0;
            spi_rx_idx = 0;
            spi_tx_idx = (i[0] == 1'b0) ? 1 : 0;
            for (cyc = 0; cyc < 80; cyc = cyc + 1) begin
                @(negedge clk);
                #4;
                if (pin_out[3:2] !== 2'b01 || pin_oe[3:2] !== 2'b11 || pin_oe[1:0] !== 2'b11) begin
                    $display("FAIL %0d ns p4 spi mode=%0d pin_out=%b pin_oe=%b", $time, i, pin_out, pin_oe);
                    errs = errs + 1;
                end
                cur_sck    = pin_out[1];
                lead_edge  = (i[1] == 1'b0) ? (!prev_sck && cur_sck) : (prev_sck && !cur_sck);
                trail_edge = (i[1] == 1'b0) ? (prev_sck && !cur_sck) : (!prev_sck && cur_sck);
                if (i[0] == 1'b0) begin
                    if (lead_edge && spi_rx_idx < 8) begin
                        spi_rx_cap = {spi_rx_cap[14:0], pin_out[0]};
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
                        spi_rx_cap = {spi_rx_cap[14:0], pin_out[0]};
                        spi_rx_idx = spi_rx_idx + 1;
                    end
                end
                prev_sck = cur_sck;
                @(posedge clk);
            end
            csr_read(4'd13, rd_val);
            if (spi_rx_idx !== 8 || spi_rx_cap !== spi_tx_word || rd_val !== spi_slave_word) begin
                $display("FAIL %0d ns p4 spi mode=%0d mosi=%h/%h miso=%h/%h cnt=%0d",
                    $time, i, spi_rx_cap, spi_tx_word, rd_val, spi_slave_word, spi_rx_idx);
                errs = errs + 1;
            end
        end

        if (errs == 0) $display("PASS 4 pin override resolution");

        // =====================================================================
        // PROMISE 5: Status wiring and 1-to-1 core-PHY interconnect
        // =====================================================================
        do_soft_reset;
        errs = 0;

        // 5a. Top-level status flags: tx_busy, tx_full, rx_empty (including tx_active && tx_empty)
        if (tx_busy !== 1'b0 || tx_full !== 1'b0 || rx_empty !== 1'b1) begin
            $display("FAIL %0d ns p5 init flags %b %b %b", $time, tx_busy, tx_full, rx_empty);
            errs = errs + 1;
        end
        for (i = 1; i <= 4; i = i + 1) begin
            csr_write(4'd12, 16'h0100 + i[15:0]);
            if (tx_busy !== 1'b1 || tx_full !== (i == 4)) begin
                $display("FAIL %0d ns p5 tx push %0d busy=%b full=%b", $time, i, tx_busy, tx_full);
                errs = errs + 1;
            end
        end
        csr_write(4'd6, 16'h0008); // TX_FLUSH
        if (tx_busy !== 1'b0 || tx_full !== 1'b0) begin
            $display("FAIL %0d ns p5 tx flush busy=%b full=%b", $time, tx_busy, tx_full);
            errs = errs + 1;
        end
        // Verify tx_busy stays 1 while shifting after TX_FIFO empties
        csr_write(4'd3, 16'h0040);
        csr_write(4'd5, 16'h0070);
        csr_write(4'd12, 16'h00A5);
        csr_write(4'd6, 16'h0001);
        saw_tx_active_empty = 1'b0;
        for (i = 0; i < 40; i = i + 1) begin
            @(negedge clk); host_csr_rd = 1'b0; host_csr_wr = 1'b0; host_csr_addr = 4'd6; #4;
            if (host_csr_rdata[4] === 1'b1 && tx_busy === 1'b1) saw_tx_active_empty = 1'b1;
            if (tx_busy !== host_csr_rdata[2] || tx_full !== host_csr_rdata[3] || rx_empty !== host_csr_rdata[5]) begin
                $display("FAIL %0d ns p5 status mismatch out=%b%b%b csr6=%h",
                    $time, tx_busy, tx_full, rx_empty, host_csr_rdata);
                errs = errs + 1;
            end
            @(posedge clk);
        end
        if (!saw_tx_active_empty) begin
            $display("FAIL %0d ns p5 never saw tx_active with tx_empty", $time);
            errs = errs + 1;
        end

        // 5b. pin_rise / pin_fall core -> PHY via SYNC_MODE=3 across all 4 (CPOL, CPHA) modes & RX_ON_P0=0/1
        for (i = 0; i < 4; i = i + 1) begin
            do_soft_reset;
            // bit14=RX_ON_P0 (test 0 for modes 0,1 and 1 for modes 2,3), bits6:5=SYNC_MODE=3, bit8=CPOL, bit9=CPHA
            csr_write(4'd4, {1'b0, i[1], 4'd0, i[0], i[1], 1'b0, 2'd3, 5'd0});
            csr_write(4'd5, 16'h0070); // 8 bits, MSB-first
            // Pre-position P1 at idle CPOL before enabling RX
            step_pin({2'b00, i[1], 1'b0});
            csr_write(4'd6, 16'h0002); // RX_EN=1
            exp_val = 16'h00A5 ^ {14'd0, i[1:0]};
            rx_send_spi_word(exp_val, 8, 1'b0, i[1], i[0], i[1]);
            // Wait 1 idle cycle so trailing-edge FIFO push commits cleanly (CPHA=1)
            step_pin(cur_pin_in);
            csr_read(4'd13, rd_val);
            if (rd_val !== exp_val) begin
                $display("FAIL %0d ns p5 sync_mode3 mode=%0d got=%h exp=%h", $time, i, rd_val, exp_val);
                errs = errs + 1;
            end
        end

        // 5c. crc_step_en / crc_step_bit: core CRCSTEP running IEEE CRC-32 ("123456789") & CAN CRC-15
        do_soft_reset;
        csr_write(4'd5,  16'h0100); // CRC_DIR=1 (LSB-first reflected)
        csr_write(4'd8,  16'h8320); // IEEE 802.3 poly lo
        csr_write(4'd9,  16'hEDB8); // IEEE 802.3 poly hi
        csr_write(4'd10, 16'hFFFF); // init lo
        csr_write(4'd11, 16'hFFFF); // init hi

        // Program: step 8 bits of R0 via CRCSTEP + SHR R0, 1
        imem_write(9'd0, ins_ldi(2'd1, 2'd0, 8'd8));          // R1 = 8
        imem_write(9'd1, ins_alu(2'd0, 2'd0, 4'hE, 4'd0));    // CRCSTEP R0[0]
        imem_write(9'd2, ins_alu(2'd0, 2'd0, 4'h9, 4'd1));    // SHR R0, 1
        imem_write(9'd3, ins_djnz(2'd1, 9'd1));               // DJNZ R1, 1
        imem_write(9'd4, ins_sys(2'd1));                      // HALT

        for (i = 0; i < 9; i = i + 1) begin
            b_tmp = ascii_123456789[i];
            imem_write(9'd10, ins_ldi(2'd0, 2'd0, b_tmp));
            imem_write(9'd11, ins_jmp(9'd0));
            set_pc(9'd10);
            run_until_halt(40, cyc, got_halt);
            if (!got_halt) begin
                $display("FAIL %0d ns p5 crc32 byte %0d hung", $time, i);
                errs = errs + 1;
            end
        end
        csr_read(4'd10, crc_lo_got);
        csr_read(4'd11, crc_hi_got);
        crc32_got = ~{crc_hi_got, crc_lo_got};
        if (crc32_got !== 32'hCBF4_3926) begin
            $display("FAIL %0d ns p5 crcstep IEEE32 got=%h exp=CBF43926", $time, crc32_got);
            errs = errs + 1;
        end

        // MSB-first CAN CRC-15 (width=14, poly=16'h4599) via CRCSTEP
        do_soft_reset;
        csr_write(4'd5,  16'h1C00); // CRC_DIR=0, CRC_WIDTH=14 (14 << 9 = 0x1C00)
        csr_write(4'd8,  16'h4599);
        csr_write(4'd9,  16'h0000);
        csr_write(4'd10, 16'h0000);
        csr_write(4'd11, 16'h0000);
        crc32_ref = 32'd0;
        w0 = 16'hA53C;
        for (i = 0; i < 16; i = i + 1)
            crc32_ref = crc_step_ref(crc32_ref, 32'h0000_4599, 1'b0, 5'd14, w0[i]);
        imem_write(9'd0, ins_ldi(2'd0, 2'd0, 8'h3C));
        imem_write(9'd1, ins_ldi(2'd0, 2'd1, 8'hA5));
        imem_write(9'd2, ins_ldi(2'd1, 2'd0, 8'd16));
        imem_write(9'd3, ins_alu(2'd0, 2'd0, 4'hE, 4'd0));
        imem_write(9'd4, ins_alu(2'd0, 2'd0, 4'h9, 4'd1));
        imem_write(9'd5, ins_djnz(2'd1, 9'd3));
        imem_write(9'd6, ins_sys(2'd1));
        set_pc(9'd0);
        run_until_halt(80, cyc, got_halt);
        csr_read(4'd10, crc_lo_got);
        csr_read(4'd11, crc_hi_got);
        if (!got_halt || {crc_hi_got, crc_lo_got} !== crc32_ref) begin
            $display("FAIL %0d ns p5 crcstep CAN15 got=%h_%h exp=%h", $time, crc_hi_got, crc_lo_got, crc32_ref);
            errs = errs + 1;
        end

        // 5d. late_flag -> lane_phy AND clr_late (host CSR6[5] and core CSR_W CSR6[5]) -> lane_core
        do_soft_reset;
        csr_write(4'd14, 16'h0010);
        imem_write(9'd0, ins_time(2'd0, 2'd3, 8'd0)); // WAITDL (late!)
        imem_write(9'd1, ins_sys(2'd1));
        set_pc(9'd0);
        @(negedge clk); time_now = 16'h0020;
        run_until_halt(20, cyc, got_halt);
        csr_peek(4'd6, rd_val);
        if (!got_halt || rd_val[12] !== 1'b1) begin $display("FAIL %0d ns p5 late_flag csr6=%h", $time, rd_val); errs = errs + 1; end
        csr_write(4'd6, 16'h0020); // host CLR_ERR
        csr_peek(4'd6, rd_val);
        if (rd_val[12] !== 1'b0) begin $display("FAIL %0d ns p5 host clr_late csr6=%h", $time, rd_val); errs = errs + 1; end
        imem_write(9'd0, ins_ldi(2'd0, 2'd0, 8'h00));
        imem_write(9'd1, ins_bstat(3'd0, 9'd3));
        imem_write(9'd2, ins_ldi(2'd0, 2'd0, 8'h01));
        imem_write(9'd3, ins_csr_w(2'd0, 1'b0, 4'd0, 4'd0));
        imem_write(9'd4, ins_sys(2'd1));
        set_pc(9'd0);
        run_until_halt(20, cyc, got_halt);
        if (!got_halt || pin_map !== 16'h0001) begin $display("FAIL %0d ns p5 core late not cleared map=%h", $time, pin_map); errs = errs + 1; end
        // Core CSR_W CSR6[5]=1 clears late_flag
        csr_write(4'd14, 16'h0010);
        imem_write(9'd0, ins_time(2'd0, 2'd3, 8'd0));
        imem_write(9'd1, ins_ldi(2'd0, 2'd0, 8'h20));
        imem_write(9'd2, ins_csr_w(2'd0, 1'b0, 4'd6, 4'd0));
        imem_write(9'd3, ins_sys(2'd1));
        set_pc(9'd0);
        @(negedge clk); time_now = 16'h0020;
        run_until_halt(20, cyc, got_halt);
        csr_peek(4'd6, rd_val);
        if (!got_halt || rd_val[12] !== 1'b0) begin $display("FAIL %0d ns p5 core clr_late csr6=%h", $time, rd_val); errs = errs + 1; end

        // 5e. lane_phy.phy_status -> lane_core.phy_status (all 7 core-visible flags: 1 and 0)
        do_soft_reset;
        csr_write(4'd7, 16'hFF5A);
        csr_write(4'd5, 16'h4072); // MATCH_EN=1, 8-bit, STUFF_LEN=2
        csr_write(4'd4, 16'h00E0); // SYNC_MODE=3, LSB_FIRST=1
        csr_write(4'd6, 16'h0002); // RX_EN=1
        rx_send_spi_word(16'h005A, 8, 1'b1, 1'b0, 1'b0, 1'b0); // sync_hit=1
        rx_send_spi_word(16'h00FF, 8, 1'b1, 1'b0, 1'b0, 1'b0); // stuff_err=1
        step_pin(cur_pin_in);
        csr_write(4'd4, 16'h2000); // DIFF_RX=1
        hold_pin_cycles(4'b0000, 3); // se0_det=1
        csr_write(4'd3, 16'h0040);
        csr_write(4'd4, 16'h0043); // SYNC_MODE=2, Manchester
        step_pin(4'b0000);
        hold_pin_cycles(4'b0100, 30); // code_err=1
        csr_write(4'd6, 16'h0000);
        csr_write(4'd12, 16'h0001); csr_write(4'd12, 16'h0002);
        csr_write(4'd12, 16'h0003); csr_write(4'd12, 16'h0004);
        csr_write(4'd13, 16'h0099);

        imem_write(9'd0,  ins_ldi(2'd0, 2'd0, 8'd0));
        imem_write(9'd1,  ins_bstat(3'd5, 9'd3));             // tx_busy
        imem_write(9'd2,  ins_jmp(9'd4));
        imem_write(9'd3,  ins_alu(2'd0, 2'd0, 4'hD, 4'h1));
        imem_write(9'd4,  ins_bcc(3'd7, 9'd2));               // !tx_full -> skip bit 1
        imem_write(9'd5,  ins_alu(2'd0, 2'd0, 4'hD, 4'h2));
        imem_write(9'd6,  ins_bcc(3'd6, 9'd2));               // !rx_empty -> set bit 2
        imem_write(9'd7,  ins_jmp(9'd9));
        imem_write(9'd8,  ins_alu(2'd0, 2'd0, 4'hD, 4'h4));
        imem_write(9'd9,  ins_bstat(3'd1, 9'd11));            // sync_hit
        imem_write(9'd10, ins_jmp(9'd12));
        imem_write(9'd11, ins_alu(2'd0, 2'd0, 4'hD, 4'h8));
        imem_write(9'd12, ins_ldi(2'd1, 2'd0, 8'd0));
        imem_write(9'd13, ins_bstat(3'd3, 9'd15));            // stuff_err
        imem_write(9'd14, ins_jmp(9'd16));
        imem_write(9'd15, ins_alu(2'd1, 2'd0, 4'hD, 4'h1));
        imem_write(9'd16, ins_bstat(3'd2, 9'd18));            // code_err
        imem_write(9'd17, ins_jmp(9'd19));
        imem_write(9'd18, ins_alu(2'd1, 2'd0, 4'hD, 4'h2));
        imem_write(9'd19, ins_bstat(3'd4, 9'd21));            // se0_det
        imem_write(9'd20, ins_jmp(9'd22));
        imem_write(9'd21, ins_alu(2'd1, 2'd0, 4'hD, 4'h4));
        imem_write(9'd22, ins_alu(2'd1, 2'd0, 4'h8, 4'h4));
        imem_write(9'd23, ins_alu(2'd0, 2'd1, 4'h4, 4'h0));
        imem_write(9'd24, ins_csr_w(2'd0, 1'b0, 4'd0, 4'd0));
        imem_write(9'd25, ins_sys(2'd1));
        set_pc(9'd0);
        run_until_halt(60, cyc, got_halt);
        if (!got_halt || pin_map !== 16'h007F) begin
            $display("FAIL %0d ns p5 phy_status all-1 halt=%b map=%h", $time, got_halt, pin_map);
            errs = errs + 1;
        end
        imem_write(9'd26, ins_wait_ev(1'b0, 2'd0, 4'd8,  5'd0));
        imem_write(9'd27, ins_wait_ev(1'b0, 2'd0, 4'd9,  5'd0));
        imem_write(9'd28, ins_wait_ev(1'b0, 2'd0, 4'd10, 5'd0));
        imem_write(9'd29, ins_wait_ev(1'b0, 2'd0, 4'd12, 5'd0));
        imem_write(9'd30, ins_sys(2'd1));
        set_pc(9'd26);
        run_until_halt(20, cyc, got_halt);
        if (!got_halt) begin $display("FAIL %0d ns p5 wait_ev phy flags hung", $time); errs = errs + 1; end

        csr_write(4'd6, 16'h0038); // CLR_ERR + RX_FLUSH + TX_FLUSH
        set_pc(9'd0);
        run_until_halt(60, cyc, got_halt);
        if (!got_halt || pin_map !== 16'h0000) begin
            $display("FAIL %0d ns p5 phy_status all-0 halt=%b map=%h", $time, got_halt, pin_map);
            errs = errs + 1;
        end

        // 5f. core phy_csr_* read/write round-trip across PHY CSRs
        do_soft_reset;
        imem_write(9'd0, ins_ldi(2'd0, 2'd0, 8'h34));
        imem_write(9'd1, ins_ldi(2'd0, 2'd1, 8'h12));
        imem_write(9'd2, ins_csr_w(2'd0, 1'b0, 4'd7, 4'd0));  // MATCH_CFG = 1234
        imem_write(9'd3, ins_csr_r(2'd1, 4'd7));              // R1 = MATCH_CFG
        imem_write(9'd4, ins_csr_w(2'd1, 1'b0, 4'd0, 4'd0));  // PIN_MAP = R1
        imem_write(9'd5, ins_sys(2'd1));
        set_pc(9'd0);
        run_until_halt(20, cyc, got_halt);
        if (!got_halt || pin_map !== 16'h1234) begin
            $display("FAIL %0d ns p5 core phy_csr rw map=%h", $time, pin_map);
            errs = errs + 1;
        end

        if (errs == 0) $display("PASS 5 status wiring and core-phy interconnect");

        // =====================================================================
        // PROMISE 6: End-to-End Integration, Soft Reset, and 1,600-Cycle
        //            Randomized lane_core + IMEM + CSR Golden Model
        // =====================================================================
        do_soft_reset;
        errs = 0;

        // 6a. End-to-end program (PIN.AT + PHY TX/RX + Auto-CRC + HALT + soft_rst preserving IMEM)
        prog_copy[0]  = ins_pin(1'b0, 1'b0, 2'b00, 4'b0001, 4'b0001); // P0=1 (idle_p0=1)
        prog_copy[1]  = ins_ldi(2'd0, 2'd0, 8'd120);
        prog_copy[2]  = ins_time(2'd0, 2'd1, 8'd0);                   // DL = 120
        prog_copy[3]  = ins_pin(1'b1, 1'b0, 2'b00, 4'b1100, 4'b1000); // PIN.AT P3=1,P2=0,oe[3:2]=11
        prog_copy[4]  = ins_ldi(2'd0, 2'd0, 8'h40);
        prog_copy[5]  = ins_csr_w(2'd0, 1'b0, 4'd3, 4'd0);            // DPLL PERIOD=4
        prog_copy[6]  = ins_ldi(2'd0, 2'd0, 8'h70);
        prog_copy[7]  = ins_ldi(2'd0, 2'd1, 8'h41);
        prog_copy[8]  = ins_csr_w(2'd0, 1'b0, 4'd5, 4'd0);            // MATCH_EN=1, CRC_DIR=1, 8-bit
        prog_copy[9]  = ins_ldi(2'd0, 2'd0, 8'h5A);
        prog_copy[10] = ins_ldi(2'd0, 2'd1, 8'hFF);
        prog_copy[11] = ins_csr_w(2'd0, 1'b0, 4'd7, 4'd0);            // MATCH=0xFF5A
        prog_copy[12] = ins_ldi(2'd0, 2'd0, 8'h01);
        prog_copy[13] = ins_ldi(2'd0, 2'd1, 8'hA0);
        prog_copy[14] = ins_csr_w(2'd0, 1'b0, 4'd8, 4'd0);            // CRC_POLY_LO=0xA001
        prog_copy[15] = ins_ldi(2'd0, 2'd0, 8'hFF);
        prog_copy[16] = ins_ldi(2'd0, 2'd1, 8'hFF);
        prog_copy[17] = ins_csr_w(2'd0, 1'b0, 4'd10, 4'd0);           // CRC_LO=0xFFFF
        prog_copy[18] = ins_ldi(2'd0, 2'd0, 8'hA0);
        prog_copy[19] = ins_ldi(2'd0, 2'd1, 8'h10);
        prog_copy[20] = ins_csr_w(2'd0, 1'b0, 4'd4, 4'd0);            // AUTO_CRC_RX=1, LSB=1, SYNC_MODE=1, NRZ
        prog_copy[21] = ins_ldi(2'd0, 2'd0, 8'h5A);
        prog_copy[22] = ins_fifo(2'd0, 2'd0, 2'd0, 6'd1);
        prog_copy[23] = ins_ldi(2'd0, 2'd0, 8'h3C);
        prog_copy[24] = ins_fifo(2'd0, 2'd0, 2'd0, 6'd1);
        prog_copy[25] = ins_ldi(2'd0, 2'd0, 8'hE7);
        prog_copy[26] = ins_fifo(2'd0, 2'd0, 2'd0, 6'd1);
        prog_copy[27] = ins_ldi(2'd0, 2'd0, 8'h91);
        prog_copy[28] = ins_fifo(2'd0, 2'd0, 2'd0, 6'd1);
        prog_copy[29] = ins_csr_w(2'd0, 1'b1, 4'd6, 4'h3);            // TX_EN=1, RX_EN=1
        prog_copy[30] = ins_fifo(2'd1, 2'd1, 2'd0, 6'd1);             // POP R1 (0x3C)
        prog_copy[31] = ins_csr_w(2'd1, 1'b0, 4'd0, 4'd0);            // PIN_MAP = 0x3C
        prog_copy[32] = ins_fifo(2'd1, 2'd2, 2'd0, 6'd1);             // POP R2 (0xE7)
        prog_copy[33] = ins_wait_ev(1'b0, 2'd0, 4'd5, 5'd0);          // WAIT_EV !rx_empty (0x91)
        prog_copy[34] = ins_csr_w(2'd0, 1'b1, 4'd6, 4'h0);            // TX_EN=0, RX_EN=0
        prog_copy[35] = ins_sys(2'd1);                                // HALT
        prog_len = 36;

        for (i = 0; i < prog_len; i = i + 1) imem_write(i[8:0], prog_copy[i]);

        exp_crc = crc16_byte(16'hFFFF, 8'h3C);
        exp_crc = crc16_byte(exp_crc,  8'hE7);
        exp_crc = crc16_byte(exp_crc,  8'h91);

        for (run_iter = 0; run_iter < 2; run_iter = run_iter + 1) begin
            saw_pin_at_early = 1'b0;
            saw_pin_at_exact = 1'b0;
            got_halt         = 1'b0;

            @(negedge clk);
            time_now   = 16'd100;
            pin_in     = 4'b0100;
            cur_pin_in = 4'b0100;
            run_en     = 1'b1;

            for (i = 0; i < 600; i = i + 1) begin
                #4;
                if (time_now <= 16'd120 && (pin_out[3:2] !== 2'b00 || pin_oe[3:2] !== 2'b00)) begin
                    saw_pin_at_early = 1'b1;
                end
                @(posedge clk);
                @(negedge clk);
                if (time_now == 16'd120 && pin_out[3:2] === 2'b10 && pin_oe[3:2] === 2'b11) begin
                    saw_pin_at_exact = 1'b1;
                end
                time_now   = time_now + 16'd1;
                pin_in[2]  = pin_out[0];
                cur_pin_in = pin_in;
                if (halted_pulse === 1'b1) begin
                    got_halt = 1'b1;
                    run_en   = 1'b0;
                    #4;
                    i = 600;
                end
            end

            csr_peek(4'd6,  rd_val);
            csr_read(4'd10, rd_val2);
            csr_read(4'd13, saved_val);
            if (!got_halt || saw_pin_at_early || !saw_pin_at_exact ||
                pin_out[3:2] !== 2'b10 || pin_oe[3:2] !== 2'b11 ||
                pin_map !== 16'h003C || saved_val !== 16'h0091 ||
                rd_val2 !== exp_crc || rd_val[7] !== 1'b1 || rd_val[12] !== 1'b0) begin
                $display("FAIL %0d ns p6 iter=%0d halt=%b early=%b exact=%b out=%b oe=%b map=%h rx=%h crc=%h/%h stat=%h",
                    $time, run_iter, got_halt, saw_pin_at_early, saw_pin_at_exact,
                    pin_out, pin_oe, pin_map, saved_val, rd_val2, exp_crc, rd_val);
                errs = errs + 1;
            end

            if (run_iter == 0) begin
                do_soft_reset;
                csr_peek(4'd3, rd_val); csr_peek(4'd6, rd_val2); csr_peek(4'd10, saved_val);
                if (pc_out !== 9'd0 || pin_map !== 16'd0 || pin_out !== 4'd0 || pin_oe !== 4'd0 ||
                    rd_val !== 16'h0010 || rd_val2 !== 16'h0030 || saved_val !== 16'h0000 ||
                    tx_busy !== 1'b0 || rx_empty !== 1'b1) begin
                    $display("FAIL %0d ns p6 soft_rst state pc=%h map=%h out=%b oe=%b c3=%h c6=%h c10=%h",
                        $time, pc_out, pin_map, pin_out, pin_oe, rd_val, rd_val2, saved_val);
                    errs = errs + 1;
                end
                for (j = 0; j < prog_len; j = j + 1) begin
                    imem_read(j[8:0], rd_val);
                    if (rd_val !== prog_copy[j]) begin
                        $display("FAIL %0d ns p6 soft_rst imem[%0d]=%h exp=%h", $time, j, rd_val, prog_copy[j]);
                        errs = errs + 1;
                    end
                end
            end
        end

        // 6b. 1,600-cycle Randomized lane_core + IMEM + Host CSR Cycle-Accurate Golden Model
        for (batch = 0; batch < 4; batch = batch + 1) begin
            do_soft_reset;
            for (i = 0; i < 512; i = i + 1) begin
                gen_inst = $random(seed);
                // Keep PHY idle/deterministic:
                // - Op 5 (CSR_R): only target core CSRs {0, 1, 2, 14, 15}
                if (gen_inst[15:12] == 4'h5) begin
                    if (gen_inst[7:4] >= 4'd3 && gen_inst[7:4] <= 4'd13) begin
                        case (gen_inst[5:4])
                            2'd0: gen_inst[7:4] = 4'd0;
                            2'd1: gen_inst[7:4] = 4'd1;
                            2'd2: gen_inst[7:4] = 4'd2;
                            2'd3: gen_inst[7:4] = (gen_inst[3]) ? 4'd15 : 4'd14;
                        endcase
                    end
                end
                // - Op 6 (CSR_W): only target core CSRs {0, 1, 2, 14, 15}
                if (gen_inst[15:12] == 4'h6) begin
                    if (gen_inst[7:4] >= 4'd3 && gen_inst[7:4] <= 4'd13) begin
                        case (gen_inst[5:4])
                            2'd0: gen_inst[7:4] = 4'd0;
                            2'd1: gen_inst[7:4] = 4'd1;
                            2'd2: gen_inst[7:4] = 4'd2;
                            2'd3: gen_inst[7:4] = 4'd14;
                        endcase
                    end
                end
                // - Op 8 (FIFO/PIPE/TRIG): remap PUSH (fn=0) to TRIG/SEND; make POP (fn=1) non-blocking
                if (gen_inst[15:12] == 4'h8) begin
                    if (gen_inst[11:10] == 2'd0) gen_inst[11:10] = (gen_inst[0]) ? 2'd2 : 2'd3;
                    if (gen_inst[11:10] == 2'd1) gen_inst[0] = 1'b0;
                end
                model_mem[i] = gen_inst;
                imem_write(i[8:0], gen_inst);
            end
            imem_read(9'd0, rd_val);
            m_imem_dout = rd_val;

            @(negedge clk);
            idle_inputs;
            soft_rst = 1'b1;
            mc_comb;
            @(posedge clk);
            mc_seq;

            for (cyc = 0; cyc < 400; cyc = cyc + 1) begin
                @(negedge clk);
                rst_n    = (($random(seed) & 32'hFF) != 0);
                soft_rst = (($random(seed) & 32'h7F) == 0);
                if (!rst_n || soft_rst) begin
                    run_en = 1'b0;
                end else if (m_stalled_prev) begin
                    run_en = 1'b1;
                end else begin
                    run_en = (($random(seed) & 32'h7) != 0);
                end
                host_pc_wr     = ($random(seed) & 1);
                host_pc_wdata  = $random(seed);
                time_now       = $random(seed);
                pin_in         = $random(seed);
                cur_pin_in     = pin_in;
                host_csr_rd    = 1'b0;
                host_csr_addr  = $random(seed);
                host_csr_wdata = $random(seed);
                host_csr_wr    = ($random(seed) & 1);
                if (host_csr_wr) begin
                    if (host_csr_addr == 4'd6) begin
                        host_csr_wdata = 16'h0020; // CLR_ERR only, keeps PHY idle
                    end else if (host_csr_addr >= 4'd3 && host_csr_addr <= 4'd13) begin
                        host_csr_wr = 1'b0;
                    end
                end
                // Avoid unspecified host_csr_wr collisions with PIN (CSR1), TIME/DL or WAIT_EV opt[1] (CSR14),
                // CSR_W 2 vs host CSR 2, and WAITDL/PIN.AT setting late_flag vs simultaneous host CLR_ERR
                if (m_state == 2'd2 && run_en) begin
                    if (m_imem_dout[15:12] == 4'h3 && host_csr_addr == 4'd1)
                        host_csr_wr = 1'b0;
                    if ((m_imem_dout[15:12] == 4'h2 || (m_imem_dout[15:12] == 4'h4 && m_imem_dout[1])) && host_csr_addr == 4'd14)
                        host_csr_wr = 1'b0;
                    if (m_imem_dout[15:12] == 4'h6 && m_imem_dout[7:4] == 4'd2 && host_csr_addr == 4'd2)
                        host_csr_wr = 1'b0;
                    if ((m_imem_dout[15:12] == 4'h2 || m_imem_dout[15:12] == 4'h3) && host_csr_addr == 4'd6)
                        host_csr_wr = 1'b0;
                end
                pkt_ack   = ($random(seed) & 1);
                pkt_rdata = $random(seed);
                send_ack  = ($random(seed) & 1);
                trig_set  = ($random(seed) & 1);

                mc_comb;
                #4;

                if (pc_out !== m_pc || halted_pulse !== m_halted_pulse || sw_irq_pulse !== m_sw_irq_pulse ||
                    pin_map !== m_pin_map || pin_out !== m_gpio_out || pin_oe !== m_gpio_oe ||
                    host_imem_rdata !== m_imem_dout || host_csr_rdata !== e_host_csr_rdata ||
                    pkt_req !== e_pkt_req || (e_pkt_req && (pkt_we !== e_pkt_we || pkt_addr !== e_pkt_addr || pkt_wdata !== e_pkt_wdata)) ||
                    send_req !== e_send_req || (e_send_req && (send_dst !== e_send_dst || send_data !== e_send_data)) ||
                    trig_req !== e_trig_req || (e_trig_req && (trig_dst !== e_trig_dst)) ||
                    tx_busy !== 1'b0 || tx_full !== 1'b0 || rx_empty !== 1'b1) begin
                    $display("FAIL %0d ns p6b b=%0d c=%0d pc=%h/%h h=%b/%b irq=%b/%b map=%h/%h out=%b/%b oe=%b/%b imem=%h/%h csr[%0d]=%h/%h pkt=%b/%b we=%b/%b pa=%h/%h pw=%h/%h snd=%b/%b sd=%h/%h trg=%b/%b",
                        $time, batch, cyc, pc_out, m_pc, halted_pulse, m_halted_pulse,
                        sw_irq_pulse, m_sw_irq_pulse, pin_map, m_pin_map, pin_out, m_gpio_out,
                        pin_oe, m_gpio_oe, host_imem_rdata, m_imem_dout,
                        host_csr_addr, host_csr_rdata, e_host_csr_rdata,
                        pkt_req, e_pkt_req, pkt_we, e_pkt_we, pkt_addr, e_pkt_addr, pkt_wdata, e_pkt_wdata,
                        send_req, e_send_req, send_data, e_send_data, trig_req, e_trig_req);
                    errs = errs + 1;
                    cyc  = 400;
                    batch = 4;
                end

                @(posedge clk);
                mc_seq;
            end
        end

        if (errs == 0) $display("PASS 6 end-to-end integration and soft reset");

        $finish;
    end
endmodule
