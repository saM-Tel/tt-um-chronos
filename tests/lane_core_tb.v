`timescale 1ns/1ps

module lane_core_tb;
    reg         clk;
    reg         rst_n;
    reg         soft_rst;
    reg         run_en;
    reg         host_pc_wr;
    reg  [8:0]  host_pc_wdata;
    wire [8:0]  pc_out;
    wire        halted_pulse;
    wire        sw_irq_pulse;
    wire        imem_ren;
    wire [8:0]  imem_addr;
    reg  [15:0] imem_dout;
    reg  [15:0] time_now;
    reg  [3:0]  pin_in;
    wire [15:0] pin_map;
    wire [3:0]  gpio_out;
    wire [3:0]  gpio_oe;
    wire [3:0]  pin_rise;
    wire [3:0]  pin_fall;
    wire        phy_csr_rd;
    wire        phy_csr_wr;
    wire [3:0]  phy_csr_addr;
    wire [15:0] phy_csr_wdata;
    reg  [15:0] phy_csr_rdata;
    wire        crc_step_en;
    wire        crc_step_bit;
    reg  [9:0]  phy_status;
    reg         phy_clr_late;
    wire        late_flag;
    reg         host_csr_wr;
    reg  [3:0]  host_csr_addr;
    reg  [15:0] host_csr_wdata;
    wire [15:0] core_csr_rdata;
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

    lane_core dut (
        .clk           (clk),
        .rst_n         (rst_n),
        .soft_rst      (soft_rst),
        .run_en        (run_en),
        .host_pc_wr    (host_pc_wr),
        .host_pc_wdata (host_pc_wdata),
        .pc_out        (pc_out),
        .halted_pulse  (halted_pulse),
        .sw_irq_pulse  (sw_irq_pulse),
        .imem_ren      (imem_ren),
        .imem_addr     (imem_addr),
        .imem_dout     (imem_dout),
        .time_now      (time_now),
        .pin_in        (pin_in),
        .pin_map       (pin_map),
        .gpio_out      (gpio_out),
        .gpio_oe       (gpio_oe),
        .pin_rise      (pin_rise),
        .pin_fall      (pin_fall),
        .phy_csr_rd    (phy_csr_rd),
        .phy_csr_wr    (phy_csr_wr),
        .phy_csr_addr  (phy_csr_addr),
        .phy_csr_wdata (phy_csr_wdata),
        .phy_csr_rdata (phy_csr_rdata),
        .crc_step_en   (crc_step_en),
        .crc_step_bit  (crc_step_bit),
        .phy_status    (phy_status),
        .phy_clr_late  (phy_clr_late),
        .late_flag     (late_flag),
        .host_csr_wr   (host_csr_wr),
        .host_csr_addr (host_csr_addr),
        .host_csr_wdata(host_csr_wdata),
        .core_csr_rdata(core_csr_rdata),
        .pkt_req       (pkt_req),
        .pkt_we        (pkt_we),
        .pkt_addr      (pkt_addr),
        .pkt_wdata     (pkt_wdata),
        .pkt_ack       (pkt_ack),
        .pkt_rdata     (pkt_rdata),
        .send_req      (send_req),
        .send_dst      (send_dst),
        .send_data     (send_data),
        .send_ack      (send_ack),
        .trig_req      (trig_req),
        .trig_dst      (trig_dst),
        .trig_set      (trig_set)
    );

    initial clk = 0;
    always #5 clk = ~clk;

    // Golden reference model state
    reg [8:0]  m_pc;
    reg [15:0] m_r [0:3];
    reg [15:0] m_dl;
    reg [15:0] m_stamp;
    reg        m_z, m_c, m_n;
    reg        m_late;
    reg [1:0]  m_sp;
    reg [8:0]  m_stack [0:3];
    reg        m_trig;
    reg [15:0] m_pin_map;
    reg [3:0]  m_gpio_out;
    reg [3:0]  m_gpio_oe;
    reg [3:0]  m_pin_prev;
    reg [3:0]  m_rise_sticky;
    reg [3:0]  m_fall_sticky;
    reg [1:0]  m_state;
    reg        m_stalled_prev;
    reg        m_halted_pulse;
    reg        m_sw_irq_pulse;

    // Combinational model outputs
    reg        e_imem_ren;
    reg [8:0]  e_imem_addr;
    reg [3:0]  e_pin_rise;
    reg [3:0]  e_pin_fall;
    reg        e_phy_csr_rd;
    reg        e_phy_csr_wr;
    reg [3:0]  e_phy_csr_addr;
    reg [15:0] e_phy_csr_wdata;
    reg        e_crc_step_en;
    reg        e_crc_step_bit;
    reg [15:0] e_core_csr_rdata;
    reg        e_pkt_req;
    reg        e_pkt_we;
    reg [8:0]  e_pkt_addr;
    reg [15:0] e_pkt_wdata;
    reg        e_send_req;
    reg [1:0]  e_send_dst;
    reg [15:0] e_send_data;
    reg        e_trig_req;
    reg [1:0]  e_trig_dst;

    // Next-state temps
    reg [8:0]  pc_next;
    reg [15:0] diff;
    reg        deadline_reached;
    reg        already_late;
    reg [3:0]  clr_rise, clr_fall;
    reg        tx_busy, tx_full, tx_empty, rx_empty, rx_full, sync_hit, stuff_err, code_err, se0_det, rx_ovf;
    reg [3:0]  op, fn, imm4, csr, mask, val, src;
    reg [1:0]  rd, rs, hi, mode, pmode, pol, addr_r, tgt, f8;
    reg [7:0]  imm8;
    reg [8:0]  addr9, off9;
    reg [5:0]  imm6;
    reg [4:0]  opt;
    reg        at_dl, is_oe, to_en, imm_en, is_wr, auto_inc, pol1;
    reg [2:0]  cond, flag;
    reg [16:0] add_tmp;
    reg [15:0] res, sh, csr_wval, csr_rval, next_cnt;
    reg        ev_hit;
    reg        lane_csr_wr;
    reg [3:0]  lane_csr_waddr;
    reg [15:0] lane_csr_wdata;
    reg        clr_trig_by_inst;
    reg        clr_late_by_inst;
    reg        stall;
    reg        do_halt;
    reg        do_irq;
    reg [8:0]  old_pc;
    reg [15:0] old_pin_map;
    reg [3:0]  old_gpio_out;
    reg [3:0]  old_gpio_oe;
    reg [3:0]  old_rise_sticky;
    reg [3:0]  old_fall_sticky;
    reg [15:0] old_dl;
    integer    k, j;

    task model_comb;
        begin
            tx_busy   = phy_status[0];
            tx_full   = phy_status[1];
            tx_empty  = phy_status[2];
            rx_empty  = phy_status[3];
            rx_full   = phy_status[4];
            sync_hit  = phy_status[5];
            stuff_err = phy_status[6];
            code_err  = phy_status[7];
            se0_det   = phy_status[8];
            rx_ovf    = phy_status[9];

            e_pin_rise = pin_in & ~m_pin_prev;
            e_pin_fall = ~pin_in & m_pin_prev;

            case (host_csr_addr)
                4'd0:  e_core_csr_rdata = m_pin_map;
                4'd1:  e_core_csr_rdata = {8'd0, m_gpio_oe, m_gpio_out};
                4'd2:  e_core_csr_rdata = {4'd0, m_fall_sticky, m_rise_sticky, pin_in};
                4'd14: e_core_csr_rdata = m_dl;
                4'd15: e_core_csr_rdata = m_stamp;
                default: e_core_csr_rdata = 16'd0;
            endcase

            diff = time_now - m_dl;
            deadline_reached = ~diff[15];
            already_late = (~diff[15]) && (diff != 16'd0);

            e_imem_ren      = 1'b0;
            e_imem_addr     = m_pc;
            e_phy_csr_rd    = 1'b0;
            e_phy_csr_wr    = 1'b0;
            e_phy_csr_addr  = 4'd0;
            e_phy_csr_wdata = 16'd0;
            e_crc_step_en   = 1'b0;
            e_crc_step_bit  = 1'b0;
            e_pkt_req       = 1'b0;
            e_pkt_we        = 1'b0;
            e_pkt_addr      = 9'd0;
            e_pkt_wdata     = 16'd0;
            e_send_req      = 1'b0;
            e_send_dst      = 2'd0;
            e_send_data     = 16'd0;
            e_trig_req      = 1'b0;
            e_trig_dst      = 2'd0;

            pc_next = m_pc;
            stall   = 1'b0;
            do_halt = 1'b0;
            do_irq  = 1'b0;
            lane_csr_wr = 1'b0;
            lane_csr_waddr = 4'd0;
            lane_csr_wdata = 16'd0;
            clr_trig_by_inst = 1'b0;
            clr_late_by_inst = 1'b0;

            op      = imem_dout[15:12];
            rd      = imem_dout[11:10];
            rs      = imem_dout[9:8];
            fn      = imem_dout[7:4];
            imm4    = imem_dout[3:0];
            hi      = imem_dout[9:8];
            imm8    = imem_dout[7:0];
            mode    = imem_dout[9:8];
            at_dl   = imem_dout[11];
            is_oe   = imem_dout[10];
            pmode   = imem_dout[9:8];
            mask    = imem_dout[7:4];
            val     = imem_dout[3:0];
            to_en   = imem_dout[11];
            pol     = imem_dout[10:9];
            src     = imem_dout[8:5];
            opt     = imem_dout[4:0];
            csr     = imem_dout[7:4];
            imm_en  = imem_dout[9];
            is_wr   = imem_dout[11];
            auto_inc= imem_dout[10];
            addr_r  = imem_dout[7:6];
            f8      = imem_dout[11:10];
            tgt     = imem_dout[7:6];
            imm6    = imem_dout[5:0];
            addr9   = imem_dout[8:0];
            off9    = imem_dout[8:0];
            cond    = imem_dout[11:9];
            pol1    = imem_dout[9];
            flag    = imem_dout[11:9];

            if (!run_en) begin
                e_imem_ren  = 1'b0;
                e_imem_addr = m_pc;
            end else if (m_state == 2'd0) begin
                // HALT -> PREFETCH
                e_imem_ren  = 1'b0;
                e_imem_addr = m_pc;
            end else if (m_state == 2'd1) begin
                e_imem_ren  = 1'b1;
                e_imem_addr = m_pc;
            end else if (m_state == 2'd2) begin
                pc_next = m_pc + 9'd1;
                case (op)
                    4'h0: begin
                        if (fn == 4'hE) begin
                            e_crc_step_en  = 1'b1;
                            e_crc_step_bit = m_r[rs][0];
                        end
                    end
                    4'h2: begin
                        if (mode == 2'd3 && rd == 2'd0) begin
                            if (!m_stalled_prev && already_late) begin
                                stall = 1'b0;
                            end else if (!deadline_reached) begin
                                stall = 1'b1;
                                pc_next = m_pc;
                            end
                        end
                    end
                    4'h3: begin
                        if (at_dl) begin
                            if (!m_stalled_prev && already_late) begin
                                stall = 1'b0;
                            end else if (!deadline_reached) begin
                                stall = 1'b1;
                                pc_next = m_pc;
                            end
                        end
                    end
                    4'h4: begin
                        case (src)
                            4'd0, 4'd1, 4'd2, 4'd3: begin
                                if (opt[0])
                                    ev_hit = e_pin_rise[src[1:0]] || e_pin_fall[src[1:0]];
                                else begin
                                    case (pol)
                                        2'd0: ev_hit = ~pin_in[src[1:0]];
                                        2'd1: ev_hit = pin_in[src[1:0]];
                                        2'd2: ev_hit = e_pin_rise[src[1:0]];
                                        2'd3: ev_hit = e_pin_fall[src[1:0]];
                                    endcase
                                end
                            end
                            4'd4:  ev_hit = (~pin_in[0]) && (~pin_in[1]);
                            4'd5:  ev_hit = ~rx_empty;
                            4'd6:  ev_hit = ~tx_full;
                            4'd7:  ev_hit = ~tx_busy;
                            4'd8:  ev_hit = sync_hit;
                            4'd9:  ev_hit = code_err;
                            4'd10: ev_hit = stuff_err;
                            4'd11: ev_hit = m_trig;
                            4'd12: ev_hit = (~rx_empty) || code_err || se0_det || stuff_err;
                            default: ev_hit = 1'b1;
                        endcase
                        if (!(ev_hit || (to_en && deadline_reached))) begin
                            stall = 1'b1;
                            pc_next = m_pc;
                        end else if (src == 4'd11 && ev_hit) begin
                            clr_trig_by_inst = 1'b1;
                        end
                    end
                    4'h5: begin
                        if (csr >= 4'd3 && csr <= 4'd13) begin
                            e_phy_csr_rd   = 1'b1;
                            e_phy_csr_addr = csr;
                        end
                    end
                    4'h6: begin
                        csr_wval = imm_en ? {12'd0, imm4} : m_r[imem_dout[11:10]];
                        if (csr >= 4'd3 && csr <= 4'd13) begin
                            e_phy_csr_wr    = 1'b1;
                            e_phy_csr_addr  = csr;
                            e_phy_csr_wdata = csr_wval;
                            if (csr == 4'd6 && csr_wval[5]) clr_late_by_inst = 1'b1;
                        end else if (csr != 4'd15) begin
                            lane_csr_wr    = 1'b1;
                            lane_csr_waddr = csr;
                            lane_csr_wdata = csr_wval;
                        end
                    end
                    4'h7: begin
                        e_pkt_req   = 1'b1;
                        e_pkt_we    = is_wr;
                        e_pkt_addr  = m_r[addr_r][8:0];
                        e_pkt_wdata = m_r[imem_dout[9:8]];
                        if (!pkt_ack) begin
                            stall = 1'b1;
                            pc_next = m_pc;
                        end
                    end
                    4'h8: begin
                        case (f8)
                            2'd0: begin
                                if (imm6[0] && tx_full) begin
                                    stall = 1'b1;
                                    pc_next = m_pc;
                                end else if (!tx_full) begin
                                    e_phy_csr_wr    = 1'b1;
                                    e_phy_csr_addr  = 4'd12;
                                    e_phy_csr_wdata = m_r[imem_dout[9:8]];
                                end
                            end
                            2'd1: begin
                                if (imm6[0] && rx_empty) begin
                                    stall = 1'b1;
                                    pc_next = m_pc;
                                end else begin
                                    e_phy_csr_rd   = 1'b1;
                                    e_phy_csr_addr = 4'd13;
                                end
                            end
                            2'd2: begin
                                e_trig_req = ~imm6[1];
                                e_trig_dst = tgt;
                                if (imm6[0]) do_irq = 1'b1;
                            end
                            2'd3: begin
                                e_send_req  = 1'b1;
                                e_send_dst  = tgt;
                                e_send_data = m_r[imem_dout[9:8]];
                                if (imm6[0] && !send_ack) begin
                                    stall = 1'b1;
                                    pc_next = m_pc;
                                end
                            end
                        endcase
                    end
                    4'h9: pc_next = addr9;
                    4'hA: pc_next = addr9;
                    4'hB: begin
                        case (imem_dout[11:10])
                            2'd0: begin
                                case (m_sp)
                                    2'd1: pc_next = m_stack[0];
                                    2'd2: pc_next = m_stack[1];
                                    2'd3: pc_next = m_stack[2];
                                    default: pc_next = m_stack[3];
                                endcase
                            end
                            2'd1: begin do_halt = 1'b1; pc_next = m_pc + 9'd1; end
                            2'd2: ;
                            2'd3: do_irq = 1'b1;
                        endcase
                    end
                    4'hC: begin
                        case (cond)
                            3'd0: if (m_z) pc_next = m_pc + off9;
                            3'd1: if (!m_z) pc_next = m_pc + off9;
                            3'd2: if (m_c) pc_next = m_pc + off9;
                            3'd3: if (!m_c) pc_next = m_pc + off9;
                            3'd4: if (m_n) pc_next = m_pc + off9;
                            3'd5: if (!m_n) pc_next = m_pc + off9;
                            3'd6: if (!rx_empty) pc_next = m_pc + off9;
                            3'd7: if (!tx_full) pc_next = m_pc + off9;
                        endcase
                    end
                    4'hD: begin
                        next_cnt = m_r[rd] - 16'd1;
                        if (next_cnt != 16'd0) pc_next = addr9;
                    end
                    4'hE: begin
                        if (pin_in[imem_dout[11:10]] == pol1) pc_next = addr9;
                    end
                    4'hF: begin
                        case (flag)
                            3'd0: if (m_late) pc_next = addr9;
                            3'd1: if (sync_hit) pc_next = addr9;
                            3'd2: if (code_err) pc_next = addr9;
                            3'd3: if (stuff_err) pc_next = addr9;
                            3'd4: if (se0_det) pc_next = addr9;
                            3'd5: if (tx_busy) pc_next = addr9;
                            3'd6: if (deadline_reached) pc_next = addr9;
                            3'd7: if (m_trig) begin pc_next = addr9; clr_trig_by_inst = 1'b1; end
                        endcase
                    end
                endcase
                if (do_halt) begin
                    e_imem_ren  = 1'b0;
                    e_imem_addr = pc_next;
                end else begin
                    e_imem_ren  = 1'b1;
                    e_imem_addr = pc_next;
                end
            end
        end
    endtask

    task model_seq;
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
                m_rise_sticky  = 4'd0;
                m_fall_sticky  = 4'd0;
                m_state        = 2'd0;
                m_stalled_prev = 1'b0;
                m_halted_pulse = 1'b0;
                m_sw_irq_pulse = 1'b0;
            end else begin
                old_pc          = m_pc;
                old_pin_map     = m_pin_map;
                old_gpio_out    = m_gpio_out;
                old_gpio_oe     = m_gpio_oe;
                old_rise_sticky = m_rise_sticky;
                old_fall_sticky = m_fall_sticky;
                old_dl          = m_dl;

                // Edge tracking runs every cycle (lane CSR_W to CSR 2 wins over host)
                clr_rise = 4'd0;
                clr_fall = 4'd0;
                if (lane_csr_wr && lane_csr_waddr == 4'd2) begin
                    clr_rise = lane_csr_wdata[7:4];
                    clr_fall = lane_csr_wdata[11:8];
                end else if (host_csr_wr && host_csr_addr == 4'd2) begin
                    clr_rise = host_csr_wdata[7:4];
                    clr_fall = host_csr_wdata[11:8];
                end
                m_pin_prev    = pin_in;
                m_rise_sticky = (old_rise_sticky & ~clr_rise) | e_pin_rise;
                m_fall_sticky = (old_fall_sticky & ~clr_fall) | e_pin_fall;

                // Host CSR writes
                if (host_csr_wr) begin
                    case (host_csr_addr)
                        4'd0:  m_pin_map = host_csr_wdata;
                        4'd1:  begin m_gpio_out = host_csr_wdata[3:0]; m_gpio_oe = host_csr_wdata[7:4]; end
                        4'd14: m_dl = host_csr_wdata;
                        default: ;
                    endcase
                end

                // Late clear
                if (phy_clr_late || clr_late_by_inst) m_late = 1'b0;

                // Trig flag
                if (trig_set) m_trig = 1'b1;
                else if (clr_trig_by_inst) m_trig = 1'b0;

                // Default pulses
                m_halted_pulse = 1'b0;
                m_sw_irq_pulse = 1'b0;

                if (!run_en) begin
                    m_state        = 2'd0;
                    m_halted_pulse = 1'b0;
                    m_sw_irq_pulse = 1'b0;
                    if (host_pc_wr) m_pc = host_pc_wdata;
                end else if (m_state == 2'd0) begin
                    m_state = 2'd1;
                end else if (m_state == 2'd1) begin
                    m_state = 2'd2;
                end else if (m_state == 2'd2) begin
                    m_pc = pc_next;
                    if (do_halt) begin
                        m_halted_pulse = 1'b1;
                        m_sw_irq_pulse = 1'b1;
                        m_state        = 2'd0;
                    end else begin
                        if (do_irq) m_sw_irq_pulse = 1'b1;
                        case (op)
                            4'h0: begin
                                res = m_r[rd];
                                case (fn)
                                    4'h0: res = m_r[rs];
                                    4'h1: begin add_tmp = {1'b0, m_r[rd]} + {1'b0, m_r[rs]}; res = add_tmp[15:0]; m_c = add_tmp[16]; end
                                    4'h2: begin add_tmp = {1'b0, m_r[rd]} + {1'b0, ~m_r[rs]} + 17'd1; res = add_tmp[15:0]; m_c = add_tmp[16]; end
                                    4'h3: res = m_r[rd] & m_r[rs];
                                    4'h4: res = m_r[rd] | m_r[rs];
                                    4'h5: res = m_r[rd] ^ m_r[rs];
                                    4'h6: res = ~m_r[rs];
                                    4'h7: begin add_tmp = {1'b0, m_r[rd]} + {1'b0, ~m_r[rs]} + 17'd1; res = add_tmp[15:0]; m_c = add_tmp[16]; end
                                    4'h8: begin
                                        sh = (imm4 == 4'd0) ? {12'd0, m_r[rs][3:0]} : {12'd0, imm4};
                                        res = m_r[rd] << sh;
                                        if (sh > 16'd0) m_c = m_r[rd][16 - sh];
                                    end
                                    4'h9: begin
                                        sh = (imm4 == 4'd0) ? {12'd0, m_r[rs][3:0]} : {12'd0, imm4};
                                        res = m_r[rd] >> sh;
                                        if (sh > 16'd0) m_c = m_r[rd][sh - 1];
                                    end
                                    4'hA: begin add_tmp = {1'b0, m_r[rd]} + {13'd0, imm4}; res = add_tmp[15:0]; m_c = add_tmp[16]; end
                                    4'hB: begin add_tmp = {1'b0, m_r[rd]} + {1'b0, ~{12'd0, imm4}} + 17'd1; res = add_tmp[15:0]; m_c = add_tmp[16]; end
                                    4'hC: res = m_r[rd] & {12'd0, imm4};
                                    4'hD: res = m_r[rd] | {12'd0, imm4};
                                    4'hE: ;
                                    4'hF: begin
                                        if (imm4[0] == 1'b0)
                                            res = {m_r[rs][7:0], m_r[rs][15:8]};
                                        else begin
                                            for (j = 0; j < 16; j = j + 1)
                                                res[j] = m_r[rs][15 - j];
                                        end
                                    end
                                endcase
                                if (fn != 4'hE) begin
                                    m_z = (res == 16'd0);
                                    m_n = res[15];
                                    if (fn != 4'h7) m_r[rd] = res;
                                end
                            end
                            4'h1: begin
                                case (hi)
                                    2'd0: res = {8'h00, imm8};
                                    2'd1: res = {imm8, m_r[rd][7:0]};
                                    2'd2: res = {8'hFF, imm8};
                                    2'd3: begin add_tmp = {1'b0, m_r[rd]} + {9'd0, imm8}; res = add_tmp[15:0]; m_c = add_tmp[16]; end
                                endcase
                                m_r[rd] = res;
                                m_z = (res == 16'd0);
                                m_n = res[15];
                            end
                            4'h2: begin
                                case (mode)
                                    2'd0: m_r[rd] = time_now;
                                    2'd1: m_dl = (imm8 == 8'd0) ? m_r[rd] : (time_now + {8'h00, imm8});
                                    2'd2: m_dl = old_dl + ((imm8 == 8'd0) ? m_r[rd] : {8'h00, imm8});
                                    2'd3: begin
                                        case (rd)
                                            2'd0: begin
                                                if (!m_stalled_prev && already_late) begin
                                                    m_late = 1'b1;
                                                    m_stalled_prev = 1'b0;
                                                end else if (!deadline_reached) begin
                                                    m_stalled_prev = 1'b1;
                                                end else begin
                                                    m_stalled_prev = 1'b0;
                                                end
                                            end
                                            2'd1: m_dl = time_now;
                                            2'd2: begin
                                                m_r[0] = time_now - old_dl;
                                                m_z = (m_r[0] == 16'd0);
                                                m_n = m_r[0][15];
                                            end
                                            2'd3: begin
                                                m_r[0] = m_stamp;
                                                m_z = (m_r[0] == 16'd0);
                                                m_n = m_r[0][15];
                                            end
                                        endcase
                                    end
                                endcase
                            end
                            4'h3: begin
                                if (at_dl && stall) begin
                                    m_stalled_prev = 1'b1;
                                end else begin
                                    if (at_dl) begin
                                        if (!m_stalled_prev && already_late) m_late = 1'b1;
                                        m_stalled_prev = 1'b0;
                                    end
                                    case (pmode)
                                        2'd0: begin
                                            for (j = 0; j < 4; j = j + 1) begin
                                                if (mask[j]) begin
                                                    if (!is_oe) begin
                                                        m_gpio_oe[j]  = 1'b1;
                                                        m_gpio_out[j] = val[j];
                                                    end else begin
                                                        if (val[j] == 1'b0) begin
                                                            m_gpio_oe[j]  = 1'b1;
                                                            m_gpio_out[j] = 1'b0;
                                                        end else begin
                                                            m_gpio_oe[j]  = 1'b0;
                                                        end
                                                    end
                                                end
                                            end
                                        end
                                        2'd1: begin
                                            for (j = 0; j < 4; j = j + 1) begin
                                                if (mask[j]) m_gpio_oe[j] = val[j];
                                            end
                                        end
                                        2'd2: begin
                                            if (!is_oe) begin
                                                m_gpio_oe[0]  = 1'b1;
                                                m_gpio_out[0] = m_r[val[1:0]][0];
                                            end else begin
                                                m_gpio_oe[0]  = ~m_r[val[1:0]][0];
                                                m_gpio_out[0] = 1'b0;
                                            end
                                            if (mask[0]) m_r[val[1:0]] = m_r[val[1:0]] >> 1;
                                        end
                                        2'd3: begin
                                            m_r[val[1:0]] = {12'd0, pin_in & mask};
                                            m_z = ((pin_in & mask) == 4'd0);
                                            m_n = 1'b0;
                                        end
                                    endcase
                                end
                            end
                            4'h4: begin
                                if (!stall) begin
                                    m_stamp = time_now;
                                    if (opt[1]) m_dl = time_now;
                                    m_z = (~ev_hit && to_en && deadline_reached);
                                end
                            end
                            4'h5: begin
                                case (csr)
                                    4'd0:  csr_rval = old_pin_map;
                                    4'd1:  csr_rval = {8'd0, old_gpio_oe, old_gpio_out};
                                    4'd2:  csr_rval = {4'd0, old_fall_sticky, old_rise_sticky, pin_in};
                                    4'd14: csr_rval = old_dl;
                                    4'd15: csr_rval = m_stamp;
                                    default: csr_rval = phy_csr_rdata;
                                endcase
                                m_r[rd] = csr_rval;
                                m_z = (csr_rval == 16'd0);
                                m_n = csr_rval[15];
                            end
                            4'h6: begin
                                if (lane_csr_wr) begin
                                    case (lane_csr_waddr)
                                        4'd0:  m_pin_map = lane_csr_wdata;
                                        4'd1:  begin m_gpio_out = lane_csr_wdata[3:0]; m_gpio_oe = lane_csr_wdata[7:4]; end
                                        4'd14: m_dl = lane_csr_wdata;
                                        default: ;
                                    endcase
                                end
                            end
                            4'h7: begin
                                if (pkt_ack) begin
                                    if (!is_wr) begin
                                        m_r[imem_dout[9:8]] = pkt_rdata;
                                        m_z = (pkt_rdata == 16'd0);
                                        m_n = pkt_rdata[15];
                                    end
                                    if (auto_inc && (is_wr || addr_r != imem_dout[9:8]))
                                        m_r[addr_r] = m_r[addr_r] + 16'd1;
                                end
                            end
                            4'h8: begin
                                if (f8 == 2'd1 && !stall) begin
                                    m_r[imem_dout[9:8]] = rx_empty ? 16'd0 : phy_csr_rdata;
                                    m_z = (m_r[imem_dout[9:8]] == 16'd0);
                                    m_n = m_r[imem_dout[9:8]][15];
                                end
                            end
                            4'hA: begin
                                m_stack[m_sp] = old_pc + 9'd1;
                                m_sp = m_sp + 2'd1;
                            end
                            4'hB: begin
                                if (imem_dout[11:10] == 2'd0) m_sp = m_sp - 2'd1;
                            end
                            4'hD: begin
                                next_cnt = m_r[rd] - 16'd1;
                                m_r[rd] = next_cnt;
                                m_z = (next_cnt == 16'd0);
                                m_n = next_cnt[15];
                            end
                            default: ;
                        endcase
                    end
                end
            end
        end
    endtask

    integer err_p1, err_p2, err_p3, err_p4, err_p5, err_p6, err_p7;
    integer cyc;

    task check_all;
        input integer tag;
        begin
            model_comb;
            #4;
            if (pc_out !== m_pc) begin
                $display("FAIL %0d ns cyc=%0d pc_out=%h exp=%h", $time, tag, pc_out, m_pc);
                err_p2 = err_p2 + 1;
            end
            if (halted_pulse !== m_halted_pulse || sw_irq_pulse !== m_sw_irq_pulse) begin
                $display("FAIL %0d ns cyc=%0d pulses h=%b/%b i=%b/%b", $time, tag, halted_pulse, m_halted_pulse, sw_irq_pulse, m_sw_irq_pulse);
                err_p2 = err_p2 + 1;
            end
            if (imem_ren !== e_imem_ren || imem_addr !== e_imem_addr) begin
                $display("FAIL %0d ns cyc=%0d imem ren=%b/%b addr=%h/%h", $time, tag, imem_ren, e_imem_ren, imem_addr, e_imem_addr);
                err_p2 = err_p2 + 1;
            end
            if (pin_map !== m_pin_map || gpio_out !== m_gpio_out || gpio_oe !== m_gpio_oe) begin
                $display("FAIL %0d ns cyc=%0d gpio map=%h/%h out=%h/%h oe=%h/%h", $time, tag, pin_map, m_pin_map, gpio_out, m_gpio_out, gpio_oe, m_gpio_oe);
                err_p4 = err_p4 + 1;
            end
            if (pin_rise !== e_pin_rise || pin_fall !== e_pin_fall) begin
                $display("FAIL %0d ns cyc=%0d edges rise=%h/%h fall=%h/%h", $time, tag, pin_rise, e_pin_rise, pin_fall, e_pin_fall);
                err_p3 = err_p3 + 1;
            end
            if (core_csr_rdata !== e_core_csr_rdata) begin
                $display("FAIL %0d ns cyc=%0d csr_rdata=%h exp=%h", $time, tag, core_csr_rdata, e_core_csr_rdata);
                err_p4 = err_p4 + 1;
            end
            if (late_flag !== m_late) begin
                $display("FAIL %0d ns cyc=%0d late_flag=%b exp=%b", $time, tag, late_flag, m_late);
                err_p5 = err_p5 + 1;
            end
            if (phy_csr_rd !== e_phy_csr_rd || phy_csr_wr !== e_phy_csr_wr || phy_csr_addr !== e_phy_csr_addr || phy_csr_wdata !== e_phy_csr_wdata) begin
                $display("FAIL %0d ns cyc=%0d phy_csr rd=%b/%b wr=%b/%b a=%h/%h wd=%h/%h", $time, tag, phy_csr_rd, e_phy_csr_rd, phy_csr_wr, e_phy_csr_wr, phy_csr_addr, e_phy_csr_addr, phy_csr_wdata, e_phy_csr_wdata);
                err_p6 = err_p6 + 1;
            end
            if (crc_step_en !== e_crc_step_en || crc_step_bit !== e_crc_step_bit) begin
                $display("FAIL %0d ns cyc=%0d crc en=%b/%b bit=%b/%b", $time, tag, crc_step_en, e_crc_step_en, crc_step_bit, e_crc_step_bit);
                err_p6 = err_p6 + 1;
            end
            if (pkt_req !== e_pkt_req || pkt_we !== e_pkt_we || pkt_addr !== e_pkt_addr || pkt_wdata !== e_pkt_wdata) begin
                $display("FAIL %0d ns cyc=%0d pkt req=%b/%b we=%b/%b a=%h/%h wd=%h/%h", $time, tag, pkt_req, e_pkt_req, pkt_we, e_pkt_we, pkt_addr, e_pkt_addr, pkt_wdata, e_pkt_wdata);
                err_p6 = err_p6 + 1;
            end
            if (send_req !== e_send_req || send_dst !== e_send_dst || send_data !== e_send_data) begin
                $display("FAIL %0d ns cyc=%0d send req=%b/%b d=%h/%h wd=%h/%h", $time, tag, send_req, e_send_req, send_dst, e_send_dst, send_data, e_send_data);
                err_p6 = err_p6 + 1;
            end
            if (trig_req !== e_trig_req || trig_dst !== e_trig_dst) begin
                $display("FAIL %0d ns cyc=%0d trig req=%b/%b d=%h/%h", $time, tag, trig_req, e_trig_req, trig_dst, e_trig_dst);
                err_p7 = err_p7 + 1;
            end
        end
    endtask

    // Watchdog
    initial begin
        #500000;
        $display("FAIL %0d ns timeout watchdog expired", $time);
        $finish;
    end

    integer seed;
    initial begin
        err_p1 = 0; err_p2 = 0; err_p3 = 0; err_p4 = 0;
        err_p5 = 0; err_p6 = 0; err_p7 = 0;
        seed = 32'h12345678;

        rst_n          = 1'b1;
        soft_rst       = 1'b0;
        run_en         = 1'b0;
        host_pc_wr     = 1'b0;
        host_pc_wdata  = 9'd0;
        imem_dout      = 16'd0;
        time_now       = 16'd0;
        pin_in         = 4'd0;
        phy_csr_rdata  = 16'd0;
        phy_status     = 10'd0;
        phy_clr_late   = 1'b0;
        host_csr_wr    = 1'b0;
        host_csr_addr  = 4'd0;
        host_csr_wdata = 16'd0;
        pkt_ack        = 1'b0;
        pkt_rdata      = 16'd0;
        send_ack       = 1'b0;
        trig_set       = 1'b0;

        // Reset edge
        #1 rst_n = 1'b0;
        model_seq;
        repeat (2) @(posedge clk);
        @(negedge clk);
        rst_n = 1'b1;
        check_all(0);
        if (pc_out !== 9'd0 || pin_map !== 16'd0 || late_flag !== 1'b0 || imem_ren !== 1'b0) err_p1 = err_p1 + 1;

        // Run 3000 randomized cycles against the golden model
        for (cyc = 1; cyc <= 3000; cyc = cyc + 1) begin
            @(negedge clk);
            rst_n          = (($random(seed) & 32'hFF) != 0);
            soft_rst       = (($random(seed) & 32'h7F) == 0);
            if (m_state == 2'd2 && run_en && stall && rst_n && !soft_rst) begin
                // Hold run_en and imem_dout while stalling (unstated to change mid-stall)
                run_en     = 1'b1;
                imem_dout  = imem_dout;
            end else begin
                run_en     = (($random(seed) & 32'h7) != 0);
                imem_dout  = $random(seed);
            end
            host_pc_wr     = ($random(seed) & 1);
            host_pc_wdata  = $random(seed);
            time_now       = $random(seed);
            pin_in         = $random(seed);
            phy_csr_rdata  = $random(seed);
            phy_status     = $random(seed);
            phy_clr_late   = (($random(seed) & 32'h3) == 0);
            host_csr_wr    = ($random(seed) & 1);
            host_csr_addr  = $random(seed);
            host_csr_wdata = $random(seed);
            // Avoid unspecified host_csr_wr collisions with PIN (CSR 1) and TIME/DL or WAIT_EV opt[1] (CSR 14)
            if (m_state == 2'd2 && run_en) begin
                if (imem_dout[15:12] == 4'h3 && host_csr_addr == 4'd1)
                    host_csr_wr = 1'b0;
                if ((imem_dout[15:12] == 4'h2 || (imem_dout[15:12] == 4'h4 && imem_dout[1])) && host_csr_addr == 4'd14)
                    host_csr_wr = 1'b0;
            end
            pkt_ack        = ($random(seed) & 1);
            pkt_rdata      = $random(seed);
            send_ack       = ($random(seed) & 1);
            trig_set       = ($random(seed) & 1);
            check_all(cyc);
            @(posedge clk);
            model_seq;
        end

        if (err_p1 == 0) $display("PASS 1");
        if (err_p2 == 0) $display("PASS 2");
        if (err_p3 == 0) $display("PASS 3");
        if (err_p4 == 0) $display("PASS 4");
        if (err_p5 == 0) $display("PASS 5");
        if (err_p6 == 0) $display("PASS 6");
        if (err_p7 == 0) $display("PASS 7");

        $finish;
    end
endmodule
