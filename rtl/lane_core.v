`timescale 1ns/1ps
`default_nettype none

module lane_core (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        soft_rst,
    input  wire        run_en,
    input  wire        host_pc_wr,
    input  wire [8:0]  host_pc_wdata,
    output reg  [8:0]  pc_out,
    output reg         halted_pulse,
    output reg         sw_irq_pulse,
    output wire        imem_ren,
    output wire [8:0]  imem_addr,
    input  wire [15:0] imem_dout,
    input  wire [15:0] time_now,
    input  wire [3:0]  pin_in,
    output reg  [15:0] pin_map,
    output reg  [3:0]  gpio_out,
    output reg  [3:0]  gpio_oe,
    output wire [3:0]  pin_rise,
    output wire [3:0]  pin_fall,
    output wire        phy_csr_rd,
    output wire        phy_csr_wr,
    output wire [3:0]  phy_csr_addr,
    output wire [15:0] phy_csr_wdata,
    input  wire [15:0] phy_csr_rdata,
    output wire        crc_step_en,
    output wire        crc_step_bit,
    input  wire [9:0]  phy_status,
    input  wire        phy_clr_late,
    output reg         late_flag,
    input  wire        host_csr_wr,
    input  wire [3:0]  host_csr_addr,
    input  wire [15:0] host_csr_wdata,
    output wire [15:0] core_csr_rdata,
    output wire        pkt_req,
    output wire        pkt_we,
    output wire [8:0]  pkt_addr,
    output wire [15:0] pkt_wdata,
    input  wire        pkt_ack,
    input  wire [15:0] pkt_rdata,
    output wire        send_req,
    output wire [1:0]  send_dst,
    output wire [15:0] send_data,
    input  wire        send_ack,
    output wire        trig_req,
    output wire [1:0]  trig_dst,
    input  wire        trig_set
);

    localparam [1:0] ST_HALT     = 2'd0;
    localparam [1:0] ST_PREFETCH = 2'd1;
    localparam [1:0] ST_RUN      = 2'd2;

    reg [1:0]  state;
    reg [15:0] R0, R1, R2, R3;
    reg [15:0] dl;
    reg [15:0] stamp;
    reg        flag_z, flag_c, flag_n;
    reg [1:0]  sp;
    reg [8:0]  stack0, stack1, stack2, stack3;
    reg        trig_flag;
    reg [3:0]  pin_prev;
    reg [3:0]  rise_sticky;
    reg [3:0]  fall_sticky;
    reg        stalled_prev;

    wire st_tx_busy   = phy_status[0];
    wire st_tx_full   = phy_status[1];
    wire st_tx_empty  = phy_status[2];
    wire st_rx_empty  = phy_status[3];
    wire st_rx_full   = phy_status[4];
    wire st_sync_hit  = phy_status[5];
    wire st_stuff_err = phy_status[6];
    wire st_code_err  = phy_status[7];
    wire st_se0_det   = phy_status[8];
    wire st_rx_ovf    = phy_status[9];

    // Edge detection
    assign pin_rise = pin_in & ~pin_prev;
    assign pin_fall = ~pin_in & pin_prev;

    // Deadline calculation
    wire [15:0] dl_diff = time_now - dl;
    wire deadline_reached = ~dl_diff[15];
    wire already_late = (~dl_diff[15]) && (dl_diff != 16'd0);

    // Core CSR read mux (host)
    reg [15:0] host_rdata_mux;
    always @* begin
        case (host_csr_addr)
            4'd0:    host_rdata_mux = pin_map;
            4'd1:    host_rdata_mux = {8'd0, gpio_oe, gpio_out};
            4'd2:    host_rdata_mux = {4'd0, fall_sticky, rise_sticky, pin_in};
            4'd14:   host_rdata_mux = dl;
            4'd15:   host_rdata_mux = stamp;
            default: host_rdata_mux = 16'd0;
        endcase
    end
    assign core_csr_rdata = host_rdata_mux;

    // Instruction decode
    wire [3:0] opcode   = imem_dout[15:12];
    wire [1:0] rd_idx   = imem_dout[11:10];
    wire [1:0] rs_idx   = imem_dout[9:8];
    wire [3:0] alu_fn   = imem_dout[7:4];
    wire [3:0] alu_imm4 = imem_dout[3:0];
    wire [7:0] imm8     = imem_dout[7:0];
    wire [8:0] addr9    = imem_dout[8:0];
    wire [2:0] cc_sel   = imem_dout[11:9];

    // PIN decode
    wire       pin_at_dl = imem_dout[11];
    wire       pin_is_oe = imem_dout[10];
    wire [1:0] pin_mode  = imem_dout[9:8];
    wire [3:0] pin_mask  = imem_dout[7:4];
    wire [3:0] pin_val   = imem_dout[3:0];

    // WAIT_EV decode
    wire       ev_to_en = imem_dout[11];
    wire [1:0] ev_pol   = imem_dout[10:9];
    wire [3:0] ev_src   = imem_dout[8:5];
    wire [4:0] ev_opt   = imem_dout[4:0];

    // CSR decode
    wire [3:0] csr_idx    = imem_dout[7:4];
    wire       csr_imm_en = imem_dout[9];
    wire       is_core_csr = (csr_idx == 4'd0) || (csr_idx == 4'd1) ||
                             (csr_idx == 4'd2) || (csr_idx == 4'd14) ||
                             (csr_idx == 4'd15);

    // PKT_MEM decode
    wire       pkt_is_wr  = imem_dout[11];
    wire       pkt_ainc   = imem_dout[10];
    wire [1:0] pkt_rd_idx = imem_dout[9:8];
    wire [1:0] pkt_ar_idx = imem_dout[7:6];

    // FIFO/PIPE/TRIG decode
    wire [1:0] fpt_fn     = imem_dout[11:10];
    wire [1:0] fpt_rd_idx = imem_dout[9:8];
    wire [1:0] fpt_tgt    = imem_dout[7:6];
    wire [5:0] fpt_imm6   = imem_dout[5:0];

    wire [15:0] rd_val     = (rd_idx     == 2'd0) ? R0 : (rd_idx     == 2'd1) ? R1 : (rd_idx     == 2'd2) ? R2 : R3;
    wire [15:0] rs_val     = (rs_idx     == 2'd0) ? R0 : (rs_idx     == 2'd1) ? R1 : (rs_idx     == 2'd2) ? R2 : R3;
    wire [15:0] pkt_rd_val = (pkt_rd_idx == 2'd0) ? R0 : (pkt_rd_idx == 2'd1) ? R1 : (pkt_rd_idx == 2'd2) ? R2 : R3;
    wire [15:0] pkt_ar_val = (pkt_ar_idx == 2'd0) ? R0 : (pkt_ar_idx == 2'd1) ? R1 : (pkt_ar_idx == 2'd2) ? R2 : R3;
    wire [15:0] fpt_rd_val = (fpt_rd_idx == 2'd0) ? R0 : (fpt_rd_idx == 2'd1) ? R1 : (fpt_rd_idx == 2'd2) ? R2 : R3;
    wire [15:0] pin_r_val  = (pin_val[1:0] == 2'd0) ? R0 : (pin_val[1:0] == 2'd1) ? R1 : (pin_val[1:0] == 2'd2) ? R2 : R3;

    wire [1:0] sp_dec = sp - 2'd1;
    reg [8:0] stack_top;
    always @* begin
        case (sp_dec)
            2'd0:    stack_top = stack0;
            2'd1:    stack_top = stack1;
            2'd2:    stack_top = stack2;
            default: stack_top = stack3;
        endcase
    end

    // Lane core CSR read mux
    reg [15:0] lane_core_rdata;
    always @* begin
        case (csr_idx)
            4'd0:    lane_core_rdata = pin_map;
            4'd1:    lane_core_rdata = {8'd0, gpio_oe, gpio_out};
            4'd2:    lane_core_rdata = {4'd0, fall_sticky, rise_sticky, pin_in};
            4'd14:   lane_core_rdata = dl;
            4'd15:   lane_core_rdata = stamp;
            default: lane_core_rdata = 16'd0;
        endcase
    end

    // SWP bit-reverse is written as an explicit concatenation below.

    // ALU combinational
    wire [3:0] alu_sh = (alu_imm4 == 4'd0) ? rs_val[3:0] : alu_imm4;
    reg [15:0] alu_res;
    reg        alu_c;
    reg        alu_wr_rd;
    reg        alu_wr_flags;
    reg        alu_wr_c;

    // Event hit combinational
    reg ev_hit;
    always @* begin
        case (ev_src)
            4'd0, 4'd1, 4'd2, 4'd3: begin
                if (ev_opt[0]) begin
                    ev_hit = pin_rise[ev_src[1:0]] | pin_fall[ev_src[1:0]];
                end else begin
                    case (ev_pol)
                        2'd0: ev_hit = ~pin_in[ev_src[1:0]];
                        2'd1: ev_hit = pin_in[ev_src[1:0]];
                        2'd2: ev_hit = pin_rise[ev_src[1:0]];
                        default: ev_hit = pin_fall[ev_src[1:0]];
                    endcase
                end
            end
            4'd4:  ev_hit = (~pin_in[0]) && (~pin_in[1]);
            4'd5:  ev_hit = ~st_rx_empty;
            4'd6:  ev_hit = ~st_tx_full;
            4'd7:  ev_hit = ~st_tx_busy;
            4'd8:  ev_hit = st_sync_hit;
            4'd9:  ev_hit = st_code_err;
            4'd10: ev_hit = st_stuff_err;
            4'd11: ev_hit = trig_flag;
            4'd12: ev_hit = (~st_rx_empty) || st_code_err || st_se0_det || st_stuff_err;
            default: ev_hit = 1'b1;
        endcase
    end

    // Combinational control & bus outputs
    wire in_run = (state == ST_RUN) && run_en;

    reg        stall;
    reg [8:0]  pc_next;
    reg        c_imem_ren;
    reg [8:0]  c_imem_addr;
    reg        c_phy_csr_rd;
    reg        c_phy_csr_wr;
    reg [3:0]  c_phy_csr_addr;
    reg [15:0] c_phy_csr_wdata;
    reg        c_crc_step_en;
    reg        c_crc_step_bit;
    reg        c_pkt_req;
    reg        c_pkt_we;
    reg [8:0]  c_pkt_addr;
    reg [15:0] c_pkt_wdata;
    reg        c_send_req;
    reg [1:0]  c_send_dst;
    reg [15:0] c_send_data;
    reg        c_trig_req;
    reg [1:0]  c_trig_dst;
    reg        bcc_taken;
    reg        bstat_taken;

    always @* begin
        stall           = 1'b0;
        pc_next         = pc_out + 9'd1;
        c_imem_ren      = 1'b0;
        c_imem_addr     = pc_out;
        c_phy_csr_rd    = 1'b0;
        c_phy_csr_wr    = 1'b0;
        c_phy_csr_addr  = 4'd0;
        c_phy_csr_wdata = 16'd0;
        c_crc_step_en   = 1'b0;
        c_crc_step_bit  = 1'b0;
        c_pkt_req       = 1'b0;
        c_pkt_we        = 1'b0;
        c_pkt_addr      = 9'd0;
        c_pkt_wdata     = 16'd0;
        c_send_req      = 1'b0;
        c_send_dst      = 2'd0;
        c_send_data     = 16'd0;
        c_trig_req      = 1'b0;
        c_trig_dst      = 2'd0;
        bcc_taken       = 1'b0;
        bstat_taken     = 1'b0;

        alu_res         = 16'd0;
        alu_c           = 1'b0;
        alu_wr_rd       = 1'b0;
        alu_wr_flags    = 1'b0;
        alu_wr_c        = 1'b0;

        if (!run_en) begin
            c_imem_ren  = 1'b0;
            c_imem_addr = pc_out;
        end else if (state == ST_HALT) begin
            c_imem_ren  = 1'b0;
            c_imem_addr = pc_out;
        end else if (state == ST_PREFETCH) begin
            c_imem_ren  = 1'b1;
            c_imem_addr = pc_out;
        end else if (in_run) begin
            case (opcode)
                4'h0: begin // ALU
                    case (alu_fn)
                        4'h0: begin alu_res = rs_val; alu_wr_rd = 1'b1; alu_wr_flags = 1'b1; end
                        4'h1: begin {alu_c, alu_res} = {1'b0, rd_val} + {1'b0, rs_val}; alu_wr_rd = 1'b1; alu_wr_flags = 1'b1; alu_wr_c = 1'b1; end
                        4'h2: begin {alu_c, alu_res} = {1'b0, rd_val} + {1'b0, ~rs_val} + 17'd1; alu_wr_rd = 1'b1; alu_wr_flags = 1'b1; alu_wr_c = 1'b1; end
                        4'h3: begin alu_res = rd_val & rs_val; alu_wr_rd = 1'b1; alu_wr_flags = 1'b1; end
                        4'h4: begin alu_res = rd_val | rs_val; alu_wr_rd = 1'b1; alu_wr_flags = 1'b1; end
                        4'h5: begin alu_res = rd_val ^ rs_val; alu_wr_rd = 1'b1; alu_wr_flags = 1'b1; end
                        4'h6: begin alu_res = ~rs_val; alu_wr_rd = 1'b1; alu_wr_flags = 1'b1; end
                        4'h7: begin {alu_c, alu_res} = {1'b0, rd_val} + {1'b0, ~rs_val} + 17'd1; alu_wr_flags = 1'b1; alu_wr_c = 1'b1; end
                        4'h8: begin
                            alu_res = rd_val << alu_sh;
                            alu_wr_rd = 1'b1;
                            alu_wr_flags = 1'b1;
                            if (alu_sh != 4'd0) begin
                                alu_c = rd_val[5'd16 - {1'b0, alu_sh}];
                                alu_wr_c = 1'b1;
                            end
                        end
                        4'h9: begin
                            alu_res = rd_val >> alu_sh;
                            alu_wr_rd = 1'b1;
                            alu_wr_flags = 1'b1;
                            if (alu_sh != 4'd0) begin
                                alu_c = rd_val[alu_sh - 4'd1];
                                alu_wr_c = 1'b1;
                            end
                        end
                        4'hA: begin {alu_c, alu_res} = {1'b0, rd_val} + {13'd0, alu_imm4}; alu_wr_rd = 1'b1; alu_wr_flags = 1'b1; alu_wr_c = 1'b1; end
                        4'hB: begin {alu_c, alu_res} = {1'b0, rd_val} + {1'b0, ~{12'd0, alu_imm4}} + 17'd1; alu_wr_rd = 1'b1; alu_wr_flags = 1'b1; alu_wr_c = 1'b1; end
                        4'hC: begin alu_res = rd_val & {12'd0, alu_imm4}; alu_wr_rd = 1'b1; alu_wr_flags = 1'b1; end
                        4'hD: begin alu_res = rd_val | {12'd0, alu_imm4}; alu_wr_rd = 1'b1; alu_wr_flags = 1'b1; end
                        4'hE: begin c_crc_step_en = 1'b1; c_crc_step_bit = rs_val[0]; end
                        4'hF: begin
                            alu_res = alu_imm4[0] ? {rs_val[0], rs_val[1], rs_val[2], rs_val[3], rs_val[4], rs_val[5], rs_val[6], rs_val[7], rs_val[8], rs_val[9], rs_val[10], rs_val[11], rs_val[12], rs_val[13], rs_val[14], rs_val[15]} : {rs_val[7:0], rs_val[15:8]};
                            alu_wr_rd = 1'b1;
                            alu_wr_flags = 1'b1;
                        end
                        default: ;
                    endcase
                end
                4'h2: begin // TIME/DL
                    if (rs_idx == 2'd3 && rd_idx == 2'd0) begin // WAITDL
                        if (!(!stalled_prev && already_late) && !deadline_reached)
                            stall = 1'b1;
                    end
                end
                4'h3: begin // PIN / PIN.AT
                    if (pin_at_dl) begin
                        if (!(!stalled_prev && already_late) && !deadline_reached)
                            stall = 1'b1;
                    end
                end
                4'h4: begin // WAIT_EV
                    if (!ev_hit && !(ev_to_en && deadline_reached))
                        stall = 1'b1;
                end
                4'h5: begin // CSR_R
                    if (!is_core_csr) begin
                        c_phy_csr_rd   = 1'b1;
                        c_phy_csr_addr = csr_idx;
                    end
                end
                4'h6: begin // CSR_W
                    if (!is_core_csr) begin
                        c_phy_csr_wr    = 1'b1;
                        c_phy_csr_addr  = csr_idx;
                        c_phy_csr_wdata = csr_imm_en ? {12'd0, alu_imm4} : rd_val;
                    end
                end
                4'h7: begin // PKT_MEM
                    c_pkt_req   = 1'b1;
                    c_pkt_we    = pkt_is_wr;
                    c_pkt_addr  = pkt_ar_val[8:0];
                    c_pkt_wdata = pkt_rd_val;
                    if (!pkt_ack) stall = 1'b1;
                end
                4'h8: begin // FIFO / PIPE / TRIG
                    case (fpt_fn)
                        2'd0: begin // PUSH
                            if (fpt_imm6[0] && st_tx_full) begin
                                stall = 1'b1;
                            end else if (!st_tx_full) begin
                                c_phy_csr_wr    = 1'b1;
                                c_phy_csr_addr  = 4'd12;
                                c_phy_csr_wdata = fpt_rd_val;
                            end
                        end
                        2'd1: begin // POP
                            if (fpt_imm6[0] && st_rx_empty) begin
                                stall = 1'b1;
                            end else begin
                                c_phy_csr_rd   = 1'b1;
                                c_phy_csr_addr = 4'd13;
                            end
                        end
                        2'd2: begin // TRIG
                            c_trig_req = ~fpt_imm6[1];
                            c_trig_dst = fpt_tgt;
                        end
                        2'd3: begin // SEND
                            c_send_req  = 1'b1;
                            c_send_dst  = fpt_tgt;
                            c_send_data = fpt_rd_val;
                            if (fpt_imm6[0] && !send_ack) stall = 1'b1;
                        end
                    endcase
                end
                4'h9: pc_next = addr9; // JMP
                4'hA: pc_next = addr9; // CALL
                4'hB: begin // SYS
                    if (rd_idx == 2'd0) pc_next = stack_top; // RET
                end
                4'hC: begin // Bcc
                    case (cc_sel)
                        3'd0: bcc_taken = flag_z;
                        3'd1: bcc_taken = ~flag_z;
                        3'd2: bcc_taken = flag_c;
                        3'd3: bcc_taken = ~flag_c;
                        3'd4: bcc_taken = flag_n;
                        3'd5: bcc_taken = ~flag_n;
                        3'd6: bcc_taken = ~st_rx_empty;
                        3'd7: bcc_taken = ~st_tx_full;
                        default: bcc_taken = 1'b0;
                    endcase
                    if (bcc_taken) pc_next = pc_out + addr9;
                end
                4'hD: begin // DJNZ
                    if ((rd_val - 16'd1) != 16'd0) pc_next = addr9;
                end
                4'hE: begin // BPIN
                    if (pin_in[rd_idx] == imem_dout[9]) pc_next = addr9;
                end
                4'hF: begin // BSTAT
                    case (cc_sel)
                        3'd0: bstat_taken = late_flag;
                        3'd1: bstat_taken = st_sync_hit;
                        3'd2: bstat_taken = st_code_err;
                        3'd3: bstat_taken = st_stuff_err;
                        3'd4: bstat_taken = st_se0_det;
                        3'd5: bstat_taken = st_tx_busy;
                        3'd6: bstat_taken = deadline_reached;
                        3'd7: bstat_taken = trig_flag;
                        default: bstat_taken = 1'b0;
                    endcase
                    if (bstat_taken) pc_next = addr9;
                end
                default: ;
            endcase

            if (stall) pc_next = pc_out;

            if (opcode == 4'hB && rd_idx == 2'd1) begin // HALT
                c_imem_ren  = 1'b0;
                c_imem_addr = pc_out + 9'd1;
                pc_next     = pc_out + 9'd1;
            end else begin
                c_imem_ren  = 1'b1;
                c_imem_addr = pc_next;
            end
        end
    end

    assign imem_ren      = c_imem_ren;
    assign imem_addr     = c_imem_addr;
    assign phy_csr_rd    = c_phy_csr_rd;
    assign phy_csr_wr    = c_phy_csr_wr;
    assign phy_csr_addr  = c_phy_csr_addr;
    assign phy_csr_wdata = c_phy_csr_wdata;
    assign crc_step_en   = c_crc_step_en;
    assign crc_step_bit  = c_crc_step_bit;
    assign pkt_req       = c_pkt_req;
    assign pkt_we        = c_pkt_we;
    assign pkt_addr      = c_pkt_addr;
    assign pkt_wdata     = c_pkt_wdata;
    assign send_req      = c_send_req;
    assign send_dst      = c_send_dst;
    assign send_data     = c_send_data;
    assign trig_req      = c_trig_req;
    assign trig_dst      = c_trig_dst;

    // Sequential state
    reg [15:0] next_val;
    reg [3:0]  clr_rise;
    reg [3:0]  clr_fall;
    reg        clr_trig;
    reg        lane_wr_csr;
    reg [3:0]  lane_csr_addr;
    reg [15:0] lane_csr_wdata;
    reg        lane_clr_late;
    reg        ldi_carry;

    always @(posedge clk) begin
        if (!rst_n || soft_rst) begin
            state        <= ST_HALT;
            pc_out       <= 9'd0;
            R0           <= 16'd0;
            R1           <= 16'd0;
            R2           <= 16'd0;
            R3           <= 16'd0;
            dl           <= 16'd0;
            stamp        <= 16'd0;
            flag_z       <= 1'b0;
            flag_c       <= 1'b0;
            flag_n       <= 1'b0;
            late_flag    <= 1'b0;
            sp           <= 2'd0;
            stack0       <= 9'd0;
            stack1       <= 9'd0;
            stack2       <= 9'd0;
            stack3       <= 9'd0;
            trig_flag    <= 1'b0;
            pin_map      <= 16'd0;
            gpio_out     <= 4'd0;
            gpio_oe      <= 4'd0;
            pin_prev     <= 4'd0;
            rise_sticky  <= 4'd0;
            fall_sticky  <= 4'd0;
            stalled_prev <= 1'b0;
            halted_pulse <= 1'b0;
            sw_irq_pulse <= 1'b0;
        end else begin
            halted_pulse  <= 1'b0;
            sw_irq_pulse  <= 1'b0;

            clr_rise       = 4'd0;
            clr_fall       = 4'd0;
            clr_trig       = 1'b0;
            lane_wr_csr    = 1'b0;
            lane_csr_addr  = 4'd0;
            lane_csr_wdata = 16'd0;
            lane_clr_late  = 1'b0;

            if (host_csr_wr && host_csr_addr == 4'd2) begin
                clr_rise = host_csr_wdata[7:4];
                clr_fall = host_csr_wdata[11:8];
            end

            // Edge tracking every cycle
            pin_prev    <= pin_in;
            rise_sticky <= (rise_sticky & ~clr_rise) | pin_rise;
            fall_sticky <= (fall_sticky & ~clr_fall) | pin_fall;

            // Lane CSR_W decode for side effects
            if (in_run && opcode == 4'h6) begin
                lane_csr_addr  = csr_idx;
                lane_csr_wdata = csr_imm_en ? {12'd0, alu_imm4} : rd_val;
                if (is_core_csr && csr_idx != 4'd15)
                    lane_wr_csr = 1'b1;
                if (csr_idx == 4'd2) begin
                    clr_rise = lane_csr_wdata[7:4];
                    clr_fall = lane_csr_wdata[11:8];
                    rise_sticky <= (rise_sticky & ~clr_rise) | pin_rise;
                    fall_sticky <= (fall_sticky & ~clr_fall) | pin_fall;
                end
                if (csr_idx == 4'd6 && lane_csr_wdata[5])
                    lane_clr_late = 1'b1;
            end

            if (phy_clr_late || lane_clr_late)
                late_flag <= 1'b0;

            if (!run_en) begin
                state <= ST_HALT;
                if (host_pc_wr) pc_out <= host_pc_wdata;
            end else begin
                case (state)
                    ST_HALT: begin
                        state <= ST_PREFETCH;
                    end
                    ST_PREFETCH: begin
                        state <= ST_RUN;
                    end
                    ST_RUN: begin
                        pc_out <= pc_next;
                        if (stall) begin
                            stalled_prev <= 1'b1;
                        end else begin
                            stalled_prev <= 1'b0;
                            case (opcode)
                                4'h0: begin // ALU
                                    if (alu_wr_rd) begin
                                        case (rd_idx)
                                            2'd0: R0 <= alu_res;
                                            2'd1: R1 <= alu_res;
                                            2'd2: R2 <= alu_res;
                                            default: R3 <= alu_res;
                                        endcase
                                    end
                                    if (alu_wr_flags) begin
                                        flag_z <= (alu_res == 16'd0);
                                        flag_n <= alu_res[15];
                                    end
                                    if (alu_wr_c)
                                        flag_c <= alu_c;
                                end
                                4'h1: begin // LDI
                                    case (rs_idx)
                                        2'd0: next_val = {8'h00, imm8};
                                        2'd1: next_val = {imm8, rd_val[7:0]};
                                        2'd2: next_val = {8'hFF, imm8};
                                        default: begin
                                            {ldi_carry, next_val} = {1'b0, rd_val} + {9'd0, imm8};
                                        end
                                    endcase
                                    case (rd_idx)
                                        2'd0: R0 <= next_val;
                                        2'd1: R1 <= next_val;
                                        2'd2: R2 <= next_val;
                                        default: R3 <= next_val;
                                    endcase
                                    if (rs_idx == 2'd3) flag_c <= ldi_carry;
                                    flag_z <= (next_val == 16'd0);
                                    flag_n <= next_val[15];
                                end
                                4'h2: begin // TIME/DL
                                    case (rs_idx)
                                        2'd0: begin
                                            case (rd_idx)
                                                2'd0: R0 <= time_now;
                                                2'd1: R1 <= time_now;
                                                2'd2: R2 <= time_now;
                                                default: R3 <= time_now;
                                            endcase
                                        end
                                        2'd1: dl <= (imm8 == 8'd0) ? rd_val : (time_now + {8'd0, imm8});
                                        2'd2: dl <= dl + ((imm8 == 8'd0) ? rd_val : {8'd0, imm8});
                                        2'd3: begin
                                            case (rd_idx)
                                                2'd0: begin // WAITDL
                                                    if (!stalled_prev && already_late)
                                                        late_flag <= 1'b1;
                                                end
                                                2'd1: dl <= time_now;
                                                2'd2: begin
                                                    next_val = time_now - dl;
                                                    R0     <= next_val;
                                                    flag_z <= (next_val == 16'd0);
                                                    flag_n <= next_val[15];
                                                end
                                                2'd3: begin
                                                    R0     <= stamp;
                                                    flag_z <= (stamp == 16'd0);
                                                    flag_n <= stamp[15];
                                                end
                                            endcase
                                        end
                                    endcase
                                end
                                4'h3: begin // PIN / PIN.AT
                                    if (pin_at_dl && !stalled_prev && already_late)
                                        late_flag <= 1'b1;
                                    case (pin_mode)
                                        2'd0: begin
                                            if (pin_mask[0]) begin
                                                if (!pin_is_oe) begin
                                                    gpio_oe[0]  <= 1'b1;
                                                    gpio_out[0] <= pin_val[0];
                                                end else begin
                                                    if (pin_val[0] == 1'b0) begin
                                                        gpio_oe[0]  <= 1'b1;
                                                        gpio_out[0] <= 1'b0;
                                                    end else begin
                                                        gpio_oe[0] <= 1'b0;
                                                    end
                                                end
                                            end
                                            if (pin_mask[1]) begin
                                                if (!pin_is_oe) begin
                                                    gpio_oe[1]  <= 1'b1;
                                                    gpio_out[1] <= pin_val[1];
                                                end else begin
                                                    if (pin_val[1] == 1'b0) begin
                                                        gpio_oe[1]  <= 1'b1;
                                                        gpio_out[1] <= 1'b0;
                                                    end else begin
                                                        gpio_oe[1] <= 1'b0;
                                                    end
                                                end
                                            end
                                            if (pin_mask[2]) begin
                                                if (!pin_is_oe) begin
                                                    gpio_oe[2]  <= 1'b1;
                                                    gpio_out[2] <= pin_val[2];
                                                end else begin
                                                    if (pin_val[2] == 1'b0) begin
                                                        gpio_oe[2]  <= 1'b1;
                                                        gpio_out[2] <= 1'b0;
                                                    end else begin
                                                        gpio_oe[2] <= 1'b0;
                                                    end
                                                end
                                            end
                                            if (pin_mask[3]) begin
                                                if (!pin_is_oe) begin
                                                    gpio_oe[3]  <= 1'b1;
                                                    gpio_out[3] <= pin_val[3];
                                                end else begin
                                                    if (pin_val[3] == 1'b0) begin
                                                        gpio_oe[3]  <= 1'b1;
                                                        gpio_out[3] <= 1'b0;
                                                    end else begin
                                                        gpio_oe[3] <= 1'b0;
                                                    end
                                                end
                                            end
                                        end
                                        2'd1: begin
                                            if (pin_mask[0]) gpio_oe[0] <= pin_val[0];
                                            if (pin_mask[1]) gpio_oe[1] <= pin_val[1];
                                            if (pin_mask[2]) gpio_oe[2] <= pin_val[2];
                                            if (pin_mask[3]) gpio_oe[3] <= pin_val[3];
                                        end
                                        2'd2: begin
                                            if (!pin_is_oe) begin
                                                gpio_oe[0]  <= 1'b1;
                                                gpio_out[0] <= pin_r_val[0];
                                            end else begin
                                                gpio_oe[0]  <= ~pin_r_val[0];
                                                gpio_out[0] <= 1'b0;
                                            end
                                            if (pin_mask[0]) begin
                                                case (pin_val[1:0])
                                                    2'd0: R0 <= {1'b0, R0[15:1]};
                                                    2'd1: R1 <= {1'b0, R1[15:1]};
                                                    2'd2: R2 <= {1'b0, R2[15:1]};
                                                    default: R3 <= {1'b0, R3[15:1]};
                                                endcase
                                            end
                                        end
                                        2'd3: begin
                                            next_val = {12'd0, pin_in & pin_mask};
                                            case (pin_val[1:0])
                                                2'd0: R0 <= next_val;
                                                2'd1: R1 <= next_val;
                                                2'd2: R2 <= next_val;
                                                default: R3 <= next_val;
                                            endcase
                                            flag_z <= ((pin_in & pin_mask) == 4'd0);
                                            flag_n <= 1'b0;
                                        end
                                    endcase
                                end
                                4'h4: begin // WAIT_EV (only reaches here on wake)
                                    stamp <= time_now;
                                    if (ev_opt[1]) dl <= time_now;
                                    flag_z <= (~ev_hit && ev_to_en && deadline_reached);
                                    if (ev_src == 4'd11 && ev_hit) clr_trig = 1'b1;
                                end
                                4'h5: begin // CSR_R
                                    next_val = is_core_csr ? lane_core_rdata : phy_csr_rdata;
                                    case (rd_idx)
                                        2'd0: R0 <= next_val;
                                        2'd1: R1 <= next_val;
                                        2'd2: R2 <= next_val;
                                        default: R3 <= next_val;
                                    endcase
                                    flag_z <= (next_val == 16'd0);
                                    flag_n <= next_val[15];
                                end
                                4'h7: begin // PKT_MEM (reaches here on ack)
                                    if (!pkt_is_wr) begin
                                        case (pkt_rd_idx)
                                            2'd0: R0 <= pkt_rdata;
                                            2'd1: R1 <= pkt_rdata;
                                            2'd2: R2 <= pkt_rdata;
                                            default: R3 <= pkt_rdata;
                                        endcase
                                        flag_z <= (pkt_rdata == 16'd0);
                                        flag_n <= pkt_rdata[15];
                                    end
                                    if (pkt_ainc && (pkt_is_wr || (pkt_ar_idx != pkt_rd_idx))) begin
                                        case (pkt_ar_idx)
                                            2'd0: R0 <= R0 + 16'd1;
                                            2'd1: R1 <= R1 + 16'd1;
                                            2'd2: R2 <= R2 + 16'd1;
                                            default: R3 <= R3 + 16'd1;
                                        endcase
                                    end
                                end
                                4'h8: begin // FIFO / PIPE / TRIG
                                    if (fpt_fn == 2'd1) begin // POP
                                        next_val = st_rx_empty ? 16'd0 : phy_csr_rdata;
                                        case (fpt_rd_idx)
                                            2'd0: R0 <= next_val;
                                            2'd1: R1 <= next_val;
                                            2'd2: R2 <= next_val;
                                            default: R3 <= next_val;
                                        endcase
                                        flag_z <= (next_val == 16'd0);
                                        flag_n <= next_val[15];
                                    end else if (fpt_fn == 2'd2) begin // TRIG
                                        sw_irq_pulse <= fpt_imm6[0];
                                    end
                                end
                                4'hA: begin // CALL
                                    case (sp)
                                        2'd0: stack0 <= pc_out + 9'd1;
                                        2'd1: stack1 <= pc_out + 9'd1;
                                        2'd2: stack2 <= pc_out + 9'd1;
                                        default: stack3 <= pc_out + 9'd1;
                                    endcase
                                    sp <= sp + 2'd1;
                                end
                                4'hB: begin // SYS
                                    case (rd_idx)
                                        2'd0: sp <= sp - 2'd1; // RET
                                        2'd1: begin // HALT
                                            halted_pulse <= 1'b1;
                                            sw_irq_pulse <= 1'b1;
                                            state        <= ST_HALT;
                                        end
                                        2'd3: sw_irq_pulse <= 1'b1; // IRQ
                                        default: ;
                                    endcase
                                end
                                4'hD: begin // DJNZ
                                    next_val = rd_val - 16'd1;
                                    case (rd_idx)
                                        2'd0: R0 <= next_val;
                                        2'd1: R1 <= next_val;
                                        2'd2: R2 <= next_val;
                                        default: R3 <= next_val;
                                    endcase
                                    flag_z <= (next_val == 16'd0);
                                    flag_n <= next_val[15];
                                end
                                4'hF: begin // BSTAT
                                    if (bstat_taken && cc_sel == 3'd7) clr_trig = 1'b1;
                                end
                                default: ;
                            endcase
                        end
                    end
                    default: state <= ST_HALT;
                endcase
            end

            // Host CSR writes (lane write wins on collision)
            if (host_csr_wr) begin
                if (!(lane_wr_csr && (lane_csr_addr == host_csr_addr))) begin
                    case (host_csr_addr)
                        4'd0:  pin_map <= host_csr_wdata;
                        4'd1:  begin gpio_out <= host_csr_wdata[3:0]; gpio_oe <= host_csr_wdata[7:4]; end
                        4'd14: dl <= host_csr_wdata;
                        default: ;
                    endcase
                end
            end

            if (lane_wr_csr) begin
                case (lane_csr_addr)
                    4'd0:  pin_map <= lane_csr_wdata;
                    4'd1:  begin gpio_out <= lane_csr_wdata[3:0]; gpio_oe <= lane_csr_wdata[7:4]; end
                    4'd14: dl <= lane_csr_wdata;
                    default: ;
                endcase
            end

            if (trig_set)
                trig_flag <= 1'b1;
            else if (clr_trig)
                trig_flag <= 1'b0;
        end
    end

endmodule
`default_nettype wire
