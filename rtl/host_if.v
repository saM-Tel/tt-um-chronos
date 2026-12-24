`timescale 1ns/1ps
`default_nettype none

module host_if (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        cs_n_s,
    input  wire        sck_s,
    input  wire        mosi_s,
    output reg         miso_o,
    output wire        irq_o,
    output reg  [3:0]  lane_run,
    output reg  [3:0]  lane_soft_rst,
    output reg  [7:0]  pipe_dst,
    output reg  [7:0]  loopback_en,
    output reg         time_wr_en,
    output reg  [15:0] time_wr_data,
    output reg  [3:0]  host_trig_force,
    input  wire [3:0]  lane_halt_pulse,
    input  wire [3:0]  lane_sw_irq,
    input  wire [3:0]  lane_tx_busy,
    input  wire [3:0]  lane_rx_empty,
    input  wire [35:0] lane_pc_in,
    input  wire [15:0] time_now,
    input  wire [15:0] pin_live,
    output reg  [3:0]  lane_pc_wr,
    output reg  [8:0]  lane_pc_wdata,
    output reg         host_pkt_en,
    output reg         host_pkt_we,
    output reg  [8:0]  host_pkt_addr,
    output reg  [15:0] host_pkt_wdata,
    input  wire [15:0] host_pkt_rdata,
    output reg  [3:0]  host_imem_en,
    output reg         host_imem_we,
    output reg  [8:0]  host_imem_addr,
    output reg  [15:0] host_imem_wdata,
    input  wire [63:0] host_imem_rdata,
    output reg  [3:0]  host_csr_rd,
    output reg  [3:0]  host_csr_wr,
    output reg  [3:0]  host_csr_addr,
    output reg  [15:0] host_csr_wdata,
    input  wire [63:0] host_csr_rdata
);

    reg        cs_n_prev;
    reg        sck_prev;
    reg [3:0]  bit_cnt;
    reg [1:0]  word_idx;
    reg [15:0] rx_shift;
    reg [15:0] tx_shift;
    reg [15:0] next_tx_word;
    reg        cmd_wr;
    reg [2:0]  cmd_reg;
    reg [11:0] cur_addr;

    reg [3:0]  halted_inst;
    reg [3:0]  sw_irq_sticky;
    reg [7:0]  irq_mask;

    reg        pkt_rd_pending;
    reg        pkt_rd_pending2;
    reg        imem_rd_pending;
    reg        imem_rd_pending2;
    reg [1:0]  imem_rd_lane;
    reg [1:0]  imem_rd_lane2;
    reg        csr_rd_pending;
    reg [1:0]  csr_rd_lane;

    wire cs_fall  = ~cs_n_s &  cs_n_prev;
    wire sck_rise = ~cs_n_s &  sck_s & ~sck_prev;
    wire sck_fall = ~cs_n_s & ~sck_s &  sck_prev;

    wire [15:0] rx_word = {rx_shift[14:0], mosi_s};

    assign irq_o = |({~lane_rx_empty, sw_irq_sticky} & irq_mask);

    function [11:0] inc_addr;
        input [2:0]  reg_sel;
        input [11:0] addr;
        begin
            case (reg_sel)
                3'd0: inc_addr = {addr[11:4], addr[3:0] + 4'd1};
                3'd1: begin
                    if (addr[3:0] == 4'd12 || addr[3:0] == 4'd13)
                        inc_addr = addr;
                    else
                        inc_addr = {addr[11:4], addr[3:0] + 4'd1};
                end
                3'd2,
                3'd4,
                3'd5,
                3'd6,
                3'd7: inc_addr = {addr[11:9], addr[8:0] + 9'd1};
                default: inc_addr = addr;
            endcase
        end
    endfunction

    function [15:0] read_global;
        input [3:0]  addr;
        input [3:0]  rx_empty;
        input [3:0]  tx_busy;
        input [3:0]  halted;
        input [3:0]  run;
        input [7:0]  lp_en;
        input [7:0]  p_dst;
        input [3:0]  sw_irq;
        input [7:0]  mask;
        input [35:0] pcs;
        input [15:0] tnow;
        input [15:0] pins;
        begin
            case (addr)
                4'h0: read_global = {~rx_empty, tx_busy, halted, run};
                4'h2: read_global = {lp_en, p_dst};
                4'h3: read_global = {~rx_empty, sw_irq, mask};
                4'h4: read_global = {7'b0, pcs[8:0]};
                4'h5: read_global = {7'b0, pcs[17:9]};
                4'h6: read_global = {7'b0, pcs[26:18]};
                4'h7: read_global = {7'b0, pcs[35:27]};
                4'h8: read_global = tnow;
                4'h9: read_global = pins;
                4'hA: read_global = 16'hC405;
                default: read_global = 16'h0000;
            endcase
        end
    endfunction

    reg [11:0] next_addr_v;
    reg        do_read;
    reg [2:0]  rd_reg;
    reg [11:0] rd_addr;

    always @* begin
        do_read     = 1'b0;
        rd_reg      = 3'd0;
        rd_addr     = 12'd0;
        next_addr_v = cur_addr;

        if (!cs_n_s && sck_rise) begin
            if (bit_cnt == 4'd15 && word_idx == 2'd0 && !rx_word[15]) begin
                do_read = 1'b1;
                rd_reg  = rx_word[14:12];
                rd_addr = rx_word[11:0];
            end else if (bit_cnt == 4'd7 && word_idx == 2'd2 && !cmd_wr) begin
                if (!(cmd_reg == 3'd1 && cur_addr[3:0] == 4'd13)) begin
                    next_addr_v = inc_addr(cmd_reg, cur_addr);
                    do_read     = 1'b1;
                    rd_reg      = cmd_reg;
                    rd_addr     = next_addr_v;
                end
            end
        end
    end

    integer i;

    always @(posedge clk) begin
        if (!rst_n) begin
            cs_n_prev       <= 1'b1;
            sck_prev        <= 1'b0;
            bit_cnt         <= 4'd0;
            word_idx        <= 2'd0;
            rx_shift        <= 16'h0000;
            tx_shift        <= 16'h0000;
            next_tx_word    <= 16'h0000;
            cmd_wr          <= 1'b0;
            cmd_reg         <= 3'd0;
            cur_addr        <= 12'h000;
            miso_o          <= 1'b0;
            lane_run        <= 4'd0;
            lane_soft_rst   <= 4'd0;
            pipe_dst        <= 8'd0;
            loopback_en     <= 8'd0;
            time_wr_en      <= 1'b0;
            time_wr_data    <= 16'd0;
            host_trig_force <= 4'd0;
            lane_pc_wr      <= 4'd0;
            lane_pc_wdata   <= 9'd0;
            host_pkt_en     <= 1'b0;
            host_pkt_we     <= 1'b0;
            host_pkt_addr   <= 9'd0;
            host_pkt_wdata  <= 16'd0;
            host_imem_en    <= 4'd0;
            host_imem_we    <= 1'b0;
            host_imem_addr  <= 9'd0;
            host_imem_wdata <= 16'd0;
            host_csr_rd     <= 4'd0;
            host_csr_wr     <= 4'd0;
            host_csr_addr   <= 4'd0;
            host_csr_wdata  <= 16'd0;
            halted_inst     <= 4'd0;
            sw_irq_sticky   <= 4'd0;
            irq_mask        <= 8'd0;
            pkt_rd_pending  <= 1'b0;
            pkt_rd_pending2 <= 1'b0;
            imem_rd_pending <= 1'b0;
            imem_rd_pending2<= 1'b0;
            imem_rd_lane    <= 2'd0;
            imem_rd_lane2   <= 2'd0;
            csr_rd_pending  <= 1'b0;
            csr_rd_lane     <= 2'd0;
        end else begin
            // Edge history
            cs_n_prev <= cs_n_s;
            sck_prev  <= sck_s;

            // Default single-cycle strobes
            lane_soft_rst   <= 4'd0;
            time_wr_en      <= 1'b0;
            host_trig_force <= 4'd0;
            lane_pc_wr      <= 4'd0;
            host_pkt_en     <= 1'b0;
            host_pkt_we     <= 1'b0;
            host_imem_en    <= 4'd0;
            host_imem_we    <= 1'b0;
            host_csr_rd     <= 4'd0;
            host_csr_wr     <= 4'd0;

            // Default pending flags & pipeline
            pkt_rd_pending   <= 1'b0;
            pkt_rd_pending2  <= pkt_rd_pending;
            imem_rd_pending  <= 1'b0;
            imem_rd_pending2 <= imem_rd_pending;
            imem_rd_lane2    <= imem_rd_lane;
            csr_rd_pending   <= 1'b0;

            // Capture delayed read data
            if (pkt_rd_pending2) begin
                next_tx_word <= host_pkt_rdata;
            end else if (imem_rd_pending2) begin
                case (imem_rd_lane2)
                    2'd0: next_tx_word <= host_imem_rdata[15:0];
                    2'd1: next_tx_word <= host_imem_rdata[31:16];
                    2'd2: next_tx_word <= host_imem_rdata[47:32];
                    2'd3: next_tx_word <= host_imem_rdata[63:48];
                endcase
            end else if (csr_rd_pending) begin
                case (csr_rd_lane)
                    2'd0: next_tx_word <= host_csr_rdata[15:0];
                    2'd1: next_tx_word <= host_csr_rdata[31:16];
                    2'd2: next_tx_word <= host_csr_rdata[47:32];
                    2'd3: next_tx_word <= host_csr_rdata[63:48];
                endcase
            end

            if (cs_n_s) begin
                bit_cnt  <= 4'd0;
                word_idx <= 2'd0;
                miso_o   <= 1'b0;
            end else begin
                if (cs_fall) begin
                    tx_shift <= {8'hC1, halted_inst[3:0], lane_run[3:0]};
                    miso_o   <= 1'b1;
                end

                if (sck_rise) begin
                    rx_shift <= rx_word;
                    bit_cnt  <= bit_cnt + 4'd1;

                    if (bit_cnt == 4'd15) begin
                        word_idx <= (word_idx == 2'd2) ? 2'd2 : (word_idx + 2'd1);

                        if (word_idx == 2'd0) begin
                            cmd_wr   <= rx_word[15];
                            cmd_reg  <= rx_word[14:12];
                            cur_addr <= rx_word[11:0];
                        end else if (cmd_wr) begin
                            // Execute write
                            case (cmd_reg)
                                3'd0: begin
                                    case (cur_addr[3:0])
                                        4'h0: begin
                                            lane_run <= rx_word[3:0];
                                            for (i = 0; i < 4; i = i + 1) begin
                                                if (rx_word[i] && !lane_run[i])
                                                    halted_inst[i] <= 1'b0;
                                            end
                                        end
                                        4'h1: begin
                                            lane_soft_rst <= rx_word[3:0];
                                            lane_run      <= lane_run & ~rx_word[3:0];
                                            halted_inst   <= halted_inst & ~rx_word[3:0];
                                        end
                                        4'h2: begin
                                            pipe_dst    <= rx_word[7:0];
                                            loopback_en <= rx_word[15:8];
                                        end
                                        4'h3: begin
                                            irq_mask      <= rx_word[7:0];
                                            sw_irq_sticky <= sw_irq_sticky & ~rx_word[11:8];
                                        end
                                        4'h4: if (!lane_run[0]) begin lane_pc_wr[0] <= 1'b1; lane_pc_wdata <= rx_word[8:0]; end
                                        4'h5: if (!lane_run[1]) begin lane_pc_wr[1] <= 1'b1; lane_pc_wdata <= rx_word[8:0]; end
                                        4'h6: if (!lane_run[2]) begin lane_pc_wr[2] <= 1'b1; lane_pc_wdata <= rx_word[8:0]; end
                                        4'h7: if (!lane_run[3]) begin lane_pc_wr[3] <= 1'b1; lane_pc_wdata <= rx_word[8:0]; end
                                        4'h8: begin
                                            time_wr_en   <= 1'b1;
                                            time_wr_data <= rx_word;
                                        end
                                        4'hB: begin
                                            host_trig_force <= rx_word[3:0];
                                        end
                                        default: ;
                                    endcase
                                end
                                3'd1: begin
                                    host_csr_wr[cur_addr[11:10]] <= 1'b1;
                                    host_csr_addr                <= cur_addr[3:0];
                                    host_csr_wdata               <= rx_word;
                                end
                                3'd2: begin
                                    host_pkt_en    <= 1'b1;
                                    host_pkt_we    <= 1'b1;
                                    host_pkt_addr  <= cur_addr[8:0];
                                    host_pkt_wdata <= rx_word;
                                end
                                3'd4,
                                3'd5,
                                3'd6,
                                3'd7: begin
                                    if (!lane_run[cmd_reg[1:0]]) begin
                                        host_imem_en[cmd_reg[1:0]] <= 1'b1;
                                        host_imem_we               <= 1'b1;
                                        host_imem_addr             <= cur_addr[8:0];
                                        host_imem_wdata            <= rx_word;
                                    end
                                end
                                default: ; // REGION 3 reserved: ignore write
                            endcase

                            cur_addr <= inc_addr(cmd_reg, cur_addr);
                        end
                    end else if (bit_cnt == 4'd7 && word_idx == 2'd2 && !cmd_wr) begin
                        if (!(cmd_reg == 3'd1 && cur_addr[3:0] == 4'd13)) begin
                            cur_addr <= next_addr_v;
                        end
                    end

                    if (do_read) begin
                        case (rd_reg)
                            3'd0: begin
                                next_tx_word <= read_global(
                                    rd_addr[3:0],
                                    lane_rx_empty,
                                    lane_tx_busy,
                                    halted_inst,
                                    lane_run,
                                    loopback_en,
                                    pipe_dst,
                                    sw_irq_sticky,
                                    irq_mask,
                                    lane_pc_in,
                                    time_now,
                                    pin_live
                                );
                            end
                            3'd1: begin
                                host_csr_rd[rd_addr[11:10]] <= 1'b1;
                                host_csr_addr               <= rd_addr[3:0];
                                csr_rd_pending              <= 1'b1;
                                csr_rd_lane                 <= rd_addr[11:10];
                            end
                            3'd2: begin
                                host_pkt_en    <= 1'b1;
                                host_pkt_we    <= 1'b0;
                                host_pkt_addr  <= rd_addr[8:0];
                                pkt_rd_pending <= 1'b1;
                            end
                            3'd4,
                            3'd5,
                            3'd6,
                            3'd7: begin
                                if (!lane_run[rd_reg[1:0]]) begin
                                    host_imem_en[rd_reg[1:0]] <= 1'b1;
                                    host_imem_we              <= 1'b0;
                                    host_imem_addr            <= rd_addr[8:0];
                                    imem_rd_pending           <= 1'b1;
                                    imem_rd_lane              <= rd_reg[1:0];
                                end else begin
                                    next_tx_word <= 16'h0000;
                                end
                            end
                            default: begin
                                next_tx_word <= 16'h0000;
                            end
                        endcase
                    end
                end

                if (sck_fall) begin
                    if (bit_cnt == 4'd0) begin
                        if (word_idx == 2'd2 && !cmd_wr) begin
                            tx_shift <= next_tx_word;
                            miso_o   <= next_tx_word[15];
                        end else begin
                            tx_shift <= 16'h0000;
                            miso_o   <= 1'b0;
                        end
                    end else begin
                        tx_shift <= {tx_shift[14:0], 1'b0};
                        miso_o   <= tx_shift[14];
                    end
                end
            end

            // Lane halt / SW IRQ take priority over host writes on the same cycle
            for (i = 0; i < 4; i = i + 1) begin
                if (lane_halt_pulse[i]) begin
                    lane_run[i]      <= 1'b0;
                    halted_inst[i]   <= 1'b1;
                    sw_irq_sticky[i] <= 1'b1;
                end
                if (lane_sw_irq[i]) begin
                    sw_irq_sticky[i] <= 1'b1;
                end
            end
        end
    end

endmodule
`default_nettype wire
