`timescale 1ns/1ps
`default_nettype none

module tt_um_chronos (
    input  wire [7:0] ui_in,
    output wire [7:0] uo_out,
    input  wire [7:0] uio_in,
    output wire [7:0] uio_out,
    output wire [7:0] uio_oe,
    input  wire       ena,
    input  wire       clk,
    input  wire       rst_n
);

    wire [5:0]  uo_out_hi;
    wire        irq_o;
    wire        miso_o;

    wire        host_cs_n_s;
    wire        host_sck_s;
    wire        host_mosi_s;

    wire [7:0]  loopback_en;
    wire        time_wr_en;
    wire [15:0] time_wr_data;
    wire [15:0] time_now;
    wire [15:0] pin_live;

    wire [3:0]  lane_run;
    wire [3:0]  lane_soft_rst;
    wire [7:0]  pipe_dst;
    wire [3:0]  host_trig_force;

    wire [3:0]  lane_halt_pulse;
    wire [3:0]  lane_sw_irq;
    wire [3:0]  lane_tx_busy;
    wire [3:0]  lane_tx_full;
    wire [3:0]  lane_rx_empty;
    wire [35:0] lane_pc_in;
    wire [3:0]  lane_pc_wr;
    wire [8:0]  lane_pc_wdata;

    wire        host_pkt_en;
    wire        host_pkt_we;
    wire [8:0]  host_pkt_addr;
    wire [15:0] host_pkt_wdata;
    wire [15:0] host_pkt_rdata;

    wire [3:0]  host_imem_en;
    wire        host_imem_we;
    wire [8:0]  host_imem_addr;
    wire [15:0] host_imem_wdata;
    wire [63:0] host_imem_rdata;

    wire [3:0]  host_csr_rd;
    wire [3:0]  host_csr_wr;
    wire [3:0]  host_csr_addr;
    wire [15:0] host_csr_wdata;
    wire [63:0] host_csr_rdata;

    wire [63:0] lane_pin_map;
    wire [15:0] lane_pin_out;
    wire [15:0] lane_pin_oe;
    wire [15:0] lane_pin_in;

    wire [3:0]  lane_pkt_req;
    wire [3:0]  lane_pkt_we;
    wire [35:0] lane_pkt_addr;
    wire [63:0] lane_pkt_wdata;
    wire [3:0]  lane_pkt_ack;
    wire [15:0] lane_pkt_rdata;

    wire [3:0]  pipe_rx_en;
    wire [3:0]  pipe_tx_en;
    wire [63:0] lane_rx_head;
    wire [3:0]  lane_rx_pipe_pop;
    wire [3:0]  lane_tx_ext_push;
    wire [63:0] lane_tx_ext_data;

    wire [3:0]  lane_send_req;
    wire [7:0]  lane_send_dst;
    wire [63:0] lane_send_data;
    wire [3:0]  lane_send_ack;

    wire [3:0]  lane_trig_req;
    wire [7:0]  lane_trig_dst;
    wire [3:0]  lane_trig_set;

    wire _unused_ena = ena;

    assign uo_out = {uo_out_hi[5:0], irq_o, miso_o};

    pin_matrix u_pin_matrix (
        .clk          (clk),
        .rst_n        (rst_n),
        .ui_in        (ui_in),
        .uio_in       (uio_in),
        .uo_out_hi    (uo_out_hi),
        .uio_out      (uio_out),
        .uio_oe       (uio_oe),
        .host_cs_n_s  (host_cs_n_s),
        .host_sck_s   (host_sck_s),
        .host_mosi_s  (host_mosi_s),
        .loopback_en  (loopback_en),
        .time_wr_en   (time_wr_en),
        .time_wr_data (time_wr_data),
        .time_now     (time_now),
        .pin_live     (pin_live),
        .lane_pin_map (lane_pin_map),
        .lane_pin_out (lane_pin_out),
        .lane_pin_oe  (lane_pin_oe),
        .lane_pin_in  (lane_pin_in)
    );

    host_if u_host_if (
        .clk             (clk),
        .rst_n           (rst_n),
        .cs_n_s          (host_cs_n_s),
        .sck_s           (host_sck_s),
        .mosi_s          (host_mosi_s),
        .miso_o          (miso_o),
        .irq_o           (irq_o),
        .lane_run        (lane_run),
        .lane_soft_rst   (lane_soft_rst),
        .pipe_dst        (pipe_dst),
        .loopback_en     (loopback_en),
        .time_wr_en      (time_wr_en),
        .time_wr_data    (time_wr_data),
        .host_trig_force (host_trig_force),
        .lane_halt_pulse (lane_halt_pulse),
        .lane_sw_irq     (lane_sw_irq),
        .lane_tx_busy    (lane_tx_busy),
        .lane_rx_empty   (lane_rx_empty),
        .lane_pc_in      (lane_pc_in),
        .time_now        (time_now),
        .pin_live        (pin_live),
        .lane_pc_wr      (lane_pc_wr),
        .lane_pc_wdata   (lane_pc_wdata),
        .host_pkt_en     (host_pkt_en),
        .host_pkt_we     (host_pkt_we),
        .host_pkt_addr   (host_pkt_addr),
        .host_pkt_wdata  (host_pkt_wdata),
        .host_pkt_rdata  (host_pkt_rdata),
        .host_imem_en    (host_imem_en),
        .host_imem_we    (host_imem_we),
        .host_imem_addr  (host_imem_addr),
        .host_imem_wdata (host_imem_wdata),
        .host_imem_rdata (host_imem_rdata),
        .host_csr_rd     (host_csr_rd),
        .host_csr_wr     (host_csr_wr),
        .host_csr_addr   (host_csr_addr),
        .host_csr_wdata  (host_csr_wdata),
        .host_csr_rdata  (host_csr_rdata)
    );

    stream_router u_stream_router (
        .clk              (clk),
        .rst_n            (rst_n),
        .host_pkt_en      (host_pkt_en),
        .host_pkt_we      (host_pkt_we),
        .host_pkt_addr    (host_pkt_addr),
        .host_pkt_wdata   (host_pkt_wdata),
        .host_pkt_rdata   (host_pkt_rdata),
        .lane_pkt_req     (lane_pkt_req),
        .lane_pkt_we      (lane_pkt_we),
        .lane_pkt_addr    (lane_pkt_addr),
        .lane_pkt_wdata   (lane_pkt_wdata),
        .lane_pkt_ack     (lane_pkt_ack),
        .lane_pkt_rdata   (lane_pkt_rdata),
        .pipe_dst         (pipe_dst),
        .pipe_rx_en       (pipe_rx_en),
        .pipe_tx_en       (pipe_tx_en),
        .lane_rx_empty    (lane_rx_empty),
        .lane_rx_head     (lane_rx_head),
        .lane_tx_full     (lane_tx_full),
        .lane_send_req    (lane_send_req),
        .lane_send_dst    (lane_send_dst),
        .lane_send_data   (lane_send_data),
        .lane_send_ack    (lane_send_ack),
        .lane_rx_pipe_pop (lane_rx_pipe_pop),
        .lane_tx_ext_push (lane_tx_ext_push),
        .lane_tx_ext_data (lane_tx_ext_data),
        .host_trig_force  (host_trig_force),
        .lane_trig_req    (lane_trig_req),
        .lane_trig_dst    (lane_trig_dst),
        .lane_trig_set    (lane_trig_set)
    );

    genvar L;
    generate
        for (L = 0; L < 4; L = L + 1) begin : g_lane
            lane u_lane (
                .clk             (clk),
                .rst_n           (rst_n),
                .soft_rst        (lane_soft_rst[L]),
                .run_en          (lane_run[L]),
                .host_pc_wr      (lane_pc_wr[L]),
                .host_pc_wdata   (lane_pc_wdata),
                .pc_out          (lane_pc_in[L*9 +: 9]),
                .halted_pulse    (lane_halt_pulse[L]),
                .sw_irq_pulse    (lane_sw_irq[L]),
                .host_imem_en    (host_imem_en[L]),
                .host_imem_we    (host_imem_we),
                .host_imem_addr  (host_imem_addr),
                .host_imem_wdata (host_imem_wdata),
                .host_imem_rdata (host_imem_rdata[L*16 +: 16]),
                .host_csr_rd     (host_csr_rd[L]),
                .host_csr_wr     (host_csr_wr[L]),
                .host_csr_addr   (host_csr_addr),
                .host_csr_wdata  (host_csr_wdata),
                .host_csr_rdata  (host_csr_rdata[L*16 +: 16]),
                .time_now        (time_now),
                .pin_in          (lane_pin_in[L*4 +: 4]),
                .pin_map         (lane_pin_map[L*16 +: 16]),
                .pin_out         (lane_pin_out[L*4 +: 4]),
                .pin_oe          (lane_pin_oe[L*4 +: 4]),
                .tx_busy         (lane_tx_busy[L]),
                .tx_full         (lane_tx_full[L]),
                .rx_empty        (lane_rx_empty[L]),
                .pipe_tx_en      (pipe_tx_en[L]),
                .pipe_rx_en      (pipe_rx_en[L]),
                .rx_head         (lane_rx_head[L*16 +: 16]),
                .rx_pipe_pop     (lane_rx_pipe_pop[L]),
                .tx_ext_push     (lane_tx_ext_push[L]),
                .tx_ext_data     (lane_tx_ext_data[L*16 +: 16]),
                .pkt_req         (lane_pkt_req[L]),
                .pkt_we          (lane_pkt_we[L]),
                .pkt_addr        (lane_pkt_addr[L*9 +: 9]),
                .pkt_wdata       (lane_pkt_wdata[L*16 +: 16]),
                .pkt_ack         (lane_pkt_ack[L]),
                .pkt_rdata       (lane_pkt_rdata),
                .send_req        (lane_send_req[L]),
                .send_dst        (lane_send_dst[L*2 +: 2]),
                .send_data       (lane_send_data[L*16 +: 16]),
                .send_ack        (lane_send_ack[L]),
                .trig_req        (lane_trig_req[L]),
                .trig_dst        (lane_trig_dst[L*2 +: 2]),
                .trig_set        (lane_trig_set[L])
            );
        end
    endgenerate

endmodule

`default_nettype wire
