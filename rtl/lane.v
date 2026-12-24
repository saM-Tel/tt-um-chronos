`timescale 1ns/1ps
`default_nettype none

module lane (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        soft_rst,
    input  wire        run_en,
    input  wire        host_pc_wr,
    input  wire [8:0]  host_pc_wdata,
    output wire [8:0]  pc_out,
    output wire        halted_pulse,
    output wire        sw_irq_pulse,
    input  wire        host_imem_en,
    input  wire        host_imem_we,
    input  wire [8:0]  host_imem_addr,
    input  wire [15:0] host_imem_wdata,
    output wire [15:0] host_imem_rdata,
    input  wire        host_csr_rd,
    input  wire        host_csr_wr,
    input  wire [3:0]  host_csr_addr,
    input  wire [15:0] host_csr_wdata,
    output wire [15:0] host_csr_rdata,
    input  wire [15:0] time_now,
    input  wire [3:0]  pin_in,
    output wire [15:0] pin_map,
    output wire [3:0]  pin_out,
    output wire [3:0]  pin_oe,
    output wire        tx_busy,
    output wire        tx_full,
    output wire        rx_empty,
    output wire        pipe_tx_en,
    output wire        pipe_rx_en,
    output wire [15:0] rx_head,
    input  wire        rx_pipe_pop,
    input  wire        tx_ext_push,
    input  wire [15:0] tx_ext_data,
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

    // Core <-> IMEM wires
    wire        core_imem_ren;
    wire [8:0]  core_imem_addr;
    wire [15:0] imem_dout;

    // IMEM Port A muxing
    wire        imem_men  = run_en ? core_imem_ren  : host_imem_en;
    wire        imem_wen  = run_en ? 1'b0           : host_imem_we;
    wire        imem_ren  = run_en ? core_imem_ren  : ~host_imem_we;
    wire [8:0]  imem_addr = run_en ? core_imem_addr : host_imem_addr;
    wire [15:0] imem_din  = run_en ? 16'd0          : host_imem_wdata;

    assign host_imem_rdata = imem_dout;

    // Core <-> PHY wires
    wire [3:0]  gpio_out;
    wire [3:0]  gpio_oe;
    wire [3:0]  pin_rise;
    wire [3:0]  pin_fall;
    wire        phy_csr_rd;
    wire        phy_csr_wr;
    wire [3:0]  phy_csr_addr;
    wire [15:0] phy_csr_wdata;
    wire [15:0] phy_csr_rdata;
    wire        crc_step_en;
    wire        crc_step_bit;
    wire [9:0]  phy_status;
    wire        phy_clr_late;
    wire        late_flag;
    wire [15:0] core_csr_rdata;
    wire [15:0] phy_host_csr_rdata;
    wire        phy_p0_drv;
    wire        phy_p0_val;
    wire        phy_p0_oe;
    wire        phy_p1_drv;
    wire        phy_p1_val;
    wire        phy_p1_oe;

    // Host CSR read mux: 0, 1, 2, 14, 15 from lane_core; 3..13 from lane_phy
    wire is_core_csr = (host_csr_addr == 4'd0)  ||
                       (host_csr_addr == 4'd1)  ||
                       (host_csr_addr == 4'd2)  ||
                       (host_csr_addr == 4'd14) ||
                       (host_csr_addr == 4'd15);

    assign host_csr_rdata = is_core_csr ? core_csr_rdata : phy_host_csr_rdata;

    // Pin override resolution
    assign pin_out[0]   = phy_p0_drv ? phy_p0_val : gpio_out[0];
    assign pin_oe[0]    = phy_p0_drv ? phy_p0_oe  : gpio_oe[0];
    assign pin_out[1]   = phy_p1_drv ? phy_p1_val : gpio_out[1];
    assign pin_oe[1]    = phy_p1_drv ? phy_p1_oe  : gpio_oe[1];
    assign pin_out[3:2] = gpio_out[3:2];
    assign pin_oe[3:2]  = gpio_oe[3:2];

    // Live PHY status flags
    assign tx_busy  = phy_status[0];
    assign tx_full  = phy_status[1];
    assign rx_empty = phy_status[3];

    // 512x16 Instruction SRAM macro
    RM_IHPSG13_1P_512x16_c2_bm_bist u_imem (
        .A_DIN       (imem_din),
        .A_BIST_DIN  (16'd0),
        .A_BM        (16'hFFFF),
        .A_BIST_BM   (16'd0),
        .A_DOUT      (imem_dout),
        .A_ADDR      (imem_addr),
        .A_BIST_ADDR (9'd0),
        .A_CLK       (clk),
        .A_REN       (imem_ren),
        .A_WEN       (imem_wen),
        .A_MEN       (imem_men),
        .A_DLY       (1'b1),
        .A_BIST_EN   (1'b0),
        .A_BIST_CLK  (1'b0),
        .A_BIST_REN  (1'b0),
        .A_BIST_WEN  (1'b0),
        .A_BIST_MEN  (1'b0)
    );

    // Protocol execution core
    lane_core u_core (
        .clk            (clk),
        .rst_n          (rst_n),
        .soft_rst       (soft_rst),
        .run_en         (run_en),
        .host_pc_wr     (host_pc_wr),
        .host_pc_wdata  (host_pc_wdata),
        .pc_out         (pc_out),
        .halted_pulse   (halted_pulse),
        .sw_irq_pulse   (sw_irq_pulse),
        .imem_ren       (core_imem_ren),
        .imem_addr      (core_imem_addr),
        .imem_dout      (imem_dout),
        .time_now       (time_now),
        .pin_in         (pin_in),
        .pin_map        (pin_map),
        .gpio_out       (gpio_out),
        .gpio_oe        (gpio_oe),
        .pin_rise       (pin_rise),
        .pin_fall       (pin_fall),
        .phy_csr_rd     (phy_csr_rd),
        .phy_csr_wr     (phy_csr_wr),
        .phy_csr_addr   (phy_csr_addr),
        .phy_csr_wdata  (phy_csr_wdata),
        .phy_csr_rdata  (phy_csr_rdata),
        .crc_step_en    (crc_step_en),
        .crc_step_bit   (crc_step_bit),
        .phy_status     (phy_status),
        .phy_clr_late   (phy_clr_late),
        .late_flag      (late_flag),
        .host_csr_wr    (host_csr_wr),
        .host_csr_addr  (host_csr_addr),
        .host_csr_wdata (host_csr_wdata),
        .core_csr_rdata (core_csr_rdata),
        .pkt_req        (pkt_req),
        .pkt_we         (pkt_we),
        .pkt_addr       (pkt_addr),
        .pkt_wdata      (pkt_wdata),
        .pkt_ack        (pkt_ack),
        .pkt_rdata      (pkt_rdata),
        .send_req       (send_req),
        .send_dst       (send_dst),
        .send_data      (send_data),
        .send_ack       (send_ack),
        .trig_req       (trig_req),
        .trig_dst       (trig_dst),
        .trig_set       (trig_set)
    );

    // Programmable bit-stream PHY slice
    lane_phy u_phy (
        .clk            (clk),
        .rst_n          (rst_n),
        .soft_rst       (soft_rst),
        .core_csr_rd    (phy_csr_rd),
        .core_csr_wr    (phy_csr_wr),
        .core_csr_addr  (phy_csr_addr),
        .core_csr_wdata (phy_csr_wdata),
        .core_csr_rdata (phy_csr_rdata),
        .host_csr_rd    (host_csr_rd),
        .host_csr_wr    (host_csr_wr),
        .host_csr_addr  (host_csr_addr),
        .host_csr_wdata (host_csr_wdata),
        .host_csr_rdata (phy_host_csr_rdata),
        .crc_step_en    (crc_step_en),
        .crc_step_bit   (crc_step_bit),
        .pin_in         (pin_in),
        .pin_rise       (pin_rise),
        .pin_fall       (pin_fall),
        .idle_p0        (gpio_out[0]),
        .late_flag      (late_flag),
        .clr_late       (phy_clr_late),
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

endmodule
`default_nettype wire
