`timescale 1ns/1ps
`default_nettype none

module lane_phy (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        soft_rst,
    input  wire        core_csr_rd,
    input  wire        core_csr_wr,
    input  wire [3:0]  core_csr_addr,
    input  wire [15:0] core_csr_wdata,
    output wire [15:0] core_csr_rdata,
    input  wire        host_csr_rd,
    input  wire        host_csr_wr,
    input  wire [3:0]  host_csr_addr,
    input  wire [15:0] host_csr_wdata,
    output wire [15:0] host_csr_rdata,
    input  wire        crc_step_en,
    input  wire        crc_step_bit,
    input  wire [3:0]  pin_in,
    input  wire [3:0]  pin_rise,
    input  wire [3:0]  pin_fall,
    input  wire        idle_p0,
    input  wire        late_flag,
    output wire        clr_late,
    output wire [9:0]  phy_status,
    output wire        pipe_tx_en,
    output wire        pipe_rx_en,
    output wire [15:0] rx_head,
    input  wire        rx_pipe_pop,
    input  wire        tx_ext_push,
    input  wire [15:0] tx_ext_data,
    output wire        phy_p0_drv,
    output wire        phy_p0_val,
    output wire        phy_p0_oe,
    output wire        phy_p1_drv,
    output wire        phy_p1_val,
    output wire        phy_p1_oe
);

    // ------------------------------------------------------------------
    // CSR Registers
    // ------------------------------------------------------------------
    reg [15:0] dpll_cfg;     // CSR 3
    reg [15:0] phy_cfg;      // CSR 4
    reg [15:0] stuff_cfg;    // CSR 5
    reg [7:0]  phy_ctrl;     // CSR 6 control: {pipe_rx_en, pipe_tx_en, clr_err, rx_flush, tx_flush, phy_rst, rx_en, tx_en}
    reg [15:0] match_cfg;    // CSR 7: {match_mask[7:0], match_val[7:0]}

    wire [2:0]  line_mode   = phy_cfg[2:0];
    wire [1:0]  pin_drive   = phy_cfg[4:3];
    wire [1:0]  sync_mode   = phy_cfg[6:5];
    wire        lsb_first   = phy_cfg[7];
    wire        cpol        = phy_cfg[8];
    wire        cpha        = phy_cfg[9];
    wire        duplex      = phy_cfg[10];
    wire        auto_crc_tx = phy_cfg[11];
    wire        auto_crc_rx = phy_cfg[12];
    wire        diff_rx     = phy_cfg[13];
    wire        rx_on_p0    = phy_cfg[14];
    wire        force_se0   = phy_cfg[15];

    wire [2:0]  stuff_len   = stuff_cfg[2:0];
    wire        stuff_mode  = stuff_cfg[3];
    wire [3:0]  word_bits   = stuff_cfg[7:4];
    wire        crc_dir     = stuff_cfg[8];
    wire [4:0]  crc_width   = stuff_cfg[13:9];
    reg         match_en;

    wire        tx_en       = phy_ctrl[0];
    wire        rx_en       = phy_ctrl[1];
    assign      pipe_tx_en  = phy_ctrl[6];
    assign      pipe_rx_en  = phy_ctrl[7];

    wire [7:0]  match_val   = match_cfg[7:0];
    wire [7:0]  match_mask  = match_cfg[15:8];

    // Sticky status flags
    reg         sync_hit;
    reg         tx_draining;
    reg         tx_first_bit;
    reg         tx_last_bit;
    reg         stuff_err;
    reg         code_err;
    reg         se0_det;
    reg         rx_ovf;

    // ------------------------------------------------------------------
    // Write arbitration (core wins over host)
    // ------------------------------------------------------------------
    wire core_wr_dpll   = core_csr_wr && (core_csr_addr == 4'd3);
    wire host_wr_dpll   = host_csr_wr && (host_csr_addr == 4'd3) && !core_wr_dpll;
    wire core_wr_phy    = core_csr_wr && (core_csr_addr == 4'd4);
    wire host_wr_phy    = host_csr_wr && (host_csr_addr == 4'd4) && !core_wr_phy;
    wire core_wr_stuff  = core_csr_wr && (core_csr_addr == 4'd5);
    wire host_wr_stuff  = host_csr_wr && (host_csr_addr == 4'd5) && !core_wr_stuff;
    wire core_wr_ctrl   = core_csr_wr && (core_csr_addr == 4'd6);
    wire host_wr_ctrl   = host_csr_wr && (host_csr_addr == 4'd6) && !core_wr_ctrl;
    wire core_wr_match  = core_csr_wr && (core_csr_addr == 4'd7);
    wire host_wr_match  = host_csr_wr && (host_csr_addr == 4'd7) && !core_wr_match;

    wire core_wr_poly_lo  = core_csr_wr && (core_csr_addr == 4'd8);
    wire host_wr_poly_lo  = host_csr_wr && (host_csr_addr == 4'd8) && !core_wr_poly_lo;
    wire core_wr_poly_hi  = core_csr_wr && (core_csr_addr == 4'd9);
    wire host_wr_poly_hi  = host_csr_wr && (host_csr_addr == 4'd9) && !core_wr_poly_hi;
    wire core_wr_crc_lo   = core_csr_wr && (core_csr_addr == 4'd10);
    wire host_wr_crc_lo   = host_csr_wr && (host_csr_addr == 4'd10) && !core_wr_crc_lo;
    wire core_wr_crc_hi   = core_csr_wr && (core_csr_addr == 4'd11);
    wire host_wr_crc_hi   = host_csr_wr && (host_csr_addr == 4'd11) && !core_wr_crc_hi;

    wire core_wr_txdata = core_csr_wr && (core_csr_addr == 4'd12);
    wire host_wr_txdata = host_csr_wr && (host_csr_addr == 4'd12);
    wire core_wr_rxdata = core_csr_wr && (core_csr_addr == 4'd13);
    wire host_wr_rxdata = host_csr_wr && (host_csr_addr == 4'd13);

    wire core_rd_rxdata = core_csr_rd && (core_csr_addr == 4'd13);
    wire host_rd_rxdata = host_csr_rd && (host_csr_addr == 4'd13);

    wire phy_rst_pulse  = (core_wr_ctrl && core_csr_wdata[2]) || (host_wr_ctrl && host_csr_wdata[2]);
    wire tx_flush_pulse = (core_wr_ctrl && core_csr_wdata[3]) || (host_wr_ctrl && host_csr_wdata[3]);
    wire rx_flush_pulse = (core_wr_ctrl && core_csr_wdata[4]) || (host_wr_ctrl && host_csr_wdata[4]);
    wire clr_err_pulse  = (core_wr_ctrl && core_csr_wdata[5]) || (host_wr_ctrl && host_csr_wdata[5]);

    assign clr_late = clr_err_pulse;

    // ------------------------------------------------------------------
    // FIFOs (4 x 16-bit)
    // ------------------------------------------------------------------
    reg [15:0] tx_mem [0:3];
    reg [1:0]  tx_wptr, tx_rptr;
    reg [2:0]  tx_count;

    reg [15:0] rx_mem [0:3];
    reg [1:0]  rx_wptr, rx_rptr;
    reg [2:0]  rx_count;

    wire tx_empty = (tx_count == 3'd0);
    wire tx_full  = (tx_count == 3'd4);
    wire rx_empty = (rx_count == 3'd0);
    wire rx_full  = (rx_count == 3'd4);

    assign rx_head = rx_empty ? 16'd0 : rx_mem[rx_rptr];

    // ------------------------------------------------------------------
    // DPLL parameters
    // ------------------------------------------------------------------
    wire [11:0] eff_period = (dpll_cfg[15:4] == 12'd0) ? 12'd1 : dpll_cfg[15:4];
    wire [11:0] base_limit = eff_period - 12'd1;
    wire [3:0]  dpll_frac  = dpll_cfg[3:0];

    // ------------------------------------------------------------------
    // TX State
    // ------------------------------------------------------------------
    reg        tx_active;
    reg [15:0] tx_shift;
    reg [4:0]  tx_bit_cnt;
    reg [11:0] tx_cnt;
    reg [11:0] tx_limit;
    reg [3:0]  tx_frac_acc;
    reg [1:0]  tx_phase;     // 0, 1 (and 2 for PWM-3slot)
    reg        tx_nrzi_state;
    reg [3:0]  tx_run_cnt;
    reg        tx_stuff_pend;
    reg        tx_out_val;
    reg        tx_sclk_val;
    reg        tx_pop_en;

    // ------------------------------------------------------------------
    // RX State
    // ------------------------------------------------------------------
    reg [15:0] rx_shift;
    reg [4:0]  rx_bit_cnt;
    reg [11:0] rx_cnt;
    reg [11:0] rx_limit;
    reg [3:0]  rx_frac_acc;
    reg [1:0]  rx_phase;
    reg        rx_h0;
    reg        rx_locked;
    reg        rx_nrzi_prev;
    reg        rx_last_bit;
    reg [3:0]  rx_run_cnt;
    reg        rx_skip_stuff;
    reg [7:0]  match_win;
    reg        rx_push_en;
    reg [15:0] rx_push_data;

    // Helper: incoming RX line level
    wire rx_line_raw = diff_rx ? pin_in[0] : (rx_on_p0 ? pin_in[0] : pin_in[2]);
    wire se0_active  = diff_rx && rx_en && !pin_in[0] && !pin_in[1];
    wire rx_edge     = diff_rx ? (pin_rise[0] || pin_fall[0]) :
                       (rx_on_p0 ? (pin_rise[0] || pin_fall[0]) : (pin_rise[2] || pin_fall[2]));
    wire ext_clk_edge = pin_rise[1] || pin_fall[1];

    // SPI clock polarity/phase edges for external clock (SYNC_MODE == 3)
    wire ext_sample_edge = (cpol ^ cpha) ? pin_fall[1] : pin_rise[1];
    wire ext_shift_edge  = (cpol ^ cpha) ? pin_rise[1] : pin_fall[1];

    // TX bit selection
    wire tx_curr_bit = lsb_first ? tx_shift[0] : tx_shift[word_bits];
    wire tx_bit_to_send = tx_stuff_pend ? (stuff_mode ? ~tx_last_bit : 1'b0) : tx_curr_bit;

    // CRC engine signals
    reg         tx_crc_step_en;
    reg         tx_crc_step_bit;
    reg         rx_crc_step_en;
    reg         rx_crc_step_bit;

    wire [31:0] crc_poly;
    wire [31:0] crc_state;

    wire crc_any_step_en  = crc_step_en || tx_crc_step_en || rx_crc_step_en;
    wire crc_any_step_bit = crc_step_en ? crc_step_bit :
                            tx_crc_step_en ? tx_crc_step_bit : rx_crc_step_bit;

    wire crc_wr_poly_lo  = core_wr_poly_lo  || host_wr_poly_lo;
    wire crc_wr_poly_hi  = core_wr_poly_hi  || host_wr_poly_hi;
    wire crc_wr_state_lo = core_wr_crc_lo   || host_wr_crc_lo;
    wire crc_wr_state_hi = core_wr_crc_hi   || host_wr_crc_hi;
    wire [15:0] crc_wdata = (core_wr_poly_lo || core_wr_poly_hi || core_wr_crc_lo || core_wr_crc_hi)
                            ? core_csr_wdata : host_csr_wdata;

    crc_engine u_crc (
        .clk        (clk),
        .rst_n      (rst_n),
        .soft_rst   (soft_rst),
        .crc_dir    (crc_dir),
        .crc_width  (crc_width),
        .step_en    (crc_any_step_en),
        .step_bit   (crc_any_step_bit),
        .wr_poly_lo (crc_wr_poly_lo),
        .wr_poly_hi (crc_wr_poly_hi),
        .wr_state_lo(crc_wr_state_lo),
        .wr_state_hi(crc_wr_state_hi),
        .wdata      (crc_wdata),
        .poly       (crc_poly),
        .state      (crc_state)
    );

    // ------------------------------------------------------------------
    // Status & CSR Reads
    // ------------------------------------------------------------------
    wire tx_busy = tx_active || !tx_empty;

    assign phy_status = {
        rx_ovf,
        se0_det,
        code_err,
        stuff_err,
        sync_hit,
        rx_full,
        rx_empty,
        tx_empty,
        tx_full,
        tx_busy
    };

    wire [15:0] csr6_read = {
        rx_count,
        late_flag,
        rx_ovf,
        se0_det,
        code_err,
        stuff_err,
        sync_hit,
        rx_full,
        rx_empty,
        tx_empty,
        tx_full,
        tx_busy,
        rx_en,
        tx_en
    };

    reg [15:0] core_csr_rdata_r;
    reg [15:0] host_csr_rdata_r;

    always @* begin
        case (core_csr_addr)
            4'd3:    core_csr_rdata_r = dpll_cfg;
            4'd4:    core_csr_rdata_r = phy_cfg;
            4'd5:    core_csr_rdata_r = {1'b0, match_en, stuff_cfg[13:0]};
            4'd6:    core_csr_rdata_r = csr6_read;
            4'd7:    core_csr_rdata_r = match_cfg;
            4'd8:    core_csr_rdata_r = crc_poly[15:0];
            4'd9:    core_csr_rdata_r = crc_poly[31:16];
            4'd10:   core_csr_rdata_r = crc_state[15:0];
            4'd11:   core_csr_rdata_r = crc_state[31:16];
            4'd12:   core_csr_rdata_r = {13'd0, tx_count};
            4'd13:   core_csr_rdata_r = rx_head;
            default: core_csr_rdata_r = 16'd0;
        endcase
    end

    always @* begin
        case (host_csr_addr)
            4'd3:    host_csr_rdata_r = dpll_cfg;
            4'd4:    host_csr_rdata_r = phy_cfg;
            4'd5:    host_csr_rdata_r = {1'b0, match_en, stuff_cfg[13:0]};
            4'd6:    host_csr_rdata_r = csr6_read;
            4'd7:    host_csr_rdata_r = match_cfg;
            4'd8:    host_csr_rdata_r = crc_poly[15:0];
            4'd9:    host_csr_rdata_r = crc_poly[31:16];
            4'd10:   host_csr_rdata_r = crc_state[15:0];
            4'd11:   host_csr_rdata_r = crc_state[31:16];
            4'd12:   host_csr_rdata_r = {13'd0, tx_count};
            4'd13:   host_csr_rdata_r = rx_head;
            default: host_csr_rdata_r = 16'd0;
        endcase
    end

    assign core_csr_rdata = core_csr_rdata_r;
    assign host_csr_rdata = host_csr_rdata_r;

    // ------------------------------------------------------------------
    // Pin Ownership & Output Drive
    // ------------------------------------------------------------------
    assign phy_p0_drv = tx_en || ((pin_drive == 2'd2) && force_se0);
    assign phy_p1_drv = ((pin_drive == 2'd2) && (tx_en || force_se0)) ||
                        ((pin_drive == 2'd3) && tx_en);

    // TX output value is registered (tx_out_val) to align with the 1-cycle launch latency.

    reg p0_val_r, p0_oe_r, p1_val_r, p1_oe_r;
    always @* begin
        p0_val_r = 1'b0;
        p0_oe_r  = 1'b0;
        p1_val_r = 1'b0;
        p1_oe_r  = 1'b0;

        if ((pin_drive == 2'd2) && force_se0) begin
            p0_val_r = 1'b0;
            p0_oe_r  = 1'b1;
            p1_val_r = 1'b0;
            p1_oe_r  = 1'b1;
        end else if (tx_en && !tx_active) begin
            if (pin_drive == 2'd1) begin
                p0_val_r = 1'b0;
                p0_oe_r  = ~idle_p0;
            end else begin
                p0_val_r = idle_p0;
                p0_oe_r  = 1'b1;
            end

            if (pin_drive == 2'd2) begin
                p1_val_r = ~idle_p0;
                p1_oe_r  = 1'b1;
            end else if (pin_drive == 2'd3) begin
                p1_val_r = cpol;
                p1_oe_r  = 1'b1;
            end
        end else if (tx_en && tx_active) begin
            if (pin_drive == 2'd1) begin
                p0_val_r = 1'b0;
                p0_oe_r  = ~tx_out_val;
            end else begin
                p0_val_r = tx_out_val;
                p0_oe_r  = 1'b1;
            end

            if (pin_drive == 2'd2) begin
                p1_val_r = ~tx_out_val;
                p1_oe_r  = 1'b1;
            end else if (pin_drive == 2'd3) begin
                p1_val_r = tx_sclk_val;
                p1_oe_r  = 1'b1;
            end
        end
    end

    assign phy_p0_val = p0_val_r;
    assign phy_p0_oe  = p0_oe_r;
    assign phy_p1_val = p1_val_r;
    assign phy_p1_oe  = p1_oe_r;

    // ------------------------------------------------------------------
    // FIFO Push/Pop Arbitration (combinational)
    // ------------------------------------------------------------------
    wire        tx_push_req = core_wr_txdata || tx_ext_push || host_wr_txdata;
    wire [15:0] tx_push_dat = core_wr_txdata ? core_csr_wdata :
                              tx_ext_push    ? tx_ext_data    : host_csr_wdata;
    wire        tx_do_push  = tx_push_req && (tx_count < 3'd4);
    wire        tx_do_pop   = tx_pop_en   && (tx_count > 3'd0);

    wire        rx_pop_req  = core_rd_rxdata || rx_pipe_pop || host_rd_rxdata;
    wire        rx_do_pop   = rx_pop_req && (rx_count > 3'd0);
    wire        rx_csr_push = core_wr_rxdata || host_wr_rxdata;
    wire [15:0] rx_csr_dat  = core_wr_rxdata ? core_csr_wdata : host_csr_wdata;
    wire        rx_any_push = (rx_push_en && !se0_active) || rx_csr_push;
    wire [15:0] rx_any_dat  = rx_push_en ? rx_push_data : rx_csr_dat;
    wire        rx_do_push  = rx_any_push && (rx_count < 3'd4);

    // ------------------------------------------------------------------
    // Sequential Logic: CSRs, FIFOs, TX DPLL, RX CDR
    // ------------------------------------------------------------------
    reg [7:0] match_win_next;
    reg [3:0] tx_next_frac;
    reg [11:0] tx_next_limit;
    reg [3:0] rx_next_frac;
    reg [11:0] rx_next_limit;
    reg       rx_bit_decoded;
    reg       rx_bit_valid;
    reg       tx_advance_bit;
    reg       tx_next_out;
    reg       rx_skip_this;

    always @(posedge clk) begin
        tx_crc_step_en  <= 1'b0;
        tx_crc_step_bit <= 1'b0;
        rx_crc_step_en  <= 1'b0;
        rx_crc_step_bit <= 1'b0;
        tx_pop_en       <= 1'b0;
        rx_push_en      <= 1'b0;
        rx_push_data    <= 16'd0;

        if (!rst_n || soft_rst) begin
            dpll_cfg      <= 16'h0010;
            phy_cfg       <= 16'h0000;
            stuff_cfg     <= 16'h0000;
            phy_ctrl      <= 8'h00;
            match_cfg     <= 16'h0000;
            match_en      <= 1'b0;
            sync_hit      <= 1'b0;
            stuff_err     <= 1'b0;
            code_err      <= 1'b0;
            se0_det       <= 1'b0;
            rx_ovf        <= 1'b0;

            tx_wptr       <= 2'd0;
            tx_rptr       <= 2'd0;
            tx_count      <= 3'd0;
            rx_wptr       <= 2'd0;
            rx_rptr       <= 2'd0;
            rx_count      <= 3'd0;

            tx_active     <= 1'b0;
            tx_draining   <= 1'b0;
            tx_first_bit  <= 1'b0;
            tx_last_bit   <= 1'b0;
            tx_shift      <= 16'd0;
            tx_bit_cnt    <= 5'd0;
            tx_cnt        <= 12'd0;
            tx_limit      <= 12'd0;
            tx_frac_acc   <= 4'd0;
            tx_phase      <= 2'd0;
            tx_nrzi_state <= 1'b0;
            tx_run_cnt    <= 4'd0;
            tx_stuff_pend <= 1'b0;
            tx_out_val    <= 1'b0;
            tx_sclk_val   <= 1'b0;

            rx_shift      <= 16'd0;
            rx_bit_cnt    <= 5'd0;
            rx_cnt        <= 12'd0;
            rx_limit      <= 12'd0;
            rx_frac_acc   <= 4'd0;
            rx_phase      <= 1'b0;
            rx_h0         <= 1'b0;
            rx_locked     <= 1'b0;
            rx_nrzi_prev  <= 1'b0;
            rx_run_cnt    <= 4'd0;
            rx_skip_stuff <= 1'b0;
            match_win     <= 8'd0;
        end else begin
            // CSR writes
            if (core_wr_dpll)  dpll_cfg  <= core_csr_wdata;
            else if (host_wr_dpll) dpll_cfg <= host_csr_wdata;

            if (core_wr_phy)   phy_cfg   <= core_csr_wdata;
            else if (host_wr_phy) phy_cfg <= host_csr_wdata;

            if (core_wr_stuff) begin
                stuff_cfg <= core_csr_wdata & 16'h7FFF;
                match_en  <= core_csr_wdata[14];
            end else if (host_wr_stuff) begin
                stuff_cfg <= host_csr_wdata & 16'h7FFF;
                match_en  <= host_csr_wdata[14];
            end

            if (core_wr_ctrl) begin
                phy_ctrl[1:0] <= core_csr_wdata[1:0];
                phy_ctrl[7:6] <= core_csr_wdata[7:6];
            end else if (host_wr_ctrl) begin
                phy_ctrl[1:0] <= host_csr_wdata[1:0];
                phy_ctrl[7:6] <= host_csr_wdata[7:6];
            end

            if (core_wr_match) match_cfg <= core_csr_wdata;
            else if (host_wr_match) match_cfg <= host_csr_wdata;

            if (clr_err_pulse) begin
                sync_hit  <= 1'b0;
                stuff_err <= 1'b0;
                code_err  <= 1'b0;
                se0_det   <= 1'b0;
                rx_ovf    <= 1'b0;
            end

            // TX FIFO
            if (tx_flush_pulse) begin
                tx_wptr  <= 2'd0;
                tx_rptr  <= 2'd0;
                tx_count <= 3'd0;
            end else begin
                if (tx_do_push) begin
                    tx_mem[tx_wptr] <= tx_push_dat;
                    tx_wptr         <= tx_wptr + 2'd1;
                end
                if (tx_do_pop) begin
                    tx_rptr <= tx_rptr + 2'd1;
                end
                case ({tx_do_push, tx_do_pop})
                    2'b10: tx_count <= tx_count + 3'd1;
                    2'b01: tx_count <= tx_count - 3'd1;
                    default: tx_count <= tx_count;
                endcase
            end

            // RX FIFO
            if (rx_flush_pulse) begin
                rx_wptr  <= 2'd0;
                rx_rptr  <= 2'd0;
                rx_count <= 3'd0;
            end else begin
                if (rx_do_push) begin
                    rx_mem[rx_wptr] <= rx_any_dat;
                    rx_wptr         <= rx_wptr + 2'd1;
                end else if (rx_any_push && (rx_count == 3'd4)) begin
                    rx_ovf <= 1'b1;
                end
                if (rx_do_pop) begin
                    rx_rptr <= rx_rptr + 2'd1;
                end
                case ({rx_do_push, rx_do_pop})
                    2'b10: rx_count <= rx_count + 3'd1;
                    2'b01: rx_count <= rx_count - 3'd1;
                    default: rx_count <= rx_count;
                endcase
            end

            // PHY_RST resets DPLL/shift/stuffer/matcher state
            if (phy_rst_pulse) begin
                tx_active     <= 1'b0;
                tx_draining   <= 1'b0;
                tx_first_bit  <= 1'b0;
                tx_shift      <= 16'd0;
                tx_bit_cnt    <= 5'd0;
                tx_cnt        <= 12'd0;
                tx_limit      <= base_limit;
                tx_frac_acc   <= 4'd0;
                tx_phase      <= 2'd0;
                tx_nrzi_state <= 1'b0;
                tx_run_cnt    <= 4'd0;
                tx_stuff_pend <= 1'b0;
                tx_out_val    <= 1'b0;
                tx_sclk_val   <= cpol;

                rx_shift      <= 16'd0;
                rx_bit_cnt    <= 5'd0;
                rx_cnt        <= 12'd0;
                rx_limit      <= base_limit;
                rx_frac_acc   <= 4'd0;
                rx_phase      <= 2'd0;
                rx_h0         <= 1'b0;
                rx_locked     <= 1'b0;
                rx_nrzi_prev  <= 1'b0;
                rx_last_bit   <= 1'b0;
                rx_run_cnt    <= 4'd0;
                rx_skip_stuff <= 1'b0;
                match_win     <= 8'd0;
            end else begin
                // --------------------------------------------------
                // TX Engine
                // --------------------------------------------------
                if (!tx_en) begin
                    tx_active     <= 1'b0;
                    tx_draining   <= 1'b0;
                    tx_first_bit  <= 1'b0;
                    tx_cnt        <= 12'd0;
                    tx_limit      <= base_limit;
                    tx_frac_acc   <= 4'd0;
                    tx_phase      <= 2'd0;
                    tx_run_cnt    <= 4'd0;
                    tx_stuff_pend <= 1'b0;
                    tx_sclk_val   <= cpol;
                end else if (tx_draining) begin
                    tx_draining <= 1'b0;
                    tx_active   <= 1'b0;
                end else if (!tx_active) begin
                    tx_sclk_val <= cpol;
                    if (!tx_empty) begin
                        tx_active     <= 1'b1;
                        tx_first_bit  <= 1'b1;
                        tx_sclk_val   <= (pin_drive == 2'd3) ? (cpha ? ~cpol : cpol) : cpol;
                        tx_shift      <= tx_mem[tx_rptr];
                        tx_pop_en     <= 1'b1;
                        tx_bit_cnt    <= {1'b0, word_bits} + 5'd1;
                        tx_cnt        <= 12'd0;
                        tx_limit      <= base_limit;
                        tx_frac_acc   <= 4'd0;
                        tx_phase      <= 2'd0;
                        tx_nrzi_state <= idle_p0;
                        tx_stuff_pend <= 1'b0;
                        tx_run_cnt    <= 4'd0;
                        case (line_mode)
                            3'd0:    tx_out_val <= (lsb_first ? tx_mem[tx_rptr][0] : tx_mem[tx_rptr][word_bits]) ^ (((pin_drive == 2'd3) || (sync_mode == 2'd3)) ? 1'b0 : cpol);
                            3'd1: begin
                                tx_next_out = (lsb_first ? tx_mem[tx_rptr][0] : tx_mem[tx_rptr][word_bits]) ? idle_p0 : ~idle_p0;
                                tx_nrzi_state <= tx_next_out;
                                tx_out_val    <= tx_next_out;
                            end
                            3'd2: begin
                                tx_next_out = (lsb_first ? tx_mem[tx_rptr][0] : tx_mem[tx_rptr][word_bits]) ? ~idle_p0 : idle_p0;
                                tx_nrzi_state <= tx_next_out;
                                tx_out_val    <= tx_next_out;
                            end
                            3'd3:    tx_out_val <= (~(lsb_first ? tx_mem[tx_rptr][0] : tx_mem[tx_rptr][word_bits])) ^ cpol;
                            3'd4: begin
                                tx_next_out = ~idle_p0;
                                tx_nrzi_state <= tx_next_out;
                                tx_out_val    <= tx_next_out;
                            end
                            3'd5:    tx_out_val <= 1'b1 ^ cpol;
                            default: tx_out_val <= (lsb_first ? tx_mem[tx_rptr][0] : tx_mem[tx_rptr][word_bits]) ^ ((pin_drive == 2'd3) ? 1'b0 : cpol);
                        endcase
                    end
                end else begin
                    if (sync_mode == 2'd3) begin
                        // External clock mode on P1
                        if (ext_shift_edge) begin
                            if (!tx_stuff_pend && auto_crc_tx) begin
                                tx_crc_step_en  <= 1'b1;
                                tx_crc_step_bit <= tx_curr_bit;
                            end
                            if (tx_stuff_pend) begin
                                tx_stuff_pend <= 1'b0;
                                tx_run_cnt    <= 4'd0;
                                tx_out_val    <= tx_curr_bit;
                            end else begin
                                if (stuff_len != 4'd0 && (tx_curr_bit == ~stuff_mode)) begin
                                    if (tx_run_cnt + 4'd1 >= stuff_len) begin
                                        tx_stuff_pend <= 1'b1;
                                        tx_run_cnt    <= 4'd0;
                                    end else begin
                                        tx_run_cnt <= tx_run_cnt + 4'd1;
                                    end
                                end else begin
                                    tx_run_cnt <= 4'd0;
                                end
                                if (tx_bit_cnt == 5'd1) begin
                                    if (!tx_empty) begin
                                        tx_shift   <= tx_mem[tx_rptr];
                                        tx_pop_en  <= 1'b1;
                                        tx_bit_cnt <= {1'b0, word_bits} + 5'd1;
                                        tx_out_val <= lsb_first ? tx_mem[tx_rptr][0] : tx_mem[tx_rptr][word_bits];
                                    end else begin
                                        tx_active  <= 1'b0;
                                        tx_bit_cnt <= 5'd0;
                                    end
                                end else begin
                                    tx_shift   <= lsb_first ? {1'b0, tx_shift[15:1]} : {tx_shift[14:0], 1'b0};
                                    tx_bit_cnt <= tx_bit_cnt - 5'd1;
                                    tx_out_val <= lsb_first ? tx_shift[1] : tx_shift[word_bits - 4'd1];
                                end
                            end
                        end
                    end else begin
                        // Internal fractional half-bit DPLL
                        if (tx_cnt == 12'd0) begin
                            if (tx_first_bit) begin
                                tx_first_bit <= 1'b0;
                            end else begin
                            // Start of half-bit: drive line
                            case (line_mode)
                                3'd0: tx_out_val <= tx_bit_to_send ^ (((pin_drive == 2'd3) || (sync_mode == 2'd3)) ? 1'b0 : cpol); // NRZ
                                3'd1: begin // NRZI-0
                                    if (tx_phase == 2'd0) begin
                                        tx_next_out = tx_bit_to_send ? tx_nrzi_state : ~tx_nrzi_state;
                                        tx_nrzi_state <= tx_next_out;
                                        tx_out_val    <= tx_next_out;
                                    end
                                end
                                3'd2: begin // NRZI-1
                                    if (tx_phase == 2'd0) begin
                                        tx_next_out = tx_bit_to_send ? ~tx_nrzi_state : tx_nrzi_state;
                                        tx_nrzi_state <= tx_next_out;
                                        tx_out_val    <= tx_next_out;
                                    end
                                end
                                3'd3: begin // Manchester
                                    tx_out_val <= ((tx_phase == 2'd0) ? ~tx_bit_to_send : tx_bit_to_send) ^ cpol;
                                end
                                3'd4: begin // Diff-Manchester: sym0=~st, sym1=(e==0)?st:sym0
                                    if (tx_phase == 2'd0) begin
                                        tx_next_out = ~tx_nrzi_state;
                                        tx_nrzi_state <= tx_next_out;
                                        tx_out_val    <= tx_next_out;
                                    end else begin
                                        tx_next_out = tx_bit_to_send ? tx_nrzi_state : ~tx_nrzi_state;
                                        tx_nrzi_state <= tx_next_out;
                                        tx_out_val    <= tx_next_out;
                                    end
                                end
                                3'd5: begin // PWM-3slot
                                    if (tx_phase == 2'd0)      tx_out_val <= 1'b1 ^ cpol;
                                    else if (tx_phase == 2'd1) tx_out_val <= tx_bit_to_send ^ cpol;
                                    else                       tx_out_val <= 1'b0 ^ cpol;
                                end
                                default: tx_out_val <= tx_bit_to_send ^ ((pin_drive == 2'd3) ? 1'b0 : cpol);
                            endcase

                            // SPI clock generation when PIN_DRIVE == 3
                            if (pin_drive == 2'd3) begin
                                tx_sclk_val <= (tx_phase == 2'd0) ? (cpha ? ~cpol : cpol) : (cpha ? cpol : ~cpol);
                            end
                            end
                        end

                        if (tx_cnt >= tx_limit) begin
                            tx_cnt <= 12'd0;
                            // Fractional accumulator
                            tx_next_frac  = tx_frac_acc + dpll_frac;
                            tx_next_limit = base_limit + ((tx_next_frac < tx_frac_acc) ? 12'd1 : 12'd0);
                            tx_frac_acc   <= tx_next_frac;
                            tx_limit      <= tx_next_limit;

                            tx_advance_bit = 1'b0;
                            if (line_mode == 3'd5) begin
                                if (tx_phase == 2'd2) begin
                                    tx_phase       <= 2'd0;
                                    tx_advance_bit = 1'b1;
                                end else begin
                                    tx_phase <= tx_phase + 2'd1;
                                end
                            end else begin
                                if (tx_phase == 2'd1) begin
                                    tx_phase       <= 2'd0;
                                    tx_advance_bit = 1'b1;
                                end else begin
                                    tx_phase <= 2'd1;
                                end
                            end

                            if (tx_advance_bit) begin
                                if (tx_stuff_pend) begin
                                    tx_stuff_pend <= 1'b0;
                                    tx_run_cnt    <= 4'd0;
                                end else begin
                                    if (auto_crc_tx && !crc_step_en) begin
                                        tx_crc_step_en  <= 1'b1;
                                        tx_crc_step_bit <= tx_curr_bit;
                                    end
                                    if (stuff_len != 4'd0) begin
                                        if (!stuff_mode) begin
                                            if (tx_curr_bit == 1'b1) begin
                                                if (tx_run_cnt + 4'd1 >= stuff_len) begin
                                                    tx_stuff_pend <= 1'b1;
                                                    tx_run_cnt    <= 4'd0;
                                                end else begin
                                                    tx_run_cnt <= tx_run_cnt + 4'd1;
                                                end
                                            end else begin
                                                tx_run_cnt <= 4'd0;
                                            end
                                        end else begin
                                            if ((tx_run_cnt != 4'd0) && (tx_curr_bit == tx_last_bit)) begin
                                                if (tx_run_cnt + 4'd1 >= stuff_len) begin
                                                    tx_stuff_pend <= 1'b1;
                                                    tx_run_cnt    <= 4'd0;
                                                end else begin
                                                    tx_run_cnt <= tx_run_cnt + 4'd1;
                                                end
                                            end else begin
                                                tx_last_bit <= tx_curr_bit;
                                                tx_run_cnt  <= 4'd1;
                                            end
                                        end
                                    end else begin
                                        tx_run_cnt <= 4'd0;
                                    end

                                    if (tx_bit_cnt == 5'd1) begin
                                        if (!tx_empty) begin
                                            tx_shift   <= tx_mem[tx_rptr];
                                            tx_pop_en  <= 1'b1;
                                            tx_bit_cnt <= {1'b0, word_bits} + 5'd1;
                                        end else begin
                                            tx_draining <= 1'b1;
                                            tx_bit_cnt  <= 5'd0;
                                        end
                                    end else begin
                                        tx_shift   <= lsb_first ? {1'b0, tx_shift[15:1]} : {tx_shift[14:0], 1'b0};
                                        tx_bit_cnt <= tx_bit_cnt - 5'd1;
                                    end
                                end
                            end
                        end else begin
                            tx_cnt <= tx_cnt + 12'd1;
                        end
                    end
                end

                // --------------------------------------------------
                // RX Engine
                // --------------------------------------------------
                if (se0_active) begin
                    se0_det <= 1'b1;
                end else if (!rx_en) begin
                    rx_cnt        <= 12'd0;
                    rx_limit      <= base_limit;
                    rx_frac_acc   <= 4'd0;
                    rx_phase      <= 2'd0;
                    rx_locked     <= 1'b0;
                    rx_last_bit   <= 1'b0;
                    rx_run_cnt    <= 4'd0;
                    rx_skip_stuff <= 1'b0;
                end else begin
                    rx_bit_valid   = 1'b0;
                    rx_bit_decoded = 1'b0;

                    if (sync_mode == 2'd3) begin
                        // External clock on P1
                        if (ext_sample_edge) begin
                            rx_bit_valid   = 1'b1;
                            rx_bit_decoded = rx_line_raw;
                        end
                    end else if (sync_mode == 2'd2) begin
                        // Manchester mid-bit window-locked CDR
                        if (!rx_locked && rx_edge) begin
                            rx_locked   <= 1'b1;
                            rx_phase    <= 2'd1;
                            rx_limit    <= base_limit;
                            rx_frac_acc <= 4'd0;
                            rx_cnt      <= (base_limit > 12'd0) ? 12'd1 : 12'd0;
                        end else if (rx_locked && rx_edge && (((rx_phase == 2'd0) && (rx_cnt > (rx_limit >> 1))) || ((rx_phase == 2'd1) && (rx_cnt <= (rx_limit >> 1))))) begin
                            rx_phase    <= 2'd1;
                            rx_limit    <= base_limit;
                            rx_frac_acc <= 4'd0;
                            rx_cnt      <= (base_limit > 12'd0) ? 12'd1 : 12'd0;
                        end else begin
                            // Mid-tick sample
                            if (rx_cnt == (rx_limit >> 1)) begin
                                if (rx_phase == 2'd0) begin
                                    rx_h0 <= rx_line_raw;
                                end else begin
                                    if (rx_h0 == rx_line_raw) begin
                                        code_err <= 1'b1;
                                    end
                                    rx_bit_valid   = 1'b1;
                                    rx_bit_decoded = rx_line_raw ^ cpol;
                                end
                            end

                            if (rx_cnt >= rx_limit) begin
                                rx_cnt        <= 12'd0;
                                rx_next_frac  = rx_frac_acc + dpll_frac;
                                rx_next_limit = base_limit + ((rx_next_frac < rx_frac_acc) ? 12'd1 : 12'd0);
                                rx_frac_acc   <= rx_next_frac;
                                rx_limit      <= rx_next_limit;
                                rx_phase      <= {1'b0, ~rx_phase[0]};
                            end else begin
                                rx_cnt <= rx_cnt + 12'd1;
                            end
                        end
                    end else begin
                        // SYNC_MODE 0 (free-run) or 1 (edge-reset)
                        if ((sync_mode == 2'd1) && rx_edge) begin
                            rx_phase    <= 2'd0;
                            rx_limit    <= base_limit;
                            rx_frac_acc <= 4'd0;
                            rx_cnt      <= (base_limit > 12'd0) ? 12'd1 : 12'd0;
                        end else if (rx_cnt >= rx_limit) begin
                            rx_cnt        <= 12'd0;
                            rx_next_frac  = rx_frac_acc + dpll_frac;
                            rx_next_limit = base_limit + ((rx_next_frac < rx_frac_acc) ? 12'd1 : 12'd0);
                            rx_frac_acc   <= rx_next_frac;
                            rx_limit      <= rx_next_limit;

                            if (line_mode == 3'd5) begin
                                // PWM-3slot: sample middle slot (phase 1)
                                if (rx_phase == 2'd1) begin
                                    rx_bit_valid   = 1'b1;
                                    rx_bit_decoded = rx_line_raw ^ cpol;
                                end
                                rx_phase <= (rx_phase == 2'd2) ? 2'd0 : (rx_phase + 2'd1);
                            end else begin
                                if (rx_phase == 2'd0) begin
                                    rx_bit_valid = (line_mode != 3'd4);
                                    case (line_mode)
                                        3'd1: begin // NRZI-0
                                            rx_bit_decoded = (rx_line_raw == rx_nrzi_prev) ? 1'b1 : 1'b0;
                                            rx_nrzi_prev   <= rx_line_raw;
                                        end
                                        3'd2: begin // NRZI-1
                                            rx_bit_decoded = (rx_line_raw != rx_nrzi_prev) ? 1'b1 : 1'b0;
                                            rx_nrzi_prev   <= rx_line_raw;
                                        end
                                        3'd4: begin // Diff-Manchester phase 0
                                            rx_h0 <= rx_line_raw;
                                        end
                                        default: begin // NRZ
                                            rx_bit_decoded = rx_line_raw ^ (((pin_drive == 2'd3) || (sync_mode == 2'd3)) ? 1'b0 : cpol);
                                        end
                                    endcase
                                end else if (line_mode == 3'd4) begin
                                    rx_bit_valid   = 1'b1;
                                    rx_bit_decoded = (rx_line_raw == rx_h0) ? 1'b1 : 1'b0;
                                end
                                rx_phase <= {1'b0, ~rx_phase[0]};
                            end
                        end else begin
                            rx_cnt <= rx_cnt + 12'd1;
                        end
                    end

                    // Process decoded RX bit
                    if (rx_bit_valid) begin
                        if (match_en) begin
                            match_win_next = lsb_first ? {rx_bit_decoded, match_win[7:1]} : {match_win[6:0], rx_bit_decoded};
                            match_win <= match_win_next;
                            if ((match_win_next & match_mask) == (match_val & match_mask)) begin
                                sync_hit   <= 1'b1;
                                match_en   <= 1'b0;
                                rx_bit_cnt <= 5'd0;
                                rx_run_cnt <= 4'd0;
                            end
                        end else begin
                            rx_skip_this = 1'b0;
                            if (rx_skip_stuff) begin
                                rx_skip_stuff <= 1'b0;
                                rx_skip_this   = 1'b1;
                                if (rx_bit_decoded != (stuff_mode ? ~rx_last_bit : 1'b0)) begin
                                    stuff_err <= 1'b1;
                                end
                                rx_run_cnt <= 4'd0;
                            end else if (stuff_len != 4'd0) begin
                                if (!stuff_mode) begin
                                    if (rx_bit_decoded == 1'b1) begin
                                        if (rx_run_cnt + 4'd1 >= stuff_len) begin
                                            rx_skip_stuff <= 1'b1;
                                            rx_run_cnt    <= 4'd0;
                                        end else begin
                                            rx_run_cnt <= rx_run_cnt + 4'd1;
                                        end
                                    end else begin
                                        rx_run_cnt <= 4'd0;
                                    end
                                end else begin
                                    if ((rx_run_cnt != 4'd0) && (rx_bit_decoded == rx_last_bit)) begin
                                        if (rx_run_cnt + 4'd1 >= stuff_len) begin
                                            rx_skip_stuff <= 1'b1;
                                            rx_run_cnt    <= 4'd0;
                                        end else begin
                                            rx_run_cnt <= rx_run_cnt + 4'd1;
                                        end
                                    end else begin
                                        rx_last_bit <= rx_bit_decoded;
                                        rx_run_cnt  <= 4'd1;
                                    end
                                end
                            end

                            if (!rx_skip_this) begin
                                if (auto_crc_rx && !crc_step_en) begin
                                    rx_crc_step_en  <= 1'b1;
                                    rx_crc_step_bit <= rx_bit_decoded;
                                end

                                if (rx_bit_cnt == {1'b0, word_bits}) begin
                                    rx_push_en   <= !rx_flush_pulse;
                                    rx_push_data <= lsb_first ? ({rx_bit_decoded, rx_shift[15:1]} >> (4'd15 - word_bits))
                                                              : {rx_shift[14:0], rx_bit_decoded};
                                    rx_shift     <= 16'd0;
                                    rx_bit_cnt   <= 5'd0;
                                end else begin
                                    rx_shift   <= lsb_first ? {rx_bit_decoded, rx_shift[15:1]}
                                                            : {rx_shift[14:0], rx_bit_decoded};
                                    rx_bit_cnt <= rx_bit_cnt + 5'd1;
                                end
                            end
                        end
                    end
                end
            end
        end
    end

endmodule
`default_nettype wire
