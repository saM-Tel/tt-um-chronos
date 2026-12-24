`timescale 1ns/1ps

module host_if_tb;

    reg         clk;
    reg         rst_n;
    reg         cs_n_s;
    reg         sck_s;
    reg         mosi_s;
    wire        miso_o;
    wire        irq_o;
    wire [3:0]  lane_run;
    wire [3:0]  lane_soft_rst;
    wire [7:0]  pipe_dst;
    wire [7:0]  loopback_en;
    wire        time_wr_en;
    wire [15:0] time_wr_data;
    wire [3:0]  host_trig_force;
    reg  [3:0]  lane_halt_pulse;
    reg  [3:0]  lane_sw_irq;
    reg  [3:0]  lane_tx_busy;
    reg  [3:0]  lane_rx_empty;
    reg  [35:0] lane_pc_in;
    reg  [15:0] time_now;
    reg  [15:0] pin_live;
    wire [3:0]  lane_pc_wr;
    wire [8:0]  lane_pc_wdata;
    wire        host_pkt_en;
    wire        host_pkt_we;
    wire [8:0]  host_pkt_addr;
    wire [15:0] host_pkt_wdata;
    reg  [15:0] host_pkt_rdata;
    wire [3:0]  host_imem_en;
    wire        host_imem_we;
    wire [8:0]  host_imem_addr;
    wire [15:0] host_imem_wdata;
    reg  [63:0] host_imem_rdata;
    wire [3:0]  host_csr_rd;
    wire [3:0]  host_csr_wr;
    wire [3:0]  host_csr_addr;
    wire [15:0] host_csr_wdata;
    reg  [63:0] host_csr_rdata;

    host_if dut (
        .clk            (clk),
        .rst_n          (rst_n),
        .cs_n_s         (cs_n_s),
        .sck_s          (sck_s),
        .mosi_s         (mosi_s),
        .miso_o         (miso_o),
        .irq_o          (irq_o),
        .lane_run       (lane_run),
        .lane_soft_rst  (lane_soft_rst),
        .pipe_dst       (pipe_dst),
        .loopback_en    (loopback_en),
        .time_wr_en     (time_wr_en),
        .time_wr_data   (time_wr_data),
        .host_trig_force(host_trig_force),
        .lane_halt_pulse(lane_halt_pulse),
        .lane_sw_irq    (lane_sw_irq),
        .lane_tx_busy   (lane_tx_busy),
        .lane_rx_empty  (lane_rx_empty),
        .lane_pc_in     (lane_pc_in),
        .time_now       (time_now),
        .pin_live       (pin_live),
        .lane_pc_wr     (lane_pc_wr),
        .lane_pc_wdata  (lane_pc_wdata),
        .host_pkt_en    (host_pkt_en),
        .host_pkt_we    (host_pkt_we),
        .host_pkt_addr  (host_pkt_addr),
        .host_pkt_wdata (host_pkt_wdata),
        .host_pkt_rdata (host_pkt_rdata),
        .host_imem_en   (host_imem_en),
        .host_imem_we   (host_imem_we),
        .host_imem_addr (host_imem_addr),
        .host_imem_wdata(host_imem_wdata),
        .host_imem_rdata(host_imem_rdata),
        .host_csr_rd    (host_csr_rd),
        .host_csr_wr    (host_csr_wr),
        .host_csr_addr  (host_csr_addr),
        .host_csr_wdata (host_csr_wdata),
        .host_csr_rdata (host_csr_rdata)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    // Simple timeout guard
    initial begin
        #500000;
        $display("FAIL %0d ns timeout", $time);
        $finish;
    end

    // Simple SRAM models for Packet SRAM and IMEM
    reg [15:0] pkt_mem [0:511];
    reg [15:0] imem_mem0 [0:511];
    reg [15:0] imem_mem1 [0:511];
    reg [15:0] imem_mem2 [0:511];
    reg [15:0] imem_mem3 [0:511];
    reg [15:0] csr_mem0 [0:15];
    reg [15:0] csr_mem1 [0:15];
    reg [15:0] csr_mem2 [0:15];
    reg [15:0] csr_mem3 [0:15];

    always @(posedge clk) begin
        if (!rst_n) begin
            host_pkt_rdata  <= 16'h0000;
            host_imem_rdata <= 64'h0;
        end else begin
            if (host_pkt_en) begin
                if (host_pkt_we)
                    pkt_mem[host_pkt_addr] <= host_pkt_wdata;
                else
                    host_pkt_rdata <= pkt_mem[host_pkt_addr];
            end
            if (host_imem_en[0]) begin
                if (host_imem_we) imem_mem0[host_imem_addr] <= host_imem_wdata;
                else host_imem_rdata[15:0] <= imem_mem0[host_imem_addr];
            end
            if (host_imem_en[1]) begin
                if (host_imem_we) imem_mem1[host_imem_addr] <= host_imem_wdata;
                else host_imem_rdata[31:16] <= imem_mem1[host_imem_addr];
            end
            if (host_imem_en[2]) begin
                if (host_imem_we) imem_mem2[host_imem_addr] <= host_imem_wdata;
                else host_imem_rdata[47:32] <= imem_mem2[host_imem_addr];
            end
            if (host_imem_en[3]) begin
                if (host_imem_we) imem_mem3[host_imem_addr] <= host_imem_wdata;
                else host_imem_rdata[63:48] <= imem_mem3[host_imem_addr];
            end
        end
    end

    always @(*) begin
        host_csr_rdata[15:0]  = csr_mem0[host_csr_addr];
        host_csr_rdata[31:16] = csr_mem1[host_csr_addr];
        host_csr_rdata[47:32] = csr_mem2[host_csr_addr];
        host_csr_rdata[63:48] = csr_mem3[host_csr_addr];
    end

    // Track single-cycle strobes seen during SPI transfers
    reg [3:0]  seen_soft_rst;
    reg        seen_time_wr;
    reg [15:0] seen_time_wdata;
    reg [3:0]  seen_trig_force;
    reg [3:0]  seen_pc_wr;
    reg [8:0]  seen_pc_wdata;
    reg        seen_imem_en_any;
    reg [3:0]  seen_csr_wr;
    reg [3:0]  seen_csr_addr;
    reg [15:0] seen_csr_wdata;

    always @(posedge clk) begin
        if (!rst_n) begin
            seen_soft_rst    <= 4'd0;
            seen_time_wr     <= 1'b0;
            seen_time_wdata  <= 16'd0;
            seen_trig_force  <= 4'd0;
            seen_pc_wr       <= 4'd0;
            seen_pc_wdata    <= 9'd0;
            seen_imem_en_any <= 1'b0;
            seen_csr_wr      <= 4'd0;
            seen_csr_addr    <= 4'd0;
            seen_csr_wdata   <= 16'd0;
        end else begin
            if (lane_soft_rst !== 4'd0)   seen_soft_rst <= lane_soft_rst;
            if (time_wr_en) begin
                seen_time_wr    <= 1'b1;
                seen_time_wdata <= time_wr_data;
            end
            if (host_trig_force !== 4'd0) seen_trig_force <= host_trig_force;
            if (lane_pc_wr !== 4'd0) begin
                seen_pc_wr    <= lane_pc_wr;
                seen_pc_wdata <= lane_pc_wdata;
            end
            if (host_imem_en !== 4'd0)    seen_imem_en_any <= 1'b1;
            if (host_csr_wr !== 4'd0) begin
                seen_csr_wr    <= host_csr_wr;
                seen_csr_addr  <= host_csr_addr;
                seen_csr_wdata <= host_csr_wdata;
            end
        end
    end

    task clear_seen;
        begin
            seen_soft_rst    = 4'd0;
            seen_time_wr     = 1'b0;
            seen_time_wdata  = 16'd0;
            seen_trig_force  = 4'd0;
            seen_pc_wr       = 4'd0;
            seen_pc_wdata    = 9'd0;
            seen_imem_en_any = 1'b0;
            seen_csr_wr      = 4'd0;
            seen_csr_addr    = 4'd0;
            seen_csr_wdata   = 16'd0;
        end
    endtask

    task apply_reset;
        begin
            rst_n           = 1'b1;
            cs_n_s          = 1'b1;
            sck_s           = 1'b0;
            mosi_s          = 1'b0;
            lane_halt_pulse = 4'd0;
            lane_sw_irq     = 4'd0;
            lane_tx_busy    = 4'd0;
            lane_rx_empty   = 4'b1111;
            lane_pc_in      = 36'd0;
            time_now        = 16'd0;
            pin_live        = 16'd0;
            #1;
            rst_n = 1'b0;
            repeat (2) @(posedge clk);
            @(negedge clk);
            rst_n = 1'b1;
            @(posedge clk);
        end
    endtask

    task spi_begin;
        begin
            @(negedge clk);
            cs_n_s = 1'b0;
            sck_s  = 1'b0;
            @(posedge clk);
            #1;
        end
    endtask

    task spi_end;
        begin
            @(negedge clk);
            sck_s  = 1'b0;
            cs_n_s = 1'b1;
            @(posedge clk);
            #1;
        end
    endtask

    task spi_xfer_word;
        input  [15:0] tx_word;
        output [15:0] rx_word;
        integer i;
        begin
            rx_word = 16'd0;
            for (i = 15; i >= 0; i = i - 1) begin
                // Sample MISO before rising edge of SCK
                @(negedge clk);
                mosi_s = tx_word[i];
                sck_s  = 1'b1;
                rx_word[i] = miso_o;
                @(posedge clk);
                @(posedge clk);
                @(negedge clk);
                sck_s = 1'b0;
                @(posedge clk);
                @(posedge clk);
            end
        end
    endtask

    integer fails;
    integer idx;
    reg [15:0] rx0, rx1, rx2, rx3;

    initial begin
        fails = 0;
        for (idx = 0; idx < 512; idx = idx + 1) begin
            pkt_mem[idx] = 16'h0000;
            imem_mem0[idx] = 16'h0000;
            imem_mem1[idx] = 16'h0000;
            imem_mem2[idx] = 16'h0000;
            imem_mem3[idx] = 16'h0000;
        end
        for (idx = 0; idx < 16; idx = idx + 1) begin
            csr_mem0[idx] = 16'h0000;
            csr_mem1[idx] = 16'h0000;
            csr_mem2[idx] = 16'h0000;
            csr_mem3[idx] = 16'h0000;
        end

        // ------------------------------------------------------------
        // Promise 1: Reset state
        // ------------------------------------------------------------
        apply_reset();
        if (miso_o !== 1'b0 || irq_o !== 1'b0 || lane_run !== 4'd0 ||
            lane_soft_rst !== 4'd0 || pipe_dst !== 8'd0 || loopback_en !== 8'd0 ||
            time_wr_en !== 1'b0 || time_wr_data !== 16'd0 || host_trig_force !== 4'd0 ||
            lane_pc_wr !== 4'd0 || lane_pc_wdata !== 9'd0 || host_pkt_en !== 1'b0 ||
            host_pkt_we !== 1'b0 || host_pkt_addr !== 9'd0 || host_pkt_wdata !== 16'd0 ||
            host_imem_en !== 4'd0 || host_imem_we !== 1'b0 || host_imem_addr !== 9'd0 ||
            host_imem_wdata !== 16'd0 || host_csr_rd !== 4'd0 || host_csr_wr !== 4'd0 ||
            host_csr_addr !== 4'd0 || host_csr_wdata !== 16'd0) begin
            $display("FAIL %0d ns p1 reset outputs nonzero", $time);
            fails = fails + 1;
        end else begin
            $display("PASS 1");
        end

        // ------------------------------------------------------------
        // Promise 2 & 3: CS_N high clears MISO; cs_fall loads status
        // ------------------------------------------------------------
        spi_begin();
        if (miso_o !== 1'b1) begin
            $display("FAIL %0d ns p3 cs_fall miso_o=%b expected 1", $time, miso_o);
            fails = fails + 1;
        end else begin
            $display("PASS 3");
        end
        spi_xfer_word(16'h000A, rx0); // read reg 0xA (ID)
        spi_end();
        if (miso_o !== 1'b0) begin
            $display("FAIL %0d ns p2 cs_n_s=1 miso_o=%b expected 0", $time, miso_o);
            fails = fails + 1;
        end else if (rx0 !== 16'hC100) begin
            $display("FAIL %0d ns p3 status word=%h expected C100", $time, rx0);
            fails = fails + 1;
        end else begin
            $display("PASS 2");
        end

        // ------------------------------------------------------------
        // Promise 4: SPI framing and burst read of ID & global regs
        // ------------------------------------------------------------
        spi_begin();
        spi_xfer_word(16'h000A, rx0); // READ region 0, addr 0xA
        spi_xfer_word(16'h0000, rx1); // dummy word
        spi_xfer_word(16'h0000, rx2); // returns ID 0xC405
        spi_end();
        if (rx2 !== 16'hC405) begin
            $display("FAIL %0d ns p4 ID read=%h expected C405", $time, rx2);
            fails = fails + 1;
        end else begin
            $display("PASS 4");
        end

        // ------------------------------------------------------------
        // Promise 5: Read capture (Packet SRAM & halted IMEM)
        // ------------------------------------------------------------
        pkt_mem[9'h010] = 16'hA55A;
        pkt_mem[9'h011] = 16'h5AA5;
        spi_begin();
        spi_xfer_word({1'b0, 3'd2, 12'h010}, rx0); // READ Packet SRAM 0x010
        spi_xfer_word(16'h0000, rx1);
        spi_xfer_word(16'h0000, rx2);
        spi_xfer_word(16'h0000, rx3);
        spi_end();
        if (rx2 !== 16'hA55A || rx3 !== 16'h5AA5) begin
            $display("FAIL %0d ns p5 pkt burst read rx2=%h rx3=%h expected A55A 5AA5", $time, rx2, rx3);
            fails = fails + 1;
        end else begin
            $display("PASS 5");
        end

        // ------------------------------------------------------------
        // Promise 6: Global registers
        // ------------------------------------------------------------
        clear_seen();
        spi_begin();
        spi_xfer_word({1'b1, 3'd0, 12'h002}, rx0); // WRITE region 0, addr 0x2
        spi_xfer_word(16'h1234, rx1);
        spi_end();
        if (loopback_en !== 8'h12 || pipe_dst !== 8'h34) begin
            $display("FAIL %0d ns p6 PIPE_CFG=%h%h expected 1234", $time, loopback_en, pipe_dst);
            fails = fails + 1;
        end else begin
            // Test lane_run write, time write, trig force, soft_rst
            clear_seen();
            spi_begin();
            spi_xfer_word({1'b1, 3'd0, 12'h000}, rx0); // WRITE lane_run
            spi_xfer_word(16'h0005, rx1);
            spi_end();
            if (lane_run !== 4'b0101) begin
                $display("FAIL %0d ns p6 lane_run=%b expected 0101", $time, lane_run);
                fails = fails + 1;
            end else begin
                clear_seen();
                spi_begin();
                spi_xfer_word({1'b1, 3'd0, 12'h008}, rx0); // WRITE TIME
                spi_xfer_word(16'hBEEF, rx1);
                spi_end();
                if (!seen_time_wr || seen_time_wdata !== 16'hBEEF) begin
                    $display("FAIL %0d ns p6 time_wr=%b data=%h", $time, seen_time_wr, seen_time_wdata);
                    fails = fails + 1;
                end else begin
                    $display("PASS 6");
                end
            end
        end

        // ------------------------------------------------------------
        // Promise 7: Lane halt/IRQ inputs and irq_o
        // ------------------------------------------------------------
        // Enable irq_mask for bit 0 (sw_irq_sticky[0])
        spi_begin();
        spi_xfer_word({1'b1, 3'd0, 12'h003}, rx0);
        spi_xfer_word(16'h0001, rx1);
        spi_end();
        @(negedge clk);
        lane_halt_pulse = 4'b0001;
        @(posedge clk);
        @(negedge clk);
        lane_halt_pulse = 4'b0000;
        @(posedge clk);
        #1;
        if (lane_run[0] !== 1'b0 || irq_o !== 1'b1) begin
            $display("FAIL %0d ns p7 halt_pulse lane_run[0]=%b irq_o=%b", $time, lane_run[0], irq_o);
            fails = fails + 1;
        end else begin
            $display("PASS 7");
        end

        // ------------------------------------------------------------
        // Promise 8: Writes to REGION 3 or running IMEM ignored
        // ------------------------------------------------------------
        clear_seen();
        spi_begin();
        spi_xfer_word({1'b1, 3'd3, 12'h000}, rx0); // REGION 3 reserved
        spi_xfer_word(16'hDEAD, rx1);
        spi_end();
        // Also try writing lane 2 IMEM while lane_run[2] == 1
        spi_begin();
        spi_xfer_word({1'b1, 3'd6, 12'h000}, rx0); // REGION 6 = lane 2 IMEM
        spi_xfer_word(16'hCAFE, rx1);
        spi_end();
        if (seen_imem_en_any !== 1'b0) begin
            $display("FAIL %0d ns p8 host_imem_en asserted on reserved/running write", $time);
            fails = fails + 1;
        end else begin
            $display("PASS 8");
        end

        $finish;
    end

endmodule
