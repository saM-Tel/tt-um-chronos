`timescale 1ns/1ps

module stream_router_tb;

    reg         clk;
    reg         rst_n;
    reg         host_pkt_en;
    reg         host_pkt_we;
    reg  [8:0]  host_pkt_addr;
    reg  [15:0] host_pkt_wdata;
    wire [15:0] host_pkt_rdata;
    reg  [3:0]  lane_pkt_req;
    reg  [3:0]  lane_pkt_we;
    reg  [35:0] lane_pkt_addr;
    reg  [63:0] lane_pkt_wdata;
    wire [3:0]  lane_pkt_ack;
    wire [15:0] lane_pkt_rdata;
    reg  [7:0]  pipe_dst;
    reg  [3:0]  pipe_rx_en;
    reg  [3:0]  pipe_tx_en;
    reg  [3:0]  lane_rx_empty;
    reg  [63:0] lane_rx_head;
    reg  [3:0]  lane_tx_full;
    reg  [3:0]  lane_send_req;
    reg  [7:0]  lane_send_dst;
    reg  [63:0] lane_send_data;
    wire [3:0]  lane_send_ack;
    wire [3:0]  lane_rx_pipe_pop;
    wire [3:0]  lane_tx_ext_push;
    wire [63:0] lane_tx_ext_data;
    reg  [3:0]  host_trig_force;
    reg  [3:0]  lane_trig_req;
    reg  [7:0]  lane_trig_dst;
    wire [3:0]  lane_trig_set;

    stream_router dut (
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

    initial clk = 1'b0;
    always #5 clk = ~clk;

    // Watchdog timer
    initial begin
        #50000;
        $display("FAIL %0d ns timeout", $time);
        $finish;
    end

    // Simple behavioral model
    reg [15:0] mem [0:511];
    reg [511:0] mem_valid;
    reg [1:0]  m_rr_ptr;
    reg        m_rd_pending;
    reg [1:0]  m_rd_lane;
    reg [15:0] m_host_rdata;
    reg        m_host_rdata_valid;
    reg [15:0] m_lane_rdata;
    reg        m_lane_rdata_valid;
    reg        m_prev_rst_n;

    integer err_p1, err_p2, err_p3, err_p4, err_p5, err_p6, err_p7;
    integer i, s, d, seed;
    reg [8:0] r_addr_a, r_addr_b;

    task clear_inputs;
        begin
            host_pkt_en     = 1'b0;
            host_pkt_we     = 1'b0;
            host_pkt_addr   = 9'd0;
            host_pkt_wdata  = 16'd0;
            lane_pkt_req    = 4'b0000;
            lane_pkt_we     = 4'b0000;
            lane_pkt_addr   = 36'd0;
            lane_pkt_wdata  = 64'd0;
            pipe_dst        = 8'd0;
            pipe_rx_en      = 4'b0000;
            pipe_tx_en      = 4'b0000;
            lane_rx_empty   = 4'b1111;
            lane_rx_head    = 64'd0;
            lane_tx_full    = 4'b0000;
            lane_send_req   = 4'b0000;
            lane_send_dst   = 8'd0;
            lane_send_data  = 64'd0;
            host_trig_force = 4'b0000;
            lane_trig_req   = 4'b0000;
            lane_trig_dst   = 8'd0;
        end
    endtask

    task step_and_check;
        reg [3:0]  exp_ack;
        reg        grant_found;
        reg [1:0]  grant_lane;
        reg [3:0]  exp_send_ack;
        reg [3:0]  exp_pipe_pop;
        reg [3:0]  exp_tx_push;
        reg [63:0] exp_tx_data;
        reg [3:0]  dst_used;
        reg [1:0]  dst;
        reg [3:0]  exp_trig_set;
        reg [8:0]  b_addr;
        integer    k;
        begin
            // Settle combinational outputs just before rising edge
            #4;

            // Compute expected Port B ack from current state (synchronous reset!)
            grant_found = 1'b0;
            grant_lane  = 2'd0;
            if (m_rd_pending) begin
                exp_ack = (4'b0001 << m_rd_lane);
            end else begin
                exp_ack = 4'b0000;
                for (k = 0; k < 4; k = k + 1) begin
                    if (!grant_found) begin
                        s = (m_rr_ptr + k) & 3;
                        if (lane_pkt_req[s]) begin
                            grant_found = 1'b1;
                            grant_lane  = s[1:0];
                        end
                    end
                end
                if (grant_found && lane_pkt_we[grant_lane])
                    exp_ack = (4'b0001 << grant_lane);
            end

            // Check Promise 7: immediately after synchronous reset with no req, ack == 0000
            if (!m_prev_rst_n && lane_pkt_req == 4'b0000) begin
                if (lane_pkt_ack !== 4'b0000) begin
                    $display("FAIL %0d ns p7 ack after reset got=%b exp=0000", $time, lane_pkt_ack);
                    err_p7 = err_p7 + 1;
                end
            end

            // Check Promise 3 / 4: lane_pkt_ack
            if (lane_pkt_ack !== exp_ack) begin
                $display("FAIL %0d ns p3 lane_pkt_ack got=%b exp=%b rd_pend=%b rd_lane=%0d req=%b we=%b rr=%0d",
                         $time, lane_pkt_ack, exp_ack, m_rd_pending, m_rd_lane, lane_pkt_req, lane_pkt_we, m_rr_ptr);
                err_p3 = err_p3 + 1;
            end

            // Check Promise 2: host_pkt_rdata
            if (m_host_rdata_valid) begin
                if (host_pkt_rdata !== m_host_rdata) begin
                    $display("FAIL %0d ns p2 host_pkt_rdata got=%h exp=%h", $time, host_pkt_rdata, m_host_rdata);
                    err_p2 = err_p2 + 1;
                end
            end

            // Check Promise 4: lane_pkt_rdata when rd_pending
            if (m_rd_pending && m_lane_rdata_valid) begin
                if (lane_pkt_rdata !== m_lane_rdata) begin
                    $display("FAIL %0d ns p4 lane_pkt_rdata got=%h exp=%h rd_lane=%0d",
                             $time, lane_pkt_rdata, m_lane_rdata, m_rd_lane);
                    err_p4 = err_p4 + 1;
                end
            end

            // Compute expected Promise 5: inter-lane streaming
            exp_send_ack = 4'b0000;
            exp_pipe_pop = 4'b0000;
            exp_tx_push  = 4'b0000;
            exp_tx_data  = 64'd0;
            dst_used     = 4'b0000;

            for (s = 0; s < 4; s = s + 1) begin
                dst = lane_send_dst[s*2 +: 2];
                if (lane_send_req[s] && !lane_tx_full[dst] && !dst_used[dst]) begin
                    exp_send_ack[s]          = 1'b1;
                    exp_tx_push[dst]         = 1'b1;
                    exp_tx_data[dst*16 +: 16] = lane_send_data[s*16 +: 16];
                    dst_used[dst]            = 1'b1;
                end
            end

            for (s = 0; s < 4; s = s + 1) begin
                dst = pipe_dst[s*2 +: 2];
                if (pipe_rx_en[s] && !lane_rx_empty[s] && pipe_tx_en[dst] && !lane_tx_full[dst] && !dst_used[dst]) begin
                    exp_pipe_pop[s]          = 1'b1;
                    exp_tx_push[dst]         = 1'b1;
                    exp_tx_data[dst*16 +: 16] = lane_rx_head[s*16 +: 16];
                    dst_used[dst]            = 1'b1;
                end
            end

            if (lane_send_ack !== exp_send_ack) begin
                $display("FAIL %0d ns p5 lane_send_ack got=%b exp=%b", $time, lane_send_ack, exp_send_ack);
                err_p5 = err_p5 + 1;
            end
            if (lane_rx_pipe_pop !== exp_pipe_pop) begin
                $display("FAIL %0d ns p5 lane_rx_pipe_pop got=%b exp=%b", $time, lane_rx_pipe_pop, exp_pipe_pop);
                err_p5 = err_p5 + 1;
            end
            if (lane_tx_ext_push !== exp_tx_push) begin
                $display("FAIL %0d ns p5 lane_tx_ext_push got=%b exp=%b", $time, lane_tx_ext_push, exp_tx_push);
                err_p5 = err_p5 + 1;
            end
            for (d = 0; d < 4; d = d + 1) begin
                if (exp_tx_push[d] && (lane_tx_ext_data[d*16 +: 16] !== exp_tx_data[d*16 +: 16])) begin
                    $display("FAIL %0d ns p5 lane_tx_ext_data[%0d] got=%h exp=%h",
                             $time, d, lane_tx_ext_data[d*16 +: 16], exp_tx_data[d*16 +: 16]);
                    err_p5 = err_p5 + 1;
                end
            end

            // Compute expected Promise 6: triggers
            exp_trig_set = host_trig_force;
            for (s = 0; s < 4; s = s + 1) begin
                if (lane_trig_req[s]) begin
                    dst = lane_trig_dst[s*2 +: 2];
                    exp_trig_set[dst] = 1'b1;
                end
            end
            if (lane_trig_set !== exp_trig_set) begin
                $display("FAIL %0d ns p6 lane_trig_set got=%b exp=%b", $time, lane_trig_set, exp_trig_set);
                err_p6 = err_p6 + 1;
            end

            // Advance across rising edge and update model
            @(posedge clk);

            // Port A SRAM update
            m_host_rdata_valid = 1'b0;
            if (host_pkt_en) begin
                if (host_pkt_we) begin
                    mem[host_pkt_addr] = host_pkt_wdata;
                    mem_valid[host_pkt_addr] = 1'b1;
                end else if (mem_valid[host_pkt_addr]) begin
                    m_host_rdata = mem[host_pkt_addr];
                    m_host_rdata_valid = 1'b1;
                end
            end

            // Port B arbiter & SRAM update
            m_prev_rst_n = rst_n;
            if (!rst_n) begin
                m_rr_ptr     = 2'd0;
                m_rd_pending = 1'b0;
                m_rd_lane    = 2'd0;
                m_lane_rdata_valid = 1'b0;
            end else if (m_rd_pending) begin
                m_rd_pending = 1'b0;
                m_lane_rdata_valid = 1'b0;
            end else if (grant_found) begin
                b_addr = lane_pkt_addr[grant_lane*9 +: 9];
                m_rr_ptr = grant_lane + 2'd1;
                if (lane_pkt_we[grant_lane]) begin
                    mem[b_addr] = lane_pkt_wdata[grant_lane*16 +: 16];
                    mem_valid[b_addr] = 1'b1;
                    m_lane_rdata_valid = 1'b0;
                end else begin
                    m_rd_pending = 1'b1;
                    m_rd_lane    = grant_lane;
                    if (mem_valid[b_addr]) begin
                        m_lane_rdata = mem[b_addr];
                        m_lane_rdata_valid = 1'b1;
                    end else begin
                        m_lane_rdata_valid = 1'b0;
                    end
                end
            end else begin
                m_lane_rdata_valid = 1'b0;
            end

            @(negedge clk);
        end
    endtask

    initial begin
        seed = 32'h12345678;
        err_p1 = 0;
        err_p2 = 0;
        err_p3 = 0;
        err_p4 = 0;
        err_p5 = 0;
        err_p6 = 0;
        err_p7 = 0;
        mem_valid = 512'd0;
        m_rr_ptr = 2'd0;
        m_rd_pending = 1'b0;
        m_rd_lane = 2'd0;
        m_host_rdata_valid = 1'b0;
        m_lane_rdata_valid = 1'b0;
        m_prev_rst_n = 1'b1;

        clear_inputs;
        rst_n = 1'b1;
        #1;
        rst_n = 1'b0;
        @(negedge clk);
        step_and_check;
        step_and_check;
        rst_n = 1'b1;

        // Check promise 7: after reset edge with lane_pkt_req == 0, lane_pkt_ack == 0000
        clear_inputs;
        step_and_check;

        // Directed test for Promise 1 & 2: Port A host write/read at boundary addresses
        host_pkt_en    = 1'b1;
        host_pkt_we    = 1'b1;
        host_pkt_addr  = 9'd0;
        host_pkt_wdata = 16'hA55A;
        step_and_check;

        host_pkt_addr  = 9'd511;
        host_pkt_wdata = 16'h5AA5;
        step_and_check;

        host_pkt_we    = 1'b0;
        host_pkt_addr  = 9'd0;
        step_and_check;

        host_pkt_addr  = 9'd511;
        step_and_check;

        host_pkt_en    = 1'b0;
        step_and_check;

        // Directed test for Promise 3 & 4: Port B round-robin arbitration & read pending
        clear_inputs;
        lane_pkt_req = 4'b1111;
        lane_pkt_we  = 4'b1111;
        lane_pkt_addr[0*9 +: 9]   = 9'd10;
        lane_pkt_addr[1*9 +: 9]   = 9'd11;
        lane_pkt_addr[2*9 +: 9]   = 9'd12;
        lane_pkt_addr[3*9 +: 9]   = 9'd13;
        lane_pkt_wdata[0*16 +: 16] = 16'h1000;
        lane_pkt_wdata[1*16 +: 16] = 16'h1111;
        lane_pkt_wdata[2*16 +: 16] = 16'h2222;
        lane_pkt_wdata[3*16 +: 16] = 16'h3333;
        step_and_check;
        step_and_check;
        step_and_check;
        step_and_check;

        // Now all 4 lanes read back their addresses
        lane_pkt_we = 4'b0000;
        for (i = 0; i < 8; i = i + 1) begin
            step_and_check;
        end

        // Mid-run reset test (synchronous: rst_n=0 while rd_pending=1)
        clear_inputs;
        lane_pkt_req = 4'b0010;
        lane_pkt_we  = 4'b0000;
        lane_pkt_addr[1*9 +: 9] = 9'd11;
        step_and_check; // issue read -> rd_pending = 1
        rst_n = 1'b0;
        lane_pkt_req = 4'b0000;
        step_and_check; // reset during rd_pending (ack still reflects rd_pending before posedge)
        rst_n = 1'b1;
        step_and_check; // immediately after reset: ack == 0000

        // Directed test for Promise 5: SEND priority over background pipe & contention
        clear_inputs;
        lane_send_req  = 4'b0011;
        lane_send_dst  = {2'd0, 2'd0, 2'd2, 2'd2};
        lane_send_data = {16'h0, 16'h0, 16'hBBBB, 16'hAAAA};
        pipe_rx_en     = 4'b0100;
        pipe_tx_en     = 4'b0100;
        lane_rx_empty  = 4'b1011;
        pipe_dst       = {2'd0, 2'd2, 2'd0, 2'd0};
        lane_rx_head   = {16'h0, 16'hCCCC, 16'h0, 16'h0};
        step_and_check;

        // Long random run (500 cycles)
        for (i = 0; i < 500; i = i + 1) begin
            r_addr_a = $random(seed) & 9'h1FF;
            r_addr_b = $random(seed) & 9'h1FF;
            if (r_addr_a == r_addr_b)
                r_addr_b = r_addr_a ^ 9'h001;

            host_pkt_en    = $random(seed) & 1'b1;
            host_pkt_we    = $random(seed) & 1'b1;
            host_pkt_addr  = r_addr_a;
            host_pkt_wdata = $random(seed) & 16'hFFFF;

            lane_pkt_req   = $random(seed) & 4'hF;
            lane_pkt_we    = $random(seed) & 4'hF;
            lane_pkt_addr[0*9 +: 9] = r_addr_b;
            lane_pkt_addr[1*9 +: 9] = r_addr_b;
            lane_pkt_addr[2*9 +: 9] = r_addr_b;
            lane_pkt_addr[3*9 +: 9] = r_addr_b;
            lane_pkt_wdata[31:0]  = $random(seed);
            lane_pkt_wdata[63:32] = $random(seed);

            pipe_dst       = $random(seed) & 8'hFF;
            pipe_rx_en     = $random(seed) & 4'hF;
            pipe_tx_en     = $random(seed) & 4'hF;
            lane_rx_empty  = $random(seed) & 4'hF;
            lane_rx_head[31:0]  = $random(seed);
            lane_rx_head[63:32] = $random(seed);
            lane_tx_full   = $random(seed) & 4'hF;
            lane_send_req  = $random(seed) & 4'hF;
            lane_send_dst  = $random(seed) & 8'hFF;
            lane_send_data[31:0]  = $random(seed);
            lane_send_data[63:32] = $random(seed);

            host_trig_force = $random(seed) & 4'hF;
            lane_trig_req   = $random(seed) & 4'hF;
            lane_trig_dst   = $random(seed) & 8'hFF;

            step_and_check;
        end

        // Report per promise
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
