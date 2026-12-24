`timescale 1ns/1ps

module pin_matrix_tb;
    reg         clk;
    reg         rst_n;
    reg  [7:0]  ui_in;
    reg  [7:0]  uio_in;
    wire [5:0]  uo_out_hi;
    wire [7:0]  uio_out;
    wire [7:0]  uio_oe;
    wire        host_cs_n_s;
    wire        host_sck_s;
    wire        host_mosi_s;
    reg  [7:0]  loopback_en;
    reg         time_wr_en;
    reg  [15:0] time_wr_data;
    wire [15:0] time_now;
    wire [15:0] pin_live;
    reg  [63:0] lane_pin_map;
    reg  [15:0] lane_pin_out;
    reg  [15:0] lane_pin_oe;
    wire [15:0] lane_pin_in;

    pin_matrix dut (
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

    initial clk = 1'b0;
    always #5 clk = ~clk;

    // Watchdog timer
    initial begin
        #50000;
        $display("FAIL %0d ns timeout", $time);
        $finish;
    end

    // Reference model state
    reg [7:0]  m_ui_s1, m_ui_s2;
    reg [7:0]  m_uio_s1, m_uio_s2;
    reg [7:0]  m_loopback_val;
    reg [2:0]  m_uo_rb;
    reg [15:0] m_time_now;

    reg [7:0]  exp_uio_out, exp_uio_oe;
    reg [5:0]  exp_uo_out_hi;
    reg [15:0] exp_pin_live;
    reg [15:0] exp_lane_pin_in;

    integer err_p1, err_p2, err_p3, err_p4, err_p5, err_p6, err_p7;
    integer i, j, L, k, idx;
    reg [7:0]  any_oe_uio, any_low_uio, any_hi_uio;
    reg [5:0]  any_low_uo, any_hi_uo;

    // Combinational reference calculation
    always @(*) begin
        any_oe_uio  = 8'h00;
        any_low_uio = 8'h00;
        any_hi_uio  = 8'h00;
        any_low_uo  = 6'h00;
        any_hi_uo   = 6'h00;

        for (L = 0; L < 4; L = L + 1) begin
            for (j = 0; j < 4; j = j + 1) begin
                idx = lane_pin_map[L*16 + j*4 +: 4];
                if (lane_pin_oe[L*4 + j]) begin
                    if (idx < 8) begin
                        any_oe_uio[idx] = 1'b1;
                        if (lane_pin_out[L*4 + j])
                            any_hi_uio[idx] = 1'b1;
                        else
                            any_low_uio[idx] = 1'b1;
                    end else if (idx < 14) begin
                        if (lane_pin_out[L*4 + j])
                            any_hi_uo[idx - 8] = 1'b1;
                        else
                            any_low_uo[idx - 8] = 1'b1;
                    end
                end
            end
        end

        exp_uio_oe = any_oe_uio;
        for (k = 0; k < 8; k = k + 1) begin
            if (any_low_uio[k])
                exp_uio_out[k] = 1'b0;
            else if (any_hi_uio[k])
                exp_uio_out[k] = 1'b1;
            else
                exp_uio_out[k] = 1'b0;
        end
        for (k = 0; k < 6; k = k + 1) begin
            if (any_low_uo[k])
                exp_uo_out_hi[k] = 1'b0;
            else if (any_hi_uo[k])
                exp_uo_out_hi[k] = 1'b1;
            else
                exp_uo_out_hi[k] = 1'b0;
        end

        for (k = 0; k < 8; k = k + 1)
            exp_pin_live[k] = loopback_en[k] ? m_loopback_val[k] : m_uio_s2[k];
        exp_pin_live[12:8]  = m_ui_s2[7:3];
        exp_pin_live[15:13] = m_uo_rb[2:0];

        for (L = 0; L < 4; L = L + 1) begin
            for (j = 0; j < 4; j = j + 1) begin
                idx = lane_pin_map[L*16 + j*4 +: 4];
                exp_lane_pin_in[L*4 + j] = exp_pin_live[idx];
            end
        end
    end

    task step_model;
        begin
            if (!rst_n) begin
                m_ui_s1        = 8'h01;
                m_ui_s2        = 8'h01;
                m_uio_s1       = 8'h00;
                m_uio_s2       = 8'h00;
                m_loopback_val = 8'hFF;
                m_uo_rb        = 3'b000;
                m_time_now     = 16'h0000;
            end else begin
                m_ui_s2        = m_ui_s1;
                m_ui_s1        = ui_in;
                m_uio_s2       = m_uio_s1;
                m_uio_s1       = uio_in;
                for (k = 0; k < 8; k = k + 1)
                    m_loopback_val[k] = ~(exp_uio_oe[k] & ~exp_uio_out[k]);
                m_uo_rb        = exp_uo_out_hi[2:0];
                if (time_wr_en)
                    m_time_now = time_wr_data;
                else
                    m_time_now = m_time_now + 16'd1;
            end
        end
    endtask

    task check_outputs;
        begin
            #4; // just before next rising edge (clk fell at -1)
            if (host_cs_n_s !== m_ui_s2[0] || host_sck_s !== m_ui_s2[1] || host_mosi_s !== m_ui_s2[2]) begin
                err_p1 = err_p1 + 1;
                if (err_p1 == 1)
                    $display("FAIL %0d ns p1 host_sync got %b%b%b exp %b%b%b",
                             $time, host_cs_n_s, host_sck_s, host_mosi_s,
                             m_ui_s2[0], m_ui_s2[1], m_ui_s2[2]);
            end
            if (uio_oe !== exp_uio_oe || uio_out !== exp_uio_out || uo_out_hi !== exp_uo_out_hi) begin
                err_p2 = err_p2 + 1;
                if (err_p2 == 1)
                    $display("FAIL %0d ns p2 uio_oe=%h/%h uio_out=%h/%h uo_out_hi=%h/%h",
                             $time, uio_oe, exp_uio_oe, uio_out, exp_uio_out, uo_out_hi, exp_uo_out_hi);
            end
            if (loopback_en === 8'hFF && pin_live[7:0] !== m_loopback_val) begin
                err_p3 = err_p3 + 1;
                if (err_p3 == 1)
                    $display("FAIL %0d ns p3 loopback pin_live[7:0]=%h exp %h",
                             $time, pin_live[7:0], m_loopback_val);
            end
            if (pin_live[15:13] !== m_uo_rb) begin
                err_p4 = err_p4 + 1;
                if (err_p4 == 1)
                    $display("FAIL %0d ns p4 uo_rb pin_live[15:13]=%b exp %b",
                             $time, pin_live[15:13], m_uo_rb);
            end
            if (pin_live !== exp_pin_live) begin
                err_p5 = err_p5 + 1;
                if (err_p5 == 1)
                    $display("FAIL %0d ns p5 pin_live=%h exp %h",
                             $time, pin_live, exp_pin_live);
            end
            if (lane_pin_in !== exp_lane_pin_in) begin
                err_p6 = err_p6 + 1;
                if (err_p6 == 1)
                    $display("FAIL %0d ns p6 lane_pin_in=%h exp %h",
                             $time, lane_pin_in, exp_lane_pin_in);
            end
            if (time_now !== m_time_now) begin
                err_p7 = err_p7 + 1;
                if (err_p7 == 1)
                    $display("FAIL %0d ns p7 time_now=%h exp %h",
                             $time, time_now, m_time_now);
            end
        end
    endtask

    task apply_cycle;
        begin
            @(posedge clk);
            step_model;
            @(negedge clk);
        end
    endtask

    initial begin
        err_p1 = 0; err_p2 = 0; err_p3 = 0; err_p4 = 0;
        err_p5 = 0; err_p6 = 0; err_p7 = 0;

        // Initial defaults with reset edge
        rst_n        = 1'b1;
        ui_in        = 8'h00;
        uio_in       = 8'h00;
        loopback_en  = 8'h00;
        time_wr_en   = 1'b0;
        time_wr_data = 16'h0000;
        lane_pin_map = 64'h0;
        lane_pin_out = 16'h0000;
        lane_pin_oe  = 16'h0000;

        #1 rst_n = 1'b0;
        @(posedge clk); step_model;
        @(posedge clk); step_model;
        @(negedge clk);
        check_outputs;

        // Release reset and test 2-stage sync
        rst_n  = 1'b1;
        ui_in  = 8'b1010_1110; // ui_in[0]=0, ui_in[1]=1, ui_in[2]=1, ui_in[7:3]=10101
        uio_in = 8'hA5;
        apply_cycle;
        check_outputs; // after 1st posedge: still reset values
        apply_cycle;
        check_outputs; // after 2nd posedge: new values visible

        // Test wired-AND dominant low and uo_out_hi + indices 14/15
        lane_pin_map = {16'hFE32, 16'h9800, 16'hDC10, 16'hA922};
        // Slot (0,0)=2 oe=1 val=1, Slot (0,1)=2 oe=1 val=0 -> uio[2] low
        // Slot (1,0)=0 oe=1 val=1, Slot (2,0)=0 oe=1 val=1 -> uio[0] high
        // Slot (3,2)=14 oe=1 val=1, Slot (3,3)=15 oe=1 val=0 -> no external pin
        lane_pin_oe  = 16'hFFFF;
        lane_pin_out = 16'b1011_0111_0101_0001;
        loopback_en  = 8'hFF;
        apply_cycle;
        check_outputs;

        // Test time_now load and wrap around 16'hFFFF -> 16'h0000
        time_wr_en   = 1'b1;
        time_wr_data = 16'hFFFE;
        apply_cycle;
        check_outputs;
        time_wr_en   = 1'b0;
        apply_cycle;
        check_outputs; // 16'hFFFF
        apply_cycle;
        check_outputs; // 16'h0000

        // Reset in the middle
        rst_n = 1'b0;
        apply_cycle;
        check_outputs;
        rst_n = 1'b1;
        apply_cycle;
        check_outputs;

        // Random runs compared against model
        for (i = 0; i < 200; i = i + 1) begin
            ui_in        = $random;
            uio_in       = $random;
            loopback_en  = $random;
            time_wr_en   = ($random & 7) == 0;
            time_wr_data = $random;
            lane_pin_map = {$random, $random};
            lane_pin_out = $random;
            lane_pin_oe  = $random;
            if (i == 100) rst_n = 1'b0;
            else          rst_n = 1'b1;
            apply_cycle;
            check_outputs;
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
