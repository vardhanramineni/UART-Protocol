// =============================================================
// Module      : uart_tb
// Description : Self-checking testbench for uart_top.
//               1) Loopback test: sends several random bytes,
//                  verifies received data matches sent data.
//               2) Error injection: forces a bad stop bit to
//                  verify framing_error is asserted.
// =============================================================
`timescale 1ns/1ps

module uart_tb;

    localparam CLK_FREQ   = 50_000_000;
    localparam BAUD_RATE  = 1_000_000;   // fast baud to keep sim time short
    localparam DATA_WIDTH = 8;
    localparam PARITY_EN  = 1;
    localparam PARITY_ODD = 0;
    localparam STOP_BITS  = 1;

    reg                    clk;
    reg                    rst_n;
    reg                    tx_start;
    reg  [DATA_WIDTH-1:0]  tx_data;
    wire                   tx_busy, tx_done;
    reg                    rd_en;
    wire [DATA_WIDTH-1:0]  rx_data;
    wire                   rx_valid, framing_error, parity_error, overrun_error;
    wire                   serial_line;

    // force option to corrupt the line for error-injection test
    reg  force_line;
    reg  forced_val;
    wire tx_serial_int;
    assign serial_line = force_line ? forced_val : tx_serial_int;

    integer i;
    integer errors;
    reg [DATA_WIDTH-1:0] sent_queue [0:15];
    integer send_idx, recv_idx;

    uart_top #(
        .CLK_FREQ   (CLK_FREQ),
        .BAUD_RATE  (BAUD_RATE),
        .DATA_WIDTH (DATA_WIDTH),
        .PARITY_EN  (PARITY_EN),
        .PARITY_ODD (PARITY_ODD),
        .STOP_BITS  (STOP_BITS)
    ) dut (
        .clk           (clk),
        .rst_n         (rst_n),
        .tx_start      (tx_start),
        .tx_data       (tx_data),
        .tx_busy       (tx_busy),
        .tx_done       (tx_done),
        .rd_en         (rd_en),
        .rx_data       (rx_data),
        .rx_valid      (rx_valid),
        .framing_error (framing_error),
        .parity_error  (parity_error),
        .overrun_error (overrun_error),
        .tx_serial     (tx_serial_int),
        .rx_serial     (serial_line)
    );

    // ---------------- clock ----------------
    always #10 clk = ~clk;   // 50 MHz

    // ---------------- byte send task ----------------
    task send_byte(input [DATA_WIDTH-1:0] data);
        begin
            @(posedge clk);
            tx_data  <= data;
            tx_start <= 1'b1;
            @(posedge clk);
            tx_start <= 1'b0;
            wait (tx_done == 1'b1);
            @(posedge clk);
        end
    endtask

    // period of one bit at BAUD_RATE, in ns
    localparam real BIT_NS = 1_000_000_000.0 / BAUD_RATE;

    // Drives: start(0), 8 data bits LSB-first, an explicit parity bit
    // value, and an explicit stop bit value, all directly onto the
    // (forced) serial line -- used to deliberately inject bad frames.
    task bitbang_frame(input [DATA_WIDTH-1:0] data,
                        input parity_val,
                        input stop_val);
        integer b;
        begin
            forced_val = 1'b0;           // start bit
            #(BIT_NS);
            for (b = 0; b < DATA_WIDTH; b = b + 1) begin
                forced_val = data[b];      // LSB first
                #(BIT_NS);
            end
            forced_val = parity_val;
            #(BIT_NS);
            forced_val = stop_val;
            #(BIT_NS);
            forced_val = 1'b1;           // return to idle
        end
    endtask

    // ---------------- checker: watches rx_valid ----------------
    always @(posedge clk) begin
        if (rst_n && rx_valid && !rd_en) begin
            if (recv_idx <= send_idx) begin
                if (rx_data !== sent_queue[recv_idx]) begin
                    $display("[%0t] MISMATCH: expected=%0h got=%0h (byte #%0d)",
                              $time, sent_queue[recv_idx], rx_data, recv_idx);
                    errors = errors + 1;
                end else begin
                    $display("[%0t] OK: byte #%0d = %0h received correctly",
                              $time, recv_idx, rx_data);
                end
                recv_idx = recv_idx + 1;
            end
            rd_en <= 1'b1;
        end else begin
            rd_en <= 1'b0;
        end
    end

    initial begin
        clk        = 0;
        rst_n      = 0;
        tx_start   = 0;
        tx_data    = 0;
        rd_en      = 0;
        force_line = 0;
        forced_val = 1;
        errors     = 0;
        send_idx   = -1;
        recv_idx   = 0;

        repeat (5) @(posedge clk);
        rst_n = 1;
        repeat (5) @(posedge clk);

        // ---------------- Test 1: Loopback, normal frames ----------------
        $display("\n=== TEST 1: Loopback (normal frames) ===");
        sent_queue[0] = 8'hA5;
        sent_queue[1] = 8'h3C;
        sent_queue[2] = 8'h00;
        sent_queue[3] = 8'hFF;
        sent_queue[4] = 8'h7E;

        for (i = 0; i < 5; i = i + 1) begin
            send_idx = i;
            send_byte(sent_queue[i]);
            repeat (20) @(posedge clk); // allow RX FSM to finish & be checked
        end

        repeat (50) @(posedge clk);

        // ---------------- Test 2: Framing error injection ----------------
        // Manually bit-bang a corrupt frame directly onto rx_serial:
        // start bit (0), 8 data bits, 1 parity bit, then an illegal
        // stop bit (driven LOW instead of HIGH) -> framing_error expected.
        $display("\n=== TEST 2: Framing error injection ===");
        force_line = 1;
        forced_val = 1'b1;                 // idle
        repeat (20) @(posedge clk);
        bitbang_frame(8'h5A, 1'b0, 1'b0);   // data=0x5A, correct parity, BAD stop bit(0)
        repeat (40) @(posedge clk);

        if (framing_error)
            $display("[%0t] PASS: framing_error correctly asserted", $time);
        else
            $display("[%0t] FAIL: framing_error NOT asserted as expected", $time);

        force_line = 0;
        repeat (20) @(posedge clk);

        // ---------------- Test 3: Parity error injection ----------------
        // Same idea, but this time stop bit is correct (HIGH) while the
        // parity bit sent does NOT match the data -> parity_error expected.
        $display("\n=== TEST 3: Parity error injection ===");
        force_line = 1;
        forced_val = 1'b1;
        repeat (20) @(posedge clk);
        // 0xC3 = 1100_0011 has 4 ones (even) -> correct even-parity bit is 0.
        // We deliberately send 1 instead, to inject a wrong parity bit.
        bitbang_frame(8'hC3, 1'b1, 1'b1);   // data=0xC3, WRONG parity bit(1), correct stop(1)
        repeat (40) @(posedge clk);

        if (parity_error)
            $display("[%0t] PASS: parity_error correctly asserted", $time);
        else
            $display("[%0t] FAIL: parity_error NOT asserted as expected", $time);

        force_line = 0;

        // ---------------- Summary ----------------
        repeat (20) @(posedge clk);
        $display("\n=== TESTBENCH SUMMARY ===");
        if (errors == 0)
            $display("ALL LOOPBACK DATA CHECKS PASSED");
        else
            $display("%0d MISMATCH(ES) DETECTED", errors);

        $finish;
    end

    // safety timeout
    initial begin
        #200000;
        $display("TIMEOUT - simulation did not finish in expected time");
        $finish;
    end

endmodule
