// =============================================================
// Module      : uart_top
// Description : Top-level UART wrapper integrating the baud rate
//               generator, transmitter, and receiver into a single
//               configurable IP block.
// =============================================================
module uart_top #(
    parameter integer CLK_FREQ    = 50_000_000,
    parameter integer BAUD_RATE   = 115_200,
    parameter integer DATA_WIDTH  = 8,
    parameter integer PARITY_EN   = 0,
    parameter integer PARITY_ODD  = 0,
    parameter integer STOP_BITS   = 1,
    parameter integer OVERSAMPLE  = 16
)(
    input  wire                   clk,
    input  wire                   rst_n,

    // TX user interface
    input  wire                   tx_start,
    input  wire [DATA_WIDTH-1:0]  tx_data,
    output wire                   tx_busy,
    output wire                   tx_done,

    // RX user interface
    input  wire                   rd_en,
    output wire [DATA_WIDTH-1:0]  rx_data,
    output wire                   rx_valid,
    output wire                   framing_error,
    output wire                   parity_error,
    output wire                   overrun_error,

    // Serial line (connect tx_serial -> rx_serial externally for loopback,
    // or route to physical TX/RX pins on the board)
    output wire                   tx_serial,
    input  wire                   rx_serial
);

    wire tx_tick, rx_tick;

    baud_gen #(
        .CLK_FREQ   (CLK_FREQ),
        .BAUD_RATE  (BAUD_RATE),
        .OVERSAMPLE (OVERSAMPLE)
    ) u_baud_gen (
        .clk     (clk),
        .rst_n   (rst_n),
        .tx_tick (tx_tick),
        .rx_tick (rx_tick)
    );

    uart_tx #(
        .DATA_WIDTH (DATA_WIDTH),
        .PARITY_EN  (PARITY_EN),
        .PARITY_ODD (PARITY_ODD),
        .STOP_BITS  (STOP_BITS)
    ) u_uart_tx (
        .clk       (clk),
        .rst_n     (rst_n),
        .tx_tick   (tx_tick),
        .tx_start  (tx_start),
        .tx_data   (tx_data),
        .tx_serial (tx_serial),
        .tx_busy   (tx_busy),
        .tx_done   (tx_done)
    );

    uart_rx #(
        .DATA_WIDTH (DATA_WIDTH),
        .PARITY_EN  (PARITY_EN),
        .PARITY_ODD (PARITY_ODD),
        .STOP_BITS  (STOP_BITS),
        .OVERSAMPLE (OVERSAMPLE)
    ) u_uart_rx (
        .clk           (clk),
        .rst_n         (rst_n),
        .rx_tick       (rx_tick),
        .rx_serial     (rx_serial),
        .rd_en         (rd_en),
        .rx_data       (rx_data),
        .rx_valid      (rx_valid),
        .framing_error (framing_error),
        .parity_error  (parity_error),
        .overrun_error (overrun_error)
    );

endmodule
