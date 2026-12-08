// =============================================================
// Module      : baud_gen
// Description : Generates two timing ticks from the system clock:
//                 - tx_tick : one pulse per baud period   (1x)
//                 - rx_tick : one pulse per (baud/16) period (16x oversample)
//               The RX side uses 16x oversampling so that the receiver
//               can align to the middle of each bit despite having no
//               shared clock with the transmitter (async communication).
// =============================================================
module baud_gen #(
    parameter integer CLK_FREQ    = 50_000_000, // system clock frequency (Hz)
    parameter integer BAUD_RATE   = 115_200,     // desired baud rate (bps)
    parameter integer OVERSAMPLE  = 16           // RX oversampling factor
)(
    input  wire clk,
    input  wire rst_n,      // active-low async reset
    output reg  tx_tick,    // 1 clk-wide pulse, once per bit period
    output reg  rx_tick     // 1 clk-wide pulse, 16x per bit period
);

    // Divisor values, computed at elaboration time
    localparam integer TX_DIV = (CLK_FREQ / BAUD_RATE);
    localparam integer RX_DIV = (CLK_FREQ / (BAUD_RATE * OVERSAMPLE));

    localparam integer TX_CNT_W = (TX_DIV <= 1) ? 1 : $clog2(TX_DIV);
    localparam integer RX_CNT_W = (RX_DIV <= 1) ? 1 : $clog2(RX_DIV);

    reg [TX_CNT_W-1:0] tx_cnt;
    reg [RX_CNT_W-1:0] rx_cnt;

    // ---------------- TX tick (1x baud) ----------------
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tx_cnt  <= {TX_CNT_W{1'b0}};
            tx_tick <= 1'b0;
        end else if (tx_cnt == TX_DIV-1) begin
            tx_cnt  <= {TX_CNT_W{1'b0}};
            tx_tick <= 1'b1;
        end else begin
            tx_cnt  <= tx_cnt + 1'b1;
            tx_tick <= 1'b0;
        end
    end

    // ---------------- RX tick (16x baud) ----------------
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rx_cnt  <= {RX_CNT_W{1'b0}};
            rx_tick <= 1'b0;
        end else if (rx_cnt == RX_DIV-1) begin
            rx_cnt  <= {RX_CNT_W{1'b0}};
            rx_tick <= 1'b1;
        end else begin
            rx_cnt  <= rx_cnt + 1'b1;
            rx_tick <= 1'b0;
        end
    end

endmodule
