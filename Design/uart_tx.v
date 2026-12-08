// =============================================================
// Module      : uart_tx
// Description : FSM-based UART transmitter.
//               Parallel data is loaded into a shift register and
//               shifted out serially, LSB first, framed with a
//               start bit, optional parity bit, and configurable
//               number of stop bits.
// =============================================================
module uart_tx #(
    parameter integer DATA_WIDTH = 8,    // 5 to 9 data bits
    parameter integer PARITY_EN  = 0,    // 0 = no parity, 1 = parity enabled
    parameter integer PARITY_ODD = 0,    // 0 = even parity, 1 = odd parity (only used if PARITY_EN=1)
    parameter integer STOP_BITS  = 1     // 1 or 2 stop bits
)(
    input  wire                   clk,
    input  wire                   rst_n,
    input  wire                   tx_tick,      // 1x baud tick from baud_gen
    input  wire                   tx_start,     // pulse: load tx_data and begin frame
    input  wire [DATA_WIDTH-1:0]  tx_data,
    output reg                    tx_serial,    // serial output line (idles HIGH)
    output reg                    tx_busy,      // high while a frame is in progress
    output reg                    tx_done       // 1-cycle pulse when frame fully sent
);

    // ---------------- FSM state encoding ----------------
    localparam [2:0]
        S_IDLE   = 3'd0,
        S_START  = 3'd1,
        S_DATA   = 3'd2,
        S_PARITY = 3'd3,
        S_STOP   = 3'd4;

    reg [2:0]              state;
    reg [DATA_WIDTH-1:0]   shift_reg;
    reg [3:0]              bit_cnt;      // counts data bits shifted out
    reg [1:0]              stop_cnt;     // counts stop bits sent
    reg                    parity_bit;

    // combinational parity computation (XOR reduction = even parity of data)
    wire calc_parity = ^tx_data;         // 1 if odd number of 1's in tx_data

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state      <= S_IDLE;
            tx_serial  <= 1'b1;   // idle = mark = HIGH
            tx_busy    <= 1'b0;
            tx_done    <= 1'b0;
            shift_reg  <= {DATA_WIDTH{1'b0}};
            bit_cnt    <= 4'd0;
            stop_cnt   <= 2'd0;
            parity_bit <= 1'b0;
        end else begin
            tx_done <= 1'b0; // default: pulse deasserted unless set below

            case (state)
                // -------------------------------------------------
                S_IDLE: begin
                    tx_serial <= 1'b1;
                    tx_busy   <= 1'b0;
                    if (tx_start) begin
                        shift_reg  <= tx_data;
                        // even parity -> parity bit = XOR of data bits
                        // odd parity  -> invert that
                        parity_bit <= (PARITY_ODD) ? ~calc_parity : calc_parity;
                        bit_cnt    <= 4'd0;
                        stop_cnt   <= 2'd0;
                        tx_busy    <= 1'b1;
                        state      <= S_START;
                    end
                end

                // -------------------------------------------------
                S_START: begin
                    tx_serial <= 1'b0;              // start bit = LOW
                    if (tx_tick) state <= S_DATA;
                end

                // -------------------------------------------------
                S_DATA: begin
                    tx_serial <= shift_reg[0];       // LSB first
                    if (tx_tick) begin
                        shift_reg <= shift_reg >> 1;
                        bit_cnt   <= bit_cnt + 1'b1;
                        if (bit_cnt == DATA_WIDTH-1) begin
                            state <= (PARITY_EN) ? S_PARITY : S_STOP;
                        end
                    end
                end

                // -------------------------------------------------
                S_PARITY: begin
                    tx_serial <= parity_bit;
                    if (tx_tick) state <= S_STOP;
                end

                // -------------------------------------------------
                S_STOP: begin
                    tx_serial <= 1'b1;               // stop bit(s) = HIGH
                    if (tx_tick) begin
                        stop_cnt <= stop_cnt + 1'b1;
                        if (stop_cnt == STOP_BITS-1) begin
                            tx_busy <= 1'b0;
                            tx_done <= 1'b1;          // 1-cycle completion pulse
                            state   <= S_IDLE;
                        end
                    end
                end

                default: state <= S_IDLE;
            endcase
        end
    end

endmodule
