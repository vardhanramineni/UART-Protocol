// =============================================================
// Module      : uart_rx
// Description : FSM-based UART receiver with 16x oversampling.
//               Samples each bit near its temporal center for noise
//               immunity, performs serial-to-parallel conversion via
//               a shift register, and reports framing / parity /
//               overrun errors.
// =============================================================
module uart_rx #(
    parameter integer DATA_WIDTH = 8,
    parameter integer PARITY_EN  = 0,
    parameter integer PARITY_ODD = 0,
    parameter integer STOP_BITS  = 1,
    parameter integer OVERSAMPLE = 16
)(
    input  wire                   clk,
    input  wire                   rst_n,
    input  wire                   rx_tick,      // 16x baud tick from baud_gen
    input  wire                   rx_serial,    // serial input line
    input  wire                   rd_en,        // pulse from consumer: "I have read rx_data"
    output reg  [DATA_WIDTH-1:0]  rx_data,
    output reg                    rx_valid,     // 1 = rx_data holds a new, unread byte
    output reg                    framing_error,
    output reg                    parity_error,
    output reg                    overrun_error
);

    localparam [2:0]
        S_IDLE      = 3'd0,
        S_START     = 3'd1,
        S_DATA      = 3'd2,
        S_PARITY    = 3'd3,
        S_STOP      = 3'd4,
        S_WAIT_IDLE = 3'd5;   // recovery state after a framing error

    // half of the oversample period -> lands on the bit center
    localparam integer HALF_OS = OVERSAMPLE/2;

    reg [2:0]             state;
    reg [3:0]              os_cnt;      // oversample tick counter within current bit (0..OVERSAMPLE-1)
    reg [3:0]              bit_cnt;
    reg [1:0]              stop_cnt;
    reg [DATA_WIDTH-1:0]   shift_reg;
    reg                    parity_calc;

    // 2-flop synchronizer for the async serial input (good practice even
    // in a "synchronous" testbench, essential on real async I/O pins)
    reg rx_sync0, rx_sync1;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rx_sync0 <= 1'b1;
            rx_sync1 <= 1'b1;
        end else begin
            rx_sync0 <= rx_serial;
            rx_sync1 <= rx_sync0;
        end
    end
    wire rx_in = rx_sync1;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state         <= S_IDLE;
            os_cnt        <= 4'd0;
            bit_cnt       <= 4'd0;
            stop_cnt      <= 2'd0;
            shift_reg     <= {DATA_WIDTH{1'b0}};
            rx_data       <= {DATA_WIDTH{1'b0}};
            rx_valid      <= 1'b0;
            framing_error <= 1'b0;
            parity_error  <= 1'b0;
            overrun_error <= 1'b0;
            parity_calc   <= 1'b0;
        end else begin

            // consumer reading clears the valid flag / potential overrun
            if (rd_en) rx_valid <= 1'b0;

            case (state)
                // -------------------------------------------------
                // Wait for the line to fall (start-bit edge)
                S_IDLE: begin
                    os_cnt <= 4'd0;
                    if (!rx_in) begin
                        state <= S_START;
                    end
                end

                // -------------------------------------------------
                // Re-verify the start bit at its center (glitch rejection)
                S_START: begin
                    if (rx_tick) begin
                        if (os_cnt == HALF_OS-1) begin
                            if (!rx_in) begin
                                // confirmed real start bit -> begin data phase
                                os_cnt      <= 4'd0;
                                bit_cnt     <= 4'd0;
                                parity_calc <= 1'b0;
                                state       <= S_DATA;
                            end else begin
                                // false trigger / glitch -> abort back to idle
                                state <= S_IDLE;
                            end
                        end else begin
                            os_cnt <= os_cnt + 1'b1;
                        end
                    end
                end

                // -------------------------------------------------
                // Sample each data bit at the center of its period
                S_DATA: begin
                    if (rx_tick) begin
                        if (os_cnt == OVERSAMPLE-1) begin
                            os_cnt                    <= 4'd0;
                            shift_reg[DATA_WIDTH-1]    <= rx_in;      // shift in at MSB, LSB arrived first
                            shift_reg[DATA_WIDTH-2:0]  <= shift_reg[DATA_WIDTH-1:1];
                            parity_calc                <= parity_calc ^ rx_in;
                            bit_cnt                    <= bit_cnt + 1'b1;
                            if (bit_cnt == DATA_WIDTH-1) begin
                                state <= (PARITY_EN) ? S_PARITY : S_STOP;
                                stop_cnt <= 2'd0;
                            end
                        end else begin
                            os_cnt <= os_cnt + 1'b1;
                        end
                    end
                end

                // -------------------------------------------------
                S_PARITY: begin
                    if (rx_tick) begin
                        if (os_cnt == OVERSAMPLE-1) begin
                            os_cnt <= 4'd0;
                            // expected parity bit value
                            if (rx_in !== ((PARITY_ODD) ? ~parity_calc : parity_calc))
                                parity_error <= 1'b1;
                            else
                                parity_error <= 1'b0;
                            state    <= S_STOP;
                            stop_cnt <= 2'd0;
                        end else begin
                            os_cnt <= os_cnt + 1'b1;
                        end
                    end
                end

                // -------------------------------------------------
                S_STOP: begin
                    if (rx_tick) begin
                        if (os_cnt == OVERSAMPLE-1) begin
                            os_cnt <= 4'd0;

                            stop_cnt <= stop_cnt + 1'b1;
                            if (stop_cnt == STOP_BITS-1) begin
                                // frame complete -> deliver byte
                                rx_data <= shift_reg;
                                if (rx_valid) begin
                                    // previous byte was never read -> overrun
                                    overrun_error <= 1'b1;
                                end else begin
                                    overrun_error <= 1'b0;
                                end
                                rx_valid <= 1'b1;

                                if (!rx_in) begin
                                    // Bad stop bit: line is still LOW right now.
                                    // Do NOT go straight to S_IDLE, or this same
                                    // low level would be misread as a brand-new
                                    // start bit (phantom-frame cascade). Wait
                                    // for the line to genuinely return high first.
                                    framing_error <= 1'b1;
                                    state         <= S_WAIT_IDLE;
                                end else begin
                                    framing_error <= 1'b0;
                                    state         <= S_IDLE;
                                end
                            end
                        end else begin
                            os_cnt <= os_cnt + 1'b1;
                        end
                    end
                end

                // -------------------------------------------------
                // Recovery: sit here until the line is confirmed idle
                // (HIGH) again before allowing new start-bit detection.
                S_WAIT_IDLE: begin
                    if (rx_in) state <= S_IDLE;
                end

                default: state <= S_IDLE;
            endcase
        end
    end

endmodule
