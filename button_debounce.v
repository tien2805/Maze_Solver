//============================================================================
// Module: button_debounce
// Description: Debounces a mechanical switch/button input and produces a
//              single-cycle pulse on the rising edge of the stable signal.
//              Uses a 20-bit counter (~10ms at 27 MHz Gowin clock).
//============================================================================
module button_debounce (
    input  wire clk,
    input  wire rst,
    input  wire btn_in,     // raw button input (active high)
    output reg  btn_pulse   // single-cycle pulse on stable press
);

    // -----------------------------------------------------------------------
    // Parameters
    // -----------------------------------------------------------------------
    parameter DEBOUNCE_BITS = 20; // 2^20 / 27MHz ≈ 38ms debounce window

    // -----------------------------------------------------------------------
    // Internal signals
    // -----------------------------------------------------------------------
    reg [DEBOUNCE_BITS-1:0] counter;
    reg                     btn_sync_0;  // first synchronizer stage
    reg                     btn_sync_1;  // second synchronizer stage
    reg                     btn_stable;  // debounced stable level
    reg                     btn_prev;    // previous stable level (for edge detect)

    // -----------------------------------------------------------------------
    // Double-flop synchronizer (metastability protection)
    // -----------------------------------------------------------------------
    always @(posedge clk or posedge rst) begin
        if (rst) begin
            btn_sync_0 <= 1'b0;
            btn_sync_1 <= 1'b0;
        end else begin
            btn_sync_0 <= btn_in;
            btn_sync_1 <= btn_sync_0;
        end
    end

    // -----------------------------------------------------------------------
    // Debounce counter logic
    // -----------------------------------------------------------------------
    always @(posedge clk or posedge rst) begin
        if (rst) begin
            counter    <= {DEBOUNCE_BITS{1'b0}};
            btn_stable <= 1'b0;
        end else begin
            if (btn_sync_1 != btn_stable) begin
                // Input differs from stable — count up
                if (counter == {DEBOUNCE_BITS{1'b1}}) begin
                    btn_stable <= btn_sync_1;  // accept new level
                    counter    <= {DEBOUNCE_BITS{1'b0}};
                end else begin
                    counter <= counter + 1'b1;
                end
            end else begin
                // Input matches stable — reset counter
                counter <= {DEBOUNCE_BITS{1'b0}};
            end
        end
    end

    // -----------------------------------------------------------------------
    // Rising-edge detector → single-cycle pulse
    // -----------------------------------------------------------------------
    always @(posedge clk or posedge rst) begin
        if (rst) begin
            btn_prev  <= 1'b0;
            btn_pulse <= 1'b0;
        end else begin
            btn_prev  <= btn_stable;
            btn_pulse <= btn_stable & ~btn_prev; // rising edge
        end
    end

endmodule
