//============================================================================
// Module: clock_divider
// Description: Divides the system clock to produce a slow blink enable
//              signal. Default divides 27 MHz → ~2 Hz for path blinking.
//============================================================================
module clock_divider (
    input  wire clk,
    input  wire rst,
    output reg  clk_blink   // toggling output at divided rate
);

    // -----------------------------------------------------------------------
    // Parameters
    // -----------------------------------------------------------------------
    parameter DIV_COUNT = 27_000_000 / 4; // toggle every ~0.25s → ~2 Hz blink

    // -----------------------------------------------------------------------
    // Counter
    // -----------------------------------------------------------------------
    reg [24:0] counter;

    always @(posedge clk or posedge rst) begin
        if (rst) begin
            counter  <= 25'd0;
            clk_blink <= 1'b0;
        end else begin
            if (counter == DIV_COUNT - 1) begin
                counter   <= 25'd0;
                clk_blink <= ~clk_blink;
            end else begin
                counter <= counter + 1'b1;
            end
        end
    end

endmodule
