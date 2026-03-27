//============================================================================
// Module: value_selector
// Description: Allows the user to increment/decrement a value within a
//              clamped range [MIN_VAL, MAX_VAL] using two buttons.
//              A load signal resets the value to a default.
//============================================================================
module value_selector (
    input  wire       clk,
    input  wire       rst,
    input  wire       enable,       // module active when high
    input  wire       btn_dec,      // decrement pulse (sw0)
    input  wire       btn_inc,      // increment pulse (sw1)
    input  wire       load,         // load default value
    input  wire [4:0] default_val,  // value to load on 'load'
    input  wire [4:0] min_val,      // minimum clamp value
    input  wire [4:0] max_val,      // maximum clamp value
    output reg  [4:0] value         // current selected value
);

    always @(posedge clk or posedge rst) begin
        if (rst) begin
            value <= 5'd0;
        end else if (load) begin
            value <= default_val;
        end else if (enable) begin
            if (btn_inc && value < max_val) begin
                value <= value + 5'd1;
            end else if (btn_dec && value > min_val) begin
                value <= value - 5'd1;
            end
        end
    end

endmodule
