//============================================================================
// Module: coordinate_input
// Description: Wrapper around value_selector for entering row/col 
//              coordinates. Provides a simple enable/confirm interface.
//============================================================================
module coordinate_input (
    input  wire       clk,
    input  wire       rst,
    input  wire       enable,       // module active
    input  wire       load,         // load default (reset value to 0)
    input  wire       btn_dec,      // sw0 pulse
    input  wire       btn_inc,      // sw1 pulse
    input  wire [4:0] max_val,      // maximum allowed value
    output wire [4:0] coord_value   // current coordinate value
);

    value_selector u_vs (
        .clk         (clk),
        .rst         (rst),
        .enable      (enable),
        .btn_dec     (btn_dec),
        .btn_inc     (btn_inc),
        .load        (load),
        .default_val (5'd0),
        .min_val     (5'd0),
        .max_val     (max_val),
        .value       (coord_value)
    );

endmodule
