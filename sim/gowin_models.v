//============================================================================
// Simulation-only models of the Gowin parts used by top_hdmi.
// Do not add this file to a Gowin EDA project.
//============================================================================
`timescale 1ns / 1ps

// 50 MHz in, 125 MHz and 25 MHz out. As in recent Gowin EDA versions, it locks
// only while mdclk is running (here after 50 mdclk cycles without reset).
module Gowin_PLL (
    output reg  lock,
    output reg  clkout0,
    output reg  clkout1,
    input  wire clkin,
    input  wire mdclk,
    input  wire reset
);
    integer n, wait_cnt;
    initial begin
        lock = 0; clkout0 = 0; clkout1 = 0; n = 0; wait_cnt = 0;
    end

    always @(posedge mdclk or posedge reset)
        if (reset) begin
            lock <= 0; wait_cnt <= 0;
        end else if (wait_cnt == 50) lock <= 1;
        else wait_cnt <= wait_cnt + 1;

    always #4 begin
        if (!clkout0) begin                    // clkout0 is about to rise
            if (n == 0) clkout1 = 1;
            n = (n == 4) ? 0 : n + 1;
        end else if (n == 3) clkout1 = 0;      // 50% duty cycle
        clkout0 = ~clkout0;
    end
endmodule

// 10:1 serializer: D0 is sent first, two bits per FCLK cycle.
module OSER10 (
    output reg  Q,
    input  wire D0, D1, D2, D3, D4, D5, D6, D7, D8, D9,
    input  wire PCLK, FCLK, RESET
);
    reg [9:0] word, sh;
    reg       pclk_mid, pclk_old;

    always @(posedge PCLK or posedge RESET)
        if (RESET) word <= 0;
        else       word <= {D9, D8, D7, D6, D5, D4, D3, D2, D1, D0};

    // Loads one word per PCLK cycle, away from the PCLK edge
    always @(FCLK or posedge RESET)
        if (RESET) begin
            Q <= 0; sh <= 0; pclk_mid <= 0; pclk_old <= 0;
        end else if (!FCLK) begin
            pclk_mid <= PCLK;
            Q        <= sh[1];
        end else begin
            pclk_old <= pclk_mid;
            if (pclk_mid && !pclk_old) begin sh <= word;           Q <= word[0]; end
            else                       begin sh <= {2'b0, sh[9:2]}; Q <= sh[2];   end
        end
endmodule

module ELVDS_OBUF (output wire O, output wire OB, input wire I);
    assign O  = I;
    assign OB = ~I;
endmodule
