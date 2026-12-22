//============================================================================
// Module: top_hdmi
// Description: Board top level for the HDMI build. Generates the clocks and
//              the reset, and connects top_module to hdmi_out.
//
//              Board: Xiaomeige ACG525 (GW5A-LV25UG324C2/I1)
//              Pins:  fap_final.cst
//
//              Gowin_PLL is not in this repository. Generate it in Gowin EDA
//              (IP Core Generator > PLL, module name Gowin_PLL):
//                clkin   = 50 MHz
//                clkout0 = 125 MHz  (TMDS serial clock, 5x pixel clock)
//                clkout1 = 25 MHz   (pixel clock), phase 0
//                lock and reset ports enabled
//              Recent Gowin EDA versions add an mdclk input, which must be
//              clocked or the PLL never locks. If your generated Gowin_PLL
//              has no mdclk port, delete the .mdclk line below.
//============================================================================
module top_hdmi #(
    parameter KEY_ACTIVE_LOW = 1    // ACG525 keys read 0 while pressed
) (
    input  wire       clk,          // 50 MHz board oscillator
    input  wire       sw0,          // KEY0: decrement / open cell
    input  wire       sw1,          // KEY1: increment / wall
    input  wire       sw2,          // KEY2: confirm
    output wire       tmds_clk_p,
    output wire       tmds_clk_n,
    output wire [2:0] tmds_data_p,  // [0]=Blue, [1]=Green, [2]=Red
    output wire [2:0] tmds_data_n
);

    // -----------------------------------------------------------------------
    // Clocks
    // -----------------------------------------------------------------------
    wire clk_serial;   // 125 MHz
    wire clk_pixel;    // 25 MHz
    wire pll_lock;

    Gowin_PLL u_pll (
        .lock    (pll_lock),
        .clkout0 (clk_serial),
        .clkout1 (clk_pixel),
        .clkin   (clk),
        .mdclk   (clk),
        .reset   (1'b0)
    );

    // -----------------------------------------------------------------------
    // Reset: asserted while the PLL is unlocked, released on clk_pixel
    // -----------------------------------------------------------------------
    reg [3:0] rst_sync = 4'b1111;

    always @(posedge clk_pixel or negedge pll_lock) begin
        if (!pll_lock)
            rst_sync <= 4'b1111;
        else
            rst_sync <= {rst_sync[2:0], 1'b0};
    end

    wire rst = rst_sync[3];

    // -----------------------------------------------------------------------
    // Buttons: button_debounce expects 1 = pressed
    // -----------------------------------------------------------------------
    wire [2:0] key = KEY_ACTIVE_LOW ? ~{sw2, sw1, sw0} : {sw2, sw1, sw0};

    // -----------------------------------------------------------------------
    // Maze solver and video output
    // -----------------------------------------------------------------------
    wire       hsync, vsync, de;
    wire [3:0] red, green, blue;

    top_module u_core (
        .clk       (clk_pixel),
        .rst       (rst),
        .sw0       (key[0]),
        .sw1       (key[1]),
        .sw2       (key[2]),
        .vga_hsync (hsync),
        .vga_vsync (vsync),
        .vga_r     (red),
        .vga_g     (green),
        .vga_b     (blue),
        .vga_de    (de)
    );

    hdmi_out u_hdmi (
        .clk_pixel   (clk_pixel),
        .clk_serial  (clk_serial),
        .rst         (rst),
        .pixel_r     (red),
        .pixel_g     (green),
        .pixel_b     (blue),
        .hsync       (hsync),
        .vsync       (vsync),
        .de          (de),
        .tmds_clk_p  (tmds_clk_p),
        .tmds_clk_n  (tmds_clk_n),
        .tmds_data_p (tmds_data_p),
        .tmds_data_n (tmds_data_n)
    );

endmodule
