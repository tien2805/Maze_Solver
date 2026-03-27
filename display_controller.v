//============================================================================
// Module: display_controller
// Description: Outputs maze, path, and status information for display.
//              Scans through the 16×16 grid and outputs cell type per
//              coordinate. Path cells blink using clk_blink input.
//              Also outputs the current FSM state and selected value
//              for an external display (7-seg, UART, or LED matrix).
//============================================================================
module display_controller (
    input  wire        clk,
    input  wire        rst,
    input  wire        clk_blink,     // ~2 Hz blink clock
    input  wire [3:0]  state,         // current FSM state
    input  wire [4:0]  current_value, // value currently being edited
    input  wire [3:0]  num_rows,
    input  wire [3:0]  num_cols,
    // Maze data (active row driven by scan_row output)
    input  wire [15:0] maze_row_data, // maze data for scan_row
    input  wire [15:0] path_row_data, // path data for scan_row
    // Edit cursor position
    input  wire [3:0]  edit_row,
    input  wire [3:0]  edit_col,
    input  wire        editing,       // 1 if in EDIT_MAZE state
    // Start/target markers
    input  wire [3:0]  start_row,
    input  wire [3:0]  start_col,
    input  wire [3:0]  target_row,
    input  wire [3:0]  target_col,
    // Outputs — row scan address and per-row display data
    output reg  [3:0]  scan_row,      // row address for memory reads
    output reg  [15:0] display_walls, // wall cells for this row
    output reg  [15:0] display_path,  // path cells (blinked) for this row
    output reg  [15:0] display_cursor,// cursor highlight for this row
    output reg  [15:0] display_start, // start cell marker for this row
    output reg  [15:0] display_target,// target cell marker for this row
    // State/value output for 7-seg or LEDs
    output wire [3:0]  disp_state,
    output wire [4:0]  disp_value,
    output reg         scan_done      // pulse when all 16 rows scanned
);

    assign disp_state = state;
    assign disp_value = current_value;

    // -----------------------------------------------------------------------
    // Row scan counter — cycles through 0..15
    // Uses a pipeline: cycle N sets scan_row, cycle N+1 latches data
    // -----------------------------------------------------------------------
    reg [3:0] row_cnt;
    reg [3:0] row_cnt_d; // delayed for data latching

    always @(posedge clk or posedge rst) begin
        if (rst) begin
            row_cnt        <= 4'd0;
            row_cnt_d      <= 4'd0;
            scan_row       <= 4'd0;
            scan_done      <= 1'b0;
            display_walls  <= 16'd0;
            display_path   <= 16'd0;
            display_cursor <= 16'd0;
            display_start  <= 16'd0;
            display_target <= 16'd0;
        end else begin
            scan_done <= 1'b0;
            row_cnt_d <= row_cnt;

            // Drive row address for memory reads
            scan_row <= row_cnt;

            // Latch outputs using delayed row count (data is valid 1 cycle later)
            display_walls <= maze_row_data;

            // Path with blink effect
            if (clk_blink)
                display_path <= path_row_data;
            else
                display_path <= 16'd0;

            // Cursor highlight
            if (editing && row_cnt_d == edit_row)
                display_cursor <= (16'd1 << edit_col);
            else
                display_cursor <= 16'd0;

            // Start marker
            if (row_cnt_d == start_row)
                display_start <= (16'd1 << start_col);
            else
                display_start <= 16'd0;

            // Target marker
            if (row_cnt_d == target_row)
                display_target <= (16'd1 << target_col);
            else
                display_target <= 16'd0;

            // Advance row
            if (row_cnt == 4'd15) begin
                row_cnt   <= 4'd0;
                scan_done <= 1'b1;
            end else begin
                row_cnt <= row_cnt + 4'd1;
            end
        end
    end

endmodule
