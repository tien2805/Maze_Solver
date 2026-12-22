//============================================================================
// Module: fsm_controller
// Description: Top-level Finite State Machine controlling the entire maze
//              solver system. Manages state transitions triggered by sw2
//              (confirm) and auto-transitions for pathfinding stages.
//============================================================================
module fsm_controller (
    input  wire        clk,
    input  wire        rst,
    // Debounced button pulses
    input  wire        sw0_pulse,     // decrement
    input  wire        sw1_pulse,     // increment
    input  wire        sw2_pulse,     // confirm
    // Datapath status inputs
    input  wire        maze_edit_done,
    input  wire        bfs_done,
    input  wire        bfs_found,
    input  wire        bfs_no_path,
    input  wire        path_recon_done,
    // Value selector interface
    output reg  [4:0]  vs_max_val,
    output reg  [4:0]  vs_default_val,
    output reg         vs_load,
    output reg         vs_enable,
    input  wire [4:0]  vs_value,
    // Maze editor control
    output reg         me_enable,
    output reg         me_start,
    // Coordinate input controls
    output reg         ci_enable,
    output reg         ci_load,
    // BFS control
    output reg         bfs_start,
    // Path reconstruction control
    output reg         pr_start,
    // Size registers
    output reg  [3:0]  num_rows,
    output reg  [3:0]  num_cols,
    // Coordinate registers
    output reg  [3:0]  start_row,
    output reg  [3:0]  start_col,
    output reg  [3:0]  target_row,
    output reg  [3:0]  target_col,
    // Maze memory control
    output reg         maze_clear,
    // Current state for display
    output reg  [3:0]  state
);

    // -----------------------------------------------------------------------
    // State encoding
    // -----------------------------------------------------------------------
    localparam S_IDLE              = 4'd0;
    localparam S_INPUT_ROWS        = 4'd1;
    localparam S_INPUT_COLS        = 4'd2;
    localparam S_EDIT_MAZE         = 4'd3;
    localparam S_INPUT_START_ROW   = 4'd4;
    localparam S_INPUT_START_COL   = 4'd5;
    localparam S_INPUT_TARGET_ROW  = 4'd6;
    localparam S_INPUT_TARGET_COL  = 4'd7;
    localparam S_PATHFIND_INIT     = 4'd8;
    localparam S_PATHFIND_RUN      = 4'd9;
    localparam S_PATH_RECONSTRUCT  = 4'd10;
    localparam S_DISPLAY_PATH      = 4'd11;
    localparam S_DISPLAY_NO_PATH   = 4'd12;

    // -----------------------------------------------------------------------
    // Main FSM
    //
    // The 'done' inputs stay high from the previous maze until the module
    // sees its start pulse, so they are ignored while that pulse is high.
    // -----------------------------------------------------------------------
    always @(posedge clk or posedge rst) begin
        if (rst) begin
            state          <= S_IDLE;
            num_rows       <= 4'd4;
            num_cols       <= 4'd4;
            start_row      <= 4'd0;
            start_col      <= 4'd0;
            target_row     <= 4'd0;
            target_col     <= 4'd0;
            vs_max_val     <= 5'd16;
            vs_default_val <= 5'd4;
            vs_load        <= 1'b0;
            vs_enable      <= 1'b0;
            me_enable      <= 1'b0;
            me_start       <= 1'b0;
            ci_enable      <= 1'b0;
            ci_load        <= 1'b0;
            bfs_start      <= 1'b0;
            pr_start       <= 1'b0;
            maze_clear     <= 1'b0;
        end else begin
            // Default pulse signals to 0
            vs_load    <= 1'b0;
            me_start   <= 1'b0;
            ci_load    <= 1'b0;
            bfs_start  <= 1'b0;
            pr_start   <= 1'b0;
            maze_clear <= 1'b0;
            vs_enable  <= 1'b0;
            me_enable  <= 1'b0;
            ci_enable  <= 1'b0;

            case (state)
                // ---------------------------------------------------------
                // IDLE: wait for confirm to start
                // ---------------------------------------------------------
                S_IDLE: begin
                    if (sw2_pulse) begin
                        state          <= S_INPUT_ROWS;
                        vs_load        <= 1'b1;
                        vs_default_val <= 5'd4;
                        vs_max_val     <= 5'd16;
                    end
                end

                // ---------------------------------------------------------
                // INPUT_ROWS: select number of rows (1-16)
                // ---------------------------------------------------------
                S_INPUT_ROWS: begin
                    vs_enable  <= 1'b1;
                    vs_max_val <= 5'd16;
                    if (sw2_pulse) begin
                        num_rows       <= vs_value[3:0];
                        state          <= S_INPUT_COLS;
                        vs_load        <= 1'b1;
                        vs_default_val <= 5'd4;
                    end
                end

                // ---------------------------------------------------------
                // INPUT_COLS: select number of columns (1-16)
                // ---------------------------------------------------------
                S_INPUT_COLS: begin
                    vs_enable  <= 1'b1;
                    vs_max_val <= 5'd16;
                    if (sw2_pulse) begin
                        num_cols   <= vs_value[3:0];
                        state      <= S_EDIT_MAZE;
                        maze_clear <= 1'b1;
                        me_start   <= 1'b1;
                    end
                end

                // ---------------------------------------------------------
                // EDIT_MAZE: sequential cell editing
                // ---------------------------------------------------------
                S_EDIT_MAZE: begin
                    me_enable <= 1'b1;
                    if (maze_edit_done && !me_start) begin
                        state          <= S_INPUT_START_ROW;
                        vs_load        <= 1'b1;
                        vs_default_val <= 5'd0;
                    end
                end

                // ---------------------------------------------------------
                // INPUT_START_ROW
                // ---------------------------------------------------------
                S_INPUT_START_ROW: begin
                    vs_enable  <= 1'b1;
                    vs_max_val <= {1'b0, num_rows} - 5'd1;
                    if (sw2_pulse) begin
                        start_row      <= vs_value[3:0];
                        state          <= S_INPUT_START_COL;
                        vs_load        <= 1'b1;
                        vs_default_val <= 5'd0;
                    end
                end

                // ---------------------------------------------------------
                // INPUT_START_COL
                // ---------------------------------------------------------
                S_INPUT_START_COL: begin
                    vs_enable  <= 1'b1;
                    vs_max_val <= {1'b0, num_cols} - 5'd1;
                    if (sw2_pulse) begin
                        start_col      <= vs_value[3:0];
                        state          <= S_INPUT_TARGET_ROW;
                        vs_load        <= 1'b1;
                        vs_default_val <= 5'd0;
                    end
                end

                // ---------------------------------------------------------
                // INPUT_TARGET_ROW
                // ---------------------------------------------------------
                S_INPUT_TARGET_ROW: begin
                    vs_enable  <= 1'b1;
                    vs_max_val <= {1'b0, num_rows} - 5'd1;
                    if (sw2_pulse) begin
                        target_row     <= vs_value[3:0];
                        state          <= S_INPUT_TARGET_COL;
                        vs_load        <= 1'b1;
                        vs_default_val <= 5'd0;
                    end
                end

                // ---------------------------------------------------------
                // INPUT_TARGET_COL
                // ---------------------------------------------------------
                S_INPUT_TARGET_COL: begin
                    vs_enable  <= 1'b1;
                    vs_max_val <= {1'b0, num_cols} - 5'd1;
                    if (sw2_pulse) begin
                        target_col <= vs_value[3:0];
                        state      <= S_PATHFIND_INIT;
                    end
                end

                // ---------------------------------------------------------
                // PATHFIND_INIT: start BFS (auto-transition)
                // ---------------------------------------------------------
                S_PATHFIND_INIT: begin
                    bfs_start <= 1'b1;
                    state     <= S_PATHFIND_RUN;
                end

                // ---------------------------------------------------------
                // PATHFIND_RUN: wait for BFS completion
                // ---------------------------------------------------------
                S_PATHFIND_RUN: begin
                    if (bfs_done && !bfs_start) begin
                        if (bfs_found) begin
                            state    <= S_PATH_RECONSTRUCT;
                            pr_start <= 1'b1;
                        end else begin
                            state <= S_DISPLAY_NO_PATH;
                        end
                    end
                end

                // ---------------------------------------------------------
                // PATH_RECONSTRUCT: wait for reconstruction
                // ---------------------------------------------------------
                S_PATH_RECONSTRUCT: begin
                    if (path_recon_done && !pr_start) begin
                        state <= S_DISPLAY_PATH;
                    end
                end

                // ---------------------------------------------------------
                // DISPLAY_PATH: show results, sw2 to restart
                // ---------------------------------------------------------
                S_DISPLAY_PATH: begin
                    if (sw2_pulse) begin
                        state <= S_IDLE;
                    end
                end

                // ---------------------------------------------------------
                // DISPLAY_NO_PATH: show failure, sw2 to restart
                // ---------------------------------------------------------
                S_DISPLAY_NO_PATH: begin
                    if (sw2_pulse) begin
                        state <= S_IDLE;
                    end
                end

                default: state <= S_IDLE;
            endcase
        end
    end

endmodule
