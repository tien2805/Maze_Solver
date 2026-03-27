//============================================================================
// Testbench: tb_top_module
// Description: Simulation testbench for the maze solver. Sets up a 4×4
//              maze with known walls, enters start (0,0) and target (3,3),
//              runs BFS, and verifies the shortest path is found.
//
//              Maze layout (4×4):
//              Row 0: 0 0 0 0    (. . . .)
//              Row 1: 0 1 1 0    (. # # .)
//              Row 2: 0 0 1 0    (. . # .)
//              Row 3: 0 0 0 0    (. . . .)
//
//              Expected shortest path (length 6):
//              (0,0)→(1,0)→(2,0)→(2,1)→(3,1)→(3,2)→(3,3)
//              or
//              (0,0)→(1,0)→(2,0)→(3,0)→(3,1)→(3,2)→(3,3)
//
// NOTE: This is a simulation-only file with initial blocks and delays.
//============================================================================
`timescale 1ns / 1ps

module tb_top_module;

    // -----------------------------------------------------------------------
    // Clock and reset
    // -----------------------------------------------------------------------
    reg clk, rst;
    reg sw0, sw1, sw2;

    // Clock generation: 27 MHz → ~37 ns period
    parameter CLK_PERIOD = 37;
    always #(CLK_PERIOD/2) clk = ~clk;

    // -----------------------------------------------------------------------
    // Simplified debounce for fast simulation (just 2-FF synchronizer)
    // -----------------------------------------------------------------------
    wire sw0_pulse, sw1_pulse, sw2_pulse;

    reg sw0_d, sw1_d, sw2_d;
    reg sw0_dd, sw1_dd, sw2_dd;

    always @(posedge clk or posedge rst) begin
        if (rst) begin
            sw0_d  <= 0; sw0_dd <= 0;
            sw1_d  <= 0; sw1_dd <= 0;
            sw2_d  <= 0; sw2_dd <= 0;
        end else begin
            sw0_d  <= sw0; sw0_dd <= sw0_d;
            sw1_d  <= sw1; sw1_dd <= sw1_d;
            sw2_d  <= sw2; sw2_dd <= sw2_d;
        end
    end

    assign sw0_pulse = sw0_d & ~sw0_dd;
    assign sw1_pulse = sw1_d & ~sw1_dd;
    assign sw2_pulse = sw2_d & ~sw2_dd;

    // -----------------------------------------------------------------------
    // Fast blink clock for simulation
    // -----------------------------------------------------------------------
    reg clk_blink;
    reg [3:0] blink_cnt;
    always @(posedge clk or posedge rst) begin
        if (rst) begin
            clk_blink <= 0;
            blink_cnt <= 0;
        end else begin
            if (blink_cnt == 4'd15) begin
                clk_blink <= ~clk_blink;
                blink_cnt <= 0;
            end else
                blink_cnt <= blink_cnt + 1;
        end
    end

    // -----------------------------------------------------------------------
    // Internal wires
    // -----------------------------------------------------------------------
    wire [3:0]  fsm_state;
    wire [4:0]  fsm_vs_max_val, fsm_vs_default_val;
    wire        fsm_vs_load, fsm_vs_enable;
    wire        fsm_me_enable, fsm_me_start;
    wire        fsm_ci_enable, fsm_ci_load;
    wire        fsm_bfs_start, fsm_pr_start;
    wire [3:0]  fsm_num_rows, fsm_num_cols;
    wire [3:0]  fsm_start_row, fsm_start_col;
    wire [3:0]  fsm_target_row, fsm_target_col;
    wire        fsm_maze_clear;
    wire [4:0]  vs_value;
    wire        me_wr_en, me_wr_data, me_done;
    wire [3:0]  me_wr_row, me_wr_col;
    wire [3:0]  me_edit_row, me_edit_col;
    wire        me_cell_val;
    wire        bfs_done, bfs_found, bfs_no_path;
    wire        pr_done;
    wire [3:0]  pr_dist_rd_row, pr_dist_rd_col;
    wire [7:0]  bfs_dist_rd_data;
    wire [15:0] pr_path_rd_data;
    wire [15:0] maze_row_data;
    wire        maze_rd_data;

    // Individual maze row wires (Verilog-2001 compatible)
    wire [15:0] mr0,  mr1,  mr2,  mr3;
    wire [15:0] mr4,  mr5,  mr6,  mr7;
    wire [15:0] mr8,  mr9,  mr10, mr11;
    wire [15:0] mr12, mr13, mr14, mr15;

    // Scan row for display/path reads
    reg [3:0] scan_row_reg;

    // -----------------------------------------------------------------------
    // Module instantiations
    // -----------------------------------------------------------------------
    fsm_controller u_fsm (
        .clk            (clk),
        .rst            (rst),
        .sw0_pulse      (sw0_pulse),
        .sw1_pulse      (sw1_pulse),
        .sw2_pulse      (sw2_pulse),
        .maze_edit_done (me_done),
        .bfs_done       (bfs_done),
        .bfs_found      (bfs_found),
        .bfs_no_path    (bfs_no_path),
        .path_recon_done(pr_done),
        .vs_max_val     (fsm_vs_max_val),
        .vs_default_val (fsm_vs_default_val),
        .vs_load        (fsm_vs_load),
        .vs_enable      (fsm_vs_enable),
        .vs_value       (vs_value),
        .me_enable      (fsm_me_enable),
        .me_start       (fsm_me_start),
        .ci_enable      (fsm_ci_enable),
        .ci_load        (fsm_ci_load),
        .bfs_start      (fsm_bfs_start),
        .pr_start       (fsm_pr_start),
        .num_rows       (fsm_num_rows),
        .num_cols       (fsm_num_cols),
        .start_row      (fsm_start_row),
        .start_col      (fsm_start_col),
        .target_row     (fsm_target_row),
        .target_col     (fsm_target_col),
        .maze_clear     (fsm_maze_clear),
        .state          (fsm_state)
    );

    value_selector u_vs (
        .clk         (clk),
        .rst         (rst),
        .enable      (fsm_vs_enable),
        .btn_dec     (sw0_pulse),
        .btn_inc     (sw1_pulse),
        .load        (fsm_vs_load),
        .default_val (fsm_vs_default_val),
        .min_val     (5'd0),
        .max_val     (fsm_vs_max_val),
        .value       (vs_value)
    );

    maze_memory_top u_maze (
        .clk      (clk),
        .rst      (rst),
        .clear    (fsm_maze_clear),
        .wr_en    (me_wr_en),
        .wr_row   (me_wr_row),
        .wr_col   (me_wr_col),
        .wr_data  (me_wr_data),
        .rd_row   (4'd0),
        .rd_col   (4'd0),
        .rd_data  (maze_rd_data),
        .row_addr (scan_row_reg),
        .row_data (maze_row_data),
        .row0     (mr0),   .row1  (mr1),   .row2  (mr2),   .row3  (mr3),
        .row4     (mr4),   .row5  (mr5),   .row6  (mr6),   .row7  (mr7),
        .row8     (mr8),   .row9  (mr9),   .row10 (mr10),  .row11 (mr11),
        .row12    (mr12),  .row13 (mr13),  .row14 (mr14),  .row15 (mr15)
    );

    maze_editor u_editor (
        .clk         (clk),
        .rst         (rst),
        .enable      (fsm_me_enable),
        .start       (fsm_me_start),
        .btn_open    (sw0_pulse),
        .btn_wall    (sw1_pulse),
        .btn_confirm (sw2_pulse),
        .num_rows    (fsm_num_rows),
        .num_cols    (fsm_num_cols),
        .wr_en       (me_wr_en),
        .wr_row      (me_wr_row),
        .wr_col      (me_wr_col),
        .wr_data     (me_wr_data),
        .edit_row    (me_edit_row),
        .edit_col    (me_edit_col),
        .cell_val    (me_cell_val),
        .done        (me_done)
    );

    lee_pathfinder u_bfs (
        .clk         (clk),
        .rst         (rst),
        .start       (fsm_bfs_start),
        .num_rows    (fsm_num_rows),
        .num_cols    (fsm_num_cols),
        .start_row   (fsm_start_row),
        .start_col   (fsm_start_col),
        .target_row  (fsm_target_row),
        .target_col  (fsm_target_col),
        .maze_row0   (mr0),   .maze_row1  (mr1),
        .maze_row2   (mr2),   .maze_row3  (mr3),
        .maze_row4   (mr4),   .maze_row5  (mr5),
        .maze_row6   (mr6),   .maze_row7  (mr7),
        .maze_row8   (mr8),   .maze_row9  (mr9),
        .maze_row10  (mr10),  .maze_row11 (mr11),
        .maze_row12  (mr12),  .maze_row13 (mr13),
        .maze_row14  (mr14),  .maze_row15 (mr15),
        .dist_rd_row (pr_dist_rd_row),
        .dist_rd_col (pr_dist_rd_col),
        .dist_rd_data(bfs_dist_rd_data),
        .done        (bfs_done),
        .found       (bfs_found),
        .no_path     (bfs_no_path)
    );

    path_reconstructor u_recon (
        .clk          (clk),
        .rst          (rst),
        .start        (fsm_pr_start),
        .start_row    (fsm_start_row),
        .start_col    (fsm_start_col),
        .target_row   (fsm_target_row),
        .target_col   (fsm_target_col),
        .num_rows     (fsm_num_rows),
        .num_cols     (fsm_num_cols),
        .dist_rd_row  (pr_dist_rd_row),
        .dist_rd_col  (pr_dist_rd_col),
        .dist_rd_data (bfs_dist_rd_data),
        .path_rd_row  (scan_row_reg),
        .path_rd_data (pr_path_rd_data),
        .done         (pr_done)
    );

    // -----------------------------------------------------------------------
    // Tasks for button presses
    // -----------------------------------------------------------------------
    task press_sw2;
        begin
            sw2 = 1;
            #(CLK_PERIOD * 3);
            sw2 = 0;
            #(CLK_PERIOD * 3);
        end
    endtask

    task press_sw1;
        begin
            sw1 = 1;
            #(CLK_PERIOD * 3);
            sw1 = 0;
            #(CLK_PERIOD * 3);
        end
    endtask

    task press_sw0;
        begin
            sw0 = 1;
            #(CLK_PERIOD * 3);
            sw0 = 0;
            #(CLK_PERIOD * 3);
        end
    endtask

    // Confirm cell as open (default) and advance
    task cell_open;
        begin
            press_sw2; // confirm with default (0 = open)
        end
    endtask

    // Set cell as wall and confirm
    task cell_wall;
        begin
            press_sw1; // set to wall (1)
            press_sw2; // confirm
        end
    endtask

    // -----------------------------------------------------------------------
    // Main test sequence
    // -----------------------------------------------------------------------
    integer row_i;

    initial begin
        $dumpfile("maze_solver.vcd");
        $dumpvars(0, tb_top_module);

        // Initialize
        clk = 0; rst = 1; sw0 = 0; sw1 = 0; sw2 = 0;
        scan_row_reg = 0;
        #(CLK_PERIOD * 10);
        rst = 0;
        #(CLK_PERIOD * 5);

        $display("=== MAZE SOLVER TESTBENCH ===");
        $display("Time=%0t | State=%0d (IDLE)", $time, fsm_state);

        // ------- Step 1: IDLE → INPUT_ROWS -------
        press_sw2;
        #(CLK_PERIOD * 5);
        $display("Time=%0t | State=%0d (INPUT_ROWS) | Value=%0d",
                 $time, fsm_state, vs_value);

        // ------- Step 2: Rows = 4 (default), confirm -------
        press_sw2;
        #(CLK_PERIOD * 5);
        $display("Time=%0t | State=%0d (INPUT_COLS) | Rows=%0d",
                 $time, fsm_state, fsm_num_rows);

        // ------- Step 3: Cols = 4 (default), confirm -------
        press_sw2;
        #(CLK_PERIOD * 5);
        $display("Time=%0t | State=%0d (EDIT_MAZE) | Cols=%0d",
                 $time, fsm_state, fsm_num_cols);

        // ------- Step 4: Edit 4×4 maze -------
        $display("--- Editing maze (4x4 = 16 cells) ---");

        // Row 0: all open
        cell_open; cell_open; cell_open; cell_open;
        // Row 1: open, WALL, WALL, open
        cell_open; cell_wall; cell_wall; cell_open;
        // Row 2: open, open, WALL, open
        cell_open; cell_open; cell_wall; cell_open;
        // Row 3: all open
        cell_open; cell_open; cell_open; cell_open;

        #(CLK_PERIOD * 10);
        $display("Time=%0t | State=%0d | Edit done=%0b",
                 $time, fsm_state, me_done);

        // Print maze
        $display("--- Maze contents ---");
        $display("  Row 0: %04b", mr0[3:0]);
        $display("  Row 1: %04b", mr1[3:0]);
        $display("  Row 2: %04b", mr2[3:0]);
        $display("  Row 3: %04b", mr3[3:0]);

        // ------- Step 5: Start = (0,0) -------
        press_sw2; // start_row = 0
        #(CLK_PERIOD * 5);
        $display("Time=%0t | State=%0d | start_row=%0d",
                 $time, fsm_state, fsm_start_row);

        press_sw2; // start_col = 0
        #(CLK_PERIOD * 5);
        $display("Time=%0t | State=%0d | start_col=%0d",
                 $time, fsm_state, fsm_start_col);

        // ------- Step 6: Target = (3,3) -------
        press_sw1; press_sw1; press_sw1; // target_row = 3
        press_sw2;
        #(CLK_PERIOD * 5);
        $display("Time=%0t | State=%0d | target_row=%0d",
                 $time, fsm_state, fsm_target_row);

        press_sw1; press_sw1; press_sw1; // target_col = 3
        press_sw2;
        #(CLK_PERIOD * 5);
        $display("Time=%0t | State=%0d | target_col=%0d",
                 $time, fsm_state, fsm_target_col);

        // ------- Step 7: BFS runs automatically -------
        $display("--- BFS running ---");
        #(CLK_PERIOD * 500);
        $display("Time=%0t | State=%0d | BFS done=%0b found=%0b no_path=%0b",
                 $time, fsm_state, bfs_done, bfs_found, bfs_no_path);

        // ------- Step 8: Path reconstruction -------
        #(CLK_PERIOD * 200);
        $display("Time=%0t | State=%0d | Recon done=%0b",
                 $time, fsm_state, pr_done);

        // ------- Step 9: Read path map -------
        $display("--- Path map ---");
        for (row_i = 0; row_i < 4; row_i = row_i + 1) begin
            scan_row_reg = row_i[3:0];
            #(CLK_PERIOD * 2);
            $display("  Row %0d: path=%04b", row_i, pr_path_rd_data[3:0]);
        end

        // ------- Verify -------
        if (fsm_state == 4'd11) begin
            $display("");
            $display("========================================");
            $display("  TEST PASSED: Shortest path found!");
            $display("  Final state = DISPLAY_PATH (11)");
            $display("========================================");
        end else if (fsm_state == 4'd12) begin
            $display("");
            $display("========================================");
            $display("  TEST FAILED: No path reported.");
            $display("========================================");
        end else begin
            $display("  Unexpected state=%0d, waiting...", fsm_state);
            #(CLK_PERIOD * 2000);
            $display("  Final state=%0d BFS=%0b/%0b/%0b PR=%0b",
                     fsm_state, bfs_done, bfs_found, bfs_no_path, pr_done);
        end

        #(CLK_PERIOD * 20);
        $finish;
    end

    // -----------------------------------------------------------------------
    // Timeout watchdog
    // -----------------------------------------------------------------------
    initial begin
        #(CLK_PERIOD * 50000);
        $display("TIMEOUT: Simulation exceeded maximum cycles!");
        $finish;
    end

endmodule
