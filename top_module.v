//============================================================================
// Module: top_module
// Description: Top-level integration of all maze solver modules.
//              Wires together debounce, FSM, value selector, maze editor,
//              BFS pathfinder, path reconstructor, clock divider,
//              and VGA controller for display output.
//
//              Board: Xiaomeige ACG525 (Gowin FPGA)
//              Clock: 27 MHz system clock
//============================================================================
module top_module (
    input  wire        clk,        // 27 MHz system clock
    input  wire        rst,        // active-high reset
    input  wire        sw0,        // decrement
    input  wire        sw1,        // increment
    input  wire        sw2,        // confirm
    // VGA outputs
    output wire        vga_hsync,
    output wire        vga_vsync,
    output wire [3:0]  vga_r,
    output wire [3:0]  vga_g,
    output wire [3:0]  vga_b,
    output wire        vga_de      // high during active video (for hdmi_out)
);

    // =======================================================================
    // Internal wires
    // =======================================================================

    // Debounced button pulses
    wire sw0_pulse, sw1_pulse, sw2_pulse;

    // Clock divider
    wire clk_blink;

    // FSM outputs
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

    // Value selector
    wire [4:0] vs_value;

    // Maze editor
    wire        me_wr_en;
    wire [3:0]  me_wr_row, me_wr_col;
    wire        me_wr_data;
    wire [3:0]  me_edit_row, me_edit_col;
    wire        me_cell_val;
    wire        me_done;

    // Maze memory
    wire [15:0] maze_row_data;
    wire        maze_rd_data;

    // BFS pathfinder
    wire        bfs_done, bfs_found, bfs_no_path;
    wire [7:0]  bfs_dist_rd_data;

    // Path reconstructor
    wire        pr_done;
    wire [3:0]  pr_dist_rd_row, pr_dist_rd_col;
    wire [15:0] pr_path_rd_data;

    // VGA controller
    wire [3:0]  vga_path_rd_row;

    // Maze row wires for BFS and VGA
    wire [15:0] maze_r0,  maze_r1,  maze_r2,  maze_r3;
    wire [15:0] maze_r4,  maze_r5,  maze_r6,  maze_r7;
    wire [15:0] maze_r8,  maze_r9,  maze_r10, maze_r11;
    wire [15:0] maze_r12, maze_r13, maze_r14, maze_r15;

    // =======================================================================
    // Module instantiations
    // =======================================================================

    // ------- Button Debounce (x3) -------
    button_debounce u_db_sw0 (
        .clk       (clk),
        .rst       (rst),
        .btn_in    (sw0),
        .btn_pulse (sw0_pulse)
    );

    button_debounce u_db_sw1 (
        .clk       (clk),
        .rst       (rst),
        .btn_in    (sw1),
        .btn_pulse (sw1_pulse)
    );

    button_debounce u_db_sw2 (
        .clk       (clk),
        .rst       (rst),
        .btn_in    (sw2),
        .btn_pulse (sw2_pulse)
    );

    // ------- Clock Divider -------
    clock_divider u_clkdiv (
        .clk       (clk),
        .rst       (rst),
        .clk_blink (clk_blink)
    );

    // ------- FSM Controller -------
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

    // ------- Value Selector -------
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

    // ------- Maze Memory -------
    maze_memory_top u_maze (
        .clk       (clk),
        .rst       (rst),
        .clear     (fsm_maze_clear),
        .wr_en     (me_wr_en),
        .wr_row    (me_wr_row),
        .wr_col    (me_wr_col),
        .wr_data   (me_wr_data),
        .rd_row    (4'd0),
        .rd_col    (4'd0),
        .rd_data   (maze_rd_data),
        .row_addr  (4'd0),
        .row_data  (maze_row_data),
        .row0      (maze_r0),
        .row1      (maze_r1),
        .row2      (maze_r2),
        .row3      (maze_r3),
        .row4      (maze_r4),
        .row5      (maze_r5),
        .row6      (maze_r6),
        .row7      (maze_r7),
        .row8      (maze_r8),
        .row9      (maze_r9),
        .row10     (maze_r10),
        .row11     (maze_r11),
        .row12     (maze_r12),
        .row13     (maze_r13),
        .row14     (maze_r14),
        .row15     (maze_r15)
    );

    // ------- Maze Editor -------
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

    // ------- Lee Pathfinder (BFS) -------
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
        .maze_row0   (maze_r0),
        .maze_row1   (maze_r1),
        .maze_row2   (maze_r2),
        .maze_row3   (maze_r3),
        .maze_row4   (maze_r4),
        .maze_row5   (maze_r5),
        .maze_row6   (maze_r6),
        .maze_row7   (maze_r7),
        .maze_row8   (maze_r8),
        .maze_row9   (maze_r9),
        .maze_row10  (maze_r10),
        .maze_row11  (maze_r11),
        .maze_row12  (maze_r12),
        .maze_row13  (maze_r13),
        .maze_row14  (maze_r14),
        .maze_row15  (maze_r15),
        .dist_rd_row (pr_dist_rd_row),
        .dist_rd_col (pr_dist_rd_col),
        .dist_rd_data(bfs_dist_rd_data),
        .done        (bfs_done),
        .found       (bfs_found),
        .no_path     (bfs_no_path)
    );

    // ------- Path Reconstructor -------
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
        .path_rd_row  (vga_path_rd_row),
        .path_rd_data (pr_path_rd_data),
        .done         (pr_done)
    );

    // ------- VGA Controller -------
    vga_controller u_vga (
        .clk          (clk),
        .rst          (rst),
        .clk_blink    (clk_blink),
        .state        (fsm_state),
        .num_rows     (fsm_num_rows),
        .num_cols     (fsm_num_cols),
        .maze_row0    (maze_r0),
        .maze_row1    (maze_r1),
        .maze_row2    (maze_r2),
        .maze_row3    (maze_r3),
        .maze_row4    (maze_r4),
        .maze_row5    (maze_r5),
        .maze_row6    (maze_r6),
        .maze_row7    (maze_r7),
        .maze_row8    (maze_r8),
        .maze_row9    (maze_r9),
        .maze_row10   (maze_r10),
        .maze_row11   (maze_r11),
        .maze_row12   (maze_r12),
        .maze_row13   (maze_r13),
        .maze_row14   (maze_r14),
        .maze_row15   (maze_r15),
        .path_rd_row  (vga_path_rd_row),
        .path_rd_data (fsm_state == 4'd11 ? pr_path_rd_data : 16'd0),  // S_DISPLAY_PATH only
        .start_row    (fsm_start_row),
        .start_col    (fsm_start_col),
        .target_row   (fsm_target_row),
        .target_col   (fsm_target_col),
        .edit_row     (me_edit_row),
        .edit_col     (me_edit_col),
        .editing      (fsm_state == 4'd3),
        .vga_hsync    (vga_hsync),
        .vga_vsync    (vga_vsync),
        .vga_r        (vga_r),
        .vga_g        (vga_g),
        .vga_b        (vga_b),
        .vga_de       (vga_de)
    );

endmodule
