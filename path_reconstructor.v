//============================================================================
// Module: path_reconstructor
// Description: After BFS completes with target found, traces back the
//              shortest path from target to start using the distance map.
//              Uses a Fixed Priority Encoder (N > S > E > W) with
//              Immediate State Exit to guarantee mutual exclusion.
//              At each step, the FIRST valid neighbor (dist == cur_dist - 1)
//              is selected, and all remaining directions are SKIPPED.
//
// FSM Architecture:
//   PR_IDLE → PR_INIT → PR_READ_DIST → PR_SETUP_N → PR_WAIT_RAM →
//   PR_CHECK_N → (match: PR_READ_DIST | no match: PR_CHECK_S → ...)
//
// Key Fix: PR_WAIT_RAM state ensures dist_rd_data is fully settled
//          before comparison. On match, FSM jumps directly back to
//          PR_READ_DIST, bypassing all lower-priority directions.
//============================================================================
module path_reconstructor (
    input  wire        clk,
    input  wire        rst,
    input  wire        start,          // pulse to begin reconstruction
    input  wire [3:0]  start_row,
    input  wire [3:0]  start_col,
    input  wire [3:0]  target_row,
    input  wire [3:0]  target_col,
    input  wire [3:0]  num_rows,
    input  wire [3:0]  num_cols,
    // Distance map read interface (from lee_pathfinder)
    output reg  [3:0]  dist_rd_row,
    output reg  [3:0]  dist_rd_col,
    input  wire [7:0]  dist_rd_data,
    // Path map output (directly accessible by display)
    input  wire [3:0]  path_rd_row,
    output wire [15:0] path_rd_data,
    // Status
    output reg         done
);

    // -----------------------------------------------------------------------
    // Path map: 16 rows × 16 bits
    // -----------------------------------------------------------------------
    reg [15:0] path_map [0:15];

    assign path_rd_data = path_map[path_rd_row];

    // -----------------------------------------------------------------------
    // FSM State Encoding (4-bit for 9 states)
    // -----------------------------------------------------------------------
    localparam PR_IDLE      = 4'd0;
    localparam PR_INIT      = 4'd1;
    localparam PR_READ_DIST = 4'd2;  // Latch target's distance (first iteration only)
    localparam PR_SETUP_N   = 4'd3;  // Set address for North neighbor
    localparam PR_WAIT_RAM  = 4'd4;  // 1-cycle wait for dist_rd_data to settle
    localparam PR_CHECK_N   = 4'd5;
    localparam PR_CHECK_S   = 4'd6;
    localparam PR_CHECK_E   = 4'd7;
    localparam PR_CHECK_W   = 4'd8;
    localparam PR_DONE      = 4'd9;

    reg [3:0]  pr_state;
    reg [3:0]  pr_return_state;  // Where to go after PR_WAIT_RAM
    reg [3:0]  cur_r, cur_c;
    reg [7:0]  cur_dist;

    integer i;

    always @(posedge clk or posedge rst) begin
        if (rst) begin
            pr_state       <= PR_IDLE;
            pr_return_state <= PR_CHECK_N;
            cur_r          <= 4'd0;
            cur_c          <= 4'd0;
            cur_dist       <= 8'd0;
            done           <= 1'b0;
            dist_rd_row    <= 4'd0;
            dist_rd_col    <= 4'd0;
            for (i = 0; i < 16; i = i + 1)
                path_map[i] <= 16'd0;
        end else begin
            case (pr_state)
                // =============================================================
                // IDLE: Wait for start pulse
                // =============================================================
                PR_IDLE: begin
                    if (start) begin
                        pr_state <= PR_INIT;
                        done     <= 1'b0;
                        for (i = 0; i < 16; i = i + 1)
                            path_map[i] <= 16'd0;
                    end
                end

                // =============================================================
                // INIT: Begin at target, mark it in path_map, request its
                //       distance from the distance map
                // =============================================================
                PR_INIT: begin
                    cur_r <= target_row;
                    cur_c <= target_col;
                    // Mark target cell in path_map
                    path_map[target_row] <= path_map[target_row] | (16'd1 << target_col);
                    // Set address to read target's distance
                    dist_rd_row <= target_row;
                    dist_rd_col <= target_col;
                    // Go to READ_DIST (1-cycle for address to settle)
                    pr_state    <= PR_READ_DIST;
                end

                // =============================================================
                // READ_DIST: Latch cur_dist from dist_rd_data (the distance
                //            at the current cell). Then check if we've arrived
                //            at start; if not, begin checking North.
                // =============================================================
                PR_READ_DIST: begin
                    cur_dist <= dist_rd_data;

                    if (cur_r == start_row && cur_c == start_col) begin
                        // Reached start — reconstruction complete
                        pr_state <= PR_DONE;
                    end else begin
                        // Start checking neighbors: set address for North
                        pr_state <= PR_SETUP_N;
                    end
                end

                // =============================================================
                // SETUP_N: Prepare address for North neighbor and wait 1 cycle
                // =============================================================
                PR_SETUP_N: begin
                    if (cur_r > 4'd0) begin
                        dist_rd_row     <= cur_r - 4'd1;
                        dist_rd_col     <= cur_c;
                        pr_return_state <= PR_CHECK_N;
                        pr_state        <= PR_WAIT_RAM;
                    end else begin
                        // North is out of bounds — skip directly to South setup
                        if (cur_r < num_rows - 4'd1) begin
                            dist_rd_row     <= cur_r + 4'd1;
                            dist_rd_col     <= cur_c;
                            pr_return_state <= PR_CHECK_S;
                            pr_state        <= PR_WAIT_RAM;
                        end else begin
                            // South also out of bounds — skip to East setup
                            if (cur_c < num_cols - 4'd1) begin
                                dist_rd_row     <= cur_r;
                                dist_rd_col     <= cur_c + 4'd1;
                                pr_return_state <= PR_CHECK_E;
                                pr_state        <= PR_WAIT_RAM;
                            end else begin
                                // East also out of bounds — skip to West setup
                                if (cur_c > 4'd0) begin
                                    dist_rd_row     <= cur_r;
                                    dist_rd_col     <= cur_c - 4'd1;
                                    pr_return_state <= PR_CHECK_W;
                                    pr_state        <= PR_WAIT_RAM;
                                end else begin
                                    // Impossible if BFS was correct — fallback
                                    pr_state <= PR_DONE;
                                end
                            end
                        end
                    end
                end

                // =============================================================
                // WAIT_RAM: 1-cycle pipeline delay. dist_rd_data is now valid
                //           on the NEXT posedge (which is when pr_return_state
                //           executes).
                // =============================================================
                PR_WAIT_RAM: begin
                    pr_state <= pr_return_state;
                end

                // =============================================================
                // CHECK_N: Compare North neighbor's distance with cur_dist - 1
                //
                // ★ PRIORITY RULE: If match → IMMEDIATELY jump to PR_READ_DIST
                //   (skip S, E, W entirely). This is the Immediate State Exit.
                // =============================================================
                PR_CHECK_N: begin
                    if (dist_rd_data == cur_dist - 8'd1) begin
                        // ---- MATCH: Move North ----
                        cur_r    <= cur_r - 4'd1;
                        cur_dist <= cur_dist - 8'd1;
                        path_map[cur_r - 4'd1] <= path_map[cur_r - 4'd1] | (16'd1 << cur_c);
                        // Set address to read the NEW cell's distance (for next iteration)
                        dist_rd_row <= cur_r - 4'd1;
                        dist_rd_col <= cur_c;
                        // ★ IMMEDIATE EXIT → back to READ_DIST, skip S/E/W
                        pr_state    <= PR_READ_DIST;
                    end else begin
                        // ---- NO MATCH: Try South ----
                        if (cur_r < num_rows - 4'd1) begin
                            dist_rd_row     <= cur_r + 4'd1;
                            dist_rd_col     <= cur_c;
                            pr_return_state <= PR_CHECK_S;
                            pr_state        <= PR_WAIT_RAM;
                        end else begin
                            // South out of bounds — try East
                            if (cur_c < num_cols - 4'd1) begin
                                dist_rd_row     <= cur_r;
                                dist_rd_col     <= cur_c + 4'd1;
                                pr_return_state <= PR_CHECK_E;
                                pr_state        <= PR_WAIT_RAM;
                            end else begin
                                // East out of bounds — try West
                                if (cur_c > 4'd0) begin
                                    dist_rd_row     <= cur_r;
                                    dist_rd_col     <= cur_c - 4'd1;
                                    pr_return_state <= PR_CHECK_W;
                                    pr_state        <= PR_WAIT_RAM;
                                end else begin
                                    pr_state <= PR_DONE; // Fallback
                                end
                            end
                        end
                    end
                end

                // =============================================================
                // CHECK_S: South neighbor check
                // =============================================================
                PR_CHECK_S: begin
                    if (dist_rd_data == cur_dist - 8'd1) begin
                        // ---- MATCH: Move South ----
                        cur_r    <= cur_r + 4'd1;
                        cur_dist <= cur_dist - 8'd1;
                        path_map[cur_r + 4'd1] <= path_map[cur_r + 4'd1] | (16'd1 << cur_c);
                        dist_rd_row <= cur_r + 4'd1;
                        dist_rd_col <= cur_c;
                        // ★ IMMEDIATE EXIT → skip E/W
                        pr_state    <= PR_READ_DIST;
                    end else begin
                        // ---- NO MATCH: Try East ----
                        if (cur_c < num_cols - 4'd1) begin
                            dist_rd_row     <= cur_r;
                            dist_rd_col     <= cur_c + 4'd1;
                            pr_return_state <= PR_CHECK_E;
                            pr_state        <= PR_WAIT_RAM;
                        end else begin
                            // East out of bounds — try West
                            if (cur_c > 4'd0) begin
                                dist_rd_row     <= cur_r;
                                dist_rd_col     <= cur_c - 4'd1;
                                pr_return_state <= PR_CHECK_W;
                                pr_state        <= PR_WAIT_RAM;
                            end else begin
                                pr_state <= PR_DONE; // Fallback
                            end
                        end
                    end
                end

                // =============================================================
                // CHECK_E: East neighbor check
                // =============================================================
                PR_CHECK_E: begin
                    if (dist_rd_data == cur_dist - 8'd1) begin
                        // ---- MATCH: Move East ----
                        cur_c    <= cur_c + 4'd1;
                        cur_dist <= cur_dist - 8'd1;
                        path_map[cur_r] <= path_map[cur_r] | (16'd1 << (cur_c + 4'd1));
                        dist_rd_row <= cur_r;
                        dist_rd_col <= cur_c + 4'd1;
                        // ★ IMMEDIATE EXIT → skip W
                        pr_state    <= PR_READ_DIST;
                    end else begin
                        // ---- NO MATCH: Try West ----
                        if (cur_c > 4'd0) begin
                            dist_rd_row     <= cur_r;
                            dist_rd_col     <= cur_c - 4'd1;
                            pr_return_state <= PR_CHECK_W;
                            pr_state        <= PR_WAIT_RAM;
                        end else begin
                            pr_state <= PR_DONE; // Fallback
                        end
                    end
                end

                // =============================================================
                // CHECK_W: West neighbor check (lowest priority)
                // =============================================================
                PR_CHECK_W: begin
                    if (dist_rd_data == cur_dist - 8'd1) begin
                        // ---- MATCH: Move West ----
                        cur_c    <= cur_c - 4'd1;
                        cur_dist <= cur_dist - 8'd1;
                        path_map[cur_r] <= path_map[cur_r] | (16'd1 << (cur_c - 4'd1));
                        dist_rd_row <= cur_r;
                        dist_rd_col <= cur_c - 4'd1;
                        // ★ IMMEDIATE EXIT (last direction anyway)
                        pr_state    <= PR_READ_DIST;
                    end else begin
                        // No valid neighbor found — BFS data error, fallback
                        pr_state <= PR_DONE;
                    end
                end

                // =============================================================
                // DONE: Signal completion, return to IDLE
                // =============================================================
                PR_DONE: begin
                    done     <= 1'b1;
                    pr_state <= PR_IDLE;
                end

                default: pr_state <= PR_IDLE;
            endcase
        end
    end

endmodule
