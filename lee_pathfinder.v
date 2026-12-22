//============================================================================
// Module: lee_pathfinder
// Description: Hardware BFS (Lee Algorithm) engine for shortest path on a
//              16×16 grid. Uses a register-based FIFO queue (256 entries),
//              visited bitmap, and distance map. Explores 4-connected
//              neighbors (N/S/E/W). Outputs 'found' + distance map when
//              target is reached, or 'no_path' when queue is exhausted.
//============================================================================
module lee_pathfinder (
    input  wire        clk,
    input  wire        rst,
    input  wire        start,          // pulse to begin BFS
    input  wire [3:0]  num_rows,       // maze height
    input  wire [3:0]  num_cols,       // maze width
    input  wire [3:0]  start_row,
    input  wire [3:0]  start_col,
    input  wire [3:0]  target_row,
    input  wire [3:0]  target_col,
    // Maze read interface (directly wired to maze_memory storage)
    // We read the full maze as a flat input for fast combinational access
    input  wire [15:0] maze_row0,  input wire [15:0] maze_row1,
    input  wire [15:0] maze_row2,  input wire [15:0] maze_row3,
    input  wire [15:0] maze_row4,  input wire [15:0] maze_row5,
    input  wire [15:0] maze_row6,  input wire [15:0] maze_row7,
    input  wire [15:0] maze_row8,  input wire [15:0] maze_row9,
    input  wire [15:0] maze_row10, input wire [15:0] maze_row11,
    input  wire [15:0] maze_row12, input wire [15:0] maze_row13,
    input  wire [15:0] maze_row14, input wire [15:0] maze_row15,
    // Distance map output (accessible for path reconstruction)
    // Directly expose the internal distance RAM via row read
    input  wire [3:0]  dist_rd_row,
    input  wire [3:0]  dist_rd_col,
    output wire [7:0]  dist_rd_data,
    // Status
    output reg         done,
    output reg         found,
    output reg         no_path
);

    // -----------------------------------------------------------------------
    // Internal BFS state machine
    // -----------------------------------------------------------------------
    localparam BFS_IDLE      = 3'd0;
    localparam BFS_INIT      = 3'd1;
    localparam BFS_DEQUEUE   = 3'd2;
    localparam BFS_CHECK     = 3'd3;
    localparam BFS_EXPAND    = 3'd4;
    localparam BFS_DONE      = 3'd5;

    reg [2:0] bfs_state;

    // -----------------------------------------------------------------------
    // Queue storage (circular FIFO, 256 entries)
    // -----------------------------------------------------------------------
    reg [3:0] queue_r [0:255];
    reg [3:0] queue_c [0:255];
    reg [8:0] q_head;  // 9-bit to detect overflow vs empty
    reg [8:0] q_tail;

    // -----------------------------------------------------------------------
    // Visited bitmap: 16 rows × 16 bits
    // -----------------------------------------------------------------------
    reg [15:0] visited [0:15];

    // -----------------------------------------------------------------------
    // Distance map: 16×16 × 8 bits
    // -----------------------------------------------------------------------
    reg [7:0] dist [0:15] [0:15];

    // -----------------------------------------------------------------------
    // Distance read port
    // -----------------------------------------------------------------------
    assign dist_rd_data = dist[dist_rd_row][dist_rd_col];

    // -----------------------------------------------------------------------
    // Current node being processed
    // -----------------------------------------------------------------------
    reg [3:0]  cur_r, cur_c;
    reg [7:0]  cur_dist;

    // -----------------------------------------------------------------------
    // Neighbor expansion control
    // -----------------------------------------------------------------------
    reg [2:0]  dir;  // 0=North, 1=South, 2=East, 3=West, 4=done
    reg signed [4:0] nr, nc; // neighbor coords (signed for boundary check)

    // -----------------------------------------------------------------------
    // Maze cell lookup (combinational)
    // -----------------------------------------------------------------------
    reg maze_cell;
    always @(*) begin
        case (nr[3:0])
            4'd0:  maze_cell = maze_row0 [nc[3:0]];
            4'd1:  maze_cell = maze_row1 [nc[3:0]];
            4'd2:  maze_cell = maze_row2 [nc[3:0]];
            4'd3:  maze_cell = maze_row3 [nc[3:0]];
            4'd4:  maze_cell = maze_row4 [nc[3:0]];
            4'd5:  maze_cell = maze_row5 [nc[3:0]];
            4'd6:  maze_cell = maze_row6 [nc[3:0]];
            4'd7:  maze_cell = maze_row7 [nc[3:0]];
            4'd8:  maze_cell = maze_row8 [nc[3:0]];
            4'd9:  maze_cell = maze_row9 [nc[3:0]];
            4'd10: maze_cell = maze_row10[nc[3:0]];
            4'd11: maze_cell = maze_row11[nc[3:0]];
            4'd12: maze_cell = maze_row12[nc[3:0]];
            4'd13: maze_cell = maze_row13[nc[3:0]];
            4'd14: maze_cell = maze_row14[nc[3:0]];
            4'd15: maze_cell = maze_row15[nc[3:0]];
            default: maze_cell = 1'b1; // treat as wall
        endcase
    end

    // -----------------------------------------------------------------------
    // Visited lookup for neighbor (combinational)
    // -----------------------------------------------------------------------
    wire neighbor_visited = visited[nr[3:0]][nc[3:0]];

    // -----------------------------------------------------------------------
    // BFS main FSM
    // -----------------------------------------------------------------------
    integer i, j;

    always @(posedge clk or posedge rst) begin
        if (rst) begin
            bfs_state <= BFS_IDLE;
            q_head    <= 9'd0;
            q_tail    <= 9'd0;
            done      <= 1'b0;
            found     <= 1'b0;
            no_path   <= 1'b0;
            cur_r     <= 4'd0;
            cur_c     <= 4'd0;
            cur_dist  <= 8'd0;
            dir       <= 3'd0;
            nr        <= 5'd0;
            nc        <= 5'd0;
            for (i = 0; i < 16; i = i + 1) begin
                visited[i] <= 16'd0;
                for (j = 0; j < 16; j = j + 1)
                    dist[i][j] <= 8'hFF;
            end
        end else begin
            case (bfs_state)
                // ---------------------------------------------------------
                BFS_IDLE: begin
                    if (start) begin
                        bfs_state <= BFS_INIT;
                        done      <= 1'b0;
                        found     <= 1'b0;
                        no_path   <= 1'b0;
                    end
                end

                // ---------------------------------------------------------
                BFS_INIT: begin
                    // Clear visited & distance
                    for (i = 0; i < 16; i = i + 1) begin
                        visited[i] <= 16'd0;
                        for (j = 0; j < 16; j = j + 1)
                            dist[i][j] <= 8'hFF;
                    end
                    // Enqueue start
                    queue_r[0]  <= start_row;
                    queue_c[0]  <= start_col;
                    q_head      <= 9'd0;
                    q_tail      <= 9'd1;
                    // Mark start visited (and nothing left over from the last run)
                    visited[start_row] <= 16'd1 << start_col;
                    dist[start_row][start_col] <= 8'd0;
                    bfs_state   <= BFS_DEQUEUE;
                end

                // ---------------------------------------------------------
                BFS_DEQUEUE: begin
                    if (q_head == q_tail) begin
                        // Queue empty — no path found
                        bfs_state <= BFS_DONE;
                        no_path   <= 1'b1;
                    end else begin
                        // Dequeue front element
                        cur_r    <= queue_r[q_head[7:0]];
                        cur_c    <= queue_c[q_head[7:0]];
                        cur_dist <= dist[queue_r[q_head[7:0]]][queue_c[q_head[7:0]]];
                        q_head   <= q_head + 9'd1;
                        bfs_state <= BFS_CHECK;
                    end
                end

                // ---------------------------------------------------------
                BFS_CHECK: begin
                    // Check if current node is the target
                    if (cur_r == target_row && cur_c == target_col) begin
                        bfs_state <= BFS_DONE;
                        found     <= 1'b1;
                    end else begin
                        dir       <= 3'd0;
                        bfs_state <= BFS_EXPAND;
                        // Compute first neighbor (North)
                        nr <= {1'b0, cur_r} - 5'd1;
                        nc <= {1'b0, cur_c};
                    end
                end

                // ---------------------------------------------------------
                BFS_EXPAND: begin
                    if (dir == 3'd4) begin
                        // All 4 directions checked → next node
                        bfs_state <= BFS_DEQUEUE;
                    end else begin
                        // Check bounds and validity
                        if (nr >= 0 && nr < {1'b0, num_rows} &&
                            nc >= 0 && nc < {1'b0, num_cols} &&
                            !maze_cell && !neighbor_visited) begin
                            // Valid unvisited open cell → enqueue
                            queue_r[q_tail[7:0]] <= nr[3:0];
                            queue_c[q_tail[7:0]] <= nc[3:0];
                            q_tail <= q_tail + 9'd1;
                            visited[nr[3:0]] <= visited[nr[3:0]] | (16'd1 << nc[3:0]);
                            dist[nr[3:0]][nc[3:0]] <= cur_dist + 8'd1;
                        end

                        // Advance to next direction
                        case (dir)
                            3'd0: begin // was North, next = South
                                nr  <= {1'b0, cur_r} + 5'd1;
                                nc  <= {1'b0, cur_c};
                                dir <= 3'd1;
                            end
                            3'd1: begin // was South, next = East
                                nr  <= {1'b0, cur_r};
                                nc  <= {1'b0, cur_c} + 5'd1;
                                dir <= 3'd2;
                            end
                            3'd2: begin // was East, next = West
                                nr  <= {1'b0, cur_r};
                                nc  <= {1'b0, cur_c} - 5'd1;
                                dir <= 3'd3;
                            end
                            3'd3: begin // was West, done
                                dir <= 3'd4;
                            end
                            default: dir <= 3'd4;
                        endcase
                    end
                end

                // ---------------------------------------------------------
                BFS_DONE: begin
                    done      <= 1'b1;
                    bfs_state <= BFS_IDLE;
                end

                default: bfs_state <= BFS_IDLE;
            endcase
        end
    end

endmodule
