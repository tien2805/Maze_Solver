//============================================================================
// Module: maze_memory_top
// Description: Stores a 16×16 maze grid. Each row is a 16-bit register 
//              where bit[col]=1 means wall, bit[col]=0 means walkable.
//              Provides write port for editor, read port for display,
//              and all 16 row outputs for the BFS engine.
//
// NOTE: Module name is maze_memory_top to include the direct row outputs
//       needed by lee_pathfinder. Original maze_memory interface is
//       preserved as a subset.
//============================================================================
module maze_memory_top (
    input  wire        clk,
    input  wire        rst,
    input  wire        clear,          // synchronous clear all cells to 0
    // Write port (from maze editor)
    input  wire        wr_en,
    input  wire [3:0]  wr_row,
    input  wire [3:0]  wr_col,
    input  wire        wr_data,        // 1 = wall, 0 = open
    // Read port (single cell)
    input  wire [3:0]  rd_row,
    input  wire [3:0]  rd_col,
    output wire        rd_data,        // cell value at (rd_row, rd_col)
    // Full row read (for display controller)
    input  wire [3:0]  row_addr,
    output wire [15:0] row_data,
    // Direct row access for BFS engine (all 16 rows)
    output wire [15:0] row0,  output wire [15:0] row1,
    output wire [15:0] row2,  output wire [15:0] row3,
    output wire [15:0] row4,  output wire [15:0] row5,
    output wire [15:0] row6,  output wire [15:0] row7,
    output wire [15:0] row8,  output wire [15:0] row9,
    output wire [15:0] row10, output wire [15:0] row11,
    output wire [15:0] row12, output wire [15:0] row13,
    output wire [15:0] row14, output wire [15:0] row15
);

    // -----------------------------------------------------------------------
    // Maze storage: 16 rows × 16 bits each
    // -----------------------------------------------------------------------
    reg [15:0] maze [0:15];

    integer i;

    // -----------------------------------------------------------------------
    // Write logic & clear
    // -----------------------------------------------------------------------
    always @(posedge clk or posedge rst) begin
        if (rst) begin
            for (i = 0; i < 16; i = i + 1)
                maze[i] <= 16'h0000;
        end else if (clear) begin
            for (i = 0; i < 16; i = i + 1)
                maze[i] <= 16'h0000;
        end else if (wr_en) begin
            if (wr_data)
                maze[wr_row] <= maze[wr_row] | (16'd1 << wr_col);
            else
                maze[wr_row] <= maze[wr_row] & ~(16'd1 << wr_col);
        end
    end

    // -----------------------------------------------------------------------
    // Read logic (combinational)
    // -----------------------------------------------------------------------
    assign rd_data  = maze[rd_row][rd_col]; // single cell read
    assign row_data = maze[row_addr];       // full row read

    // -----------------------------------------------------------------------
    // Direct row outputs for BFS engine
    // -----------------------------------------------------------------------
    assign row0  = maze[0];
    assign row1  = maze[1];
    assign row2  = maze[2];
    assign row3  = maze[3];
    assign row4  = maze[4];
    assign row5  = maze[5];
    assign row6  = maze[6];
    assign row7  = maze[7];
    assign row8  = maze[8];
    assign row9  = maze[9];
    assign row10 = maze[10];
    assign row11 = maze[11];
    assign row12 = maze[12];
    assign row13 = maze[13];
    assign row14 = maze[14];
    assign row15 = maze[15];

endmodule
