//============================================================================
// Module: maze_editor
// Description: Allows the user to sequentially edit maze cells in row-major
//              order. sw0 sets cell=0 (open), sw1 sets cell=1 (wall),
//              sw2 confirms the cell and advances to the next.
//============================================================================
module maze_editor (
    input  wire       clk,
    input  wire       rst,
    input  wire       enable,       // editor active
    input  wire       start,        // pulse to begin editing
    input  wire       btn_open,     // sw0 pulse → set cell open (0)
    input  wire       btn_wall,     // sw1 pulse → set cell wall (1)
    input  wire       btn_confirm,  // sw2 pulse → confirm & advance
    input  wire [3:0] num_rows,     // maze height (1-16)
    input  wire [3:0] num_cols,     // maze width  (1-16)
    // Maze memory write interface
    output reg        wr_en,
    output reg  [3:0] wr_row,
    output reg  [3:0] wr_col,
    output reg        wr_data,
    // Status
    output reg  [3:0] edit_row,     // current editing row
    output reg  [3:0] edit_col,     // current editing col
    output reg        cell_val,     // current cell preview value
    output reg        done          // all cells edited
);

    // -----------------------------------------------------------------------
    // Internal state
    // -----------------------------------------------------------------------
    reg active;

    always @(posedge clk or posedge rst) begin
        if (rst) begin
            active   <= 1'b0;
            edit_row <= 4'd0;
            edit_col <= 4'd0;
            cell_val <= 1'b0;
            wr_en    <= 1'b0;
            wr_row   <= 4'd0;
            wr_col   <= 4'd0;
            wr_data  <= 1'b0;
            done     <= 1'b0;
        end else begin
            wr_en <= 1'b0; // default: no write

            if (start && !active) begin
                // Initialize editor
                active   <= 1'b1;
                edit_row <= 4'd0;
                edit_col <= 4'd0;
                cell_val <= 1'b0;
                done     <= 1'b0;
            end else if (active && enable && !done) begin
                // Cell value selection
                if (btn_open) begin
                    cell_val <= 1'b0;
                end else if (btn_wall) begin
                    cell_val <= 1'b1;
                end

                // Confirm cell and advance
                if (btn_confirm) begin
                    // Write current cell to maze memory
                    wr_en   <= 1'b1;
                    wr_row  <= edit_row;
                    wr_col  <= edit_col;
                    wr_data <= cell_val;

                    // Advance to next cell (row-major)
                    if (edit_col == num_cols - 4'd1) begin
                        if (edit_row == num_rows - 4'd1) begin
                            // All cells done
                            done <= 1'b1;
                            active <= 1'b0;
                        end else begin
                            edit_row <= edit_row + 4'd1;
                            edit_col <= 4'd0;
                            cell_val <= 1'b0; // reset preview
                        end
                    end else begin
                        edit_col <= edit_col + 4'd1;
                        cell_val <= 1'b0; // reset preview
                    end
                end
            end
        end
    end

endmodule
