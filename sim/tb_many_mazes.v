//============================================================================
// Testbench: tb_many_mazes
// Description: Solves many mazes in a row through the three buttons, without
//              a reset in between. Sizes, walls, start and target are random.
//              Each result is compared with a reference search in the
//              testbench, including mazes that have no path.
//
// NOTE: Simulation only. The debounce counters are shortened.
//============================================================================
`timescale 1ns / 1ps

module tb_many_mazes;

    localparam MAZES = 60;
    localparam S_IDLE = 0, S_EDIT = 3, S_PATH = 11, S_NO_PATH = 12;
    localparam FAR = 999;

    reg       clk = 0, rst = 1;
    reg [2:0] key = 0;

    always #20 clk = ~clk;

    top_module dut (
        .clk (clk), .rst (rst),
        .sw0 (key[0]), .sw1 (key[1]), .sw2 (key[2]),
        .vga_hsync (), .vga_vsync (), .vga_r (), .vga_g (), .vga_b (), .vga_de ()
    );

    defparam dut.u_db_sw0.DEBOUNCE_BITS = 2;
    defparam dut.u_db_sw1.DEBOUNCE_BITS = 2;
    defparam dut.u_db_sw2.DEBOUNCE_BITS = 2;

    wire [3:0] state = dut.fsm_state;

    integer errors = 0, solved = 0, blocked = 0;
    integer m, r, c, i, k, changed, cells, rows, cols, sr, sc, tr, tc, seed;
    integer dist [0:255];
    reg     wall [0:255];
    reg     seen [0:255];

    task check(input ok, input [8*36-1:0] what);
        if (!ok) begin
            errors = errors + 1;
            if (errors <= 20)
                $display("ERROR maze %0d (%0dx%0d), state %0d: %0s", m, rows, cols, state, what);
        end
    endtask

    task press(input integer n);
        begin
            key[n] = 1; repeat (12) @(negedge clk);
            key[n] = 0; repeat (12) @(negedge clk);
        end
    endtask

    // Move a selected value from its default to the wanted one, then confirm
    task enter(input integer from, input integer value);
        begin
            for (k = from; k < value; k = k + 1) press(1);
            for (k = from; k > value; k = k - 1) press(0);
            press(2);
        end
    endtask

    // The old path must not be drawn on the next maze
    always @(negedge clk)
        if (!rst && state != S_PATH && dut.u_vga.path_rd_data !== 0) begin
            if (errors < 20) $display("ERROR maze %0d, state %0d: old path is drawn", m, state);
            errors = errors + 1;
        end

    // The result may only be shown once the path is complete
    always @(negedge clk)
        if (state == S_PATH && dut.pr_done !== 1) begin
            if (errors < 20) $display("ERROR maze %0d: shown before the path is complete", m);
            errors = errors + 1;
        end

    initial begin
        seed = 1;
        repeat (4) @(negedge clk);
        rst = 0;

        for (m = 1; m <= MAZES; m = m + 1) begin
            // ----- Random maze -----
            rows = 1 + $unsigned($random(seed)) % (m % 10 == 0 ? 15 : 7);
            cols = 1 + $unsigned($random(seed)) % (m % 10 == 0 ? 15 : 7);
            if (m == MAZES) begin rows = 15; cols = 15; end
            sr = $unsigned($random(seed)) % rows; sc = $unsigned($random(seed)) % cols;
            tr = $unsigned($random(seed)) % rows; tc = $unsigned($random(seed)) % cols;
            for (i = 0; i < 256; i = i + 1) begin
                wall[i] = $unsigned($random(seed)) % 100 < 30;
                dist[i] = FAR; seen[i] = 0;
            end
            wall[sr*16 + sc] = 0; wall[tr*16 + tc] = 0;

            // ----- Reference distances -----
            dist[sr*16 + sc] = 0; changed = 1;
            while (changed) begin
                changed = 0;
                for (r = 0; r < rows; r = r + 1) for (c = 0; c < cols; c = c + 1)
                    if (!wall[r*16 + c]) begin
                        k = dist[r*16 + c];
                        if (r > 0        && dist[(r-1)*16 + c] + 1 < k) k = dist[(r-1)*16 + c] + 1;
                        if (r < rows - 1 && dist[(r+1)*16 + c] + 1 < k) k = dist[(r+1)*16 + c] + 1;
                        if (c > 0        && dist[r*16 + c - 1] + 1 < k) k = dist[r*16 + c - 1] + 1;
                        if (c < cols - 1 && dist[r*16 + c + 1] + 1 < k) k = dist[r*16 + c + 1] + 1;
                        if (k != dist[r*16 + c]) begin dist[r*16 + c] = k; changed = 1; end
                    end
            end

            // ----- Enter it through the buttons -----
            check(state == S_IDLE, "should be idle");
            press(2);
            enter(4, rows);
            enter(4, cols);
            for (r = 0; r < rows; r = r + 1) for (c = 0; c < cols; c = c + 1) begin
                check(state == S_EDIT, "should be editing");
                if (wall[r*16 + c]) press(1);
                press(2);
            end
            enter(0, sr); enter(0, sc);
            enter(0, tr); enter(0, tc);
            repeat (6000) @(negedge clk);

            // ----- Compare -----
            if (dist[tr*16 + tc] >= FAR) begin
                check(state == S_NO_PATH, "should report no path");
                blocked = blocked + 1;
            end else begin
                check(state == S_PATH, "should show a path");
                // A shortest path has one cell at each distance 0..D,
                // and each one touches the next
                cells = 0;
                for (r = 0; r < 16; r = r + 1) for (c = 0; c < 16; c = c + 1)
                    if (dut.u_recon.path_map[r][c]) begin
                        cells = cells + 1;
                        i = r*16 + c;
                        check(r < rows && c < cols && !wall[i], "path cell is not open");
                        check(dist[i] < 256 && !seen[dist[i] & 255], "two cells at one distance");
                        seen[dist[i] & 255] = 1;
                        if (dist[i] != dist[tr*16 + tc])
                            check((r < 15 && dut.u_recon.path_map[r+1][c] && dist[i+16] == dist[i] + 1) ||
                                  (r > 0  && dut.u_recon.path_map[r-1][c] && dist[i-16] == dist[i] + 1) ||
                                  (c < 15 && dut.u_recon.path_map[r][c+1] && dist[i+1]  == dist[i] + 1) ||
                                  (c > 0  && dut.u_recon.path_map[r][c-1] && dist[i-1]  == dist[i] + 1),
                                  "path is broken");
                    end
                check(cells == dist[tr*16 + tc] + 1, "wrong path length");
                check(dut.u_recon.path_map[tr][tc] === 1'b1, "target not on path");
                solved = solved + 1;
            end
            press(2);                                   // back to idle
        end

        if (solved == 0 || blocked == 0) errors = errors + 1;
        if (errors == 0)
            $display("TEST PASSED: %0d mazes in a row (%0d solved, %0d without a path)",
                     MAZES, solved, blocked);
        else
            $display("TEST FAILED: %0d errors", errors);
        $finish;
    end

endmodule
