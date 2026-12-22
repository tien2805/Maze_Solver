//============================================================================
// Testbench: tb_top_hdmi
// Description: Runs the whole HDMI build. It presses the keys the way the
//              board does (0 = pressed, with contact bounce), then acts as a
//              monitor: it recovers the picture from the TMDS pins only and
//              checks the video timing and every pixel.
//
//              Maze (3 rows x 5 columns), start (0,0), target (2,4):
//                S . # . .
//                # . # . #
//                . . . . T
//              It is the second maze entered, after a 4 x 4 one.
//              Only shortest path: (0,1) (1,1) (2,1) (2,2) (2,3)
//
// NOTE: Simulation only. The debounce and blink counters are shortened.
//============================================================================
`timescale 1ns / 1ps

module tb_top_hdmi;

    localparam ROWS = 3, COLS = 5;
    // Bit index = row * COLS + col
    localparam [14:0] WALLS = 15'b00000_10101_00100;
    localparam [14:0] PATH  = 15'b01110_00010_00010;
    localparam FRAMES = 4;

    reg        clk = 0;
    reg  [2:0] key = 3'b111;           // {sw2, sw1, sw0}, released
    wire       ck_p, ck_n;
    wire [2:0] d_p, d_n;

    always #10 clk = ~clk;             // 50 MHz

    top_hdmi dut (
        .clk (clk), .sw0 (key[0]), .sw1 (key[1]), .sw2 (key[2]),
        .tmds_clk_p (ck_p), .tmds_clk_n (ck_n),
        .tmds_data_p (d_p), .tmds_data_n (d_n)
    );

    defparam dut.u_core.u_db_sw0.DEBOUNCE_BITS = 5;
    defparam dut.u_core.u_db_sw1.DEBOUNCE_BITS = 5;
    defparam dut.u_core.u_db_sw2.DEBOUNCE_BITS = 5;
    defparam dut.u_core.u_clkdiv.DIV_COUNT     = 840_000;   // two frames

    integer errors = 0;
    task fail(input [8*40-1:0] what, input integer got, input integer want);
        begin
            errors = errors + 1;
            if (errors <= 20)
                $display("ERROR at %0t: %0s: got %0d, expected %0d",
                         $time, what, got, want);
        end
    endtask

    // -----------------------------------------------------------------------
    // Keys
    // -----------------------------------------------------------------------
    task press(input integer k);
        begin
            key[k] = 0; #200 key[k] = 1; #120 key[k] = 0;   // bounce
            #4000;
            key[k] = 1; #200 key[k] = 0; #120 key[k] = 1;
            #4000;
        end
    endtask

    // -----------------------------------------------------------------------
    // TMDS receiver: one 10-bit word per channel per TMDS clock period
    // -----------------------------------------------------------------------
    reg  [9:0] w0, w1, w2;
    reg        word_ready = 0;
    integer    b;

    always @(posedge ck_p) begin
        #2;
        for (b = 0; b < 10; b = b + 1) begin
            w0[b] = d_p[0]; w1[b] = d_p[1]; w2[b] = d_p[2];
            if (d_n !== ~d_p || ck_n !== ~ck_p) fail("P/N pair", d_n, ~d_p);
            if (b != 9) #4;
        end
        word_ready = 1; #1 word_ready = 0;
    end

    // {is_control, c1, c0}
    function [2:0] control(input [9:0] w);
        case (w)
            10'b1101010100: control = 3'b100;
            10'b0010101011: control = 3'b101;
            10'b0101010100: control = 3'b110;
            10'b1010101011: control = 3'b111;
            default:        control = 3'b000;
        endcase
    endfunction

    function [7:0] data(input [9:0] w);
        reg [7:0] q;
        begin
            q = w[9] ? ~w[7:0] : w[7:0];
            data = w[8] ? (q ^ {q[6:0], 1'b0}) : {~(q[7:1] ^ q[6:0]), q[0]};
        end
    endfunction

    // Ones minus zeros in a word. Its running sum must stay near 0 in each line.
    function integer balance(input [9:0] w);
        integer j;
        begin
            balance = -10;
            for (j = 0; j < 10; j = j + 1) balance = balance + 2 * w[j];
        end
    endfunction

    // -----------------------------------------------------------------------
    // Expected picture
    // -----------------------------------------------------------------------
    localparam [11:0] BACKGROUND = 12'h223, GRID = 12'h555, WALL = 12'h222,
                      OPEN = 12'hEEE, START = 12'h35F, TARGET = 12'hF33,
                      GREEN = 12'h0E4;

    function [11:0] expected(input integer px, input integer py);
        integer row, col;
        begin
            row = py / 32; col = (px - 64) / 32;
            if (px < 64 || col >= COLS || row >= ROWS)  expected = BACKGROUND;
            else if (px % 32 == 0 || py % 32 == 0)      expected = GRID;
            else if (row == 0 && col == 0)              expected = START;
            else if (row == 2 && col == 4)              expected = TARGET;
            else if (PATH [row * COLS + col])           expected = GREEN;
            else if (WALLS[row * COLS + col])           expected = WALL;
            else                                        expected = OPEN;
        end
    endfunction

    // -----------------------------------------------------------------------
    // Timing and pixel checks
    // -----------------------------------------------------------------------
    reg        checking = 0, synced = 0;
    reg        de, hs, vs, de_q = 0, hs_q = 1, vs_q = 1;
    reg [2:0]  c0, c1, c2;
    reg [11:0] pix, want;
    integer x = 0, y = 0, frame = 0;
    integer since_de = 0, since_hs = 0, since_vs = 0;
    integer lit = 0, unlit = 0, lit_frames = 0, unlit_frames = 0;
    integer ppm = 0;
    integer dc0 = 0, dc1 = 0, dc2 = 0;

    always @(posedge word_ready) if (checking) begin
        c0 = control(w0); c1 = control(w1); c2 = control(w2);
        de = !c0[2];
        if (c1[2] !== c0[2] || c2[2] !== c0[2]) fail("DE differs", {c1[2], c2[2]}, c0[2]);
        if (!de) begin
            hs = c0[0]; vs = c0[1];
            if (c1[1:0] !== 0 || c2[1:0] !== 0) fail("control bits", {c1, c2}, 0);
        end

        // Start at the first vsync, so only whole frames are checked
        if (vs_q && !vs) begin
            if (synced) begin
                if (since_vs != 800 * 525)     fail("clocks per frame", since_vs, 420000);
                if (y != 480)                  fail("active lines", y, 480);
                if (since_de != 160 + 10*800)  fail("vertical front porch", since_de, 8160);
                if (lit != 0 && unlit == 0)    lit_frames   = lit_frames + 1;
                if (lit == 0 && unlit != 0)    unlit_frames = unlit_frames + 1;
                frame = frame + 1;
                $display("frame %0d: %0d path pixels lit, %0d not lit", frame, lit, unlit);
                if (ppm != 0) begin $fclose(ppm); ppm = 0; end
            end
            if (frame == 0 || (lit_frames == 0)) begin
                ppm = $fopen("tb_top_hdmi.ppm", "w");
                $fdisplay(ppm, "P3 640 480 15");
            end
            if (!synced) begin
                // Joined mid-stream: hsync last fell 144 clocks before vsync
                since_hs = 144; since_de = 8160;
            end
            synced = 1; since_vs = 0; y = 0; lit = 0; unlit = 0;
        end
        if (synced) begin
            if (!vs_q && vs && since_vs != 2 * 800) fail("vsync width", since_vs, 1600);
            if (hs_q && !hs) begin
                if (since_hs != 800) fail("clocks per line", since_hs, 800);
                if (since_de < 800 && since_de != 16)
                    fail("horizontal front porch", since_de, 16);
                since_hs = 0;
            end
            if (!hs_q && hs && since_hs != 96) fail("hsync width", since_hs, 96);
            if (de_q && !de) begin
                if (x != 640) fail("active pixels", x, 640);
                y = y + 1;
            end
            if (de && !de_q) begin x = 0; dc0 = 0; dc1 = 0; dc2 = 0; end
            if (de) begin
                dc0 = dc0 + balance(w0); dc1 = dc1 + balance(w1); dc2 = dc2 + balance(w2);
                if (dc0 > 10 || dc0 < -10) fail("DC balance, blue",  dc0, 0);
                if (dc1 > 10 || dc1 < -10) fail("DC balance, green", dc1, 0);
                if (dc2 > 10 || dc2 < -10) fail("DC balance, red",   dc2, 0);
                pix  = {data(w2) >> 4, 8'h00} | {data(w1) >> 4, 4'h0} | (data(w0) >> 4);
                want = expected(x, y);
                if (data(w0) % 17 != 0 || data(w1) % 17 != 0 || data(w2) % 17 != 0)
                    fail("8-bit colour", data(w0), 0);
                if (want == GREEN) begin
                    if (pix === GREEN)     lit   = lit + 1;
                    else if (pix === OPEN) unlit = unlit + 1;
                    else                   fail("path pixel", pix, want);
                end else if (pix !== want) fail("pixel", pix, want);
                if (ppm != 0) $fdisplay(ppm, "%0d %0d %0d", pix[11:8], pix[7:4], pix[3:0]);
                x = x + 1;
                since_de = 0;
            end
            if (!de) since_de = since_de + 1;
            since_hs = since_hs + 1;
        end
        since_vs = since_vs + 1;
        de_q = de; hs_q = hs; vs_q = vs;
    end

    // TMDS clock must be 25 MHz
    realtime t_ck = 0;
    always @(posedge ck_p) begin
        if (checking && t_ck != 0 && $realtime - t_ck != 40.0)
            fail("TMDS clock period (ns)", $realtime - t_ck, 40);
        t_ck = $realtime;
    end

    // -----------------------------------------------------------------------
    // Test sequence
    // -----------------------------------------------------------------------
    integer i;
    initial begin
        // No key is touched: the design must stay in its first state
        #20000;
        if (dut.rst !== 0)              fail("reset after PLL lock", dut.rst, 0);
        if (dut.u_core.fsm_state !== 0) fail("state with keys idle", dut.u_core.fsm_state, 0);

        // A first maze (4 x 4, all open), so the one checked is not the first
        for (i = 0; i < 3 + 16 + 4; i = i + 1) press(2);
        #20000;
        if (dut.u_core.fsm_state !== 11)
            fail("state after the first maze", dut.u_core.fsm_state, 11);
        press(2);

        press(2);                                   // begin
        press(0); press(2);                         // rows: 4 - 1 = 3
        press(1); press(2);                         // columns: 4 + 1 = 5
        for (i = 0; i < ROWS * COLS; i = i + 1) begin
            if (WALLS[i]) press(1);
            press(2);
        end
        press(2); press(2);                         // start (0, 0)
        press(1); press(1); press(2);               // target row 2
        press(1); press(1); press(1); press(1); press(2);   // target column 4
        #20000;
        if (dut.u_core.fsm_state !== 11)
            fail("state after solving", dut.u_core.fsm_state, 11);

        checking = 1;
        wait (frame == FRAMES);
        if (lit_frames == 0)   fail("frames with the path lit", 0, 1);
        if (unlit_frames == 0) fail("frames with the path not lit", 0, 1);

        if (errors == 0) $display("TEST PASSED: %0d HDMI frames checked", frame);
        else             $display("TEST FAILED: %0d errors", errors);
        $finish;
    end

    initial begin
        #(200_000_000);
        $display("TEST FAILED: timeout");
        $finish;
    end

endmodule
