//============================================================================
// Module: tmds_encoder
// Description: DVI 1.0 TMDS 8b/10b encoder. Converts 8-bit pixel data to
//              10-bit TMDS encoded words with transition minimization and
//              DC balance. During blanking (de=0), encodes 2-bit control
//              signals (hsync/vsync on channel 0).
//============================================================================
module tmds_encoder (
    input  wire       clk,
    input  wire       rst,
    input  wire [7:0] din,      // 8-bit pixel data
    input  wire [1:0] cin,      // 2-bit control {vsync, hsync} (channel 0)
    input  wire       de,       // data enable (1=active video, 0=blanking)
    output reg  [9:0] dout      // 10-bit TMDS encoded output
);

    // -----------------------------------------------------------------------
    // Step 1: Count number of 1s in input data
    // -----------------------------------------------------------------------
    wire [3:0] n1d = din[0] + din[1] + din[2] + din[3]
                   + din[4] + din[5] + din[6] + din[7];

    // -----------------------------------------------------------------------
    // Step 2: Choose XOR or XNOR path to minimize transitions
    // -----------------------------------------------------------------------
    wire xnor_path = (n1d > 4'd4) || (n1d == 4'd4 && !din[0]);

    // -----------------------------------------------------------------------
    // Step 3: Generate transition-minimized 9-bit intermediate word
    // -----------------------------------------------------------------------
    wire [8:0] q_m;
    assign q_m[0] = din[0];
    assign q_m[1] = xnor_path ? ~(din[1] ^ q_m[0]) : (din[1] ^ q_m[0]);
    assign q_m[2] = xnor_path ? ~(din[2] ^ q_m[1]) : (din[2] ^ q_m[1]);
    assign q_m[3] = xnor_path ? ~(din[3] ^ q_m[2]) : (din[3] ^ q_m[2]);
    assign q_m[4] = xnor_path ? ~(din[4] ^ q_m[3]) : (din[4] ^ q_m[3]);
    assign q_m[5] = xnor_path ? ~(din[5] ^ q_m[4]) : (din[5] ^ q_m[4]);
    assign q_m[6] = xnor_path ? ~(din[6] ^ q_m[5]) : (din[6] ^ q_m[5]);
    assign q_m[7] = xnor_path ? ~(din[7] ^ q_m[6]) : (din[7] ^ q_m[6]);
    assign q_m[8] = ~xnor_path;  // 1 = XOR path, 0 = XNOR path

    // -----------------------------------------------------------------------
    // Step 4: Count 1s and 0s in q_m[7:0] for DC balance
    // -----------------------------------------------------------------------
    wire [3:0] n1q = q_m[0] + q_m[1] + q_m[2] + q_m[3]
                   + q_m[4] + q_m[5] + q_m[6] + q_m[7];
    wire [3:0] n0q = 4'd8 - n1q;

    // -----------------------------------------------------------------------
    // Step 5: DC balance with running disparity counter
    // -----------------------------------------------------------------------
    reg signed [4:0] cnt;  // running disparity

    wire balanced  = (cnt == 0) || (n1q == 4'd4);
    wire need_inv  = (cnt > 0 && n1q > 4'd4) ||
                     (cnt < 0 && n1q < 4'd4);

    always @(posedge clk or posedge rst) begin
        if (rst) begin
            dout <= 10'b1101010100;
            cnt  <= 5'sd0;
        end else if (!de) begin
            // ----- Blanking: send control words, reset disparity -----
            cnt <= 5'sd0;
            case (cin)
                2'b00:   dout <= 10'b1101010100;
                2'b01:   dout <= 10'b0010101011;
                2'b10:   dout <= 10'b0101010100;
                default: dout <= 10'b1010101011;
            endcase
        end else begin
            // ----- Active video: DC-balanced encoding -----
            if (balanced) begin
                dout[9]   <= ~q_m[8];
                dout[8]   <= q_m[8];
                dout[7:0] <= q_m[8] ? q_m[7:0] : ~q_m[7:0];
                if (!q_m[8])
                    cnt <= cnt + $signed({1'b0, n0q}) - $signed({1'b0, n1q});
                else
                    cnt <= cnt + $signed({1'b0, n1q}) - $signed({1'b0, n0q});
            end else if (need_inv) begin
                // Invert data to reduce disparity
                dout[9]   <= 1'b1;
                dout[8]   <= q_m[8];
                dout[7:0] <= ~q_m[7:0];
                cnt <= cnt + $signed({3'b0, q_m[8], 1'b0})
                           + $signed({1'b0, n0q})
                           - $signed({1'b0, n1q});
            end else begin
                // Keep data as-is
                dout[9]   <= 1'b0;
                dout[8]   <= q_m[8];
                dout[7:0] <= q_m[7:0];
                cnt <= cnt - $signed({3'b0, ~q_m[8], 1'b0})
                           + $signed({1'b0, n1q})
                           - $signed({1'b0, n0q});
            end
        end
    end

endmodule
