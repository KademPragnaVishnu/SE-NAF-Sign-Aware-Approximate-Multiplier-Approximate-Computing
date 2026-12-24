`timescale 1ns/1ps
//==============================================================================
// tb_wnaf_core.v -- behavioural test + cycle report on the Tcl console.
// Four cores with w = 2 (plain NAF/CSD), 3, 4, 5 receive identical random data;
// every PE result is checked against a plain signed multiply-accumulate.
// Edit K (<= MAXK) or the zero probability below to experiment.
//==============================================================================
module tb_wnaf_core;
    parameter INT_W = 16, SEG = 16, LANES = 4, LOG2_MAXLEN = 12;
    parameter ROWS = 4, COLS = 4, MAXK = 64, K = 64;
    parameter ZERO_PCT = 30;             // % of weights forced to zero
    parameter W_SPREAD = 900;            // weight magnitude (smaller => sparser bits)
    localparam NC  = 4;                  // number of w values tested: 2..5
    localparam AK  = $clog2(MAXK);
    localparam RW  = (ROWS > 1) ? $clog2(ROWS) : 1;
    localparam CW  = (COLS > 1) ? $clog2(COLS) : 1;
    localparam NPE = ROWS * COLS;
    localparam RIW = (NPE > 1) ? $clog2(NPE) : 1;
    localparam KW  = AK + 2;

    reg clk = 0, rst = 1;
    always #5 clk = ~clk;

    reg              w_we = 0, a_we = 0, start = 0;
    reg  [RW+AK-1:0] w_addr = 0;
    reg  [CW+AK-1:0] a_addr = 0;
    reg  [INT_W-1:0] w_data = 0, a_data = 0;
    reg  [KW-1:0]    klen = K;
    reg  [RIW-1:0]   res_idx = 0;

    wire [NC-1:0]    done_v, busy_v;
    wire [64*NC-1:0] res_v;
    wire [32*NC-1:0] ct_v, cb_v;

    genvar g;
    generate
        for (g = 0; g < NC; g = g + 1) begin : dut
            wnaf_core #(.INT_W(INT_W), .W(g+2), .SEG(SEG), .LANES(LANES), .LOG2_MAXLEN(LOG2_MAXLEN),
                        .ROWS(ROWS), .COLS(COLS), .MAXK(MAXK)) u (
                .clk(clk), .rst(rst), .w_we(w_we), .w_addr(w_addr), .w_data(w_data),
                .a_we(a_we), .a_addr(a_addr), .a_data(a_data), .start(start), .klen(klen),
                .busy(busy_v[g]), .done(done_v[g]), .res_idx(res_idx), .res_data(res_v[64*g +: 64]),
                .cyc_total(ct_v[32*g +: 32]), .cyc_boost(cb_v[32*g +: 32]));
        end
    endgenerate

    reg signed [INT_W-1:0] tw [0:ROWS*K-1];
    reg signed [INT_W-1:0] ta [0:COLS*K-1];
    reg signed [63:0]      refv;
    integer r, c, k, p, w, errors, timeout, seed;
    integer ct, cb;

    initial begin
        seed = 32'h1234ABCD;
        for (r = 0; r < ROWS*K; r = r + 1)
            tw[r] = (($random(seed) & 32'h7FFFFFFF) % 100 < ZERO_PCT) ? 0 : ($random(seed) % W_SPREAD);
        for (c = 0; c < COLS*K; c = c + 1)
            ta[c] = $random(seed);
        repeat (10) @(posedge clk);
        rst = 0;
        repeat (3) @(posedge clk);
        for (r = 0; r < ROWS; r = r + 1)
            for (k = 0; k < K; k = k + 1) begin
                @(posedge clk); w_we <= 1; w_addr <= r*MAXK + k; w_data <= tw[r*K+k];
            end
        @(posedge clk); w_we <= 0;
        for (c = 0; c < COLS; c = c + 1)
            for (k = 0; k < K; k = k + 1) begin
                @(posedge clk); a_we <= 1; a_addr <= c*MAXK + k; a_data <= ta[c*K+k];
            end
        @(posedge clk); a_we <= 0;
        klen <= K;
        @(posedge clk); start <= 1;
        @(posedge clk); start <= 0;
        timeout = 0;
        while (!(&done_v) && timeout < 500000) begin @(posedge clk); timeout = timeout + 1; end
        if (!(&done_v)) begin $display("FAIL: timeout"); $finish; end

        $display("=====================================================================");
        $display(" w-NAF Bit-Cigma  %0dx%0d array, SEG=%0d, LANES=%0d, K=%0d, INT%0d",
                 ROWS, COLS, SEG, LANES, K, INT_W);
        $display("=====================================================================");
        for (w = 0; w < NC; w = w + 1) begin
            errors = 0;
            for (p = 0; p < NPE; p = p + 1) begin
                res_idx = p; #1;
                refv = 0;
                for (k = 0; k < K; k = k + 1)
                    refv = refv + tw[(p/COLS)*K + k] * ta[(p%COLS)*K + k];
                if (res_v[64*w +: 64] !== refv) begin
                    errors = errors + 1;
                    if (errors < 4) $display("  w=%0d PE%0d got %0d expected %0d", w+2, p, $signed(res_v[64*w +: 64]), refv);
                end
            end
            ct = ct_v[32*w +: 32]; cb = cb_v[32*w +: 32];
            $display(" w=%0d : cycles total = %0d   compute (segmented dot product) = %0d   errors = %0d  %s",
                     w+2, ct, cb, errors, (errors == 0) ? "PASS" : "FAIL");
        end
        $display("=====================================================================");
        $finish;
    end
endmodule
