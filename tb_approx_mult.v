`timescale 1ns/1ps
//==============================================================================
// tb_approx_mult.v
//  Part 1: every (weight address, data address) pair of two small memories is
//          multiplied; the table shows addresses, values, adjusted values, the
//          NAF representation of the adjusted weight, exact product, approximate
//          product and the error (approx - exact).
//  Part 2: NRAND random pairs -> error statistics and digit counts.
//==============================================================================
module tb_approx_mult;
    parameter N        = 16;
    parameter NRAND    = 5000;
    parameter W_SPREAD = 2000;       // part 2 weights in (-W_SPREAD, W_SPREAD); activations full range

    reg signed [N-1:0] wmem [0:7];   // weight memory
    reg signed [N-1:0] amem [0:7];   // data / activation memory
    reg signed [N-1:0] w, a;

    wire signed [N:0]     w_adj, a_adj;
    wire [1:0]            case_id;
    wire [N+1:0]          pos, neg;
    wire [7:0]            ndig;
    wire signed [2*N+1:0] approx;
    approx_mult #(.N(N)) dut (.w(w), .a(a), .w_adj(w_adj), .a_adj(a_adj), .case_id(case_id),
                              .pos(pos), .neg(neg), .ndig(ndig), .approx(approx));

    // reference NAF of the ORIGINAL weight (digit-count comparison only)
    wire [N:0] pos0, neg0;
    naf_encoder #(.N(N)) u_ref (.x(w), .pos(pos0), .neg(neg0));

    integer wa, da, i, seed, cnt0;
    reg signed [2*N+1:0] exact, err, abserr;
    real sum_abs, sum_red, sum_dig_adj, sum_dig_ref;
    integer nred, nexact;
    reg signed [2*N+1:0] max_abs;

    task show_digits;
        integer j;
        begin
            for (j = N+1; j >= 0; j = j - 1) begin
                if (pos[j]) $write(" +2^%0d", j);
                if (neg[j]) $write(" -2^%0d", j);
            end
        end
    endtask

    initial begin
        // example memories (13 x 15 is the case from the idea: 14 x 14 = 196 vs 195)
        wmem[0] = 13;   wmem[1] = 12;   wmem[2] = -13;  wmem[3] = 7;
        wmem[4] = 100;  wmem[5] = 255;  wmem[6] = -128; wmem[7] = 1001;
        amem[0] = 15;   amem[1] = 12;   amem[2] = -7;   amem[3] = 9;
        amem[4] = 33;   amem[5] = 64;   amem[6] = 31;   amem[7] = -500;

        $display("=====================================================================================================");
        $display(" PART 1 : all weight-address x data-address pairs        err = approx - exact");
        $display(" case: 0 both even | 1 weight odd (w-1) | 2 act odd (a-1) | 3 both odd (smaller+1, larger-1)");
        $display("=====================================================================================================");
        $display(" WA DA |      W       A |    W'      A' | case | NAF digits of W'                 |  exact  approx  error");
        for (wa = 0; wa < 8; wa = wa + 1) begin
            for (da = 0; da < 8; da = da + 1) begin
                w = wmem[wa]; a = amem[da]; #1;
                exact = w * a;
                err   = approx - exact;
                $write(" %2d %2d | %6d  %6d | %6d  %6d |  %0d   |", wa, da, w, a, w_adj, a_adj, case_id);
                show_digits;
                $display("  | %7d %7d %6d", exact, approx, err);
            end
        end

        // ---------------- part 2 : statistics
        seed = 32'h00C0FFEE;
        sum_abs = 0; sum_red = 0; nred = 0; nexact = 0; max_abs = 0;
        sum_dig_adj = 0; sum_dig_ref = 0;
        for (i = 0; i < NRAND; i = i + 1) begin
            w = $random(seed) % W_SPREAD;
            a = $random(seed);
            #1;
            exact  = w * a;
            err    = approx - exact;
            abserr = (err < 0) ? -err : err;
            sum_abs = sum_abs + abserr;
            if (abserr > max_abs) max_abs = abserr;
            if (err == 0) nexact = nexact + 1;
            if (exact != 0) begin
                sum_red = sum_red + (1.0 * abserr) / ((exact < 0) ? -exact : exact);
                nred = nred + 1;
            end
            cnt0 = 0;
            for (wa = 0; wa <= N; wa = wa + 1) cnt0 = cnt0 + pos0[wa] + neg0[wa];
            sum_dig_adj = sum_dig_adj + ndig;
            sum_dig_ref = sum_dig_ref + cnt0;
        end
        $display("=====================================================================================================");
        $display(" PART 2 : %0d random pairs (weights |w| < %0d, activations 16-bit full range)", NRAND, W_SPREAD);
        $display("   exactly correct products : %0d / %0d", nexact, NRAND);
        $display("   mean absolute error      : %f", sum_abs / NRAND);
        $display("   maximum absolute error   : %0d", max_abs);
        $display("   mean relative error      : %f %%", 100.0 * sum_red / nred);
        $display("   avg partial products     : %f (even-NAF)  vs  %f (plain NAF of the original weight)",
                 sum_dig_adj / NRAND, sum_dig_ref / NRAND);
        $display("=====================================================================================================");
        $finish;
    end
endmodule
