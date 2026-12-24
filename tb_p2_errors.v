`timescale 1ns/1ps
//==============================================================================
// tb_p2_errors.v -- error measurement of policy P2 (sign-aware even-NAF multiplier)
//
//   PART 1 : example pairs (weight address, data address, values, adjusted values, NAF digits,
//            exact product, approximate product, signed error, relative error)
//   PART 2 : a sample of random pairs, same columns
//   PART 3 : statistics over NTRIAL dot products of length K  (K*NTRIAL products)
//            3a  per-product error metrics   (ER, MED, ME, MSE, RMSE, NMED, MRED, WCE, WCRE, PRED, SNR)
//            3b  error split by case (both even / weight odd / activation odd / both odd)
//            3c  error direction and relative-error histogram
//            3d  work: partial products and cycles versus plain NAF
//            3e  dot-product error metrics (errors accumulate over K products)
//   NOTE: PART 3 needs NTRIAL*K ns of simulation time.  Vivado runs only 1000 ns by default,
//         so after PART 2 appears type   run all   in the Tcl console.
//==============================================================================
module tb_p2_errors;
    parameter N          = 16;
    parameter NTRIAL     = 1000;     // number of dot products
    parameter K          = 64;       // dot-product length (multiple of 16)
    parameter W_SIGMA    = 200;      // weight      ~ N(0, W_SIGMA^2)
    parameter A_SIGMA    = 3000;     // activation scale
    parameter A_MODE     = 0;        // 0 half-normal (ReLU-like) | 1 normal | 2 uniform 16-bit
    parameter W_ZERO_PCT = 0;        // % of weights forced to zero
    parameter NSHOW      = 20;       // random pairs listed in PART 2
    parameter NDOT_SHOW  = 5;        // dot products listed in PART 3e

    reg  signed [N-1:0]        w, a;
    wire signed [N:0]          w_adj, a_adj;
    wire [1:0]                 case_id, opt;
    wire [N+1:0]               pos, neg;
    wire [7:0]                 ndig;
    wire signed [2*N+1:0]      approx;
    approx_mult_sign #(.N(N)) dut (.w(w), .a(a), .w_adj(w_adj), .a_adj(a_adj), .case_id(case_id), .opt(opt),
                                   .pos(pos), .neg(neg), .ndig(ndig), .approx(approx));

    // plain NAF of the ORIGINAL weight: digit count of the exact design, used as cycle reference
    wire [N:0] pos0, neg0;
    naf_encoder #(.N(N)) u_ref (.x(w), .pos(pos0), .neg(neg0));

    //------------------------------------------------------------------ random data
    integer seed;
    function real u01; input integer dummy;
        begin u01 = (($random(seed) & 32'h7FFFFFFF) + 1.0) / 2147483649.0; end
    endfunction
    function real gauss; input integer dummy;
        real u1, u2;
        begin u1 = u01(0); u2 = u01(0); gauss = $sqrt(-2.0 * $ln(u1)) * $cos(6.283185307179586 * u2); end
    endfunction
    function integer clip16; input real x;
        integer v;
        begin v = $rtoi(x); if (v > 32767) v = 32767; if (v < -32768) v = -32768; clip16 = v; end
    endfunction
    function integer max4; input integer x0, x1, x2, x3;
        integer m;
        begin m = x0; if (x1 > m) m = x1; if (x2 > m) m = x2; if (x3 > m) m = x3; max4 = m; end
    endfunction
    function integer popcnt; input [N:0] v;
        integer i, c;
        begin c = 0; for (i = 0; i <= N; i = i + 1) c = c + v[i]; popcnt = c; end
    endfunction

    task draw_pair;                      // fills w and a with a new random pair
        real gx;
        begin
            if (($random(seed) & 32'h7FFFFFFF) % 100 < W_ZERO_PCT) w = 0;
            else w = clip16(gauss(0) * W_SIGMA);
            case (A_MODE)
                0: begin gx = gauss(0); a = clip16(((gx < 0.0) ? -gx : gx) * A_SIGMA); end
                1: a = clip16(gauss(0) * A_SIGMA);
                default: a = $random(seed);
            endcase
        end
    endtask

    task show_digits;
        integer j;
        begin
            for (j = N+1; j >= 0; j = j - 1) begin
                if (pos[j]) $write(" +2^%0d", j);
                if (neg[j]) $write(" -2^%0d", j);
            end
        end
    endtask

    task show_case;                      // prints case and, for both-odd, the chosen option letter
        begin
            case (case_id)
                2'd0: $write("0   ");
                2'd1: $write("1   ");
                2'd2: $write("2   ");
                default: case (opt) 2'd0: $write("3-A "); 2'd1: $write("3-B "); 2'd2: $write("3-C "); default: $write("3-D "); endcase
            endcase
        end
    endtask

    //------------------------------------------------------------------ variables
    reg signed [63:0] exact, apr, err, exact_dot, eacc;
    real x_r, e_r, ae, rel, dx_r, de_r;
    integer wa, k, t, lane, nprod, ndv, ndr, b, cs;
    reg signed [N-1:0] wmem [0:13];
    reg signed [N-1:0] amem [0:13];

    // global accumulators
    real s_abs, s_sgn, s_sq, s_x2, s_rel, m_abs, m_rel, s_nd, s_ndr;
    integer c_err, c_rel, c_p1, c_p5, c_pos, c_neg, cyc, cycr;
    integer lsum [0:3];
    integer lref [0:3];
    // per case
    integer cc_n [0:3], cc_err [0:3], cc_relc [0:3];
    real    cc_abs [0:3], cc_sgn [0:3], cc_max [0:3], cc_rel [0:3];
    // histogram of relative error
    integer hist [0:6];
    // dot product
    real d_abs, d_sgn, d_sq, d_x, d_rel, d_max;
    integer d_crel, d_cerr;

    task print_row;                      // generic example row
        input integer addr_w, addr_a;
        begin
            exact = w * a; apr = approx; err = apr - exact; x_r = exact; e_r = err;
            ae = (e_r < 0) ? -e_r : e_r;
            $write(" %2d %2d | %6d %7d | %6d %7d | ", addr_w, addr_a, w, a, w_adj, a_adj);
            show_case;
            $write("| %10d %10d %8d |", exact, apr, err);
            if (exact != 0) $write(" %8.3f%%", 100.0 * ae / ((x_r < 0) ? -x_r : x_r)); else $write("       n/a");
            $write(" |");
            show_digits;
            $write("\n");
        end
    endtask

    initial begin
        wmem[0]=13;  wmem[1]=12;  wmem[2]=-13; wmem[3]=7;    wmem[4]=100;  wmem[5]=255; wmem[6]=-128;
        wmem[7]=1001; wmem[8]=3;  wmem[9]=5;   wmem[10]=-13; wmem[11]=15;  wmem[12]=1;   wmem[13]=32767;
        amem[0]=15;  amem[1]=12;  amem[2]=-7;  amem[3]=9;    amem[4]=33;   amem[5]=64;  amem[6]=31;
        amem[7]=-500; amem[8]=1001; amem[9]=7; amem[10]=15;  amem[11]=-13; amem[12]=1;  amem[13]=32767;

        $display("NOTE: PART 3 needs about %0d ns of simulation time. If the console stops after PART 2, type:  run all", NTRIAL * K);
        $display("");
        $display("==============================================================================================================================");
        $display(" PART 1 : example pairs, policy P2 (sign-aware)      error = approx - exact");
        $display(" case: 0 both even | 1 weight odd (w-1) | 2 activation odd (a-1) | 3 both odd, option A(w+1,a+1) B(w-1,a-1) C(w+1,a-1) D(w-1,a+1)");
        $display("==============================================================================================================================");
        $display(" WA DA |      W       A |     W'      A' | case |      exact     approx    error |   rel.err | NAF digits of W'");
        for (wa = 0; wa < 14; wa = wa + 1) begin
            w = wmem[wa]; a = amem[wa]; #1;
            print_row(wa, wa);
        end

        seed = 32'h5EED1234;
        $display("");
        $display("==============================================================================================================================");
        $display(" PART 2 : %0d random pairs (weights ~ N(0,%0d^2), activation mode %0d, scale %0d)", NSHOW, W_SIGMA, A_MODE, A_SIGMA);
        $display("==============================================================================================================================");
        $display(" #  #  |      W       A |     W'      A' | case |      exact     approx    error |   rel.err | NAF digits of W'");
        for (wa = 0; wa < NSHOW; wa = wa + 1) begin
            draw_pair; #1;
            print_row(wa, wa);
        end

        //-------------------------------------------------------------- PART 3 statistics
        $display("");
        $display(" PART 3 is running (%0d dot products x %0d products) ...", NTRIAL, K);
        seed = 32'h5EED1234;
        s_abs = 0; s_sgn = 0; s_sq = 0; s_x2 = 0; s_rel = 0; m_abs = 0; m_rel = 0; s_nd = 0; s_ndr = 0;
        c_err = 0; c_rel = 0; c_p1 = 0; c_p5 = 0; c_pos = 0; c_neg = 0; cyc = 0; cycr = 0; nprod = 0;
        for (b = 0; b < 4; b = b + 1) begin
            lsum[b] = 0; lref[b] = 0; cc_n[b] = 0; cc_err[b] = 0; cc_relc[b] = 0;
            cc_abs[b] = 0; cc_sgn[b] = 0; cc_max[b] = 0; cc_rel[b] = 0;
        end
        for (b = 0; b < 7; b = b + 1) hist[b] = 0;
        d_abs = 0; d_sgn = 0; d_sq = 0; d_x = 0; d_rel = 0; d_max = 0; d_crel = 0; d_cerr = 0;

        for (t = 0; t < NTRIAL; t = t + 1) begin
            if ((t % 100) == 0 && t > 0) $display("   ... %0d / %0d dot products done", t, NTRIAL);
            exact_dot = 0; eacc = 0;
            for (k = 0; k < K; k = k + 1) begin
                draw_pair; #1;
                exact = w * a; apr = approx; err = apr - exact;
                exact_dot = exact_dot + exact; eacc = eacc + err;
                nprod = nprod + 1; lane = (k % 16) / 4;
                x_r = exact; e_r = err; ae = (e_r < 0) ? -e_r : e_r;
                ndv = ndig; ndr = popcnt(pos0) + popcnt(neg0); if (a == 0) ndr = 0;
                lsum[lane] = lsum[lane] + ndv; lref[lane] = lref[lane] + ndr;
                s_nd = s_nd + ndv; s_ndr = s_ndr + ndr;
                s_abs = s_abs + ae; s_sgn = s_sgn + e_r; s_sq = s_sq + e_r * e_r; s_x2 = s_x2 + x_r * x_r;
                if (ae > m_abs) m_abs = ae;
                if (err != 0) c_err = c_err + 1;
                if (err > 0) c_pos = c_pos + 1;
                if (err < 0) c_neg = c_neg + 1;
                cs = case_id;
                cc_n[cs] = cc_n[cs] + 1; cc_abs[cs] = cc_abs[cs] + ae; cc_sgn[cs] = cc_sgn[cs] + e_r;
                if (err != 0) cc_err[cs] = cc_err[cs] + 1;
                if (ae > cc_max[cs]) cc_max[cs] = ae;
                if (exact != 0) begin
                    rel = ae / ((x_r < 0) ? -x_r : x_r);
                    s_rel = s_rel + rel; c_rel = c_rel + 1;
                    cc_rel[cs] = cc_rel[cs] + rel; cc_relc[cs] = cc_relc[cs] + 1;
                    if (rel > m_rel) m_rel = rel;
                    if (rel <= 0.01) c_p1 = c_p1 + 1;
                    if (rel <= 0.05) c_p5 = c_p5 + 1;
                    if (err == 0)        hist[0] = hist[0] + 1;
                    else if (rel <= 0.001) hist[1] = hist[1] + 1;
                    else if (rel <= 0.01)  hist[2] = hist[2] + 1;
                    else if (rel <= 0.05)  hist[3] = hist[3] + 1;
                    else if (rel <= 0.10)  hist[4] = hist[4] + 1;
                    else if (rel <= 0.50)  hist[5] = hist[5] + 1;
                    else                   hist[6] = hist[6] + 1;
                end
                if ((k % 16) == 15) begin
                    cyc  = cyc  + max4(lsum[0], lsum[1], lsum[2], lsum[3]);
                    cycr = cycr + max4(lref[0], lref[1], lref[2], lref[3]);
                    for (b = 0; b < 4; b = b + 1) begin lsum[b] = 0; lref[b] = 0; end
                end
            end
            // dot-product error (running error == dot-product error)
            dx_r = exact_dot; dx_r = (dx_r < 0) ? -dx_r : dx_r; de_r = eacc; ae = (de_r < 0) ? -de_r : de_r;
            d_sgn = d_sgn + de_r; d_abs = d_abs + ae; d_sq = d_sq + de_r * de_r; d_x = d_x + dx_r;
            if (ae > d_max) d_max = ae;
            if (eacc != 0) d_cerr = d_cerr + 1;
            if (dx_r > 0.0) begin d_rel = d_rel + ae / dx_r; d_crel = d_crel + 1; end
            if (t < NDOT_SHOW) begin
                if (t == 0) begin
                    $display("");
                    $display(" first %0d dot products (K=%0d):   exact dot      approx dot      error    rel.err", NDOT_SHOW, K);
                end
                $display("   dot %0d                         %12d %15d %10d %9.4f%%", t, exact_dot, exact_dot + eacc, eacc,
                         (dx_r > 0.0) ? 100.0 * ae / dx_r : 0.0);
            end
        end

        //-------------------------------------------------------------- report
        $display("");
        $display("==============================================================================================================================");
        $display(" PART 3 : policy P2 statistics: %0d dot products, K = %0d, %0d products", NTRIAL, K, nprod);
        $display("          weights ~ N(0,%0d^2), activation mode %0d (scale %0d)", W_SIGMA, A_MODE, A_SIGMA);
        $display("==============================================================================================================================");
        $display(" 3a  PER-PRODUCT ERROR METRICS");
        $display("   ER    error rate (products with error)      : %10.4f %%", 100.0 * c_err / nprod);
        $display("   MED   mean absolute error (MAE)             : %10.4f", s_abs / nprod);
        $display("   ME    mean signed error (bias)              : %10.4f", s_sgn / nprod);
        $display("   MSE   mean squared error                    : %10.4f", s_sq / nprod);
        $display("   RMSE  root mean squared error               : %10.4f", $sqrt(s_sq / nprod));
        $display("   NMED  MED / 2^30 (max product)              : %10.4f ppm", (s_abs / nprod) / 1073741824.0 * 1.0e6);
        $display("   MRED  mean relative error                   : %10.4f %%", (c_rel > 0) ? 100.0 * s_rel / c_rel : 0.0);
        $display("   WCE   worst-case absolute error             : %10.4f", m_abs);
        $display("   WCRE  worst-case relative error             : %10.4f %%", 100.0 * m_rel);
        $display("   PRED1 products with relative error <= 1%%    : %10.4f %%", (c_rel > 0) ? 100.0 * c_p1 / c_rel : 0.0);
        $display("   PRED5 products with relative error <= 5%%    : %10.4f %%", (c_rel > 0) ? 100.0 * c_p5 / c_rel : 0.0);
        $display("   SNR   10log10(sum exact^2 / sum error^2)    : %10.4f dB", (s_sq > 0.0) ? 10.0 * $log10(s_x2 / s_sq) : 999.0);
        $display("");
        $display(" 3b  ERROR SPLIT BY CASE");
        $display("   case | situation        | share %%  | error rate %% | mean error |  MED (|err|) | max |err| | MRED %%");
        for (b = 0; b < 4; b = b + 1) begin
            case (b)
                0: $write("    0   | both even        |");
                1: $write("    1   | weight odd       |");
                2: $write("    2   | activation odd   |");
                default: $write("    3   | both odd         |");
            endcase
            if (cc_n[b] > 0)
                $display(" %7.3f | %11.3f  | %10.3f | %12.3f | %9.1f | %8.4f", 100.0 * cc_n[b] / nprod, 100.0 * cc_err[b] / cc_n[b], cc_sgn[b] / cc_n[b],
                         cc_abs[b] / cc_n[b], cc_max[b], (cc_relc[b] > 0) ? 100.0 * cc_rel[b] / cc_relc[b] : 0.0);
            else $display("   (no products)");
        end
        $display("");
        $display(" 3c  ERROR DIRECTION AND RELATIVE-ERROR HISTOGRAM");
        $display("   positive error (approx > exact)             : %8.3f %%", 100.0 * c_pos / nprod);
        $display("   negative error (approx < exact)             : %8.3f %%", 100.0 * c_neg / nprod);
        $display("   zero error                                  : %8.3f %%", 100.0 * (nprod - c_err) / nprod);
        $display("   relative error = 0 (exact)                  : %8.3f %%", 100.0 * hist[0] / c_rel);
        $display("   0 < rel <= 0.1%%                             : %8.3f %%", 100.0 * hist[1] / c_rel);
        $display("   0.1%% < rel <= 1%%                            : %8.3f %%", 100.0 * hist[2] / c_rel);
        $display("   1%% < rel <= 5%%                              : %8.3f %%", 100.0 * hist[3] / c_rel);
        $display("   5%% < rel <= 10%%                             : %8.3f %%", 100.0 * hist[4] / c_rel);
        $display("   10%% < rel <= 50%%                            : %8.3f %%", 100.0 * hist[5] / c_rel);
        $display("   rel > 50%%                                   : %8.3f %%", 100.0 * hist[6] / c_rel);
        $display("");
        $display(" 3d  WORK (lane model: 4 segments of 16, 4 lanes of 4 items, busiest lane counted)");
        $display("   avg partial products / product, P2          : %8.4f", s_nd / nprod);
        $display("   avg partial products / product, exact NAF   : %8.4f", s_ndr / nprod);
        $display("   cycles per %0d-item dot product, P2          : %8.2f", K, 1.0 * cyc / NTRIAL);
        $display("   cycles per %0d-item dot product, exact NAF   : %8.2f", K, 1.0 * cycr / NTRIAL);
        $display("   cycle saving versus exact NAF               : %8.3f %%", (cycr > 0) ? 100.0 * (1.0 - 1.0 * cyc / cycr) : 0.0);
        $display("");
        $display(" 3e  DOT-PRODUCT (K=%0d) ERROR METRICS  (errors of the %0d products add up)", K, K);
        $display("   mean |dot error|                            : %12.4f", d_abs / NTRIAL);
        $display("   mean signed dot error (bias)                : %12.4f", d_sgn / NTRIAL);
        $display("   RMSE of dot error                           : %12.4f", $sqrt(d_sq / NTRIAL));
        $display("   NMED  sum|error| / sum|exact dot|           : %12.4f %%", (d_x > 0.0) ? 100.0 * d_abs / d_x : 0.0);
        $display("   MRED  mean |error| / |exact dot|            : %12.4f %%", (d_crel > 0) ? 100.0 * d_rel / d_crel : 0.0);
        $display("   worst-case |dot error|                      : %12.4f", d_max);
        $display("   dot products with any error                 : %12.4f %%", 100.0 * d_cerr / NTRIAL);
        $display("==============================================================================================================================");
        $display(" legend: ER inexact share | MED mean abs err | ME bias | MSE/RMSE squared-error | NMED MED/2^30 | MRED mean |err|/|exact|");
        $display("         WCE/WCRE worst case | PRED share within 1%%/5%% | SNR signal-to-error power | cycles from lane model");
        $display("==============================================================================================================================");
        $finish;
    end
endmodule
