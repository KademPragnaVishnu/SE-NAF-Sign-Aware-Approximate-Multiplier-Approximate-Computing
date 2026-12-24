//==============================================================================
// approx_mult.v -- shift-only approximate multiplier
//   1. even_adjust : make weight and activation even
//   2. naf_encoder : NAF digits of the adjusted weight (all digits are +/-2^k, k>=1)
//   3. product     = sum of +/-(a_adj << k)   -> only shifts and add/sub, no odd multiples
//==============================================================================
module approx_mult #(parameter N = 16)(
    input  wire signed [N-1:0]   w,
    input  wire signed [N-1:0]   a,
    output wire signed [N:0]     w_adj,
    output wire signed [N:0]     a_adj,
    output wire [1:0]            case_id,
    output wire [N+1:0]          pos,          // NAF digits of w_adj (+1)
    output wire [N+1:0]          neg,          // NAF digits of w_adj (-1)
    output reg  [7:0]            ndig,         // number of non-zero digits = partial products
    output reg  signed [2*N+1:0] approx        // approximate product
);
    even_adjust #(.N(N)) u_adj (.w(w), .a(a), .w_adj(w_adj), .a_adj(a_adj), .case_id(case_id));
    naf_encoder #(.N(N+1)) u_naf (.x(w_adj), .pos(pos), .neg(neg));

    reg signed [2*N+1:0] ax, acc;
    integer i;
    always @* begin
        ax   = a_adj;
        acc  = 0;
        ndig = 0;
        for (i = 0; i <= N+1; i = i + 1) begin
            if (pos[i]) begin acc = acc + (ax <<< i); ndig = ndig + 1; end
            if (neg[i]) begin acc = acc - (ax <<< i); ndig = ndig + 1; end
        end
        approx = acc;
    end
endmodule
