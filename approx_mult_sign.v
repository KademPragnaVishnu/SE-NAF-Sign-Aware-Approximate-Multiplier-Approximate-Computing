//==============================================================================
// approx_mult_sign.v -- shift-only approximate multiplier, policy P2 (sign-aware)
//   even_adjust_sign -> naf_encoder (adjusted weight) -> sum of +/-(a_adj << k)
//   ndig = number of partial products (0 when the adjusted activation is zero)
//==============================================================================
module approx_mult_sign #(parameter N = 16)(
    input  wire signed [N-1:0]   w,
    input  wire signed [N-1:0]   a,
    output wire signed [N:0]     w_adj,
    output wire signed [N:0]     a_adj,
    output wire [1:0]            case_id,
    output wire [1:0]            opt,
    output wire [N+1:0]          pos,          // NAF digits +1 of w_adj
    output wire [N+1:0]          neg,          // NAF digits -1 of w_adj
    output reg  [7:0]            ndig,
    output reg  signed [2*N+1:0] approx
);
    even_adjust_sign #(.N(N)) u_adj (.w(w), .a(a), .w_adj(w_adj), .a_adj(a_adj), .case_id(case_id), .opt(opt));
    naf_encoder #(.N(N+1)) u_naf (.x(w_adj), .pos(pos), .neg(neg));

    reg signed [2*N+1:0] ax, acc;
    integer i;
    always @* begin
        ax = a_adj; acc = 0; ndig = 0;
        for (i = 0; i <= N+1; i = i + 1) begin
            if (pos[i]) begin acc = acc + (ax <<< i); ndig = ndig + 1; end
            if (neg[i]) begin acc = acc - (ax <<< i); ndig = ndig + 1; end
        end
        if (a_adj == 0) ndig = 0;
        approx = acc;
    end
endmodule
