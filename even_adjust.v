//==============================================================================
// even_adjust.v -- make both operands even before multiplication
//   case 0 : both even                      -> unchanged (exact)
//   case 1 : weight odd, activation even    -> weight     = weight - 1
//   case 2 : weight even, activation odd    -> activation = activation - 1
//   case 3 : both odd : smaller +1, larger -1   (tie: weight+1, activation-1)
// Outputs are one bit wider than the inputs (e.g. 32767+1 needs 17 bits).
//==============================================================================
module even_adjust #(parameter N = 16)(
    input  wire signed [N-1:0] w,
    input  wire signed [N-1:0] a,
    output reg  signed [N:0]   w_adj,
    output reg  signed [N:0]   a_adj,
    output reg  [1:0]          case_id
);
    always @* begin
        w_adj   = w;                 // sign-extended copy
        a_adj   = a;
        case_id = 2'd0;
        if (w[0] & ~a[0]) begin
            w_adj = w - 1;  case_id = 2'd1;
        end else if (~w[0] & a[0]) begin
            a_adj = a - 1;  case_id = 2'd2;
        end else if (w[0] & a[0]) begin
            case_id = 2'd3;
            if (w <= a) begin w_adj = w + 1; a_adj = a - 1; end
            else        begin w_adj = w - 1; a_adj = a + 1; end
        end
    end
endmodule
