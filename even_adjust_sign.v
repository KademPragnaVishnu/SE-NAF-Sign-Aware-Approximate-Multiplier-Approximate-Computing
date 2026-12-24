//==============================================================================
// even_adjust_sign.v  --  Policy P2 (SIGN): make both operands even, sign-aware
//
//   both even            : unchanged                      (case 0, exact)
//   weight odd only      : weight - 1                     (case 1, error = -a)
//   activation odd only  : activation - 1                 (case 2, error = -w)
//   both odd             : best of four options           (case 3)
//        s = w + a,  d = a - w
//        option A (w+1, a+1)  error  s + 1
//        option B (w-1, a-1)  error  1 - s
//        option C (w+1, a-1)  error  d - 1
//        option D (w-1, a+1)  error -d - 1
//        the option with the smallest |error| is used (ties: A, B, C, D order).
//        Same sign     -> C or D  (smaller+1, larger-1)
//        Opposite sign -> A or B  (both moved the same way)
// Adjusted values are one bit wider (e.g. 32767 + 1).
// opt : 0=A 1=B 2=C 3=D (only meaningful when case_id = 3)
//==============================================================================
module even_adjust_sign #(parameter N = 16)(
    input  wire signed [N-1:0] w,
    input  wire signed [N-1:0] a,
    output reg  signed [N:0]   w_adj,
    output reg  signed [N:0]   a_adj,
    output reg  [1:0]          case_id,
    output reg  [1:0]          opt
);
    function integer iabs; input integer x; begin iabs = (x < 0) ? -x : x; end endfunction

    integer wi, ai, s, d, eA, eB, eC, eD, bc;
    always @* begin
        wi = w; ai = a;
        w_adj = w; a_adj = a; case_id = 2'd0; opt = 2'd0;
        s = 0; d = 0; eA = 0; eB = 0; eC = 0; eD = 0; bc = 0;
        if (!w[0] && !a[0]) begin
            case_id = 2'd0;
        end else if (w[0] && !a[0]) begin
            case_id = 2'd1;  w_adj = w - 1;
        end else if (!w[0] && a[0]) begin
            case_id = 2'd2;  a_adj = a - 1;
        end else begin
            case_id = 2'd3;
            s = wi + ai;  d = ai - wi;
            eA = s + 1;   eB = 1 - s;   eC = d - 1;   eD = -d - 1;
            opt = 2'd0;  bc = iabs(eA);
            if (iabs(eB) < bc) begin opt = 2'd1; bc = iabs(eB); end
            if (iabs(eC) < bc) begin opt = 2'd2; bc = iabs(eC); end
            if (iabs(eD) < bc) begin opt = 2'd3; bc = iabs(eD); end
            case (opt)
                2'd0:    begin w_adj = w + 1; a_adj = a + 1; end
                2'd1:    begin w_adj = w - 1; a_adj = a - 1; end
                2'd2:    begin w_adj = w + 1; a_adj = a - 1; end
                default: begin w_adj = w - 1; a_adj = a + 1; end
            endcase
        end
    end
endmodule
