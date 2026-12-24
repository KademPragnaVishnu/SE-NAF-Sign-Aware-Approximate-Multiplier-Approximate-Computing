//==============================================================================
// naf_encoder.v -- plain NAF (canonical signed digit) recoding, N-bit signed input
//   x = sum_i (pos[i] - neg[i]) * 2^i          i = 0..N
//   pos[i]=1 -> digit +1 at position i,  neg[i]=1 -> digit -1,  both 0 -> digit 0
//   For an EVEN input, digit 0 is always zero, so every digit is a pure shift 2^i, i>=1.
//==============================================================================
module naf_encoder #(parameter N = 17)(
    input  wire signed [N-1:0] x,
    output reg  [N:0]          pos,
    output reg  [N:0]          neg
);
    reg signed [N+2:0] t;
    integer i, dv;
    always @* begin
        t   = x;
        pos = {(N+1){1'b0}};
        neg = {(N+1){1'b0}};
        for (i = 0; i <= N; i = i + 1) begin
            if (t[0]) begin
                dv = t[1] ? -1 : 1;              // t mod 4 == 3 -> -1, == 1 -> +1
                if (dv > 0) pos[i] = 1'b1; else neg[i] = 1'b1;
                t = t - dv;
            end
            t = t >>> 1;
        end
    end
endmodule
