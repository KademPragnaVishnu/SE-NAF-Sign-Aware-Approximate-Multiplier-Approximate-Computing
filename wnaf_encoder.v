//==============================================================================
// wnaf_encoder.v -- width-w NAF (w-NAF) recoding of an N-bit two's complement number
//   * digits are 0 or odd values in [-(2^(W-1)-1), +(2^(W-1)-1)]
//   * any two non-zero digits are at least W positions apart  (W=2 -> ordinary NAF/CSD)
//   * N+1 digit positions, value = sum d[i] * 2^i
// Digit field (DB = 2+MBW bits) at digits[i*DB +: DB] :
//   bit 0        ev  : digit non-zero
//   bit 1        sgn : digit negative
//   bits [2+:MBW] mi : magnitude index, |d| = 2*mi + 1
//==============================================================================
module wnaf_encoder #(
    parameter N = 16,
    parameter W = 4                       // W >= 2
)(
    input  wire [N-1:0] x,
    output wire [(N+1)*(2+((W>2)?(W-2):1))-1:0] digits
);
    localparam ND  = N + 1;
    localparam MBW = (W > 2) ? (W - 2) : 1;
    localparam DB  = 2 + MBW;

    reg signed [N+W+1:0]  t;
    reg [ND*DB-1:0]       d;
    integer i, dv, mag;
    always @* begin
        t = {{(W+2){x[N-1]}}, x};
        d = {(ND*DB){1'b0}};
        for (i = 0; i < ND; i = i + 1) begin
            if (t[0]) begin
                dv = t[W-1:0];                          // low W bits, unsigned
                if (dv >= (1 << (W-1))) dv = dv - (1 << W);   // signed residue mod 2^W
                t = t - dv;
                mag = (dv < 0) ? -dv : dv;
                d[i*DB]            = 1'b1;
                d[i*DB+1]          = (dv < 0);
                d[i*DB+2 +: MBW]   = (mag - 1) >> 1;
            end
            t = t >>> 1;
        end
    end
    assign digits = d;
endmodule
