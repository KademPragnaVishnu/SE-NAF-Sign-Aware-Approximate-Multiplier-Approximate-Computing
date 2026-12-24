//==============================================================================
// wnaf_stpr : weight-side preprocessor (w-NAF encode + cache one segment)
// wnaf_dypr : activation-side preprocessor (sign / magnitude / zero mark)
//==============================================================================
module wnaf_stpr #(parameter INT_W = 16, W = 4, SEG = 16)(
    clk, load_en, load_idx, w_in, dig_flat
);
    localparam ND   = INT_W + 1;
    localparam MBW  = (W > 2) ? (W - 2) : 1;
    localparam DB   = 2 + MBW;
    localparam SIDX = (SEG > 1) ? $clog2(SEG) : 1;
    input                   clk, load_en;
    input  [SIDX-1:0]       load_idx;
    input  [INT_W-1:0]      w_in;
    output [SEG*ND*DB-1:0]  dig_flat;

    wire [ND*DB-1:0] word;
    wnaf_encoder #(.N(INT_W), .W(W)) u_enc (.x(w_in), .digits(word));

    reg [SEG*ND*DB-1:0] dig_r;
    always @(posedge clk)
        if (load_en) dig_r[load_idx*ND*DB +: ND*DB] <= word;
    assign dig_flat = dig_r;
endmodule

module wnaf_dypr #(parameter INT_W = 16, SEG = 16)(
    clk, load_en, load_idx, a_in, amag_flat, asgn_flat, anz_flat
);
    localparam SIDX = (SEG > 1) ? $clog2(SEG) : 1;
    input                   clk, load_en;
    input  [SIDX-1:0]       load_idx;
    input  [INT_W-1:0]      a_in;
    output [SEG*INT_W-1:0]  amag_flat;
    output [SEG-1:0]        asgn_flat, anz_flat;

    wire [INT_W-1:0] mag = a_in[INT_W-1] ? (~a_in + 1'b1) : a_in;
    reg [SEG*INT_W-1:0] amag_r;
    reg [SEG-1:0]       asgn_r, anz_r;
    always @(posedge clk) begin
        if (load_en) begin
            amag_r[load_idx*INT_W +: INT_W] <= mag;
            asgn_r[load_idx]                <= a_in[INT_W-1];
            anz_r [load_idx]                <= |a_in;
        end
    end
    assign amag_flat = amag_r;
    assign asgn_flat = asgn_r;
    assign anz_flat  = anz_r;
endmodule
