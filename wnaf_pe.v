//==============================================================================
// wnaf_pe.v -- vector PE using w-NAF digits (INT).
//   LANES lanes, each owns WIN = SEG/LANES items.  Every cycle a lane takes the
//   lowest pending non-zero digit of its window and issues
//        pp = +/- |A| * (2*mi+1) << position
//   (the odd multiple |A|*m is formed by a small multiplier -- behavioural model;
//    in a gate-level design it would be a pre-computed 3A/5A/7A table).
//   FSM, s = cycle where start is high:  BOOST from s+1 for M cycles (M = largest
//   digit count in any lane), zero-detect, 2 drain cycles, done visible at s+M+4.
//==============================================================================
module wnaf_pe #(
    parameter INT_W = 16, W = 4, SEG = 16, LANES = 4, LOG2_MAXLEN = 12
)(
    clk, rst, clear, start, dig_flat, amag_flat, asgn_flat, anz_flat, done, acc_out
);
    localparam ND   = INT_W + 1;
    localparam MBW  = (W > 2) ? (W - 2) : 1;
    localparam DB   = 2 + MBW;
    localparam WIN  = SEG / LANES;
    localparam MWID = WIN * ND;
    localparam ACCW = 2*INT_W + W + LOG2_MAXLEN + 2;
    localparam PW   = $clog2(ND) + 1;

    input                       clk, rst, clear, start;
    input  [SEG*ND*DB-1:0]      dig_flat;
    input  [SEG*INT_W-1:0]      amag_flat;
    input  [SEG-1:0]            asgn_flat, anz_flat;
    output reg                  done;
    output signed [ACCW-1:0]    acc_out;

    localparam S_IDLE = 2'd0, S_BOOST = 2'd1, S_DRAIN = 2'd2;
    reg [1:0]               state;
    reg                     dcnt;
    reg signed [ACCW-1:0]   acc, sum_q;
    wire start_fire = start & (state == S_IDLE);

    wire [LANES-1:0]        lane_active;
    wire [LANES*ACCW-1:0]   pp_flat;

    genvar l;
    generate
        for (l = 0; l < LANES; l = l + 1) begin : lane
            reg [MWID-1:0] mask, mask_init;
            integer it, ps;
            always @* begin
                for (it = 0; it < WIN; it = it + 1)
                    for (ps = 0; ps < ND; ps = ps + 1)
                        mask_init[it*ND+ps] = dig_flat[((l*WIN+it)*ND+ps)*DB] & anz_flat[l*WIN+it];
            end

            wire [MWID-1:0] onehot = mask & (~mask + 1'b1);   // lowest pending digit
            reg             s_sg, s_as;
            reg [MBW-1:0]   s_mi;
            reg [INT_W-1:0] s_mag;
            integer         s_pos, i2;
            always @* begin
                s_sg = 1'b0; s_as = 1'b0; s_mi = {MBW{1'b0}}; s_mag = {INT_W{1'b0}}; s_pos = 0;
                for (i2 = 0; i2 < MWID; i2 = i2 + 1) begin
                    s_sg  = s_sg  | (onehot[i2] & dig_flat[(l*MWID+i2)*DB+1]);
                    s_mi  = s_mi  | ({MBW{onehot[i2]}} & dig_flat[(l*MWID+i2)*DB+2 +: MBW]);
                    s_as  = s_as  | (onehot[i2] & asgn_flat[l*WIN + i2/ND]);
                    s_mag = s_mag | ({INT_W{onehot[i2]}} & amag_flat[(l*WIN + i2/ND)*INT_W +: INT_W]);
                    s_pos = s_pos | (onehot[i2] ? (i2 % ND) : 0);
                end
            end

            // stage 0: selection registers
            reg              st0_v, st0_sgn;
            reg [INT_W-1:0]  st0_mag;
            reg [MBW-1:0]    st0_mi;
            reg [PW-1:0]     st0_pos;
            always @(posedge clk) begin
                if (rst) begin
                    mask <= {MWID{1'b0}}; st0_v <= 1'b0; st0_sgn <= 1'b0;
                    st0_mag <= {INT_W{1'b0}}; st0_mi <= {MBW{1'b0}}; st0_pos <= {PW{1'b0}};
                end else begin
                    if (start_fire)            mask <= mask_init;
                    else if (state == S_BOOST) mask <= mask & (mask - 1'b1);
                    st0_v   <= (state == S_BOOST) & (|mask);
                    st0_sgn <= s_sg ^ s_as;
                    st0_mag <= s_mag;
                    st0_mi  <= s_mi;
                    st0_pos <= s_pos[PW-1:0];
                end
            end
            assign lane_active[l] = |mask;

            // stage 1: odd multiple, shift, sign
            reg signed [ACCW-1:0] pp_q;
            reg [ACCW-1:0]        me, mm, ms;
            always @(posedge clk) begin
                if (rst) pp_q <= {ACCW{1'b0}};
                else begin
                    me = {{(ACCW-INT_W){1'b0}}, st0_mag};
                    mm = {{(ACCW-MBW-1){1'b0}}, st0_mi, 1'b1};      // 2*mi+1
                    ms = (me * mm) << st0_pos;
                    pp_q <= !st0_v ? {ACCW{1'b0}} : (st0_sgn ? (~ms + 1'b1) : ms);
                end
            end
            assign pp_flat[l*ACCW +: ACCW] = pp_q;
        end
    endgenerate

    // stage 2: adder tree
    reg signed [ACCW-1:0] sum_comb;
    integer j;
    always @* begin
        sum_comb = {ACCW{1'b0}};
        for (j = 0; j < LANES; j = j + 1) sum_comb = sum_comb + pp_flat[j*ACCW +: ACCW];
    end

    // stage 3 + control
    always @(posedge clk) begin
        if (rst) begin
            state <= S_IDLE; dcnt <= 1'b0; acc <= {ACCW{1'b0}}; sum_q <= {ACCW{1'b0}}; done <= 1'b0;
        end else begin
            done  <= 1'b0;
            sum_q <= sum_comb;
            if (clear) acc <= {ACCW{1'b0}};
            else       acc <= acc + sum_q;
            case (state)
                S_IDLE:  if (start_fire) state <= S_BOOST;
                S_BOOST: if (!(|lane_active)) begin state <= S_DRAIN; dcnt <= 1'b0; end
                S_DRAIN: begin
                    if (dcnt) begin state <= S_IDLE; done <= 1'b1; end
                    else dcnt <= 1'b1;
                end
                default: state <= S_IDLE;
            endcase
        end
    end
    assign acc_out = acc;
endmodule
