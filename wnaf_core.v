//==============================================================================
// wnaf_core.v -- ROWS x COLS array of w-NAF PEs with operand memories + controller
//   host ports : w_we/w_addr/w_data  (addr = {row,k}),  a_we/a_addr/a_data (addr = {col,k})
//                start, klen (<= MAXK), busy, done (sticky), res_idx -> res_data (64-bit signed)
//   counters   : cyc_total (start..done), cyc_boost (cycles inside the segmented dot product)
//   per segment: LOAD (SEG+1 cycles) -> GO -> WAIT for all PEs.  k >= klen loads zero.
//==============================================================================
module wnaf_core #(
    parameter INT_W = 16, W = 4, SEG = 16, LANES = 4, LOG2_MAXLEN = 12,
    parameter ROWS = 4, COLS = 4, MAXK = 64
)(
    clk, rst, w_we, w_addr, w_data, a_we, a_addr, a_data,
    start, klen, busy, done, res_idx, res_data, cyc_total, cyc_boost
);
    localparam ND   = INT_W + 1;
    localparam MBW  = (W > 2) ? (W - 2) : 1;
    localparam DB   = 2 + MBW;
    localparam ACCW = 2*INT_W + W + LOG2_MAXLEN + 2;
    localparam SIDX = (SEG > 1) ? $clog2(SEG) : 1;
    localparam AK   = $clog2(MAXK);
    localparam RW   = (ROWS > 1) ? $clog2(ROWS) : 1;
    localparam CW   = (COLS > 1) ? $clog2(COLS) : 1;
    localparam WAW  = RW + AK;
    localparam AAW  = CW + AK;
    localparam NPE  = ROWS * COLS;
    localparam RIW  = (NPE > 1) ? $clog2(NPE) : 1;
    localparam KW   = AK + 2;

    input                 clk, rst, w_we, a_we, start;
    input  [WAW-1:0]      w_addr;
    input  [AAW-1:0]      a_addr;
    input  [INT_W-1:0]    w_data, a_data;
    input  [KW-1:0]       klen;
    output reg            busy, done;
    input  [RIW-1:0]      res_idx;
    output [63:0]         res_data;
    output reg [31:0]     cyc_total, cyc_boost;

    //---------------- operand memories
    wire [AK-1:0]         rd_k;
    wire [ROWS*INT_W-1:0] w_rd;
    wire [COLS*INT_W-1:0] a_rd;
    genvar r, c;
    generate
        for (r = 0; r < ROWS; r = r + 1) begin : g_wmem
            reg [INT_W-1:0] mem [0:MAXK-1];
            reg [INT_W-1:0] rd;
            always @(posedge clk) begin
                if (w_we && (w_addr[WAW-1:AK] == r)) mem[w_addr[AK-1:0]] <= w_data;
                rd <= mem[rd_k];
            end
            assign w_rd[r*INT_W +: INT_W] = rd;
        end
        for (c = 0; c < COLS; c = c + 1) begin : g_amem
            reg [INT_W-1:0] mem [0:MAXK-1];
            reg [INT_W-1:0] rd;
            always @(posedge clk) begin
                if (a_we && (a_addr[AAW-1:AK] == c)) mem[a_addr[AK-1:0]] <= a_data;
                rd <= mem[rd_k];
            end
            assign a_rd[c*INT_W +: INT_W] = rd;
        end
    endgenerate

    //---------------- controller
    localparam S_IDLE = 3'd0, S_CLR = 3'd1, S_LOAD = 3'd2, S_GO = 3'd3, S_WAIT = 3'd4;
    reg [2:0]     st;
    reg [KW-1:0]  klen_r, seg_base;
    reg [SIDX:0]  t;
    reg           clear_p, start_p, zq;
    wire          seg_done;

    wire [KW-1:0]   kpos   = seg_base + t;
    assign rd_k = kpos[AK-1:0];
    wire            ld_en  = (st == S_LOAD) && (t != 0);
    wire [SIDX-1:0] ld_idx = t[SIDX-1:0] - 1'b1;
    wire [ROWS*INT_W-1:0] w_in = zq ? {(ROWS*INT_W){1'b0}} : w_rd;
    wire [COLS*INT_W-1:0] a_in = zq ? {(COLS*INT_W){1'b0}} : a_rd;
    always @(posedge clk) zq <= (kpos >= klen_r);

    always @(posedge clk) begin
        if (rst) begin
            st <= S_IDLE; busy <= 1'b0; done <= 1'b0; t <= 0; seg_base <= 0; klen_r <= 0;
            clear_p <= 1'b0; start_p <= 1'b0; cyc_total <= 0; cyc_boost <= 0;
        end else begin
            clear_p <= 1'b0; start_p <= 1'b0;
            if (st != S_IDLE) cyc_total <= cyc_total + 1'b1;
            case (st)
                S_IDLE: if (start) begin
                    klen_r <= klen; done <= 1'b0; busy <= 1'b1;
                    cyc_total <= 0; cyc_boost <= 0; seg_base <= 0; t <= 0; st <= S_CLR;
                end
                S_CLR: begin
                    clear_p <= 1'b1; t <= 0;
                    if (klen_r == 0) begin st <= S_IDLE; busy <= 1'b0; done <= 1'b1; end
                    else st <= S_LOAD;
                end
                S_LOAD: begin
                    if (t == SEG) st <= S_GO; else t <= t + 1'b1;
                end
                S_GO:   begin start_p <= 1'b1; st <= S_WAIT; end
                S_WAIT: begin
                    cyc_boost <= cyc_boost + 1'b1;
                    if (seg_done) begin
                        seg_base <= seg_base + SEG;
                        if ((seg_base + SEG) >= klen_r) begin st <= S_IDLE; busy <= 1'b0; done <= 1'b1; end
                        else begin t <= 0; st <= S_LOAD; end
                    end
                end
                default: st <= S_IDLE;
            endcase
        end
    end

    //---------------- preprocessors
    wire [ROWS*SEG*ND*DB-1:0] dig_all;
    wire [COLS*SEG*INT_W-1:0] amag_all;
    wire [COLS*SEG-1:0]       asgn_all, anz_all;
    generate
        for (r = 0; r < ROWS; r = r + 1) begin : g_stpr
            wnaf_stpr #(.INT_W(INT_W), .W(W), .SEG(SEG)) u (
                .clk(clk), .load_en(ld_en), .load_idx(ld_idx), .w_in(w_in[r*INT_W +: INT_W]),
                .dig_flat(dig_all[r*SEG*ND*DB +: SEG*ND*DB]));
        end
        for (c = 0; c < COLS; c = c + 1) begin : g_dypr
            wnaf_dypr #(.INT_W(INT_W), .SEG(SEG)) u (
                .clk(clk), .load_en(ld_en), .load_idx(ld_idx), .a_in(a_in[c*INT_W +: INT_W]),
                .amag_flat(amag_all[c*SEG*INT_W +: SEG*INT_W]),
                .asgn_flat(asgn_all[c*SEG +: SEG]), .anz_flat(anz_all[c*SEG +: SEG]));
        end
    endgenerate

    //---------------- PE array
    wire [NPE-1:0]       pe_done;
    wire [NPE*ACCW-1:0]  acc_all;
    generate
        for (r = 0; r < ROWS; r = r + 1) begin : g_row
            for (c = 0; c < COLS; c = c + 1) begin : g_col
                wnaf_pe #(.INT_W(INT_W), .W(W), .SEG(SEG), .LANES(LANES), .LOG2_MAXLEN(LOG2_MAXLEN)) u_pe (
                    .clk(clk), .rst(rst), .clear(clear_p), .start(start_p),
                    .dig_flat(dig_all[r*SEG*ND*DB +: SEG*ND*DB]),
                    .amag_flat(amag_all[c*SEG*INT_W +: SEG*INT_W]),
                    .asgn_flat(asgn_all[c*SEG +: SEG]), .anz_flat(anz_all[c*SEG +: SEG]),
                    .done(pe_done[r*COLS+c]), .acc_out(acc_all[(r*COLS+c)*ACCW +: ACCW]));
            end
        end
    endgenerate

    // segment completion: all PEs
    reg [NPE-1:0] done_seen;
    reg           seg_busy, seg_done_r;
    wire [NPE-1:0] done_now = done_seen | pe_done;
    assign seg_done = seg_done_r;
    always @(posedge clk) begin
        if (rst) begin done_seen <= 0; seg_busy <= 1'b0; seg_done_r <= 1'b0; end
        else begin
            seg_done_r <= 1'b0;
            if (start_p) begin seg_busy <= 1'b1; done_seen <= 0; end
            else if (seg_busy) begin
                done_seen <= done_now;
                if (&done_now) begin seg_busy <= 1'b0; seg_done_r <= 1'b1; done_seen <= 0; end
            end
        end
    end

    // results: sign-extended accumulator
    wire [ACCW-1:0] sel_acc = acc_all[res_idx*ACCW +: ACCW];
    assign res_data = {{(64-ACCW){sel_acc[ACCW-1]}}, sel_acc};
endmodule
