// DSP56001 memory primitives for the Falcon DSP (falcon_dsp).
//
// Standard Intel inference templates so Quartus maps them to M10K:
//   dsp_ram_tdp : true dual-port RAM, registered read on both ports
//                 (read-during-write on the same port returns the new data,
//                 mixed-port read-during-write is "don't care"; the DSP core
//                 never relies on it, it forwards write data itself).
//   dsp_ram_sp  : single-port RAM, registered read.
// Contents power up as zero (Hatari memsets its RAM arrays at init).

module dsp_ram_tdp #(
    parameter AW = 9,
    parameter DW = 24
) (
    input               clk,
    input               we_a,
    input      [AW-1:0] addr_a,
    input      [DW-1:0] d_a,
    output reg [DW-1:0] q_a,
    input               we_b,
    input      [AW-1:0] addr_b,
    input      [DW-1:0] d_b,
    output reg [DW-1:0] q_b
);
    reg [DW-1:0] mem [0:(1<<AW)-1] /*verilator public_flat_rw*/;

`ifdef VERILATOR
    // simulation: power-up contents zero (M10K power up as zero on the FPGA)
    integer i;
    initial begin
        for (i = 0; i < (1<<AW); i = i + 1) mem[i] = {DW{1'b0}};
    end
`endif

    /* verilator lint_off MULTIDRIVEN */
    always @(posedge clk) begin
        if (we_a) begin
            mem[addr_a] <= d_a;
            q_a <= d_a;
        end else
            q_a <= mem[addr_a];
    end

    always @(posedge clk) begin
        if (we_b) begin
            mem[addr_b] <= d_b;
            q_b <= d_b;
        end else
            q_b <= mem[addr_b];
    end
    /* verilator lint_on MULTIDRIVEN */
endmodule

module dsp_ram_sp #(
    parameter AW = 8,
    parameter DW = 24
) (
    input               clk,
    input               we,
    input      [AW-1:0] addr,
    input      [DW-1:0] d,
    output reg [DW-1:0] q
);
    reg [DW-1:0] mem [0:(1<<AW)-1] /*verilator public_flat_rw*/;

`ifdef VERILATOR
    // simulation: power-up contents zero (M10K power up as zero on the FPGA)
    integer i;
    initial begin
        for (i = 0; i < (1<<AW); i = i + 1) mem[i] = {DW{1'b0}};
    end
`endif

    always @(posedge clk) begin
        if (we) mem[addr] <= d;
        q <= mem[addr];
    end
endmodule

// 16 x 16 LUT RAM (Cyclone V MLAB): synchronous write, asynchronous read.
// A read in the clock of a write to the same address returns the old word
// (the write lands at the clock edge); the stack below relies on that.
module dsp_lutram16 (
    input             clk,
    input             we,
    input       [3:0] wa,
    input      [15:0] d,
    input       [3:0] ra,
    output     [15:0] q
);
    (* ramstyle = "MLAB, no_rw_check" *) reg [15:0] mem [0:15];

`ifdef VERILATOR
    integer i;
    initial begin
        for (i = 0; i < 16; i = i + 1) mem[i] = 16'd0;
    end
`endif

    always @(posedge clk) begin
        if (we) mem[wa] <= d;
    end
    assign q = mem[ra];
endmodule

// DSP56001 hardware stack (SSH/SSL, 16 entries): 1-write MLAB bank + 2-slot
// drain buffer (wb/wc drained on !we clocks after EL) and 16-bit FF lf_bits
// for port 2 SSL[15] (LF).
//
// Why this is cycle-exact in 7 MLABs instead of 24:
//   - Multi-push instructions (DO / JSR / long interrupt entry, pushing 2 or 3
//     stack entries on EL) are multi-cycle instructions followed by at least
//     two !we fetch/execute clocks before the next EL can write the stack.
//   - Port wa writes directly to the single-write MLAB bank on EL, while any
//     simultaneous wb/wc pushes capture into d0/d1 (forwarded combinationally
//     to all 4 read ports) and drain into the MLAB on the following !we clocks
//     (verified by the Verilator assertion below).
//   - Read port 2 only ever inspects SSL[15] (the Loop Flag bit), so storing
//     lf_bits[15:0] in flip-flops eliminates port 2's SSL MLAB instance.
module dsp56k_stk (
    input             clk,
    input             rst,
    input             we,          // EL of an executing instruction
    input             wa_h, wa_l,
    input       [3:0] wa_i,
    input      [15:0] wa_hv, wa_lv,
    input             wb_h,
    input       [3:0] wb_i,
    input      [15:0] wb_hv, wb_lv,
    input             wc_h,
    input       [3:0] wc_i,
    input      [15:0] wc_hv, wc_lv,
    input  [4*4-1:0]  ra,          // four read addresses, port p at ra[4p+3:4p]
    output [4*16-1:0] qh,          // SSH of port p at qh[16p+15:16p]
    output [4*16-1:0] ql           // SSL of port p (port 2: bit 15 = LF)
);
    reg        d0_v, d1_v;
    reg  [3:0] d0_i, d1_i;
    reg [15:0] d0_h, d0_l, d1_h, d1_l;
    reg [15:0] init_h, init_l, lf_bits;

    wire        drn      = !we && (d0_v || d1_v);
    wire        ram_we_h = !rst && (we ? wa_h : drn);
    wire        ram_we_l = !rst && (we ? wa_l : drn);
    wire  [3:0] ram_wa   = we ? wa_i  : (d0_v ? d0_i : d1_i);
    wire [15:0] ram_dh   = we ? wa_hv : (d0_v ? d0_h : d1_h);
    wire [15:0] ram_dl   = we ? wa_lv : (d0_v ? d0_l : d1_l);

    always @(posedge clk) begin
        if (rst) begin
            d0_v    <= 1'b0;
            d1_v    <= 1'b0;
            init_h  <= 16'd0;
            init_l  <= 16'd0;
            lf_bits <= 16'd0;
        end else begin
            if (we) begin
                d0_v <= wb_h;
                if (wb_h) begin d0_i <= wb_i; d0_h <= wb_hv; d0_l <= wb_lv; end
                d1_v <= wc_h;
                if (wc_h) begin d1_i <= wc_i; d1_h <= wc_hv; d1_l <= wc_lv; end
            end else if (d0_v) begin
                d0_v <= 1'b0;
            end else if (d1_v) begin
                d1_v <= 1'b0;
            end
            if (ram_we_h) init_h[ram_wa] <= 1'b1;
            if (ram_we_l) begin
                init_l[ram_wa]  <= 1'b1;
                lf_bits[ram_wa] <= ram_dl[15];
            end
        end
    end

`ifdef VERILATOR
    always @(posedge clk) begin
        if (!rst && we && (d0_v || d1_v)) begin
            $display("dsp56k_stk: drain buffer busy on we (d0_v=%b d1_v=%b)", d0_v, d1_v);
            $fatal(1);
        end
    end
`endif

    genvar p;
    generate
        for (p = 0; p < 4; p = p + 1) begin : g_port
            wire  [3:0] a    = ra[4*p+3:4*p];
            wire        hit1 = d1_v && (d1_i == a);
            wire        hit0 = d0_v && (d0_i == a);
            wire [15:0] mh;
            dsp_lutram16 u_h (.clk(clk), .we(ram_we_h), .wa(ram_wa), .d(ram_dh), .ra(a), .q(mh));
            assign qh[16*p+15:16*p] = hit1 ? d1_h : hit0 ? d0_h : (init_h[a] ? mh : 16'd0);
            if (p == 2) begin : g_lf
                wire lfq = hit1 ? d1_l[15] : hit0 ? d0_l[15] : lf_bits[a];
                assign ql[16*p+15:16*p] = {lfq, 15'd0};
            end else begin : g_sl
                wire [15:0] ml;
                dsp_lutram16 u_l (.clk(clk), .we(ram_we_l), .wa(ram_wa), .d(ram_dl), .ra(a), .q(ml));
                assign ql[16*p+15:16*p] = hit1 ? d1_l : hit0 ? d0_l : (init_l[a] ? ml : 16'd0);
            end
        end
    endgenerate
endmodule

// 8 x 16 LUT RAM (Cyclone V MLAB): synchronous write, asynchronous read.
module dsp_lutram8 (
    input             clk,
    input             we,
    input       [2:0] wa,
    input      [15:0] d,
    input       [2:0] ra,
    output     [15:0] q
);
    (* ramstyle = "MLAB, no_rw_check" *) reg [15:0] mem [0:7];

`ifdef VERILATOR
    integer i;
    initial begin
        for (i = 0; i < 8; i = i + 1) mem[i] = 16'd0;
    end
`endif

    always @(posedge clk) begin
        if (we) mem[wa] <= d;
    end
    assign q = mem[ra];
endmodule

// 1-write, NP-read 8 x 16 AGU register file (R, N, or M) in MLAB LUT RAM,
// with an 8-bit written mask so reset returns RST_VAL without clearing RAM.
module dsp56k_agu_rf #(
    parameter        NP      = 2,
    parameter [15:0] RST_VAL = 16'h0000
) (
    input               clk,
    input               rst,
    input               we,
    input       [2:0]   wa,
    input      [15:0]   wd,
    input  [NP*3-1:0]   ra,
    output [NP*16-1:0]  q
);
    reg [7:0] init_m;

    always @(posedge clk) begin
        if (rst) init_m <= 8'd0;
        else if (we) init_m[wa] <= 1'b1;
    end

    wire we_g = we && !rst;

    genvar p;
    generate
        for (p = 0; p < NP; p = p + 1) begin : g_port
            wire [2:0]  a = ra[3*p+2:3*p];
            wire [15:0] mq;
            dsp_lutram8 u_ram (.clk(clk), .we(we_g), .wa(wa), .d(wd), .ra(a), .q(mq));
            assign q[16*p+15:16*p] = init_m[a] ? mq : RST_VAL;
        end
    endgenerate
endmodule
