//============================================================================
//  tc_bt463 -- Brooktree Bt463 RAMDAC host interface at $0201C000..3.
//
//  Previous r1851 ramdac.c is the model; rom-dissassembly/hardware-summary.md
//  section 4.2 ("HS") is what the Rev 3.3 v74 ROM does with it.
//
//  Byte registers: +0 address low, +1 address high (4 bits), +2 control
//  data (cursor colour $0100..$0103, registers $0200..$020F + $0220,
//  window-type table $0300..$030F), +3 palette data (528 entries $000..$20F,
//  R, G, B bytes per entry).  Address auto-increment follows ramdac.c
//  bt463_autoinc (3 bytes per entry, plus 3-byte ISR/OSR at $020E/$020F) and
//  bt463_autoinc_reg (1 byte per register); writing the address resets the
//  byte index.  ID register $0200 reads $2A, revision $0220 reads $0A.
//
//  Storage is M10K block RAM, read continuously at the current (addr, idx)
//  so an access finds its byte already read with 1-cycle ack:
//    - pmem (2048 x 8 M10K): all 528 x 3 = 1,584 palette bytes ($000..$20F)
//    - cmem (64 x 8 M10K):   16 x 3 register bytes ($0200..$020F) +
//                            4 x 3 cursor colour bytes ($0100..$0103)
//    - wmem (16 x 24 M10K):  16 window-type table entries ($0300..$030F)
//  Every display-palette write ($00,$10,..,$F0) also goes out on
//  pal_we/pal_n/pal_d to tc_vram's scan-out palette RAMs.
//============================================================================

module tc_bt463
(
	input             clk,
	input             reset,

	input             stb,
	input             we,
	input       [3:0] be,
	input      [31:0] wdata,
	output reg [31:0] rdata,
	output reg        ack,

	// display palette writes, for the scan-out's palette RAMs (clk domain)
	output reg  [2:0] pal_we,        // one-hot: R, G, B
	output reg  [3:0] pal_n,         // entry n << 4
	output reg  [7:0] pal_d
);

reg [11:0] addr;
reg  [1:0] idx;
reg [15:0] wtt_tmp;

// the byte lane of this access: 0..3 = +0..+3
/* verilator lint_off UNUSEDSIGNAL */
wire       unused_be0 = be[0];
/* verilator lint_on UNUSEDSIGNAL */
wire [1:0] lane = be[3] ? 2'd0 : be[2] ? 2'd1 : be[1] ? 2'd2 : 2'd3;
wire [7:0] wb   = (lane == 2'd0) ? wdata[31:24] : (lane == 2'd1) ? wdata[23:16] :
                  (lane == 2'd2) ? wdata[15:8]  : wdata[7:0];

// palette validity ($000..$20F = 528 entries) and active display ramp ($00..$F0)
wire       pal_valid = (addr < 12'h210);
wire       pal_disp  = (addr[11:8] == 4'd0) && (addr[3:0] == 4'd0);
wire [3:0] pal_idx   = addr[7:4];

//----------------------------------------------------------------------------
// M10K storage: pmem = 528 x 3 palette RAM; cmem = registers & cursor colours;
// wmem = 16 x 24 window-type table
//----------------------------------------------------------------------------
(* ramstyle = "M10K, no_rw_check" *) reg  [7:0] pmem [0:2047];
(* ramstyle = "M10K, no_rw_check" *) reg  [7:0] cmem [0:63];
(* ramstyle = "M10K, no_rw_check" *) reg [23:0] wmem [0:15];
reg  [7:0] pq;
reg  [7:0] cq;
reg [23:0] wq;

integer i;
initial begin
	for (i = 0; i < 2048; i = i + 1) pmem[i] = 8'd0;
	for (i = 0; i < 64;   i = i + 1) cmem[i] = 8'd0;
	for (i = 0; i < 16;   i = i + 1) begin
		pmem[(i * 16) * 3 + 0] = {i[3:0], i[3:0]};
		pmem[(i * 16) * 3 + 1] = {i[3:0], i[3:0]};
		pmem[(i * 16) * 3 + 2] = {i[3:0], i[3:0]};
		wmem[i]                = 24'h000100;
	end
end

// 3 * addr + idx for pmem (0..1583 when addr < 0x210)
wire [10:0] p_addr = {addr[9:0], 1'b0} + {1'b0, addr[9:0]} + {9'd0, idx};

// cmem index: 0..47 = registers $0200..$020F (3 bytes each; only $020E/$020F
// step idx), 48..59 = cursor colours $0100..$0103 (3 bytes each)
wire        reg_3b = (addr[3:1] == 3'b111);   // $020E ISR, $020F OSR
wire  [5:0] reg_ix = ({1'b0, addr[3:0], 1'b0} + {2'b00, addr[3:0]}) +
                     (reg_3b ? {4'd0, idx} : 6'd0);
wire  [5:0] ccr_ix = 6'd48 + ({3'd0, addr[1:0], 1'b0} + {4'd0, addr[1:0]}) + {4'd0, idx};
wire  [5:0] c_addr = (addr[11:8] == 4'h1) ? ccr_ix : reg_ix;

// this access's write, if any
wire w_ccr = stb && we && lane == 2'd2 && addr[11:8] == 4'h1 && addr[7:2] == 6'd0 &&
             idx != 2'd3;
wire w_reg = stb && we && lane == 2'd2 && addr[11:8] == 4'h2 && addr[7:4] == 4'h0 &&
             addr[3:0] != 4'h0 && (!reg_3b || idx != 2'd3);
wire w_pal = stb && we && lane == 2'd3 && pal_valid && idx != 2'd3;
wire w_wtt = stb && we && lane == 2'd2 && addr[11:8] == 4'h3 && addr[7:4] == 4'h0 &&
             idx == 2'd2;

always @(posedge clk) begin
	if (w_pal)          pmem[p_addr]     <= wb;
	if (w_reg || w_ccr) cmem[c_addr]     <= wb;
	if (w_wtt)          wmem[addr[3:0]]  <= {wb, wtt_tmp};
	pq <= pmem[p_addr];
	cq <= cmem[c_addr];
	wq <= wmem[addr[3:0]];
end

//----------------------------------------------------------------------------
// the host port
//----------------------------------------------------------------------------
always @(posedge clk) begin : host_seq
	reg [7:0] rb;
	ack    <= 0;
	pal_we <= 3'd0;
	if (reset) begin
		addr    <= 0;
		idx     <= 0;
		wtt_tmp <= 0;
		rdata   <= 0;
		pal_n   <= 0;
		pal_d   <= 0;
	end
	else if (stb) begin
		ack <= 1;
		rb   = 8'd0;
		case (lane)
		2'd0: begin                                  // address low
			rb = addr[7:0];
			if (we) addr[7:0] <= wb;
			idx <= 0;
		end
		2'd1: begin                                  // address high
			rb = {4'd0, addr[11:8]};
			if (we) addr[11:8] <= wb[3:0];
			idx <= 0;
		end
		2'd2: begin                                  // control data
			case (addr[11:8])
			4'h1: begin                              // cursor colours (ramdac.c:112-129)
				if (we) begin
					if (addr[7:2] == 6'd0) begin
						if (idx == 2'd2) begin idx <= 0; addr <= (addr + 12'd1) & 12'hFFF; end
						else idx <= idx + 2'd1;
					end
				end else if (addr[7:1] == 7'd0) begin
					rb = cq;
					if (idx == 2'd2) begin idx <= 0; addr <= (addr + 12'd1) & 12'hFFF; end
					else idx <= idx + 2'd1;
				end
			end
			4'h2: begin                              // registers (bt463_read/write_reg)
				if (addr[7:0] < 8'h10) begin
					if (addr[3:0] == 4'h0) rb = 8'h2A;     // ID
					else rb = cq;
					if (reg_3b) begin
						if (idx == 2'd2) begin idx <= 0; addr <= (addr + 12'd1) & 12'hFFF; end
						else idx <= idx + 2'd1;
					end else begin
						idx  <= 0;
						addr <= (addr + 12'd1) & 12'hFFF;
					end
				end
				else if (addr[7:0] == 8'h20) begin
					rb = 8'h0A;                            // revision
					if (!we) begin
						idx  <= 0;
						addr <= (addr + 12'd1) & 12'hFFF;
					end
				end
			end
			4'h3: begin                              // window-type table, 3 bytes LSB first
				if (addr[7:0] < 8'h10) begin
					case (idx)
					2'd0: begin rb = wq[7:0];   if (we) wtt_tmp <= {8'd0, wb}; end
					2'd1: begin rb = wq[15:8];  if (we) wtt_tmp[15:8] <= wb; end
					default: rb = wq[23:16];                // written above (w_wtt)
					endcase
					if (idx == 2'd2) begin idx <= 0; addr <= (addr + 12'd1) & 12'hFFF; end
					else idx <= idx + 2'd1;
				end
			end
			default: ;
			endcase
		end
		default: begin                               // palette data R, G, B ($000..$20F)
			if (pal_valid) rb = pq;
			if (pal_disp && we && idx != 2'd3) begin
				pal_we <= 3'b001 << idx;
				pal_n  <= pal_idx;
				pal_d  <= wb;
			end
			if (idx == 2'd2) begin idx <= 0; addr <= (addr + 12'd1) & 12'hFFF; end
			else idx <= idx + 2'd1;
		end
		endcase
		rdata <= {rb, rb, rb, rb};
	end
end

endmodule
