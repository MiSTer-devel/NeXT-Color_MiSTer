//============================================================================
//  next_audio_adc -- MiSTer LTC2308 ADC channel 0 -> signed mono PCM at 8012 Hz.
//
//  321-tap symmetric Q19 FIR: passband 0..3400 Hz (<0.09 dB ripple),
//  stopband 4006..32048 Hz (>65 dB rejection).  One serial DSP MAC computes
//  each decimated sample across 321 clocks; the 512-word history ring and
//  161-entry half-filter coefficient table both live in M10K block RAMs
//  (~95 ALMs total).
//============================================================================

module next_audio_adc #(
	parameter CLK_REAL_HZ = 26000000
)(
	input                    clk,
	input                    reset,
	inout              [3:0] ADC_BUS,
	output reg signed [15:0] audio_in
);

localparam [31:0] ADC_RATE = 32'(8012 * 8);
localparam [63:0] TCONV64  = (64'(CLK_REAL_HZ) * 64'd2000 + 64'd999999999) / 64'd1000000000;
localparam  [7:0] TCONV    = TCONV64[7:0];

reg  [11:0] raw;
reg         raw_sync;
reg         adc_sck;
reg         adc_convst;
reg   [5:0] adc_cfg;
reg  [31:0] adc_sum;
reg   [7:0] adc_tconv;
reg   [3:0] adc_bitcnt;
reg  [10:0] adc_in;
reg         adc_div;

wire        adc_sdi      = ADC_BUS[2];
wire [31:0] adc_next_sum = adc_sum + ADC_RATE;
assign ADC_BUS[3] = adc_sck;
assign ADC_BUS[1] = adc_cfg[5];
assign ADC_BUS[0] = adc_convst;

always @(posedge clk) begin
	if (reset) begin
		adc_sum    <= 32'd0;
		adc_tconv  <= 8'd0;
		adc_bitcnt <= 4'd0;
		adc_sck    <= 1'b0;
		adc_cfg    <= 6'd0;
		adc_convst <= 1'b0;
		adc_div    <= 1'b0;
		adc_in     <= 11'd0;
		raw        <= 12'd0;
		raw_sync   <= 1'b0;
	end else begin
		adc_sum <= adc_next_sum;
		if (adc_next_sum >= CLK_REAL_HZ) begin
			adc_sum    <= adc_next_sum - CLK_REAL_HZ;
			adc_tconv  <= TCONV;
			adc_convst <= 1'b1;
			adc_bitcnt <= 4'd12;
			adc_cfg    <= 6'b100010;
			raw_sync   <= ~raw_sync;
		end

		if (adc_tconv != 8'd0) begin
			adc_tconv <= adc_tconv - 8'd1;
			if (adc_tconv == 8'd1) begin
				adc_convst <= 1'b0;
				adc_div    <= 1'b1;
			end
		end else if (adc_bitcnt != 4'd0 || adc_sck) begin
			if (adc_div) begin
				adc_div <= 1'b0;
			end else begin
				adc_div <= 1'b1;
				adc_sck <= ~adc_sck;
				if (adc_sck) begin
					adc_cfg <= {adc_cfg[4:0], 1'b0};
				end else begin
					adc_in     <= {adc_in[9:0], adc_sdi};
					adc_bitcnt <= adc_bitcnt - 4'd1;
					if (adc_bitcnt == 4'd1)
						raw <= {adc_in, adc_sdi};
				end
			end
		end else begin
			adc_sck <= 1'b0;
			adc_div <= 1'b0;
		end
	end
end

reg               sync_d;
reg         [1:0] warmup;
reg               have_bias;
reg signed [24:0] bias;
wire signed [24:0] raw_fixed  = $signed({1'b0, raw, 12'd0});
wire signed [24:0] bias_error = raw_fixed - bias;
wire signed [12:0] centered   = $signed({1'b0, raw}) - $signed({1'b0, bias[23:12]});

reg         [2:0] count;
reg         [8:0] write_pos, filled, base, available, tap;
(* ramstyle = "M10K, no_rw_check" *) reg signed [12:0] history [0:511];
(* ramstyle = "M10K" *)              reg signed [17:0] coef_rom [0:255];

reg               busy, read_valid, read_last, read_present, product_valid, product_last;
reg signed [12:0] sample_q;
reg signed [17:0] coefficient_q;
reg signed [30:0] product;
reg signed [39:0] accumulator;
wire signed [39:0] sum = accumulator + {{9{product[30]}}, product};

integer ci;
initial begin
	for (ci = 0; ci < 256; ci = ci + 1) coef_rom[ci] = 18'sd0;
	coef_rom[  0] = -18'sd31;    coef_rom[  1] = -18'sd196;   coef_rom[  2] = -18'sd122;   coef_rom[  3] = -18'sd173;
	coef_rom[  4] = -18'sd194;   coef_rom[  5] = -18'sd209;   coef_rom[  6] = -18'sd210;   coef_rom[  7] = -18'sd194;
	coef_rom[  8] = -18'sd163;   coef_rom[  9] = -18'sd117;   coef_rom[ 10] = -18'sd60;    coef_rom[ 11] =  18'sd2;
	coef_rom[ 12] =  18'sd65;    coef_rom[ 13] =  18'sd120;   coef_rom[ 14] =  18'sd162;   coef_rom[ 15] =  18'sd184;
	coef_rom[ 16] =  18'sd183;   coef_rom[ 17] =  18'sd157;   coef_rom[ 18] =  18'sd110;   coef_rom[ 19] =  18'sd45;
	coef_rom[ 20] = -18'sd30;    coef_rom[ 21] = -18'sd106;   coef_rom[ 22] = -18'sd174;   coef_rom[ 23] = -18'sd223;
	coef_rom[ 24] = -18'sd247;   coef_rom[ 25] = -18'sd240;   coef_rom[ 26] = -18'sd201;   coef_rom[ 27] = -18'sd133;
	coef_rom[ 28] = -18'sd43;    coef_rom[ 29] =  18'sd60;    coef_rom[ 30] =  18'sd161;   coef_rom[ 31] =  18'sd248;
	coef_rom[ 32] =  18'sd309;   coef_rom[ 33] =  18'sd334;   coef_rom[ 34] =  18'sd316;   coef_rom[ 35] =  18'sd256;
	coef_rom[ 36] =  18'sd159;   coef_rom[ 37] =  18'sd34;    coef_rom[ 38] = -18'sd103;   coef_rom[ 39] = -18'sd236;
	coef_rom[ 40] = -18'sd347;   coef_rom[ 41] = -18'sd419;   coef_rom[ 42] = -18'sd441;   coef_rom[ 43] = -18'sd408;
	coef_rom[ 44] = -18'sd318;   coef_rom[ 45] = -18'sd182;   coef_rom[ 46] = -18'sd13;    coef_rom[ 47] =  18'sd168;
	coef_rom[ 48] =  18'sd338;   coef_rom[ 49] =  18'sd474;   coef_rom[ 50] =  18'sd557;   coef_rom[ 51] =  18'sd571;
	coef_rom[ 52] =  18'sd512;   coef_rom[ 53] =  18'sd382;   coef_rom[ 54] =  18'sd195;   coef_rom[ 55] = -18'sd29;
	coef_rom[ 56] = -18'sd262;   coef_rom[ 57] = -18'sd474;   coef_rom[ 58] = -18'sd637;   coef_rom[ 59] = -18'sd725;
	coef_rom[ 60] = -18'sd724;   coef_rom[ 61] = -18'sd628;   coef_rom[ 62] = -18'sd444;   coef_rom[ 63] = -18'sd192;
	coef_rom[ 64] =  18'sd99;    coef_rom[ 65] =  18'sd394;   coef_rom[ 66] =  18'sd653;   coef_rom[ 67] =  18'sd841;
	coef_rom[ 68] =  18'sd930;   coef_rom[ 69] =  18'sd901;   coef_rom[ 70] =  18'sd753;   coef_rom[ 71] =  18'sd499;
	coef_rom[ 72] =  18'sd165;   coef_rom[ 73] = -18'sd208;   coef_rom[ 74] = -18'sd574;   coef_rom[ 75] = -18'sd884;
	coef_rom[ 76] = -18'sd1095;  coef_rom[ 77] = -18'sd1174;  coef_rom[ 78] = -18'sd1104;  coef_rom[ 79] = -18'sd885;
	coef_rom[ 80] = -18'sd539;   coef_rom[ 81] = -18'sd104;   coef_rom[ 82] =  18'sd368;   coef_rom[ 83] =  18'sd816;
	coef_rom[ 84] =  18'sd1181;  coef_rom[ 85] =  18'sd1410;  coef_rom[ 86] =  18'sd1466;  coef_rom[ 87] =  18'sd1334;
	coef_rom[ 88] =  18'sd1020;  coef_rom[ 89] =  18'sd555;   coef_rom[ 90] = -18'sd6;     coef_rom[ 91] = -18'sd596;
	coef_rom[ 92] = -18'sd1139;  coef_rom[ 93] = -18'sd1561;  coef_rom[ 94] = -18'sd1801;  coef_rom[ 95] = -18'sd1817;
	coef_rom[ 96] = -18'sd1595;  coef_rom[ 97] = -18'sd1153;  coef_rom[ 98] = -18'sd535;   coef_rom[ 99] =  18'sd185;
	coef_rom[100] =  18'sd919;   coef_rom[101] =  18'sd1573;  coef_rom[102] =  18'sd2055;  coef_rom[103] =  18'sd2293;
	coef_rom[104] =  18'sd2243;  coef_rom[105] =  18'sd1896;  coef_rom[106] =  18'sd1280;  coef_rom[107] =  18'sd462;
	coef_rom[108] = -18'sd462;   coef_rom[109] = -18'sd1377;  coef_rom[110] = -18'sd2163;  coef_rom[111] = -18'sd2710;
	coef_rom[112] = -18'sd2931;  coef_rom[113] = -18'sd2779;  coef_rom[114] = -18'sd2252;  coef_rom[115] = -18'sd1398;
	coef_rom[116] = -18'sd308;   coef_rom[117] =  18'sd889;   coef_rom[118] =  18'sd2043;  coef_rom[119] =  18'sd2998;
	coef_rom[120] =  18'sd3619;  coef_rom[121] =  18'sd3801;  coef_rom[122] =  18'sd3493;  coef_rom[123] =  18'sd2702;
	coef_rom[124] =  18'sd1501;  coef_rom[125] =  18'sd18;    coef_rom[126] = -18'sd1571;  coef_rom[127] = -18'sd3066;
	coef_rom[128] = -18'sd4263;  coef_rom[129] = -18'sd4984;  coef_rom[130] = -18'sd5097;  coef_rom[131] = -18'sd4542;
	coef_rom[132] = -18'sd3336;  coef_rom[133] = -18'sd1586;  coef_rom[134] =  18'sd527;   coef_rom[135] =  18'sd2756;
	coef_rom[136] =  18'sd4820;  coef_rom[137] =  18'sd6434;  coef_rom[138] =  18'sd7342;  coef_rom[139] =  18'sd7355;
	coef_rom[140] =  18'sd6377;  coef_rom[141] =  18'sd4428;  coef_rom[142] =  18'sd1649;  coef_rom[143] = -18'sd1698;
	coef_rom[144] = -18'sd5250;  coef_rom[145] = -18'sd8577;  coef_rom[146] = -18'sd11216; coef_rom[147] = -18'sd12724;
	coef_rom[148] = -18'sd12721; coef_rom[149] = -18'sd10937; coef_rom[150] = -18'sd7246;  coef_rom[151] = -18'sd1688;
	coef_rom[152] =  18'sd5522;  coef_rom[153] =  18'sd14005; coef_rom[154] =  18'sd23244; coef_rom[155] =  18'sd32626;
	coef_rom[156] =  18'sd41492; coef_rom[157] =  18'sd49197; coef_rom[158] =  18'sd55163; coef_rom[159] =  18'sd58938;
	coef_rom[160] =  18'sd60224;
end

function automatic signed [15:0] pcm_clip(input signed [39:0] value);
	reg signed [40:0] rounded;
	begin
		// Q19 filter gain and x8 PCM scaling: shift 16, round half away from 0, saturate.
		rounded = ($signed({value[39], value}) + (value[39] ? 41'sd32767 : 41'sd32768)) >>> 16;
		if (rounded > 41'sd32767) pcm_clip = 16'sh7fff;
		else if (rounded < -41'sd32768) pcm_clip = 16'sh8000;
		else pcm_clip = rounded[15:0];
	end
endfunction

/* verilator lint_off UNUSEDSIGNAL */
wire [8:0] coef_idx = (tap > 9'd160) ? (9'd320 - tap) : tap;
/* verilator lint_on UNUSEDSIGNAL */
always @(posedge clk) if (busy) begin
	sample_q      <= history[base - tap];
	coefficient_q <= coef_rom[coef_idx[7:0]];
end

always @(posedge clk) begin
	if (reset) begin
		sync_d <= 0; warmup <= 0; have_bias <= 0; bias <= 0; count <= 0;
		write_pos <= 0; filled <= 0; base <= 0; available <= 0; tap <= 0;
		busy <= 0; read_valid <= 0; read_last <= 0; read_present <= 0;
		product_valid <= 0; product_last <= 0; product <= 0;
		accumulator <= 0; audio_in <= 0;
	end else begin
		sync_d        <= raw_sync;
		read_valid    <= busy;
		product_valid <= read_valid;
		if (busy) begin
			read_last    <= (tap == 9'd320);
			read_present <= (tap < available);
			if (tap == 9'd320) busy <= 0;
			else tap <= tap + 9'd1;
		end
		if (read_valid) begin
			product      <= read_present ? (sample_q * coefficient_q) : 31'sd0;
			product_last <= read_last;
		end
		if (product_valid) begin
			accumulator <= sum;
			if (product_last) audio_in <= pcm_clip(sum);
		end
		if (sync_d != raw_sync) begin
			// The toggle starts a conversion; raw is the preceding result.
			if (warmup != 2'd2) warmup <= warmup + 2'd1;
			else if (!have_bias) begin bias <= raw_fixed; have_bias <= 1'b1; end
			else begin
				bias <= bias + (bias_error >>> 10);
				history[write_pos] <= centered;
				write_pos <= write_pos + 9'd1;
				if (filled < 9'd321) filled <= filled + 9'd1;
				count <= count + 3'd1;
				if (count == 3'd7) begin
					base <= write_pos;
					available <= (filled < 9'd321) ? (filled + 9'd1) : filled;
					tap <= 0; accumulator <= 0; busy <= 1'b1;
				end
			end
		end
	end
end

endmodule
