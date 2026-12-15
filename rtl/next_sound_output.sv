//============================================================================
//  next_sound_output -- the sound box's 44.1 kHz output stage: Previous
//  snd.c de-emphasis (snd_deemphasis_filter) and volume attenuation
//  (snd_get_volume_factor, 2 dB steps, 43 = mute), then mute.
//
//  Origin: NeXT_MiSTer rtl/next/next_kms_snd.sv (commit c5b2a71).  The colour
//  core's KMS (rtl/tc_kms.sv) feeds one {L[15:0], R[15:0]} frame every 44.1 kHz
//  sample_strobe (~589 clk_sys clocks apart at 26 MHz).
//
//  Cyclone V area optimization: because frames arrive hundreds of clocks apart,
//  the Right channel is staggered one clk_sys behind the Left channel across a
//  single shared de-emphasis IIR filter and volume attenuator pipeline (saving
//  8 DSP blocks and ~110 ALMs while delivering {audio_l, audio_r} together on
//  valid[3]), and the 64 x 17 logarithmic gain table is stored in M10K ROM.
//============================================================================

/* verilator lint_off WIDTHEXPAND */

// 44.1 kHz codec output processing. Q12 filter history preserves fractional
// feedback; Q17 coefficients follow Previous snd_deemphasis_filter. Three
// pipeline stages keep the multipliers off the FIFO-to-pin timing path.
module next_sound_output (
    input clk, reset, sample_strobe,
    input [31:0] frame,
    input mute, deemphasis,
    input [5:0] attenuation_l, attenuation_r,
    output reg signed [15:0] audio_l, audio_r
);
(* ramstyle = "M10K" *) reg [16:0] gain_rom [0:63];
integer gi;
initial begin
    for (gi = 0; gi < 64; gi = gi + 1) gain_rom[gi] = 17'd0;
    gain_rom[ 0] = 17'd65536; gain_rom[ 1] = 17'd52057; gain_rom[ 2] = 17'd41350; gain_rom[ 3] = 17'd32846;
    gain_rom[ 4] = 17'd26090; gain_rom[ 5] = 17'd20724; gain_rom[ 6] = 17'd16462; gain_rom[ 7] = 17'd13076;
    gain_rom[ 8] = 17'd10387; gain_rom[ 9] = 17'd8250;  gain_rom[10] = 17'd6554;  gain_rom[11] = 17'd5206;
    gain_rom[12] = 17'd4135;  gain_rom[13] = 17'd3285;  gain_rom[14] = 17'd2609;  gain_rom[15] = 17'd2072;
    gain_rom[16] = 17'd1646;  gain_rom[17] = 17'd1308;  gain_rom[18] = 17'd1039;  gain_rom[19] = 17'd825;
    gain_rom[20] = 17'd655;   gain_rom[21] = 17'd521;   gain_rom[22] = 17'd414;   gain_rom[23] = 17'd328;
    gain_rom[24] = 17'd261;   gain_rom[25] = 17'd207;   gain_rom[26] = 17'd165;   gain_rom[27] = 17'd131;
    gain_rom[28] = 17'd104;   gain_rom[29] = 17'd83;    gain_rom[30] = 17'd66;    gain_rom[31] = 17'd52;
    gain_rom[32] = 17'd41;    gain_rom[33] = 17'd33;    gain_rom[34] = 17'd26;    gain_rom[35] = 17'd21;
    gain_rom[36] = 17'd16;    gain_rom[37] = 17'd13;    gain_rom[38] = 17'd10;    gain_rom[39] = 17'd8;
    gain_rom[40] = 17'd7;     gain_rom[41] = 17'd5;     gain_rom[42] = 17'd4;
end
reg [3:0] valid;
reg use_filter, muted;
reg [15:0] frame_r;
reg [5:0] att_r_q;
reg [16:0] s1_gain, s2_gain;
reg signed [27:0] s1_in, previous_l, previous_r;
reg signed [27:0] history_l, history_r, filtered;
reg signed [45:0] p0, p1, p2;
reg signed [45:0] volume;
reg signed [15:0] out_l_hold;
wire signed [47:0] sum = {{2{p0[45]}},p0} + {{2{p1[45]}},p1} + {{2{p2[45]}},p2};
function automatic signed [27:0] filter_clip(input signed [47:0] sum_in);
    reg signed [47:0] value;
    begin
        value = sum_in >>> 17;
        if (value > 48'sd134217727) filter_clip = 28'sh7ffffff;
        else if (value < -48'sd134217728) filter_clip = 28'sh8000000;
        else filter_clip = value[27:0];
    end
endfunction
function automatic signed [15:0] volume_clip(input signed [45:0] product);
    reg signed [46:0] value;
    begin
        // Q12 PCM times Q16 gain. Round half away from zero, then saturate.
        value = ($signed({product[45],product}) + (product[45] ? 47'sd134217727 : 47'sd134217728)) >>> 28;
        if (value > 47'sd32767) volume_clip = 16'sh7fff;
        else if (value < -47'sd32768) volume_clip = 16'sh8000;
        else volume_clip = value[15:0];
    end
endfunction
wire signed [27:0] s0_in   = sample_strobe ? $signed({frame[31:16],12'd0}) : $signed({frame_r,12'd0});
wire signed [27:0] s0_prev = sample_strobe ? previous_l : previous_r;
wire signed [27:0] s0_hist = sample_strobe ? history_l  : history_r;
wire        [5:0]  s0_att  = sample_strobe ? attenuation_l : att_r_q;
wire signed [27:0] clipped = filter_clip(sum);
wire signed [15:0] vout    = muted ? 16'sd0 : volume_clip(volume);
// Keep s1_gain in a dedicated reset-free clocked process: a synchronous reset
// on the ROM output register blocks Quartus 17.0 M10K inference (Info 276007).
always @(posedge clk) s1_gain <= gain_rom[s0_att];
always @(posedge clk) begin
    if (reset) begin
        valid <= 0; use_filter <= 0; muted <= 0;
        frame_r <= 0; att_r_q <= 0;
        s2_gain <= 0;
        s1_in <= 0; previous_l <= 0; previous_r <= 0;
        history_l <= 0; history_r <= 0; filtered <= 0;
        p0 <= 0; p1 <= 0; p2 <= 0;
        volume <= 0; out_l_hold <= 0; audio_l <= 0; audio_r <= 0;
    end else begin
        valid <= {valid[2:0],sample_strobe};
        if (sample_strobe) begin
            use_filter <= deemphasis; muted <= mute;
            frame_r <= frame[15:0]; att_r_q <= attenuation_r;
            previous_l <= deemphasis ? s0_in : 28'sd0;
        end else if (valid[0]) begin
            previous_r <= use_filter ? s0_in : 28'sd0;
        end
        if (sample_strobe || valid[0]) begin
            s1_in <= s0_in;
            p0 <= s0_in * 18'sd60287;
            p1 <= s0_prev * -18'sd11511;
            p2 <= s0_hist * 18'sd82296;
        end
        if (valid[0] || valid[1]) begin
            filtered <= use_filter ? clipped : s1_in;
            s2_gain <= s1_gain;
            if (valid[0]) history_l <= use_filter ? clipped : 28'sd0;
            else          history_r <= use_filter ? clipped : 28'sd0;
        end
        if (valid[1] || valid[2]) begin
            volume <= filtered * $signed({1'b0,s2_gain});
        end
        if (valid[2]) begin
            out_l_hold <= vout;
        end
        if (valid[3]) begin
            audio_l <= out_l_hold;
            audio_r <= vout;
        end
    end
end
endmodule
/* verilator lint_on WIDTHEXPAND */
