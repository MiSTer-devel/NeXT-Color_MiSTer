//============================================================================
//
//  NeXT-Color -- NeXTstation Turbo Color (33 MHz 68040, TMC + PC chip set,
//  Bt463, 2 MB VRAM at $0C000000, 1120x832 x 16 bpp) for MiSTer.
//
//  This program is free software; you can redistribute it and/or modify it
//  under the terms of the GNU General Public License as published by the Free
//  Software Foundation; either version 2 of the License, or (at your option)
//  any later version.
//
//  This program is distributed in the hope that it will be useful, but WITHOUT
//  ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
//  FITNESS FOR A PARTICULAR PURPOSE.  See the GNU General Public License for
//  more details.
//
//  You should have received a copy of the GNU General Public License along
//  with this program; if not, write to the Free Software Foundation, Inc.,
//  51 Franklin Street, Fifth Floor, Boston, MA 02110-1301 USA.
//
//  Clocks (structure from MacQuadra800_MiSTer, MacQuadra800.sv):
//    clk_sys  26.000 MHz  CPU bus, devices (real Turbo bus: 33 MHz; CLK_HZ
//                         keeps the devices' real-time rates)
//    clk_ram  78.000 MHz  SDRAM controller, exactly 3 x clk_sys (same PLL)
//    clk_cpu  52.000 MHz  AP68040 core, 2 x clk_sys (same PLL; its bus runs
//                         at clk_sys, rtl/next_ap68040.sv).  Sets the PLL:
//                         with the DSP56001 in the FPGA (99 % full, CPU
//                         synthesized for area) its paths reach ~53-55 MHz
//                         (60 MHz: -1.9 ns; 52 MHz: +1.6 ns); the soft-DSP clk66
//                         branch, CPU built for speed, reaches ~61 MHz.
//    clk_vid 100.000 MHz  pixel clock, own PLL (rtl/pll_vid.v)
//
//  Memory (docs/DECISIONS.md):
//    main RAM   SDRAM, 4 banks at $04000000 + n*$02000000
//    boot ROM   M10K (rtl/tc_rom.sv), loaded from games/NeXT-Color/boot.rom
//    VRAM       DDR3 (2 MB)
//
//  Machine: rtl/tc_machine.sv; memories + scan-out: rtl/tc_memsys.sv.
//============================================================================

module emu
(
	`include "sys/emu_ports.vh"
);

///////// Default values for ports not used yet /////////

// ADC_BUS is driven by next_audio_adc below
// serial ports: see "Serial ports, MT32-pi" below
assign {UART_RTS, UART_DTR} = 0;
assign {SD_SCK, SD_MOSI, SD_CS} = 'Z;

assign VGA_SL = 0;
assign VGA_F1 = 0;
assign VGA_SCALER  = 0;
assign VGA_DISABLE = 0;
assign HDMI_FREEZE = 0;
assign HDMI_BLACKOUT = 0;
assign HDMI_BOB_DEINT = 0;

// sound out: the machine's sound box (tc_kms), signed 16-bit stereo, clk_sys,
// mixed with the MT32-pi's I2S (below) when one is attached and in use
wire [15:0] audio_l, audio_r;
assign AUDIO_S = 1;
assign AUDIO_MIX = 0;

assign LED_POWER = 0;
assign BUTTONS = 0;

//////////////////////////////////////////////////////////////////

`include "build_id.v"
localparam CONF_STR = {
	// UART...,MIDI: Main's UART menu (None/PPP/Console/MIDI/Modem; MIDI runs
	// midilink -> FluidSynth/MUNT/USB MIDI on /dev/ttyS1).  Main shows it only
	// for cores that declare their speeds here.
	"NeXT-Color;UART9600:19200:38400:57600,MIDI;",
	"-;",
	// MiSTer OSD standard (danifunker/hp9000-715_MiSTer docs/osd-standard.md).
	// Settings other than the media, Input and the P1 buttons take effect at
	// the next reset (cfg below).  Rows keep their status bits, so saved
	// settings stay valid.
	//
	// SC slots: Main remembers the mounted image in config/NeXT-Color.s<n>
	// and re-mounts it at core start, so the ROM can boot from the disk.
	// Slot n = SCSI target n; slot 3 is the CD-ROM (Main's NEXT_CDROM_SLOT,
	// which also carries the target-response windows, rtl/tc_scsi.sv).
	"SC0,HDAVHDIMG,Pri. disk (ID 0);",
	"SC1,HDAVHDIMG,Disk (ID 1);",
	"SC3,ISOCUEBINCHD,CD-ROM (ID 3);",
	// slot 4: the 2.88 MB floppy drive (rtl/next_floppy.sv; 720K, 1.44M and
	// 2.88M images, the geometry follows the size).  Same slot and
	// extensions as the mono NeXT core.
	"SC4,IMGIMAFLPVFDFD ,Floppy;",
	// ioctl index 1, not remembered (boot0.rom is index 0, below)
	"F1,ROMBIN,Load ROM;",
	"-;",
	// The first entry is the default.  32 MB fits every SDRAM module; a
	// larger choice is capped at the module's size (mem_rank below).  "v,1"
	// drops settings saved with the old order (64 MB, Prompt, Normal first).
	"O[4:3],Memory,32MB,64MB,128MB,16MB;",
	// Network interface: latched (cfg), passed to Main's next_enet daemon as
	// NET_MODE (rtl/next_enet_bridge.sv).  None unplugs the cable
	// (rtl/tc_enet.sv).  No wlan0: Main's bridge has none.  Bits 54:52 are
	// the old Ethernet switch and Main's mono-core status mode: never reuse.
	// Older saved settings read 0 = eth0.
	"O[57:55],Network interface,eth0,None,eth1,macvlan,tap0;",
	"-;",
	"P1,Machine;",
	"P2,Video;",
	"P3,Input;",
	"P4,Serial & MIDI;",
	"P5,Advanced;",
	"-;",
	"h0-,Changes pending;",
	"R[0],Apply and reset;",

	// buttons (status pulses while held): power key (as F10), NMI (ROM
	// monitor, as F11)
	"P1T[10],Power key;",
	"P1T[11],NMI (monitor);",

	// V-Integer first (the default): 1:1 1120x832 on a 1080p display.
	"P2O[122:121],Aspect ratio,Original,Full Screen,[ARC1],[ARC2];",
	"P2O[125:123],Scale,V-Integer,Normal,Narrower HV-Integer,Wider HV-Integer;",

	// Input acts at once (not latched)
	"P3O[9],Swap Alt/Win keys,No,Yes;",
	"P3O[16],Audio input,Silence,ADC;",

	// tc_scc, at once: which serial port is the MiSTer UART (Main's UART
	// menu, e.g. MIDI: NeXTSTEP's MIDI unit 0 is port A, unit 1 is port B)
	"P4O[12],Serial port on UART,A,B;",

	// MT32-pi on the USER port (sys/mt32pi.sv, as ao486), at once: shown only
	// when one answers (menumask bit 1); MIDI out/in on the port picked here
	"h1P4-;",
	"h1P4-,MT32-pi:;",
	"h1P4O[24],Use MT32-pi,Yes,No;",
	"h1P4O[25],MT32-pi on port,B,A;",
	"h1P4O[42:41],Show Info,No,Yes;",
	"h1P4O[26],Synth,Munt,FluidSynth;",
	"h1P4O[28:27],Munt ROM,MT-32 v1,MT-32 v2,CM-32L;",
	"h1P4O[31:29],SoundFont,0,1,2,3,4,5,6,7;",
	"h1P4R[40],Reset Hanging Notes;",

	"P5O[8:6],Boot device,SCSI disk,Prompt,Network,Floppy;",
	"P5O[5],Self test,On,Off;",
	"P5O[15],DSP memory,24KB,96KB;",
	"P5-;",
	"P5SC6,NVRRAM,NVRAM;",
	"P5R[13],Save NVRAM;",
	"P5R[14],Load NVRAM;",

	"I,",
	"MT32-pi: SoundFont #0,",
	"MT32-pi: SoundFont #1,",
	"MT32-pi: SoundFont #2,",
	"MT32-pi: SoundFont #3,",
	"MT32-pi: SoundFont #4,",
	"MT32-pi: SoundFont #5,",
	"MT32-pi: SoundFont #6,",
	"MT32-pi: SoundFont #7,",
	"MT32-pi: MT-32 v1,",
	"MT32-pi: MT-32 v2,",
	"MT32-pi: CM-32L,",
	"MT32-pi: Unknown mode;",
	"v,1;",
	"V,v",`BUILD_DATE
};

// serial ports and the MT32-pi (driven in "Serial ports, MT32-pi" below)
wire scc_txd_a, scc_rxd_a, scc_txd_b, scc_rxd_b;
wire mt32_newmode, mt32_available;
reg        mt32_info_req;
reg  [7:0] mt32_info_disp;

wire   [1:0] buttons;
wire [127:0] status;
wire         cfg_pending;      // a latched setting waits for Apply and reset
wire  [10:0] ps2_key;
wire  [24:0] ps2_mouse;
wire  [32:0] timestamp;
wire  [15:0] sdram_sz;         // Main's SDRAM module size (UIO_SET_MEMSZ)

wire        ioctl_download;
wire [15:0] ioctl_index;
wire        ioctl_wr;
wire [26:0] ioctl_addr;
wire  [7:0] ioctl_dout;

// SD slots (NeXT_MiSTer NeXT.sv): WIDE=0 because tc_scsi keeps next_scsi's
// 8-bit sd_buff port; slots 0..3 = SCSI (slot 2 unused, slot 3 = CD-ROM),
// slot 4 = 2.88 MB floppy, slot 5 = reserved for MO in Main_MiSTer,
// slot 6 = persistent NVRAM (VDNUM 7).
wire  [6:0] img_mounted_v, sd_ack_v;
wire        img_readonly;
wire [63:0] img_size;
wire  [2:0] sd_unit;
wire [31:0] sd_lba;
wire  [5:0] sd_blk_cnt;
wire        sd_rd, sd_wr, sd_busy;
wire [13:0] sd_buff_addr;
wire  [7:0] sd_buff_dout, sd_buff_din;
wire        sd_buff_wr;
wire  [3:0] scsi_onehot = (sd_unit < 3'd4) ? (4'd1 << sd_unit[1:0]) : 4'd0;
wire        sd_ack      = (sd_unit < 3'd4) ? sd_ack_v[sd_unit[1:0]] : 1'b0;
// the floppy's own request on slot 4 (tc_machine / next_floppy)
wire [31:0] fsd_lba;
wire        fsd_rd, fsd_wr;
wire  [7:0] fsd_buff_din;
// persistent NVRAM on slot 6 (tc_mccs1850)
reg         nv_sd_rd = 0, nv_sd_wr = 0;
wire  [7:0] nv_rdata;
wire  [7:0] nv_sd_din = (sd_buff_addr[13:6] == 8'd0) ? nv_rdata : 8'h00;

hps_io #(.CONF_STR(CONF_STR), .WIDE(0), .VDNUM(7)) hps_io
(
	.clk_sys(clk_sys),
	.HPS_BUS(HPS_BUS),
	.EXT_BUS(),
	.gamma_bus(),

	.buttons(buttons),
	.status(status),
	.status_menumask({13'd0, mt32_newmode, mt32_available, cfg_pending}),
	.info_req(mt32_info_req),
	.info(mt32_info_disp),

	.ps2_key(ps2_key),
	.ps2_mouse(ps2_mouse),
	.TIMESTAMP(timestamp),
	.sdram_sz(sdram_sz),

	.ioctl_download(ioctl_download),
	.ioctl_index(ioctl_index),
	.ioctl_wr(ioctl_wr),
	.ioctl_addr(ioctl_addr),
	.ioctl_dout(ioctl_dout),
	.ioctl_wait(1'b0),

	.img_mounted(img_mounted_v),
	.img_readonly(img_readonly),
	.img_size(img_size),
	// sd_lba / sd_blk_cnt / sd_buff_din are unpacked [VDNUM] = [0:VDNUM-1]:
	// the FIRST pattern element is slot 0 (sd_rd/sd_wr are packed, MSB first)
	.sd_lba('{sd_lba, sd_lba, sd_lba, sd_lba, fsd_lba, 32'd0, 32'd0}),
	.sd_rd({nv_sd_rd, 1'b0, fsd_rd, {4{sd_rd}} & scsi_onehot}),
	.sd_wr({nv_sd_wr, 1'b0, fsd_wr, {4{sd_wr}} & scsi_onehot}),
	.sd_ack(sd_ack_v),
	.sd_blk_cnt('{6'd0, 6'd0, 6'd0, sd_blk_cnt, 6'd0, 6'd0, 6'd0}),
	.sd_buff_addr(sd_buff_addr),
	.sd_buff_dout(sd_buff_dout),
	.sd_buff_din('{sd_buff_din, sd_buff_din, sd_buff_din, sd_buff_din, fsd_buff_din, 8'd0, nv_sd_din}),
	.sd_buff_wr(sd_buff_wr)
);

assign LED_DISK = {1'b0, sd_busy | sd_ack_v[4] | sd_ack_v[6]};

///////////////////////   CLOCKS   ///////////////////////////////

localparam CLK_SYS_HZ = 26000000;   // rtl/pll/pll_0002.v outclk_0

wire clk_sys, clk_ram, clk_cpu, pll_locked;
pll pll
(
	.refclk(CLK_50M),
	.rst(0),
	.outclk_0(clk_sys),
	.outclk_1(clk_ram),
	.outclk_2(clk_cpu),
	.locked(pll_locked)
);

wire clk_vid, pllv_locked;
pll_vid pllv
(
	.refclk(CLK_50M),
	.rst(0),
	.outclk_0(clk_vid),
	.locked(pllv_locked)
);

///////////////////////   BOOT ROM   /////////////////////////////

// boot0.rom (or boot.rom) is ioctl index 0, loaded by the Main at core start
// from games/NeXT-Color/; the OSD "Load ROM" entry is index 1, with the
// file-extension number in bits [15:6] (.BIN = $41).  Main also sends
// boot1/2/3.rom at start as $40/$80/$C0: those are not the boot ROM (a
// boot1.rom copied from the mono NeXT core is a 68030 ROM and left the
// screen black), so index 0 must be exactly 0.
wire rom_index = (ioctl_index == 16'd0) || (ioctl_index[5:0] == 6'd1);
reg  rom_loaded = 0;
reg  rom_dl_d   = 0;
reg  [7:0] rom_even = 0;      // the even byte of the halfword being loaded
always @(posedge clk_sys) begin
	rom_dl_d <= ioctl_download && rom_index;
	if (rom_dl_d && !(ioctl_download && rom_index)) rom_loaded <= 1;
	if (ioctl_wr && !ioctl_addr[0]) rom_even <= ioctl_dout;
end


///////////////////////   RESET   ////////////////////////////////

// The KMS magic reset ($C6 $1000A825, hardware-summary 6.2) resets the
// machine but not the NVRAM image; the OSD/power-up reset rebuilds it
// (with a valid persisted NVRAM image mounted on slot 6 it keeps the image
// and patches in only the OSD options that changed: tc_mccs1850).
wire        reset_req;
reg         nv_rst_req = 0;
reg   [7:0] kms_reset_cnt = 0;
always @(posedge clk_sys) begin
	if (reset_req || nv_rst_req) kms_reset_cnt <= 8'hFF;
	else if (kms_reset_cnt != 0) kms_reset_cnt <= kms_reset_cnt - 1'd1;
end

// Registered, as the mono core learned (NeXT_MiSTer RESUME-20260925: the
// reset nets fan out to thousands of flops; a register lets Quartus put
// them on a global).
reg config_reset = 1, reset = 1;
always @(posedge clk_sys) begin
	config_reset <= RESET | status[0] | buttons[1] | (ioctl_download && rom_index) |
	                ~rom_loaded | ~pll_locked;
	reset        <= config_reset | (kms_reset_cnt != 0);
end

// The settings the machine runs with, latched in configuration reset (Apply
// and reset, the board button, core start, ROM load) so the ROM never sees
// one change.  The KMS magic reset keeps them, as it keeps the NVRAM.
// cfg_pending ("Changes pending", menumask bit 0): a latched field differs.
reg [125:0] cfg = 126'd0;
always @(posedge clk_sys) if (config_reset) cfg <= status[125:0];
assign cfg_pending = {status[8:3], status[15], status[57:55], status[125:121]} !=
                     {cfg[8:3],    cfg[15],    cfg[57:55],    cfg[125:121]};

// Network interface: OSD order eth0, None, eth1, macvlan, tap0 -> Main's
// NB_MODE_ 1, 0, 2, 3, 4 (support/next/next_enet.cpp).
reg [2:0] net_mode;
always @(*) case (cfg[57:55])
	3'd0:    net_mode = 3'd1;   // eth0 (shared, promiscuous + the MAC filter)
	3'd2:    net_mode = 3'd2;   // eth1
	3'd3:    net_mode = 3'd3;   // macvlan
	3'd4:    net_mode = 3'd4;   // tap0
	default: net_mode = 3'd0;   // None
endcase
wire net_connected = (net_mode != 3'd0);

// Memory, capped at the SDRAM module (more makes NeXTSTEP panic).  Ranks:
// 0 = 16 MB, 1 = 32, 2 = 64, 3 = 128; OSD order 32, 64, 128, 16 MB is
// rank - 1.  sdram_sz[15] = module known, [1:0] 1/2/3 = 32/64/128 MB
// (sys/hps_io.sv); an unknown module is not capped.
wire [1:0] mem_want = status[4:3] + 2'd1;
wire [1:0] mem_max  = !sdram_sz[15]          ? 2'd3 :
                      (sdram_sz[1:0] == 2'd0) ? 2'd1 : sdram_sz[1:0];
wire [1:0] mem_rank = (mem_want > mem_max) ? mem_max : mem_want;

// Machine configuration, sampled while the machine is in reset.
reg  [1:0] ram_cfg  = 2'd0;
reg        pot_on   = 1'b1;
reg [95:0] boot_cmd = 96'd0;
always @(posedge clk_sys) if (config_reset) begin
	// rank 1, 2, 3, 0 (32, 64, 128, 16 MB) -> ram_cfg 3, 0, 1, 2 (0 = 64 MB,
	// 1 = 128 MB, 2 = 16 MB, 3 = 32 MB, rtl/tc_mccs1850.sv)
	ram_cfg <= mem_rank - 2'd2;
	pot_on  <= ~status[5];
	case (status[8:6])                      // OSD order: SCSI disk, Prompt, Network, Floppy
	3'd0:    boot_cmd <= {"sd", 80'd0};
	3'd2:    boot_cmd <= {"en", 80'd0};
	3'd3:    boot_cmd <= {"fd", 80'd0};
	default: boot_cmd <= 96'd0;             // empty: the ROM stops at NeXT>
	endcase
end

// The P1 Machine buttons: a press is a rising edge of the T bit.
reg  [11:10] osd_btn_d = 2'b00;
always @(posedge clk_sys) osd_btn_d <= status[11:10];
wire osd_power = status[10] & ~osd_btn_d[10];
wire osd_nmi   = status[11] & ~osd_btn_d[11];

// Input: Swap Alt/Win keys (status[9], at once).  Win = NeXT Command, Alt =
// Alternate (rtl/tc_kms.sv).  ps2_key [8] = extended, [7:0] = set-2 code.
function automatic [8:0] alt_win(input [8:0] k);
	case (k)
		9'h011: alt_win = 9'h11F;   // left Alt -> left GUI
		9'h11F: alt_win = 9'h011;
		9'h111: alt_win = 9'h127;   // right Alt -> right GUI
		9'h127: alt_win = 9'h111;
		default: alt_win = k;
	endcase
endfunction
wire [10:0] kbd_key = status[9] ? {ps2_key[10:9], alt_win(ps2_key[8:0])} : ps2_key;

// video-domain reset: two-flop synchronizer of the PLL lock
reg vrst_meta = 1, vrst = 1;
always @(posedge clk_vid) begin
	vrst_meta <= ~pllv_locked;
	vrst      <= vrst_meta;
end

///////////////////////   MACHINE   //////////////////////////////

wire        mem_req, mem_write;
wire [26:2] mem_addr;
wire  [3:0] mem_be;
wire [31:0] mem_wdata;
wire  [1:0] mem_memsel;
wire [31:0] mem_rdata;
wire        mem_ack;
wire        mem_wp_valid;
wire [26:2] mem_wp_addr;
wire  [3:0] mem_wp_be;
wire [31:0] mem_wp_data;
wire        mem_wq_room;
wire        mem_wp_vram;
wire        mem_vwq_room;
wire        mem_line_valid;
wire [26:4] mem_line_tag;
wire [127:0] mem_line_data;
wire        mem_line_pending;
wire [26:4] mem_line_pending_tag;
wire        mem_vline_ok;
wire [20:4] mem_vline_tag;
wire [127:0] mem_vline_data;

wire [31:0] tmc_hreg, tmc_vreg;
wire        video_enable;
wire   [2:0] pal_we;
wire   [3:0] pal_n;
wire   [7:0] pal_d;
wire        vbl_pulse;
wire        led;

// Persistent NVRAM controller (SD slot 6): auto-loads block 0 on mount,
// auto-saves ~1 second after the guest writes NVRAM (when writable), and
// supports manual OSD Save/Load NVRAM buttons (status[13]/status[14]).
// Only a 64..512-byte file is taken as NVRAM (a ROM or a disk image picked
// by mistake is ignored: nothing is read from or written to it), and auto-
// save only writes a file that loaded as a valid NVRAM image or was blank
// (nv_owned), or that the user saved to with Save NVRAM.
wire       nv_dirty, nv_owned;
wire       nv_size_ok = (img_size >= 64'd64) && (img_size <= 64'd512);
reg        nv_saved = 0;
reg        nv_mounted = 0, nv_ro = 0;
reg        nv_busy = 0, nv_loading = 0;
reg        nv_load_start = 0, nv_load_done = 0;
reg        nv_old_ack = 0, nv_old_save = 0, nv_old_load = 0, nv_old_mnt = 0;
reg        nv_save_pend = 0;
reg [24:0] nv_save_tmr = 0;
wire       nv_wr_stb = nv_busy && nv_loading && sd_ack_v[6] && sd_buff_wr && (sd_buff_addr[13:6] == 8'd0);

always @(posedge clk_sys) begin
	nv_load_start <= 1'b0;
	nv_load_done  <= 1'b0;
	nv_rst_req    <= 1'b0;
	nv_old_ack    <= sd_ack_v[6];
	nv_old_save   <= status[13];
	nv_old_load   <= status[14];
	nv_old_mnt    <= img_mounted_v[6];

	if (img_mounted_v[6] && !nv_old_mnt) begin
		nv_mounted   <= nv_size_ok;
		nv_ro        <= img_readonly;
		nv_saved     <= 1'b0;
		nv_save_pend <= 1'b0;
		nv_save_tmr  <= 25'd0;
	end

	// Auto-save ~1 s after last guest NVRAM write when a writable NVRAM image is mounted
	if (nv_dirty && nv_mounted && !nv_ro && (nv_owned || nv_saved)) begin
		nv_save_pend <= 1'b1;
		nv_save_tmr  <= CLK_SYS_HZ[24:0];
	end else if (nv_save_pend && nv_save_tmr != 25'd0) begin
		nv_save_tmr  <= nv_save_tmr - 25'd1;
	end

	if (sd_ack_v[6] && !nv_old_ack) begin
		nv_sd_rd <= 1'b0;
		nv_sd_wr <= 1'b0;
	end

	if (!nv_busy) begin
		if ((img_mounted_v[6] && !nv_old_mnt && nv_size_ok) ||
		    (status[14] && !nv_old_load && nv_mounted)) begin
			nv_busy       <= 1'b1;
			nv_loading    <= 1'b1;
			nv_sd_rd      <= 1'b1;
			nv_load_start <= 1'b1;
		end else if (((status[13] && !nv_old_save) || (nv_save_pend && nv_save_tmr == 25'd0)) &&
		             nv_mounted && !nv_ro) begin
			nv_busy      <= 1'b1;
			nv_loading   <= 1'b0;
			nv_sd_wr     <= 1'b1;
			nv_save_pend <= 1'b0;
			if (status[13] && !nv_old_save) nv_saved <= 1'b1;
		end
	end else if (nv_old_ack && !sd_ack_v[6]) begin
		nv_busy <= 1'b0;
		if (nv_loading) begin
			nv_loading   <= 1'b0;
			nv_load_done <= 1'b1;
			nv_rst_req   <= 1'b1;   // soft reset so ROM picks up loaded NVRAM
		end
	end
end

wire signed [15:0] adc_audio_in;
next_audio_adc #(.CLK_REAL_HZ(CLK_SYS_HZ)) adc_input
(
	.clk(clk_sys),
	.reset(reset),
	.ADC_BUS(ADC_BUS),
	.audio_in(adc_audio_in)
);

tc_machine #(.CLK_HZ(CLK_SYS_HZ)) machine
(
	.clk(clk_sys),
	.clk_cpu(clk_cpu),
	.nreset(~reset),
	.ce(1'b1),
	.config_reset(config_reset),
	.ram_cfg(ram_cfg),
	.dsp_ram96(cfg[15]),

	.mem_req(mem_req),
	.mem_write(mem_write),
	.mem_addr(mem_addr),
	.mem_be(mem_be),
	.mem_wdata(mem_wdata),
	.mem_memsel(mem_memsel),
	.mem_rdata(mem_rdata),
	.mem_ack(mem_ack),
	.mem_wp_valid(mem_wp_valid),
	.mem_wp_addr(mem_wp_addr),
	.mem_wp_be(mem_wp_be),
	.mem_wp_data(mem_wp_data),
	.mem_wq_room(mem_wq_room),
	.mem_wp_vram(mem_wp_vram),
	.mem_vwq_room(mem_vwq_room),
	.mem_line_valid(mem_line_valid),
	.mem_line_tag(mem_line_tag),
	.mem_line_data(mem_line_data),
	.mem_line_pending(mem_line_pending),
	.mem_line_pending_tag(mem_line_pending_tag),
	.mem_vline_ok(mem_vline_ok),
	.mem_vline_tag(mem_vline_tag),
	.mem_vline_data(mem_vline_data),

	.tmc_hreg(tmc_hreg),
	.tmc_vreg(tmc_vreg),
	.video_enable(video_enable),
	.pal_we(pal_we),
	.pal_n(pal_n),
	.pal_d(pal_d),
	.vbl_pulse(vbl_pulse),

	.ps2_key(kbd_key),
	.ps2_mouse(ps2_mouse),
	.osd_power(osd_power),
	.osd_nmi(osd_nmi),
	.timestamp(timestamp),
	.pot_on(pot_on),
	.boot_cmd(boot_cmd),
	.nv_present(nv_mounted),
	.nv_load_start(nv_load_start),
	.nv_load_done(nv_load_done),
	.nv_wr(nv_wr_stb),
	.nv_addr(sd_buff_addr[5:0]),
	.nv_wdata(sd_buff_dout),
	.nv_rdata(nv_rdata),
	.nv_dirty(nv_dirty),
	.nv_owned(nv_owned),

	.img_mounted({2'b00, img_mounted_v[3:0]}),
	.img_readonly(img_readonly),
	.img_size(img_size),
	.sd_unit(sd_unit),
	.sd_lba(sd_lba),
	.sd_blk_cnt(sd_blk_cnt),
	.sd_rd(sd_rd),
	.sd_wr(sd_wr),
	.sd_ack(sd_ack),
	.sd_buff_addr(sd_buff_addr),
	.sd_buff_dout(sd_buff_dout),
	.sd_buff_din(sd_buff_din),
	.sd_buff_wr(sd_buff_wr),
	.sd_busy(sd_busy),
	.fimg_mounted(img_mounted_v[4]),
	.fsd_lba(fsd_lba),
	.fsd_rd(fsd_rd),
	.fsd_wr(fsd_wr),
	.fsd_ack(sd_ack_v[4]),
	.fsd_buff_din(fsd_buff_din),
	.enet_connected(net_connected),
	.enet_mode(net_mode),
	.enet_m_req(enet_m_req),
	.enet_m_we(enet_m_we),
	.enet_m_addr(enet_m_addr),
	.enet_m_wdata(enet_m_wdata),
	.enet_m_rdata(enet_m_rdata),
	.enet_m_ack(enet_m_ack),

	.scc_txd_a(scc_txd_a),
	.scc_rxd_a(scc_rxd_a),
	.scc_txd_b(scc_txd_b),
	.scc_rxd_b(scc_rxd_b),

	.led(led),
	.reset_req(reset_req),
	.audio_in(status[16] ? adc_audio_in : 16'sd0),
	.audio_l(audio_l), .audio_r(audio_r),

	.dbg_berr(),
	.dbg_berr_addr(),
	.debug_status(),
	.debug_status2(),
	.debug_fault(),
	.debug_halted(),
	.dbg_intstat(),
	.dbg_ipl()
);

///////////////////////   MEMORY + VIDEO   ///////////////////////

wire [7:0] vga_r, vga_g, vga_b;
wire       vga_hs, vga_vs, vga_de;

assign DDRAM_CLK = clk_ram;

// RESET is sys/'s reset_out: Main's core reset, which also drives the
// f2sdram_safe_terminator in front of the DDRAM port.  Every reset after the
// first one (Main pulses it on each restart; a Main switch through a main=
// line in MiSTer.ini restarts it twice) puts the terminator in its
// "terminating" stage for the whole pulse: it lets transactions already in
// flight finish but swallows new ones while still passing waitrequest, so a
// read started then is accepted and never answered.  tc_vram's scan-out
// fetches from configuration on, reset or not, so it was left waiting
// forever and the CPU's VRAM beats with it: a black screen with no POST.
// ddr_hold stops every DDRAM master here from starting anything during the
// pulse and drops their waits.  The terminator syncs RESET with two flops on
// this clock and leaves "terminating" one clock after the second falls, so
// ddr_hold rises off one flop (a cycle before the terminator starts) and
// falls three clocks after RESET (two after the terminator has stopped).
reg       ddr_hold = 1'b1;
reg [2:0] ddr_hold_d = 3'b111;
always @(posedge clk_ram) begin
	ddr_hold_d <= {ddr_hold_d[1:0], RESET};
	ddr_hold   <= RESET | (|ddr_hold_d);
end

// tc_memsys (tc_vram) and the Ethernet bridge share the DDRAM port:
// rtl/tc_enet_ddr.sv, the VRAM traffic first.
wire        va_busy, va_dout_ready, va_rd, va_we;
wire  [7:0] va_burstcnt, va_be;
wire [28:0] va_addr;
wire [63:0] va_dout, va_din;
wire        enet_m_req, enet_m_we, enet_m_ack;
wire [28:0] enet_m_addr;
wire [63:0] enet_m_wdata, enet_m_rdata;

tc_enet_ddr enet_ddr
(
	.clk_sys(clk_sys), .clk_ram(clk_ram), .ddr_hold(ddr_hold),
	.s_req(enet_m_req), .s_we(enet_m_we), .s_addr(enet_m_addr), .s_wdata(enet_m_wdata),
	.s_rdata(enet_m_rdata), .s_ack(enet_m_ack),
	.a_busy(va_busy), .a_burstcnt(va_burstcnt), .a_addr(va_addr), .a_dout(va_dout),
	.a_dout_ready(va_dout_ready), .a_rd(va_rd), .a_din(va_din), .a_be(va_be), .a_we(va_we),
	.DDRAM_BUSY(DDRAM_BUSY), .DDRAM_BURSTCNT(DDRAM_BURSTCNT), .DDRAM_ADDR(DDRAM_ADDR),
	.DDRAM_DOUT(DDRAM_DOUT), .DDRAM_DOUT_READY(DDRAM_DOUT_READY), .DDRAM_RD(DDRAM_RD),
	.DDRAM_DIN(DDRAM_DIN), .DDRAM_BE(DDRAM_BE), .DDRAM_WE(DDRAM_WE)
);

tc_memsys #(.RAM_HZ(3 * CLK_SYS_HZ)) memsys
(
	.clk_sys(clk_sys),
	.clk_ram(clk_ram),
	.clk_vid(clk_vid),
	.reset(reset),
	.reset_vid(vrst),
	.ddr_hold(ddr_hold),
	.sdram_init(~pll_locked),

	.mem_req(mem_req),
	.mem_write(mem_write),
	.mem_addr(mem_addr),
	.mem_be(mem_be),
	.mem_wdata(mem_wdata),
	.mem_memsel(mem_memsel),
	.mem_rdata(mem_rdata),
	.mem_ack(mem_ack),
	.mem_wp_valid(mem_wp_valid),
	.mem_wp_addr(mem_wp_addr),
	.mem_wp_be(mem_wp_be),
	.mem_wp_data(mem_wp_data),
	.mem_wq_room(mem_wq_room),
	.mem_wp_vram(mem_wp_vram),
	.mem_vwq_room(mem_vwq_room),
	.mem_line_valid(mem_line_valid),
	.mem_line_tag(mem_line_tag),
	.mem_line_data(mem_line_data),
	.mem_line_pending(mem_line_pending),
	.mem_line_pending_tag(mem_line_pending_tag),
	.mem_vline_ok(mem_vline_ok),
	.mem_vline_tag(mem_vline_tag),
	.mem_vline_data(mem_vline_data),

	// boot.rom is ioctl index 0 (the Main loads games/NeXT-Color/boot.rom at
	// core start), the OSD "Load ROM" entry is index 1.  Byte-wide
	// ioctl (WIDE=0): the even byte is held and written with the odd one,
	// big-endian (file byte 0 = bits 15:8 of the first halfword).
	.rom_we(ioctl_download && rom_index && ioctl_wr && ioctl_addr[0] && ioctl_addr[26:17] == 0),
	.rom_waddr(ioctl_addr[16:1]),
	.rom_wdata({rom_even, ioctl_dout}),

	.hreg(tmc_hreg),
	.vreg(tmc_vreg),
	.video_enable(video_enable),
	.pal_we(pal_we),
	.pal_n(pal_n),
	.pal_d(pal_d),
	.vbl_pulse(vbl_pulse),
	.vga_r(vga_r),
	.vga_g(vga_g),
	.vga_b(vga_b),
	.vga_hs(vga_hs),
	.vga_vs(vga_vs),
	.vga_de(vga_de),

	.SDRAM_DQ(SDRAM_DQ),
	.SDRAM_A(SDRAM_A),
	.SDRAM_DQML(SDRAM_DQML),
	.SDRAM_DQMH(SDRAM_DQMH),
	.SDRAM_BA(SDRAM_BA),
	.SDRAM_nCS(SDRAM_nCS),
	.SDRAM_nWE(SDRAM_nWE),
	.SDRAM_nRAS(SDRAM_nRAS),
	.SDRAM_nCAS(SDRAM_nCAS),
	.SDRAM_CKE(SDRAM_CKE),
	.SDRAM_CLK(SDRAM_CLK),

	.DDRAM_BUSY(va_busy),
	.DDRAM_BURSTCNT(va_burstcnt),
	.DDRAM_ADDR(va_addr),
	.DDRAM_DOUT(va_dout),
	.DDRAM_DOUT_READY(va_dout_ready),
	.DDRAM_RD(va_rd),
	.DDRAM_DIN(va_din),
	.DDRAM_BE(va_be),
	.DDRAM_WE(va_we)
);

assign CLK_VIDEO = clk_vid;
assign CE_PIXEL  = 1'b1;
assign VGA_R  = vga_r;
assign VGA_G  = vga_g;
assign VGA_B  = vga_b;
assign VGA_HS = ~vga_hs;
assign VGA_VS = ~vga_vs;

// Aspect ratio and scaling (sys/video_freak.sv).  "Original" is 1120:832 =
// 35:26, square pixels (the mono core's lesson: a 4:3 declaration squeezes
// 1120 columns into 1109).  "Normal" scale fills the output height with the
// right aspect: 1454x1080 on 1080p, 969x720 on 720p.
////////////////////////////  Serial ports, MT32-pi  ////////////////////////////
//
// tc_scc gives both Z8530 channels.  The MiSTer UART (Main's UART menu:
// Console, PPP, MIDI via midilink, ...) takes port A or B (status[12]); an
// MT32-pi on the USER port (sys/mt32pi.sv, wired as ao486) takes port B or A
// (status[25]) for MIDI out and in -- NeXTSTEP's MIDI unit 1 / unit 0
// (mididriver_reloc).  A port nobody listens to idles high.

wire uart_b = status[12];
wire mt32_a = status[25];

wire        mt32_reset    = status[40] | reset;
wire        mt32_disable  = status[24];
wire        mt32_use      = mt32_available & ~mt32_disable;
wire        mt32_mute     = mt32_available &  mt32_disable;
wire        mt32_midi_rx;
wire [15:0] mt32_i2s_l, mt32_i2s_r;
wire  [7:0] mt32_mode, mt32_rom, mt32_sf;

assign UART_TXD  = uart_b ? scc_txd_b : scc_txd_a;
assign scc_rxd_a = !uart_b ? UART_RXD : (mt32_use && mt32_a)  ? mt32_midi_rx : 1'b1;
assign scc_rxd_b =  uart_b ? UART_RXD : (mt32_use && !mt32_a) ? mt32_midi_rx : 1'b1;

mt32pi mt32pi
(
	.CLK_AUDIO(CLK_AUDIO),
	.CLK_VIDEO(clk_vid),
	.CE_PIXEL(1'b1),
	.VGA_VS(~vga_vs),
	.VGA_DE(VGA_DE),

	.USER_IN(USER_IN),
	.USER_OUT(USER_OUT),

	.reset(mt32_reset),
	.midi_tx((mt32_a ? scc_txd_a : scc_txd_b) | mt32_mute),
	.midi_rx(mt32_midi_rx),

	.mt32_i2s_r(mt32_i2s_r),
	.mt32_i2s_l(mt32_i2s_l),
	.mt32_available(mt32_available),

	.mt32_mode_req(status[26]),
	.mt32_rom_req(status[28:27]),
	.mt32_sf_req(status[31:29]),

	.mt32_mode(mt32_mode),
	.mt32_rom(mt32_rom),
	.mt32_sf(mt32_sf),
	.mt32_newmode(mt32_newmode),

	.mt32_lcd_en(),
	.mt32_lcd_pix(),
	.mt32_lcd_update()
);

// OSD info on a mode change (status[42:41] = Yes), as ao486
always @(posedge clk_sys) begin
	reg old_mode;

	old_mode <= mt32_newmode;
	mt32_info_req <= (old_mode ^ mt32_newmode) && (status[42:41] == 2'd1);

	mt32_info_disp <= (mt32_mode == 'hA2) ? (8'd1 + mt32_sf[2:0]) :
	                  (mt32_mode == 'hA1 && mt32_rom == 0) ?  8'd9 :
	                  (mt32_mode == 'hA1 && mt32_rom == 1) ?  8'd10 :
	                  (mt32_mode == 'hA1 && mt32_rom == 2) ?  8'd11 : 8'd12;
end

// Audio: tc_kms's samples (clk_sys) are taken into CLK_AUDIO once they read
// the same twice (they change at 44.1 kHz), and the MT32-pi's I2S (already
// CLK_AUDIO) is added with saturation when it is in use.
reg [15:0] kms_l1, kms_l2, kms_l, kms_r1, kms_r2, kms_r;
reg [15:0] mix_l, mix_r;
always @(posedge CLK_AUDIO) begin
	reg [16:0] sum_l, sum_r;

	kms_l1 <= audio_l; kms_l2 <= kms_l1; if (kms_l1 == kms_l2) kms_l <= kms_l2;
	kms_r1 <= audio_r; kms_r2 <= kms_r1; if (kms_r1 == kms_r2) kms_r <= kms_r2;

	sum_l = {kms_l[15], kms_l} + (mt32_use ? {mt32_i2s_l[15], mt32_i2s_l} : 17'd0);
	sum_r = {kms_r[15], kms_r} + (mt32_use ? {mt32_i2s_r[15], mt32_i2s_r} : 17'd0);
	mix_l <= (^sum_l[16:15]) ? {sum_l[16], {15{sum_l[15]}}} : sum_l[15:0];
	mix_r <= (^sum_r[16:15]) ? {sum_r[16], {15{sum_r[15]}}} : sum_r[15:0];
end
assign AUDIO_L = mix_l;
assign AUDIO_R = mix_r;

// Both latched (cfg).
wire [1:0] ar = cfg[122:121];
// OSD order V-Integer, Normal, ... -> video_freak's 1, 0, 2, 3
wire [2:0] scale = (cfg[125:123] == 3'd0) ? 3'd1 :
                   (cfg[125:123] == 3'd1) ? 3'd0 : cfg[125:123];
video_freak video_freak
(
	.CLK_VIDEO(clk_vid),
	.CE_PIXEL(1'b1),
	.VGA_VS(~vga_vs),
	.HDMI_WIDTH(HDMI_WIDTH),
	.HDMI_HEIGHT(HDMI_HEIGHT),
	.VGA_DE(VGA_DE),
	.VIDEO_ARX(VIDEO_ARX),
	.VIDEO_ARY(VIDEO_ARY),
	.VGA_DE_IN(vga_de),
	.ARX((!ar) ? 12'd35 : (ar - 1'd1)),
	.ARY((!ar) ? 12'd26 : 12'd0),
	.CROP_SIZE(12'd0),
	.CROP_OFF(5'd0),
	.SCALE(scale)
);

assign LED_USER = led;

endmodule
