# NeXT-Color core for MiSTer

## General description

A NeXTstation Turbo Color core for MiSTer: a 52 MHz 68040, the Turbo chipset,
12-bit colour at 1120x832, NeXT ROM Rev 3.3 v74. It boots NeXTSTEP 3.3 to the
colour desktop. Work in progress.

Changes since 20261010:
* the CPU at 52 MHz (the pipelined AP68040 on a 26 MHz machine bus) with
  instruction and copyback data caches;
* the DSP56001 in the FPGA (the Falcon_MiSTer DSP core), for Sound Kit and
  Music Kit, with switchable 24 KB (8K words) or 96 KB (32K words) external
  SRAM;
* 8,012 Hz mono G.711 mu-law sound input through the DE10-Nano's LTC2308 ADC
  and TDMA channel 2, plus 44.1 kHz Redbook CD-ROM audio streaming mixed with
  KMS sound output;
* a Z8530 SCC with both serial ports (the Apple-Lisa_MiSTer chip): a
  serial login console on the MiSTer UART, and NeXTSTEP MIDI out to an
  MT32-pi;
* faster memory and video: the bcopy CPU/memory path, SDRAM bank interleave
  and paired 32-bit writes, RAM misses started in the same clock, 64-bit DDR3
  VRAM write coalescing, and full 528-entry Bt463 RAMDAC storage;
* shared floppy/SCSI DMA and 53C90 ESP fixes enabling full `bfd` floppy boot,
  `fdform` floppy formatting, and `disk -F -i` / `BuildDisk.app` SCSI hard-disk
  formatting and NeXTSTEP 3.3 installation;
* a 16-entry KMS keyboard FIFO, AT&T 7213 IEEE 802.3 multicast filtering and
  RX deferral, persistent 64-byte MCCS1850 NVRAM on SD slot 6, an `ascal`
  pipeline fix for HDMI timing (`docs/ascal-timing-fix.md`), and Cyclone V
  area optimizations reducing logic utilization to 95%;
* the standard OSD layout (settings applied at reset), Power key and NMI
  buttons, Swap Alt/Win keys, a Network interface setting, and memory no
  larger than the SDRAM module.

The current build meets timing on every clock, including HDMI (+0.629 ns HDMI
setup, +1.033 ns `clk_cpu` setup, +0.171 ns worst hold, 39,748 of 41,910 ALMs,
95%; Quartus 17.0.2, SEED 5). On hardware it installs and boots NeXTSTEP 3.3. The DSP boots both
NS 3.3 monitors, `playscore` plays Music Kit scores live, and DSP memory reads
and writes pass `dsptest` in both 24 KB and 96 KB SRAM configurations.

| Part | State |
|---|---|
| CPU | 68040 at 52 MHz on a 26 MHz machine bus (the pipelined AP68040), FPU, MMU. BenchPress Dhrystone 255 (25 MHz NeXTstation Color = 100) |
| Memory | 16, 32 (default), 64 or 128 MB in SDRAM, no more than the SDRAM module |
| Video | 1120x832 at 68.4 Hz, 12-bit colour (full 528-entry Bt463 RAMDAC + cursor/window regs, 64-bit QWORD VRAM write coalescing, TMC timing) |
| Keyboard and mouse | PS/2 keyboard (16-entry MLAB event FIFO preventing key drops/overrun) and mouse as the NeXT keyboard (KMS) |
| SCSI | Two hard disks (with `FORMAT UNIT` / `MODE SELECT` disk formatting & `.vhd` support) and a CD-ROM drive with 44.1 kHz Redbook CDDA streaming |
| Floppy | 2.88 MB drive (720K, 1.44M and 2.88M images; `bfd` boot & `fdform` formatting) |
| Ethernet | AT&T 7213 on the MiSTer's LAN (unicast, broadcast, IEEE 802.3 multicast, RX backpressure deferral) |
| Sound out | 16-bit stereo, 44.1 and 22.05 kHz, mixed with Redbook CD-ROM audio |
| Sound in | 8,012 Hz mono G.711 mu-law CODEC via DE10-Nano LTC2308 ADC + 321-tap FIR filter, TDMA channel 2, and KMS `$C7` digital loopback |
| DSP56001 | In the FPGA, 13 MIPS, switchable 24 KB (8K words) or 96 KB (32K words) external SRAM; Sound Kit and Music Kit work |
| Serial ports | Z8530 SCC, ports A and B (see "Serial and MIDI"): a 9600 baud login console on the MiSTer UART, MIDI to an MT32-pi |
| NVRAM / RTC | Motorola MCCS1850 with persistent 64-byte NVRAM image mount & 1 s debounced auto-save on SD slot 6 |
| DSP serial port, printer, ADB | Not present |

* Design decisions: `docs/DECISIONS.md`. Hand-off state: the newest
  `RESUME-*.md`. ROM analysis (the RTL spec):
  `rom-dissassembly/hardware-summary.md`. Hardware references: `RESOURCES.md`.
  Release builds: `releases/` (`NeXT-Color_<date>.rbf`, the newest is the
  one to use; `boot0.rom`).

## Installing

1. **Core**: the newest `releases/NeXT-Color_<date>.rbf` in `_Computer/` (or
   `_Unstable/`); keep the date in the name, as MiSTer's other cores do.
   Load it directly, not through an `.mgl` file (an MGL load once corrupted the
   remembered disk mount, `config/NeXT-Color.s0`).
2. **Boot ROM**: `releases/boot0.rom` (NeXT ROM Rev 3.3 v74, the NeXTstation
   Turbo's ROM) in `games/NeXT-Color/` -- the folder name is exactly the core's
   name, with a hyphen. Main loads `boot0.rom`, or `boot.rom` if there is no
   `boot0.rom`, each time the core starts; the OSD's "Load ROM" loads
   another one for that session. Do not copy the mono NeXT core's files into this folder: its
   `boot1.rom` is a 68030 ROM (Rev 2.5), which this core cannot run (see
   Troubleshooting).
3. **Main**: the NeXT-Color support is merged in the official Main
   (MiSTer-devel/Main_MiSTer #1329). The network additionally needs the
   NeXT network fix (the core chooses the interface, `NXTETH02`,
   `support/next/next_enet.cpp`) and the Ethernet receive queue, offered to
   MiSTer-devel/Main_MiSTer; until an official Main release includes them,
   build Main_MiSTer with them. Main serves the SCSI
   target responses, the CD-ROM images, the Ethernet bridge and the battery
   clock. A stock Main boots to `NeXT>` but finds no disk ("No SCSI disk").
   To use a Main you built, replace `/media/fat/MiSTer` with it (keep the
   old one, for example as `MiSTer.stock`), then `sync` and reboot. It runs
   the other cores as the stock Main does.

   The network needs a Main that reads the network interface from the core
   (`NXTETH02`, Main_MiSTer `support/next/next_enet.cpp`, 2026-10 or later).
   An older Main runs everything else, but the network stays off.

   Check it: load the core, open the OSD, press right, open **About**. The
   MiSTer version must be **v261009** or later. Anything older means the stock Main is
   running.

   Or, to leave the stock Main in place, copy the built one as
   `/media/fat/MiSTer_NeXT-Color` and add a `main=MiSTer_NeXT-Color` line to
   the core's `[NeXT-Color]` section in `MiSTer.ini` (the Main as a second
   file, used for this core only). That works with
   20261010 and later; the cores before stayed black when loaded that way
   (see Troubleshooting).
4. **Disk**: a NeXTSTEP disk image (`.hda`, `.vhd` or `.img`; rename a `.dd`
   image to `.img`) in the OSD's "Pri. disk (ID 0)" slot. "Boot device" is
   "SCSI disk" by default, so the ROM boots it. Images are written to: work on a
   copy.
5. **Display**: give the core its own 1080p section in `MiSTer.ini` (next
   section).

Shut NeXTSTEP down before loading another core or rebooting the MiSTer
(Log Out -> Power Off, or `halt` as root) and wait until the SD card is quiet:
the disk image is open for writing.

## OSD menu

The menu follows the MiSTer OSD standard
(danifunker/hp9000-715_MiSTer `docs/osd-standard.md`). The top page:

| Entry | What it does |
|---|---|
| Pri. disk (ID 0) / Disk (ID 1) | Hard disk images (`.hda`, `.vhd`, `.img`) for SCSI targets 0 and 1. Target 0 is the boot disk |
| CD-ROM (ID 3) | A disc image (`.iso`, `.cue`/`.bin`, `.chd`) in the CD-ROM drive, SCSI target 3 |
| Floppy | A floppy image (`.img`, `.ima`, `.flp`, `.vfd`, `.fd`) in the floppy drive |
| Load ROM | Load a different boot ROM for this session; the next start loads `boot0.rom` again |
| Memory | 32MB (default), 64MB, 128MB or 16MB. The machine never gets more than the MiSTer's SDRAM module has: 128MB on a 32 MB module runs as 32 MB |
| Network interface | eth0 (default), None, eth1, macvlan or tap0: what the Turbo's Ethernet is wired to (see Network). None is a machine without a cable |
| Machine > | P1: the **Power key** (NeXTSTEP's power-off panel, as F10) and **NMI (monitor)** (the ROM monitor, as F11) |
| Video > | P2: **Aspect ratio** and **Scale**, how the scaler fits the picture (see Display) |
| Input > | P3: **Swap Alt/Win keys** (see Keyboard and mouse) and **Audio input** (Silence (default) or ADC via LTC2308) |
| Serial & MIDI > | P4: **Serial port on UART** (A (default) or B: the SCC port wired to the MiSTer UART) and the MT32-pi settings (see Serial and MIDI) |
| Advanced > | P5: **Boot device** (SCSI disk (default), Prompt = stay at `NeXT>`, Network or Floppy; written to the NVRAM boot command), **Self test** (On / Off), **DSP memory** (24KB (default) or 96KB), and **NVRAM** (mount a 64- to 512-byte `.nvr`/`.ram` image on slot 6, plus manual **Save NVRAM** / **Load NVRAM**) |
| Changes pending | Shown while a changed setting is waiting for Apply and reset |
| Apply and reset | Reset the machine with the current settings and close the OSD; the disk mounts stay |

**When settings take effect.** The disks and Input act at once. Everything
else (Memory, Network interface, Video, Advanced) is taken at the next reset:
Apply and reset, the MiSTer's reset button or the next core start. Until then
"Changes pending" shows. The keyboard's reset (Win+Alt+keypad *) restarts
the machine with the settings it is running. Without a mounted NVRAM file,
power-on and OSD resets rebuild the default NVRAM image from the OSD's
Memory, Self test and Boot device.

**Persistent NVRAM.** Mount a file in **Advanced > NVRAM** to keep the NVRAM
across power cycles. Guest changes (ROM monitor `p`, volume, brightness, boot
command) are saved to it about 1 second after each write.

- **Which files.** Only `.nvr` or `.ram` files of 64 to 512 bytes are used. To
  start one, make an empty 512-byte file (all zeros): it is filled with the
  default image from the OSD settings on the first mount. A larger file, such
  as a ROM or a disk image picked by mistake, is ignored: nothing is read from
  it or written to it.
- **Auto-save only writes a file the core recognises:** one that loaded as a
  valid NeXT NVRAM image, or a blank one. A file that is not blank but has no
  valid NVRAM image is never overwritten by auto-save; use **Save NVRAM** to
  write the current image to it on purpose. **Load NVRAM** reads the file
  again and resets the machine.
- **OSD settings with a file mounted.** The file's settings are kept over a
  reset, except for the OSD options you changed: changing **Memory**, **Self
  test** or **Boot device** and pressing **Apply and reset** writes just that
  setting into the NVRAM, and the file is saved. Options you did not touch do
  not override what the guest set, such as a boot command typed at `NeXT>`.

All disk slots, the CD-ROM and the floppy included, are remembered and
mounted again when the core starts.

**Updating from an older release.** The 2026-10 menu keeps the saved
settings: Memory, Self test, Boot device, Aspect ratio and Scale carry over.
The network is the exception: the old "Ethernet" switch is gone, and
"Network interface" starts at eth0 for everyone, so a core that was
"Disconnected" is now on the LAN. Pick None once to turn it off.

## Display: use 1080p

The NeXT screen is 1120x832. If `MiSTer.ini` does not set a video mode, the MiSTer
takes the display's preferred mode, often 1280x720. It then has to shrink 832
lines into 720, and the ROM monitor's text comes out smeared. Give the core its
own 1080p section instead:

1. Edit `/media/fat/MiSTer.ini` on the SD card, over SSH or with the card in a PC.
   Keep a copy of the original first, for example `cp MiSTer.ini MiSTer.ini.bak`.
2. Add this section at the end of the file. The section name must match the
   core name exactly.

   ```ini
   [NeXT-Color]
   video_mode=8      ; 1920x1080@60
   vscale_mode=3     ; 0.25 steps: 1.25x = 1400x1040
   vfilter_default=No Interpolation.txt
   ```

3. Load the core again, or reboot the MiSTer. The MiSTer reads the core's
   section each time the core loads.

`vscale_mode=3` lets the scaler use quarter steps, so 832 lines become exactly
1040 (5/4): every fourth pixel and line is repeated, a regular pattern, and the
picture fills 96% of the height. `No Interpolation` keeps those edges hard; the
filter can be changed live in the OSD's video processing menu (for example
`Upscaling - SharpBilinear/SharpBilinear_050.txt` for more even stroke weight).
Without the two extra lines, Normal stretches 832 lines to 1080 (1.298x), which
cannot stay crisp.

Then choose the look in the core's OSD, under **Scale**:

| Scale | Result on 1080p |
|---|---|
| V-Integer (default) | 1:1 pixel-perfect 1120x832, centred with borders. The sharpest text; needs no `vscale_mode` line |
| Normal | with `vscale_mode=3`: 1400x1040, an exact 1.25x. Without it: 1454x1080, soft |

On a 1280x1024 monitor V-Integer also shows the picture 1:1 (832 lines fit in
1024); set that monitor's mode in the section instead of `video_mode=8` (the
mode numbers are listed in the MiSTer.ini that ships with MiSTer).

If even V-Integer is not razor sharp, the display itself is rescaling the
1080p signal: set it to "Just Scan", "1:1" or PC mode.

**Aspect ratio** "Original" is 1120:832 (35:26), i.e. square pixels, as on the
NeXT display.

To undo the change, delete the `[NeXT-Color]` section. Other `video_mode` values
are listed in the MiSTer.ini that ships with MiSTer (for example `9` is
1920x1080@50).

The picture goes out over HDMI through the MiSTer scaler. The native signal
has a 61.3 kHz line rate; the analog output has not been tried, has no OSD
menu, and there is no composite or S-Video output (see Building).

## Disks

* **Hard disks**: SCSI targets 0 and 1. With **Boot device** "SCSI disk"
  (the default) the ROM boots NeXTSTEP from target 0 (the NVRAM boot command
  is `sd`); at `NeXT>` type `bsd` (or `b sd`). Both targets support low-level
  formatting and initialization (`disk -F -i` and `BuildDisk.app`), including
  fixed `.vhd` images.
* **CD-ROM**: target 3. The drive is always on the SCSI bus, empty or not, so
  NeXTSTEP finds it at boot ("PreviousCD-ROM ... as sd1 at sc0 target 3") and
  a disc mounted in the OSD while NeXTSTEP runs appears in the Workspace
  (tested with NeXT software CDs; NeXT UFS discs mount as `/<volume name>`).
  Audio tracks stream at 44.1 kHz stereo and mix with KMS sound output.
  The mount is remembered, like the disks'.
* **Floppy**: the 82077 and a 2.88 MB drive (remembered too: a writable
  image stays in the drive at the next start). The ROM boots bootable floppies
  via `bfd`, NeXTSTEP attaches the drive as `fd0`, and both `fdform` and the
  Workspace's Initialize format 720 KB, 1.44 MB and 2.88 MB images. NeXTSTEP 3.3
  does not read a DOS file system on a 2.88 MB disk (its sectors read correctly).
* The target responses (INQUIRY, READ CAPACITY, ...) come from Main (see
  Installing).

## Network

The OSD's **Network interface** chooses what the Turbo's 7213 Ethernet is
wired to; it takes effect at the next reset (Apply and reset):

| Value | |
|---|---|
| eth0 (default) | The MiSTer's wired eth0, shared with Linux; the guest gets the frames for its own MAC, the one in `boot0.rom` |
| None | No cable |
| eth1 | A second wired interface, if the MiSTer has one (else off) |
| macvlan | A macvlan interface on eth0 |
| tap0 | A tap interface, for a bridge set up on the Linux side |

This needs a Main that reads the interface from the core (Installing, step
3). NeXTSTEP 3.3 has no DHCP client: its `-AUTOMATIC-` setting is BOOTP,
which most routers do not answer, so give it a static address, for example
as root:

```
ifconfig en0 192.168.1.38 netmask 255.255.255.0 up
```

or permanently with HostManager, or `INETADDR`, `IPNETMASK` and `ROUTER` in
`/etc/hostconfig`.

### Two MiSTers on one network: give each NeXT its own MAC

The NeXT's Ethernet address lives in the boot ROM, and every install of
`releases/boot0.rom` has the same one, 00:00:0F:12:34:56. Two MiSTers running
the core on the same LAN are then two machines with one MAC: switches send
each one's traffic to whichever port last spoke, ARP caches and DHCP see one
host, and both NeXTs' connections drop and stall. A cloned SD card or disk
image carries the clash with it.

`scripts/set_rom_mac.py` fixes this on the MiSTer itself: it sets the ROM's
MAC to the NeXT OUI 00:00:0F plus the last three bytes of that MiSTer's eth0
MAC, so each MiSTer gets a different, stable NeXT address. Python 3 standard
library only. Copy it to `/media/fat/Scripts/` and run it over ssh:

```
python3 /media/fat/Scripts/set_rom_mac.py --check     # MAC and CRC of each NeXT boot0.rom
python3 /media/fat/Scripts/set_rom_mac.py --dry-run   # what would change, nothing written
python3 /media/fat/Scripts/set_rom_mac.py             # patch
```

| option | |
|---|---|
| `--check` | only print each ROM's MAC and whether its CRC is valid |
| `--dry-run` | print the old and new MAC and CRC, write nothing |
| (none) | patch: timestamped `boot0.rom.bak-YYYYmmdd-HHMMSS` next to the ROM, atomic write, read-back check; a ROM that already has the MAC is left alone |
| `--rom PATH` | patch only `PATH` (repeatable); default: every `games/NeXT*/boot0.rom` in Main's search order (`/media/usb0`..`usb5`, `network`, `fat/cifs`, `fat`; the first one is the ROM the core loads) |
| `--mac XX:XX:XX` | use these last three bytes instead of eth0's |
| `--force` | patch a ROM whose existing CRC is bad (it refuses by default) |

The ROM format: the MAC is bytes 8-13, and bytes 22-25 hold the CRC-32 (the
zlib one) of bytes 0-21, big endian. The ROM checks it at reset; a ROM patched
without fixing the CRC hangs with the floppy LED flashing, so do not hex-edit
the MAC by hand.

The core reads `boot0.rom` when it is loaded: reload the core (or reboot the
MiSTer) for the new MAC to take effect; NeXTSTEP shows it at boot as
`en0: Ethernet address 00:00:0f:...`. Then update anything keyed to the old
MAC: the router's DHCP reservation or static lease for the NeXT, and
the `hardware ethernet` lines of a `dhclient.conf` on the NeXT, if one was
installed.

## Keyboard and mouse

A PS/2 (or USB, through the MiSTer) keyboard and mouse act as the NeXT keyboard
and mouse. The Command keys are the Windows keys and the Alternate keys the
Alt keys; **Swap Alt/Win keys** (Input page, acts at once) swaps them, so the
key next to the space bar is Command, as on a NeXT keyboard. The volume keys
work. F10 is the power key and F11 enters the ROM monitor (NMI); the Machine
page has the same two as buttons. Win+Alt+keypad * resets the machine. At the
login window move the mouse once before typing, the first keys after boot can
be lost.

## Sound and DSP

* **Sound out** plays through the MiSTer's HDMI / analog audio (16-bit
  stereo, 44.1 kHz; 22.05 kHz sounds are doubled as on the real machine;
  Redbook CD-ROM audio mixes in stereo; the keyboard's volume keys work).
* **Sound in** (`rtl/next_audio_adc.sv`, `rtl/tc_kms.sv`, `rtl/tc_tdma.sv`)
  records 8,012 Hz mono G.711 mu-law audio over TDMA channel 2 (for example
  with `sndrecord`). **Input > Audio input** selects **Silence** (the default,
  feeding mu-law silence `$FF` when no ADC board is attached) or **ADC**
  (sampling channel 0 of the DE10-Nano's LTC2308 ADC through a 321-tap FIR
  decimator); KMS `$C7` digital loopback is also supported. The DSP's own
  serial ports (SSI) have no external connector here.
* **The DSP56001 runs in the FPGA** (`rtl/tc_dsp56k.sv`, `rtl/dsp56k`): the
  Falcon_MiSTer DSP56001 core (apolkosnik/Falcon_MiSTer `rtl/falcon/dsp`,
  checked against Hatari instruction by instruction) with the NeXT's host
  port, DSP DMA (packed and unpacked), SCR2 reset / start mode / memory
  enable, IRQB at a DMA block end and the TXD interrupt.  It runs at the
  machine clock, one instruction cycle per two clocks: 13 MIPS at
  26 MHz, a little above a real 25 MHz 56001's 12.5 MIPS.  External RAM is
  selectable in **Advanced > DSP memory** between the standard 8K words
  (24 KB, default) and the 32K-word (96 KB) expansion.  On hardware
  NeXTSTEP boots it, sndplay plays mu-law and ATC-compressed sounds through
  it, and playscore plays Music Kit scores (CoventryCarol, FugueCMajor,
  WTC1, Pachelbel, Vivaldi).
* The DSP on the ARM (Previous's interpreter in Main, `next-color`, behind
  `rtl/tc_dsp.sv`) is still in the source: `NEXT_DSP_ARM` in
  `NeXT-Color.qsf` selects it.  `NEXT_NO_DSP` leaves the DSP out.

## Serial and MIDI

The Turbo's Z8530 SCC (`rtl/tc_scc.sv`, the chip `rtl/z8530_scc.sv` from
Apple-Lisa_MiSTer) has both serial ports: port A is NeXTSTEP's `/dev/ttya`
and MIDI unit 0, port B is `/dev/ttyb` and MIDI unit 1. The clock select
register is there, so NeXTSTEP's own baud rates are exact (9600 to 38400,
and 31250 for MIDI).

* **Serial console.** **Serial port on UART** (Serial & MIDI page) picks the
  port wired to the MiSTer UART, which Linux sees as `/dev/ttyS1`. To log
  in over it, turn on getty for `ttya` in NeXTSTEP's `/etc/ttys`:
  `ttya "/usr/etc/getty std.9600" vt100 on secure`, then `kill -HUP 1`.
  On the MiSTer: `stty -F /dev/ttyS1 9600 cs7 parenb -parodd raw` and a
  terminal program on `/dev/ttyS1`. While getty owns `ttya`, port A
  cannot be used for MIDI.
* **MIDI to an MT32-pi** on the user port: on the Serial & MIDI page
  (its MT32-pi entries show once the MT32-pi answers) set **Use MT32-pi**
  Yes and **MT32-pi on port** B (or A). Main's UART mode can stay None. The MT32-pi's audio comes back over I2S
  and is mixed with the NeXT's sound. MIDI applications on the NeXT play to
  the matching MIDI unit (port B = unit 1).
* MidiLink (FluidSynth or MUNT on the MiSTer's ARM) gives no sound with
  this core: it plays through Linux audio, which the core leaves out
  (`MISTER_DISABLE_ALSA`).
* No SCC DMA; the handshake lines (CTS, DCD) always read asserted.

## Troubleshooting

| What you see | Cause and fix |
|---|---|
| Black screen, no POST, every time the core is loaded from the menu, with `main=` in `MiSTer.ini` | A core before 20261010: update the core. Main restarts once more to switch binaries, and that second core reset made the framework's DDR3 port drop the core's video-memory reads, which left the video memory (and the CPU) waiting forever. Fixed in 20261010 |
| Black screen, no POST (no "Testing system" screen, no disk access) | The core is running a ROM other than Rev 3.3 v74. `games/NeXT-Color/` should hold `boot0.rom` from `releases/` and no other `boot*.rom`: Main also loads `boot1.rom`, `boot2.rom` and `boot3.rom` at start, and cores before 2026-10 took them as the boot ROM, so a `boot1.rom` copied from the mono NeXT core (Rev 2.5, a 68030 ROM) replaced the Turbo ROM. Remove the extra files and load the core again |
| `No SCSI disk`, or `SCSI error` | The stock Main is running. Check OSD -> About shows MiSTer v261009 or later (Installing, step 3) |
| NeXTSTEP panics during boot (for example at the network) | With a core before 2026-10: more memory selected than the MiSTer's SDRAM module has; set Memory to 32 MB. Newer cores never give the machine more than the module |
| No network (the link is up but nothing answers) | Network interface is None, or the Main is too old to read it (Installing, step 3): an older Main leaves the network off |
| Network drops and stalls with two MiSTers running the core on one LAN | Both NeXTs have the same MAC, the one in `releases/boot0.rom`: run `scripts/set_rom_mac.py` on each MiSTer and reload the core (Network, Two MiSTers on one network) |
| A setting changed but nothing happened | Settings outside the disks and Input wait for the next reset ("Changes pending"): use Apply and reset |
| Stops at `NeXT>` | Boot device is "Prompt", or no disk image is mounted in "Pri. disk (ID 0)": mount one and type `bsd`, or set Boot device to "SCSI disk" and Apply and reset |
| Blurry text | Display not set up: give the core a 1080p section in `MiSTer.ini` (Display) |

## Known limitations

* No DSP serial port (SSI), no printer (its registers only), no ADB devices,
  no second display.
* The FPGA uses 95% of its logic (39,748 of 41,910 ALMs in the current build),
  so fitter results can still vary between seeds: a build is released only when
  it meets timing across every clock domain.

## Credits

* **Dani Funker** ([danifunker](https://github.com/danifunker),
  [MiSTer-devel/NeXT-Color_MiSTer](https://github.com/MiSTer-devel/NeXT-Color_MiSTer)):
  the NeXT-Color core, and the MiSTer OSD standard its
  menu follows.
* **Melkhior** ([MelkhiorVintageComputing/z8530_scc](https://github.com/MelkhiorVintageComputing/z8530_scc)):
  the Z8530 SCC model this core's serial ports are built on.
* **alexthecat123** ([LisaFPGA](https://github.com/alexthecat123/LisaFPGA))
  and **Alanswx** ([MiSTer-devel/Apple-Lisa_MiSTer](https://github.com/MiSTer-devel/Apple-Lisa_MiSTer)):
  the Apple Lisa core, whose single-clock version of the SCC
  (`rtl/z8530_scc.sv`) this core imports.
* **Adam Polkosnik** ([apolkosnik](https://github.com/apolkosnik):
  [apolkosnik/AP68040](https://github.com/apolkosnik/AP68040),
  [apolkosnik/Falcon_MiSTer](https://github.com/apolkosnik/Falcon_MiSTer)):
  * the AP68040, the pipelined, cached 68040 (`rtl/ap68040`) that runs this
    core's CPU, with its instruction and copyback data caches, MMU and FPU;
  * the DSP56001 core from Falcon_MiSTer (`rtl/falcon/dsp` there,
    `rtl/dsp56k` here), which runs the NeXT's DSP in the FPGA for sound
    playback and DSP-based applications.

  Many thanks to Adam for both: this core's speed comes from the AP68040,
  and its in-FPGA DSP from his DSP56001.

## License

This core is free software under the GNU General Public License, version 2
or (at your option) any later version; the full text is in [LICENSE](LICENSE).
The AP68040 (`rtl/ap68040`, see its [LICENSE](rtl/ap68040/LICENSE)) is GPL v2
or later as well.

Some files carry their own notices and keep them: the MiSTer framework in
`sys/` and a few files in `rtl/` (for example `rtl/sdram.sv`) are GPL v3 or
later, and the simulator's Dear ImGui (`verilator/sim/imgui`) is MIT. A
built `.rbf` combines all of these, so it is distributed under the GPL v3.

## Building

* `bash scripts/build_only.sh` (Git bash; `--check` = Analysis & Synthesis
  only). Machine settings in `scripts/local.env` (from `local.env.sample`).
  Quartus 17.0.x. A full build takes about 22 minutes; the result is released
  only if it meets timing (the script says so), otherwise the fitter seed in
  `NeXT-Color.qsf` is changed and the build repeated.
* Main: `bash scripts/build_main_wsl.sh` in WSL (branch `next-color` of
  `../Main_MiSTer`).
* Simulation and unit benches: `verilator/README.md` (`bash scripts/sim_wsl.sh`).

### Build switches in `NeXT-Color.qsf`

The MiSTer framework (`sys/`) and the CPU core have compile-time switches.
`sys/` is the stock framework except for two added switches
(`MISTER_DISABLE_VGA_OSD` and `MISTER_DISABLE_SHADOWMASK`, below); keep them
when updating `sys/`. This core sets these:

| Switch | Set | What it does |
|---|---|---|
| `MISTER_DISABLE_ADAPTIVE` | yes (since the first build, from the MacQuadra800 recipe) | Removes the scaler's adaptive scanline filtering, a CRT-style effect of no use on a desktop; saves logic in the HDMI scaler, where timing is tightest |
| `MISTER_DISABLE_ALSA` | yes (since the first build, from the MacQuadra800 recipe) | Removes the path that mixes Linux-side (ALSA) audio into the core's audio output; the NeXT's own sound is not affected |
| `MISTER_DISABLE_YC` | yes (2026-09-27) | Removes the composite / S-Video (Y/C) encoder of the analog output. The NeXT picture has a 61.3 kHz line rate (1120x832 at 68.4 Hz), which no composite or S-Video input can show, so the encoder never had a use here; its logic and multipliers are freed |
| `MISTER_DISABLE_VGA_OSD` | yes (2026-09-27) | No OSD menu on the analog output; HDMI keeps its OSD. Not a stock switch: `sys/sys_top.v` carries it from MacQuadra800_MiSTer's `sys/` (the analog video passes straight through, and the core's OSD-open input reads 0, which this core does not use). Frees ~514 ALMs |
| `MISTER_DISABLE_SHADOWMASK` | yes | Removes the CRT shadowmask overlay module on the HDMI path in `sys/sys_top.v` (unneeded on a flat 1120x832 workstation display), freeing ALMs and M10Ks |
| `NEXT_NO_DSP` | no (on 2026-09-28 .. 2026-10-22) | Leaves the DSP56001 out; its registers read 0 |
| `NEXT_DSP_ARM` | no | The DSP on the ARM (`rtl/tc_dsp.sv` + a Main from `next-color` with the DSP) instead of `rtl/tc_dsp56k.sv` in the FPGA |
| `AP040_EXPERIMENTAL_XSTORE`, `AP040_EXPERIMENTAL_LEA` | yes | 68040 core options, as in the validated MacQuadra800 build: stores that cross a data-cache line, and a faster LEA/PEA address path |

And leaves these off:

| Switch | Why not |
|---|---|
| `MISTER_DOWNSCALE_NN` | Nearest-neighbour instead of filtered downscaling. Saves scaler logic but makes text unreadable on a 720p output (832 lines onto 720); no effect at 1080p |
| `MISTER_SMALL_VBUF` | A 1 MB scaler buffer per frame: too small for 1120x832 |
| `MISTER_FB`, `MISTER_FB_PALETTE` | A Linux framebuffer on top of the core: not used |
| `MISTER_DEBUG_NOHDMI` | Removes HDMI: debug only |
| `MISTER_DUAL_SDRAM` | Pin layout for dual-SDRAM I/O boards |

The notes below come from the MiSTer template and describe the standard core layout. `<core_name>` is `NeXT-Color`.

## Source structure

### Legend:
* `<core_name>` - you have to use the same name where you see this in this manual. Basically it's your core name.

### Standard MiSTer core should have following folders:
* `sys` - the framework. Basically it's prohibited to change any files in this folder. Framework updates may erase any customization in this folder. All MiSTer cores have to include sys folder as is from this core.
* `rtl` - the actual source of core. It's up to the developer how to organize the inner structure of this folder. Exception is pll folder/files (see below).
* `releases` - the folder where rbf files should be placed. format of each rbf is: <core_name>_YYYYMMDD.rbf (YYYYMMDD is date code of release).

### Other standard files:
* `<core_name>.qpf`- quartus project file. Copy it as is and then modify the line `PROJECT_REVISION = "<core_name>"` according to your core name.
* `<core_name>.qsf` - quartus settings file. In most cases you don't need to modify anything inside (although you may wont to adjust some settings in quartus - this is fine, but keep changes minimal). You also need to watch this file before you make a commit. Quartus in some conditions may "spit" all settings from different files into this file so it will become large. If you see this, then simply revert it to original file.
* `<core_name>.srf` - optional file to disable some warnings which are safe to disable and make message list more clean, so you will have less chance to miss some important warnings. You are free to modify it.
* `<core_name>.sdc` - optional file for constraints in case if core require some special constraints. You are free to modify it.
* `<core_name>.sv` - glue logic between framework and core. This is where you adapt core specific signals to framework.
* `files.qip` - list of all core files. You need to edit it manually to add/remove files. Quartus will use this file but can't edit it. If you add files in Quartus IDE, then they will be added to `<core_name>.qsf` which is recommended manually move them to `files.qip`.
* `clean.bat` - windows batch file to clean the whole project from temporary files. In most cases you don't need to modify it.
* `.gitignore` - list of files should be ignored by git, so temporary files wont be included in commits.
* `jtag.cdf` - it will be produced when you compile the core. By clicking it in Quartus IDE, you will launch programmer where you can send the core to MiSTer over USB blaster cable (see manual for DE10-nano how to connect it). This file normally is not present on cleaned project and not included in commits.

### PLL:
Framework implies use of at least one PLL in the core. Framework doesn't contain this PLL but requires it to be placed in `rtl` folder, so `pll` folder and `pll.v`, `pll.qip` files must be present, however PLL settings are up to the core.

### Verilog Macros

The framework switches this core sets, and why, are listed under Building. The full list:

Macro                    |   Effect
-------------------------|---------------------------------
MISTER_DEBUG_NOHDMI      | Disable HDMI-related modules. Speeds up compilation but only analogue/direct video is available
MISTER_DUAL_SDRAM        | Changes configuration of FPGA pins to work with dual SDRAM I/O boards
MISTER_FB                | Allows to use framebuffer from the core
MISTER_SMALL_VBUF        | Sets a smaller video buffer for the ASCAL
MISTER_DOWNSCALE_NN      | Ascal's downscale mode
MISTER_DISABLE_ADAPTIVE  | Disables adaptive scan lines
MISTER_DISABLE_YC        | Disables the Y/C (composite / S-Video) output
MISTER_DISABLE_ALSA      | Disables mixing Linux (ALSA) audio into the core's audio output
MISTER_DISABLE_VGA_OSD   | No OSD on the analog output (added to this core's sys/, from MacQuadra800_MiSTer)
MISTER_DISABLE_SHADOWMASK| Disables the HDMI shadowmask overlay (added to this core's sys/)
MISTER_FB_PALETTE        | Framebuffer palette


# Quartus version
Cores must be developed in **Quartus v17.0.x**. It's recommended to have updates, so it will be **v17.0.2**. Newer versions won't give any benefits to FPGA used in MiSTer, however they will introduce incompatibilities in project settings and it will make harder to maintain the core and collaborate with others. **So please stick to good old 17.0.x version.** You may use either Lite or Standard license.
