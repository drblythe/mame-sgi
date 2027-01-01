# SGI workstations: a fork of MAME 0.289

This is a fork of [MAME](https://github.com/mamedev/mame) 0.289 that makes
MAME's SGI workstations run IRIX well enough for regular use. It covers the
Indy, Indigo2, Indigo and Personal IRIS, with Newport, Express, Entry and
Eclipse graphics; [Machines](#machines) has the complete list.

They boot to the desktop and run the window system, OpenGL and IRIS GL
programs, networking, audio, SCSI disks, CD-ROMs and DAT tape, and save and
restore state. On a modern x86-64 Linux host an Indy boots IRIX to the
login prompt in about a minute.

It has been tested with many IRIS GL and OpenGL test and demo programs, and
many emulation bugs found that way are fixed: in the SGI drivers and in code
they share with the rest of MAME (the MIPS III recompiler, the x64 and C
recompiler back ends, the scheduler, SCSI, serial and keyboard controllers,
SDL input). There are also speedups and a few new devices and options. Each
change is a separate commit on top of the `mame0289` release tag.

The debugging, fixes and performance work were done with heavy assistance
from Anthropic's Claude (Claude Code, with the Claude Sonnet 5, Claude
Opus 5.5 and Claude Opus 5.6 models); commits carry a `Co-Authored-By` line
naming the model that worked on them.

The tree builds two ways:

- **Full MAME** (every driver), as upstream. SGI-specific behaviour is
  switched on per device by the SGI drivers only, so other drivers keep
  upstream behaviour. `mame -validate` passes.
- **`mamesgi`**, a reduced build with only the SGI machines
  (`SUBTARGET=sgi`), much faster to compile.

## Machines

| Name | Machine | CPU | Graphics | IRIX |
|---|---|---|---|---|
| `indy_4610` | [Indy](#indy-and-challenge-s) | R4600 100 MHz | Newport | 6.5 |
| `indy_4613` | Indy | R4600 133 MHz | Newport | 6.5 |
| `indy_5015` | Indy | R5000 150 MHz | Newport | 6.5 |
| `challenge_s` | [Challenge S](#indy-and-challenge-s) | R5000SC 180 MHz | none (serial console) | 6.5 |
| `indigo2_4415` | [Indigo2](#indigo2) | R4400 150 MHz | Newport, Express | 6.5 |
| `indigo_r4400` | [IRIS Indigo](#indigo) | R4400 150 MHz | Entry, Express | 6.5 |
| `indigo_r4000` | IRIS Indigo | R4000 100 MHz | Entry, Express | 6.5 |
| `indigo` | IRIS Indigo | R3000A 33 MHz | Entry, Express | 5.3 |
| `pi4d35` | [Personal IRIS 4D/35](#personal-iris) | R3000A 36 MHz | Eclipse | 5.3 |
| `pi4d25` | Personal IRIS 4D/25 | R2000A 20 MHz | Eclipse | 5.3 |
| `pi4d20` | Personal IRIS 4D/20 | R2000A 12.5 MHz | Eclipse | 5.3 |

The graphics families are Newport (XL8 and XL24), Express (GR2: XS to
Extreme), Entry (LG1) and Eclipse (GR1, with its bitplane, Z buffer and
Turbo options). [Machine details](#machine-details) gives the CPU and
graphics choices of each machine and how to select them.

The Indy with IRIX 6.5 is what is tested most.

With MAME's default throttling, each machine runs at its real speed: the
emulated CPU at its native clock. So on a fast host, a faster machine
(e.g. `indy_5015`) runs faster than a slower one, as on real hardware.
Throttling can be turned off (`-nothrottle`, or F10 with MAME's hotkeys
on) to run as fast as the host allows, but emulated time then runs ahead
of real time, so the real-time clock and IRIX's system time quickly drift.

## What you need

Not included, and not available from this project:

- **ROM sets.** For example `indy_4610.zip`, containing
  `ip24prom.070-9101-011.bin` and the keyboard controller ROM
  `72x8455.zm82`; for the Indigo2, `indigo2_4415.zip` with
  `ip22prom.070-1367-012.bin` and the same keyboard controller ROM. Put
  the zip in a `roms` directory below the directory you run MAME from, or
  point `-rompath` at it.
- **IRIX.** An IRIX 6.5 installation on a hard disk image (CHD), made from
  your own install media, or the prebuilt IRIX 6.5 CHD described in
  [this IRIXNet forum thread](https://forums.irixnet.org/thread-4081.html),
  which is what this fork was developed and tested with.
- **Demos (optional).** The standard SGI demos (buttonfly, powerflip,
  ideas, flight and others) are on the IRIX 6.5.8 Applications CD, which
  is available as an ISO and as a tarball at
  [jrra.zone/sgi](https://jrra.zone/sgi/).

[sgi.neocities.org](https://sgi.neocities.org/) is a general guide to
running the SGI machines in MAME, including how to make a CHD and install
IRIX on it.

## Building

The usual MAME build instructions apply (see the
[MAME documentation](https://docs.mamedev.org/initialsetup/compilingmame.html)).
This fork adds a reduced target for just the SGI machines:

```sh
make SUBTARGET=sgi -j$(nproc)          # mamesgi
make -j$(nproc)                        # full MAME, as upstream
```

The two builds compile some shared files differently, so to keep both in
one tree give the full build its own directory:
`make BUILDDIR=build-full -j$(nproc)`.

Built and tested with:

| Host | Toolchain | Tested on |
|---|---|---|
| Linux x86-64 | GCC 11 | Linux x86-64 (main development platform) |
| Linux x86-64, cross | [llvm-mingw](https://github.com/mstorsjo/llvm-mingw) 20260616 (LLVM 22), MAME's `windows_x64_clang` target | Windows 7 (SDL front end; OpenGL and bgfx renderers) |
| Linux x86-64, cross | Clang 22 with a Debian bookworm arm64 sysroot, `TARGETOS=linux PLATFORM=arm64` | Raspberry Pi 3, 64-bit Raspberry Pi OS |

LLVM 23 fails on a few upstream 0.289 files. MSVC builds are untested.

## Running

```sh
./mamesgi indy_4610 -hard1 irix.chd -window -mouse -nofilter -resolution 1280x1024
```

- `-hard1` (or `-hard`, see the table below) is the boot disk (SCSI ID 1).
- The Indy keyboard takes all keys. Scroll Lock toggles MAME's own hotkeys
  (Tab for the menu, F6/F7 to save/load state, Esc to quit). While they are
  on, the keys also reach the emulated keyboard.
- The graphics board is a slot, `-gio64_gfx`, on the Indy, Indigo2 and
  Indigo, and a set of Machine Configuration options on the Personal IRIS:
  see [Machine details](#machine-details).
- On a monitor the same size as the emulated screen, `-nowindow` (full
  screen) is more practical than a window. Add `-nounevenstretch` so MAME
  scales only by whole numbers: the screen is then shown 1:1, unblurred,
  instead of stretched to fill the monitor.
- On Windows, MAME uses the bgfx renderer by default (Direct3D 11 where
  available; it needs the `bgfx` directory next to the binary, and
  without it MAME falls back to OpenGL). Both renderers upload only the
  changed parts of the screen: bgfx renders slightly faster, OpenGL uses
  a little less CPU. `-video bgfx` or `-video opengl` picks one.

Options and settings added by this fork:

| Option or setting | What it does |
|---|---|
| `-drc_cache_mb N` | MIPS recompiler code cache size (the SGI machines default to 128 MB) |
| Machine Configuration → RAM bank A/B/C | Each bank holds four SIMMs of 1, 2, 4, 8, 16 or 32 MB (4 to 128 MB per bank). Indy and Challenge S: banks A and B, up to 256 MB, 128 MB by default. Indigo2: banks A to C, up to 384 MB, 128 MB by default. Indigo: banks A to C, up to 384 MB, 128 MB by default. Change it before a cold boot |
| Machine Configuration → Ethernet Link Speed | 10 Mbit/s or Unlimited |
| `-sdl_input_buffer 0/1` | Buffer SDL key and mouse-button events so short presses during a host stall aren't lost (default 1) |
| `-mouse_capture_focus 0/1` | With `-mouse`, capture the pointer while the window has focus instead of while the pointer is over it (default 1). Hover capture grabs and releases on every enter/leave, and dragging windows in IRIX caused bursts of those that left keyboard and mouse input dead until the next Alt-Tab. Part of the SDL front end on every platform; the problem and the fix were seen on X11 |
| Machine Configuration → AES Digital Audio Connection | What is plugged into the AES/S/PDIF connector: None (default), Loopback (AES out to AES in), or Host audio, where AES out and in appear in the Audio Mixer to map to host devices such as an S/PDIF port (PCM audio; the mixer is not bit-transparent, so compressed pass-through formats don't survive) |

New devices: an HLE PS/2 keyboard (the Indy default) and an HLE SGI serial
keyboard (the Indigo default); a flat SGI SCSI controller with embedded
disks (`nwd33c9x`), which reads the disk about 16 times faster in real
time than MAME's stock SCSI emulation (50 MB/s against 3 MB/s reading the
raw disk in IRIX, where the stock path also slows the whole emulation
down); and a DDS DAT tape drive on SIMH `.tap` images
(`-nwd33c9x:auxbus:7 tape -tape FILE.tap`).

Networking uses MAME's TAP interface: a `tap` device on Linux, the
TAP-Windows adapter on Windows. Pick it under Network Devices in the menu.

### Disks and serial ports

MAME's names for these come from each machine's emulation, so they differ
between machines; IRIX's names don't. Disks and CD-ROMs:

| Machine | Boot disk (SCSI ID 1) | Further disks | CD-ROM |
|---|---|---|---|
| Indy, Indigo2, Challenge S, R4x00 Indigo | `-hard1` | `-hard2` to `-hard7` (SCSI IDs 2-7) | `-cdrom`, SCSI ID 6 (R4x00 Indigo: 4) |
| R3000 Indigo, Personal IRIS 4D/35 | `-hard` | add one with `-scsi:N harddisk`; the disks are then `-hard1`, `-hard2`, ... in ID order | `-cdrom`, SCSI ID 4 |
| Personal IRIS 4D/20, 4D/25 | `-hard` | as the 4D/35 | `-cdrom`, SCSI ID 6 (the PROM can't boot from it) |

Serial ports (IRIX's `ttyd1` is the serial console; a slot takes e.g.
`null_modem` with `-bitb socket.HOST:PORT`):

| Machine | ttyd1 | ttyd2 | ttyd3 | ttyd4 |
|---|---|---|---|---|
| Indy, Indigo2, Challenge S | `-ioc2:rs232b` | `-ioc2:rs232a` | | |
| R3000 and R4x00 Indigo | `-rs232b` | `-rs232a` | | |
| Personal IRIS 4D/35 | `-rs232b` | `-rs232a` | `-rs232d` | `-rs232c` |
| Personal IRIS 4D/20, 4D/25 | `-serial0` | `-serial1` | | |

The letters follow the serial chips' channels (channel B is the lower
numbered port), not the port numbers. On the Indigos and the 4D/35,
`ttyd2` has the modem control lines (`ttym2` waits for carrier,
`ttyf2` adds RTS/CTS flow control); the 4D/35's `ttyd3` and `ttyd4` have
only data lines.

### Audio

- Use MAME's high-quality resampler (Audio Mixer in the menu, or
  `<resampler type="1" />` inside `<mixer>` in `cfg/default.cfg`). The
  default low-fidelity one is fine at 48 kHz but adds audible distortion
  to high frequencies when IRIX plays at 44.1 kHz or lower.
- Recording (microphone or line in) needs a sound module that can capture:
  on Linux `-sound pulse` (recommended: it costs little host CPU) or
  `-sound portaudio`. The input comes from the host's default capture
  device, or the one mapped in the Audio Mixer; with PulseAudio, an
  output's monitor can be mapped too, to record what the host plays.
- To monitor the input (apanel's monitor), give IRIX the same input and
  output sample rate: with different rates IRIX's monitor copies the
  samples without converting them, and the result is garbled.
- On the Indy, `-wavwrite` records four channels: the analog output (left,
  right), then the AES digital output (left, right).

### Save states

Save states work: F6 saves (pick a slot), F7 loads, and `-state SLOT` on
the command line starts from one. A state holds the machine, not the disk:
IRIX keeps writing to the CHD after the save, and loading the state over a
disk that has moved on corrupts the filesystem. Keep the disk with the
state: save, quit MAME, copy the CHD, and resume later from that copy
(`-hard1 copy.chd -state 1`). States may not load after updating the
fork.

With `-autosave`, MAME saves the machine when you quit and loads it again
the next time you start that machine without `-state`, so IRIX carries on
where it was. The saved state belongs to the machine, not the disk: it is
only safe if the disk isn't used in between (not booted without
`-autosave`, not swapped for another image or an older copy).

## Machine details

### Indy and Challenge S

CPU:

| Name | CPU |
|---|---|
| `indy_4610` | R4600 100 MHz |
| `indy_4613` | R4600 133 MHz |
| `indy_5015` | R5000 150 MHz |
| `challenge_s` | R5000SC 180 MHz |

Graphics, chosen with `-gio64_gfx` (Indy only):

| Option | Board |
|---|---|
| `xl24` | Newport XL, 24 bitplanes (the default) |
| `xl8` | Newport XL8, 8 bitplanes, dithered RGB |

Both boards run the desktop, IRIS GL and OpenGL.

The Challenge S has no graphics board or keyboard: its console is serial
port 1, MAME's `ioc2:rs232b` slot, at 9600 baud. Its default NVRAM already
selects that console, so it boots straight to it; what is needed is
something on the other end of the port. For example, a TCP socket to a
terminal program, started before MAME:

```sh
socat -,raw,echo=0 TCP-LISTEN:2323,reuseaddr      # in another terminal
./mamesgi challenge_s -hard1 irix.chd -ioc2:rs232b null_modem -bitb socket.127.0.0.1:2323
```

Once IRIX is up you can also log in over the network.

### Indigo2

CPU: R4400 150 MHz (`indigo2_4415`).

Graphics, chosen with `-gio64_gfx`:

| Option | Board |
|---|---|
| `xl24` | Newport XL, 24 bitplanes (the default) |
| `xl8` | Newport XL8, 8 bitplanes, dithered RGB |
| `xz` | Express XZ (GR5): 4 geometry engines, 24 bitplanes, Z buffer |
| `elan` | Express Elan (GR3): 4 geometry engines, 24 bitplanes, Z buffer |
| `extreme` | Express Extreme (GU1): 8 geometry engines, 2 raster engines, 24 bitplanes, Z buffer |

- The Express boards need IRIX's Express software, which IRIX installs only
  when such a board is in the machine: a disk made on the Indy or with XL
  graphics has none.
- The Express screen is 1280x1024 at 60 or 72 Hz (Machine Configuration);
  other video formats run at the wrong rate.

The Indigo2 boots the same IRIX 6.5 disk as the Indy: IRIX rebuilds its
kernel for the Indigo2 on the first boot. It passes the same tests as the
Indy. Its PROM keeps its settings in a serial EEPROM, which starts out with
the PROM's defaults: the Ethernet address is `ff:ff:ff:ff:ff:ff`, which
IRIX's networking can't use. Set it, and a serial console if wanted, from
the PROM's Command Monitor (`setenv -f eaddr 08:00:69:xx:yy:zz`, exactly in
that form; `setenv console d1`), then leave MAME normally so the EEPROM is
saved. The machine has three RAM banks (Machine Configuration), 128 MB by
default and up to 384 MB, and a second SCSI bus.

### Indigo

CPU:

| Name | CPU |
|---|---|
| `indigo_r4400` | R4400 150 MHz |
| `indigo_r4000` | R4000 100 MHz |
| `indigo` | R3000A 33 MHz |

Graphics, chosen with `-gio64_gfx` on all three:

| Option | Board |
|---|---|
| `lg1` | Entry (LG1): 8 bitplanes, 1024x768 (the default) |
| `xs` | Express XS: 1 geometry engine, 8 bitplanes |
| `xsz` | Express XS with Z buffer |
| `xs24` | Express XS24: 1 geometry engine, 24 bitplanes |
| `xs24z` | Express XS24 with Z buffer |
| `xz` | Express XZ: 2 geometry engines, 24 bitplanes, Z buffer |
| `elan` | Express Elan: 4 geometry engines, 24 bitplanes, Z buffer |
| `extreme` | Express Extreme: 8 geometry engines, 2 raster engines, 24 bitplanes, Z buffer |

- With `lg1`, `-nomaximize` opens the window at the board's 1024x768.
- The Express (GR2) boards show 1280x1024 at 60 or 72 Hz (Machine
  Configuration).
- SGI sold the Extreme for the Indigo2, not for the Indigo.
- IRIX installs only the software for the board that is in the machine, so
  a disk installed with `lg1` has no driver for the Express boards and the
  other way round. Use a disk for each, or install with the board you want
  to use.

#### R4000 and R4400 Indigo

The R4000 and R4400 Indigo are the IP20 board, which needs its own IRIX
installation: the Indy and Indigo2 share one IRIX 6.5 disk (IP22 and IP24
are one kernel family, rebuilt for the machine at its first boot), which
the IP20 can't run. IRIX 6.5.22 is the last release that supports the IP20,
and MAME runs its installer from the CD images as the hardware does. The
ROM set (`indigo_r4400.zip` or `indigo_r4000.zip` with
`ip20prom.070-8116-005.bin`) goes in the ROM path, and the keyboard's
`sgi_kbd.zip` too if you select the keyboard that runs its 8031 firmware
(`-keyboard_port keyboard_8031`; the default keyboard needs no ROM). Both
models run on the MIPS III recompiler (a build option,
`MAME_SGI_IP20_R4000_INTERPRETER` in `src/mame/sgi/ip20.cpp`, selects
MAME's separate R4000 interpreter instead). Audio, input and output, runs
SGI's own DSP56001 microcode, as IRIX loads it. The AES digital audio input
and output are not emulated. They have 128 MB of RAM by default and take up
to 384 MB (three banks of 4x32M) in Machine Configuration.

Some things look like emulation bugs but come from IRIX 6.5.22's software
for the Entry board, and should be the same on the real machine:

- IRIS GL programs that draw flat-shaded polygons with the Z buffer on show
  them broken: each triangle comes out as a few rows running to the edge of
  the window, the rest missing. This is a bug in IRIX 6.5.22's IRIS GL
  library for the LG1 (`/usr/gfx/arch/IP20LG1MC/libgl.so` and
  `IP20LG1MC32/libgl.so`), not in the emulation: the library's routine for
  these triangles stores two edge slopes and reads one of them back twice,
  so real hardware draws the same. IRIX 5.3's library for the board has it
  right. Gouraud shading, drawing without the Z buffer and OpenGL are not
  affected.

#### R3000 Indigo

`indigo` is the first IRIS Indigo, the IP12 board, with the same graphics
boards, audio, SCSI and Ethernet as the R4x00 models and its own memory
controller. It runs IRIX 5.3, installed from the IRIX 5.3 CD image; the
R4x00 Indigos' IRIX 6.5 doesn't run on it. The ROM set is `indigo.zip`
(`ip12prom.070-8088-xxx.u56`, PROM 4.0.1 Rev C, the default, and
`ip12prom.070-8088-002.u56`, Rev D); `sgi_kbd.zip` is needed only for the
keyboard that runs its 8031 firmware.

To install, attach the CD image (`-cdrom`, SCSI ID 4) and from the PROM's
Command Monitor start the CD's standalone shell and its disk utility to
label the disk:

    boot -f dksc(0,4,8)sashIP12
    boot -f dksc(0,4,7)stand/fx.IP12 --x

then choose "Install System Software" in the System Maintenance Menu and
install from `/CDROM/dist` in inst.

The CPU runs on MAME's R3000 interpreter (there is no recompiler for it) at
the real machine's speed; the idle desktop costs about 0.2 host cores, 0.4
once IRIX has loaded the audio microcode. Disk transfers run at about a
third of real speed. It has 96 MB, its maximum, in three banks of 4x8M
(Machine Configuration). Audio works as on the R4x00 Indigo. On the first
boot after installation IRIX may not find the audio device yet; it does
from the next boot.

Its PROM keeps its settings in a serial EEPROM, including the Ethernet
address, which a real board has from the factory and which this PROM has
no command to set. A new NVRAM starts with 08:00:69:12:34:58 (the PROM's
other defaults: autoboot, console on the screen). For a serial console,
`setenv console d` in the Command Monitor.

### Personal IRIS

CPU:

| Name | CPU |
|---|---|
| `pi4d35` | 4D/35, R3000A 36 MHz |
| `pi4d25` | 4D/25, R2000A 20 MHz |
| `pi4d20` | 4D/20, R2000A 12.5 MHz |

Graphics: Eclipse (GR1) on all three. Its options are in Machine
Configuration, named as SGI sold them; change them before a cold boot:

| Setting | Choices | Default |
|---|---|---|
| Bitplanes | 8 (base board, G) or 24 (BP4 option) | 24 |
| Z Buffer (ZB3 option) | Yes / No | Yes |
| Turbo (TG option) | Yes / No | No |
| Cursor | single color (one Bt431) or two color (an owner modification) | single |

The 4D/35 has the IP12 board of the R3000 Indigo, the 4D/25 and 4D/20 the
older IP6 board. All three run IRIX 5.3, which needs the GR1 software and,
on the 4D/20 and 4D/25, the IP6 kernel. The ROM sets are `pi4d35.zip`
(`ip12prom.070-8086-002.u61`, PROM 4.0.1 Rev C, the default;
`ip12prom.002be.u61`, Rev D, and `ip12prom.070-8045-002.u61`, 4.0 Rev A)
and `pi4d20.zip` (`070_8000_007_boot_0.h1c5` to `_3.h1e6`, also used by the
4D/25). PROM Rev D drives only LG1 and GR2 boards: with GR1 it can't open
its console.

The 4D/30 (`pi4d30`) is present too, but untested: no dump of its PROM is
available, so it can't start.

The geometry engine (GE5) runs SGI's microcode, as IRIX loads it, with its
floating point unit; Turbo adds four TMS320C30 DSPs that take commands in
turn and draw in parallel, running their own microcode. The 24-bit board
draws the same pictures as the Indy wherever the GR1 does what the Indy
does (it has no two-sided lighting or spotlights). The emulated machine
runs at its real speed at the desktop and in light use; heavy drawing,
especially with Turbo, runs below real time on a typical host. The raster
engine fills pixels in no emulated time, so filled polygons draw faster
than on the real board.

Some things look like emulation bugs but come from the GR1 or its IRIX 5.3
software, and should be the same on the real machine:

- The GR1 has no alpha blending in IRIS GL. powerflip draws its smooth
  wireframes only with blending, so buttonfly's "Flip Wireframe" and "F15"
  show a black window. `powerflip -W` instead of `-w` draws them with
  plain lines.
- IRIS GL antialiases lines in color index mode only, and `subpixel()`
  affects only antialiased lines.
- IRIS GL's `pixmode()` knows pixel sizes 8, 16 and 32, the offset and the
  stride; the other modes are ignored.
- OpenGL's polygon stipple is fixed to the screen instead of the window,
  with the left and right halves of the pattern exchanged, and the first
  polygon drawn with a polygon offset can be missing.
- When the window of a Z-buffered GL program is moved while the program
  draws, it can look wrong until the next frame is drawn.
- With 8 bitplanes, IRIS GL's `rectcopy()` in RGB mode copies in the wrong
  colors (dark red). This follows from the chip's documentation, but has
  not been compared with a real board.

A new NVRAM starts with an Ethernet address, which a real board has from
the factory (4D/35 08:00:69:12:34:59, 4D/20 and 4D/25 08:00:69:12:34:5a),
and the console on the screen; `setenv console d` in the Command Monitor
for a serial console. The 4D/35 has 16 MB and the 4D/20 and 4D/25 8 MB by
default, with more in Machine Configuration. Audio works on all three: the
4D/35 has the Indigo's DSP; the 4D/20 and 4D/25 play 8-bit sound at 8, 16
or 32 kHz (recording returns silence).

IRIX 5.3 installs on the 4D/35 from the CD image as on the R3000 Indigo:
with a blank disk and the CD at SCSI ID 4, from the Command Monitor

    boot -f dksc(0,4,8)sashIP12
    boot -f dksc(0,4,7)stand/fx.IP12 --x

to label the disk (`r`, `ro`, then `exit`), then "Install System Software"
in the System Maintenance Menu and `from /CDROM/dist`, `go` in inst; inst
picks the GR1 software by itself. The 4D/20 and 4D/25's PROM can't boot
from a CD: attach a copy of the CD image as a second disk at SCSI ID 6
(`-scsi:6 harddisk -hard2 irix53.hd`, the image renamed or linked to
`.hd`; give the system disk as `-hard1`), then from the Command Monitor

    dksc(0,6,8)sash.IP6 dksc(0,6,7)stand/fx.IP6 -x
    setenv tapedevice dksc(0,6,8)
    dksc(0,6,8)sash.IP6 -m

to label the disk and start the installer; in inst, `sh`, then
`mkdir /mnt; mount -r /dev/dsk/dks0d6s7 /mnt; exit`, and `from /mnt/dist`,
`go`. inst picks the IP6 kernel and the GR1 software. About 30 minutes on
the 4D/35 and 70 on the 4D/20 with a fast host.

## Performance

Approximate gains, as measured in this project. Stock 0.289 can't be used
as the baseline for most rows: on the test disk image it crashes in the MIPS
recompiler during IRIX's first-boot kernel relink, and its serial console
drops characters, so "before" is usually the fork without that change, which
behaves like stock in that area.

| Area | Before | After | Before is |
|---|---|---|---|
| Booting IRIX 6.5 to the login prompt | crashes in the recompiler | about 1 minute (modern x86-64 Linux host) | stock 0.289 |
| Disk reads (raw, 197 MB) | 3.1 MB/s real time (7.8 MB/s guest time) | 50 MB/s | MAME's stock SCSI path |
| Ethernet, 10 Mbit link (default) | transmit unpaced, receive ~1.2-1.4 MB/s, lost frames and Ethernet memory corruption (boot panics) | ~1.2 MB/s each way, like real hardware | stock behaviour |
| Ethernet, Unlimited setting | not available | TCP ~8 MB/s out, ~10 MB/s in; UDP ~9.6 MB/s out with no loss | new |
| Recompiles of user code per boot | 321-351 k | 235 k; host instructions -20 %, cycles -18 % | stock MIPS3 recompiler |
| Recompiles avoided by redispatch (TLB-mismatch and missing-code handlers) | 0 % | ~50-56 % of arrivals | stock |
| Recompiler code generation cost | | boot host instructions -19 % (cache-line size read once, label map, RECOVER memo) | stock |
| Main memory access | | boot instructions -9.8 %, cycles -6 % (direct RAM path) | stock |
| FPU and exception paths | | boot cycles -18.5 %, branch misses -59 % | stock |
| Recompiler hash tables | 48.5 MB | 25.5 MB | stock |
| Host CPU at the idle desktop | 0.52 cores | ~0.07 cores | earlier fork, measured step by step (idle loop, HLE keyboard, keyboard controller, dirty-rectangle GL upload) |
| Audio | 8-bit playback precision, no recording, no digital audio | 16-bit playback, stereo recording, AES digital in/out | stock |

The percentages are each change on its own, measured with hardware counters
over a boot; they don't add up to a single figure.

## Status

- The SDL Windows build runs on Windows 7 with the Universal C Runtime;
  the native Windows front end needs Windows 10.
- On AArch64 the recompiler works but a Raspberry Pi 3 runs at about 40 %
  of real speed.
- Diagnostics used during development remain in the code as `MAME_SGI_*`
  macros, all off by default.
- The guest clock counts emulated time, so it falls behind while the
  emulation runs below real speed (heavy drawing on the Personal IRIS, for
  example). IRIX 6.5 (Indy, Indigo2, Challenge S, R4x00 Indigo) compares
  its clock with the clock chip, which this fork keeps on host time, and
  catches up at about 2 s a minute. IRIX 5.3 (R3000 Indigo, Personal IRIS)
  reads the chip only at boot: its clock stays behind until it is set
  again, e.g. with `date` or by rebooting.

## Releases

Releases are tagged `mame0289-sgiNNN`, with built binaries for Linux
x86-64, Linux ARM64 and Windows x64 on the repository's Releases page.
What changed in each is in [CHANGES-SGI.md](CHANGES-SGI.md). Latest:
`mame0289-sgi005` (2027-01-01).

## Contact

Questions and bug reports: open an issue on this repository. Problems that
also happen in upstream MAME belong at [MAME Testers](https://mametesters.org/).

## License

Same as MAME: the project as a whole is GPL-2.0-or-later, and individual
files carry their own (mostly BSD-3-Clause) license. See [COPYING](COPYING)
and [docs/legal](docs/legal).

MAME is a registered trademark of Gregory Ember. This is an unofficial fork,
not endorsed by the MAME team.
