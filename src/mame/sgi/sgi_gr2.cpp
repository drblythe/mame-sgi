// license:BSD-3-Clause
// copyright-holders:blythe

/*
 * SGI GR2 (Express) graphics: XS, XS24 and Elan.
 *
 * Board address map (offsets from the board base, 0x1f000000 on the IRIS
 * Indigo):
 *   0x00000-0x1ffff  shared data RAM (shram), 32K words
 *   0x40000-0x5ffff  graphics FIFO: a write to 0x40000 + 4 * t enters token
 *                    t[8:0] with the data word; t[14:9] select vertex and
 *                    data conversion modes
 *   0x60000-0x67fff  HQ2 microcode RAM, one 24-bit word per location
 *   0x68000-0x69fff  GE7 register windows, 0x400 bytes each (eight); a window
 *                    holds the GE's RAM0, 256 words
 *   0x6a000-0x6a11f  HQ2 registers
 *   0x6b000          write: clear finish flag 3
 *   0x6c000-0x6c00f  board straps RD0-RD3
 *   0x6c020          clock
 *   0x6c040-0x6c05b  VC1
 *   0x6c0a0-0x6c0ff  Bt457 DACs (red, green, blue)
 *   0x6c100-0x6c1bf  XMAP5s (five, then all at once)
 *   0x6c200-          RE3
 *
 * The PROM finds the board by HQ2's MYSTERY register (0xdeadbeef), the
 * number of GE7s by writing and reading back RAM0 in each window, and the
 * options by the straps. It loads the HQ2 microcode directly and the GE7
 * microcode a word at a time: GEPC selects the word, RAM0 0xf8-0xfb of GE
 * 0 hold its datapath part D[102:0] and a write of GE7_LOAD_UCODE its
 * sequencer part S[25:0] stores the whole word; a read of GE7_LOAD_UCODE
 * returns S and puts D back in RAM0 0xf8-0xfb, so the loader can check
 * the word it wrote.
 *
 * After UNSTALL, the HQ2 command engine runs the token routine whose
 * address is the token number: it moves FIFO data words into a GE's RAM0
 * and starts the GE sequencer at a GE microcode address. The GE7 runs one
 * 103-bit microword per step (ALU, multiplier, three RAMs, sixteen
 * registers, the shared RAM) and writes the RE3 from its output register.
 *
 * No documentation of the HQ2 microword, the GE7 microword or the RE3 is
 * known; the models here are reconstructed from the microcode itself and
 * from SGI's diagnostics, which they pass. Unknown codes are logged.
 *
 * TODO: multi-GE (Elan) sequencing, DMA, the RE3 beyond spans and
 * patterns, 24-bit display, cursor.
 */

#include "emu.h"
#include "sgi_gr2.h"

#include <cmath>
#include <cstdlib>
#include <cstring>

#define LOG_FIFO    (1U << 1)
#define LOG_HQ      (1U << 2)
#define LOG_GE      (1U << 3)
#define LOG_MISC    (1U << 4)
#define LOG_UCODE   (1U << 5)
#define LOG_CE      (1U << 6)
#define LOG_RE3     (1U << 7)
#define LOG_UNKNOWN (1U << 8)
#define LOG_SHRAM   (1U << 9)
#define LOG_XMAP    (1U << 10)
#define LOG_VC1     (1U << 11)
#define LOG_UNKLIST (1U << 12) // every loaded GE word with an unhandled case, at the next dispatch

#define VERBOSE (LOG_GENERAL | LOG_FIFO | LOG_HQ | LOG_MISC | LOG_UNKNOWN | LOG_SHRAM | LOG_XMAP)
#include "logmacro.h"

DEFINE_DEVICE_TYPE(SGI_GR2, sgi_gr2_device, "sgi_gr2", "SGI GR2 Express graphics")

namespace {

// HQ2 register indices (word offsets from 0x6a000)
enum hq_reg : unsigned
{
	HQ_ATTRJMP = 0x00,          // 16 words
	HQ_VERSION = 0x10,
	HQ_NUMGE = 0x11,
	HQ_FIN1 = 0x12,
	HQ_FIN2 = 0x13,
	HQ_DMASYNC = 0x14,
	HQ_FIFO_FULL_TIMEOUT = 0x15,
	HQ_FIFO_EMPTY_TIMEOUT = 0x16,
	HQ_FIFO_FULL = 0x17,
	HQ_FIFO_EMPTY = 0x18,
	HQ_GE7_LOAD_UCODE = 0x19,
	HQ_GEDMA = 0x1a,
	HQ_HQ_GEPC = 0x1b,
	HQ_GEPC = 0x1c,
	HQ_INTR = 0x1d,
	HQ_UNSTALL = 0x1e,
	HQ_MYSTERY = 0x1f,
	HQ_REFRESH = 0x20,
};

char const *const hq_name[0x48] =
{
	"attrjmp0", "attrjmp1", "attrjmp2", "attrjmp3", "attrjmp4", "attrjmp5", "attrjmp6", "attrjmp7",
	"attrjmp8", "attrjmp9", "attrjmp10", "attrjmp11", "attrjmp12", "attrjmp13", "attrjmp14", "attrjmp15",
	"version", "numge", "fin1", "fin2", "dmasync", "fifo_full_timeout", "fifo_empty_timeout", "fifo_full",
	"fifo_empty", "ge7loaducode", "gedma", "hq_gepc", "gepc", "intr", "unstall", "mystery",
	"refresh",
};

// status bits in VERSION
constexpr u32 STATUS_FIN1 = 1U << 2;
constexpr u32 STATUS_FIN2 = 1U << 1;
constexpr u32 STATUS_FIN3 = 1U << 0;

// GE7 sequencer word rate: 32 MFLOPS from a multiplier and an adder, each
// issuing once per microword
constexpr u32 GE_WORD_CLOCK = 16'000'000;

// RAM0 words of GE 0 that stage a GE7 microcode word, and its revision
constexpr unsigned RAM0_UCODE = 0xf8;
constexpr unsigned RAM0_REVISION = 0xfd;

constexpr unsigned GE_WINDOWS = 8;
constexpr unsigned GE_UCODE_WORDS = 0x10000;
constexpr unsigned SHRAM_WORDS = 0x8000;
constexpr unsigned TMEM_WORDS = 0x8000; // the GE's addresses 0x8000-0xffff (tiles)

constexpr unsigned FB_WIDTH = 1280;
constexpr unsigned FB_HEIGHT = 1024;

/*
 * HQ2 command-engine microword H[23:0]:
 *   H[23:21] class: 0/1 flow, 2/3 MOVE (3: more follow in the burst),
 *            4 control bits, H[23:18] 0x36 GE dispatch
 *   flow:    H[20:16] condition, H[15:13] kind (0 with condition 1: jump
 *            while the next FIFO word is the data token, so a primitive
 *            token takes any number of operand sets; 2 with condition 1:
 *            jump if the GE rotator is at GE 0; 3 jump, 4 call, 5
 *            return with condition 0, a conditional jump otherwise; 6/7
 *            with condition 0 after control 0x60: jump if / unless the
 *            GE index has wrapped), H[12:0] target
 *   MOVE:    H[13:5] destination (< 128: RAM0 word of the GE; above: HQ2
 *            state, where 0x120-0x13f also reach RAM0 through the relative
 *            vector, and 0x160-0x17f reach it and attribute register
 *            dst - 0x20), H[4:0] source (0 FIFO data, 1 0xffff, 2 0, 4 GE
 *            number, 5 NUMGE, 16-31 attribute registers 0x140-0x14f)
 *   control: bit 0 finish flag 2; bit 7 without bit 4
 *            puts the relative vector at RAM0 word 0x20, bit 4 at word 0;
 *            0x60 steps to the next GE
 *   dispatch: H[15:0] GE microcode address
 *   0x202000 and 0x100000 end the token routine; 0xa00100 discards the
 *   token's own data word, 0x200000 too unless a MOVE has taken it.
 */
constexpr u32 HQ_END_TOKEN = 0x202000;

/*
 * GE7 microword: sequencer part S[25:0] and datapath part D[102:0].
 *   S[25:22] control: 1/5 jump, 2/6 call, 3/7 conditional jump, 4/8
 *            conditional call (1-4 with one delay slot), 9 return, a end
 *            of routine (both with one trailing word)
 *   S[21:16] shared-RAM access: bit 5 direction (1 read, 0 write),
 *            bit 3 absolute address S[15:0], bits 2-0 the pointer update
 *            after the access (7 increment, 0 decrement, 6 none, 1 pointer
 *            = base + S[15:0], 3 base = pointer = S[15:0]); addresses
 *            0x8000 up are
 *            a separate tile memory. A write stores O, or with D88 the
 *            register D[19:16]. Except: 0x01 pointer = the internal bus (the
 *            last shared-RAM word read; with D88 the register); the data
 *            funnel between shared RAM and the RE3's open DMA span: 0x05
 *            count - 1, 0x03/0x04 shared-RAM address, 0x35 start (S[1]
 *            shared RAM, S[0] host, S[3] to the RE3, S[6] tile mode), 0x34
 *            wait; 0x06-0x10 the tile funnel's parameters (see
 *            funnel_tile)
 *   S[15:0]  branch target, shared-RAM address or offset
 */
inline u32 dbits(u32 const *d, unsigned hi, unsigned lo)
{
	u64 const v = (u64(d[(lo >> 5) + 1]) << 32) | d[lo >> 5];
	return u32(v >> (lo & 31)) & u32((1ULL << (hi - lo + 1)) - 1);
}

// datapath fields
enum : unsigned
{
	D_RE3_GROUP_HI = 101, D_RE3_GROUP_LO = 100,
	D_RE3_REG_HI = 99, D_RE3_REG_LO = 95,
	D_RE3_STROBE = 94,
	D_SORT_HI = 93, D_SORT_LO = 90,
	D_REGSTORE = 88,
	D_OUTCODE = 83,
	D_REGWE_HI = 87, D_REGWE_LO = 86,
	D_DRIVE_HI = 85, D_DRIVE_LO = 84,
	D_GBUS_RX1 = 82,
	D_RAM1WE_HI = 81, D_RAM1WE_LO = 80,
	D_GBUS_RX2 = 79,
	D_RAM2WE_HI = 78, D_RAM2WE_LO = 77,
	D_RAM0WE_HI = 75, D_RAM0WE_LO = 74,
	D_OLOAD = 73,
	D_REG_BUS = 72,
	D_OMPY = 71,
	D_ALUB_HI = 70, D_ALUB_LO = 68,
	D_ALUA_HI = 67, D_ALUA_LO = 65,
	D_MPYB_HI = 64, D_MPYB_LO = 62,
	D_MPYA_HI = 61, D_MPYA_LO = 59,
	D_SEL_HI = 57, D_SEL_LO = 51,
	D_ALUOP_HI = 50, D_ALUOP_LO = 45,
	D_MPYOP_HI = 44, D_MPYOP_LO = 43,
	D_RAM1A_HI = 41, D_RAM1A_LO = 37,
	D_RAM2A_HI = 35, D_RAM2A_LO = 31,
	D_RAM0A_HI = 30, D_RAM0A_LO = 24,
	D_REGW_HI = 23, D_REGW_LO = 20,
	D_STREG_HI = 19, D_STREG_LO = 16,
	D_ALUBR_HI = 15, D_ALUBR_LO = 12,
	D_ALUAR_HI = 11, D_ALUAR_LO = 8,
	D_MPYBR_HI = 7, D_MPYBR_LO = 4,
	D_MPYAR_HI = 3, D_MPYAR_LO = 0,
};

enum flag : u8 { F_N = 1, F_Z = 2, F_P = 4, F_MN = 8, F_MZ = 16 };

// reciprocal and reciprocal square root seed ROMs (7-bit mantissas)
u8 const seed_rcp[128] =
{
	0x7f, 0x7e, 0x7c, 0x7a, 0x78, 0x76, 0x75, 0x73, 0x71, 0x6f, 0x6d, 0x6c, 0x6a, 0x68, 0x67, 0x65,
	0x64, 0x62, 0x60, 0x5f, 0x5d, 0x5c, 0x5a, 0x59, 0x58, 0x56, 0x55, 0x53, 0x52, 0x51, 0x4f, 0x4e,
	0x4d, 0x4c, 0x4a, 0x49, 0x48, 0x47, 0x45, 0x44, 0x43, 0x42, 0x41, 0x40, 0x3f, 0x3d, 0x3c, 0x3b,
	0x3a, 0x39, 0x38, 0x37, 0x36, 0x35, 0x34, 0x33, 0x32, 0x31, 0x30, 0x2f, 0x2e, 0x2d, 0x2c, 0x2c,
	0x2b, 0x2a, 0x29, 0x28, 0x27, 0x26, 0x25, 0x25, 0x24, 0x23, 0x22, 0x21, 0x21, 0x20, 0x1f, 0x1e,
	0x1e, 0x1d, 0x1c, 0x1b, 0x1b, 0x1a, 0x19, 0x18, 0x18, 0x17, 0x16, 0x16, 0x15, 0x14, 0x14, 0x13,
	0x12, 0x12, 0x11, 0x10, 0x10, 0x0f, 0x0e, 0x0e, 0x0d, 0x0d, 0x0c, 0x0b, 0x0b, 0x0a, 0x0a, 0x09,
	0x09, 0x08, 0x07, 0x07, 0x06, 0x06, 0x05, 0x05, 0x04, 0x04, 0x03, 0x03, 0x02, 0x02, 0x01, 0x01,
};
u8 const seed_rsq[128] =
{
	0x35, 0x33, 0x32, 0x30, 0x2f, 0x2e, 0x2d, 0x2b, 0x2a, 0x29, 0x28, 0x27, 0x26, 0x25, 0x23, 0x22,
	0x21, 0x20, 0x1f, 0x1e, 0x1e, 0x1d, 0x1c, 0x1b, 0x1a, 0x19, 0x18, 0x17, 0x16, 0x16, 0x15, 0x14,
	0x13, 0x13, 0x12, 0x11, 0x10, 0x10, 0x0f, 0x0e, 0x0e, 0x0d, 0x0c, 0x0b, 0x0b, 0x0a, 0x0a, 0x09,
	0x08, 0x08, 0x07, 0x07, 0x06, 0x05, 0x05, 0x04, 0x04, 0x03, 0x03, 0x02, 0x02, 0x01, 0x01, 0x00,
	0x7f, 0x7e, 0x7c, 0x7a, 0x78, 0x76, 0x74, 0x73, 0x71, 0x6f, 0x6e, 0x6c, 0x6a, 0x69, 0x67, 0x66,
	0x64, 0x63, 0x62, 0x60, 0x5f, 0x5e, 0x5c, 0x5b, 0x5a, 0x59, 0x57, 0x56, 0x55, 0x54, 0x53, 0x52,
	0x51, 0x4f, 0x4e, 0x4d, 0x4c, 0x4b, 0x4a, 0x49, 0x48, 0x47, 0x46, 0x45, 0x45, 0x44, 0x43, 0x42,
	0x41, 0x40, 0x3f, 0x3e, 0x3e, 0x3d, 0x3c, 0x3b, 0x3a, 0x3a, 0x39, 0x38, 0x37, 0x37, 0x36, 0x35,
};

/*
 * IEEE single arithmetic as the GE7 does it: denormal operands and results
 * are zero, an infinite or NaN operand gives a NaN.
 */
inline float u2f(u32 b) { float f; std::memcpy(&f, &b, 4); return f; }
inline u32 f2u(float f) { u32 b; std::memcpy(&b, &f, 4); return b; }

inline bool f_special(u32 b) { return ((b >> 23) & 0xff) == 0xff; }

inline double f_value(u32 b)
{
	if (!(b & 0x7f800000))
		return 0.0;
	return double(u2f(b));
}

inline u32 f_result(double x)
{
	if (x == 0.0)
		return 0;
	u32 const r = f2u(float(x));
	if (!(r & 0x7f800000))
		return r & 0x80000000; // underflow
	return r;
}

inline bool f_isfloat_op(unsigned op)
{
	switch (op)
	{
	case 3: case 4: case 5: case 6: case 7: case 8: case 9: case 10: case 11:
	case 12: case 13: case 14: case 15: case 20: case 22: case 30: case 31:
		return true;
	default:
		return false;
	}
}

/*
 * RE3 coordinates: IEEE single (the PROM's drawing routines), or 12.11
 * fixed point biased by 2048 in the low 23 bits (DMA routines, and the
 * IRIX microcode's (v ^ 0x800) * 0x800, whose upper bits are left over).
 * A value that isn't a plausible coordinate as a float is fixed point.
 *
 * The primitives (rows count up the screen, row = 1023 - X's y; window
 * origin from the GE context); each starts with the write after its
 * command (re3_write):
 *   rectangle  1.00 / 1.01 x start / end, 1.03 = 1.04 bottom edge,
 *              1.05 top row, 2.1f = 0 (X sends 1.00 after it, the
 *              textport its colour 2.00); x in [1.00, 1.01), rows in
 *              (1.04, 1.05]
 *   pattern    3.07 = 0x18fc18, the rectangle registers, 2.1f = 0, then
 *              2.1e = row count, then the rows to 2.1e or 0.00 (MSB left)
 *   image      2.1f = 1, 2.0b = 1, 3.07 = 0x188010 + pixel phase in bits
 *              11-10, 1.00/1.01 x start/end + 0.5 as floats, 1.05 top
 *              row, 1.04 bottom edge, 2.1f = 0, then 2.1e = word count and
 *              the words: four 8-bit pixels each, the first in bits 31-24,
 *              each row starting at the phase byte of a new word
 *   span       1.00 x, 1.01 row, 0.00/0.08 x/row step (0x8000 = 1), 1.02
 *              the end on the major axis, 2.1f = 2 (lines, span lists,
 *              points)
 *   tile       a DMA span (2.1f = 0x200000) fed by the GE's tile funnel
 */
inline bool re3_is_fixed(u32 v)
{
	if (!(v & 0x7f800000))
		return true;
	// a positive float NaN or infinity (the GE's 0x7fc00000 'no position',
	// e.g. the line command a move2i sends from the previous point) is a
	// float, never fixed point (those leave bits 30-23 clear)
	if ((v & 0xff800000) == 0x7f800000)
		return false;
	// a float in [4096, 8192) is the GE's float-to-fixed conversion (the
	// coordinate + 6144 as a float, whose 23 mantissa bits are the biased
	// 12.11 value; OpenGL's glBitmap raster position). It can come with the
	// sign bit set (the lower edges of OpenGL's one-pixel texture spans,
	// token 0x02a): the RE3 keeps bits 22-0 only
	if ((v & 0x7f800000) == 0x45800000)
		return true;
	// fixed point from the microcode's (v ^ 0x800) * 0x800 keeps the
	// coordinate's upper bits above bit 22: small exponent fields, or
	// nearly all ones for negative coordinates. A float is never near
	// either: its smallest is one clipped to the screen's left edge
	return BIT(v, 23, 8) < 0x40 || BIT(v, 23, 8) >= 0xc0;
}

// a coordinate: fixed point (exponent 0) counts from -2048, a float from 2:
// the GE adds its constant 2.0 to every float coordinate, which keeps their
// exponents off the fixed-point one. Pixel p is at p in both
inline double re3_coord(u32 v)
{
	if (re3_is_fixed(v))
		return double(v & 0x7fffff) / 2048.0 - 2048.0;
	return double(u2f(v)) - 2.0;
}

} // anonymous namespace

sgi_gr2_device::sgi_gr2_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
	: device_t(mconfig, SGI_GR2, tag, owner, clock)
	, m_screen(*this, "screen")
	, m_vc1(*this, "vc1")
	, m_config(*this, "CONFIG")
	, m_vblank_cb(*this)
	, m_fifo_cb(*this)
	, m_board(BOARD_XS)
{
}

static INPUT_PORTS_START(sgi_gr2)
	PORT_START("CONFIG")
	PORT_CONFNAME(0x08, 0x00, "Monitor")
	PORT_CONFSETTING(0x00, "1280x1024 60 Hz")
	PORT_CONFSETTING(0x08, "1280x1024 72 Hz")
INPUT_PORTS_END

ioport_constructor sgi_gr2_device::device_input_ports() const
{
	return INPUT_PORTS_NAME(sgi_gr2);
}

void sgi_gr2_device::device_add_mconfig(machine_config &config)
{
	SGI_VC1(config, m_vc1, 107'352'000);

	SCREEN(config, m_screen, SCREEN_TYPE_RASTER);
	// 1280x1024 at 60 Hz; square pixels in every video format
	m_screen->set_raw(107'352'000, 1680, 0, 1280, 1065, 0, 1024);
	m_screen->set_native_aspect();
	m_screen->set_screen_update(FUNC(sgi_gr2_device::screen_update));
	m_screen->screen_vblank().set([this](int state) { if (state) update_timing(); m_vblank_cb(state); });
}

void sgi_gr2_device::device_start()
{
	m_shram = std::make_unique<u32[]>(SHRAM_WORDS);
	m_tmem = std::make_unique<u32[]>(TMEM_WORDS);
	m_hqucode = std::make_unique<u32[]>(0x2000);
	m_ram0 = std::make_unique<u32[]>(GE_WINDOWS * 256);
	m_seq_timer = timer_alloc(FUNC(sgi_gr2_device::seq_done), this);
	m_geucode = std::make_unique<u32[]>(GE_UCODE_WORDS * 5);
	m_fb = std::make_unique<u32[]>(FB_WIDTH * FB_HEIGHT);
	m_cid = std::make_unique<u8[]>(FB_WIDTH * FB_HEIGHT);
	m_aux = std::make_unique<u8[]>(FB_WIDTH * FB_HEIGHT);
	m_zb = std::make_unique<s32[]>(FB_WIDTH * FB_HEIGHT);
	m_stencil = std::make_unique<u8[]>(FB_WIDTH * FB_HEIGHT);
	m_gedecode = std::make_unique<ge7_word[]>(GE_UCODE_WORDS);
	for (unsigned pc = 0; pc < GE_UCODE_WORDS; pc++)
		ge_decode(pc);

	save_pointer(NAME(m_shram), SHRAM_WORDS);
	save_pointer(NAME(m_tmem), TMEM_WORDS);
	save_pointer(NAME(m_hqucode), 0x2000);
	save_pointer(NAME(m_ram0), GE_WINDOWS * 256);
	save_pointer(NAME(m_geucode), GE_UCODE_WORDS * 5);
	save_pointer(NAME(m_fb), FB_WIDTH * FB_HEIGHT);
	save_pointer(NAME(m_cid), FB_WIDTH * FB_HEIGHT);
	save_pointer(NAME(m_aux), FB_WIDTH * FB_HEIGHT);
	save_pointer(NAME(m_zb), FB_WIDTH * FB_HEIGHT);
	save_pointer(NAME(m_stencil), FB_WIDTH * FB_HEIGHT);
	save_item(NAME(m_hq));
	save_item(NAME(m_misc));
	save_item(NAME(m_board));
	save_item(NAME(m_monitor));
	save_item(NAME(m_clock_src));
	save_item(NAME(m_synth));
	save_item(NAME(m_cursor_x_offset));
	save_item(NAME(m_cursor_y_offset));
	save_item(NAME(m_hq_running));
	save_item(NAME(m_hq_active));
	save_item(NAME(m_hq_consumed));
	save_item(NAME(m_hq_pending));
	save_item(NAME(m_hq_skipdata));
	save_item(NAME(m_hq_rel));
	save_item(NAME(m_hq_slot_written));
	save_item(NAME(m_hq_vc));
	save_item(NAME(m_hq_attr_run));
	save_item(NAME(m_hq_attr_left));
	save_item(NAME(m_hq_attr_ran));
	save_item(NAME(m_hq_attr_ret));
	save_item(NAME(m_hq_attr_ctl));
	save_item(NAME(m_hq_vlatch));
	save_item(NAME(m_hq_cmdstore));
	save_item(NAME(m_hq_cmdptr));
	save_item(NAME(m_hq_datareg));
	save_item(NAME(m_hq_susp));
	save_item(NAME(m_hq_susp_pc));
	save_item(NAME(m_hq_susp_token));
	save_item(NAME(m_hq_susp_consumed));
	save_item(NAME(m_hq_susp_pending));
	save_item(NAME(m_hq_susp_attr_ran));
	save_item(NAME(m_funnel_hq));
	save_item(NAME(m_hq_ctl));
	save_item(NAME(m_hq_disp));
	save_item(NAME(m_hq_moved));
	save_item(NAME(m_hq_rewind));
	save_item(NAME(m_hq_movedrun));
	save_item(NAME(m_hq_rot));
	save_item(NAME(m_hq_rotbase));
	save_item(NAME(m_hq_wrapped));
	save_item(NAME(m_hq_bcast));
	save_item(NAME(m_hq_lastload));
	save_item(NAME(m_hq_bcast_open));
	save_item(NAME(m_disp_valid));
	save_item(NAME(m_disp_tagged));
	save_item(NAME(m_disp_closed));
	save_item(NAME(m_disp_nclosed));
	save_item(NAME(m_disp_armed));
	save_item(NAME(m_disp_narmed));
	save_item(NAME(m_disp_addr));
	save_item(NAME(m_disp_pending));
	save_item(NAME(m_disp_every));
	save_item(NAME(m_disp_pad));
	save_item(NAME(m_ge_mute));
	save_item(NAME(m_disp_last));
	save_item(NAME(m_disp_fresh));
	save_item(NAME(m_ring_seen));
	save_item(NAME(m_ring_livenext));
	save_item(NAME(m_ring_live));
	save_item(NAME(m_ring_keyed));
	save_item(NAME(m_ring_keya));
	save_item(NAME(m_ring_keyv));
	save_item(NAME(m_ring_snap));
	save_item(NAME(m_pass_in));
	save_item(NAME(m_pass_done));
	save_item(NAME(m_hq_ctx_loaded));
	save_item(NAME(m_pass_wpc));
	save_item(NAME(m_hq_pc));
	save_item(NAME(m_hq_token));
	save_item(NAME(m_hq_ret));
	save_item(NAME(m_hq_sp));
	save_item(NAME(m_hq_ram));
	save_item(NAME(m_re3));
	save_item(NAME(m_re3_wait));
	save_item(NAME(m_re3_cmd));
	save_item(NAME(m_re3_xfer));
	save_item(NAME(m_re3_first));
	save_item(NAME(m_re3_coords));
	save_item(NAME(m_re3_rows));
	save_item(NAME(m_re3_stipple));
	save_item(NAME(m_re3_stip_pos));
	save_item(NAME(m_re3_image));
	save_item(NAME(m_re3_x));
	save_item(NAME(m_re3_byte));
	save_item(NAME(m_re3_y));
	save_item(NAME(m_dma_active));
	save_item(NAME(m_dma_write));
	save_item(NAME(m_dma_span));
	save_item(NAME(m_dma_left));
	save_item(NAME(m_dma_fresh));
	save_item(NAME(m_ls_pos));
	save_item(NAME(m_dma_ppw));
	save_item(NAME(m_dma_phase));
	save_item(NAME(m_dma_mono));
	save_item(NAME(m_dma_source));
	save_item(NAME(m_ctx_base));
	save_item(NAME(m_fifo_conv));
	save_item(NAME(m_fifo_conv_kind));
	save_item(NAME(m_dma_x));
	save_item(NAME(m_dma_y));
	save_item(NAME(m_funnel_count));
	save_item(NAME(m_funnel_addr));
	save_item(NAME(m_funnel_armed));
	save_item(NAME(m_shdma_armed));
	save_item(NAME(m_shdma_in));
	save_item(NAME(m_shdma_addr));
	save_item(NAME(m_shdma_left));
	save_item(NAME(m_ge_stall));
	save_item(NAME(m_ge_susp));
	save_item(NAME(m_seq_busy));
	save_item(NAME(m_seq_tok));
	save_item(NAME(m_seq_words));
	save_item(NAME(m_fifo_irq));
	save_item(NAME(m_fin2_req));
	save_item(NAME(m_fin2_pass));
	save_item(NAME(m_re3_zpix));
	save_item(NAME(m_re3_apix));
	save_item(NAME(m_re3_zval));
	save_item(NAME(m_re3_gl0));
	save_item(NAME(m_re3_gl2));
	save_item(NAME(m_re3_glc));
	save_item(NAME(m_re3_glxa));
	save_item(NAME(m_re3_gl1first));
	save_item(NAME(m_re3_gln0));
	save_item(NAME(m_re3_gln2));
	save_item(NAME(m_gl_saved));
	save_item(NAME(m_gl_svxmajor));
	save_item(NAME(m_gl_sv));
	save_item(NAME(m_re3_gl1));
	save_item(NAME(m_re3_gl1v));
	save_item(NAME(m_re3_glline));
	save_item(NAME(m_re3_host));
	save_item(NAME(m_re3_noblend));
	save_item(NAME(m_re3_src));
	save_item(NAME(m_re3_src_px));
	save_item(NAME(m_re3_src_valid));
	save_item(NAME(m_re3_count_next));
	save_item(NAME(m_funnel_tile));
	save_item(NAME(m_funnel_param));
	save_item(NAME(m_pass_on));
	save_item(NAME(m_pass_pc));
	save_item(NAME(m_pass_order));
	save_item(NAME(m_pass_n));
	save_item(NAME(m_pass_mask.n));
	save_item(NAME(m_pass_mask.v));
	save_item(NAME(m_pass_pend));
	save_item(NAME(m_pass_pend_mask));
	save_item(NAME(m_pass_pend_to.n));
	save_item(NAME(m_pass_pend_to.v));
	save_item(NAME(m_pass_pend_movers.n));
	save_item(NAME(m_pass_pend_movers.v));
	save_item(NAME(m_pass_sec));
	save_item(NAME(m_pass_sec_order.n));
	save_item(NAME(m_pass_sec_order.v));
	save_item(NAME(m_pass_sec_i));
	save_item(NAME(m_pass_sec_body));
	save_item(NAME(m_pass_sec_outer.n));
	save_item(NAME(m_pass_sec_outer.v));
	save_item(NAME(m_pass_steps));
	save_item(NAME(m_pass_drv));
	save_item(NAME(m_pass_head));
	save_item(NAME(m_pass_run));
	save_item(NAME(m_pass_snap));
	save_item(NAME(m_ring_up));
	save_item(NAME(m_ring_none));
	save_item(NAME(m_ring_idle));
	save_item(NAME(m_ring_drives));
	save_item(STRUCT_MEMBER(m_ge, reg));
	save_item(STRUCT_MEMBER(m_ge, ram1));
	save_item(STRUCT_MEMBER(m_ge, ram2));
	save_item(STRUCT_MEMBER(m_ge, base));
	save_item(STRUCT_MEMBER(m_ge, ptr));
	save_item(STRUCT_MEMBER(m_ge, bus));
	save_item(STRUCT_MEMBER(m_ge, prev_bus));
	save_item(STRUCT_MEMBER(m_ge, out));
	save_item(STRUCT_MEMBER(m_ge, mout));
	save_item(STRUCT_MEMBER(m_ge, o));
	save_item(STRUCT_MEMBER(m_ge, o_next));
	save_item(STRUCT_MEMBER(m_ge, o_load));
	save_item(STRUCT_MEMBER(m_ge, gbus));
	save_item(STRUCT_MEMBER(m_ge, sort_mode));
	save_item(STRUCT_MEMBER(m_ge, qsam));
	save_item(STRUCT_MEMBER(m_ge, tsam));
	save_item(STRUCT_MEMBER(m_ge, qsort));
	save_item(STRUCT_MEMBER(m_ge, tsort));
	save_item(STRUCT_MEMBER(m_ge, tsort_restore));
	save_item(STRUCT_MEMBER(m_ge, annul_ret));
	save_item(STRUCT_MEMBER(m_ge, annul));
	save_item(STRUCT_MEMBER(m_ge, entry));
	save_item(STRUCT_MEMBER(m_ge, vswap));
	save_item(STRUCT_MEMBER(m_ge, vbase));
	save_item(STRUCT_MEMBER(m_ge, vbase_op));
	save_item(STRUCT_MEMBER(m_ge, ra0slot));
	save_item(STRUCT_MEMBER(m_ge, mflags));
	save_item(STRUCT_MEMBER(m_ge, cflags));
	save_item(STRUCT_MEMBER(m_ge, sflags));
	save_item(STRUCT_MEMBER(m_ge, cor));
	save_item(STRUCT_MEMBER(m_ge, cand));
	save_item(STRUCT_MEMBER(m_ge, ccv));
	save_item(STRUCT_MEMBER(m_ge, ccn));
	save_item(STRUCT_MEMBER(m_ge, cancel_latch));
	save_item(STRUCT_MEMBER(m_ge, cancel));
	save_item(STRUCT_MEMBER(m_ge, ram0_wa));
	save_item(STRUCT_MEMBER(m_ge, ram0_wv));
	save_item(STRUCT_MEMBER(m_ge, ram0_wreg));
	save_item(STRUCT_MEMBER(m_ge, secoff));
	save_item(STRUCT_MEMBER(m_ge, insec));
	save_item(STRUCT_MEMBER(m_xmap, addr));
	save_item(STRUCT_MEMBER(m_xmap, count));
	save_item(STRUCT_MEMBER(m_xmap, misc));
	save_item(STRUCT_MEMBER(m_xmap, mode));
	save_item(STRUCT_MEMBER(m_xmap, clut));
	save_item(STRUCT_MEMBER(m_dac, addr));
	save_item(STRUCT_MEMBER(m_dac, ctrl));
	save_item(STRUCT_MEMBER(m_dac, ram));
	save_item(STRUCT_MEMBER(m_dac, ovl));
	m_save_words = make_unique_clear<u32[]>(SAVE_WORDS);
	save_pointer(NAME(m_save_words), SAVE_WORDS);
}

/*
 * Pass each word of the state of variable length to a function, which takes
 * it for a save state or sets it from one: every list's length, then its
 * entries.
 */
template <typename T> void sgi_gr2_device::sync_lists(T &&word)
{
	auto const value = [&word](auto &v)
	{
		u32 w = u32(v);
		word(w);
		v = std::remove_reference_t<decltype(v)>(w);
	};
	auto const list = [&word](auto &l, auto &&entry)
	{
		u32 n = l.size();
		word(n);
		l.resize(n);
		for (u32 i = 0; i < n; i++)
			entry(i);
	};
	auto const flags = [&word, &list](std::vector<bool> &l)
	{
		list(l, [&word, &l](u32 i) { u32 w = l[i]; word(w); l[i] = w != 0; });
	};
	auto const set = [&value](ge_set &s)
	{
		value(s.n);
		for (u8 &v : s.v)
			value(v);
	};

	list(m_fifo, [&](u32 i) { value(m_fifo[i].first); value(m_fifo[i].second); });
	list(m_seq_leave, [&](u32 i)
	{
		attotime &t = m_seq_leave[i];
		u32 sec = u32(t.seconds()), high = u32(t.attoseconds() >> 32), low = u32(t.attoseconds());
		word(sec);
		word(high);
		word(low);
		t = attotime(s32(sec), attoseconds_t(u64(high) << 32 | low));
	});
	list(m_pass_frames, [&](u32 i) { set(m_pass_frames[i]); });
	list(m_pass_joins, [&](u32 i)
	{
		value(m_pass_joins[i].pc);
		set(m_pass_joins[i].wait);
		value(m_pass_joins[i].depth);
	});
	for (ge7_state &g : m_ge)
	{
		for (ge7_state::stage &s : g.pipe)
		{
			value(s.flags);
			value(s.slot);
			value(s.pass);
			value(s.ra0op);
		}
		flags(g.tsort_stack);
		list(g.ptr_stack, [&](u32 i) { value(g.ptr_stack[i]); });
		list(g.stack, [&](u32 i) { value(g.stack[i]); });
		list(g.deferred, [&](u32 i)
		{
			value(std::get<0>(g.deferred[i]));
			value(std::get<1>(g.deferred[i]));
			value(std::get<2>(g.deferred[i]));
		});
		list(g.re3buf, [&](u32 i) { value(g.re3buf[i].first); value(g.re3buf[i].second); });
	}
}

void sgi_gr2_device::device_pre_save()
{
	u32 n = 0;
	sync_lists([this, &n](u32 &w)
	{
		if (n < SAVE_WORDS)
			m_save_words[n] = w;
		n++;
	});
	if (n > SAVE_WORDS)
	{
		logerror("save state: %u words of FIFO and pass state don't fit, left out\n", n);
		std::fill_n(m_save_words.get(), SAVE_WORDS, 0);
	}
}

void sgi_gr2_device::device_post_load()
{
	u32 n = 0;
	sync_lists([this, &n](u32 &w) { w = (n < SAVE_WORDS) ? m_save_words[n] : 0; n++; });
	m_colour_changed = true;
	m_damage.reset();
	for (unsigned pc = 0; pc < GE_UCODE_WORDS; pc++)
		ge_decode(pc);
}

void sgi_gr2_device::device_reset()
{
	m_monitor = BIT(m_config->read(), 3);
	m_cursor_y_offset = 35;
	m_clock_src = 1;
	std::fill(std::begin(m_synth), std::end(m_synth), 0);

	std::fill_n(m_hq, std::size(m_hq), 0);
	std::fill_n(m_misc, std::size(m_misc), 0);
	m_fifo.clear();
	m_seq_busy = attotime::zero;
	m_seq_tok = attotime::zero;
	m_seq_leave.clear();
	m_seq_words = 0;
	m_seq_timer->adjust(attotime::never);
	m_fifo_irq = false;
	m_fifo_cb(0);
	m_fin2_req = m_fin2_pass = false;

	// HQ2 revision in VERSION bits 31:23
	m_hq[HQ_VERSION] = 0;
	m_hq[HQ_MYSTERY] = 0xdeadbeef;

	m_shlog_count = 0;
	m_colour_changed = true;

	m_hq_running = false;
	m_hq_active = false;
	m_hq_consumed = false;
	m_hq_pending = false;
	m_hq_skipdata = false;
	m_hq_rel = 0;
	m_hq_slot_written = false;
	m_hq_vc = 0;
	m_hq_vlatch = 0;
	m_hq_attr_run = false;
	m_hq_attr_ran = false;
	m_hq_attr_left = 0;
	m_hq_ctl = 0;
	m_hq_disp = 0;
	m_hq_moved = false;
	m_hq_rewind = false;
	m_hq_movedrun = false;
	m_hq_rot = 0;
	m_hq_rotbase = 0;
	m_hq_wrapped = true;
	m_hq_bcast = false;
	m_hq_lastload = 0;
	m_hq_bcast_open = false;
	m_ge_mute = 0;
	m_hq_ctx_loaded = false;
	m_disp_valid = m_disp_tagged = m_disp_pad = 0;
	m_disp_nclosed = m_disp_narmed = 0;
	m_disp_addr = -1;
	m_disp_pending = m_disp_every = false;
	m_disp_last = m_disp_fresh = -1;
	m_ring_seen = m_ring_livenext = m_ring_live = 0;
	m_ring_keyed = false;
	m_ring_keya = 0;
	m_ring_keyv = 0;
	m_ring_snap = 0;
	m_hq_pc = 0;
	m_hq_token = 0;
	std::fill(std::begin(m_hq_ret), std::end(m_hq_ret), 0);
	m_hq_sp = 0;
	std::fill(std::begin(m_hq_ram), std::end(m_hq_ram), 0);

	for (ge7_state &g : m_ge)
	{
		g = ge7_state{};
		g.base = g.ptr = 0xff;
	}

	std::fill(std::begin(m_re3), std::end(m_re3), 0);
	// the screen masks start at the whole screen (the PROM's INIT values)
	m_re3[RE3_SCRMASK_X] = 1279 << 11;
	m_re3[RE3_SCRMASK_Y] = 1023 << 10;
	m_re3_wait = false;
	m_re3_cmd = 0;
	m_re3_xfer = false;
	m_re3_first = false;
	m_re3_coords = 0;
	m_re3_rows = 0;
	std::fill(std::begin(m_re3_stipple), std::end(m_re3_stipple), ~u32(0));
	m_re3_stip_pos = 0;
	m_re3_image = false;
	m_re3_x = 0;
	m_re3_byte = 0;
	m_re3_y = 0;
	m_dma_active = false;
	m_dma_write = false;
	m_dma_span = false;
	m_dma_left = false;
	m_dma_ppw = 1;
	m_dma_phase = 0;
	m_dma_mono = false;
	m_dma_source = 0;
	m_ctx_base = CTX_WINDOW;
	m_fifo_conv = m_fifo_conv_kind = 0;
	m_dma_x = m_dma_y = 0;
	m_funnel_count = 0;
	m_funnel_addr = 0;
	m_shdma_armed = m_shdma_in = false;
	m_shdma_addr = m_shdma_left = 0;
	m_ge_stall = m_ge_susp = false;
	m_pass_on = false;
	m_pass_drv = -1;
	m_pass_head = -1;
	m_pass_run = 0;
	m_funnel_armed = -1;
	m_funnel_hq = -1;

	for (xmap5_state &x : m_xmap)
	{
		x.addr = 0;
		x.count = 0;
		std::fill(std::begin(x.misc), std::end(x.misc), 0);
		std::fill(std::begin(x.mode), std::end(x.mode), 0);
	}
	for (bt457_state &d : m_dac)
	{
		d.addr = 0;
		std::fill(std::begin(d.ctrl), std::end(d.ctrl), 0);
	}
}

void sgi_gr2_device::map(address_map &map)
{
	map(0x00000, 0x1ffff).rw(FUNC(sgi_gr2_device::shram_r), FUNC(sgi_gr2_device::shram_w));
	map(0x40000, 0x5ffff).rw(FUNC(sgi_gr2_device::fifo_r), FUNC(sgi_gr2_device::fifo_w));
	map(0x60000, 0x67fff).rw(FUNC(sgi_gr2_device::hqucode_r), FUNC(sgi_gr2_device::hqucode_w));
	map(0x68000, 0x69fff).rw(FUNC(sgi_gr2_device::ge_r), FUNC(sgi_gr2_device::ge_w));
	map(0x6a000, 0x6a11f).rw(FUNC(sgi_gr2_device::hq_r), FUNC(sgi_gr2_device::hq_w));
	map(0x6a120, 0x6bfff).lrw32(
		NAME([this](offs_t offset) { if (!machine().side_effects_disabled()) LOGMASKED(LOG_UNKNOWN, "read 0x%05x (%s)\n", 0x6a120 + offset * 4, log_context()); return u32(0); }),
		NAME([this](offs_t offset, u32 data) { LOGMASKED(LOG_UNKNOWN, "write 0x%05x 0x%08x (%s)\n", 0x6a120 + offset * 4, data, log_context()); }));
	// (later entries take precedence over the logged stubs)
	// finish flag 3 takes bit 0 of the word: programs clear it with 0, and a
	// context switch puts back the flag the incoming context had
	map(0x6b000, 0x6b003).lw32(NAME([this](u32 data) { m_hq[HQ_VERSION] = (m_hq[HQ_VERSION] & ~STATUS_FIN3) | (data & STATUS_FIN3); }));
	map(0x6c000, 0x6c7ff).rw(FUNC(sgi_gr2_device::misc_r), FUNC(sgi_gr2_device::misc_w));
	map(0x6c000, 0x6c00f).rw(FUNC(sgi_gr2_device::bdvers_r), FUNC(sgi_gr2_device::bdvers_w));
	// byte registers, one per word, in the word's first byte (bits 31-24
	// on this big-endian bus); the command, xmap mode and SRAM ports (+0,
	// +4, +8) also take 16 bits in bits 31-16, two bytes in sequence (the
	// firmware loads 16-bit register pairs and SRAM words this way)
	map(0x6c040, 0x6c05b).lrw32(
		NAME([this](offs_t offset, u32 mem_mask)
		{
			if (offset <= 2 && ACCESSING_BITS_16_23)
			{
				u32 const hi = m_vc1->read(offset);
				return (hi << 24) | (u32(m_vc1->read(offset)) << 16);
			}
			return u32(m_vc1->read(offset)) << 24;
		}),
		NAME([this](offs_t offset, u32 data, u32 mem_mask)
		{
			LOGMASKED(LOG_VC1, "vc1_w %u [0x%02x%02x] 0x%08x & 0x%08x (%s)\n", offset, m_vc1->read(5), m_vc1->read(4), data, mem_mask, log_context());
			if (ACCESSING_BITS_24_31)
				m_vc1->write(offset, u8(data >> 24));
			if (offset <= 2 && ACCESSING_BITS_16_23)
				m_vc1->write(offset, u8(data >> 16));
		}));
	map(0x6c0a0, 0x6c0ff).rw(FUNC(sgi_gr2_device::dac_r), FUNC(sgi_gr2_device::dac_w));
	map(0x6c100, 0x6c1bf).rw(FUNC(sgi_gr2_device::xmap_r), FUNC(sgi_gr2_device::xmap_w));
}

// the displayed buffer's value of a pixel in an XMAP5 mode
u32 sgi_gr2_device::xmap_value(u32 mode, u32 p)
{
	unsigned const pix_mode = BIT(mode, 24, 3);
	switch (pix_mode)
	{
	case 0: case 1: return BIT(p, (pix_mode & 1) * 4, 4);
	case 2: case 3: return BIT(p, (pix_mode & 1) * 8, 8);
	case 4: case 5: return BIT(p, (pix_mode & 1) * 12, 12);
	case 6: return p & 0xffff;
	default: return p & 0xffffff;
	}
}

/*
 * Display. The VC1's display-ID tables give each pixel of a scan line its
 * window ID (runs of IDs from a start x); the XMAP5 mode register of that ID
 * says how to show the pixel: its mode (4-, 8-, 12-bit buffer 0 or 1, 16-
 * or 24-bit), colour index through colour-map page PIX_PG (256 entries a
 * page) or RGB, then the DACs' gamma tables. Without display-ID tables the
 * whole screen uses ID 0.
 */
rgb_t sgi_gr2_device::xmap_pixel(u32 mode, u32 p, rgb_t const *ci) const
{
	unsigned const pix_mode = BIT(mode, 24, 3);
	unsigned const pd_mode = BIT(mode, 16, 2);
	unsigned const page = BIT(mode, 27, 5) << 8;
	unsigned r, g, b;

	switch (pix_mode)
	{
	case 0: case 1: // 4-bit, buffer 0 low nibble, buffer 1 high
		p = BIT(p, (pix_mode & 1) * 4, 4);
		if (pd_mode == 1) // red 0x8, green 0x6, blue 0x1 (the X server's 4-bit TrueColor visual)
			return rgb_t(m_dac[0].ram[BIT(p, 3, 1) * 0xff], m_dac[1].ram[BIT(p, 1, 2) * 0x55], m_dac[2].ram[BIT(p, 0, 1) * 0xff]);
		break;
	case 2: case 3: // 8-bit
		p = BIT(p, (pix_mode & 1) * 8, 8);
		if (pd_mode == 1)
		{
			// red 0xe0, green 0x07, blue 0x18 (the X server's 8-bit
			// TrueColor visual)
			r = BIT(p, 5, 3); g = BIT(p, 0, 3); b = BIT(p, 3, 2);
			return rgb_t(m_dac[0].ram[(r << 5) | (r << 2) | (r >> 1)], m_dac[1].ram[(g << 5) | (g << 2) | (g >> 1)], m_dac[2].ram[b * 0x55]);
		}
		break;
	case 4: case 5: // 12-bit
		p = BIT(p, (pix_mode & 1) * 12, 12);
		if (pd_mode == 1)
			return rgb_t(m_dac[0].ram[BIT(p, 4, 4) * 0x11], m_dac[1].ram[BIT(p, 0, 4) * 0x11], m_dac[2].ram[BIT(p, 8, 4) * 0x11]);
		break;
	case 6: // 16-bit
		p &= 0xffff;
		break;
	case 7: // 24-bit
		if (pd_mode == 1)
			return rgb_t(m_dac[0].ram[BIT(p, 0, 8)], m_dac[1].ram[BIT(p, 8, 8)], m_dac[2].ram[BIT(p, 16, 8)]);
		p &= 0xffffff;
		break;
	}
	if (pd_mode == 3)
		return rgb_t(m_dac[0].ram[m_xmap[0].misc[0]], m_dac[1].ram[m_xmap[0].misc[1]], m_dac[2].ram[m_xmap[0].misc[2]]);
	return ci[(page + p) & 0x1fff];
}

/*
 * Only what may have changed is composed (render_damage): a write that
 * changes a pixel of the colour or aux planes marks it; a change to the
 * colour map, the DACs, or anything the VC1 shows other than the cursor
 * marks everything; a change to a display ID's mode (a double buffered
 * window's buffer swap) marks the area that showed that ID when last
 * composed; and a change to the cursor marks the area it covers now and
 * the one it covered before.
 */
#ifdef MAME_SGI_RENDER_DIRTY_RECTS
u32 sgi_gr2_device::screen_update(screen_device &screen, bitmap_rgb32 &bitmap, rectangle const &cliprect, render_dirty_rects &dirty)
#else
u32 sgi_gr2_device::screen_update(screen_device &screen, bitmap_rgb32 &bitmap, rectangle const &cliprect)
#endif
{
	xmap5_state const &x = m_xmap[0];
	rectangle const &visible = screen.visible_area();
	// frame buffer rows count up from the bottom of the screen; a video
	// format with fewer lines shows the bottom of the frame buffer (the
	// kernel maps the cursor so: NTSC shows the lower left 640x485)
	int const top = visible.max_y;
	auto const flip = [top] (rectangle const &r) { return rectangle(r.min_x, r.max_x, top - r.max_y, top - r.min_y); };
	auto const grow = [] (rectangle &r, rectangle const &a)
	{
		if (r.empty())
			r = a;
		else if (!a.empty())
			r |= a;
	};

	// changes that affect the whole display
	if (m_colour_changed)
	{
		// the colour map through the DACs
		for (unsigned i = 0; i < 0x2000; i++)
		{
			u8 const *e = x.clut[i];
			m_ci_pens[i] = rgb_t(m_dac[0].ram[e[0]], m_dac[1].ram[e[1]], m_dac[2].ram[e[2]]);
		}
		m_colour_changed = false;
		m_damage.mark_all();
	}
	if (m_vc1->generation() != m_vc1_generation || visible != m_compose_visible)
	{
		m_vc1_generation = m_vc1->generation();
		m_compose_visible = visible;
		m_damage.mark_all();
	}

	// every 300 frames: the planes in use and the display-ID runs of every
	// 64th line, with each run's mode
	if ((VERBOSE & LOG_XMAP) && !(screen.frame_number() % 300) && cliprect.min_y == 0)
	{
		u32 any = 0;
		for (unsigned i = 0; i < FB_WIDTH * FB_HEIGHT; i++)
			any |= m_fb[i];
		LOGMASKED(LOG_XMAP, "frame %u: planes 0x%08x, vc1 sysctl 0x%02x did_ep 0x%04x cursor ep 0x%04x at %u,%u mode 0x%04x\n",
			unsigned(screen.frame_number()), any, m_vc1->sysctl(), m_vc1->did_ep(),
			m_vc1->cursor_ep(), m_vc1->cursor_x(), m_vc1->cursor_y(), m_vc1->cursor_mode());
		for (unsigned line = 0; line < FB_HEIGHT; line += 64)
		{
			u16 rx[16];
			u8 rmode[16], rid[16];
			unsigned const n = m_vc1->line_runs(line, rx, rmode, 16, rid);
			std::string s;
			for (unsigned r = 0; r < n; r++)
				s += util::string_format(" %u:%u(0x%08x)", rx[r], rid[r], x.mode[rid[r]]);
			LOGMASKED(LOG_XMAP, "did line %u:%s\n", line, s);
		}
	}

	// which of the screen's two bitmaps this is
	unsigned const slot = m_damage.slot(&bitmap);

	// the VC1 cursor: 32x32, two planes of 4 bytes a row (most significant
	// bit leftmost) at CUR_EP and CUR_EP + 0x80; the planes form an index
	// (0 transparent) into the colour map at the XMAP5 page register x 512
	int const cx = int(m_vc1->cursor_x()) - m_cursor_x_offset;
	int const cy = int(m_vc1->cursor_y()) - m_cursor_y_offset;
	rectangle cursor(0, -1, 0, -1);
	if (m_vc1->cursor_enabled())
		cursor = rectangle(cx, cx + 31, cy, cy + 31) & visible;
	if (cursor != m_compose_cursor || m_vc1->cursor_generation() != m_cursor_generation)
	{
		if (!m_compose_cursor.empty())
			m_damage.mark(flip(m_compose_cursor));
		if (!cursor.empty())
			m_damage.mark(flip(cursor));
		m_compose_cursor = cursor;
		m_cursor_generation = m_vc1->cursor_generation();
	}

	// display IDs whose mode changed have their area composed again
	u32 changed = 0;
	for (unsigned id = 0; id < 32; id++)
		if (x.mode[id] != m_did_mode[id])
		{
			m_did_mode[id] = x.mode[id];
			changed |= 1U << id;
			m_damage.mark(m_did_area[id]);
		}

	// the area of each display ID among the pixels composed now, in frame
	// buffer coordinates
	rectangle seen[32];
	for (rectangle &r : seen)
		r.set(0, -1, 0, -1);

	bool const did = m_vc1->sysctl() & 0x08;
	// a span of a line of the display, without the cursor
	auto const compose_span = [&] (u32 *const dst, int const y, int const span_x0, int const span_x1)
	{
		u32 const *src = &m_fb[(top - y) * FB_WIDTH];
		u8 const *aux = &m_aux[(top - y) * FB_WIDTH];

		u16 rx[MAX_RUNS + 1];
		u8 rmode[MAX_RUNS + 1], rid[MAX_RUNS + 1];
		unsigned runs = did ? m_vc1->line_runs(y, rx, rmode, MAX_RUNS, rid) : 0;
		if (!runs || rx[0] > visible.min_x)
		{
			// ID 0 before the first run
			std::copy_backward(rx, rx + runs, rx + runs + 1);
			std::copy_backward(rid, rid + runs, rid + runs + 1);
			rx[0] = 0;
			rid[0] = 0;
			runs = std::min<unsigned>(runs + 1, MAX_RUNS);
		}
		rx[runs] = visible.max_x + 1;

		for (unsigned r = 0; r < runs; r++)
		{
			int const x0 = std::max<int>(rx[r], span_x0);
			int const x1 = std::min<int>(rx[r + 1] - 1, span_x1);
			if (x0 > x1)
				continue;
			grow(seen[rid[r]], rectangle(x0, x1, top - y, top - y));
			u32 const mode = x.mode[rid[r]];
			if ((mode & 0x07010000) == 0x02000000)
			{
				// 8-bit colour index (also multimap), buffer 0
				rgb_t const *const page = &m_ci_pens[BIT(mode, 27, 5) << 8];
				for (int px = x0; px <= x1; px++)
					dst[px] = page[src[px] & 0xff];
			}
			else
				for (int px = x0; px <= x1; px++)
					dst[px] = xmap_pixel(mode, src[px], m_ci_pens);
			// the aux planes over them: where the planes the window's mode
			// enables (OLAYEN) are non-zero, colour-map entry 0x1c00 + 16 x
			// AUX_PG + the aux value (overlay in bits 3-2, pop-up in 1-0; X
			// fills the pop-up values for every overlay value, so pop-ups
			// are on top)
			// with ULAYEN (mode bit 8) the aux planes OLAYEN leaves out are an
			// underlay through the same colour-map entries, shown where the
			// displayed buffer's pixel is zero (IRIS GL underlay(): flight's
			// instrument scales in planes 3-2, OLAYEN 0x3)
			u8 const en = BIT(mode, 20, 4);
			u8 const ul = BIT(mode, 8) ? (~en & 0xf) : 0;
			if (en | ul)
			{
				rgb_t const *const pens = &m_ci_pens[0x1c00 | (BIT(mode, 9, 5) << 4)];
				for (int px = x0; px <= x1; px++)
				{
					if (u8 const a = aux[px] & en)
						dst[px] = pens[a];
					else if (u8 const u = aux[px] & ul; u && !xmap_value(mode, src[px]))
						dst[px] = pens[u];
				}
			}
		}
	};

	// the cursor, over the pixels of a line from x0 to x1
	u16 const ep = m_vc1->cursor_ep();
	rgb_t const *const cursor_pens = &m_ci_pens[(x.misc[3] << 9) & 0x1fff];
	auto const cursor_span = [&] (u32 *const dst, int const y, int const x0, int const x1)
	{
		if (cursor.empty() || y < cursor.min_y || y > cursor.max_y)
			return;
		int const row = y - cy;
		u32 const p0 = u32(m_vc1->ram16(ep + row * 4)) << 16 | m_vc1->ram16(ep + row * 4 + 2);
		u32 const p1 = u32(m_vc1->ram16(ep + 0x80 + row * 4)) << 16 | m_vc1->ram16(ep + 0x80 + row * 4 + 2);
		if (!(p0 | p1))
			return;
		for (int col = 0; col < 32; col++)
		{
			int const px = cx + col;
			unsigned const index = BIT(p1, 31 - col) << 1 | BIT(p0, 31 - col);
			if (index && px >= x0 && px <= x1)
				dst[px] = cursor_pens[index];
		}
	};

	std::vector<rectangle> &area = m_damage_area;
	int const count = m_damage.take(slot, flip(visible), area);
#if MAME_SGI_RENDER_DAMAGE_VERIFY
	// compose the whole display again and compare (what was seen is kept)
	auto const verify = [&] ()
	{
		rectangle saved[32];
		std::copy(std::begin(seen), std::end(seen), saved);
		for (int i = 0; i < count; i++)
			m_verify.pixels += u64(area[i].width()) * area[i].height();
		for (int y = visible.min_y; y <= visible.max_y; y++)
		{
			compose_span(m_verify.row.data(), y, visible.min_x, visible.max_x);
			cursor_span(m_verify.row.data(), y, visible.min_x, visible.max_x);
			u32 const *const have = &bitmap.pix(y);
			for (int px = visible.min_x; px <= visible.max_x; px++)
				if (m_verify.row[px] != have[px])
					m_verify.diffs++;
		}
		std::copy(std::begin(saved), std::end(saved), seen);
		m_verify.report("gr2");
	};
	if (!count)
		verify();
#endif
	if (!count)
		return UPDATE_HAS_NOT_CHANGED;

	for (int i = 0; i < count; i++)
	{
		rectangle const r = flip(area[i]);
		for (int y = r.min_y; y <= r.max_y; y++)
		{
			u32 *const dst = &bitmap.pix(y);
			compose_span(dst, y, r.min_x, r.max_x);
			cursor_span(dst, y, r.min_x, r.max_x);
		}
#ifdef MAME_SGI_RENDER_DIRTY_RECTS
		dirty.add(r);
#endif
	}

	// a display ID's area grows with the pixels composed; after a change of
	// its mode the whole area was composed, so what was seen is all of it
	for (unsigned id = 0; id < 32; id++)
		if (BIT(changed, id))
			m_did_area[id] = seen[id];
		else
			grow(m_did_area[id], seen[id]);

#if MAME_SGI_RENDER_DAMAGE_VERIFY
	verify();
#endif
	return 0;
}

/*
 * Host shared-RAM access. With LOG_SHRAM, every write and every changed
 * read is logged (a poll that reads the same word repeatedly is logged once
 * with its count), so command/flag/result exchanges show up in the log.
 */
void sgi_gr2_device::shram_log_flush()
{
	if (m_shlog_count)
		LOGMASKED(LOG_SHRAM, "sh_r [0x%04x] 0x%08x x%u %s\n", m_shlog_offset, m_shlog_data, m_shlog_count, m_shlog_context);
	m_shlog_count = 0;
}

u32 sgi_gr2_device::shram_r(offs_t offset)
{
	u32 const data = m_shram[offset];

	if ((VERBOSE & LOG_SHRAM) && machine().allow_logging() && !machine().side_effects_disabled())
	{
		std::string const context = log_context();
		if (m_shlog_count && (offset != m_shlog_offset || data != m_shlog_data || context != m_shlog_context))
			shram_log_flush();
		if (!m_shlog_count)
		{
			m_shlog_offset = offset;
			m_shlog_data = data;
			m_shlog_context = context;
		}
		m_shlog_count++;
	}

	return data;
}

void sgi_gr2_device::shram_w(offs_t offset, u32 data, u32 mem_mask)
{
	if (VERBOSE & LOG_SHRAM)
	{
		shram_log_flush();
		LOGMASKED(LOG_SHRAM, "sh_w [0x%04x] 0x%08x %s\n", offset, data, log_context());
	}

	COMBINE_DATA(&m_shram[offset]);
}

u32 sgi_gr2_device::fifo_r(offs_t offset)
{
	if (!machine().side_effects_disabled())
		LOGMASKED(LOG_FIFO, "fifo_r token 0x%03x (%s)\n", offset, log_context());

	return 0;
}

void sgi_gr2_device::fifo_w(offs_t offset, u32 data)
{
	if (VERBOSE & LOG_SHRAM)
		shram_log_flush();
	LOGMASKED(LOG_FIFO, "fifo token 0x%03x data 0x%08x (%s)\n", offset, data, log_context());

	fifo_convert(u16(offset), data);
	hq_run();
}

/*
 * The FIFO's input conversions, from the token's high bits: bit 14 int to
 * float, bits 13-11 the element kind, counted per element (the words of
 * one vertex or colour carry the same bits):
 *   1 V3 x y z, w = 1.0 added       2 V2 x y, z = 0 and w = 1.0 added
 *   3 C3 r g b, alpha 255/256 added 4 C4 r g b a
 *   5 CP one packed word, r g b a from bits 7-0 up
 *   6 C1 a colour index
 * Colours are normalised: integers (and packed bytes) / 256, clamped to
 * 255/256; C1 integers or floats / 4096, clamped to 4095/4096; float
 * C3/C4 components are only clamped. Vertex integers become floats.
 */
void sgi_gr2_device::fifo_convert(u16 token, u32 data)
{
	unsigned const kind = BIT(token, 11, 3);
	bool const itof = BIT(token, 14);
	if (!kind && BIT(token, 10))
	{
		// LOADV: the token names the routine for the vertices marked USEV
		// (its data word is not queued and it runs nothing itself; IRIS GL
		// points send 0x123 and then USEV vertices to 0x063, which has no
		// routine); queued as a marker, so the HQ's vertex latch changes in
		// FIFO order, between the routines it runs
		m_fifo.emplace_back(FIFO_LATCH | (token & 0x1ff), 0);
		return;
	}
	if (!kind)
	{
		// a word without a conversion leaves the element count alone (the
		// kernel's swap tokens can come between a vertex's words)
		if (itof)
			data = f2u(float(s32(data)));
		m_fifo.emplace_back(token, data);
		return;
	}
	if (kind != m_fifo_conv_kind)
	{
		m_fifo_conv_kind = kind;
		m_fifo_conv = 0;
	}

	auto colour = [itof] (u32 v, float scale, float max) -> u32
	{
		float f = itof ? float(s32(v)) / scale : u2f(v);
		if (f > max)
			f = max;
		return f2u(f);
	};
	float const near_one = 255.0f / 256.0f;

	switch (kind)
	{
	case 1: case 2: // vertices
		m_fifo.emplace_back(token, itof ? f2u(float(s32(data))) : data);
		if (++m_fifo_conv == ((kind == 1) ? 3 : 2))
		{
			if (kind == 2)
				m_fifo.emplace_back(token, 0);
			m_fifo.emplace_back(token, f2u(1.0f));
			m_fifo_conv = 0;
		}
		break;
	case 3: case 4: // colours
		m_fifo.emplace_back(token, colour(data, 256.0f, near_one));
		if (++m_fifo_conv == ((kind == 3) ? 3 : 4))
		{
			if (kind == 3)
				m_fifo.emplace_back(token, f2u(near_one));
			m_fifo_conv = 0;
		}
		break;
	case 5: // packed colour
		for (unsigned i = 0; i < 4; i++)
			m_fifo.emplace_back(token, f2u(float(BIT(data, 8 * i, 8)) / 256.0f));
		m_fifo_conv = 0;
		break;
	case 6: // colour index
		{
			float f = itof ? float(s32(data)) : u2f(data);
			f /= 4096.0f;
			if (f > 4095.0f / 4096.0f)
				f = 4095.0f / 4096.0f;
			m_fifo.emplace_back(token, f2u(f));
			m_fifo_conv = 0;
		}
		break;
	default:
		LOGMASKED(LOG_UNKNOWN, "fifo conversion %u (token 0x%04x)\n", kind, token);
		m_fifo.emplace_back(token, data);
		break;
	}
}

u32 sgi_gr2_device::hqucode_r(offs_t offset)
{
	return m_hqucode[offset];
}

void sgi_gr2_device::hqucode_w(offs_t offset, u32 data, u32 mem_mask)
{
	COMBINE_DATA(&m_hqucode[offset]);
	m_hqucode[offset] &= 0x00ffffffU;

	LOGMASKED(LOG_UCODE, "hqucode[0x%04x] = 0x%06x\n", offset, m_hqucode[offset]);
}

/*
 * GE7 windows: each answers only when that GE is installed (reads of an
 * empty window return 0, so the PROM's write-read check finds no GE there).
 */
u32 sgi_gr2_device::ge_r(offs_t offset)
{
	unsigned const ge = offset >> 8;
	unsigned const index = offset & 0xff;

	if (ge >= ges())
		return 0;

	if (ge == 0 && index == RAM0_REVISION)
		return 1U << 5; // GE7 revision B

	return m_ram0[ge * 256 + index];
}

void sgi_gr2_device::ge_w(offs_t offset, u32 data, u32 mem_mask)
{
	unsigned const ge = offset >> 8;
	unsigned const index = offset & 0xff;

	if (ge >= ges())
	{
		LOGMASKED(LOG_GE, "write to absent ge%u ram0[0x%02x] 0x%08x\n", ge, index, data);
		return;
	}

	COMBINE_DATA(&m_ram0[ge * 256 + index]);
}

u32 sgi_gr2_device::hq_r(offs_t offset)
{
	u32 data = m_hq[offset];

	switch (offset)
	{
	case HQ_VERSION:
		// the FIFO count and low-water flag
		{
			unsigned const n = fifo_count();
			data = (data & ~0x3fc0U) | (n << 6) | ((n < (m_hq[HQ_FIFO_EMPTY] & 0x7f)) ? 0x2000 : 0);
		}
		break;

	case HQ_GE7_LOAD_UCODE:
		// the word at GEPC: its sequencer part, and its datapath part back
		// in GE 0's RAM0 0xf8-0xfb
		{
			unsigned const pc = m_hq[HQ_GEPC] & (GE_UCODE_WORDS - 1);
			if (!machine().side_effects_disabled())
				for (unsigned i = 0; i < 4; i++)
					m_ram0[RAM0_UCODE + i] = m_geucode[pc * 5 + i];
			data = m_geucode[pc * 5 + 4];
		}
		break;

	case HQ_HQ_GEPC:
		// not readable (a hardware bug, per the diagnostics)
		break;

	case HQ_GEDMA:
		// DMA from the frame buffer
		if (!machine().side_effects_disabled() && m_shdma_left && !m_shdma_in)
		{
			// a shared-RAM transfer to the host: a GE waiting on it goes on
			// with the last word, as for one from the host
			data = ge_mem(m_shdma_addr++ & 0xffff);
			if (!--m_shdma_left && m_ge_susp)
				ge_resume();
			return data;
		}
		if (!machine().side_effects_disabled() && m_dma_active && !m_dma_write)
			return re3_dma_word(0);
		break;

	default:
		break;
	}

	if (!machine().side_effects_disabled() && offset != HQ_MYSTERY && offset != HQ_GE7_LOAD_UCODE && offset != HQ_VERSION && offset != HQ_GEDMA)
		LOGMASKED(LOG_HQ, "hq_r %s 0x%08x (%s)\n", offset < std::size(hq_name) && hq_name[offset] ? hq_name[offset] : "?", data, log_context());

	return data;
}

void sgi_gr2_device::hq_w(offs_t offset, u32 data, u32 mem_mask)
{
	switch (offset)
	{
	case HQ_VERSION:
	case HQ_MYSTERY:
		LOGMASKED(LOG_HQ, "hq_w read-only %s 0x%08x\n", hq_name[offset], data);
		return;

	case HQ_GE7_LOAD_UCODE:
		// store the GE7 microcode word at GEPC
		{
			unsigned const pc = m_hq[HQ_GEPC] & (GE_UCODE_WORDS - 1);
			for (unsigned i = 0; i < 4; i++)
				m_geucode[pc * 5 + i] = m_ram0[RAM0_UCODE + i];
			m_geucode[pc * 5 + 3] &= 0x7fU;
			m_geucode[pc * 5 + 4] = data & 0x3ffffffU;
			ge_decode(pc);
			if (VERBOSE & (LOG_UNKNOWN | LOG_UNKLIST))
			{
				// a reloaded word is reported again when it runs; the words
				// loaded since the last dispatch are listed then
				if (m_ge_unk_seen.size() < GE_UCODE_WORDS)
				{
					m_ge_unk_seen.resize(GE_UCODE_WORDS, false);
					m_ge_unk_new.resize(GE_UCODE_WORDS, false);
				}
				m_ge_unk_seen[pc] = false;
				if (VERBOSE & LOG_UNKLIST)
				{
					m_ge_unk_new[pc] = true;
					m_ge_unk_pending = true;
				}
			}
			LOGMASKED(LOG_UCODE, "geucode[0x%04x] = %02x %08x %08x %08x / %07x\n", pc,
				m_geucode[pc * 5 + 3], m_geucode[pc * 5 + 2], m_geucode[pc * 5 + 1], m_geucode[pc * 5 + 0], m_geucode[pc * 5 + 4]);
		}
		return;

	case HQ_FIN1:
		m_hq[HQ_VERSION] &= ~STATUS_FIN1;
		break;

	case HQ_FIN2:
		m_hq[HQ_VERSION] &= ~STATUS_FIN2;
		break;

	case HQ_GEDMA:
		// DMA to the frame buffer
		// a host-to-shared-RAM transfer: a GE waiting on it goes on
		// with the last word
		if (m_shdma_left && m_shdma_in)
		{
			ge_mem(m_shdma_addr++ & 0xffff) = data;
			if (!--m_shdma_left && m_ge_susp)
				ge_resume();
			return;
		}
		if (m_dma_active && m_dma_write)
		{
			re3_dma_word(data);
			return;
		}
		break;

	case HQ_UNSTALL:
		m_hq_skipdata = false;
		LOGMASKED(LOG_HQ, "unstall (%u tokens queued) (%s)\n", unsigned(m_fifo.size()), log_context());
		m_hq_running = true;
		break;

	default:
		break;
	}

	COMBINE_DATA(&m_hq[offset]);

	if (offset != HQ_GEPC)
		LOGMASKED(LOG_HQ, "hq_w %s 0x%08x (%s)\n", offset < std::size(hq_name) && hq_name[offset] ? hq_name[offset] : "?", data, log_context());

	if (offset == HQ_UNSTALL)
		hq_run();
	else if (offset == HQ_FIFO_FULL)
		fifo_irq_update();
}

/*
 * Board straps RD0-RD3, in the layout of boards before revision 4, the
 * only one the IRIS Indigo's PROM decodes (later software takes both):
 *   RD0  bits 3-0 the board revision (inverted); bit 4 clear for GR2
 *   RD1  bits 3-2 11 without the Z buffer; bit 0 monitor type bit 0
 *   RD2  bits 3-2 the video backend revision (inverted; 0 means none, and
 *        the PROM then takes the board as absent); bits 1-0 monitor type
 *        bits 2-1
 *   RD3  three pairs of bits (1-0, 3-2, 5-4) for the three VRAM banks, 11
 *        when empty: one bank for 8 bitplanes, all three for 24
 * Monitor type 0 is 1280x1024 at 60 Hz, 1 at 72 Hz. Writing RD0 selects
 * the pixel clock (below); RD1 resets the VC1 (0, then 0x40).
 */
u32 sgi_gr2_device::bdvers_r(offs_t offset)
{
	bool const planes24 = !planes8();
	bool const zbuffer = has_zbuffer();

	// the Indigo2's boards have it all in two registers: the monitor type
	// above the revision, then Z buffer, 24 bitplanes and the backend's
	// revision
	if (m_revision >= 4)
	{
		switch (offset)
		{
		case 0: return u32(m_monitor << 4 | (~m_revision & 0x0fU)) << 24;
		case 1: return u32(0xc0 | (zbuffer ? 0x20 : 0) | (planes24 ? 0x10 : 0) | (~1U & 0x3U)) << 24;
		default: return 0xff00'0000U;
		}
	}

	u8 data = 0xff;
	switch (offset)
	{
	case 0: data = 0xe0 | (~3U & 0x0fU); break;           // revision 3
	case 1: data = 0xf0 | (zbuffer ? 0x00 : 0x0c) | m_monitor; break; // monitor type bit 0
	case 2: data = 0xf0 | ((~1U & 0x3U) << 2); break;      // backend revision 1, monitor bits 0
	case 3: data = 0xc0 | (planes24 ? 0x00 : 0x3c); break;
	}

	return u32(data) << 24;
}

void sgi_gr2_device::bdvers_w(offs_t offset, u32 data)
{
	// RD0: the pixel clock source (1 the 107.352 MHz crystal, 2 the 132 MHz
	// one, 4 the clock synthesizer; the PROM selects 4 for a while at power
	// on, the kernel a crystal for the monitor, setmon the synthesizer)
	if (m_revision < 4 && offset == 0 && BIT(data, 24, 3))
		m_clock_src = BIT(data, 24, 3);
}

/*
 * The clock synthesizer (0x6c020): a byte write sets register bits 7-4 to
 * bits 3-0 (the PROM and setmon write all sixteen, register 0xc first and
 * last). Registers 3-0 are the VCO multiplier, 6-4 the reference divider,
 * 9 the post divider's power of two, from a 27 MHz reference (the IRIX
 * video formats: 50 Hz 89.46 MHz, 30 Hz 53.68 MHz on the 1680 x 1065
 * raster).
 */
u32 sgi_gr2_device::synth_clock() const
{
	u32 const mult = m_synth[0] | m_synth[1] << 4 | m_synth[2] << 8 | m_synth[3] << 12;
	u32 const div = m_synth[4] | m_synth[5] << 4 | m_synth[6] << 8;
	if (!mult || !div)
		return 0;
	return u32(27'000'000ULL * mult / div >> m_synth[9]);
}

u32 sgi_gr2_device::pixel_clock() const
{
	// the Indigo2's boards have one synthesizer, loaded bit by bit; its
	// code isn't known, so the rate is taken from the monitor type, by which
	// the PROM and IRIX choose it
	if (m_revision >= 4)
		return m_monitor ? 132'000'000 : 107'352'000;

	switch (m_clock_src)
	{
	case 2: return 132'000'000;
	case 4: if (u32 const c = synth_clock()) return c; [[fallthrough]];
	default: return 107'352'000;
	}
}

/*
 * The screen follows the VC1's video timing (its frame table) and the
 * pixel clock selected: totals and refresh from the table and the clock,
 * the visible area the table's active area from the frame buffer's top left
 * (setmon's formats: 1280x1024 at 30-72 Hz, 1025x768, NTSC 640x485, PAL
 * 780x575 - an interlaced frame's two fields shown as one picture).
 */
void sgi_gr2_device::update_timing()
{
	sgi_vc1_device::video_timing t;
	if (!m_vc1->timing(t) || t.width < 16 || t.height < 16)
		return;
	unsigned const width = std::min<unsigned>(t.width, FB_WIDTH);
	// the frame buffer's lines shown: an interlaced frame's fields together
	unsigned const height = std::min<unsigned>(t.active_lines, FB_HEIGHT);
	// the cursor registers hold the glyph's top left plus the kernel's line
	// offset for the video format, which is the lines from the end of
	// vertical sync to the active area (IRIX's formats: 35 at 60 Hz, 34 at
	// 72 Hz, 14 NTSC, 20 PAL; its 30 Hz and iris3k formats, whose sync the
	// decode doesn't find, are a few lines off); in x, the pixels from where
	// the table starts the cursor's count to the active area: 0 in the
	// cursor-workaround tables IRIX uses while the cursor is away from the
	// left edge, 250 (60 Hz) or 240 (72 Hz) in the tables it switches to at
	// the edge, when it adds that offset to the cursor x
	m_cursor_y_offset = int(t.y0) - t.sync_end;
	m_cursor_x_offset = (t.cursor_x0 >= 0) ? int(t.x0) - t.cursor_x0 : 0;
	attoseconds_t const period = HZ_TO_ATTOSECONDS(pixel_clock()) * t.htotal * t.vtotal;
	rectangle const visarea(0, width - 1, 0, height - 1);
	if (t.htotal != unsigned(m_screen->width()) || t.vtotal != unsigned(m_screen->height()) || visarea != m_screen->visible_area() || period != m_screen->frame_period().attoseconds())
	{
		LOG("video timing %ux%u, %ux%u active, %.3f Hz\n", t.htotal, t.vtotal, width, height, ATTOSECONDS_TO_HZ(period));
		m_screen->configure(t.htotal, t.vtotal, visarea, period);
	}
}

/*
 * Bt457 DACs, one per colour, 0x20 bytes apart: address (+0), colour
 * palette RAM (+4), control registers selected by the address (+8: 4 read
 * mask, 5 blink mask, 6 command, 7 test) and overlay palette (+0xc).
 * Palette accesses advance the address.
 */
u32 sgi_gr2_device::dac_r(offs_t offset)
{
	unsigned const n = offset >> 3;
	if (n >= 3 || (offset & 4))
		return 0;

	bt457_state &d = m_dac[n];
	u8 data = 0;
	switch (offset & 3)
	{
	case 0: data = d.addr; break;
	case 1:
		data = d.ram[d.addr];
		if (!machine().side_effects_disabled())
			d.addr++;
		break;
	case 2: data = (d.addr >= 4 && d.addr <= 7) ? d.ctrl[d.addr - 4] : 0; break;
	case 3:
		data = d.ovl[d.addr & 3];
		if (!machine().side_effects_disabled())
			d.addr++;
		break;
	}

	return u32(data) << 24;
}

void sgi_gr2_device::dac_w(offs_t offset, u32 data, u32 mem_mask)
{
	unsigned const n = offset >> 3;
	if (n >= 3 || (offset & 4))
		return;

	// a word store gives up to four bytes in sequence, high byte first
	bt457_state &d = m_dac[n];
	for (int shift = 24; shift >= 0; shift -= 8)
	{
		if (!BIT(mem_mask, shift, 8))
			continue;
		u8 const v = data >> shift;
		switch (offset & 3)
		{
		case 0: d.addr = v; break;
		case 1:
			if (d.ram[d.addr] != v)
			{
				d.ram[d.addr] = v;
				m_colour_changed = true;
			}
			d.addr++;
			break;
		case 2: if (d.addr >= 4 && d.addr <= 7) d.ctrl[d.addr - 4] = v; break;
		case 3: d.ovl[d.addr & 3] = v; d.addr++; break;
		}
	}
}

/*
 * XMAP5s, 0x20 bytes apart, the sixth copy writing all five: misc (+0),
 * mode (+4), colour map (+8), CRC (+0xc), address low/high (+0x10/0x14),
 * byte count (+0x18), FIFO status (+0x1c, active low: 0x06 idle). The
 * address (13 bits) selects the colour-map entry or mode register; colour
 * entries take three bytes (red, green, blue), then the address advances;
 * mode registers are one word per window ID at address 4 * WID (the
 * address advances by 4); the misc register takes five bytes. Writing the
 * address restarts the byte count. Byte registers use bits 31-24.
 * Mode word: [31:27] pixel page, [26:24] pixel mode (0/1 4-bit buffer 0/1,
 * 2/3 8-bit, 4/5 12-bit, 6 16-bit, 7 24-bit), [23:20] overlay enables,
 * [19:18] alternate video, [17:16] PD mode (0 CI, 1 RGB, 2 CI multimap, 3
 * blackout), [15] pop-up pixel, [14] pop-up over, [13:9] aux page, [8]
 * underlay enable.
 */
u32 sgi_gr2_device::xmap_r(offs_t offset)
{
	unsigned const n = offset >> 3;
	if (n >= 5)
		return 0;

	xmap5_state &x = m_xmap[n];
	bool const se = !machine().side_effects_disabled();
	switch (offset & 7)
	{
	case 0:
		{
			u8 const v = x.misc[x.count % 5];
			if (se)
				x.count = (x.count + 1) % 5;
			return u32(v) << 24;
		}
	case 1:
		{
			u32 const v = x.mode[(x.addr >> 2) & 0x1f];
			if (se)
				x.addr = (x.addr + 4) & 0x1fff;
			return v;
		}
	case 2:
		{
			u8 const v = x.clut[x.addr & 0x1fff][x.count % 3];
			if (se && ++x.count >= 3)
			{
				x.count = 0;
				x.addr = (x.addr + 1) & 0x1fff;
			}
			return u32(v) << 24;
		}
	case 4: return u32(x.addr & 0xff) << 24;
	case 5: return u32(x.addr >> 8) << 24;
	case 7: return u32(0x06) << 24;
	default: return 0;
	}
}

void sgi_gr2_device::xmap_w(offs_t offset, u32 data, u32 mem_mask)
{
	unsigned const n = offset >> 3;
	unsigned const first = (n >= 5) ? 0 : n;
	unsigned const last = (n >= 5) ? 4 : n;
	u8 const v = data >> 24;

	if (VERBOSE & LOG_XMAP)
	{
		xmap5_state const &x = m_xmap[first];
		switch (offset & 7)
		{
		case 0: LOGMASKED(LOG_XMAP, "xmap%s misc[%u] = 0x%02x\n", (n >= 5) ? "all" : "", x.count % 5, v); break;
		case 1: LOGMASKED(LOG_XMAP, "xmap%s mode[wid %u] = 0x%08x (%s)\n", (n >= 5) ? "all" : "", (x.addr >> 2) & 0x1f, data, log_context()); break;
		case 2:
			if (x.count == 2 && mem_mask == 0xff000000)
				LOGMASKED(LOG_XMAP, "xmap%s clut[0x%04x] = %02x %02x %02x\n", (n >= 5) ? "all" : "", x.addr & 0x1fff, x.clut[x.addr & 0x1fff][0], x.clut[x.addr & 0x1fff][1], v);
			break;
		}
	}

	for (unsigned i = first; i <= last; i++)
	{
		xmap5_state &x = m_xmap[i];
		switch (offset & 7)
		{
		case 0:
			if (!i && x.misc[x.count % 5] != v)
				m_colour_changed = true;
			x.misc[x.count % 5] = v;
			x.count = (x.count + 1) % 5;
			break;
		case 1:
			// one mode register per window ID, at address 4 * WID; the
			// address advances by 4
			x.mode[(x.addr >> 2) & 0x1f] = data;
			x.addr = (x.addr + 4) & 0x1fff;
			break;
		case 2:
			// a byte stream of R, G, B: a word store gives up to four bytes,
			// high byte first (the X server loads the map four bytes a store)
			for (int shift = 24; shift >= 0; shift -= 8)
			{
				if (!BIT(mem_mask, shift, 8))
					continue;
				if (!i && x.clut[x.addr & 0x1fff][x.count % 3] != u8(data >> shift))
					m_colour_changed = true;
				x.clut[x.addr & 0x1fff][x.count % 3] = u8(data >> shift);
				if (++x.count >= 3)
				{
					x.count = 0;
					x.addr = (x.addr + 1) & 0x1fff;
				}
			}
			break;
		case 4: x.addr = (x.addr & 0x1f00) | v; x.count = 0; break;
		case 5: x.addr = (x.addr & 0x00ff) | ((v & 0x1f) << 8); x.count = 0; break;
		default: break;
		}
	}
}

u32 sgi_gr2_device::misc_r(offs_t offset)
{
	if (!machine().side_effects_disabled())
		LOGMASKED(LOG_MISC, "misc_r 0x%05x (%s)\n", 0x6c000 + offset * 4, log_context());

	return m_misc[offset];
}

void sgi_gr2_device::misc_w(offs_t offset, u32 data, u32 mem_mask)
{
	LOGMASKED(LOG_MISC, "misc_w 0x%05x 0x%08x (%s)\n", 0x6c000 + offset * 4, data, log_context());
	if (offset == 0x20 / 4 && ACCESSING_BITS_24_31)
		m_synth[BIT(data, 28, 4)] = BIT(data, 24, 4);

	COMBINE_DATA(&m_misc[offset]);
}

/*
 * HQ2 command engine. Runs token routines while FIFO data lasts; a MOVE
 * from an empty FIFO waits for the host's next write. GE routines run to
 * completion when dispatched.
 */
// the triangle sort's RAM0 vertex slot (VBASE_SLOT1: slot 1 with the pair
// toggle)
static constexpr u8 VBASE_SLOT1 = 0xff;

/*
 * The HQ2 context image, as the IDE's context switch test reads it (29
 * words): 0-15 the attribute store (0x140-0x14f), 16-21 the command
 * store, 22 the command register (the current token) with the vector
 * register (the vertex latch) in bits 24-16, 23 the data register (the last
 * FIFO word), 24-26 the active attributes, current attributes and flags
 * (0x180, 0x190, 0x1a0: a bit each), 27 the pc with the command-store
 * pointer in bits 18-16, the vertex counter in 22-20 and the FIFO state in
 * 25-24, 28 the microcode word with the finish flags in bits 25-24. The
 * pc and microcode word are a routine's that waits for its operands, or
 * the end-of-token word when the engine is idle; the FIFO state is its
 * operand state (bit 0 the current word read but not consumed, bit 1 its
 * own word consumed). The vertex counter is the FIFO input's count of the
 * words of the element being written (a swap can come between a vertex's
 * words), with the element kind in bits 28-26; bits 31-29 hold the
 * vertex-buffer slot count and bits 14-13 the slot the next vertex goes
 * to (the relative vector), both HQ state a polygon split by a swap needs.
 * The call stack is not part of it.
 */

void sgi_gr2_device::hq_ctx_dump(u32 *img) const
{
	for (unsigned i = 0; i < 16; i++)
		img[i] = m_hq_ram[HQS_ATTR + i];
	for (unsigned i = 0; i < 6; i++)
		img[16 + i] = m_hq_cmdstore[i];
	u16 const token = m_hq_susp ? m_hq_susp_token : m_hq_token;
	img[22] = (token & 0x1ff) | u32(m_hq_vlatch & 0x1ff) << 16;
	img[23] = m_hq_datareg;
	for (unsigned b = 0; b < 3; b++)
	{
		u32 bits = 0;
		for (unsigned k = 0; k < 16; k++)
			if (m_hq_ram[HQS_ACT_ATTR + 16 * b + k])
				bits |= 1U << k;
		img[24 + b] = bits;
	}
	u16 const pc = m_hq_susp ? m_hq_susp_pc : m_hq_pc;
	u32 const fifo = m_hq_susp ? ((m_hq_susp_pending ? 1 : 0) | (m_hq_susp_consumed ? 2 : 0)) : 0;
	img[27] = (pc & 0x1fff) | u32(BIT(m_hq_rel, 5, 2)) << 13 | u32(m_hq_cmdptr & 7) << 16 | u32(m_fifo_conv & 7) << 20 | fifo << 24 | u32(m_fifo_conv_kind & 7) << 26 | u32(std::min(m_hq_vc, 7U)) << 29;
	img[28] = (m_hq_susp ? (m_hqucode[pc & 0x1fff] & 0xffffff) : HQ_END_TOKEN) | (m_hq[HQ_VERSION] & 3) << 24;
}

void sgi_gr2_device::hq_ctx_load(u32 const *img)
{
	for (unsigned i = 0; i < 16; i++)
		m_hq_ram[HQS_ATTR + i] = img[i];
	for (unsigned i = 0; i < 6; i++)
		m_hq_cmdstore[i] = img[16 + i] & 0x1ff;
	m_hq_vlatch = BIT(img[22], 16, 9);
	m_hq_datareg = img[23];
	m_hq_ctx_loaded = true;
	for (unsigned b = 0; b < 3; b++)
		for (unsigned k = 0; k < 16; k++)
			m_hq_ram[HQS_ACT_ATTR + 16 * b + k] = BIT(img[24 + b], k) ? 0xffff : 0;
	m_hq_cmdptr = BIT(img[27], 16, 3) % 6;
	m_fifo_conv = BIT(img[27], 20, 3);
	m_fifo_conv_kind = BIT(img[27], 26, 3);
	m_hq_vc = BIT(img[27], 29, 3);
	m_hq_rel = BIT(img[27], 13, 2) << 5;
	m_hq[HQ_VERSION] = (m_hq[HQ_VERSION] & ~3U) | BIT(img[28], 24, 2);
	// a routine that was waiting for its operands goes on when they come
	// (a slot never dumped holds zeros: idle)
	m_hq_susp = (img[28] & 0xffffff) != HQ_END_TOKEN && (img[28] & 0xffffff) != 0;
	if (m_hq_susp)
	{
		m_hq_susp_pc = img[27] & 0x1fff;
		m_hq_susp_token = img[22] & 0x1ff;
		m_hq_susp_pending = BIT(img[27], 24);
		m_hq_susp_consumed = BIT(img[27], 25);
		m_hq_susp_attr_ran = false;
	}
}

// the kernel's context swap token (0x1f0) at the FIFO's head while another
// routine runs
bool sgi_gr2_device::hq_swap_head() const
{
	return !m_fifo.empty() && (m_fifo.front().first & 0x1ff) == 0x1f0 && m_hq_token != 0x1f0;
}

// a word that would read or step past a FIFO word stops before the swap
// token: the routine's pc and operand state are what the context dump
// saves, and the swap is taken (a swap can come between any two words a
// process writes, in the middle of a command's operands)
bool sgi_gr2_device::hq_swap_stop()
{
	if (!hq_swap_head())
		return false;
	m_hq_susp = true;
	m_hq_susp_pc = m_hq_pc;
	m_hq_susp_token = m_hq_token;
	m_hq_susp_consumed = m_hq_consumed;
	m_hq_susp_pending = m_hq_pending;
	m_hq_susp_attr_ran = m_hq_attr_ran;
	m_hq_active = false;
	return true;
}

// the end of a token routine. It also consumes a data word (operand token
// 0x1df) still current, which as a token would run the init routine:
// OpenGL's clear (0x104) sends RGBA and reads three; czclear skips its alpha
// with 0x200000 and reads on, so its end sees a token (or the next word
// written, if that is one: the host may still be writing it)
void sgi_gr2_device::hq_token_end()
{
	// finish flag 2: requested by control bit 0, shown once the routine
	// has ended and the GEs are done
	if (m_fin2_req)
	{
		m_fin2_req = false;
		if (m_pass_on)
			m_fin2_pass = true;
		else
			m_hq[HQ_VERSION] |= STATUS_FIN2;
	}
	if (m_hq_pending && !m_fifo.empty() && !hq_swap_head())
		m_fifo.pop_front();
	else if (m_fifo.empty())
		m_hq_skipdata = true;
	else if (!(m_fifo.front().first & FIFO_LATCH) && (m_fifo.front().first & 0x1ff) == 0x1df)
		m_fifo.pop_front();
	m_hq_active = false;
}

TIMER_CALLBACK_MEMBER(sgi_gr2_device::seq_done)
{
	fifo_irq_update();
}

void sgi_gr2_device::hq_run()
{
	size_t const before = m_fifo.size();
	hq_run_tokens();
	ge_time(before - std::min(before, m_fifo.size()));
	fifo_irq_update();
}

/*
 * The GE sequencer's time, kept beside the board's logic (which runs each
 * token at once): one microword per GE_WORD_CLOCK tick, the same for one
 * GE or several (they step together). The HQ takes a token when the words
 * run before it are done, so each FIFO word leaves the FIFO at that time;
 * the FIFO count the host sees, and the FIFO-full interrupt, are the words
 * not yet gone by then.
 */
void sgi_gr2_device::ge_time(size_t taken)
{
	attotime const now = machine().time();
	// the words of the passes run so far follow the token before them
	if (m_seq_words)
	{
		m_seq_busy = std::max(m_seq_busy, m_seq_tok) + attotime::from_ticks(m_seq_words, GE_WORD_CLOCK);
		m_seq_words = 0;
	}
	m_seq_tok = std::max(now, m_seq_busy);
	while (taken--)
		m_seq_leave.push_back(m_seq_tok);
}

unsigned sgi_gr2_device::fifo_count()
{
	attotime const now = machine().time();
	while (!m_seq_leave.empty() && m_seq_leave.front() <= now)
		m_seq_leave.pop_front();
	return std::min<size_t>(m_fifo.size() + m_seq_leave.size(), 127);
}

// the FIFO-full interrupt: raised while the words waiting reach the
// high-water mark, and dropped when enough of them have gone
void sgi_gr2_device::fifo_irq_update()
{
	unsigned const full = m_hq[HQ_FIFO_FULL] & 0x7f;
	fifo_count();
	size_t const n = m_fifo.size() + m_seq_leave.size();
	bool const state = full && n >= full;
	if (state != m_fifo_irq)
	{
		m_fifo_irq = state;
		m_fifo_cb(state);
	}
	if (state && m_fifo.size() < full)
		m_seq_timer->adjust(m_seq_leave[n - full] - machine().time());
}

void sgi_gr2_device::hq_run_tokens()
{
	// a GE waiting for the host's words holds the HQ at its dispatch
	if (!m_hq_running || m_ge_susp)
		return;

	for (unsigned steps = 0; steps < 100000; steps++)
	{
		if (!m_hq_active)
		{
			// LOADV markers set the vertex latch; a USEV vertex (token bit
			// 9, with a vertex conversion) runs the latched routine. A
			// routine a context swap interrupted takes its words first, a
			// marker too: the end of a line strip (0x057) steps past the
			// one that follows it
			while (!m_hq_susp && !m_fifo.empty() && (m_fifo.front().first & FIFO_LATCH))
			{
				m_hq_vlatch = m_fifo.front().first & 0x1ff;
				m_fifo.pop_front();
			}
			if (m_fifo.empty())
				return;
			// a routine a context swap interrupted (or a loaded context's)
			// goes on with the first word that is not one of the kernel's
			// swap tokens (0x1f0 out, 0x1e0-0x1e6 in, which run first): the
			// rest of its operands
			if (m_hq_susp)
			{
				u16 const t = m_fifo.front().first & 0x1ff;
				if (t != 0x1f0 && (t < 0x1e0 || t > 0x1e6))
				{
					m_hq_susp = false;
					m_hq_active = true;
					m_hq_pc = m_hq_susp_pc;
					m_hq_token = m_hq_susp_token;
					m_hq_consumed = m_hq_susp_consumed;
					m_hq_pending = m_hq_susp_pending;
					m_hq_attr_ran = m_hq_susp_attr_ran;
					m_hq_sp = 0;
					continue;
				}
			}
			if (m_hq_skipdata)
			{
				m_hq_skipdata = false;
				if ((m_fifo.front().first & 0x1ff) == 0x1df)
				{
					m_fifo.pop_front();
					continue;
				}
			}
			u16 const raw = m_fifo.front().first;
			m_hq_token = (BIT(raw, 9) && BIT(raw, 11, 3) && m_hq_vlatch) ? m_hq_vlatch : (raw & 0x1ff);
			m_hq_pc = m_hq_token;
			if (!m_hqucode[m_hq_pc])
			{
				// no routine for this token: taken as a no-op with its data
				LOGMASKED(LOG_UNKNOWN, "hq token 0x%03x has no routine\n", m_hq_token);
				m_fifo.pop_front();
				continue;
			}
			m_hq_active = true;
			m_hq_consumed = false;
			m_hq_pending = true;
			m_hq_attr_ran = false;
			m_hq_ctl = 0;
					m_funnel_armed = -1;
			m_hq_sp = 0;
			m_hq_disp = 0;
			m_hq_moved = false;
			LOGMASKED(LOG_CE, "token 0x%03x\n", m_hq_token);
		}

		u32 w = m_hqucode[m_hq_pc & 0x1fff];
		unsigned cls = BIT(w, 21, 3);
		if (BIT(w, 18, 6) == 0x2c)
		{
			// 0xb0xxxx is a control word (bits 21 and 20 set): its bits
			// 20-0 act as control bits. The quad strip's begin is 0xb00014
			// (slot 0, empty), so a strip after one with an odd vertex count
			// starts at slot 0 again
			w = 0x800000 | BIT(w, 0, 21);
			cls = 4;
		}
		else if (w == 0xa00020)
		{
			// 0xa00020 steps ge_ptr as control 0x20 does: the large
			// polygon's end (0x0f25) and 0x011f, whose other path (0x10c4)
			// has a plain control 0x20 before the same dispatch
			w = 0x800020;
			cls = 4;
		}

		// 0x100000 also ends the routine: in IRIX and the IDE it sits just
		// before another token's entry point (0x641, 0x705; IDE 0x50b)
		// the FIFO's current word is the HQ's data register: a FIFO MOVE
		// reads it, bit 21 (of a MOVE or a flow word) advances past it, and
		// the routine's end consumes it when still pending - the token's own
		// word, or the word a plain MOVE read (several GEs: IDE GECTR moves
		// the data word into every GE with a plain MOVE per GE; FLOATOPS has
		// 0x200000 after a plain MOVE between its second and third operand;
		// czclear's three bit-21 MOVEs and 0x200000 drop its packed alpha)
		if (w == HQ_END_TOKEN || w == 0x100000)
		{
			// a context has come back: with vertex data not handed over, the
			// GEs loaded it themselves, and the pointer's GE holds it
			if (std::exchange(m_hq_ctx_loaded, false) && m_hq_ram[HQS_CUR_ATTR])
				m_disp_valid |= 1U << m_hq_rot;
			hq_token_end();
			continue;
		}

		if (BIT(w, 21) && cls < 2)
		{
			// bit 21 on a flow word (0x200000, the burst-class jumps)
			if (m_fifo.empty())
				return;
			if (hq_swap_stop())
				continue;
			m_fifo.pop_front();
			m_hq_consumed = true;
			m_hq_pending = false;
			if (w == 0x200000)
			{
				m_hq_pc++;
				continue;
			}
		}

		if (w == 0xa00100)
		{
			// drops the token's own data word: the routines with it (IRIX
			// rectangles and other multi-word primitives) take their
			// operands from the data words that follow
			if (m_fifo.empty())
				return;
			if (hq_swap_stop())
				continue;
			m_fifo.pop_front();
			m_hq_consumed = true;
			m_hq_pending = false;
			m_hq_pc++;
			continue;
		}

		if (BIT(w, 13, 3) == 0 && BIT(w, 16, 5) == 1 && cls < 2)
		{
			// loop while the next FIFO word is data (the IRIX data token):
			// a primitive token takes any number of operand sets, and X
			// ends the run with another token
			if (m_fifo.empty())
				return;
			if ((m_fifo.front().first & 0x1ff) == DATA_TOKEN)
				m_hq_pc = BIT(w, 0, 13);
			else
				m_hq_pc++;
			continue;
		}

		if (BIT(w, 18, 6) == 0x36)
		{
			// GE dispatch; one of another routine first starts the GEs
			// bound to the last one
			if (m_disp_addr != s32(u16(w)) && hq_start_armed())
				return; // this word again once the pass is done
			m_hq_pc++;
			hq_dispatch(u16(w));
			continue;
		}

		switch (cls)
		{
		case 0: case 1:
			if (BIT(w, 16, 5) >= 2 && BIT(w, 16, 5) <= 7)
			{
				// a status bit test: condition c, bit k (the kind field),
				// is HQ register 0x180 + 8c + k (0x180-0x18f the active
				// attributes, 0x190-0x19f the marks, 0x1a0-0x1af the vertex
				// flags: 0x1a1 a vertex sent, 0x1a8 buffer full); the word
				// jumps when it is set (IDE active attribute test, the
				// IRIX polygon vertex routines)
				unsigned const reg = HQS_ACT_ATTR + 8 * BIT(w, 16, 5) + BIT(w, 13, 3);
				// 0x19c is the hardware's vertex buffer full status
				bool const bit = (reg == 0x19c) ? (m_hq_vc >= 4) : (m_hq_ram[reg] != 0);
				m_hq_pc = bit ? BIT(w, 0, 13) : m_hq_pc + 1;
				break;
			}
			switch (BIT(w, 13, 3))
			{
			case 3: // jump
				m_hq_pc = BIT(w, 0, 13);
				break;
			case 2:
				// a burst-class kind 2 with condition 0 hands over to the
				// routine's tail (end polygon's per-GE wrap-up): a jump
				// (X.ctl2 c00): with a primitive open (HQ flag 0x1a4, set
				// by every begin token, cleared by the end tokens just
				// before) it ends the token with the dispatch latched, so a
				// batch fills while the primitive is open; otherwise it goes
				// on to the flush
				if (cls == 1 && BIT(w, 16, 5) == 0)
				{
					if (m_hq_ram[HQS_FLAG_REG + 4])
						hq_token_end();
					else
						m_hq_pc = BIT(w, 0, 13);
					break;
				}
				// condition 1 jumps when the GE rotator is at GE 0: the GE
				// sync loop (CTL 0x01, return if so, else step with CTL 0x60
				// until it is, then a sync dispatch to every GE); with one
				// GE the rotator never leaves GE 0
				if (BIT(w, 16, 5) == 1)
				{
					m_hq_pc = (m_hq_rot == 0) ? BIT(w, 0, 13) : m_hq_pc + 1;
					break;
				}
				LOGMASKED(LOG_UNKNOWN, "hq 0x%04x: flow 0x%06x\n", m_hq_pc, w);
				m_hq_pc++;
				break;
			case 4: // call
				// calls nest (IRIX: a token routine calls 0x257, which calls
				// 0x26a and 0x285)
				m_hq_ret[m_hq_sp++ & 7] = m_hq_pc + 1;
				m_hq_pc = BIT(w, 0, 13);
				break;
			case 5: // return (condition 0); with a condition, a conditional
				// jump, not taken like the other unmodelled conditions
				if (BIT(w, 16, 5) == 0)
				{
					if (m_hq_sp)
						m_hq_pc = m_hq_ret[--m_hq_sp & 7];
					else
					{
						LOGMASKED(LOG_UNKNOWN, "hq 0x%04x: return with no call\n", m_hq_pc);
						m_hq_pc++;
					}
				}
				else
				{
					LOGMASKED(LOG_UNKNOWN, "hq 0x%04x: flow 0x%06x\n", m_hq_pc, w);
					m_hq_pc++;
				}
				break;
			case 6: case 7:
				// after a control word with the next-GE bits 0x60
				// (0x60, 0x64, 0x70 after a strip vertex, 0x7c), condition
				// 0: kind 6 jumps when the GE index has wrapped (every GE
				// has work), kind 7 while it hasn't; one GE always wraps,
				// so the per-GE loops run once and the blocks that hand
				// the next GE more work (a strip vertex's second dispatch
				// and mesh flush) are skipped
				if (BIT(w, 16, 5) == 0)
				{
					// the rotator's wrap status (one GE: every step wraps)
					m_hq_pc = ((BIT(w, 13, 3) == 6) == m_hq_wrapped) ? BIT(w, 0, 13) : m_hq_pc + 1;
					break;
				}
				[[fallthrough]];
			default:
				LOGMASKED(LOG_UNKNOWN, "hq 0x%04x: flow 0x%06x\n", m_hq_pc, w);
				m_hq_pc++;
				break;
			}
			break;

		case 2: case 3:
			{
				unsigned const src = BIT(w, 0, 5);
				unsigned const dst = BIT(w, 5, 9);
				u32 v = 0;
				if ((src == 0 || BIT(w, 21)) && hq_swap_stop())
					break;
				// data for the RAM0 of a GE whose work is bound to the
				// dispatch register but not started: that work runs first,
				// for the attribute sequence's copies too (at a polygon's end
				// they go to the next GE, which can hold its first vertices)
				bool const slotdata = (dst >= HQS_RAM0 && dst < HQS_ATTR) || (dst >= HQS_ATTR_RAM0 && dst < HQS_ACT_ATTR);
				bool const snapshot = src == 3 && !BIT(w, 21);
				// so do a GE's own condition flags once the dispatch has been
				// dropped (control 0x1800): they are for the next one (the
				// lit mesh's end); before that they go with the pending one
				bool const flag = !m_disp_pending && dst > HQS_CFLAG && dst != HQS_CFLAG + 7 && dst < HQS_SLOTFLAG + 0x80 && (dst & 0x18) == 8;
				if (snapshot || dst < 128 || slotdata || flag)
				{
					u8 const tg = snapshot ? u8(1U << m_hq_rot) : hq_targets(w);
					bool hit = false;
					for (unsigned k = 0; k < m_disp_narmed; k++)
						if (BIT(tg, m_disp_armed[k]))
							hit = true;
					if (hit && hq_start_armed())
						return; // this word again once the pass is done
				}
				if (src == 0)
				{
					if (m_fifo.empty())
						return; // wait for data
					v = m_fifo.front().second;
					m_hq_datareg = v;
					if (m_fifo.front().first >> 9)
						LOGMASKED(LOG_UNKNOWN, "hq 0x%04x: data 0x%08x with FIFO modifiers 0x%04x\n", m_hq_pc, v, m_fifo.front().first & ~0x1ffU);
					if (BIT(w, 21))
					{
						m_fifo.pop_front();
						m_hq_pending = false;
					}
					else
						m_hq_pending = true;
					m_hq_consumed = true;
				}
				else if (BIT(w, 21))
				{
					// a burst MOVE with a constant source advances past the
					// current word (the entries of the vertex routines drop
					// the token's own word, whose vertex comes in the vertex
					// words that follow)
					if (m_fifo.empty())
						return; // wait for data
					m_fifo.pop_front();
					m_hq_consumed = true;
					m_hq_pending = false;
					v = (src == 1) ? 0xffff : 0;
				}
				else if (src == 3)
				{
					hq_slot_status(w);
					m_hq_moved = m_hq_movedrun = true;
					m_hq_pc++;
					break;
				}
				else if (src == 1)
					v = 0xffff; // constant ONE
				else if (src == 2)
					v = 0; // constant ZERO
				else if (src == 4)
				{
					// the GE being loaded, counted from the GE a broadcast
					// dispatch (0x1000/0x800) last started at: OpenGL's
					// texture pixels are dealt from there, each GE drawing
					// at x + its index x step
					v = (m_hq_rot + ges() - m_hq_rotbase) % ges();
				}
				else if (src == 5)
					v = m_hq[HQ_NUMGE];
				else if (src >= 16)
					v = m_hq_ram[HQS_ATTR + src - 16]; // attribute registers
				else
					LOGMASKED(LOG_UNKNOWN, "hq 0x%04x: move source %u to 0x%03x\n", m_hq_pc, src, dst);

				// a vertex word: the GE under the pointer holds vertex data
				// that has not been handed over
				if (!src && ((dst & ~3U) == HQ_VTX_DIRECT || (dst & ~3U) == HQ_VTX_SLOT))
					m_hq_ram[HQS_CUR_ATTR] = 0xffff;

				// MOVEs go to the GE the rotator points at, bit 14 to every
				// GE (IDE ATTR loads each GE in a loop, ATTR_ALL the same
				// with bit 14 and no loop)
				u8 const tg = hq_targets(w);
				if (dst < 128 || slotdata)
				{
					m_hq_moved = m_hq_movedrun = true;
					hq_written(tg, BIT(w, 14));
					m_hq_bcast_open = BIT(w, 14);
					if (slotdata)
						m_hq_slot_written = true;
					if (!BIT(w, 14))
						m_hq_lastload = m_hq_rot;
				}
				if (dst < 128)
					hq_ram0_write(tg, dst, v);
				else if (dst >= HQS_ATTR_RAM0 && dst < HQS_ACT_ATTR)
				{
					// attribute register dst - 0x20 and the relative vector:
					// the IRIX polyline loop (token 0x12e) moves each point
					// here, the GE's line end and the next line's start
					m_hq_ram[dst - (HQS_ATTR_RAM0 - HQS_ATTR)] = v;
					hq_ram0_write(tg, (m_hq_rel + dst - HQS_ATTR_RAM0) & 0x7f, v);
				}
				else if (dst >= HQS_SLOTFLAG && dst < HQS_SLOTFLAG + 0x80)
				{
					// a condition flag goes to the GE the rotator points at,
					// except flag 0x8f: one bit shared by every GE (set and
					// cleared only by the HQ; the IRIS GL getgpos copy and
					// OpenGL's texture spans test it on every GE of a batch),
					// and 0x88, the HQ's own mark of a GE left empty (the
					// sync loops write it to each GE in turn). Flags right
					// after a broadcast load, before a step or a start, go
					// to every GE as the data did: the context switch marks
					// an open primitive (0xe9) this way, and whichever GE
					// writes the saved state has the flag
					if (dst != HQS_CFLAG)
						hq_flag_write((dst == HQS_CFLAG + 7 || (m_hq_bcast_open && BIT(dst, 3, 2) == 1)) ? u8((1U << ges()) - 1) : tg, dst, v);
					if (dst >= HQS_CFLAG && dst < HQS_CFLAG + 8)
					{
						m_hq_moved = true;
						if (dst == HQS_CFLAG)
							hq_padded(tg, v != 0);
					}
				}
				else
				{
					m_hq_ram[dst] = v;
					// 0x120-0x13f also reach the GE's RAM0 (relative vector),
					// from the word the control bits selected
					if (dst >= HQS_RAM0 && dst < HQS_ATTR)
						hq_ram0_write(tg, (m_hq_rel + dst - HQS_RAM0) & 0x7f, v);
				}
				m_hq_pc++;
			}
			break;

		case 4:
			if (w & (HQCTL_GESTEP | HQCTL_GO))
				m_hq_bcast_open = false;
			// The marks 0x190-0x19f are independent bits (IDE gr2_ctxsw).
			// The first means 'the GE under the pointer holds vertex data
			// that has not been handed over': the microcode tests it before
			// it finishes the pending work for a state change, at a
			// polygon's end and at a context switch, which saves the
			// pointer's GE as it is when it is set.
			// Bit 20 with bit 2, which empties the vertex buffer, clears
			// them (the begin of a move or a strip)
			if ((w & (HQCTL_B20 | HQCTL_EMPTY)) == (HQCTL_B20 | HQCTL_EMPTY))
			{
				std::fill_n(&m_hq_ram[HQS_CUR_ATTR], 16, 0);
				// the GE under the pointer has no input left either that would
				// start it (work it already waits with stays)
				if (!hq_listed(m_disp_armed, m_disp_narmed, m_hq_rot) && !hq_listed(m_disp_closed, m_disp_nclosed, m_hq_rot))
					m_disp_valid &= ~(1U << m_hq_rot);
			}
			// the step that ends a vertex hands the GE's data over. The bare
			// steps of the sync loops and of the context switch do not, nor
			// does a polygon's end (with bits 15 and 16): the polygon waits
			// for others, for the other GEs, until something starts them
			if ((w & (HQCTL_GESTEP | HQCTL_SLOT0 | HQCTL_ATTRSEQ)) == (HQCTL_GESTEP | HQCTL_SLOT0))
				m_hq_ram[HQS_CUR_ATTR] = 0;
			if (!(w & (HQCTL_ATTRSEQ | HQCTL_ATTREND)))
			{
				// bit 0x400, go: the dispatched work starts, before the word
				// moves the pointer
				if (w & HQCTL_GO)
				{
					hq_go(w);
					if (m_ge_susp)
						return; // this word again once the pass is done
					if (w & HQCTL_SETFIN2)
						m_disp_every = false;
					m_hq_wrapped = false;
				}
			}
			// control bits: bit 0 sets finish flag 2 (the routines the host
			// waits for end with it: 0x401, 0x41f, 0x601, or 0x600 then
			// 0x001)
			if (w & HQCTL_SETFIN2)
				m_fin2_req = true;
			if ((w & HQCTL_ATTRSEQ) && (w & HQCTL_ATTREND) && !m_hq_attr_run)
			{
				// bits 15 and 16 together: only the jump by the number of
				// vertices in the buffer, 8 words each, with no attribute
				// copied (the vertex routines copy them after it, MOVE source
				// 3; the context switch comes here with a command's operands
				// in the GE's RAM0)
				m_hq_attr_ran = true;
				m_hq_pc += 1 + 8 * m_hq_vc;
				hq_slot(w);
				hq_rotator(w);
				break;
			}
			if ((w & HQCTL_ATTRSEQ) && !m_hq_attr_run)
			{
				// the attribute sequence: the routine of every active
				// attribute (HQ register 0x180 + k), from attribute jump
				// register k, each ending with control bit 16; then on 8
				// words a vertex slot past this word, and this word's
				// vertex-buffer control applies after the attributes went
				// into the current slot
				m_hq_attr_run = m_hq_attr_ran = true;
				m_hq_attr_left = 0;
				for (unsigned k = 0; k < 16; k++)
					if (m_hq_ram[HQS_ACT_ATTR + k])
					{
						m_hq_attr_left |= 1U << k;
						m_hq_ram[HQS_CUR_ATTR + k] = 0xffff;
					}
				m_hq_attr_ret = m_hq_pc + 1 + 8 * m_hq_vc;
				m_hq_attr_ctl = w;
			}
			if (w & (HQCTL_ATTRSEQ | HQCTL_ATTREND))
			{
				// (bit 16 outside a sequence does nothing)
				if (!m_hq_attr_run)
					m_hq_pc++;
				else if (m_hq_attr_left)
				{
					unsigned k = 0;
					while (!BIT(m_hq_attr_left, k))
						k++;
					m_hq_attr_left &= ~(1U << k);
					m_hq_pc = m_hq[HQ_ATTRJMP + k] & 0x1fff;
				}
				else
				{
					m_hq_attr_run = false;
					hq_slot(m_hq_attr_ctl);
					// its GE bits apply then too (the polygon end 0x0eee,
					// control 0x1807c, steps to the next GE)
					hq_rotator(m_hq_attr_ctl);
					m_hq_pc = m_hq_attr_ret;
				}
				break;
			}
			m_hq_ctl = BIT(w, 0, 21);
			hq_slot(w);
			hq_rotator(w);
			m_hq_pc++;
			break;

		case 6:
			if (BIT(w, 18, 6) == 0x34)
			{
				// a command-store entry (the IDE context switch test's
				// Cmds_store; IRIX's init clears all six)
				m_hq_cmdstore[m_hq_cmdptr] = w & 0x1ff;
				m_hq_cmdptr = (m_hq_cmdptr + 1) % 6;
				m_hq_pc++;
				break;
			}
			if (BIT(w, 18, 6) == 0x32)
			{
				// the vertex latch becomes token n's routine (strips and
				// meshes step through their vertex states this way)
				m_hq_vlatch = w & 0x1ff;
				m_hq_pc++;
				break;
			}
			[[fallthrough]];

		default:
			LOGMASKED(LOG_UNKNOWN, "hq 0x%04x: word 0x%06x\n", m_hq_pc, w);
			m_hq_pc++;
			break;
		}
	}

	logerror("hq runaway at 0x%04x\n", m_hq_pc);
	m_hq_active = false;
}

/*
 * The HQ's vertex buffer control (CTL bits): four 0x20-word vertex slots
 * in GE RAM0, reached through the relative vector. Bits 7 and 4 together
 * step to the next slot (after each vertex), bit 2 empties the buffer
 * (begin polygon 0x1c, X lines 0x74, the end of a polygon or of a v3f
 * batch 0x64d/0x4c), bit 4 alone (0x611 after a dispatch) selects slot 0,
 * bit 7 alone slot 1 (or the next slot, if the current one has new data);
 * 0x100100 loads at the next free slot.
 */
// the RAM0 slot of the vertex counter: a full buffer (four vertices)
// stays on slot 3, so the attributes a quad's end copies into the current
// slot (CTL 0x1807c: the current normal and colour) land on its last
// vertex, not on the first
unsigned sgi_gr2_device::hq_slot_base() const
{
	return std::min(m_hq_vc, 3U) * 0x20;
}

void sgi_gr2_device::hq_slot(u32 w)
{
	if ((w & (HQCTL_SLOT0 | HQCTL_SLOT1)) == (HQCTL_SLOT0 | HQCTL_SLOT1))
	{
		m_hq_vc = std::min(m_hq_vc + 1, 4U);
		m_hq_rel = hq_slot_base();
	}
	else if (w & HQCTL_EMPTY)
		m_hq_vc = m_hq_rel = 0;
	else if ((w & HQCTL_SLOT0) && !(w & (HQCTL_GESTEP | HQCTL_CTRSTEP)))
		m_hq_rel = 0; // (not with the GE step bits: the strip vertices' 0x70 keeps slot 1)
	else if (w & HQCTL_SLOT1)
	{
		// bit 7 alone: slot 1, or the next slot if the current one was
		// written since the last dispatch (OpenGL's pixel rows: token
		// 0x071 loads each 16-pixel chunk with CTL 0x80 and 16 MOVEs to
		// 0x120, the chunks of a row at 0x20, 0x40, 0x60, which GE 0x682b
		// copies to the RE3)
		m_hq_rel = m_hq_slot_written ? std::min<unsigned>(m_hq_rel + 0x20, 0x60) : 0x20;
		m_hq_slot_written = false;
	}
	else if (w & HQCTL_EMPTY)
		m_hq_rel = 0;
	if ((w & (HQCTL_FREESLOT | HQCTL_B20)) == (HQCTL_FREESLOT | HQCTL_B20))
		m_hq_rel = hq_slot_base();
}

// extract the fields of the microword at pc
void sgi_gr2_device::ge_decode(unsigned pc)
{
	u32 const *const d = &m_geucode[pc * 5];
	u32 const s = d[4];
	ge7_word &w = m_gedecode[pc];

	w.addr = u16(s);
	w.ctl = BIT(s, 22, 4);
	w.mem = BIT(s, 16, 6);
	w.aluop = dbits(d, D_ALUOP_HI, D_ALUOP_LO);
	w.alua = dbits(d, D_ALUA_HI, D_ALUA_LO);
	w.alub = dbits(d, D_ALUB_HI, D_ALUB_LO);
	w.alua_reg = dbits(d, D_ALUAR_HI, D_ALUAR_LO);
	w.alub_reg = dbits(d, D_ALUBR_HI, D_ALUBR_LO);
	w.mpyop = dbits(d, D_MPYOP_HI, D_MPYOP_LO);
	w.mpya = dbits(d, D_MPYA_HI, D_MPYA_LO);
	w.mpyb = dbits(d, D_MPYB_HI, D_MPYB_LO);
	w.mpya_reg = dbits(d, D_MPYAR_HI, D_MPYAR_LO);
	w.mpyb_reg = dbits(d, D_MPYBR_HI, D_MPYBR_LO);
	w.sel = dbits(d, D_SEL_HI, D_SEL_LO);
	w.d58 = dbits(d, 58, 58);
	w.sort = dbits(d, D_SORT_HI, D_SORT_LO);
	w.ram0a = dbits(d, D_RAM0A_HI, D_RAM0A_LO);
	w.ram1a = dbits(d, D_RAM1A_HI, D_RAM1A_LO);
	w.ram2a = dbits(d, D_RAM2A_HI, D_RAM2A_LO);
	w.regwe = dbits(d, D_REGWE_HI, D_REGWE_LO);
	w.regw = dbits(d, D_REGW_HI, D_REGW_LO);
	w.drive = dbits(d, D_DRIVE_HI, D_DRIVE_LO);
	w.ram0we = dbits(d, D_RAM0WE_HI, D_RAM0WE_LO);
	w.ram1we = dbits(d, D_RAM1WE_HI, D_RAM1WE_LO);
	w.ram2we = dbits(d, D_RAM2WE_HI, D_RAM2WE_LO);
	w.re3_group = dbits(d, D_RE3_GROUP_HI, D_RE3_GROUP_LO);
	w.re3_reg = dbits(d, D_RE3_REG_HI, D_RE3_REG_LO);
	w.store_reg = dbits(d, D_STREG_HI, D_STREG_LO);
	w.flags =
		(BIT(d[2], D_GBUS_RX1 - 64) ? ge7_word::RX1 : 0) |
		(BIT(d[2], D_GBUS_RX2 - 64) ? ge7_word::RX2 : 0) |
		(BIT(d[2], D_OLOAD - 64) ? ge7_word::OLOAD : 0) |
		(BIT(d[2], D_OMPY - 64) ? ge7_word::OMPY : 0) |
		(BIT(d[2], D_REG_BUS - 64) ? ge7_word::REGBUS : 0) |
		(BIT(d[2], D_RE3_STROBE - 64) ? ge7_word::RE3 : 0) |
		(BIT(d[2], D_REGSTORE - 64) ? ge7_word::REGST : 0) |
		(BIT(d[2], D_OUTCODE - 64) ? ge7_word::D83 : 0);

	unsigned const ctl = w.ctl, mem = w.mem, aop = w.aluop;
	bool const cond = ctl == GE7_CTL_JCD || ctl == GE7_CTL_CCALLD || ctl == GE7_CTL_JC || ctl == GE7_CTL_CCALL;
	bool const step = mem != GE7_MEM_RD && mem != GE7_MEM_PTR_BUS && !(mem >= GE7_MEM_BASE_ST && mem <= 0x10) && mem != GE7_MEM_FWAIT && mem != GE7_MEM_FSTART;
	unsigned plan = 0;
	if (mem == GE7_MEM_RD || (mem & 0x20))
		plan |= P_MEMRD;
	if (cond)
		plan |= P_COND;
	else if (BIT(w.sel, 5, 2) == 3)
		plan |= P_SPF;
	if ((w.alua == 0 || w.alub == 0 || w.ram0we) && w.sel != GE7_SPF_FLAGREG)
		plan |= P_RA0SLOT;
	if (ctl == GE7_CTL_JMPD || ctl == GE7_CTL_CALLD || ctl == GE7_CTL_JMP || ctl == GE7_CTL_CALL || ctl == GE7_CTL_RET || ctl == GE7_CTL_RETB)
		plan |= P_UNCOND;
	if (BIT(w.sort, 0, 2))
		plan |= P_SORTCTL;
	if (step)
		plan |= P_PTRSTEP;
	if (f_isfloat_op(aop))
		plan |= P_FLOATOP;
	if (aop == 4 || aop == 6)
		plan |= P_PASS;
	if (w.alua == 0 || w.alub == 0)
		plan |= P_RA0OP;
	// source 4 is the constant 2.0 on both ALU inputs (on the multiplier's
	// it is the bus)
	if (w.alua == 4)
		plan |= P_A2;
	if (w.alub == 4)
		plan |= P_B2;
	unsigned const ms = mem & 7;
	if (mem == GE7_MEM_PTR_BUS || mem == GE7_MEM_BASE_ST || mem == GE7_MEM_FADDR || mem == GE7_MEM_FCOUNT ||
			(step && ms != 6 && ms != 4 && ms != 5) || ctl == GE7_CTL_RETB)
		plan |= P_PTRBASE;
	// the operand sources (see ge_exec's src for the general path)
	ge7_state const &s0 = m_ge[0];
	auto at = [&s0](u32 const *p) { return u16(reinterpret_cast<u8 const *>(p) - reinterpret_cast<u8 const *>(&s0)); };
	auto opnd = [&](unsigned k, unsigned code, unsigned regi)
	{
		u8 d = OP_SLOW | OP_ALLSORT;
		u16 off = 0;
		switch (code)
		{
		case 0:
			if (w.sel != GE7_SPF_FLAGREG)
			{
				// the quad sort muxes the address, the triangle sort the source
				d = OP_RAM0 | OP_SORT1 | OP_SORT2;
				off = w.ram0a;
			}
			break;
		case 1: d = OP_STATE | OP_SORT2; off = at(&s0.ram2[0]) + 4 * w.ram2a; break;
		case 2: d = OP_STATE | OP_SORT2; off = at(&s0.ram1[0]) + 4 * w.ram1a; break;
		case 3: d = OP_STATE; off = at(&s0.reg[0]) + 4 * regi; break;
		case 4: case 5: d = OP_STATE; off = at(&s0.bus); break;
		case 6: d = OP_STATE; off = at(&s0.out); break;
		default: d = OP_STATE; off = at(&s0.mout); break;
		}
		w.opdesc[k] = d;
		w.opoff[k] = off;
	};
	opnd(0, w.alua, w.alua_reg);
	opnd(1, w.alub, w.alub_reg);
	opnd(2, w.mpya, w.mpya_reg);
	if (w.mpyb == 4 || w.mpyb == 5)
	{
		// the seed ROMs
		w.opdesc[3] = OP_SLOW | OP_ALLSORT;
		w.opoff[3] = 0;
	}
	else
		opnd(3, w.mpyb, w.mpyb_reg);

	// a plain word: sequencer control 0, no condition or sort function, no
	// sort control, receive or RE3 strobe, and a memory code that at most
	// reads shared RAM onto the bus (no store, the pointer stays)
	// a case ge_exec has no model for: listed at the first dispatch after
	// the microcode is loaded (ge_unhandled_list), and reported the first
	// time it runs (never a plain word)
	if ((VERBOSE & LOG_UNKNOWN) && !ge_unhandled(w).empty())
		plan |= P_UNK;
	if (ctl == GE7_CTL_CONT && !(plan & (P_COND | P_SPF | P_SORTCTL | P_UNK)) &&
			!(w.flags & (ge7_word::RX1 | ge7_word::RX2 | ge7_word::RE3)) &&
			(mem & 0x20) && ms == 6)
		plan |= P_PLAIN;
	w.plan = u16(plan);
}

/*
 * GE7 sequencer: run from pc until an end of routine (or a return with an
 * empty stack) and its trailing word have executed.
 */
void sgi_gr2_device::ge_tsort_restore(ge7_state &g)
{
	if (g.tsort_restore < 0)
		return;
	g.tsort = g.tsort_restore != 0;
	g.tsort_restore = -1;
	g.sort_mode = g.tsort ? 2 : g.qsort ? 1 : 0;
}

/*
 * A GE pass: one sequencer (in the HQ2) runs the routine at pc on the GEs of
 * a dispatch, as a SIMD machine. order is load order; its first GE is the
 * pass's head. Every microword reaches every GE7, and an active-GE mask
 * decides which execute it:
 *  - a conditional call runs its callee with the GEs whose condition holds
 *    (none: not taken), and its return restores the caller's mask (ctl b
 *    leaves its GEs annulled for the rest of the conditional chain);
 *  - a conditional jump goes where the executing GEs go (taken if any GE
 *    takes it);
 *  - a per-GE section (controls e ... f) runs its body once per masked GE,
 *    that GE alone, in GE order;
 *  - one GE drives the shared data bus (stores, the funnel, and the pointer
 *    and base the others follow): inside a section the section's GE,
 *    outside it the first executing GE from the one the HQ last loaded;
 *  - a GE outside the mask still drives the GE bus and takes its receives;
 *  - each GE's RE3 writes go to its own buffer, drained at the end in load
 *    order.
 * The GEs step each word in ring order from the head's successor, the head
 * last, so a GE passing on what it receives (a mesh swap's older vertex)
 * reaches its downstream neighbour in the same word.
 */
void sgi_gr2_device::ge_pass(u8 const *order, unsigned n, u16 pc)
{
	if (!n)
		return;
	if (m_ge_unk_pending)
		ge_unhandled_list();
	m_pass_on = true;
	m_pass_pc = pc;
	std::copy_n(order, n, m_pass_order);
	m_pass_n = n;
	m_pass_head = order[0];
	// the started GEs latch their live bits and clear SEEN / LIVE_NEXT
	u8 started = 0;
	for (unsigned k = 0; k < n; k++)
		started |= 1U << order[k];
	m_pass_in = started;
	m_pass_done = 0;
	m_ring_live = m_ring_livenext & started;
	m_ring_seen &= ~started;
	m_ring_livenext &= ~started;
	m_ring_keyed = false;
	m_pass_mask.clear();
	for (unsigned i = 0; i < ges(); i++)
		if (std::find(order, order + n, u8(i)) != order + n)
			m_pass_mask.push_back(u8(i));
	m_pass_frames.clear();
	m_pass_joins.clear();
	m_pass_pend = -1;
	m_pass_pend_mask = false;
	m_pass_pend_to.clear();
	m_pass_pend_movers.clear();
	m_pass_sec = false;
	m_pass_steps = 0;
	for (u8 const i : m_pass_mask)
	{
		ge7_state &g = m_ge[i];
		// the vertex sort mode lasts for the routine, and so does the
		// triangle sort's pair toggle (0x6b with D58): carried over, a second
		// run of the IDE SPFCOND routines read the other slot pair
		g.sort_mode = 0;
		g.vswap = 0;
		g.qsort = g.tsort = false;
		g.tsort_stack.clear();
		g.ptr_stack.clear();
		g.tsort_restore = -1;
		g.annul_ret = g.annul = false;
		g.cancel_latch = g.cancel = false;
		// a start clears the clip outcodes: the cmov routine 0x5f04 and the
		// lines 0x3802 and 0x3c02 latch and test them with no clear of their
		// own, and the cmov routine leaves them set when it skips a point
		g.cor = g.ccv = g.ccn = 0;
		g.cand = 0x3f;
		g.entry = true;
		g.secoff = 0;
		g.insec = false;
		g.stack.clear();
	}
	for (unsigned i = 0; i < ges(); i++)
		m_ge[i].re3buf.clear();
	ge_pass_loop();
}

// the pass word by word; a wait for the host's words (a funnel wait after a
// host-to-shared-RAM start) suspends it at the end of the word
void sgi_gr2_device::ge_pass_loop()
{
	u16 pc = m_pass_pc;
	int act[8] = {};
	u16 tgt[8] = {};
	bool first = true;
	for (;;)
	{
		m_seq_words++;
		if (++m_pass_steps > 1'000'000)
		{
			logerror("ge pass runaway at 0x%04x\n", pc);
			break;
		}
		if (!m_pass_joins.empty() && m_pass_pend < 0 && pc == m_pass_joins.back().pc && m_pass_frames.size() == m_pass_joins.back().depth)
		{
			// the GEs that jumped reach the fall-through: the waiting GEs
			// join them
			for (u8 const i : m_pass_joins.back().wait)
				if (std::find(m_pass_mask.begin(), m_pass_mask.end(), i) == m_pass_mask.end())
					m_pass_mask.push_back(i);
			std::sort(m_pass_mask.begin(), m_pass_mask.end());
			m_pass_joins.pop_back();
		}
		ge7_word const &w = m_gedecode[pc];
		u8 const ctl = w.ctl;
		ge_set const run = m_pass_mask;
		bool secstart = false;
		if (ctl == 0xe && !m_pass_sec && m_pass_mask.size() > 1 && m_pass_pend < 0)
		{
			// a per-GE section: the e word on every masked GE, then the body
			// once per GE
			m_pass_sec = true;
			m_pass_sec_order = m_pass_mask;
			m_pass_sec_i = 0;
			m_pass_sec_body = pc + 1;
			m_pass_sec_outer = m_pass_mask;
			secstart = true;
		}

		// the shared-bus driver
		int drv = run[0];
		if (!m_pass_sec || secstart)
		{
			for (unsigned k = 0; k < ges(); k++)
			{
				unsigned const i = (m_hq_lastload + k) % ges();
				if (std::find(run.begin(), run.end(), u8(i)) != run.end())
				{
					drv = i;
					break;
				}
			}
		}
		m_pass_drv = drv;
		// the bus belongs to the GE loaded last until the routine is over for
		// all: suspended, it leaves it to the running GEs, but once it has
		// come to its own end nobody stores any more
		if (m_pass_done && (!m_pass_sec || secstart))
		{
			unsigned owner = m_hq_lastload;
			while (!BIT(m_pass_in, owner))
				owner = (owner + 1) % ges();
			if (BIT(m_pass_done, owner))
				m_pass_drv = PASS_NO_DRIVER;
		}
		for (unsigned i = 0; i < ges(); i++)
			m_pass_snap[i] = m_ge[i].gbus[0];
		m_pass_run = 0;
		for (u8 const i : run)
			m_pass_run |= 1U << i;
		// the ring: only an executing GE drives it (a keep-flagged GE,
		// 0xea, stays transparent), and a GE that does not drive passes its
		// input straight on, so each GE's input is the nearest driving GE
		// upstream (itself when it drives alone); needed only by a word that
		// receives
		if (w.flags & (ge7_word::RX1 | ge7_word::RX2))
		{
			u8 drives = 0;
			for (u8 const i : run)
				if (!BIT(m_ge[i].cflags, 26))
					drives |= 1U << i;
			m_ring_none = !drives;
			m_ring_idle = false;
			if (!drives)
			{
				// only keep-flagged GEs run (the mesh flush): each takes the
				// slots of the nearest idle GE upstream; with one GE there is
				// none, and it keeps its own
				u8 idle = ((1U << ges()) - 1) & ~m_pass_run;
				for (unsigned i = 0; i < ges(); i++)
					if (BIT(m_ge[i].cflags, 26))
						idle &= ~(1U << i);
				if (idle)
				{
					m_ring_idle = true;
					m_ring_drives = 0;
					for (u8 const i : run)
					{
						unsigned u = i;
						do
							u = u ? u - 1 : ges() - 1;
						while (!BIT(idle, u));
						m_ring_up[i] = u;
					}
				}
			}
			// (the table changes only with the driving set)
			if (drives && drives != m_ring_drives)
			{
				m_ring_drives = drives;
				unsigned const n = ges();
				for (unsigned i = 0; i < n; i++)
				{
					unsigned u = i;
					do
						u = u ? u - 1 : n - 1;
					while (!BIT(drives, u));
					m_ring_up[i] = u;
				}
			}
		}

		if (run.size() == 1)
		{
			unsigned const i = run[0];
			tgt[i] = 0;
			act[i] = ge_step(w, i, pc, tgt[i]);
		}
		else
			ge_step_all(w, pc, act, tgt);
		// the GEs not executing still drive and receive the GE bus. A GE
		// outside the pass drives no GE of this pass (only executing GEs
		// drive the ring), so its drive is needed only from the pass's last
		// two words, for the next pass: ge_pass_end sets it
		bool const irx = w.flags & (ge7_word::RX1 | ge7_word::RX2);
		m_pass_wpc[0] = m_pass_wpc[1];
		m_pass_wpc[1] = pc;
		for (unsigned i = 0; i < ges(); i++)
		{
			if (BIT(m_pass_run, i))
				continue;
			if (!BIT(m_pass_in, i))
			{
				if (irx)
					ge_idle_rx(i, w);
				continue;
			}
			ge7_state &g = m_ge[i];
			u32 const dv = ge_drive(i, w);
			if (irx)
				ge_idle_rx(i, w);
			g.gbus[0] = g.gbus[1];
			g.gbus[1] = dv;
		}
		// the shared pointer and base are the driver's; a word that moves
		// neither leaves them as the last copy made them. GEs suspended at a
		// divergent jump keep the pointer and base they had at the split (the
		// sequencer's divergence register holds them with the resume address:
		// the swap save 0x2d02 with an open primitive, where the pointer's GE
		// stores its element from 0x2d57 and ends on the context's line words
		// while the others still store theirs from 0x2d19)
		if (first || (w.plan & P_PTRBASE))
		{
			u8 waiting = 0;
			for (pass_join const &j : m_pass_joins)
				for (u8 const i : j.wait)
					waiting |= 1U << i;
			for (unsigned i = 0; i < ges(); i++)
			{
				if (int(i) != drv && !BIT(waiting, i))
				{
					m_ge[i].ptr = m_ge[drv].ptr;
					m_ge[i].base = m_ge[drv].base;
				}
			}
		}
		first = false;

		if (secstart)
		{
			m_pass_mask = { m_pass_sec_order[0] };
			pc++;
		}
		else if (m_pass_pend >= 0)
		{
			// this word was a delay slot
			int const t = m_pass_pend;
			m_pass_pend = -1;
			if (t == 0x10000 && m_pass_joins.empty())
				break;
			if (t == 0x10000)
			{
				// the GEs that jumped ended: the waiting GEs go on from the
				// fall-through
				for (u8 const i : m_pass_mask)
					m_pass_done |= 1U << i;
				pc = m_pass_joins.back().pc;
				m_pass_mask = std::move(m_pass_joins.back().wait);
				m_pass_joins.pop_back();
			}
			else
			{
				for (u8 const i : m_pass_pend_movers)
				{
					ge7_state &g = m_ge[i];
					ge_tsort_restore(g);
					g.annul = g.annul_ret;
					g.annul_ret = false;
					ge_ram0_land(i);
				}
				pc = u16(t);
				if (m_pass_pend_mask)
					m_pass_mask = m_pass_pend_to;
			}
		}
		else if (ctl == 0xf && m_pass_sec)
		{
			if (++m_pass_sec_i < m_pass_sec_order.size())
			{
				m_pass_mask = { m_pass_sec_order[m_pass_sec_i] };
				pc = m_pass_sec_body;
			}
			else
			{
				m_pass_mask = m_pass_sec_outer;
				m_pass_sec = false;
				pc++;
			}
		}
		else
		{
			// control d re-enables the GEs suspended at a divergent jump here:
			// the explicit reconvergence of the clip loops (0x197e c, 0x197f
			// jump on the vertex's clip outcome, 0x199b d), before their loop
			// branch
			if (ctl == GE7_CTL_XD && !m_pass_joins.empty() && m_pass_joins.back().depth == m_pass_frames.size())
			{
				for (u8 const i : m_pass_joins.back().wait)
					if (std::find(m_pass_mask.begin(), m_pass_mask.end(), i) == m_pass_mask.end())
						m_pass_mask.push_back(i);
				std::sort(m_pass_mask.begin(), m_pass_mask.end());
				m_pass_joins.pop_back();
			}
			// the sequencer's decision from the GEs' own conditions
			ge_set taken;
			for (u8 const i : run)
				if (act[i] != 0)
					taken.push_back(i);
			bool const ccall = ctl == GE7_CTL_CCALLD || ctl == GE7_CTL_CCALL;
			bool const cond = ccall || ctl == GE7_CTL_JCD || ctl == GE7_CTL_JC;
			if (cond && ccall && !taken.empty() && taken.size() < run.size())
			{
				// a masked call: the callee runs with the GEs that take it
				int const a = act[taken[0]];
				m_pass_frames.push_back(m_pass_mask);
				if (a == 2)
				{
					m_pass_pend = tgt[taken[0]];
					m_pass_pend_mask = true;
					m_pass_pend_to = taken;
					m_pass_pend_movers = taken;
					pc++;
				}
				else
				{
					for (u8 const i : taken)
						ge_ram0_land(i);
					m_pass_mask = taken;
					pc = tgt[taken[0]];
				}
			}
			else if (cond && !taken.empty() && taken.size() < run.size())
			{
				// a divergent jump: the GEs that take it go on at the
				// target, the others wait at the fall-through until those
				// get there (or end)
				int const a = act[taken[0]];
				ge_set wait;
				for (u8 const i : run)
					if (!act[i])
						wait.push_back(i);
				if (a == 2)
				{
					m_pass_joins.push_back({ u16(pc + 2), std::move(wait), m_pass_frames.size() });
					m_pass_pend = tgt[taken[0]];
					m_pass_pend_mask = true;
					m_pass_pend_to = taken;
					m_pass_pend_movers = run;
					pc++;
				}
				else
				{
					m_pass_joins.push_back({ u16(pc + 1), std::move(wait), m_pass_frames.size() });
					for (u8 const i : taken)
						ge_ram0_land(i);
					m_pass_mask = taken;
					pc = tgt[taken[0]];
				}
			}
			else if (taken.empty())
				pc++;
			else
			{
				int const a = act[taken[0]];
				u16 t = tgt[taken[0]];
				bool setmask = false;
				ge_set after;
				if (ctl == GE7_CTL_CALLD || ctl == GE7_CTL_CALL || ccall)
				{
					m_pass_frames.push_back(m_pass_mask);
					if (ccall)
					{
						setmask = true;
						after = taken;
					}
				}
				else if ((ctl == GE7_CTL_RET || ctl == GE7_CTL_RETB) && a != 3 && !m_pass_frames.empty() &&
						!m_pass_joins.empty() && m_pass_joins.back().depth == m_pass_frames.size())
				{
					// GEs are still suspended inside the subroutine: their
					// path comes first, and all of them return at its end
					setmask = true;
					t = m_pass_joins.back().pc;
					after = std::move(m_pass_joins.back().wait);
					m_pass_joins.pop_back();
				}
				else if ((ctl == GE7_CTL_RET || ctl == GE7_CTL_RETB) && a != 3 && !m_pass_frames.empty())
				{
					setmask = true;
					after = m_pass_frames.back();
					m_pass_frames.pop_back();
				}
				if (a == 2 || a == 3)
				{
					m_pass_pend = (a == 3) ? 0x10000 : t;
					m_pass_pend_mask = setmask;
					m_pass_pend_to = after;
					m_pass_pend_movers = run;
					pc++;
				}
				else
				{
					for (u8 const i : run)
						ge_ram0_land(i);
					pc = t;
					if (setmask)
						m_pass_mask = after;
				}
			}
		}

		if (m_ge_stall)
		{
			m_ge_stall = false;
			m_ge_susp = true;
			m_pass_pc = pc;
			m_pass_drv = -1;
			return;
		}
	}
	ge_pass_end();
	// a wait in the routine's last word: only the HQ waits
	if (m_ge_stall)
	{
		m_ge_stall = false;
		m_ge_susp = true;
	}
}

// the end of a pass: every GE's held receives and pipelined RAM0 write land,
// the RE3 writes go out in load order, and the pass's GEs take their
// per-dispatch flags (GE conditions 0x20-0x3f)
void sgi_gr2_device::ge_pass_end()
{
	if (m_fin2_pass)
	{
		m_fin2_pass = false;
		m_hq[HQ_VERSION] |= STATUS_FIN2;
	}

	m_pass_drv = -1;
	m_pass_run = 0;
	// the GEs outside the pass: their GE bus as the pass's last two words
	// drove it (the words before are never read)
	for (unsigned i = 0; i < ges(); i++)
	{
		if (BIT(m_pass_in, i))
			continue;
		ge7_state &g = m_ge[i];
		if (m_pass_steps >= 2)
			g.gbus[0] = ge_drive(i, m_gedecode[m_pass_wpc[0]]);
		else if (m_pass_steps == 1)
			g.gbus[0] = g.gbus[1];
		if (m_pass_steps >= 1)
			g.gbus[1] = ge_drive(i, m_gedecode[m_pass_wpc[1]]);
	}
	for (unsigned i = 0; i < ges(); i++)
		ge_flush(i);
	m_pass_on = false;
	ge_re3_drain();
	for (unsigned k = 0; k < m_pass_n; k++)
		m_ge[m_pass_order[k]].cflags &= 0x80; // (flag 0x8f: only the HQ clears it)
}

// a GE outside the mask: it executes nothing but still drives the GE bus as
// the word's drive field says, from its own state, and takes the word's
// receives (held to the routine's end with D92)
inline u32 sgi_gr2_device::ge_drive(unsigned ge, ge7_word const &w) const
{
	ge7_state const &g = m_ge[ge];
	switch (w.drive)
	{
	case 1: return g.ram2[w.ram2a & 0x1f];
	case 2: return g.ram1[w.ram1a & 0x1f];
	case 3: return g.o;
	default: return m_ram0[ge * 256 + (w.ram0a & 0x7f)];
	}
}

// an idle GE's receives in a word that has them: its ring input (see
// ge_rx), held to the routine's end with D92 - except on a GE of a per-GE
// section waiting for its turn, which takes part in the routine: its live
// bit applies (relative lines, section 0x3c4e: the next GE's body reads what
// this GE's body sent it)
void sgi_gr2_device::ge_idle_rx(unsigned ge, ge7_word const &w)
{
	if (m_ring_none)
		return;
	ge7_state &g = m_ge[ge];
	unsigned const up = m_ring_up[ge];
	u32 const rx = m_pass_snap[up];
	u8 const tail = m_pass_order[m_pass_n - 1];
	bool const last = BIT(m_ring_drives, tail);
	bool const direct = m_pass_sec && BIT(m_ring_live, ge) && std::find(m_pass_sec_order.begin(), m_pass_sec_order.end(), u8(ge)) != m_pass_sec_order.end();
	for (unsigned r = 0; r < 2; r++)
	{
		bool const ram1 = r == 1;
		if (!(w.flags & (ram1 ? ge7_word::RX1 : ge7_word::RX2)))
			continue;
		unsigned const adr = (ram1 ? w.ram1a : w.ram2a) & 0x1f;
		u32 const v = (ram1 && BIT(m_ge[up].cflags, 1)) ? m_ge[up].ram1[adr] : rx;
		if (BIT(w.sort, 2) && !direct)
			g.deferred.emplace_back(ram1 ? 1 : 2, adr, !last ? v :
					(ram1 && BIT(m_ge[tail].cflags, 1)) ? m_ge[tail].ram1[adr] : m_pass_snap[tail]);
		else if (ram1)
			g.ram1[adr] = v;
		else
			g.ram2[adr] = v;
	}
}

// what an executing GE's GE-bus receive takes: its ring input, the bus of
// the nearest driving GE upstream two words earlier (a lone GE is its own);
// a sender flagged 0x89 (the mesh swap) drives its RAM1 where the word
// drives RAM2. When only GEs flagged 0xea (keep) run, nobody drives, and
// each takes the slot of the same address of the idle GE upstream: the mesh
// flush brings the pointer's GE the strip's previous vertices that way.
// Outside a pass a routine run alone hears itself
u32 sgi_gr2_device::ge_rx(unsigned ge, bool ram1, unsigned adr, u32 rx, unsigned up)
{
	ge7_state const &g = m_ge[ge];
	if (!m_pass_on)
		return (ram1 && BIT(g.cflags, 1)) ? g.ram1[adr] : rx;
	ge7_state const &u = m_ge[up];
	if (m_ring_none)
		return ram1 ? u.ram1[adr] : u.ram2[adr];
	return (ram1 && BIT(u.cflags, 1)) ? u.ram1[adr] : rx;
}

// a GE's RE3 write: held in its buffer in a pass of several GEs
void sgi_gr2_device::ge_re3(unsigned ge, u16 reg, u32 data)
{
	if (BIT(m_ge_mute, ge))
		return;
	if (m_pass_on && m_pass_n > 1)
		m_ge[ge].re3buf.emplace_back(reg, data);
	else
		ge_re3_out(reg, data);
}

void sgi_gr2_device::ge_re3_out(u16 reg, u32 data)
{
	if (reg == RE3_DMA_WORD)
		re3_dma_word(data);
	else if (reg == RE3_CANCELLED)
		re3_cancelled();
	else
		re3_write(reg, data);
}

// the buffered RE3 writes, in the pass's load order
void sgi_gr2_device::ge_re3_drain()
{
	for (unsigned k = 0; k < m_pass_n; k++)
	{
		ge7_state &g = m_ge[m_pass_order[k]];
		for (auto const &[reg, data] : g.re3buf)
			ge_re3_out(reg, data);
		g.re3buf.clear();
	}
}

// the host's words are in: the suspended pass goes on, then the HQ
void sgi_gr2_device::ge_resume()
{
	m_ge_susp = false;
	if (m_pass_on)
	{
		ge_pass_loop();
		if (m_ge_susp)
			return;
	}
	hq_run();
}

/*
 * Which GEs a start runs. The HQ keeps, per GE, whether its RAM0 holds data
 * not yet run (valid) and whether the pointer has stepped past it (closed),
 * and one dispatch register (an address, pending until a go takes it):
 *  - an HQ RAM0 write makes its GEs valid; a broadcast also closes them;
 *  - control 0x20 closes the valid GE it leaves, unless flag 0x88 marked it
 *    empty;
 *  - a dispatch arms the closed GEs, and tags the open one under the
 *    pointer: its close arms it;
 *  - the armed GEs start when a dispatch names another routine and when one
 *    of them is given new data;
 *  - command code 3 (0x1800) drops the dispatch: the armed GEs wait for the
 *    next one, and a condition flag written to one of them starts them too;
 *  - a go (0x400) starts the armed and closed GEs and the open one under
 *    the pointer (not while the vertex counter runs: its batch is still
 *    being loaded). With none of these it runs the GE just marked with 0x88
 *    if the pointer is still on it, else every GE after command code 2 or 3
 *    (0x1000, 0x1800), else the GE last written.
 * A start can suspend on a wait for the host's words, and the HQ word is then
 * executed again: the state changes before the GEs run.
 */
void sgi_gr2_device::hq_written(u8 mask, bool all)
{
	m_disp_last = (!all && !(mask & (mask - 1))) ? s8(m_hq_rot) : -1;
	// the attribute sequence's copies into the current slot are no new data:
	// the polygon end's sequence runs after its step to the next GE, which
	// must not run the end routine too
	if (m_hq_attr_run)
		return;
	m_disp_valid |= mask;
	m_disp_pad &= ~mask;
	if (all)
		for (unsigned i = 0; i < ges(); i++)
			if (!hq_listed(m_disp_closed, m_disp_nclosed, i) && !hq_listed(m_disp_armed, m_disp_narmed, i))
				m_disp_closed[m_disp_nclosed++] = i;
}

// a write to flag 0x88, which marks GEs empty; it does not reach the GEs
void sgi_gr2_device::hq_padded(u8 mask, bool on)
{
	m_disp_pad = on ? (m_disp_pad | mask) : (m_disp_pad & ~mask);
	m_disp_fresh = (on && !(mask & (mask - 1))) ? s8(m_hq_rot) : -1;
}

void sgi_gr2_device::hq_launch(u8 const *order, unsigned n, bool go, bool consume)
{
	if (consume)
		for (unsigned k = 0; k < n; k++)
		{
			m_disp_valid &= ~(1U << order[k]);
			m_disp_tagged &= ~(1U << order[k]);
		}
	// the empty mark lasts until its GE runs or is given data
	if (go)
		for (unsigned k = 0; k < n; k++)
			m_disp_pad &= ~(1U << order[k]);
	ge_pass(order, n, u16(m_disp_addr));
}

// start the armed GEs, if any; true when their pass waits for the host
bool sgi_gr2_device::hq_start_armed()
{
	if (m_disp_narmed)
	{
		u8 order[8];
		unsigned const n = std::exchange(m_disp_narmed, 0);
		std::copy_n(m_disp_armed, n, order);
		m_ge_mute = 0;
		hq_launch(order, n, false, true);
	}
	return m_ge_susp;
}

void sgi_gr2_device::hq_dispatch(u16 pc)
{
	m_disp_addr = pc;
	m_disp_pending = true;
	for (unsigned k = 0; k < m_disp_nclosed; k++)
		if (!hq_listed(m_disp_armed, m_disp_narmed, m_disp_closed[k]))
			m_disp_armed[m_disp_narmed++] = m_disp_closed[k];
	m_disp_nclosed = 0;
	m_disp_tagged = hq_listed(m_disp_armed, m_disp_narmed, m_hq_rot) ? 0 : (m_disp_valid & (1U << m_hq_rot));
	// MOVE source 4 counts the GEs from the rotator at the last dispatch
	// after a control 0x1000/0x800
	if (m_hq_bcast)
		m_hq_rotbase = m_hq_rot;
	m_hq_bcast = false;
	m_hq_slot_written = false;
	m_hq_disp = pc;
	m_hq_moved = false;
}

void sgi_gr2_device::hq_go(u32 w)
{
	if (!m_disp_pending)
		return;
	u8 order[8];
	unsigned n = m_disp_narmed;
	std::copy_n(m_disp_armed, n, order);
	for (unsigned k = 0; k < m_disp_nclosed; k++)
		if (!hq_listed(order, n, m_disp_closed[k]))
			order[n++] = m_disp_closed[k];
	if (BIT(m_disp_valid, m_hq_rot) && !hq_listed(order, n, m_hq_rot) && !m_hq_vc)
		order[n++] = m_hq_rot;
	bool consume = true;
	m_ge_mute = 0;
	if (!n)
	{
		// a start with the counter step (0x40) that finds no data: the GEs
		// run (they can store state) but draw nothing
		if (w & HQCTL_CTRSTEP)
			m_ge_mute = 0xff;
		if (m_disp_fresh == s8(m_hq_rot))
			order[n++] = m_hq_rot;
		else
		{
			consume = !m_hq_vc;
			if (m_disp_every)
				for (unsigned i = 0; i < ges(); i++)
					order[n++] = i;
			else
				order[n++] = (m_disp_last < 0) ? m_hq_rot : u8(m_disp_last);
		}
	}
	m_disp_narmed = m_disp_nclosed = 0;
	m_disp_pending = false;
	m_disp_fresh = -1;
	if (consume)
		for (unsigned k = 0; k < n; k++)
			m_disp_valid &= ~(1U << order[k]);
	m_disp_tagged = 0;
	hq_launch(order, n, true, consume);
}

// HQ registers 0x80-0xff are write-only ports into the GE's flag registers,
// a 0x20-word block per vertex slot s laid out like the GE's 0x7b
// addresses: 0x80 + 0x20s is byte s of the slot status (the slot's active
// attributes, MOVE source 3) and 0x88 + 0x20s + b is condition flag 8s + b
// (the per-dispatch flags, written ONE/ZERO); the IRIX microcode writes
// nothing else there
void sgi_gr2_device::hq_flag_write(u8 mask, unsigned dst, u32 v)
{
	unsigned const s = BIT(dst, 5, 2), o = dst & 0x1f;
	if (o != 0 && (o < 8 || o >= 0x10))
	{
		LOGMASKED(LOG_UNKNOWN, "hq 0x%04x: write 0x%x to 0x%03x\n", m_hq_pc, v, dst);
		return;
	}
	for (unsigned i = 0; i < ges(); i++)
	{
		if (!BIT(mask, i))
			continue;
		ge7_state &g = m_ge[i];
		if (o == 0)
			g.sflags = (g.sflags & ~(0xffU << (8 * s))) | ((v & 0xff) << (8 * s));
		else
		{
			unsigned const bit = 8 * s + (o & 7);
			g.cflags = (g.cflags & ~(1U << bit)) | ((v ? 1U : 0U) << bit);
		}
	}
}

// a slot-status MOVE (source 3 to flag port 0x80 + 0x20s): the active
// attributes into vertex slot s and the slot's status word
void sgi_gr2_device::hq_slot_status(u32 w)
{
	unsigned const dst = BIT(w, 5, 9);
	// the active attributes into the current vertex slot, as their
	// attribute routines would write it: every MOVE of an attribute
	// register to 0x120-0x13f in the routine of each active attribute, up to
	// its ending control bit 16. (A curve point, token 0x09b, names slot 1
	// with slot 0 current, and GE 0x3802 reads slot 0.) After an attribute
	// sequence in the same token, the slot dst names
	unsigned const slot = m_hq_attr_ran ? (dst & 0x60) : m_hq_rel;
	// the slot's status word: bit k = attribute k active (the
	// GE's conditions 0x40 + 8s + b; attributes 3 and 4, set
	// by the v3f vertices, have empty routines)
	u32 status = 0;
	for (unsigned k = 0; k < 16; k++)
		if (m_hq_ram[HQS_ACT_ATTR + k])
		{
			status |= 1U << k;
			// vertex slot 0 has the attribute now
			if (dst == HQS_SLOTFLAG)
				m_hq_ram[HQS_CUR_ATTR + k] = 0xffff;
		}
	u8 const tg = 1U << m_hq_rot;
	hq_flag_write(tg, dst, status);
	// it writes the GE's RAM0, as any data write: the GE is the one loaded
	// last
	hq_written(tg, false);
	m_hq_lastload = m_hq_rot;
	m_hq_bcast_open = false;
	for (unsigned k = 0; k < 16; k++)
	{
		if (!m_hq_ram[HQS_ACT_ATTR + k])
			continue;
		u16 a = m_hq[HQ_ATTRJMP + k] & 0x1fff;
		for (unsigned i = 0; i < 16; i++, a = (a + 1) & 0x1fff)
		{
			u32 const aw = m_hqucode[a];
			unsigned const acls = BIT(aw, 21, 3);
			if (acls == 4 && BIT(aw, 16))
				break;
			unsigned const as = BIT(aw, 0, 5), ad = BIT(aw, 5, 9);
			if ((acls == 2 || acls == 3) && as >= 16 && ad >= HQS_RAM0 && ad < HQS_ATTR)
				hq_ram0_write(tg, slot + ad - HQS_RAM0, m_hq_ram[HQS_ATTR + as - 16]);
		}
	}
}

// an HQ write into the RAM0 of the GEs in mask; a GE's first since it
// last ran sets its SEEN bit and samples its upstream GE's into LIVE_NEXT
// (consecutive writes of one address and value to several GEs, a
// broadcast, sample SEEN as it was before them)
void sgi_gr2_device::hq_ram0_write(u8 mask, unsigned a, u32 v)
{
	a &= 0xff;
	if (!m_ring_keyed || m_ring_keya != a || m_ring_keyv != v)
	{
		m_ring_keyed = true;
		m_ring_keya = a;
		m_ring_keyv = v;
		m_ring_snap = m_ring_seen;
	}
	for (unsigned i = 0; i < ges(); i++)
	{
		if (!BIT(mask, i))
			continue;
		m_ram0[i * 256 + a] = v;
		if (!BIT(m_ring_seen, i))
		{
			if (BIT(m_ring_snap, (i + ges() - 1) % ges()))
				m_ring_livenext |= 1U << i;
			m_ring_seen |= 1U << i;
		}
	}
}

// the GE rotator (several GEs): control 0x1000 / 0x800 are noted for the
// next dispatch, bit 1 resets it to GE 0, 0x20 steps to the next GE and
// sets the
// wrap status the per-GE loops test (IDE GECTR: CTL 0x20 + 0x40, then a
// jump while not wrapped)
void sgi_gr2_device::hq_rotator(u32 w)
{
	// the dispatch state (see hq_written)
	unsigned const code = BIT(w, 11, 2);
	if (code == 3)
	{
		// drops the dispatch; GEs already bound to it wait for the next one,
		// or for a write to one of them
		m_disp_pending = false;
		m_disp_tagged = 0;
	}
	if (w & HQCTL_GERESET)
	{
		m_disp_valid = m_disp_tagged = m_disp_pad = 0;
		m_disp_nclosed = m_disp_narmed = 0;
		m_disp_every = false;
		m_disp_last = -1;
	}
	if ((w & HQCTL_SETFIN2) && !(w & HQCTL_GO))
		m_disp_every = false;
	if (w & HQCTL_CTRSTEP)
		m_disp_fresh = -1;
	if ((w & HQCTL_GESTEP) && BIT(m_disp_valid & ~m_disp_pad, m_hq_rot)
			&& !hq_listed(m_disp_armed, m_disp_narmed, m_hq_rot) && !hq_listed(m_disp_closed, m_disp_nclosed, m_hq_rot))
	{
		if (BIT(m_disp_tagged, m_hq_rot) && m_disp_pending)
			m_disp_armed[m_disp_narmed++] = m_hq_rot;
		else
			m_disp_closed[m_disp_nclosed++] = m_hq_rot;
		m_disp_tagged &= ~(1U << m_hq_rot);
	}
	if (code >= 2)
		m_disp_every = true;

	if (w & (HQCTL_B11 | HQCTL_ALL))
		m_hq_bcast = true;
	if (w & HQCTL_GERESET)
	{
		m_ring_seen = m_ring_livenext = 0;
		// control bit 1 puts the rotator back at GE 0: the per-GE loops of
		// the diagnostics start with control 0x1f (IDE GECTR, ATTR visit
		// every GE from GE 0), the GE sync loop's tail has 0x403/0x603
		m_hq_rot = 0;
		m_hq_rotbase = 0;
		m_hq_wrapped = true;
	}
	// control bit 3 asks for a rewind of the GE pointer to GE 0 (not the
	// wrap status), done at the next start (0x400 / 0x800): the state tokens
	// end with 0x61d, start and rewind at once, so the next batch starts at
	// GE 0 - X pads its segment batches (start 0x0d) to a multiple of the GE
	// count, else the HQ pads the rest with zero segments drawn at the window
	// origin; the point and primitive tokens' 0x1c waits for their batch
	// start at the wrap, where the pointer is back at GE 0 already
	if (w & HQCTL_REWIND)
		m_hq_rewind = true;
	if ((w & (HQCTL_GO | HQCTL_B11)) && m_hq_rewind)
	{
		m_hq_rewind = false;
		m_hq_rot = 0;
		m_hq_rotbase = 0;
	}
	if (w & HQCTL_GESTEP)
	{
		m_hq_rot = (m_hq_rot + 1) % ges();
		m_hq_wrapped = m_hq_rot == 0;
	}
}

// the GE's flag registers, as special function 0x7b names them by the
// RAM0 address: 0x10 the mode flags (conditions 0x00-0x1f), 8 the
// condition flags (0x20-0x3f), 0 the slot status (0x40-0x5f)
u32 *sgi_gr2_device::ge_flag_reg(ge7_state &g, unsigned ram0a)
{
	switch (ram0a)
	{
	case 0x10: return &g.mflags;
	case 0x08: return &g.cflags;
	case 0x00: return &g.sflags;
	default: return nullptr;
	}
}

// a RAM0 write in a 0x7b word goes to that flag register, not to RAM0: the
// GE's initial mode flags (0x01140016) and each context restore, the
// lighting's lmcolor merge and the abort path's bit clear (condition
// flags), the slot-status update after lighting buffered vertices. Plain
// writes there are ordinary RAM0 (the lighting keeps temporaries in word 8)
void sgi_gr2_device::ge_ram0_commit(ge7_state &g, u32 *ram0)
{
	u32 *const r = (g.ram0_wreg >= 0) ? ge_flag_reg(g, g.ram0_wreg) : nullptr;
	if (r)
		*r = g.ram0_wv;
	else
		ram0[g.ram0_wa] = g.ram0_wv;
}

// a GE's pending RAM0 write lands now: a taken transfer lands it before the
// target word reads its operands (the line clipper 0x3a04 reads the clipped
// w its per-plane step wrote in a return's delay slot, 0x391c -> 0x3a35)
void sgi_gr2_device::ge_ram0_land(unsigned ge)
{
	ge7_state &g = m_ge[ge];
	if (g.ram0_wa >= 0)
	{
		ge_ram0_commit(g, &m_ram0[ge * 256]);
		g.ram0_wa = -1;
	}
}

// the cases of a word that ge_exec has no model for, decided from the word
// as ge_exec decides them: branch conditions, special functions, pointer
// updates, ALU ops (" condNN", " spfNN", " memNN", " aluopN")
std::string sgi_gr2_device::ge_unhandled(ge7_word const &w) const
{
	std::string out;
	unsigned const ctl = w.ctl, sel = w.sel, mem = w.mem, aop = w.aluop;
	bool const cond_ctl = ctl == GE7_CTL_JCD || ctl == GE7_CTL_CCALLD || ctl == GE7_CTL_JC || ctl == GE7_CTL_CCALL;
	if (cond_ctl)
	{
		bool const known = sel < GE7_COND_N ||
			(w.d58 && (sel == GE7_CLIP_CLIP || sel == GE7_CLIP_REJECT || sel == GE7_CLIP_INSIDE)) ||
			(sel <= 0x6b) || sel == 0x6f || sel == GE7_COND_T || sel == 0x78;
		if (!known)
			out += util::string_format(" cond%02x", sel);
	}
	else if (BIT(sel, 5, 2) == 3)
	{
		bool const known = sel == GE7_SPF_QLATCH || sel == GE7_SPF_TLATCH || sel == GE7_SPF_MFSET ||
			sel == GE7_SPF_MFCLR || sel == GE7_SPF_OUTMERGE || sel == GE7_SPF_FLAGREG ||
			(w.d58 && ((sel >= GE7_SPF_OUTCODE && sel <= GE7_SPF_OUTCODE + 5) || sel == GE7_SPF_OUTCLR || sel == GE7_SPF_PAIRTGL)) ||
			sel == GE7_SPF_CANCEL || sel == GE7_SPF_CANCELCLR ||
			(!w.d58 && sel >= GE7_COND_N && sel <= GE7_COND_NP) ||
			(w.d58 && (sel == GE7_CLIP_CLIP || sel == GE7_CLIP_REJECT || sel == GE7_CLIP_INSIDE)) ||
			// control/sync with no data effect seen
			(w.d58 && sel == 0x6c) || (!w.d58 && sel == 0x70);
		if (!known)
			out += util::string_format(" spf%02x", sel);
	}
	bool const step = mem != GE7_MEM_RD && mem != GE7_MEM_PTR_BUS && !(mem >= GE7_MEM_BASE_ST && mem <= 0x10) &&
		mem != GE7_MEM_FWAIT && mem != GE7_MEM_FSTART;
	if (step && ((mem & 7) == 4 || (mem & 7) == 5))
		out += util::string_format(" mem%02x", mem);
	bool const alu_known = (aop >= 3 && aop <= 15) || aop == 20 || aop == 22 || (aop >= 30 && aop <= 42) ||
		(aop >= 44 && aop <= 46) || (aop >= 48 && aop <= 57) || (aop >= 60 && aop <= 62);
	if (!alu_known)
		out += util::string_format(" aluop%u", aop);
	return out;
}

// the first dispatch after a microcode load: list the loaded words with
// unhandled cases (a load is many single-word writes; the PROM's memory
// test fills every word with patterns before it loads anything, so the
// list waits for code that runs)
void sgi_gr2_device::ge_unhandled_list()
{
	m_ge_unk_pending = false;
	unsigned loaded = 0, listed = 0;
	for (unsigned pc = 0; pc < m_ge_unk_new.size(); pc++)
	{
		if (!m_ge_unk_new[pc])
			continue;
		m_ge_unk_new[pc] = false;
		loaded++;
		if (m_gedecode[pc].plan & P_UNK)
		{
			listed++;
			LOGMASKED(LOG_UNKLIST, "ge unhandled 0x%04x:%s\n", pc, ge_unhandled(m_gedecode[pc]));
		}
	}
	LOGMASKED(LOG_UNKLIST, "ge microcode: %u words loaded, %u with unhandled cases\n", loaded, listed);
}

// an unhandled word runs: report it the first time
void sgi_gr2_device::ge_unhandled_run(unsigned ge, u16 pc)
{
	if (m_ge_unk_seen.size() <= pc)
		m_ge_unk_seen.resize(GE_UCODE_WORDS, false);
	if (!m_ge_unk_seen[pc])
	{
		m_ge_unk_seen[pc] = true;
		LOGMASKED(LOG_UNKNOWN, "ge%u 0x%04x: unhandled word runs:%s\n", ge, pc, ge_unhandled(m_gedecode[pc]));
	}
}

void sgi_gr2_device::ge_flush(unsigned ge)
{
	ge7_state &g = m_ge[ge];
	if (g.ram0_wa >= 0)
	{
		ge_ram0_commit(g, &m_ram0[ge * 256]);
		g.ram0_wa = -1;
	}
	for (auto const &[ram, a, v] : g.deferred)
	{
		if (ram == 2)
			g.ram2[a] = v;
		else
			g.ram1[a] = v;
	}
	g.deferred.clear();
}

/*
 * One GE7 microword. Returns 0 to continue, 1 to branch to target now, 2
 * to branch after one delay slot, 3 to end after one trailing word.
 *
 * Timing: ALU and multiplier read their operands in the word that names
 * them and present the result to the next word; conditions test the flags
 * of the word two before; O captures a result that RAM, shared-RAM, GE-bus
 * and RE3 writes see two words later. Operand source 4 is the internal
 * bus as last read from shared RAM. A register write takes the previous
 * word's ALU result, or with D72 its multiplier result.
 */
// one GE's step of the word w, which must be the caller's local copy: its
// fields are bytes, which may alias the GE state, so through a reference to
// the decoded table every store to the state would reload them
// Plain: the word is a plain one (P_PLAIN), and the parts a plain word
// leaves alone are compiled out
template <bool Plain>
ATTR_FORCE_INLINE inline int sgi_gr2_device::ge_exec(ge7_word const &w, unsigned ge, u16 pc, u16 &target)
{
	ge7_state &g = m_ge[ge];
	std::vector<u16> &stack = g.stack;
	u32 *const ram0 = &m_ram0[ge * 256];
	unsigned const plan = w.plan;

	unsigned const ctl = w.ctl;
	unsigned const mem = w.mem;
	u16 const addr = w.addr;
	if constexpr (!Plain)
		if (plan & P_UNK)
			ge_unhandled_run(ge, pc);

	// shared RAM onto the internal bus
	if (plan & P_MEMRD)
		g.bus = ge_mem((mem == GE7_MEM_RD) ? addr : g.ptr);

	unsigned const sort = w.sort;
	unsigned const ram0a = w.ram0a;
	unsigned const ram1a = w.ram1a;
	unsigned const ram2a = w.ram2a;

	// the sort unit is a mux in front of RAM0: under the quad sort every
	// RAM0 access (operands, register loads, writes, copies) takes the
	// latched quad bit (vertex pair swap) and the pair toggle; the IRIX
	// quad routine lights each vertex with slot-0 addresses and selects
	// the slot this way
	auto qmux = [&](unsigned a) -> unsigned
	{
		return (g.sort_mode == 1) ? (a ^ (g.qsam << 5) ^ g.vswap) : a;
	};

	auto src = [&](unsigned code, u32 regval, bool alu_a) -> u32
	{
		if (code <= 2 && g.sort_mode == 2)
		{
			// triangle sort (every operand): the three vertex sources
			// (RAM0, RAM2, RAM1) are read in order of the latched compares;
			// a vertex moved to another source is read there at the same
			// offset, RAM0 at the slot the compares read
			unsigned const t0 = BIT(g.tsam, 0), t1 = BIT(g.tsam, 1), t2 = BIT(g.tsam, 2);
			unsigned const rank[3] = { t1 + t2, (1 - t1) + t0, (1 - t2) + (1 - t0) };
			unsigned v = code;
			for (unsigned k = 0; k < 3; k++)
				if (rank[k] == code)
				{
					v = k;
					break;
				}
			unsigned const off = ((code == 0) ? ram0a : (code == 1) ? ram2a : ram1a) & 0x1f;
			if (v != code)
				return (v == 0) ? ram0[off | ((g.vbase == VBASE_SLOT1) ? (0x20U ^ g.vswap) : unsigned(g.vbase))] : (v == 1) ? g.ram2[off] : g.ram1[off];
			// the RAM0 vertex keeping its rank: at the slot the compares
			// read when they read RAM0 (the IRIX quad's triangles), else
			// at the word's own slot (IDE SPFCOND compares registers)
			if (v == 0 && g.vbase_op && g.vbase != VBASE_SLOT1)
				return ram0[(ram0a & 0x1f) | g.vbase];
			if (v == 0)
				return ram0[(ram0a & 0x1f) | ((ram0a & 0x60) ^ g.vswap)];
		}
		// special function 0x7b: the RAM0 operand is the flag register the
		// address names (the flag routines AND the mode flags with mask
		// words: 0xe1 the modes that need the general polygon path,
		// 0xe5/0xe6 backface/frontface); the IRIX microcode uses no other
		// address
		if (code == 0 && w.sel == GE7_SPF_FLAGREG)
		{
			u32 const *const r = ge_flag_reg(g, ram0a);
			return r ? *r : 0;
		}
		switch (code)
		{
		case 0: return ram0[qmux(ram0a)];
		case 1: return g.ram2[ram2a];
		case 2: return g.ram1[ram1a];
		case 3: return regval;
		case 4: case 5: return g.bus;
		case 6: return g.out;
		default: return g.mout;
		}
	};

	// an operand by its decoded source (k: ALU A, ALU B, multiplier A, B):
	// a direct load unless this GE's sort mode remaps it
	auto opnd = [&](unsigned k, unsigned code, unsigned regi, bool alu_a) -> u32
	{
		unsigned const d = w.opdesc[k];
		if (!BIT(d, 4 + g.sort_mode))
		{
			switch (d & 3)
			{
			case OP_STATE: return *reinterpret_cast<u32 const *>(reinterpret_cast<u8 const *>(&g) + w.opoff[k]);
			case OP_RAM0: return ram0[w.opoff[k]];
			default: break;
			}
		}
		return src(code, g.reg[regi], alu_a);
	};

	// ALU
	unsigned const aop = w.aluop;
	u32 a = (plan & P_A2) ? 0x40000000 : opnd(0, w.alua, w.alua_reg, true);
	u32 b = (plan & P_B2) ? 0x40000000 : opnd(1, w.alub, w.alub_reg, false);
	// (the constant 2.0, ge_plan's P_A2 and P_B2: the reciprocals' 2 - x * y,
	// the origin of the RE3's float coordinates, and as an integer source:
	// FIXB gives 2, the line command, and a shift right by 30 gives 1)
	unsigned const sel = w.sel;
	u32 r = a;
	int nin = -1;
	bool p = false;
	switch (aop)
	{
	case 3: case 8: case 9: // FADD, FSUB, FRSUB
		if (f_special(a) || f_special(b))
			r = 0x7fc00000;
		else if (aop == 3)
			r = f_result(f_value(a) + f_value(b));
		else if (aop == 8)
			r = f_result(f_value(a) - f_value(b));
		else
			r = f_result(f_value(b) - f_value(a));
		break;
	case 4: r = a; break;                                    // FPASSA
	case 5: r = a ^ 0x80000000; nin = a >> 31; break;        // FNEGA
	case 6: r = b; p = true; break;                          // FPASSB
	case 7: r = b ^ 0x80000000; nin = b >> 31; p = true; break;
	case 10: case 11: case 30: case 31:                      // FMIN, FMAX, FMINABS, FMAXABS
		{
			// a denormal operand is ordered by its raw sign and magnitude
			// bits, not flushed to zero: the large-polygon edge pass
			// (0x207f) counts its vertices with FMIN on small integers
			// (denormal floats) and leaves its loop on which operand passed
			bool const den_a = !(a & 0x7f800000) && (a & 0x007fffff);
			bool const den_b = !(b & 0x7f800000) && (b & 0x007fffff);
			double qa, qb;
			if ((den_a || den_b) && !f_special(a) && !f_special(b))
			{
				qa = double(a & 0x7fffffff);
				qb = double(b & 0x7fffffff);
				if (aop < 30)
				{
					if (BIT(a, 31)) qa = -qa;
					if (BIT(b, 31)) qb = -qb;
				}
			}
			else
			{
				qa = f_special(a) ? 0.0 : f_value(a);
				qb = f_special(b) ? 0.0 : f_value(b);
				if (aop >= 30)
				{
					qa = std::fabs(qa);
					qb = std::fabs(qb);
				}
			}
			// equal floats pass B (the quad lighting picks a vertex slot
			// with FMIN(2.0, 2.0), 0x4204, against FMIN(0.0, 2.0)), equal
			// raw values A (the edge pass's loop ends on that)
			bool const tie = qa == qb && !den_a && !den_b;
			p = tie || ((aop == 10 || aop == 30) ? (qb < qa) : (qb > qa));
			r = p ? b : a;
		}
		break;
	case 12: r = f_result(double(s32(a))); break;            // FLOATA
	case 13: r = f_result(double(s32(b))); p = true; break;  // FLOATB
	case 14: case 15:                                        // FIXA, FIXB
		{
			double const q = f_special(aop == 14 ? a : b) ? 0.0 : f_value(aop == 14 ? a : b);
			double const t = std::trunc(q);
			s32 const v = (t >= 2147483647.0) ? 0x7fffffff : (t <= -2147483648.0) ? s32(0x80000000) : s32(t);
			r = u32(v);
			p = aop == 15;
		}
		break;
	case 20: r = a & 0x7fffffff; nin = a >> 31; break;       // FABSA
	case 22: r = b & 0x7fffffff; nin = b >> 31; p = true; break;
	case 32: r = ~a; break;
	case 33: r = a & b; break;
	case 34: r = a | b; break;
	case 35: r = a ^ b; break;
	case 36: r = a & ~b; break;
	case 37: r = ~a & b; break;
	case 38: r = a | ~b; break;
	case 39: r = ~a | b; break;
	case 40: r = a + b; break;
	case 41: r = a - b; break;
	case 42: r = b - a; break;
	case 44: r = a >> (b & 31); break;                       // SLRREG
	case 45: r = u32(s32(a) >> (b & 31)); break;             // SARREG
	case 46: r = a << (b & 31); break;                       // SLLREG
	case 48: case 49: case 50: case 51:                      // IMIN, IMINABS, IMAX, IMAXABS
		{
			s64 va = s32(a), vb = s32(b);
			if (aop == 49 || aop == 51)
			{
				va = std::abs(va);
				vb = std::abs(vb);
			}
			p = (aop <= 49) ? (vb < va) : (vb > va);
			// the ABS forms give the magnitude, with N from the chosen
			// operand's sign as in IABSA (the IRIX line set-up takes its
			// Bresenham step from IMINABS of dx and dy; the IDE condition
			// test wants N)
			r = p ? b : a;
			if (aop == 49 || aop == 51)
			{
				nin = r >> 31;
				r = u32(p ? vb : va);
			}
		}
		break;
	case 52: r = a; break;
	case 53: r = u32(-s32(a)); nin = a >> 31; break;
	case 54: r = u32(std::abs(s32(a))); nin = a >> 31; break;
	case 55: r = b; p = true; break;
	case 56: r = u32(-s32(b)); nin = b >> 31; p = true; break;
	case 57: r = u32(std::abs(s32(b))); nin = b >> 31; p = true; break;
	case 60: r = a >> BIT(sel, 0, 5); break;                 // SLRBR
	case 61: r = u32(s32(a) >> BIT(sel, 0, 5)); break;       // SARBR
	case 62: r = a << BIT(sel, 0, 5); break;                 // SLLBR
	default:
		break;
	}
	bool const fz = (plan & P_FLOATOP) ? !(r & 0x7fffffff) : !r;
	bool const fn = (nin >= 0) ? nin : BIT(r, 31);

	// multiplier; B sources 4 and 5 are the seed ROMs, indexed by the B
	// register port
	unsigned const mop = w.mpyop;
	u32 const ma = opnd(2, w.mpya, w.mpya_reg, false);
	unsigned const mbsel = w.mpyb;
	u32 const mreg = g.reg[w.mpyb_reg];
	u32 mb;
	if (mbsel == 4)
		mb = (mreg & 0x80000000) | (((253 - BIT(mreg, 23, 8)) & 0xff) << 23) | (u32(seed_rcp[BIT(mreg, 16, 7)]) << 16);
	else if (mbsel == 5)
		mb = (mreg & 0x80000000) | (((190 - (BIT(mreg, 23, 8) + 1) / 2) & 0xff) << 23) | (u32(seed_rsq[BIT(mreg, 17, 7)]) << 16);
	else
		mb = opnd(3, mbsel, w.mpyb_reg, false);
	u32 m;
	bool mz;
	switch (mop)
	{
	case 0: m = u32(s32(ma) * s32(mb)); mz = !m; break;      // IMPY
	case 1:                                                  // FMPY
		m = (f_special(ma) || f_special(mb)) ? 0x7fc00000 : f_result(f_value(ma) * f_value(mb));
		mz = !(m & 0x7fffffff);
		break;
	case 2: m = ma; mz = !m; break;                          // MPASSA
	default: m = mb; mz = !m; break;                         // MPASSB
	}
	bool const mn = BIT(m, 31);

	// conditions test the flags of the word two before
	u8 const ft = g.pipe[0].flags;
	bool const cond_ctl = plan & P_COND;
	bool take = false;
	if (Plain || !(plan & (P_COND | P_SPF)))
	{
		// neither a condition nor a sort-hardware function
	}
	else if (cond_ctl && g.annul)
	{
		// returned to by ctl b: not taken
	}
	else if (cond_ctl && g.entry && sel >= GE7_COND_N)
	{
		// the first word of a dispatched routine: the flag conditions
		// (0x60-0x7f, 'always' 0x77 included) have nothing in the condition
		// pipeline yet and are not taken (the lighting property switch
		// 0x3d4e starts with a jump to its end on 0x77)
	}
	else if (cond_ctl && sel < GE7_COND_N)
	{
		// a bit of a flag register, D58 set testing it set and clear
		// testing it clear: 0x00-0x1f the mode flags; 0x20-0x3f the
		// condition flags, bit 8s + b = the HQ's per-dispatch flag 0x88 +
		// 0x20s + b (the strip routines' per-vertex 0x89, 0x8c, 0x8e; the
		// polygon path's 0xaa) and the lighting's lmcolor bits 13-20;
		// 0x40-0x5f the slot status, byte s = the active attributes when
		// slot s was loaded (HQ 0x80 + 0x20s: bit 1 a normal, bit 3 a v3f
		// vertex), bit 2 once the GE has lit a buffered vertex
		u32 const reg = (sel < GE7_COND_CFLAG) ? g.mflags : (sel < GE7_COND_SLOT) ? g.cflags : g.sflags;
		take = BIT(reg, sel & 31) == w.d58;
	}
	else if (cond_ctl && w.d58 && (sel == GE7_CLIP_CLIP || sel == GE7_CLIP_REJECT || sel == GE7_CLIP_INSIDE))
	{
		// clip tests on the outcodes since the last clear: 0x69 every
		// vertex inside (draw), 0x66 some vertex outside (clip), 0x67 all
		// outside one plane (reject: every clipper 0x66 leads to tests it
		// first)
		if (sel == GE7_CLIP_INSIDE)
			take = g.cor == 0;
		else if (sel == GE7_CLIP_CLIP)
			take = g.cor != 0;
		else
			take = g.cand != 0;
	}
	else if (cond_ctl)
	{
		switch (sel)
		{
		case GE7_COND_N: take = ft & F_N; break;
		case 0x61: take = ft & (F_N | F_Z); break;
		case GE7_COND_Z: take = ft & F_Z; break;
		case GE7_COND_NN: take = !(ft & F_N); break;
		case GE7_COND_NZ: // greater than zero: the IRIX dash loop counts down to 0
			// and must also end for the zero-length dash X sends after every
			// dashed line (count -1); the IDE condition tests pass either way
			take = !(ft & (F_Z | F_N));
			break;
		case 0x65: take = ft & F_MN; break; // the wide-line loops: the width left, doubled, negative for an odd width
		case 0x66: take = ft & (F_MN | F_MZ); break;
		case 0x67: take = ft & F_MZ; break;
		case GE7_COND_NMN: take = !(ft & F_MN); break;
		case GE7_COND_NMZ: take = !(ft & F_MZ); break;
		case 0x6a: take = ft & F_P; break;
		case GE7_COND_NP: take = !(ft & F_P); break;
		case 0x6f: take = !(ft & F_Z); break; // not zero (the large polygon path's per-GE section)
		case 0x78:
			// a mesh swap (condition flag 1, HQ 0x89) with the downstream GE
			// outside the pass: the vertex routines forward the older vertex
			// (RAM1) to it through the GE bus (0x7625 -> 0x7742 and the
			// like), so the idle GE holds it for its next vertex
			{
				unsigned const dn = (ge + 1) % ges();
				take = BIT(m_ge[ge].cflags, 1) && m_pass_on && dn != ge && !BIT(m_pass_run, dn);
			}
			break;
		case GE7_COND_T: take = true; break;
		default:
			break;
		}
	}
	else if (BIT(sel, 5, 2) == 3)
	{
		// sort hardware: latch the pass flag of the word two before
		// (the triangle latch keeps the RAM0 slot register as of that
		// word); 0x6b with D58 toggles the RAM0 slot pair (slot 1 <-> 3)
		// for the next triangle of a quad
		if (sel == GE7_SPF_QLATCH)
			g.qsam = (ft & F_P) ? 1 : 0;
		else if (sel == GE7_SPF_TLATCH)
		{
			g.tsam = ((g.tsam >> 1) | ((ft & F_P) ? 4 : 0)) & 7;
			// the RAM0 vertex: the slot the compare read; after a pass
			// (FPASSA/FPASSB, the outline loops' constant selections)
			// slot 1 with the pair toggle
			g.vbase = g.pipe[0].pass ? VBASE_SLOT1 : g.pipe[0].slot;
			g.vbase_op = g.pipe[0].ra0op;
		}
		else if (sel == GE7_SPF_MFSET || sel == GE7_SPF_MFCLR)
		{
			// mode flags: 0x79 sets, 0x7a clears flag 8g + b, named by the
			// RAM0 address 0x10 + 0x20g + b (polymode sets 0x11, 0x13, 0x17)
			unsigned const f = BIT(ram0a, 5, 2) * 8 + BIT(ram0a, 0, 3);
			g.mflags = (sel == GE7_SPF_MFSET) ? (g.mflags | (1U << f)) : (g.mflags & ~(1U << f));
		}
		else if (sel >= GE7_SPF_OUTCODE && sel <= GE7_SPF_OUTCODE + 5 && w.d58)
		{
			// clip outcode bit sel - 0x60 of the current vertex: the sign
			// of the word two before (w - x, w + x, w - y, w + y, w - z,
			// w + z); six latches close a vertex
			g.ccv |= ((ft & F_N) ? 1 : 0) << (sel - 0x60);
			if (++g.ccn == 6)
			{
				g.cor |= g.ccv;
				g.cand &= g.ccv;
				g.ccv = g.ccn = 0;
			}
		}
		else if (sel == GE7_SPF_OUTMERGE)
		{
			// merge the word this one drives onto the bus into the
			// outcodes: a stored vertex's outcode word (RAM2 / RAM1 0x18 in
			// the strip vertex), so the strip's clip test sees the whole
			// triangle. A polygon of more than four vertices keeps the word
			// of its first ones in shared RAM the same way
			u32 const v = (w.drive == 1) ? g.ram2[w.ram2a] : (w.drive == 2) ? g.ram1[w.ram1a] : g.o;
			g.cor |= v & 0x3f;
			g.cand &= BIT(v, 6, 6);
		}
		else if (sel == GE7_SPF_OUTCLR && w.d58)
		{
			// start of a transform: clear the outcodes
			g.cor = g.ccv = g.ccn = 0;
			g.cand = 0x3f;
		}
		else if (sel == GE7_SPF_PAIRTGL && w.d58)
			g.vswap ^= 0x40;
		// a condition latched (0x60-0x6b as in a branch, or a clip test),
		// and applied by 0x7d: while it holds, this GE's RE3 commands are
		// cancelled, to the routine's end or the next 0x7d. So a routine
		// drops a primitive without a branch: a point outside (0x351d), a
		// dash that is off (0x7c27), a line rejected by the clipper (0x391d
		// latches a constant true and returns to it). 0x7e clears the latch
		else if (sel == GE7_SPF_CANCEL && !w.d58)
			g.cancel = g.cancel_latch;
		else if (sel == GE7_SPF_CANCELCLR && !w.d58)
			g.cancel_latch = false;
		else if (w.d58 && (sel == GE7_CLIP_CLIP || sel == GE7_CLIP_REJECT || sel == GE7_CLIP_INSIDE))
			g.cancel_latch = (sel == GE7_CLIP_INSIDE) ? (g.cor == 0) : (sel == GE7_CLIP_CLIP) ? (g.cor != 0) : (g.cand != 0);
		else if (!w.d58 && sel >= GE7_COND_N && sel <= GE7_COND_NP)
			switch (sel)
			{
			case GE7_COND_N: g.cancel_latch = ft & F_N; break;
			case 0x61: g.cancel_latch = ft & (F_N | F_Z); break;
			case GE7_COND_Z: g.cancel_latch = ft & F_Z; break;
			case GE7_COND_NN: g.cancel_latch = !(ft & F_N); break;
			case GE7_COND_NZ: g.cancel_latch = !(ft & (F_N | F_Z)); break;
			case 0x65: g.cancel_latch = ft & F_MN; break;
			case 0x66: g.cancel_latch = ft & (F_MN | F_MZ); break;
			case 0x67: g.cancel_latch = ft & F_MZ; break;
			case GE7_COND_NMN: g.cancel_latch = !(ft & F_MN); break;
			case GE7_COND_NMZ: g.cancel_latch = !(ft & F_MZ); break;
			case 0x6a: g.cancel_latch = ft & F_P; break;
			default: g.cancel_latch = !(ft & F_P); break;
			}
	}
	// the RAM0 slot register: the slot of the last RAM0 access, an ALU
	// operand read or a write (not a 0x7b flag-register access), as
	// accessed: with the pair toggle under the triangle sort (the
	// polymode edge loop latches its compares while it loads each vertex
	// into slot 1), through the quad mux under the quad sort (the IRIX
	// quad's compares read the swapped pair)
	if (plan & P_RA0SLOT)
		g.ra0slot = ((g.sort_mode == 1) ? qmux(ram0a) : (ram0a ^ ((g.sort_mode == 2) ? g.vswap : 0))) & 0x60;
	// a return by ctl b annuls every conditional call or jump after it
	// until the next unconditional transfer (jump, call or return) or the
	// routine's end: the abort idiom (the draw and the clip call after it),
	// the annul-only routine 0x5e02, and the line routine's first vertex
	// (0x3893), which then runs straight to its end without the wide-line
	// passes and their stipple-position update (that update stores the
	// length of the move from the previous point unconditionally: the
	// skip at 0x3b5d tests the constant 0 at 0x40)
	if (!Plain && g.annul && (plan & P_UNCOND))
		g.annul = false;
	g.entry = false;
	// sort controls, two latches for the routine: D90 selects the quad
	// sort and ends a triangle sort, D91 toggles the triangle sort (on/off
	// pairs); the triangle sort wins while on, then the quad sort applies
	// again (the lighting entries turn the triangle sort on, then select
	// the quad sort for the lighting itself)
	if (!Plain && (plan & P_SORTCTL))
	{
		if (BIT(sort, 0))
		{
			g.qsort = true;
			g.tsort = false;
		}
		if (BIT(sort, 1))
			g.tsort = !g.tsort;
		g.sort_mode = g.tsort ? 2 : g.qsort ? 1 : 0;
	}

	// writes, at the end of the word
	// with D83 the word's writes take the outcodes so far instead of O: OR
	// in bits 5-0 (the clipper's plane mask), AND in bits 11-6
	u32 const ov = (w.flags & ge7_word::D83) ? (u32(g.cor | g.ccv) | (u32(g.ccn ? (g.cand & g.ccv) : g.cand) << 6)) : g.o;
	// shared-RAM store data: O, or with D88 the register D[19:16]
	u32 const sv = (w.flags & ge7_word::REGST) ? g.reg[w.store_reg] : ov;
	u32 dv = 0;
	switch (w.drive)
	{
	case 1: dv = g.ram2[ram2a]; break;
	case 2: dv = g.ram1[ram1a]; break;
	case 3: dv = ov; break;
	default:
		// undriven, the bus carries RAM0 at the word's address (the strip
		// vertex 0x7602 copies its new vertex from RAM0 slot 1 into RAM2
		// with receives two words later)
		dv = ram0[ram0a];
		break;
	}
	// under the triangle sort an O write to RAM2 or RAM1 goes where a read
	// of that source would come from (RAM0 writes take the delayed path,
	// which bypasses the sort)
	auto sorted = [&](unsigned code, unsigned off) -> u32 &
	{
		if (g.sort_mode == 2)
		{
			unsigned const t0 = BIT(g.tsam, 0), t1 = BIT(g.tsam, 1), t2 = BIT(g.tsam, 2);
			unsigned const rank[3] = { t1 + t2, (1 - t1) + t0, (1 - t2) + (1 - t0) };
			for (unsigned v = 0; v < 3; v++)
				if (rank[v] == code)
				{
					if (v == code)
						break;
					off &= 0x1f;
					return (v == 0) ? ram0[off | ((g.vbase == VBASE_SLOT1) ? (0x20U ^ g.vswap) : unsigned(g.vbase))] : (v == 1) ? g.ram2[off] : g.ram1[off];
				}
		}
		return (code == 1) ? g.ram2[off] : g.ram1[off];
	};
	switch (w.regwe)
	{
	case 1: g.reg[w.regw] = ram0[qmux(ram0a)]; break; // the IRIX vertex transform loads x y z w
	case 2: g.reg[w.regw] = ov; break;
	case 3: g.reg[w.regw] = (w.flags & ge7_word::REGBUS) ? g.mout : g.out; break;
	}
	// a RAM0 write lands after the next word has read its operands (the
	// X glyph rows and lit strips read the old word in the next word), or
	// before a taken transfer's target word (ge_ram0_land)
	if (g.ram0_wa >= 0)
	{
		ge_ram0_commit(g, ram0);
		g.ram0_wa = -1;
	}
	// write codes 1 and 2 copy one RAM into another, as the drive codes:
	// RAM0 = RAM2 / RAM1, RAM2 = RAM0 / RAM1, RAM1 = RAM0 / RAM2 (the IRIX
	// quad strip copies its previous-vertex slots into RAM0 for the clipper;
	// the line clipper's interpolation 0x3926 saves the previous vertex's z,
	// w and colours in RAM2, as the words that write RAM1 can't read it)
	switch (w.ram0we)
	{
	case 1: ram0[ram0a] = g.ram2[ram2a]; break;
	case 2: ram0[ram0a] = g.ram1[ram1a]; break;
	case 3:
		g.ram0_wa = qmux(ram0a);
		g.ram0_wv = ov;
		g.ram0_wreg = (w.sel == GE7_SPF_FLAGREG) ? int(ram0a) : -1;
		break;
	}
	switch (w.ram2we)
	{
	case 1: g.ram2[ram2a] = ram0[qmux(ram0a)]; break;
	case 2: g.ram2[ram2a] = g.ram1[ram1a]; break;
	case 3: sorted(1, ram2a) = ov; break;
	}
	switch (w.ram1we)
	{
	case 1: g.ram1[ram1a] = ram0[qmux(ram0a)]; break; // the IRIX quad routine copies slot 2 here
	case 2: g.ram1[ram1a] = g.ram2[ram2a]; break;
	case 3: sorted(2, ram1a) = ov; break;
	}
	// GE-bus receive: what the nearest driving GE upstream (a lone GE is its
	// own) drove two words before, see ge_rx. D92 latches it and writes it
	// at the end of the routine (IDE SPFCOND VPSAM; the strip clipper uses
	// the previous-vertex slots as scratch meanwhile); on a GE whose live
	// bit is set (hq_ram0_write) it is visible at once as well
	if constexpr (!Plain)
	{
		// (no ring input: no GE drives it this word)
		if ((w.flags & (ge7_word::RX1 | ge7_word::RX2)) && !(m_pass_on && m_ring_none && !m_ring_idle))
		{
			unsigned const up = m_ring_up[ge];
			u32 const rx = m_pass_on ? m_pass_snap[up] : g.gbus[0];
			// what a latched receive leaves at the end is the vertex of the
			// pass's last GE, in every GE: the next batch may go on from any
			u8 const tail = m_pass_on ? m_pass_order[m_pass_n - 1] : 0;
			bool const last = m_pass_on && !m_ring_none && BIT(m_ring_drives, tail);
			// D92: also visible at once when this GE's live bit is set
			bool const direct = m_pass_on && BIT(m_ring_live, ge);
			if (w.flags & ge7_word::RX2)
			{
				u32 const v = ge_rx(ge, false, ram2a, rx, up);
				if (BIT(sort, 2))
					g.deferred.emplace_back(2, ram2a, last ? ge_rx(ge, false, ram2a, m_pass_snap[tail], tail) : v);
				if (!BIT(sort, 2) || direct)
					g.ram2[ram2a] = v;
			}
			if (w.flags & ge7_word::RX1)
			{
				u32 const v = ge_rx(ge, true, ram1a, rx, up);
				if (BIT(sort, 2))
					g.deferred.emplace_back(1, ram1a, last ? ge_rx(ge, true, ram1a, m_pass_snap[tail], tail) : v);
				if (!BIT(sort, 2) || direct)
					g.ram1[ram1a] = v;
			}
		}
	}
	g.gbus[0] = g.gbus[1];
	g.gbus[1] = dv;

	// a per-GE section (sequencer controls e ... f): the pass runs its body
	// once per GE, and the shared pointer carries on from one GE to the next
	// by itself (IDE GESHRAM: GE n's id at GE_STATUS + MAXCONS + n; GEBUS:
	// GE n's ten words at + 10n)
	if (!Plain && ctl == 0xe)
	{
		g.insec = true;
		g.secoff = 0;
	}
	// shared-RAM write and pointer update; codes 0x03-0x05 and 0x34/0x35
	// drive the shared-RAM <-> RE3 data funnel instead
	if constexpr (!Plain)
	{
		if (mem == GE7_MEM_FCOUNT)
		{
			// the count word steps the pointer too (GL's pixel write, token
			// 0x0b5, reads the window's y origin from the context word after
			// its x origin)
			if (ge_drives(ge))
				m_funnel_count = sv;
			g.ptr++;
		}
		else if (mem == 0x03 || mem == GE7_MEM_FADDR)
		{
			// 0x03 is relative to the base (the current context's slot), as the
			// read codes 0x01/0x31 are: the context save and restore copy words
			// 1 up of the slot; 0x04 is an address by itself
			if (ge_drives(ge))
				m_funnel_addr = (mem == 0x03) ? (g.base + sv) & 0xffff : sv;
			// 0x04 also steps the pointer (GL's large read, token 0x0ac,
			// reaches the context's 3.07 word past the one it addressed)
			if (mem == GE7_MEM_FADDR)
				g.ptr++;
		}
		else if (mem == GE7_MEM_FSTART && ge_drives(ge))
		{
			// S[2] the HQ context: S[3] its dump into shared RAM, else its load
			// (S[1] the shared-RAM funnel, S[0] the host's, through gedma)
			if (BIT(addr, 2))
				m_funnel_hq = BIT(addr, 3) ? 1 : 0;
			else if (BIT(addr, 11))
			{
				// S[11] the host's words to (S[3]) or from shared RAM, through
				// gedma: OpenGL's zoomed pixel write (0x0b8) takes the image
				// into shared RAM before funnelling its rows; the heavy-weight
				// context save and restore (0x1e1-0x1e4)
				m_shdma_armed = true;
				m_shdma_in = BIT(addr, 3);
			}
			else if (BIT(addr, 1))
			{
				m_funnel_armed = BIT(addr, 3) ? 1 : 0;
				m_funnel_tile = BIT(addr, 6);
			}
			else
				m_funnel_armed = -1; // the host's funnel replaces it
		}
		else if (mem == GE7_MEM_FWAIT && ge_drives(ge))
		{
			// imm bit 3 (the last word of each IRIX context swap path, after
			// it sets the base to the incoming context's slot): the base
			// becomes the context base the context window maps to
			if (BIT(addr, 3))
				m_ctx_base = g.base & 0xffff;
			// a host transfer: count + 1 words at the funnel address; the GE
			// waits here until the host has moved the last one, either way
			// (after a context save the routine clears the slot it saved)
			if (m_shdma_armed)
			{
				m_shdma_armed = false;
				m_shdma_addr = m_funnel_addr;
				m_shdma_left = m_funnel_count + 1;
				m_ge_stall = true;
			}
			// the HQ context funnel: count + 1 words at the address (IRIX: words
			// 0x163-0x17f of the outgoing slot in the swap, of the incoming one
			// in token 0x1e6)
			if (m_funnel_hq >= 0)
			{
				u32 img[HQ_CTX_WORDS];
				unsigned const n = std::min<unsigned>(m_funnel_count + 1, HQ_CTX_WORDS);
				if (m_funnel_hq)
				{
					hq_ctx_dump(img);
					for (unsigned i = 0; i < n; i++)
						ge_mem((m_funnel_addr + i) & 0xffff) = img[i];
					// an interrupted routine leaves with its context
					m_hq_susp = false;
				}
				else
				{
					hq_ctx_dump(img);
					for (unsigned i = 0; i < n; i++)
						img[i] = ge_mem((m_funnel_addr + i) & 0xffff);
					hq_ctx_load(img);
				}
				m_funnel_hq = -1;
			}
			// wait for the funnel: it runs when its registers are all set
			if (m_funnel_armed >= 0)
			{
				bool const to_re3 = m_funnel_armed;
				if (to_re3 && m_funnel_tile)
				{
					m_funnel_armed = -1;
					if (m_dma_active)
						funnel_tile();
				}
				else
				{
					m_funnel_armed = -1;
					LOGMASKED(LOG_RE3, "funnel %s shram 0x%04x count %u\n", to_re3 ? "to RE3 from" : "from RE3 to", m_funnel_addr, m_funnel_count + 1);
					// a readback sees the pass's RE3 writes so far
					if (!to_re3)
						ge_re3_drain();
					for (u32 i = 0; i <= m_funnel_count && m_dma_active; i++)
					{
						u32 &word = ge_mem(m_funnel_addr + i);
						if (to_re3)
							ge_re3(ge, RE3_DMA_WORD, word);
						else
							word = re3_dma_word(0);
					}
					// a funnel transfer reports through finish flag 3 (the host
					// waits on it after GL readback and finish, X readback and
					// colour-map load, and clears it at 0x6b000); host DMA
					// spans report through finish flag 1
					m_hq[HQ_VERSION] |= STATUS_FIN3;
				}
			}
		}
		else if (mem == GE7_MEM_BASE_ST)
		{
			// the base from the stored value (0x01 sets the pointer from the
			// bus): the IRIX context swap (token 0x1f0) moves the base to the
			// new context's shared-RAM slot
			g.base = sv & 0xffff;
		}
		else if (mem >= GE7_MEM_TILE && mem <= 0x10)
		{
			// tile funnel parameters (see funnel_tile)
			if (ge_drives(ge))
				m_funnel_param[mem] = sv;
			// other codes below 0x10 (the IRIX tile routines use 0x06, 0x08,
			// 0x0b, 0x0e) are not shared-RAM accesses: they leave shared RAM
			// and the pointer/base alone
			LOGMASKED(LOG_UNKNOWN, "ge%u 0x%04x: memory code 0x%02x\n", ge, pc, mem);
		}
		else if (mem == GE7_MEM_PTR_BUS)
		{
			// the pointer from the internal bus: a value this word drives onto
			// it (RAM2, RAM1 or O: the large polygon's vertex ring walk follows
			// its records' links), else the last shared-RAM word read (the IRIX
			// tile loads read the tile's address, then store the tile there);
			// with D88 the store register
			u32 pv = g.bus;
			if (w.flags & ge7_word::REGST)
				pv = sv;
			else if (w.drive == 3)
				pv = ov;
			else if (w.drive == 2)
				pv = g.ram1[ram1a];
			else if (w.drive == 1)
				pv = g.ram2[ram2a];
			g.ptr = pv & 0xffff;
		}
		else if (!(mem & 0x20))
		{
			// one GE drives the shared data bus: only its store lands
			if (ge_drives(ge))
				ge_mem(g.ptr + g.secoff) = sv;
		}
		if (plan & P_PTRSTEP)
		{
			switch (mem & 7)
			{
			case 7: g.ptr++; break;
			case 6: break;
			case 0: // the pointer steps back after the access (IRIX spans read
				// the context's y origin, then the x origin below it; GL's
				// colour mode stores two context words downwards)
				g.ptr--;
				break;
			case 1:
				// a read with bit 4 clear (0x21) follows the word read, as 0x01
				// follows the bus: the shared-RAM vertex list walks (clipper,
				// fan); 0x31 and the writes take base + address
				if (BIT(mem, 5) && !BIT(mem, 4))
					g.ptr = g.bus & 0xffff;
				else
					g.ptr = g.base + addr;
				break;
			case 3: g.base = g.ptr = addr; break;
			case 2:
				// the pointer takes the address, the base stays (0x32: the
				// polygon orientation pass keeps its edge deltas at 0x7d00)
				g.ptr = addr;
				break;
			default:
				break;
			}
		}
	}
	if (!Plain && ctl == 0xf)
	{
		g.secoff = 0;
		g.insec = false;
	}

	if (!Plain && (w.flags & ge7_word::RE3))
	{
		u16 const reg = w.re3_group << 5 | w.re3_reg;
		ge_re3(ge, (reg == RE3_CMD && g.cancel) ? RE3_CANCELLED : reg, ov);
	}

	// O pipeline
	if (g.o_load)
	{
		g.o = g.o_next;
		g.o_load = false;
	}
	if (w.flags & ge7_word::OLOAD)
	{
		g.o_next = (w.flags & ge7_word::OMPY) ? m : r;
		g.o_load = true;
	}

	u8 const mflags = (mn ? F_MN : 0) | (mz ? F_MZ : 0);
	g.pipe[0] = g.pipe[1];
	g.pipe[1].flags = (fn ? F_N : 0) | (fz ? F_Z : 0) | (p ? F_P : 0) | mflags;
	g.pipe[1].slot = g.ra0slot;
	g.pipe[1].pass = plan & P_PASS;
	g.pipe[1].ra0op = plan & P_RA0OP;
	g.out = r;
	g.mout = m;
	g.prev_bus = g.bus;

	// sequencer
	if constexpr (Plain)
		return 0;
	switch (ctl)
	{
	case GE7_CTL_JMPD: case GE7_CTL_JMP:
		target = addr;
		return (ctl == GE7_CTL_JMPD) ? 2 : 1;
	case GE7_CTL_CALLD: case GE7_CTL_CALL:
		stack.push_back(pc + ((ctl == GE7_CTL_CALLD) ? 2 : 1));
		g.tsort_stack.push_back(g.tsort);
		g.ptr_stack.push_back(g.ptr);
		target = addr;
		return (ctl == GE7_CTL_CALLD) ? 2 : 1;
	case GE7_CTL_JCD: case GE7_CTL_JC:
		if (!take)
			return 0;
		target = addr;
		return (ctl == GE7_CTL_JCD) ? 2 : 1;
	case GE7_CTL_CCALLD: case GE7_CTL_CCALL:
		if (!take)
			return 0;
		stack.push_back(pc + ((ctl == GE7_CTL_CCALLD) ? 2 : 1));
		g.tsort_stack.push_back(g.tsort);
		g.ptr_stack.push_back(g.ptr);
		target = addr;
		return (ctl == GE7_CTL_CCALLD) ? 2 : 1;
	case GE7_CTL_RET: case GE7_CTL_RETB:
		// b returns with the conditional calls (or jumps) after the return
		// address not taken, up to the next unconditional transfer (see
		// ge_step): the abort routines (0x775d, 0x0e71), called from a
		// chain of conditional calls, skip the draw call after theirs
		// (0x762f-0x7631, 0x0c35-0x0c37); a routine end there still ends
		// (the X row loop 0x8ad1-0x8ae2)
		if (stack.empty())
			return 3;
		target = stack.back();
		stack.pop_back();
		g.annul_ret = ctl == GE7_CTL_RETB;
		// b also puts the shared-RAM pointer back where the call found it,
		// before its delay slot: the line routine's first vertex (0x3893)
		// returns with b and its delay slot passes the word at the pointer
		// (the all-ones mask at context 0xfd) into the line's step, a NaN
		// that cancels the line; the stipple helper it calls (0x3899)
		// leaves the pointer on the line style. A plain return keeps the
		// callee's pointer (0x3c3c points back at 0xfd itself)
		if (!g.ptr_stack.empty())
		{
			if (ctl == GE7_CTL_RETB)
				g.ptr = g.ptr_stack.back();
			g.ptr_stack.pop_back();
		}
		// the triangle-sort latch is per call level: the caller's comes
		// back after the delay slot (the lighting entries 0x4302-0x4402
		// turn it on, and toggle it again in their return's delay slot)
		if (!g.tsort_stack.empty())
		{
			g.tsort_restore = g.tsort_stack.back();
			g.tsort_stack.pop_back();
		}
		return 2;
	case GE7_CTL_END:
		return 3;
	default:
		return 0;
	}
}

// the word on a lone GE
int sgi_gr2_device::ge_step(ge7_word const &word, unsigned ge, u16 pc, u16 &target)
{
	ge7_word const w = word;
	if (w.plan & P_PLAIN)
		return ge_exec<true>(w, ge, pc, target);
	return ge_exec<false>(w, ge, pc, target);
}

// the word on every running GE, in pass order: with the step inlined here
// the word's own work is shared across the GEs
void sgi_gr2_device::ge_step_all(ge7_word const &word, u16 pc, int *act, u16 *tgt)
{
	ge7_word const w = word;
	if (w.plan & P_PLAIN)
	{
		for (unsigned k = 1; k <= ges(); k++)
		{
			unsigned const i = (m_pass_head + k) % ges();
			if (BIT(m_pass_run, i))
			{
				tgt[i] = 0;
				act[i] = ge_exec<true>(w, i, pc, tgt[i]);
			}
		}
		return;
	}
	for (unsigned k = 1; k <= ges(); k++)
	{
		unsigned const i = (m_pass_head + k) % ges();
		if (BIT(m_pass_run, i))
		{
			tgt[i] = 0;
			act[i] = ge_exec<false>(w, i, pc, tgt[i]);
		}
	}
}

/*
 * An RE3 register write (reg = group << 5 | register, enum re3_reg). The
 * set-up registers are buffered; a command (CMD) names the operation and
 * a write after it starts it, applied first: a line, point or span the
 * first write (its last colour component, a step, its end or start
 * coordinate); a triangle its last set-up write (DROW1_ZHI; the depth
 * set-up can follow the command); a rectangle the first write after the
 * command (its last coordinate, its colour or alpha) when 1.00, 1.01 and
 * 1.03-1.05 have all been written since the last operation, unless that
 * write is DROW_ZLO (the close pair 2.1f = 0, 2.0b = 0, and a Z-buffered
 * triangle's depth set-up after its command). A DMA
 * command starts at once, and under a host transfer mode (3.07 bits
 * 20-19) a rectangle takes its words from the data port instead.
 */
void sgi_gr2_device::re3_write(unsigned reg, u32 data)
{
	unsigned const group = reg >> 5;
	LOGMASKED(LOG_RE3, "re3 %u.%02x = 0x%08x\n", group, reg & 31, data);

	m_re3[reg] = data;

	// the data port: after a command's count in 2.1e, its words arrive
	// through 2.1e (patterns, images) or 0.00 (the textport's glyph rows,
	// stipple RAM loads)
	if (reg == RE3_DXA && m_re3_rows > 0)
	{
		re3_data_word(data);
		return;
	}

	// any line-style write starts its pattern from the beginning (OpenGL
	// rewrites it at every GL_LINES segment and at the start of a strip or
	// loop, never in between)
	if (reg == RE3_LINESTYLE)
		m_ls_pos = 0;

	// a DMA span is placed by x start and y top as they are at its first
	// pixel: OpenGL's pixel writes (0x0b5) send the command before 1.05
	if ((reg == RE3_XA || reg == RE3_YTOP) && m_dma_active && m_dma_fresh && !m_dma_span)
	{
		m_dma_x = re3_dma_x0();
		m_dma_y = int(std::floor(re3_coord(m_re3[RE3_YTOP])));
	}

	// the write after a line command (or a GL point's) starts it
	bool start = false;
	if (m_re3_wait && reg != RE3_CMD && (m_re3_glline || (m_re3_cmd & 3) == 2))
	{
		m_re3_wait = false;
		if (m_re3_glline)
		{
			// a GL line or point: its coordinates came before the command
			// as floats (the write after it still sets the line up: a new
			// minor start in 1.00 places it)
			m_re3_glline = false;
			re3_gl_line(reg == RE3_XA, data);
		}
		else
			start = true;
	}

	if (reg == RE3_XA)
	{
		// the last x start before the end coordinates (the 2D lines' x0;
		// a 1.00 after a command is the previous line's start nudge)
		if (!m_re3_gln2)
			m_re3_glxa = data;
		if (!m_re3_gln0)
			m_re3_gl0[0] = data;
		else if (m_re3_gln0 == 1)
			m_re3_glc = data;
		m_re3_gl0[1] = data;
		m_re3_gln0 = std::min(m_re3_gln0 + 1, 3);
	}
	else if (reg == RE3_XC)
	{
		m_gl_saved = false;
		if (!m_re3_gln2)
			m_re3_gl2[0] = data;
		m_re3_gl2[1] = data;
		m_re3_gln2 = std::min(m_re3_gln2 + 1, 2);
	}
	else if (reg == RE3_XB)
	{
		m_re3_gl1 = true;
		m_re3_gl1v = data;
		// 1.01 before the end coordinates: the 2D lines' order (x0, y0,
		// x1, y1); the transformed lines write it after x1, y-major only
		m_re3_gl1first = !m_re3_gln2;
	}
	if (group == 1)
		m_re3_coords |= 1U << (reg & 31);

	if (start)
	{
		if ((m_re3_cmd & 3) == 2)
		{
			// a fixed-point line, point or span (X, the textport); GE floats
			// in its coordinates belong to a GL line's set-up (the wide-line
			// passes' new starts) and leave this one's state alone
			if (re3_is_fixed(m_re3[RE3_XA]) && re3_is_fixed(m_re3[RE3_XC]))
			{
				re3_line_fixed();
				m_re3_gln0 = m_re3_gln2 = 0;
				m_re3_gl1 = false;
			}
		}
	}
	else if (m_re3_wait && reg != RE3_CMD && !m_re3_glline && (m_re3_cmd & 3) < 2)
	{
		bool const first = m_re3_first;
		m_re3_first = false;
		if (reg == RE3_DROW1_ZHI)
		{
			m_re3_wait = false;
			m_re3_coords = 0;
			re3_triangle();
		}
		else if (first && !(m_re3_cmd & 3) && !m_re3_xfer && (m_re3_coords & RE3_RECT) == RE3_RECT && reg != RE3_DROW_ZLO)
		{
			m_re3_wait = false;
			m_re3_coords = 0;
			// a screen box's lower right edge, sent after the command: not
			// the end of a line to come
			if (reg == RE3_XC)
				m_re3_gln2 = 0;
			re3_fill_fixed(re3_colour());
		}
	}

	if (reg == RE3_CMD)
		re3_command(data);
	else if (reg == RE3_DATA)
	{
		// the first word after a command is the count (rows, or words), the
		// rest are the data; the microcode writes a fixed number per block,
		// and those past the count are ignored
		if (m_re3_count_next)
		{
			m_re3_count_next = false;
			// without 3.07 bit 19 (to the frame buffer) the words draw
			// nothing: OpenGL's glBitmap follows its rows with a span
			// command, 3.07 = 0x8000 and sixteen more words
			m_re3_rows = BIT(m_re3[RE3_XFERMODE], RE3_XFERMODE_TOFB) ? int(data) : 0;
			m_re3_stip_pos = 0;
			m_re3_y = int(std::floor(re3_coord(m_re3[RE3_YTOP])));
			// an image (host to frame buffer): 3.07 bits 4-3 give the host
			// pixel size (0 32-bit, 1 16-bit, 2 8-bit, 3 one bit: a
			// pattern); the count is in words, each row padded to whole
			// words
			m_re3_image = (m_re3[RE3_XFERMODE] & 0x180000) == 0x180000 && BIT(m_re3[RE3_XFERMODE], RE3_XFERMODE_HOSTSIZE, 2) != 3;
			m_re3_x = int(std::ceil(re3_coord(m_re3[RE3_XA])));
			m_re3_byte = BIT(m_re3[RE3_XFERMODE], RE3_XFERMODE_PHASE, 2);
		}
		else if (m_re3_rows > 0)
			re3_data_word(data);
	}
}

// a word through the data port: a stipple RAM word (3.07 bits 1-0 = 3), an
// image word or a pattern row
void sgi_gr2_device::re3_data_word(u32 data)
{
	if (re3_stipple_load())
	{
		m_re3_stipple[m_re3_stip_pos++ & 31] = data;
		m_re3_rows--;
	}
	else if (m_re3_image)
		re3_image_fixed(data);
	else
		re3_pattern_fixed(data);
}

// a command the GE cancelled: it draws nothing, and the coordinates sent for
// it are not the next command's
void sgi_gr2_device::re3_cancelled()
{
	m_re3_coords = 0;
	m_re3_gln0 = m_re3_gln2 = 0;
	m_re3_gl1 = m_re3_gl1first = false;
}

// a command (2.1f): bits 1-0 the shape (0 rectangle, 1 triangle, 2 line,
// point or span), bit 21 DMA
void sgi_gr2_device::re3_command(u32 data)
{
	m_re3_cmd = data;
	m_re3_count_next = true;
	m_re3_rows = 0;
	if (data != 2)
		m_gl_saved = false;
	// a DMA command starts at once; under a host transfer mode (3.07 bits
	// 20-19) a rectangle takes its words from the data port, and a line
	// command loading the stipple RAM draws nothing
	m_re3_xfer = BIT(m_re3[RE3_XFERMODE], RE3_XFERMODE_TOFB) && BIT(m_re3[RE3_XFERMODE], RE3_XFERMODE_DMA);
	m_re3_wait = !BIT(data, 21) && !(data == 2 && re3_stipple_load());
	m_re3_first = true;
	// GL wrote the line's coordinates before the command, as floats (X's
	// and the textport's are fixed point)
	m_re3_glline = m_re3_wait && data == 2 && ((m_re3_gln0 && !re3_is_fixed(m_re3_gl0[1])) || (m_re3_gln2 && !re3_is_fixed(m_re3_gl2[1])));
	// a GL point: command 0 after its left end (1.00), y (1.01) and right end
	// (1.02) as floats with no y range (1.03-1.05): a one-row span
	if (m_re3_wait && data == 0 && (m_re3_coords & 0x3f) == RE3_EDGES && m_re3_gl1 && !re3_is_fixed(m_re3_gl1v))
	{
		m_re3_glline = true;
		m_re3_coords = 0;
		return;
	}
	if (data != 0)
		m_re3_coords = 0;
	if (!m_re3_glline)
		m_re3_gln0 = m_re3_gln2 = 0;
	m_re3_gl1 = m_re3_glline && m_re3_gl1;
	if (BIT(data, 21))
	{
		// DMA span, direction from the mode register
		m_dma_active = true;
		m_dma_write = BIT(m_re3[RE3_XFERMODE], RE3_XFERMODE_TOFB);
		// the host pixel size (3.07 bits 4-3: 0 32 bits, a pixel a word, as
		// in the PROM's DMA test and GL lrectread; 1 16 bits, two a word,
		// GL rectread; 2 8 bits, four a word, X images and readback; 3 one
		// bit, the patterns) is latched at the span's start: the IRIX host
		// readback (token 0x152) resets the mode before the host reads
		m_dma_ppw = 1 << BIT(m_re3[RE3_XFERMODE], RE3_XFERMODE_HOSTSIZE, 2);
		m_dma_mono = BIT(m_re3[RE3_XFERMODE], RE3_XFERMODE_HOSTSIZE, 2) == 3;
		// the read source of the whole span: the microcode puts 3.0b back
		// before the host has taken the pixels
		m_dma_source = m_re3[RE3_READSRC];
		if (m_dma_mono)
			m_dma_ppw = 1;
		// the first pixel's byte in the word (bits 11-10), or bit (bits
		// 14-10) for patterns
		m_dma_phase = m_dma_mono ? BIT(m_re3[RE3_XFERMODE], RE3_XFERMODE_PHASE, 5) : BIT(m_re3[RE3_XFERMODE], RE3_XFERMODE_PHASE, 2) * m_dma_ppw / 4;
		// bit 0 as for a triangle: rows run leftwards, from 1.00 down to
		// 1.01 (IRIS GL's pixmode(PM_RTOL))
		m_dma_left = (data & 3) == 1;
		m_dma_x = re3_dma_x0();
		// shape 2 is one row: x from 1.00 to 1.02 on the row in 1.01
		m_dma_span = (data & 3) == 2;
		m_dma_y = int(std::floor(re3_coord(m_re3[m_dma_span ? RE3_XB : RE3_YTOP])));
		m_dma_fresh = true;
		LOGMASKED(LOG_RE3, "re3 dma %s from %d,%d\n", m_dma_write ? "write" : "read", m_dma_x, m_dma_y);
	}
}

// a colour component (8.11 fixed point) as 8 bits: GL writes a component c
// as the float 16 + c, so 1.0 arrives as 256, which saturates
static inline u32 re3_comp(u32 v) { return std::min<u32>(BIT(v, 11, 9), 0xff); }

/*
 * The IRIX drawing colour: 2.00-2.02 hold 8.11 fixed point (GL writes
 * c + 16.0 as a float, whose low mantissa bits are that format). In colour
 * index modes (3.03 bit 13 set; X uses mode 9 in bits 13-10) the index is
 * 2.00; in RGB (GL's mode 1 on the 8-bit board) the components are packed
 * into the 8-bit RGB pixel, red in bits 7-5, blue 4-3, green 2-0 (the
 * layout of the X server's 8-bit TrueColor visual).
 */
u32 sgi_gr2_device::re3_colour() const
{
	if (BIT(m_re3[RE3_MODE], RE3_MODE_CI))
		return ci_pixel(m_re3[RE3_RED] >> 11);
	u32 const r = re3_comp(m_re3[RE3_RED]), g = re3_comp(m_re3[RE3_GREEN]), b = re3_comp(m_re3[RE3_BLUE]);
	if (rgb24())
		return r | g << 8 | b << 16;
	if (rgb12())
	{
		u32 const v = (g >> 4) | (r >> 4) << 4 | (b >> 4) << 8;
		return v | v << 12;
	}
	if (rgb4())
	{
		u32 const v = (r >> 7) << 3 | (g >> 6) << 1 | (b >> 7);
		return v | v << 4;
	}
	return (r & 0xe0) | ((b >> 3) & 0x18) | (g >> 5);
}

/*
 * The colour of one pixel: with 3.03 bit 19 (dither, GL's dither(); GL
 * turns it off around clears) an RGB component is dithered with a 4x4
 * ordered matrix, scaled as REX3 does: for n kept bits S = P x (2^n - 1)
 * / 2^n (P >> (4 - n) minus P >> 4, 4 bits below the kept ones), rounded
 * up where those 4 bits exceed the matrix entry. The matrix is the one
 * RE2 and REX3 use; the RE3's own is not documented.
 */
u32 sgi_gr2_device::re3_colour(int x, int y) const
{
	if (BIT(m_re3[RE3_MODE], RE3_MODE_CI))
		return re3_colour();
	return re3_rgb(m_re3[RE3_RED], m_re3[RE3_GREEN], m_re3[RE3_BLUE], x, y);
}

// an RGB pixel from 8.11 components, dithered or truncated (above)
u32 sgi_gr2_device::re3_rgb(u32 r8, u32 g8, u32 b8, int x, int y) const
{
	// remembered for blending, which takes the source before its dither
	u32 const px = re3_rgb_pixel(r8, g8, b8, x, y);
	m_re3_src[0] = re3_comp(r8);
	m_re3_src[1] = re3_comp(g8);
	m_re3_src[2] = re3_comp(b8);
	m_re3_src_px = px;
	m_re3_src_valid = true;
	return px;
}

// the 4x4 ordered dither matrix (RE2's and REX3's; the RE3's own is not
// documented)
static u8 const re3_dither[4][4] =
{
	{  0,  8,  2, 10 },
	{ 12,  4, 14,  6 },
	{  3, 11,  1,  9 },
	{ 15,  7, 13,  5 },
};

// a shaded colour index from its 11-bit fraction: with 3.03 bit 19 the top
// four fraction bits against the dither matrix, one up above it, else
// rounded to the nearest index (OpenGL gives the raw fraction - 20.75 as
// 0xa600 - and only switches the dither bit, as the REX3 does)
u32 sgi_gr2_device::re3_ci(u32 v, int x, int y) const
{
	u32 index = v >> 11;
	if (BIT(m_re3[RE3_MODE], RE3_MODE_DITHER) ? (((v >> 7) & 0xfU) > re3_dither[y & 3][x & 3]) : BIT(v, 10))
		index = std::min<u32>(index + 1, 0xfff);
	return ci_pixel(index);
}

u32 sgi_gr2_device::re3_rgb_pixel(u32 r8, u32 g8, u32 b8, int x, int y) const
{
	auto const &matrix = re3_dither;

	bool const four = rgb4();
	// 24-bit pixels keep the 8-bit components (no dither)
	if (rgb24())
		return re3_comp(r8) | re3_comp(g8) << 8 | re3_comp(b8) << 16;
	// dither off: the 8- and 12-bit pixels round, as with a constant
	// matrix entry of 7 (step up when the dropped bits are at least half a
	// step), so repeated blends don't drift down; the 8-bit pixel's 3-3-2
	// rule is the REX3's documented rounding. The 12-bit pixel keeps the
	// unscaled top four bits and the 4-bit pixel truncates, both fitted to
	// the factory images, where the REX3 scales 4-bit components by 15/16
	// and rounds a 2-bit green
	bool const dither = BIT(m_re3[RE3_MODE], RE3_MODE_DITHER);
	if (!dither && four)
	{
		u32 const v = (re3_comp(r8) >> 7) << 3 | (re3_comp(g8) >> 6) << 1 | (re3_comp(b8) >> 7);
		return v | v << 4;
	}
	unsigned const d = dither ? matrix[y & 3][x & 3] : 7;
	auto const component = [d](u32 p, unsigned n) -> u32
	{
		u32 const s = (p >> (4 - n)) - (p >> 4);
		return (s >> 4) + (((s & 0xfU) > d) ? 1 : 0);
	};
	if (rgb12())
	{
		// the 12-bit pixel's 4-bit components keep the top four bits and
		// step up where the next four exceed the entry, with no scaling
		auto const c4 = [d](u32 p) -> u32 { return std::min<u32>((p >> 4) + (((p & 0xfU) > d) ? 1 : 0), 15); };
		u32 const v = c4(re3_comp(g8)) | c4(re3_comp(r8)) << 4 | c4(re3_comp(b8)) << 8;
		return v | v << 12;
	}
	if (four)
	{
		// the 4-bit pixel's 2-bit green is scaled from the top five bits
		// instead, 3/2 of them, except that from 252 (the top six bits set)
		// it is 48, the top level everywhere
		u32 const g9 = BIT(g8, 11, 9);
		u32 const gs = (g9 >= 252) ? 48 : (g9 >> 3) + (g9 >> 4);
		u32 const g = std::min<u32>((gs >> 4) + (((gs & 0xfU) > d) ? 1 : 0), 3);
		u32 const v = component(re3_comp(r8), 1) << 3 | g << 1 | component(re3_comp(b8), 1);
		return v | v << 4;
	}
	u32 const r = component(re3_comp(r8), 3);
	u32 const g = component(re3_comp(g8), 3);
	u32 const b = component(re3_comp(b8), 2);
	return (r << 5) | (b << 3) | g;
}

/*
 * The IRIX polygon (2.1f = 0 or 1, the side of the long edge): rows from y
 * top (1.05) down to y bottom (1.03), y middle (1.04) where the short side
 * changes edge. Each edge is an x and a change per row down (0x8000 =
 * 1.0): the long edge 1.00 / 0.00 and the upper short edge 1.01 / 0.08
 * from the top, the lower short edge 1.02 / 0.10 from the middle; each x
 * is the edge on its starting y (1.05 or 1.04) floored to 1/8 row (solved
 * from OpenGL triangles with fractional vertices). Pixels whose
 * position is inside [left, right) and (bottom, top] are drawn, in the flat colour, or with 3.03 bit 15 clear (GL's shademodel
 * GOURAUD; X and FLAT set it) with the colour plane the GE
 * sends: per component (red, green, blue, alpha) 2.00 + c the start, 2.12 + c the step per pixel
 * along a span away from the long edge (leftward when 2.1f = 1), 2.06 + c
 * the step per row when the edge moves the long-edge slope's integer part
 * (towards zero) in x (2.0c + c is the step for one pixel more in the
 * slope's direction). The start value is the colour at the pixel
 * boundary inside the long edge (ceil(x) going right, the boundary below
 * x going left) on the row the long edge's x refers to: the top y floored
 * to 1/8 (solved from OpenGL colour-index triangles with a known plane;
 * pixels sample at their centres). In colour index mode plane 0 is the
 * index.
 */
void sgi_gr2_device::re3_triangle()
{
	double const ytop = re3_coord(m_re3[RE3_YTOP]), ymid = re3_coord(m_re3[RE3_YMID]), ybot = re3_coord(m_re3[RE3_YBOT]);
	double const xa = re3_coord(m_re3[RE3_XA]), sa = s32(m_re3[RE3_DXA]) / 32768.0;
	double const xb = re3_coord(m_re3[RE3_XB]), sb = s32(m_re3[RE3_DXB]) / 32768.0;
	double const xc = re3_coord(m_re3[RE3_XC]), sc = s32(m_re3[RE3_DXC]) / 32768.0;
	u32 const color = re3_colour();
	bool const rgb = !BIT(m_re3[RE3_MODE], RE3_MODE_CI);
	bool const dither = rgb && BIT(m_re3[RE3_MODE], RE3_MODE_DITHER);
	bool const gouraud = !BIT(m_re3[RE3_MODE], RE3_MODE_FLAT);
	double const dir = BIT(m_re3[RE3_CMD], RE3_CMD_DIR) ? -1.0 : 1.0;
	// red, green, blue and alpha
	double dcdx[4], dcdrow[4], c0[4];
	for (int c = 0; c < 4; c++)
	{
		dcdx[c] = dir * s32(m_re3[RE3_DX_R + c]);
		dcdrow[c] = s32(m_re3[RE3_DROW_R + c]) - std::trunc(sa) * dcdx[c];
		c0[c] = s32(m_re3[RE3_RED + c]);
	}
	// the depth plane, laid out like the colour planes
	auto const zpair = [this] (unsigned hi) { return re3_depth(hi); };
	double const dzdx = dir * zpair(RE3_DX_ZHI);
	double const dzdrow = zpair(RE3_DROW_ZHI) - std::trunc(sa) * dzdx;
	double const z0 = zpair(RE3_ZHI);
	bool const depth = re3_depth_test();
	bool const stipple = BIT(m_re3[RE3_MODE], RE3_MODE_STIPPLE);
	// the edge x registers hold each edge on its starting y floored to 1/8
	// row (the GE sends 1.05 and 1.04 0.0005 below the vertices)
	double const ya = std::floor(ytop * 8.0) / 8.0, ym8 = std::floor(ymid * 8.0) / 8.0;
	// the start colour is the first pixel's: the leftmost of the span, or
	// the rightmost when it goes left
	double const xref = std::ceil(xa) - (dir < 0.0 ? 1.0 : 0.0), yref = ya;
	// the depth plane starts at the colour's x; its rows are taken from 1/16
	// row below the top, not from the 1/8 row the start value belongs to
	// (fitted against the factory golds: the 1/8 row loses on ras, two
	// nearly coincident surfaces, and wins on spin)
	double const zxref = xref, zyref = ytop - 0.0625;
	// components saturate at 255 (8.11), a colour index at the window's
	// largest (4095 for a 12-bit index)
	double const cmax = rgb ? double(0xff << 11 | 0x7ff) : double(0xfff << 11 | 0x7ff);
	auto const shade = [&](int x, int r) -> u32
	{
		u32 v[4];
		for (int c = 0; c < 4; c++)
		{
			double const f = c0[c] + dcdx[c] * (x - xref) + dcdrow[c] * (yref - r);
			v[c] = u32(std::clamp(f, 0.0, cmax));
		}
		m_re3_apix = s32(v[3]);
		// colour index: plane 0 is the index
		return rgb ? re3_rgb(v[0], v[1], v[2], x, r) : re3_ci(v[0], x, r);
	};
	if (std::isnan(ytop) || std::isnan(ybot) || ytop - ybot > FB_HEIGHT)
		return;
	int const rtop = std::min(int(FB_HEIGHT) - 1, int(std::floor(ytop)));
	int const rbot = std::max(0, int(std::floor(ybot)) + 1);
	LOGMASKED(LOG_RE3, "re3 polygon rows %d-%d colour %x\n", rbot, rtop, color);
	for (int r = rtop; r >= rbot; r--)
	{
		double const yc = r;
		double const x1 = xa + sa * (ya - yc);
		double const x2 = (yc > ymid) ? xb + sb * (ya - yc) : xc + sc * (ym8 - yc);
		if (std::isnan(x1) || std::isnan(x2))
			continue;
		// x in the RE3's fixed point (11 fraction bits): an edge through a
		// pixel centre takes the pixel on the left edge, not on the right
		auto const fixed = [] (double x) { return std::round(x * 2048.0) / 2048.0; };
		int const p0 = std::max(0, int(std::ceil(fixed(std::min(x1, x2)))));
		int const p1 = std::min(int(FB_WIDTH), int(std::ceil(fixed(std::max(x1, x2)))));
		for (int x = p0; x < p1; x++)
		{
			if (stipple && !re3_stipple_bit(x, r))
				continue;
			if (depth)
			{
				double const z = z0 + dzdx * (x - zxref) + dzdrow * (zyref - yc);
				m_re3_zval = s32(std::clamp(std::floor(z), -8388608.0, 8388607.0));
				m_re3_zpix = true;
			}
			re3_put(m_fb[r * FB_WIDTH + x], gouraud ? shade(x, r) : dither ? re3_colour(x, r) : color);
			m_re3_zpix = false;
			m_re3_apix = -1;
		}
	}
}

/*
 * A depth register pair: 36 bits, 24 and 12 fraction bits, signed. The even
 * register holds the upper 18 in its bits 17-0, the odd one the lower 18:
 * the GE writes FIX(v / 64) and FIX(v * 4096) for a triangle, and for a host
 * pixel v >> 6 (a logical shift) and v itself, whose bits 17-12 then stand in
 * for the lowest six.
 */
double sgi_gr2_device::re3_depth(unsigned hi) const
{
	return double(util::sext((u64(m_re3[hi] & 0x3ffff) << 18) | (m_re3[hi + 1] & 0x3ffff), 36)) / 4096.0;
}

/*
 * A rectangle: x start 1.00 and end 1.01, rows in (1.04, 1.05] (X's token
 * 0x130 sends y negated plus the window origin; frame buffer rows count up
 * from the bottom, so row = 1023 + the RE3 y), as fixed point or GE floats.
 */
void sgi_gr2_device::re3_fill_fixed(u32 color)
{
	// columns [x0, x1) and rows (y0, y1], as a polygon's. OpenGL's big
	// points (plain floats, not FLAT, with SKIPLAST as every OpenGL set-up)
	// have their edges rounded to the nearest pixel first, as lines have
	// their ends: that puts every size on OpenGL's square whatever the
	// vertex's fraction (even sizes one row high). Fitted: which state
	// selects this is not known
	bool const point = !re3_is_fixed(m_re3[RE3_XA]) && !BIT(m_re3[RE3_MODE], RE3_MODE_FLAT) && BIT(m_re3[RE3_LINEMODE], RE3_LINEMODE_SKIPLAST);
	auto const coord = [this, point] (unsigned reg) { double const c = re3_coord(m_re3[reg]); return point ? std::floor(c + 0.5) : c; };
	int const x0 = std::max(0, int(std::ceil(coord(RE3_XA))));
	int const x1 = std::min(int(FB_WIDTH), int(std::ceil(coord(RE3_XB)))) - 1;
	int const ymid = std::max(0, int(std::floor(coord(RE3_YMID))) + 1);
	int const y1 = std::min(int(FB_HEIGHT) - 1, int(std::floor(coord(RE3_YTOP))));
	// the rows below the middle end at 1.02, as a polygon's: only the GL's
	// screen boxes have any (1.04 = 1.05), every other rectangle has
	// 1.03 = 1.04
	int const x2 = std::min(int(FB_WIDTH), int(std::ceil(coord(RE3_XC)))) - 1;
	int const y0 = std::min(ymid, std::max(0, int(std::floor(coord(RE3_YBOT))) + 1));
	LOGMASKED(LOG_RE3, "re3 fill %d-%d,%d-%d colour %u\n", x0, x1, y0, y1, color);

	// with the Z planes as the read source (IRIS GL's rectcopy of the depth
	// buffer in place) the pixels are the depths there, as colours
	bool const depth_copy = has_zbuffer() && BIT(m_re3[RE3_READSRC], 0, 3) == 2;

	// one depth for the whole rectangle (the host's pixels, one by one);
	// block fills (X's, the PROM's and the kernel's boxes, which leave the
	// depth test on with the function never) are not tested
	if (re3_depth_test())
	{
		m_re3_zval = s32(std::floor(re3_depth(RE3_ZHI)));
		m_re3_zpix = true;
	}
	for (int y = y0; y <= y1; y++)
		for (int x = x0; x <= ((y < ymid) ? x2 : x1); x++)
		{
			u32 &px = m_fb[y * FB_WIDTH + x];
			re3_put(px, depth_copy ? re3_abgr_pixel(m_zb[y * FB_WIDTH + x]) : color);
		}
	m_re3_zpix = false;
}

// a GL point's row: the nearest, the lower one half way between two
static inline int re3_point_px(double c) { return int(std::ceil(c - 0.5)); }

// a GL line's pixel: the nearest, the upper one half way between two (so the
// passes of a three-pixel line never overlap)
static inline int re3_line_px(double c) { return int(std::floor(c + 0.5)); }

// an IRIX line span: from x 1.00, row 1.01, stepping by 0.00 in x and 0.08
// in rows (0x8000 = one pixel), to 1.02 on the major axis (x when it steps)
/*
 * A GL line or point (2.1f = 2 after its coordinates), at the write after
 * the command (which still belongs to its set-up). With two writes each to
 * 1.00 and 1.02 it is a line: the first writes are x0 and x1, the second
 * 1.02 write y1, y0 is 1.01 if written (y-major lines) or else the second
 * 1.00 write, which is the minor-axis start either way (x-major: y0;
 * y-major: x at the first row). A later 1.00 write, or one right after the
 * command, is a new minor start: the line is drawn moved across the minor
 * axis to it. A command after nothing but new minor starts restarts the
 * last line there (the wide-line passes); the magnitude is taken (the
 * passes' last start comes negated). Otherwise a span from 1.00, row 1.01,
 * to 1.02 (exclusive) on the axis it steps along, as GL points and screen
 * box outlines come. The register roles are read
 * from the microcode's writes, and the pixels are a plain DDA, neither
 * checked against the hardware.
 */
void sgi_gr2_device::re3_gl_line(bool trig_minor, u32 trig)
{
	// a line writes the end twice (x1, y1), a point once; its start is one
	// 1.00 (the 2D lines' x0) or two (x0 and the minor start, the
	// transformed lines)
	bool const line = m_re3_gln0 >= 1 && m_re3_gln2 >= 2;
	// a point writes 1.00, 1.01 and 1.02 afresh; a command after only a new
	// start (the wide-line passes) is not one
	bool const span = !line && m_re3_gl1 && m_re3_gln0 && m_re3_gln2;
	bool const restart = !line && !span && !m_re3_gl1 && !m_re3_gln2 && (m_re3_gln0 || trig_minor) && m_gl_saved;
	bool const has_y0 = m_re3_gl1;
	bool const order2d = m_re3_gl1 && m_re3_gl1first;
	unsigned const n0 = m_re3_gln0;
	m_re3_gln0 = m_re3_gln2 = 0;
	m_re3_gl1 = m_re3_gl1first = false;
	if (line || restart)
	{
		double x0, y0, x1, y1, c;
		bool xmajor;
		if (line)
		{
			m_gl_saved = false;
			// a first vertex has no line yet: the GE sends a raw 0 (0x3893;
			// or an integer 2, 0x3c49) as its start, exponent 0, which no
			// float coordinate has: x of a 2D line, y of a transformed one
			auto const nostart = [] (u32 v) { return !(v & 0x7f800000); };
			if (order2d ? nostart(m_re3_glxa) : (has_y0 && nostart(m_re3_gl1v)))
				return;
			if (order2d)
			{
				// the untransformed (2D) lines: x0 in 1.00, y0 in 1.01, x1
				// and y1 in 1.02, every segment; the 1.00 after the command
				// only nudges the start (by under half a pixel), and its axis
				// is not the minor step's
				x0 = re3_coord(m_re3_glxa);
				y0 = re3_coord(m_re3_gl1v);
				x1 = re3_coord(m_re3_gl2[0]);
				y1 = re3_coord(m_re3_gl2[1]);
				xmajor = std::fabs(x1 - x0) >= std::fabs(y1 - y0);
				c = xmajor ? y0 : x0;
				trig_minor = false;
			}
			else
			{
				c = re3_coord(m_re3_glc);
				x0 = re3_coord(m_re3_gl0[0]);
				y0 = has_y0 ? re3_coord(m_re3_gl1v) : c;
				x1 = re3_coord(m_re3_gl2[0]);
				y1 = re3_coord(m_re3_gl2[1]);
				xmajor = !has_y0;
			}
			if (std::isnan(x0) || std::isnan(y0) || std::isnan(x1) || std::isnan(y1) || std::isnan(c) ||
					std::fabs(x1 - x0) > FB_WIDTH || std::fabs(y1 - y0) > FB_WIDTH)
				return;
			// 3.04 bit 8, an integer line (IRIS GL without subpixel; with
			// it, and in OpenGL, bit 13 is set instead): the ends are taken
			// as whole pixels (the line routine has added half a pixel; a
			// polygon's outline comes as it is). Newport has the same two
			// kinds of line, and SGI's libraries for the other boards drop
			// the fraction in software
			if (BIT(m_re3[RE3_LINEMODE], RE3_LINEMODE_INTEGER))
				for (double *const v : { &x0, &y0, &x1, &y1 })
					*v = std::floor(*v);
			m_gl_saved = true;
			m_gl_svxmajor = xmajor;
			m_gl_sv[0] = x0; m_gl_sv[1] = y0; m_gl_sv[2] = x1; m_gl_sv[3] = y1; m_gl_sv[4] = c;
		}
		else
		{
			x0 = m_gl_sv[0]; y0 = m_gl_sv[1]; x1 = m_gl_sv[2]; y1 = m_gl_sv[3]; c = m_gl_sv[4];
			xmajor = m_gl_svxmajor;
		}
		// a new minor start moves the line across its minor axis
		if (trig_minor || n0 >= 3 || restart)
		{
			double const m = re3_coord((trig_minor ? trig : m_re3_gl0[1]) & 0x7fffffff);
			if (std::isnan(m))
				return;
			double const d = m - c;
			if (xmajor)
				y0 += d, y1 += d;
			else
				x0 += d, x1 += d;
		}
		// one step per pixel along the major axis, from the start's pixel to
		// the end's; the minor coordinate is taken at each pixel
		double const major0 = xmajor ? x0 : y0, minor0 = xmajor ? y0 : x0;
		double const dmajor = xmajor ? x1 - x0 : y1 - y0, dminor = xmajor ? y1 - y0 : x1 - x0;
		int const p0 = re3_line_px(major0), p1 = re3_line_px(major0 + dmajor);
		int const n = std::abs(p1 - p0), dir = (p1 < p0) ? -1 : 1;
		double const slope = dmajor ? dminor / dmajor : 0.0;
		// the line stipple (3.0d bits 23-8 the pattern, its bit 0 first;
		// the repeat factor in 3.04 bits 7-0) applies to every GL line:
		// both libraries turn it off with a solid pattern. The position
		// carries on from line to line and does not advance after a line's
		// last pixel, the first of the next segment of a polyline. 3.0d
		// bits 7-0 are not the repeat: the
		// libraries write the factor there too, but the GE's wide-line
		// passes write the count left for the pattern's first bit (factor -
		// 1 at its start)
		bool const stipple = true;
		unsigned const repeat = std::max(1U, unsigned(BIT(m_re3[RE3_LINEMODE], RE3_LINEMODE_REPEAT, 8)));
		// a wide line's passes: the GE steps the minor start by two pixels,
		// each pass a two-pixel stroke straddling its start, and marks the
		// last pass of an odd width with a negative start (one pixel); a
		// pass is a line command placed by a new minor start in 1.00 after
		// it. 3.04 bit 9 (set by the GE only in RGB windows: it derives it
		// from the colour scale, 16.0 in RGB and 1.0 in colour index) adds
		// the antialiasing weights of bits 12-10 to the pair
		bool const pass = trig_minor && !BIT(trig, 31);
		bool const wide = BIT(m_re3[RE3_LINEMODE], RE3_LINEMODE_WIDE) || pass;
		// a shaded line (3.03 bit 15 clear): 2.00-2.03 hold the first
		// pixel's colour as GL's float (16 + c for a component, 1 + i /
		// 4096 for an index), whose mantissa is the 8.11 value, and
		// 2.12-2.15 the step per pixel of increasing major coordinate
		// (8.11), taken away along a line that goes the other way (as for
		// polygon spans); a flat line comes with zero steps
		bool const gouraud = !BIT(m_re3[RE3_MODE], RE3_MODE_FLAT);
		double const cdir = (dmajor < 0) ? -1.0 : 1.0;
		bool const rgb = !BIT(m_re3[RE3_MODE], RE3_MODE_CI);
		double const cmax = rgb ? double(0xff << 11 | 0x7ff) : double(0xfff << 11 | 0x7ff);
		// 3.04 bit 13 (OpenGL, and IRIS GL with subpixel): the line's last
		// pixel is left for the next segment, as OpenGL's lines cover their
		// first pixel up to but not including their last
		int const last = n - (BIT(m_re3[RE3_LINEMODE], RE3_LINEMODE_SKIPLAST) ? 1 : 0);
		for (int i = 0; i <= last; i++)
		{
			int const p = p0 + dir * i;
			double const m = minor0 + slope * i * dir;
			if (!stipple || BIT(m_re3[RE3_LINESTYLE], 8 + (m_ls_pos / repeat) % 16))
			{
				u32 v[4];
				if (gouraud)
					for (int c = 0; c < 4; c++)
						v[c] = u32(std::clamp(double(m_re3[RE3_RED + c] & 0x7fffff) + cdir * double(s32(m_re3[RE3_DX_R + c])) * i, 0.0, cmax));
				if (!wide && gouraud)
				{
					int const px = xmajor ? p : re3_line_px(m), py = xmajor ? re3_line_px(m) : p;
					if (px >= 0 && px < int(FB_WIDTH) && py >= 0 && py < int(FB_HEIGHT))
						re3_shaded_put(m_fb[py * FB_WIDTH + px], v, px, py);
				}
				else if (!wide)
					re3_gl_plot(xmajor ? p : re3_line_px(m), xmajor ? re3_line_px(m) : p);
				else
					re3_aa_pair(p, m, xmajor, gouraud ? v : nullptr);
			}
			if (stipple && i < n)
				m_ls_pos++;
		}
	}
	else if (span)
	{
		double const x0 = re3_coord(m_re3[RE3_XA]), x1 = re3_coord(m_re3[RE3_XC]), y = re3_coord(m_re3[RE3_XB]);
		if (std::isnan(x0) || std::isnan(x1) || std::isnan(y))
			return;
		// steps of whole pixels, 0.00 in x and 0.08 in rows (0x8000 is one):
		// a point one pixel to the right, a screen box's outline (IRIS GL's
		// sboxi) four spans, one along each side. At least one pixel is
		// drawn, and the end is left out: the next side starts there
		int const dx = s32(m_re3[RE3_DXA]) / 0x8000, dy = s32(m_re3[RE3_DXB]) / 0x8000;
		if (!dx && !dy)
			return;
		double const from = dx ? x0 : y, to = x1;
		bool const back = (dx ? dx : dy) < 0;
		int const first = back ? int(std::floor(from)) : int(std::ceil(from));
		int const count = std::max(1, back ? first - int(std::floor(to)) : int(std::ceil(to)) - first);
		int px = dx ? first : int(std::ceil(x0)), py = dx ? re3_point_px(y) : first;
		for (int i = 0; i < std::min(count, int(FB_WIDTH)); i++, px += dx, py += dy)
			re3_gl_plot(px, py);
	}
}

void sgi_gr2_device::re3_gl_plot(int x, int y)
{
	if (x >= 0 && x < int(FB_WIDTH) && y >= 0 && y < int(FB_HEIGHT))
		re3_put(m_fb[y * FB_WIDTH + x], re3_colour(x, y));
}

/*
 * One step of a two-pixel line (3.04 bit 9): the two pixels whose centres
 * straddle the minor coordinate m, both in the colour, or for antialiasing
 * (bits 12-10) weighted by its distance from them. The weights
 * are a table of eight 4-bit intensities in 3.1e:3.1d (entry 0 in 3.1e
 * bits 15-12), indexed by the top three bits of the fraction f of m:
 * entry f for the far pixel, 7 - f for the near one (IRIS GL loads 2, 4,
 * 6, 7, 8, 9, 11, 13, the ramp its LG1 back end loads for the same
 * two-pixel passes). In colour index modes the weight replaces the low four
 * bits of the index (a 16-entry ramp in the colour map); RGB pixels are
 * blended towards the colour by weight / 15. The RE3's slope correction
 * and endpoint filtering are not modelled.
 */
// a pixel from 8.11 components (an index in the first), as a shaded line
// writes it
void sgi_gr2_device::re3_shaded_put(u32 &px, u32 const *v, int x, int y)
{
	u32 const pix = BIT(m_re3[RE3_MODE], RE3_MODE_CI) ? re3_ci(v[0], x, y) : re3_rgb(v[0], v[1], v[2], x, y);
	m_re3_apix = s32(v[3]);
	re3_put(px, pix);
	m_re3_apix = -1;
}

void sgi_gr2_device::re3_aa_pair(int major, double m, bool xmajor, u32 const *shade)
{
	int const lo = int(std::floor(m));
	unsigned const f = std::min(7U, unsigned((m - lo) * 8.0));
	u32 const table = (m_re3[RE3_AAWEIGHT_HI] & 0xffff) << 16 | (m_re3[RE3_AAWEIGHT_LO] & 0xffff);
	for (int k = 0; k < 2; k++)
	{
		int const x = xmajor ? major : lo + k;
		int const y = xmajor ? lo + k : major;
		if (x < 0 || x >= int(FB_WIDTH) || y < 0 || y >= int(FB_HEIGHT))
			continue;
		u32 &px = m_fb[y * FB_WIDTH + x];
		if (!BIT(m_re3[RE3_LINEMODE], RE3_LINEMODE_AA, 3))
		{
			// without the weights both pixels take the colour (the wide-line
			// passes' two-pixel strokes), shaded or flat
			if (shade)
				re3_shaded_put(px, shade, x, y);
			else
				re3_put(px, re3_colour(x, y));
			continue;
		}
		unsigned const w = BIT(table, 28 - 4 * (k ? f : 7 - f), 4);
		if (BIT(m_re3[RE3_MODE], RE3_MODE_CI))
		{
			re3_put(px, (re3_colour() & ~0xfU) | w);
			continue;
		}
		u32 r, g, b;
		re3_unpack(px, r, g, b);
		auto const mix = [w](u32 d, u32 s) -> u32 { return u32(int(d) + (int(re3_comp(s)) - int(d)) * int(w) / 15); };
		m_re3_noblend = true;
		re3_put(px, re3_rgb(mix(r, m_re3[RE3_RED]) << 11, mix(g, m_re3[RE3_GREEN]) << 11, mix(b, m_re3[RE3_BLUE]) << 11, x, y));
		m_re3_noblend = false;
	}
}

void sgi_gr2_device::re3_line_fixed()
{
	int x = int(std::ceil(re3_coord(m_re3[RE3_XA])));
	int y = int(std::floor(re3_coord(m_re3[RE3_XB])));
	int const end = int(std::floor(re3_coord(m_re3[RE3_XC])));
	int const dx = s32(m_re3[RE3_DXA]) / 0x8000;
	int const dy = s32(m_re3[RE3_DXB]) / 0x8000;
	u32 const color = re3_colour();
	if (!dx && !dy)
		return;
	for (int n = 0; n < 4096; n++)
	{
		if (x >= 0 && x < int(FB_WIDTH) && y >= 0 && y < int(FB_HEIGHT))
		{
			u32 &px = m_fb[y * FB_WIDTH + x];
			re3_put(px, color);
		}
		if (dx ? (x == end) : (y == end))
			break;
		x += dx;
		y += dy;
	}
}

// an image word: four 8-bit pixels, the leftmost in bits 31-24; each
// row starts at the pixel phase (3.07 bits 11-10) of its first word, ends at
// x end, and the next starts on the next word, one row down
void sgi_gr2_device::re3_image_fixed(u32 pixels)
{
	m_re3_rows--;
	int const x0 = int(std::ceil(re3_coord(m_re3[RE3_XA])));
	int const x1 = int(std::ceil(re3_coord(m_re3[RE3_XB]))) - 1;
	// pixels a word by the host pixel size (3.07 bits 4-3: 0 32-bit, 1
	// 16-bit, 2 8-bit), the first in the high bits
	unsigned const size = BIT(m_re3[RE3_XFERMODE], RE3_XFERMODE_HOSTSIZE, 2);
	unsigned const ppw = (size == 2) ? 4 : (size == 1) ? 2 : 1;
	unsigned const bits = 32 / ppw;
	// each pixel 3.10 times along x (IRIS GL's rectzoom), as in a DMA span
	unsigned const zoom = re3_zoom();
	for (unsigned n = m_re3_byte * ppw / 4 * zoom; n < ppw * zoom && m_re3_x <= x1; n++, m_re3_x++)
	{
		unsigned const i = n / zoom;
		int const x = m_re3_x;
		int const y = m_re3_y;
		if (x < 0 || x >= int(FB_WIDTH) || y < 0 || y >= int(FB_HEIGHT))
			continue;
		u32 &px = m_fb[y * FB_WIDTH + x];
		u32 v = BIT(pixels, 32 - bits * (i + 1), bits);
		if (size == 0 && BIT(m_re3[RE3_XFERMODE], RE3_XFERMODE_ABGR) && rgb24())
			v = pixels & 0xffffff;
		else if (size == 0 && rgb12())
			v = re3_pack_abgr(pixels); // with or without 3.07 bit 16 (the X server's 12-bit images)
		else if (size == 0 && !BIT(m_re3[RE3_MODE], RE3_MODE_CI) && BIT(m_re3[RE3_XFERMODE], RE3_XFERMODE_ABGR))
		{
			// a 32-bit RGB pixel (GL's lrectwrite: ABGR) packed into the
			// 8-bit RGB pixel, red 7-5, blue 4-3, green 2-0
			u32 const r = BIT(pixels, 0, 8), g = BIT(pixels, 8, 8), b = BIT(pixels, 16, 8);
			v = (r & 0xe0) | ((b >> 3) & 0x18) | (g >> 5);
		}
		else if (ci12())
			v = ci_pixel(v);
		m_re3_host = true;
		re3_put(px, v);
		m_re3_host = false;
	}
	m_re3_byte = 0;
	if (m_re3_x > x1)
	{
		m_re3_x = x0;
		m_re3_y--;
		m_re3_byte = BIT(m_re3[RE3_XFERMODE], RE3_XFERMODE_PHASE, 2);
	}
}

// a pattern word (glyphs, mono images, stippled spans): 32 pixels, the
// leftmost in bit 31, the current colour where a bit is set; a row wider
// than 32 pixels takes several words, and the next word after the row's end
// starts the row below
void sgi_gr2_device::re3_pattern_fixed(u32 bits)
{
	m_re3_rows--;
	int const y = m_re3_y;
	int const x0 = m_re3_x;
	int const x1 = int(std::ceil(re3_coord(m_re3[RE3_XB]))) - 1;
	int const w = std::min(x1 - x0 + 1, 32);
	m_re3_x += 32;
	if (m_re3_x > x1)
	{
		m_re3_x = int(std::ceil(re3_coord(m_re3[RE3_XA])));
		m_re3_y--;
	}
	if (y < 0 || y >= int(FB_HEIGHT) || w <= 0)
		return;

	// clear bits are left alone, or with 3.03 bit 14 (opaque: X image text,
	// opaque stipples, CopyPlane) take the background colour 3.0e
	// the pattern colour is 3.0f: in colour-index mode the index (X text:
	// the X server's glyph token sets only 3.0f, leaving 2.00 at a fill's
	// colour; GL's glBitmap: the raster colour index), in RGB mode (3.03
	// bit 13 clear) a packed ABGR word (glBitmap's current raster colour)
	// packed into the RGB pixel
	u32 color;
	if (BIT(m_re3[RE3_MODE], RE3_MODE_CI))
		color = ci_pixel(m_re3[RE3_PATCOLOR]);
	else
	{
		u32 const c = m_re3[RE3_PATCOLOR];
		color = rgb24() ? (c & 0xffffff) : rgb12() ? re3_pack_abgr(c) : (BIT(c, 0, 8) & 0xe0) | ((BIT(c, 16, 8) >> 3) & 0x18) | (BIT(c, 8, 8) >> 5);
	}
	bool const opaque = BIT(m_re3[RE3_MODE], RE3_MODE_OPAQUE);
	for (int i = 0; i < w; i++)
	{
		int const x = x0 + i;
		if (x < 0 || x >= int(FB_WIDTH) || (!opaque && !BIT(bits, 31 - i)))
			continue;
		u32 &px = m_fb[y * FB_WIDTH + x];
		re3_put(px, BIT(bits, 31 - i) ? color : m_re3[RE3_BGCOLOR]);
	}
}

/*
 * The tile funnel (funnel start bit 6, the IRIX tile fill 0x141): a DMA
 * span filled from a tile in the GE's tile memory, four 8-bit pixels a
 * word, the leftmost in the high byte. Parameters by memory code:
 * 0x04 the first word (start row, word of the start x), 0x08 the start
 * row, 0x09 words per tile row - 1, 0x0b tile rows left before the tile
 * wraps, 0x0d the first row's word for the start x, 0x0a span rows - 1;
 * RE3 3.07 bits 11:10 the first pixel within the first word.
 */
void sgi_gr2_device::funnel_tile()
{
	u32 const wpr = m_funnel_param[0x09] + 1;
	u32 const xoff = m_funnel_addr - m_funnel_param[0x08];
	u32 const row0 = m_funnel_param[0x0d] - xoff;
	u32 rowstart = m_funnel_param[0x08];
	u32 const height = (rowstart - row0) / wpr + m_funnel_param[0x0b] + 1;
	u32 rowsleft = m_funnel_param[0x0b];
	unsigned const phase = BIT(m_re3[RE3_XFERMODE], RE3_XFERMODE_PHASE, 2);
	int const x0 = int(std::ceil(re3_coord(m_re3[RE3_XA])));
	int const x1 = int(std::floor(re3_coord(m_re3[RE3_XB])));
	int const width = x1 - x0 + 1;
	LOGMASKED(LOG_RE3, "funnel tile from 0x%04x, %u words a row, %u rows, phase %u\n", m_funnel_addr, wpr, height, phase);

	// one-bit tiles (stipples, 3.07 bits 4-3 = 3): 32 pixels a word, the
	// first at bit 3.07 bits 14-10 counting down; set bits take the colour
	// (2.00), clear ones are left alone or, opaque (3.03 bit 14), take the
	// background colour 3.0e
	u32 const color = re3_colour();
	bool const opaque = BIT(m_re3[RE3_MODE], RE3_MODE_OPAQUE);
	int const zoom = m_dma_write ? int(re3_zoom()) : 1;
	for (unsigned rows = 0; m_dma_active && width > 0 && rows < 4096; rows++)
	{
		u32 w = rowstart + xoff;
		if (m_dma_mono)
		{
			unsigned b = m_dma_phase;
			for (int i = 0; i < width && m_dma_active; i++)
			{
				bool const set = BIT(ge_mem(w), b);
				re3_dma(set ? color : m_re3[RE3_BGCOLOR], set || opaque);
				if (b-- == 0)
				{
					b = 31;
					w = (w - rowstart == wpr - 1) ? rowstart : w + 1;
				}
			}
		}
		else
		{
			// the span's host pixel size (3.07 bits 4-3), the leftmost
			// pixel in the high bits; a zoomed write (3.10) puts each
			// pixel that many times (OpenGL's zoomed pixel write, 0x0b8)
			unsigned const bits = 32 / m_dma_ppw;
			unsigned b = m_dma_phase;
			for (int i = 0; i < width && m_dma_active; i += zoom)
			{
				re3_dma(BIT(ge_mem(w), 32 - bits * (b + 1), bits));
				if (++b == m_dma_ppw)
				{
					b = 0;
					w = (w - rowstart == wpr - 1) ? rowstart : w + 1;
				}
			}
		}
		if (rowsleft-- == 0)
		{
			rowstart = row0;
			rowsleft = height - 1;
		}
		else
			rowstart += wpr;
	}
}

/*
 * One pixel write: RE3 3.03 bits 3-0 the logic op, as X's GC functions
 * (0 clear, 3 copy, 6 xor, 15 set), when bit 4 is set (the IRIX
 * microcode sets it, 0x40a410 + op); then the write mask 3.00.
 */
void sgi_gr2_device::re3_put(u32 &px, u32 src)
{
	re3_put_pixel(px, src);
	m_re3_src_valid = false;
}

// a pixel of the planes shown changed: for the next screen update
inline void sgi_gr2_device::mark_pixel(size_t n)
{
	m_damage.mark(int(n % FB_WIDTH), int(n / FB_WIDTH));
}

void sgi_gr2_device::re3_put_pixel(u32 &px, u32 src)
{
	// the screen masks (3.13 x max << 11 | x min, 3.14 y max << 10 | y min):
	// every pixel write is clipped to them, a GL context's window
	// rectangle (the GE clips geometry; glyphs and pixel writes rely on
	// this: IRIS GL text runs past a window's edge)
	{
		int const o = int(&px - m_fb.get()), x = o % int(FB_WIDTH), y = o / int(FB_WIDTH);
		bool const in1 = x >= int(BIT(m_re3[RE3_SCRMASK_X], RE3_SCRMASK_X_MIN, 11)) && x <= int(BIT(m_re3[RE3_SCRMASK_X], RE3_SCRMASK_X_MAX, 11)) && y >= int(BIT(m_re3[RE3_SCRMASK_Y], RE3_SCRMASK_Y_MIN, 10)) && y <= int(BIT(m_re3[RE3_SCRMASK_Y], RE3_SCRMASK_Y_MAX, 10));
		// mask 2 (3.15/3.16, same layout), on with 3.12 bit 1; bits 3-2
		// combine it with mask 1: 1 = mask 1 minus mask 2 (the kernel loads
		// a GL window's one obscured rectangle there when the window needs
		// no clip IDs, 3.12 = 7), 3 = either mask (a window visible in two
		// rectangles, one in each, 3.12 = 0xf), otherwise both (X's GC clip
		// rectangle, 3.12 = 0xa)
		bool pass = in1;
		if (BIT(m_re3[RE3_SCRMASK_CTL], 1))
		{
			bool const in2 = x >= int(BIT(m_re3[RE3_SCRMASK2_X], RE3_SCRMASK_X_MIN, 11)) && x <= int(BIT(m_re3[RE3_SCRMASK2_X], RE3_SCRMASK_X_MAX, 11)) && y >= int(BIT(m_re3[RE3_SCRMASK2_Y], RE3_SCRMASK_Y_MIN, 10)) && y <= int(BIT(m_re3[RE3_SCRMASK2_Y], RE3_SCRMASK_Y_MAX, 10));
			switch (BIT(m_re3[RE3_SCRMASK_CTL], 2, 2))
			{
			case 1: pass = in1 && !in2; break;
			case 3: pass = in1 || in2; break;
			default: pass = in1 && in2; break;
			}
		}
		if (!pass)
			return;
	}
	u8 &c = m_cid[&px - m_fb.get()];
	// 3.09 bits 15-12: the clip-ID planes written, not the colour; the value
	// is 3.09 bits 11-8 for a fill (X: 0xf000 outside, 0xf100 a GL window's
	// visible rectangles) and the pixel's low bits for host data (IDE
	// gr2_chkcidpixels: 0xf000, then host pixels)
	if (BIT(m_re3[RE3_CIDCTL], RE3_CIDCTL_WRITE, 4))
	{
		u8 const cm = BIT(m_re3[RE3_CIDCTL], RE3_CIDCTL_WRITE, 4);
		u8 const cv = m_re3_host ? u8(src) : u8(BIT(m_re3[RE3_CIDCTL], RE3_CIDCTL_VALUE, 4));
		c = (c & ~cm) | (cv & cm);
		return;
	}
	// bit 4: a pixel is written only where its clip ID matches 3.10 in the
	// bits of the mask in bits 3-0 (GL draws with 0x1f; the kernel's GL
	// context loads 3.10 with its window's ID, which X writes over the
	// window's visible rectangles; X's own context loads 0)
	if (BIT(m_re3[RE3_CIDCTL], RE3_CIDCTL_TEST) && ((c ^ m_re3[RE3_CIDREF]) & BIT(m_re3[RE3_CIDCTL], RE3_CIDCTL_MASK, 4)))
		return;
	// the Z planes (Z boards): a clear writes BGCOLOR there (ZMODE CLEAR);
	// a pixel with a depth is compared with the stored one (ZMODE FUNC,
	// IRIS GL's ZF_ codes) and, passing, stores it, both through ZMASK.
	// With 3.06 bit 23 the stencil planes are tested first: bits 3-0 the
	// reference, 6-4 the function (GL's order: never, less, equal, lequal,
	// greater, notequal, gequal, always; the reference compared with the
	// stored value), 10-7 the mask; then bits 13-11 the operation when the
	// stencil test fails, 16-14 when the depth test fails, 19-17 when both
	// pass (0 keep, 1 invert, 3 replace with the reference, 4 increment,
	// both clamped; 2 zero and 5 decrement assumed). A clear (ZMODE CLEAR)
	// writes whatever the stencil test says, which still picks the
	// operation: GL's depth clear fills with an EQUAL test and replace on
	// both outcomes, the reference toggled each clear, so a clear leaves
	// every pixel with the reference its frame then draws with
	if (has_zbuffer())
	{
		int const n = int(&px - m_fb.get());
		s32 &zs = m_zb[n];
		u32 const zm = m_re3[RE3_ZMASK] & 0xffffff;
		u32 const st = m_re3[RE3_STENCIL];
		bool const stencil = BIT(st, 23);
		bool const clear = BIT(m_re3[RE3_ZMODE], RE3_ZMODE_CLEAR);
		bool spass = true;
		u8 &ss = m_stencil[n];
		auto const stencil_op = [&ss, st] (unsigned op)
		{
			switch (op)
			{
			case 1: ss = ~ss & 0xf; break;
			case 2: ss = 0; break;
			case 3: ss = st & 0xf; break;
			case 4: if (ss < 0xf) ss++; break;
			case 5: if (ss) ss--; break;
			default: break;
			}
		};
		if (stencil)
		{
			u8 const sm = BIT(st, 7, 4);
			u8 const ref = st & sm, val = ss & sm;
			bool pass;
			switch (BIT(st, 4, 3))
			{
			case 0: pass = false; break;
			case 1: pass = ref < val; break;
			case 2: pass = ref == val; break;
			case 3: pass = ref <= val; break;
			case 4: pass = ref > val; break;
			case 5: pass = ref != val; break;
			case 6: pass = ref >= val; break;
			default: pass = true; break;
			}
			if (!pass)
			{
				stencil_op(BIT(st, 11, 3));
				if (!clear)
					return;
				spass = false;
			}
		}
		if (clear)
			zs = util::sext((u32(zs) & ~zm) | (m_re3[RE3_BGCOLOR] & zm), 24);
		else if (m_re3_zpix && BIT(m_re3[RE3_ZMODE], RE3_ZMODE_ENABLE))
		{
			s32 const z = m_re3_zval;
			bool pass;
			switch (BIT(m_re3[RE3_ZMODE], RE3_ZMODE_FUNC, 3))
			{
			case 0: pass = false; break;
			case 1: pass = z < zs; break;
			case 2: pass = z == zs; break;
			case 3: pass = z <= zs; break;
			case 4: pass = z > zs; break;
			case 5: pass = z != zs; break;
			case 6: pass = z >= zs; break;
			default: pass = true; break;
			}
			if (!pass)
			{
				if (stencil)
					stencil_op(BIT(st, 14, 3));
				return;
			}
			zs = util::sext((u32(zs) & ~zm) | (u32(z) & zm), 24);
		}
		if (stencil && spass)
			stencil_op(BIT(st, 17, 3));
	}
	u32 const mask = m_re3[RE3_PLANEMASK];
	auto const logic = [this] (u32 s, u32 d) -> u32
	{
		switch (m_re3[RE3_MODE] & 0xf)
		{
		case 0x0: return 0;
		case 0x1: return s & d;
		case 0x2: return s & ~d;
		case 0x3: return s;
		case 0x4: return ~s & d;
		case 0x5: return d;
		case 0x6: return s ^ d;
		case 0x7: return s | d;
		case 0x8: return ~(s | d);
		case 0x9: return ~(s ^ d);
		case 0xa: return ~d;
		case 0xb: return s | ~d;
		case 0xc: return ~s;
		case 0xd: return ~s | d;
		case 0xe: return ~(s & d);
		default: return ~0U;
		}
	};
	// the aux planes (3.02, their write mask): bits 1-0 the pop-up planes,
	// bits 3-2 the overlay planes; a pixel's index goes into the field the
	// mask selects (all four with mask 0xf), a logic op's destination being
	// that field (X clears them with 0xf, GL's OVERDRAW writes 0xc)
	if (u8 const am = m_re3[RE3_AUXMASK] & 0xf)
	{
		u8 &a = m_aux[&px - m_fb.get()];
		unsigned const shift = (am == 0xc) ? 2 : 0;
		u32 const d = (a & am) >> shift;
		u32 const v = BIT(m_re3[RE3_MODE], RE3_MODE_LOGICEN) ? logic(src, d) : src;
		u8 const n = (a & ~am) | ((v << shift) & am);
		if (n != a)
		{
			a = n;
			mark_pixel(&px - m_fb.get());
		}
	}
	u32 v = src;
	// blending: 3.03 bit 21 (GL's alpha blends), or any factors other than
	// source one, destination zero (OpenGL's glBlendFunc(GL_ONE, GL_ONE)
	// comes with bit 21 clear)
	bool const blend = BIT(m_re3[RE3_MODE], RE3_MODE_BLEND) || BIT(m_re3[RE3_MODE], RE3_MODE_SFACTOR, 6) != 1;
	if (blend && !BIT(m_re3[RE3_MODE], RE3_MODE_CI) && !m_re3_host && !m_re3_noblend)
		v = re3_blend(px, src);
	else if (BIT(m_re3[RE3_MODE], RE3_MODE_LOGICEN))
		v = logic(src, px);
	v = (px & ~mask) | (v & mask);
	if (v != px)
	{
		px = v;
		mark_pixel(&px - m_fb.get());
	}
}

// an RGB pixel's components widened to 8 bits (a 4-bit pixel from the
// buffer the write mask selects)
void sgi_gr2_device::re3_unpack(u32 px, u32 &r, u32 &g, u32 &b) const
{
	if (rgb24())
	{
		r = BIT(px, 0, 8);
		g = BIT(px, 8, 8);
		b = BIT(px, 16, 8);
		return;
	}
	if (rgb12())
	{
		u32 const p = BIT(px, (m_re3[RE3_PLANEMASK] & 0xfff000) ? 12 : 0, 12);
		g = BIT(p, 0, 4) * 0x11;
		r = BIT(p, 4, 4) * 0x11;
		b = BIT(p, 8, 4) * 0x11;
		return;
	}
	if (rgb4())
	{
		u32 const p = BIT(px, (m_re3[RE3_PLANEMASK] & 0xf0) ? 4 : 0, 4);
		r = BIT(p, 3) * 0xff;
		g = BIT(p, 1, 2) * 0x55;
		b = BIT(p, 0) * 0xff;
		return;
	}
	u32 const r3 = BIT(px, 5, 3), g3 = BIT(px, 0, 3);
	r = (r3 << 5) | (r3 << 2) | (r3 >> 1);
	g = (g3 << 5) | (g3 << 2) | (g3 >> 1);
	b = BIT(px, 3, 2) * 0x55;
}

/*
 * Blending (3.03 bit 21, GL's blend enable): source factor in bits 6-4,
 * destination factor in bits 9-7, as GL's blend function tokens send them
 * (0 zero, 1 one, 2 the other's colour, 3 one minus it, 4 source alpha, 5
 * one minus it); the source alpha is 2.03 (8.11, 1.0 = 256), interpolated
 * across a Gouraud polygon like the colour (2.09/2.0f/2.15). The 8-bit
 * board has no alpha planes: destination alpha (6, 7) reads as 1. The
 * source is the colour before dithering (the pixel's own components when
 * it was not computed from one); the result is dithered.
 */
u32 sgi_gr2_device::re3_blend(const u32 &px, u32 src) const
{
	u32 s[3], d[3];
	if (m_re3_src_valid && src == m_re3_src_px)
		s[0] = m_re3_src[0], s[1] = m_re3_src[1], s[2] = m_re3_src[2];
	else
		re3_unpack(src, s[0], s[1], s[2]);
	re3_unpack(px, d[0], d[1], d[2]);
	// alpha as 0-256 like the colour factors below (GL's 1.0 arrives as
	// 255/256 from the FIFO's clamp)
	u32 const a8 = std::min<u32>(BIT((m_re3_apix >= 0) ? u32(m_re3_apix) : m_re3[RE3_ALPHA], 11, 9), 0x100);
	u32 const sa = std::min<u32>(a8 + (a8 >> 7), 0x100);
	auto const factor = [sa](unsigned code, u32 other) -> u32
	{
		u32 const o = other + (other >> 7);	// 0-255 as 0-256
		switch (code)
		{
		case 0: return 0;
		case 1: return 0x100;
		case 2: return o;
		case 3: return 0x100 - o;
		case 4: return sa;
		case 5: return 0x100 - sa;
		case 6: return 0x100;
		default: return 0;
		}
	};
	u32 o[3];
	for (int i = 0; i < 3; i++)
		o[i] = std::min<u32>((s[i] * factor(BIT(m_re3[RE3_MODE], RE3_MODE_SFACTOR, 3), d[i]) + d[i] * factor(BIT(m_re3[RE3_MODE], RE3_MODE_DFACTOR, 3), s[i])) >> 8, 0xff);
	int const n = int(&px - m_fb.get());
	return re3_rgb(o[0] << 11, o[1] << 11, o[2] << 11, n % FB_WIDTH, n / FB_WIDTH);
}

/*
 * One DMA word of m_dma_ppw pixels (RE3 3.07 bits 4-3 at the span's start):
 * the leftmost pixel in the top bits; each row starts a new word at the
 * pixel phase (3.07 bits 11-10, in bytes). A write span takes the pixels
 * from data, a read span returns them.
 */
u32 sgi_gr2_device::re3_dma_word(u32 data)
{
	if (m_dma_ppw == 1)
		return re3_dma(data);

	int const x0 = re3_dma_x0();
	unsigned const bits = 32 / m_dma_ppw;
	u32 word = 0;
	for (unsigned b = (m_dma_x == x0) ? m_dma_phase : 0; b < m_dma_ppw && m_dma_active; b++)
	{
		unsigned const shift = 32 - bits * (b + 1);
		word |= (re3_dma(BIT(data, shift, bits)) & make_bitmask<u32>(bits)) << shift;
		if (m_dma_x == x0)
			break;
	}
	return word;
}

// how often a host pixel is written along x: IRIS GL's rectzoom sends its x
// factor to the clip-ID reference register for the pixels that follow (the GE
// repeats the rows itself for y); values outside 1-255 (X's init leaves
// 0x3ff) write it once
unsigned sgi_gr2_device::re3_zoom() const
{
	return (m_re3[RE3_CIDREF] >= 1 && m_re3[RE3_CIDREF] <= 255) ? m_re3[RE3_CIDREF] : 1;
}

// the column a DMA row starts in
int sgi_gr2_device::re3_dma_x0() const
{
	double const x = re3_coord(m_re3[RE3_XA]);
	return int(m_dma_left ? std::floor(x) : std::ceil(x));
}

/*
 * One DMA pixel, along the row and from the top row down; the span ends
 * below y start, and finish flag 1 tells the host. Without write a write
 * span skips the pixel (a clear stipple bit).
 */
u32 sgi_gr2_device::re3_dma(u32 data, bool write)
{
	// a write puts each pixel 3.10 times along x
	if (m_dma_write)
	{
		unsigned const zoom = re3_zoom();
		u32 result = 0;
		for (unsigned i = 0; i < zoom && m_dma_active; i++)
			result = re3_dma_pixel(data, write);
		return result;
	}
	return re3_dma_pixel(data, write);
}

// a 32-bit ABGR host pixel as the frame buffer holds it
u32 sgi_gr2_device::re3_abgr_pixel(u32 p) const
{
	return rgb24() ? (p & 0xffffff) : re3_pack_abgr(p);
}

// a 32-bit ABGR pixel as the 8-bit board's RGB pixel (red 7-5, blue 4-3,
// green 2-0), or as a 4-bit one (red, green 2 bits, blue) in both nibbles
u32 sgi_gr2_device::re3_pack_abgr(u32 p) const
{
	u32 const r = BIT(p, 0, 8), g = BIT(p, 8, 8), b = BIT(p, 16, 8);
	if (rgb12())
	{
		// the top four bits of each component, into both buffers
		u32 const v = (g >> 4) | (r >> 4) << 4 | (b >> 4) << 8;
		return v | v << 12;
	}
	if (rgb4())
	{
		u32 const v = (r >> 7) << 3 | (g >> 6) << 1 | (b >> 7);
		return v | v << 4;
	}
	return (r & 0xe0) | ((b >> 3) & 0x18) | (g >> 5);
}

/*
 * Read source 4: the chip's own state, one word a column. Column 0 is a
 * status or version word (its value is not known: 0), 1 to 3 the line
 * stipple as it stands: the pattern from the bit the next pixel takes, 3.1b
 * and 3.1c. A context switch away from a stippled line style saves the four
 * words in the slot, and the switch back writes 1 to 3 to their registers.
 * (A repeated bit starts over: its count is not kept.)
 */
u32 sgi_gr2_device::re3_state_word(int x) const
{
	switch (x)
	{
	case 1:
		{
			unsigned const repeat = std::max(1U, unsigned(BIT(m_re3[RE3_LINEMODE], RE3_LINEMODE_REPEAT, 8)));
			unsigned const bit = (m_ls_pos / repeat) % 16;
			u32 const pattern = BIT(m_re3[RE3_LINESTYLE], 8, 16);
			return (m_re3[RE3_LINESTYLE] & 0xff0000ff) | ((pattern >> bit | pattern << (16 - bit)) & 0xffff) << 8;
		}
	case 2: return m_re3[RE3_LSSTATE1];
	case 3: return m_re3[RE3_LSSTATE2];
	default: return 0;
	}
}

u32 sgi_gr2_device::re3_dma_pixel(u32 data, bool write)
{
	m_dma_fresh = false;
	int const x0 = re3_dma_x0();
	double const xend = re3_coord(m_re3[m_dma_span ? RE3_XC : RE3_XB]);
	int const x1 = int(m_dma_left ? std::ceil(xend) : std::floor(xend));
	int const ylim = m_dma_span ? m_dma_y - 1 : int(std::floor(re3_coord(m_re3[RE3_YMID])));

	u32 result = 0;
	if (m_dma_write && re3_stipple_load())
		m_re3_stipple[m_dma_x & 31] = data; // to the stipple RAM (the GL's finish and the context switch load its first word), not to the frame buffer
	else if (!m_dma_write && BIT(m_dma_source, 0, 3) == 4)
		result = re3_state_word(m_dma_x - x0);
	else if (m_dma_x >= 0 && m_dma_x < int(FB_WIDTH) && m_dma_y >= 0 && m_dma_y < int(FB_HEIGHT))
	{
		u32 &px = m_fb[m_dma_y * FB_WIDTH + m_dma_x];
		if (m_dma_write && write)
		{
			// a 32-bit ABGR host pixel (3.07 bit 16; IRIS GL's rectcopy
			// writes back what it read) is packed into the 8-bit board's
			// RGB pixel, or its 4-bit double-buffered one; a 12-bit RGB
			// pixel takes every 32-bit pixel from its components
			if (pixel8() && m_dma_ppw == 1 && !m_dma_mono && !BIT(m_re3[RE3_MODE], RE3_MODE_CI) && BIT(m_re3[RE3_XFERMODE], RE3_XFERMODE_ABGR))
				data = re3_pack_abgr(data);
			else if (rgb12() && m_dma_ppw == 1 && !m_dma_mono)
				data = re3_pack_abgr(data); // as host pixels: always from components
			else if (ci12() && !m_dma_mono)
				data = ci_pixel(data); // a 12-bit index into both buffers (OpenGL's double-buffered CI window writes 16-bit indices)
			m_re3_host = true;
			re3_put(px, data);
			m_re3_host = false;
		}
		else if (m_dma_source == 3)
			result = m_cid[m_dma_y * FB_WIDTH + m_dma_x]; // read source: the clip-ID planes
		else if (BIT(m_dma_source, 0, 3) == 1)
			result = m_aux[m_dma_y * FB_WIDTH + m_dma_x] >> 2; // read source 1: the overlay planes
		else if (BIT(m_dma_source, 0, 3) == 2 && has_zbuffer())
			result = u32(m_zb[m_dma_y * FB_WIDTH + m_dma_x]); // read source: the Z planes
		else if (ci12() && !m_dma_mono)
			result = BIT(px, BIT(m_dma_source, RE3_READSRC_BACK) ? 12 : 0, 12); // a 12-bit index, the back buffer's in bits 23-12
		else if (rgb12() && m_dma_ppw == 1 && !m_dma_mono)
		{
			// a 12-bit RGB pixel (green 3-0, red 7-4, blue 11-8; the back
			// buffer's in bits 23-12) read as a 32-bit host pixel comes out
			// as ABGR, each component's four bits replicated to eight
			// (OpenGL's glReadPixels, both its RGBA fast path and its
			// generic path)
			u32 const p = BIT(px, BIT(m_dma_source, RE3_READSRC_BACK) ? 12 : 0, 12);
			result = 0xff000000 | (BIT(p, 8, 4) * 0x11) << 16 | (BIT(p, 0, 4) * 0x11) << 8 | BIT(p, 4, 4) * 0x11;
		}
		else if (pixel8() && m_dma_ppw == 1 && !m_dma_mono && !BIT(m_re3[RE3_MODE], RE3_MODE_CI) && rgb4())
		{
			// a double-buffered 4-bit pixel (red, green 2 bits, blue), the
			// back buffer's in bits 7-4 (read source 3.0b bit 3)
			u32 const p = BIT(px, BIT(m_dma_source, RE3_READSRC_BACK) ? 4 : 0, 4);
			result = 0xff000000 | (BIT(p, 0) * 0xff) << 16 | (BIT(p, 1, 2) * 0x55) << 8 | BIT(p, 3) * 0xff;
		}
		else if (pixel8() && m_dma_ppw == 1 && !m_dma_mono && !BIT(m_re3[RE3_MODE], RE3_MODE_CI))
		{
			// an 8-bit RGB pixel read as a 32-bit host pixel (OpenGL's
			// glReadPixels; IRIS GL reads four packed pixels a word) comes
			// out as ABGR, each component's bits replicated to 8
			u32 const r = BIT(px, 5, 3), g = BIT(px, 0, 3), b = BIT(px, 3, 2);
			result = 0xff000000 | (b * 0x55) << 16 | ((g << 5) | (g << 2) | (g >> 1)) << 8 | ((r << 5) | (r << 2) | (r >> 1));
		}
		else
			result = px;
	}

	m_dma_x += m_dma_left ? -1 : 1;
	if (m_dma_left ? (m_dma_x < x1) : (m_dma_x > x1))
	{
		m_dma_x = x0;
		if (--m_dma_y <= ylim)
		{
			m_dma_active = false;
			m_hq[HQ_VERSION] |= STATUS_FIN1;
			LOGMASKED(LOG_RE3, "re3 dma done\n");
		}
	}

	return result;
}
