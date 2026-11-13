// license:BSD-3-Clause
// copyright-holders:blythe

/*
 * SGI GR2 (Express) graphics: XS, XS24 and Elan.
 *
 * Board address map (offsets from the board base, 0x1f000000 on the IRIS
 * Indigo):
 *   0x00000-0x1ffff  shared data RAM (shram), 32K words
 *   0x40000-0x407ff  graphics FIFO: a write to 0x40000 + 4 * t enters token t
 *                    with the data word
 *   0x60000-0x67fff  HQ2 microcode RAM, one 24-bit word per location
 *   0x68000-0x69fff  GE7 register windows, 0x400 bytes each (eight); a window
 *                    holds the GE's RAM0, 256 words
 *   0x6a000-0x6a11f  HQ2 registers
 *   0x6c000-0x6c00f  board straps RD0-RD3
 *   0x6c020-0x6c7ff  clock, VC1 (0x6c040), DACs, XMAP5s, RE3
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
 * TODO: the HQ2 command engine and GE sequencer, the GE7 datapath, the
 * RE3, the XMAP5s and the display.
 */

#include "emu.h"
#include "sgi_gr2.h"

#define LOG_FIFO    (1U << 1)
#define LOG_HQ      (1U << 2)
#define LOG_GE      (1U << 3)
#define LOG_MISC    (1U << 4)
#define LOG_UCODE   (1U << 5)

#define VERBOSE (LOG_GENERAL | LOG_FIFO | LOG_HQ | LOG_MISC)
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
	HQ_FIN3 = 0x40,
};

char const *const hq_name[0x48] =
{
	"attrjmp0", "attrjmp1", "attrjmp2", "attrjmp3", "attrjmp4", "attrjmp5", "attrjmp6", "attrjmp7",
	"attrjmp8", "attrjmp9", "attrjmp10", "attrjmp11", "attrjmp12", "attrjmp13", "attrjmp14", "attrjmp15",
	"version", "numge", "fin1", "fin2", "dmasync", "fifo_full_timeout", "fifo_empty_timeout", "fifo_full",
	"fifo_empty", "ge7loaducode", "gedma", "hq_gepc", "gepc", "intr", "unstall", "mystery",
	"refresh",
};

// RAM0 words of GE 0 that stage a GE7 microcode word, and its revision
constexpr unsigned RAM0_UCODE = 0xf8;
constexpr unsigned RAM0_REVISION = 0xfd;

constexpr unsigned GE_WINDOWS = 8;
constexpr unsigned GE_UCODE_WORDS = 0x10000;

} // anonymous namespace

sgi_gr2_device::sgi_gr2_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
	: device_t(mconfig, SGI_GR2, tag, owner, clock)
	, m_screen(*this, "screen")
	, m_vc1(*this, "vc1")
	, m_config(*this, "CONFIG")
	, m_vblank_cb(*this)
	, m_board(BOARD_XS)
{
}

static INPUT_PORTS_START(sgi_gr2)
	PORT_START("CONFIG")
	PORT_CONFNAME(0x03, 0x00, "Express board")
	PORT_CONFSETTING(0x00, "XS (1 GE7, 8 bitplanes)")
	PORT_CONFSETTING(0x01, "XS24 (1 GE7, 24 bitplanes)")
	PORT_CONFSETTING(0x02, "XS24Z (1 GE7, 24 bitplanes, Z buffer)")
	PORT_CONFSETTING(0x03, "Elan (4 GE7s, 24 bitplanes, Z buffer)")
INPUT_PORTS_END

ioport_constructor sgi_gr2_device::device_input_ports() const
{
	return INPUT_PORTS_NAME(sgi_gr2);
}

void sgi_gr2_device::device_add_mconfig(machine_config &config)
{
	SGI_VC1(config, m_vc1, 107'352'000);

	SCREEN(config, m_screen, SCREEN_TYPE_RASTER);
	// 1280x1024 at 60 Hz
	m_screen->set_raw(107'352'000, 1680, 0, 1280, 1065, 0, 1024);
	m_screen->set_screen_update(FUNC(sgi_gr2_device::screen_update));
	m_screen->screen_vblank().set([this](int state) { m_vblank_cb(state); });
}

void sgi_gr2_device::device_start()
{
	m_shram = std::make_unique<u32[]>(0x8000);
	m_hqucode = std::make_unique<u32[]>(0x2000);
	m_ram0 = std::make_unique<u32[]>(GE_WINDOWS * 256);
	m_geucode = std::make_unique<u32[]>(GE_UCODE_WORDS * 5);

	save_pointer(NAME(m_shram), 0x8000);
	save_pointer(NAME(m_hqucode), 0x2000);
	save_pointer(NAME(m_ram0), GE_WINDOWS * 256);
	save_pointer(NAME(m_geucode), GE_UCODE_WORDS * 5);
	save_item(NAME(m_hq));
	save_item(NAME(m_misc));
	save_item(NAME(m_board));
}

void sgi_gr2_device::device_reset()
{
	m_board = m_config->read() & 3;

	std::fill_n(m_hq, std::size(m_hq), 0);
	std::fill_n(m_misc, std::size(m_misc), 0);
	m_fifo.clear();

	// HQ2 revision in VERSION bits 31:23
	m_hq[HQ_VERSION] = 0;
	m_hq[HQ_MYSTERY] = 0xdeadbeef;
}

void sgi_gr2_device::map(address_map &map)
{
	map(0x00000, 0x1ffff).lrw32(
		NAME([this](offs_t offset) { return m_shram[offset]; }),
		NAME([this](offs_t offset, u32 data, u32 mem_mask) { COMBINE_DATA(&m_shram[offset]); }));
	map(0x40000, 0x407ff).rw(FUNC(sgi_gr2_device::fifo_r), FUNC(sgi_gr2_device::fifo_w));
	map(0x60000, 0x67fff).rw(FUNC(sgi_gr2_device::hqucode_r), FUNC(sgi_gr2_device::hqucode_w));
	map(0x68000, 0x69fff).rw(FUNC(sgi_gr2_device::ge_r), FUNC(sgi_gr2_device::ge_w));
	map(0x6a000, 0x6a11f).rw(FUNC(sgi_gr2_device::hq_r), FUNC(sgi_gr2_device::hq_w));
	// (later entries take precedence over the logged stubs)
	map(0x6c000, 0x6c7ff).rw(FUNC(sgi_gr2_device::misc_r), FUNC(sgi_gr2_device::misc_w));
	map(0x6c000, 0x6c00f).r(FUNC(sgi_gr2_device::bdvers_r));
	// byte registers, one per word, in the word's first byte (bits 31-24
	// on this big-endian bus)
	map(0x6c040, 0x6c05b).lrw32(
		NAME([this](offs_t offset) { return u32(m_vc1->read(offset)) << 24; }),
		NAME([this](offs_t offset, u32 data, u32 mem_mask) { if (ACCESSING_BITS_24_31) m_vc1->write(offset, u8(data >> 24)); }));
	// XMAP5 input FIFO status (active low: bit 0 not empty, bit 1 under
	// half full, bit 2 no overflow): writes take effect at once, so it
	// always reads empty
	map(0x6c11c, 0x6c11f).select(0x00e0).lr32(NAME([](offs_t offset) { return u32(0x06) << 24; }));
}

u32 sgi_gr2_device::screen_update(screen_device &screen, bitmap_rgb32 &bitmap, rectangle const &cliprect)
{
	bitmap.fill(0, cliprect);

	return 0;
}

u32 sgi_gr2_device::fifo_r(offs_t offset)
{
	if (!machine().side_effects_disabled())
		LOGMASKED(LOG_FIFO, "fifo_r token 0x%03x (%s)\n", offset, machine().describe_context());

	return 0;
}

void sgi_gr2_device::fifo_w(offs_t offset, u32 data)
{
	LOGMASKED(LOG_FIFO, "fifo token 0x%03x data 0x%08x (%s)\n", offset, data, machine().describe_context());

	m_fifo.emplace_back(u16(offset), data);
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
	case HQ_NUMGE:
		data = m_hq[HQ_NUMGE];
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

	default:
		break;
	}

	if (!machine().side_effects_disabled() && offset != HQ_MYSTERY && offset != HQ_GE7_LOAD_UCODE)
		LOGMASKED(LOG_HQ, "hq_r %s 0x%08x (%s)\n", offset < std::size(hq_name) && hq_name[offset] ? hq_name[offset] : "?", data, machine().describe_context());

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
			LOGMASKED(LOG_UCODE, "geucode[0x%04x] = %02x %08x %08x %08x / %07x\n", pc,
				m_geucode[pc * 5 + 3], m_geucode[pc * 5 + 2], m_geucode[pc * 5 + 1], m_geucode[pc * 5 + 0], m_geucode[pc * 5 + 4]);
		}
		return;

	case HQ_UNSTALL:
		LOGMASKED(LOG_HQ, "unstall (%u tokens queued) (%s)\n", unsigned(m_fifo.size()), machine().describe_context());
		break;

	default:
		break;
	}

	COMBINE_DATA(&m_hq[offset]);

	if (offset != HQ_GEPC)
		LOGMASKED(LOG_HQ, "hq_w %s 0x%08x (%s)\n", offset < std::size(hq_name) && hq_name[offset] ? hq_name[offset] : "?", data, machine().describe_context());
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
 * Monitor type 0 is 1280x1024 at 60 Hz.
 */
u32 sgi_gr2_device::bdvers_r(offs_t offset)
{
	bool const planes24 = m_board != BOARD_XS;
	bool const zbuffer = m_board == BOARD_XS24Z || m_board == BOARD_ELAN;

	u8 data = 0xff;
	switch (offset)
	{
	case 0: data = 0xe0 | (~3U & 0x0fU); break;           // revision 3
	case 1: data = 0xf0 | (zbuffer ? 0x00 : 0x0c); break;  // monitor bit 0 = 0
	case 2: data = 0xf0 | ((~1U & 0x3U) << 2); break;      // backend revision 1, monitor bits 0
	case 3: data = 0xc0 | (planes24 ? 0x00 : 0x3c); break;
	}

	return u32(data) << 24;
}

u32 sgi_gr2_device::misc_r(offs_t offset)
{
	if (!machine().side_effects_disabled())
		LOGMASKED(LOG_MISC, "misc_r 0x%05x (%s)\n", 0x6c000 + offset * 4, machine().describe_context());

	return m_misc[offset];
}

void sgi_gr2_device::misc_w(offs_t offset, u32 data, u32 mem_mask)
{
	LOGMASKED(LOG_MISC, "misc_w 0x%05x 0x%08x (%s)\n", 0x6c000 + offset * 4, data, machine().describe_context());

	COMBINE_DATA(&m_misc[offset]);
}
