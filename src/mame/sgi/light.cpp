// license:BSD-3-Clause
// copyright-holders:Ryan Holtz, Tyson Smith
/*
        Silicon Graphics LG1 "Light" graphics board used as
        entry level graphics in the Indigo and IRIS Crimson.
*/

/*
 * TODO:
 *  - devicify rex
 *  - slotify
 *  - later board revisions and LG2X2 dual-head variant
 *  - popup planes, VC1 display id modes beyond the palette select,
 *    command bit 11
 *
 * WIP:
 *  - passes power-on and field diagnostic graphics tests
 *  - usable for firmware graphic output
 *  - runs the IRIX desktop, with drawing errors
 */

#include "emu.h"
#include "light.h"

#define LOG_REX (1U << 1)

//#define VERBOSE (LOG_GENERAL|LOG_REX)
#include "logmacro.h"

static constexpr uint32_t x_res = 1024;
static constexpr uint32_t y_res = 768;

// VC1 cursor position of the screen's top left pixel
static constexpr int CURSOR_X_OFFSET = 140;
static constexpr int CURSOR_Y_OFFSET = 39;

enum
{
	REX15_OP_NOP                = 0x00000000,
	REX15_OP_DRAW               = 0x00000001,
	REX15_OP_LDPIXEL            = 0x00000003,
	REX15_OP_FLAG_ANTIALIAS     = 0x00000004,
	REX15_OP_FLAG_BLOCK         = 0x00000008,
	REX15_OP_FLAG_LENGTH32      = 0x00000010,
	REX15_OP_FLAG_QUADMODE      = 0x00000020,
	REX15_OP_FLAG_XMAJOR        = 0x00000040,
	REX15_OP_FLAG_XYCONTINUE    = 0x00000080,
	REX15_OP_FLAG_STOPONX       = 0x00000100,
	REX15_OP_FLAG_STOPONY       = 0x00000200,
	REX15_OP_FLAG_ENZPATTERN    = 0x00000400,
	REX15_OP_FLAG_FLINE         = 0x00000800, // also enables the line stipple pattern
	REX15_OP_FLAG_LINE          = 0x00001000,
	REX15_OP_FLAG_RGBMODE       = 0x00004000,
	REX15_OP_FLAG_DITHER        = 0x00008000,
	REX15_OP_FLAG_COLORCOMP     = 0x00010000,
	REX15_OP_FLAG_SHADE         = 0x00020000,
	REX15_OP_FLAG_ENLSPATTERN   = 0x00040000,
	REX15_OP_FLAG_LOGICSRC      = 0x00080000,
	REX15_OP_FLAG_COLORAUX      = 0x00200000,
	REX15_OP_FLAG_LSOPAQUE      = 0x00400000,
	REX15_OP_FLAG_ZOPAQUE       = 0x00800000,
	REX15_OP_FLAG_ZCONTINUE     = 0x01000000,
};

DEFINE_DEVICE_TYPE(SGI_LG1, sgi_lg1_device, "sgi_lg1", "SGI LG1")

sgi_lg1_device::sgi_lg1_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
	: device_t(mconfig, SGI_LG1, tag, owner, clock)
	, m_vc1(*this, "vc1")
	, m_lut1(*this, "lut1")
	, m_screen(*this, "screen")
{
}

void sgi_lg1_device::device_add_mconfig(machine_config &config)
{
	SGI_VC1(config, m_vc1, 64_MHz_XTAL);

	// TODO: does LUT1 differ from Bt479?
	BT479(config, m_lut1, 64_MHz_XTAL);

	SCREEN(config, m_screen, SCREEN_TYPE_RASTER);
	// TODO: video timing from VC1
	// 1024x768 at 60 Hz with blanking (1344x806 total), so vblank has a
	// duration and the retrace interrupt is seen
	m_screen->set_raw(65'000'000, 1344, 0, 1024, 806, 0, 768);
	m_screen->set_screen_update(FUNC(sgi_lg1_device::screen_update));
}

void sgi_lg1_device::device_start()
{
	m_vram = std::make_unique<u8[]>(0x10'0000); // 8xTC524256BJ-10 262,144x4 multiport dram
	m_pup = std::make_unique<u8[]>(0x10'0000);
	m_cid = std::make_unique<u8[]>(0x10'0000);

	m_command = m_aux1 = m_xstate = m_xstart = m_ystart = m_xymove = 0;
	std::fill(std::begin(m_color), std::end(m_color), 0);
	std::fill(std::begin(m_colorcur), std::end(m_colorcur), 0);
	std::fill(std::begin(m_slopecolor), std::end(m_slopecolor), 0);
	m_colorback = m_zpattern = m_lspattern = m_lsmode = m_aweight = 0;
	m_rwaux1 = m_rwaux2 = m_rwmask = m_xend = m_yend = m_xsave = m_minorslope = 0;
	std::fill(std::begin(m_smask), std::end(m_smask), 0);
	m_aux2 = m_diagvram = m_diagcid = m_wclock = m_configsel = 0;
	m_togglectxt = m_configmode = 0;
	m_xcurri = m_ycurri = 0;
	m_data = 0;

	m_damage.reset();
	m_compose_cursor.set(0, -1, 0, -1);
	m_compose_visible.set(0, -1, 0, -1);
	m_vc1_generation = m_cursor_generation = ~u32(0);
	std::fill(std::begin(m_did_mode), std::end(m_did_mode), 0);
	for (rectangle &r : m_did_area)
		r.set(0, -1, 0, -1);

	save_pointer(NAME(m_vram), 0x10'0000);
	save_pointer(NAME(m_pup), 0x10'0000);
	save_pointer(NAME(m_cid), 0x10'0000);

	save_item(NAME(m_command));
	save_item(NAME(m_aux1));
	save_item(NAME(m_xstate));
	save_item(NAME(m_xstart));
	save_item(NAME(m_ystart));
	save_item(NAME(m_xymove));
	save_item(NAME(m_color));
	save_item(NAME(m_colorcur));
	save_item(NAME(m_slopecolor));
	save_item(NAME(m_colorback));
	save_item(NAME(m_zpattern));
	save_item(NAME(m_lspattern));
	save_item(NAME(m_lsmode));
	save_item(NAME(m_aweight));
	save_item(NAME(m_rwaux1));
	save_item(NAME(m_rwaux2));
	save_item(NAME(m_rwmask));
	save_item(NAME(m_xend));
	save_item(NAME(m_yend));
	save_item(NAME(m_xsave));
	save_item(NAME(m_minorslope));
	save_item(NAME(m_aamask));
	save_item(NAME(m_xcurf));
	save_item(NAME(m_ycurf));
	save_item(NAME(m_wrmask));
	save_item(NAME(m_logicop));
	save_item(NAME(m_aux2_source));

	save_item(NAME(m_smask));
	save_item(NAME(m_aux2));
	save_item(NAME(m_diagvram));
	save_item(NAME(m_diagcid));
	save_item(NAME(m_wclock));
	save_item(NAME(m_configsel));
	save_item(NAME(m_togglectxt));
	save_item(NAME(m_configmode));
	save_item(NAME(m_xywin));

	save_item(NAME(m_xcurri));
	save_item(NAME(m_ycurri));
	save_item(NAME(m_data));
}

void sgi_lg1_device::device_reset()
{
	m_damage.reset();
	m_wrmask = 0xff;
	m_logicop = 3; // source
	m_xywin = 0x0800'0800; // window origin 0x800, 0x800: no offset
	m_aamask = 0x0f;
	m_xcurf = m_ycurf = 0;
	m_aux2_source = false;
}

void sgi_lg1_device::map(address_map &map)
{
	map(0x0000, 0x0003).select(0x0800).rw(FUNC(sgi_lg1_device::command_r), FUNC(sgi_lg1_device::command_w));
	map(0x0004, 0x0007).select(0x0800).rw(FUNC(sgi_lg1_device::aux1_r), FUNC(sgi_lg1_device::aux1_w));
	map(0x0008, 0x000b).select(0x0800).rw(FUNC(sgi_lg1_device::xstate_r), FUNC(sgi_lg1_device::xstate_w));
	map(0x000c, 0x000f).select(0x0800).rw(FUNC(sgi_lg1_device::xstarti_r), FUNC(sgi_lg1_device::xstarti_w));
	map(0x0010, 0x0013).select(0x0800).rw(FUNC(sgi_lg1_device::xstartf_r), FUNC(sgi_lg1_device::xstartf_w));
	map(0x0014, 0x0017).select(0x0800).rw(FUNC(sgi_lg1_device::xstart_r), FUNC(sgi_lg1_device::xstart_w));
	map(0x0018, 0x001b).select(0x0800).rw(FUNC(sgi_lg1_device::xendf_r), FUNC(sgi_lg1_device::xendf_w));
	map(0x001c, 0x001f).select(0x0800).rw(FUNC(sgi_lg1_device::ystarti_r), FUNC(sgi_lg1_device::ystarti_w));
	map(0x0020, 0x0023).select(0x0800).rw(FUNC(sgi_lg1_device::ystartf_r), FUNC(sgi_lg1_device::ystartf_w));
	map(0x0024, 0x0027).select(0x0800).rw(FUNC(sgi_lg1_device::ystart_r), FUNC(sgi_lg1_device::ystart_w));
	map(0x0028, 0x002b).select(0x0800).rw(FUNC(sgi_lg1_device::yendf_r), FUNC(sgi_lg1_device::yendf_w));
	map(0x002c, 0x002f).select(0x0800).rw(FUNC(sgi_lg1_device::xsave_r), FUNC(sgi_lg1_device::xsave_w));
	map(0x0030, 0x0033).select(0x0800).rw(FUNC(sgi_lg1_device::minorslope_r), FUNC(sgi_lg1_device::minorslope_w));
	map(0x0034, 0x0037).select(0x0800).rw(FUNC(sgi_lg1_device::xymove_r), FUNC(sgi_lg1_device::xymove_w));
	map(0x0038, 0x003b).select(0x0800).rw(FUNC(sgi_lg1_device::colori_r<0>), FUNC(sgi_lg1_device::colori_w<0>));
	map(0x003c, 0x003f).select(0x0800).rw(FUNC(sgi_lg1_device::colorf_r<0>), FUNC(sgi_lg1_device::colorf_w<0>));
	map(0x0040, 0x0043).select(0x0800).rw(FUNC(sgi_lg1_device::colori_r<1>), FUNC(sgi_lg1_device::colori_w<1>));
	map(0x0044, 0x0047).select(0x0800).rw(FUNC(sgi_lg1_device::colorf_r<1>), FUNC(sgi_lg1_device::colorf_w<1>));
	map(0x0048, 0x004b).select(0x0800).rw(FUNC(sgi_lg1_device::colori_r<2>), FUNC(sgi_lg1_device::colori_w<2>));
	map(0x004c, 0x004f).select(0x0800).rw(FUNC(sgi_lg1_device::colorf_r<2>), FUNC(sgi_lg1_device::colorf_w<2>));
	map(0x0050, 0x0053).select(0x0800).rw(FUNC(sgi_lg1_device::slopecolor_r<0>), FUNC(sgi_lg1_device::slopecolor_w<0>));
	map(0x0054, 0x0057).select(0x0800).rw(FUNC(sgi_lg1_device::slopecolor_r<1>), FUNC(sgi_lg1_device::slopecolor_w<1>));
	map(0x0058, 0x005b).select(0x0800).rw(FUNC(sgi_lg1_device::slopecolor_r<2>), FUNC(sgi_lg1_device::slopecolor_w<2>));
	map(0x005c, 0x005f).select(0x0800).rw(FUNC(sgi_lg1_device::colorback_r), FUNC(sgi_lg1_device::colorback_w));
	map(0x0060, 0x0063).select(0x0800).rw(FUNC(sgi_lg1_device::zpattern_r), FUNC(sgi_lg1_device::zpattern_w));
	map(0x0064, 0x0067).select(0x0800).rw(FUNC(sgi_lg1_device::lspattern_r), FUNC(sgi_lg1_device::lspattern_w));
	map(0x0068, 0x006b).select(0x0800).rw(FUNC(sgi_lg1_device::lsmode_r), FUNC(sgi_lg1_device::lsmode_w));
	map(0x006c, 0x006f).select(0x0800).rw(FUNC(sgi_lg1_device::aweight_r), FUNC(sgi_lg1_device::aweight_w));
	map(0x0070, 0x0073).select(0x0800).rw(FUNC(sgi_lg1_device::rwaux1_r), FUNC(sgi_lg1_device::rwaux1_w));
	map(0x0074, 0x0077).select(0x0800).rw(FUNC(sgi_lg1_device::rwaux2_r), FUNC(sgi_lg1_device::rwaux2_w));
	map(0x0078, 0x007b).select(0x0800).rw(FUNC(sgi_lg1_device::rwmask_r), FUNC(sgi_lg1_device::rwmask_w));
	map(0x007c, 0x007f).select(0x0800).rw(FUNC(sgi_lg1_device::smask_r<0>), FUNC(sgi_lg1_device::smask_w<0>));
	map(0x0080, 0x0083).select(0x0800).rw(FUNC(sgi_lg1_device::smask_r<1>), FUNC(sgi_lg1_device::smask_w<1>));
	map(0x0084, 0x0087).select(0x0800).rw(FUNC(sgi_lg1_device::xendi_r), FUNC(sgi_lg1_device::xendi_w));
	map(0x0088, 0x008b).select(0x0800).rw(FUNC(sgi_lg1_device::yendi_r), FUNC(sgi_lg1_device::yendi_w));

	// any access to a register through the GO page also starts the command
	map(0x0800, 0x088b).rw(FUNC(sgi_lg1_device::go_r), FUNC(sgi_lg1_device::go_w));

	// configuration registers
	map(0x4790, 0x4793).select(0x0800).rw(FUNC(sgi_lg1_device::smask_r<2>), FUNC(sgi_lg1_device::smask_w<2>));
	map(0x4794, 0x4797).select(0x0800).rw(FUNC(sgi_lg1_device::smask_r<3>), FUNC(sgi_lg1_device::smask_w<3>));
	map(0x4798, 0x479b).select(0x0800).rw(FUNC(sgi_lg1_device::smask_r<4>), FUNC(sgi_lg1_device::smask_w<4>));
	map(0x479c, 0x479f).select(0x0800).rw(FUNC(sgi_lg1_device::smask_r<5>), FUNC(sgi_lg1_device::smask_w<5>));
	map(0x47a0, 0x47a3).select(0x0800).rw(FUNC(sgi_lg1_device::smask_r<6>), FUNC(sgi_lg1_device::smask_w<6>));
	map(0x47a4, 0x47a7).select(0x0800).rw(FUNC(sgi_lg1_device::smask_r<7>), FUNC(sgi_lg1_device::smask_w<7>));
	map(0x47a8, 0x47ab).select(0x0800).rw(FUNC(sgi_lg1_device::aux2_r), FUNC(sgi_lg1_device::aux2_w));

	map(0x47d8, 0x47db).select(0x0800).rw(FUNC(sgi_lg1_device::diagvram_r), FUNC(sgi_lg1_device::diagvram_w));
	map(0x47dc, 0x47df).select(0x0800).rw(FUNC(sgi_lg1_device::diagcid_r), FUNC(sgi_lg1_device::diagcid_w));

	map(0x47e4, 0x47e7).select(0x0800).rw(FUNC(sgi_lg1_device::wclock_r), FUNC(sgi_lg1_device::wclock_w));
	map(0x47e8, 0x47eb).select(0x0800).rw(FUNC(sgi_lg1_device::dac_r), FUNC(sgi_lg1_device::dac_w));
	map(0x47ec, 0x47ef).select(0x0800).rw(FUNC(sgi_lg1_device::configsel_r), FUNC(sgi_lg1_device::configsel_w));
	map(0x47f0, 0x47f3).select(0x0800).rw(FUNC(sgi_lg1_device::vc1_r), FUNC(sgi_lg1_device::vc1_w));
	map(0x47f4, 0x47f7).select(0x0800).rw(FUNC(sgi_lg1_device::togglectxt_r), FUNC(sgi_lg1_device::togglectxt_w));
	map(0x47f8, 0x47fb).select(0x0800).rw(FUNC(sgi_lg1_device::configmode_r), FUNC(sgi_lg1_device::configmode_w));
	map(0x47fc, 0x47ff).select(0x0800).rw(FUNC(sgi_lg1_device::xywin_r), FUNC(sgi_lg1_device::xywin_w));
}

/*
 * Display composition. Only what may have changed is recomposed, as up to
 * a few rectangles (render_damage): a write to the colour or pop-up planes
 * marks its pixel; a change to the LUT1, or to anything the VC1 shows
 * other than the cursor and the display id modes, marks everything; a
 * change to a display id's mode (a double buffered window's buffer swap)
 * marks the area that showed that display id when last composed; and a
 * change to the cursor marks the area it covers now and the one it
 * covered before. The screen alternates between two bitmaps, so each mark
 * is kept for both; a bitmap not seen before is composed whole.
 */
#ifdef MAME_SGI_RENDER_DIRTY_RECTS
u32 sgi_lg1_device::screen_update(screen_device &screen, bitmap_rgb32 &bitmap, rectangle const &cliprect, render_dirty_rects &dirty)
#else
u32 sgi_lg1_device::screen_update(screen_device &screen, bitmap_rgb32 &bitmap, rectangle const &cliprect)
#endif
{
	rectangle const &visible = screen.visible_area();
	auto const grow = [] (rectangle &r, rectangle const &a)
	{
		if (r.empty())
			r = a;
		else if (!a.empty())
			r |= a;
	};

	// changes that affect the whole display
	if (m_vc1->generation() != m_vc1_generation || visible != m_compose_visible)
	{
		m_vc1_generation = m_vc1->generation();
		m_compose_visible = visible;
		m_damage.mark_all();
	}

	// which of the two bitmaps this is
	unsigned const slot = m_damage.slot(&bitmap);

	// VC1 cursor: 32x32, two planes of 4 bytes per row (most significant
	// bit leftmost) in the VC1's SRAM at CUR_EP and CUR_EP + 0x80; the
	// planes form an index (0 is transparent) into the colour map and
	// submap the cursor mode register selects
	int const cx = int(m_vc1->cursor_x()) - CURSOR_X_OFFSET;
	int const cy = int(m_vc1->cursor_y()) - CURSOR_Y_OFFSET;
	rectangle cursor(0, -1, 0, -1);
	if (m_vc1->cursor_enabled())
		cursor = rectangle(cx, cx + 31, cy, cy + 31) & visible;
	if (cursor != m_compose_cursor || m_vc1->cursor_generation() != m_cursor_generation)
	{
		m_damage.mark(m_compose_cursor);
		m_damage.mark(cursor);
		m_compose_cursor = cursor;
		m_cursor_generation = m_vc1->cursor_generation();
	}

	// display ids whose mode changed have their area recomposed
	u32 changed = 0;
	for (unsigned id = 0; id < 32; id++)
	{
		u8 const mode = m_vc1->did_mode(id);
		if (mode != m_did_mode[id])
		{
			m_did_mode[id] = mode;
			changed |= 1U << id;
			m_damage.mark(m_did_area[id]);
		}
	}

	// the area of each display id among the pixels composed now
	rectangle seen[32];
	for (rectangle &r : seen)
		r.set(0, -1, 0, -1);

	// pop-up plane values 1-3 show the colours of the VC1's aux video map;
	// 0 is transparent
	pen_t const *const pup_pens = m_lut1->palette_pens(BIT(m_vc1->auxvideo_map(), 4, 2)) + BIT(m_vc1->auxvideo_map(), 0, 4) * 0x10;
	u8 const mask = m_lut1->read_mask();
	unsigned const max_x = visible.max_x;

	// a span of a line of the display, without the cursor
	auto const compose_span = [&](u32 *const dst, int const y, int const span_x0, int const span_x1)
	{
		// the PROM and IRIX blank the screen through the VC1
		if (!m_vc1->video_enabled())
		{
			std::fill(dst + span_x0, dst + span_x1 + 1, rgb_t::black());
			return;
		}

		u8 const *const src = &m_vram[y * x_res];
		u8 const *const pup = &m_pup[y * x_res];

		// the VC1 sets the display of each run of a line through its
		// display ids (a window with its own colour map or a
		// double-buffered one is a run of its own): the palette, and for
		// 4-bit pixels the nibble shown and the 16 entries it indexes.
		// Without display id tables, 8-bit pixels and the palette the
		// RAMDAC selects
		u16 run_x[32];
		u8 run_mode[32];
		u8 run_id[32];
		unsigned const runs = m_vc1->line_runs(y, run_x, run_mode, std::size(run_x), run_id);
		for (unsigned n = 0; n < std::max(runs, 1U); n++)
		{
			unsigned const start = n ? run_x[n] : visible.min_x;
			unsigned const end = (n + 1 < runs) ? std::min<unsigned>(run_x[n + 1], max_x + 1) : max_x + 1;
			int const x0 = std::max<int>(start, span_x0);
			int const x1 = std::min<int>(end - 1, span_x1);
			if (x0 > x1)
				continue;
			if (runs)
				grow(seen[run_id[n]], rectangle(x0, x1, y, y));

			u8 const mode = runs ? run_mode[n] : 0;
			pen_t const *const pens = m_lut1->palette_pens(runs ? int(BIT(mode, 2, 2)) : -1);
			if (BIT(mode, 0))
			{
				pen_t const *const sub = pens + BIT(mode, 4, 4) * 0x10;
				unsigned const shift = BIT(mode, 1) ? 4 : 0;
				for (int x = x0; x <= x1; x++)
					dst[x] = pup[x] ? pup_pens[pup[x]] : sub[(src[x] >> shift) & 0x0f];
			}
			else
			{
				for (int x = x0; x <= x1; x++)
					dst[x] = pup[x] ? pup_pens[pup[x]] : pens[src[x] & mask];
			}
		}
	};

	// the cursor, over the pixels of a line inside r
	u16 const ep = m_vc1->cursor_ep();
	unsigned const cursor_pens = BIT(m_vc1->cursor_mode(), 14, 2) * 0x100 + BIT(m_vc1->cursor_mode(), 10, 4) * 0x10;
	auto const cursor_span = [&](u32 *const dst, int const y, rectangle const &r)
	{
		if (cursor.empty() || y < cursor.min_y || y > cursor.max_y)
			return;
		int const row = y - cy;
		u32 const p0 = u32(m_vc1->ram(ep + row * 4 + 0)) << 24 | u32(m_vc1->ram(ep + row * 4 + 1)) << 16 | u32(m_vc1->ram(ep + row * 4 + 2)) << 8 | m_vc1->ram(ep + row * 4 + 3);
		u32 const p1 = u32(m_vc1->ram(ep + 0x80 + row * 4 + 0)) << 24 | u32(m_vc1->ram(ep + 0x80 + row * 4 + 1)) << 16 | u32(m_vc1->ram(ep + 0x80 + row * 4 + 2)) << 8 | m_vc1->ram(ep + 0x80 + row * 4 + 3);
		if (!(p0 | p1))
			return;
		for (int col = 0; col < 32; col++)
		{
			int const x = cx + col;
			unsigned const index = BIT(p1, 31 - col) << 1 | BIT(p0, 31 - col);
			if (index && x >= r.min_x && x <= r.max_x)
				dst[x] = m_lut1->pen_color(cursor_pens + index);
		}
	};

	std::vector<rectangle> &area = m_damage_area;
	int const count = m_damage.take(slot, visible, area);
#if MAME_SGI_RENDER_DAMAGE_VERIFY
	// compose the whole display again and compare (what was seen is kept)
	auto const verify = [&]()
	{
		rectangle saved[32];
		std::copy(std::begin(seen), std::end(seen), saved);
		for (int i = 0; i < count; i++)
			m_verify.pixels += u64(area[i].width()) * area[i].height();
		for (int y = visible.min_y; y <= visible.max_y; y++)
		{
			compose_span(m_verify.row.data(), y, visible.min_x, visible.max_x);
			cursor_span(m_verify.row.data(), y, visible);
			u32 const *const have = &bitmap.pix(y);
			for (int x = visible.min_x; x <= visible.max_x; x++)
				if (m_verify.row[x] != have[x])
					m_verify.diffs++;
		}
		std::copy(std::begin(saved), std::end(saved), seen);
		m_verify.report("lg1");
	};
	if (!count)
		verify();
#endif
	if (!count)
		return UPDATE_HAS_NOT_CHANGED;

	for (int i = 0; i < count; i++)
	{
		rectangle const &r = area[i];
		for (int y = r.min_y; y <= r.max_y; y++)
		{
			compose_span(&bitmap.pix(y), y, r.min_x, r.max_x);
			cursor_span(&bitmap.pix(y), y, r);
		}
#ifdef MAME_SGI_RENDER_DIRTY_RECTS
		dirty.add(r);
#endif
	}

	// a display id's area grows with the pixels composed; after its buffer
	// swap the whole area was composed, so what was seen is all of it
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

void sgi_lg1_device::minorslope_w(u32 data)
{
	if (BIT(data, 31))
		data = ~(data & 0x8000'ffffU) + 1;

	m_minorslope = data & 0x1'ffffU;
}

template <unsigned Color> void sgi_lg1_device::slopecolor_w(u32 data)
{
	if (BIT(data, 31))
		data = ~(data & 0x800f'ffffU) + 1;

	m_slopecolor[Color] = ((data & 0x0008'0000U) << 1) | (data & 0x001f'ffffU);
}

/*
 * This logic assumes that there is an 8 bit latch used to interface to the
 * LUT1 and VC1. The GO signal controls whether the latch is read or written
 * by the host or by the addressed device.
 */

u32 sgi_lg1_device::dac_r(offs_t offset)
{
	if (offset & 0x200)
		m_data = m_lut1->read(m_configsel);

	return m_data;
}

void sgi_lg1_device::dac_w(offs_t offset, u32 data)
{
	// a host write loads the latch; a write to the GO address then also
	// passes it to the device (software often writes only the GO address)
	m_data = data;
	if (offset & 0x200)
	{
		m_lut1->write(m_configsel, m_data);
		m_damage.mark_all();
	}
}

u32 sgi_lg1_device::vc1_r(offs_t offset)
{
	if (offset & 0x200)
		m_data = m_vc1->read(m_configsel);

	return m_data;
}

void sgi_lg1_device::vc1_w(offs_t offset, u32 data)
{
	// a host write loads the latch; a write to the GO address then also
	// passes it to the device (software often writes only the GO address)
	m_data = data;
	if (offset & 0x200)
	{
		m_vc1->write(m_configsel, m_data);
	}
}

void sgi_lg1_device::rex_reg_w(unsigned reg, u32 data)
{
	switch (reg)
	{
	case 0x00: command_w(0, data); break;
	case 0x04: aux1_w(data); break;
	case 0x08: xstate_w(data); break;
	case 0x0c: xstarti_w(data); break;
	case 0x10: xstartf_w(data); break;
	case 0x14: xstart_w(data); break;
	case 0x18: xendf_w(data); break;
	case 0x1c: ystarti_w(data); break;
	case 0x20: ystartf_w(data); break;
	case 0x24: ystart_w(data); break;
	case 0x28: yendf_w(data); break;
	case 0x2c: xsave_w(data); break;
	case 0x30: minorslope_w(data); break;
	case 0x34: xymove_w(0, data); break;
	case 0x38: colori_w<0>(0, data); break;
	case 0x3c: colorf_w<0>(data); break;
	case 0x40: colori_w<1>(0, data); break;
	case 0x44: colorf_w<1>(data); break;
	case 0x48: colori_w<2>(0, data); break;
	case 0x4c: colorf_w<2>(data); break;
	case 0x50: slopecolor_w<0>(data); break;
	case 0x54: slopecolor_w<1>(data); break;
	case 0x58: slopecolor_w<2>(data); break;
	case 0x5c: colorback_w(data); break;
	case 0x60: zpattern_w(0, data); break;
	case 0x64: lspattern_w(data); break;
	case 0x68: lsmode_w(data); break;
	case 0x6c: aweight_w(data); break;
	case 0x70: rwaux1_w(data); break;
	case 0x74: rwaux2_w(data); break;
	case 0x78: rwmask_w(data); break;
	case 0x7c: smask_w<0>(data); break;
	case 0x80: smask_w<1>(data); break;
	case 0x84: xendi_w(0, data); break;
	case 0x88: yendi_w(0, data); break;
	}
}

u32 sgi_lg1_device::rex_reg_r(unsigned reg)
{
	switch (reg)
	{
	case 0x00: return m_command;
	case 0x04: return aux1_r();
	case 0x08: return xstate_r();
	case 0x0c: return xstarti_r();
	case 0x10: return xstartf_r();
	case 0x14: return xstart_r();
	case 0x18: return xendf_r();
	case 0x1c: return ystarti_r();
	case 0x20: return ystartf_r();
	case 0x24: return ystart_r();
	case 0x28: return yendf_r();
	case 0x2c: return xsave_r();
	case 0x30: return minorslope_r();
	case 0x34: return xymove_r();
	case 0x38: return colori_r<0>();
	case 0x3c: return colorf_r<0>();
	case 0x40: return colori_r<1>();
	case 0x44: return colorf_r<1>();
	case 0x48: return colori_r<2>();
	case 0x4c: return colorf_r<2>();
	case 0x50: return slopecolor_r<0>();
	case 0x54: return slopecolor_r<1>();
	case 0x58: return slopecolor_r<2>();
	case 0x5c: return colorback_r();
	case 0x60: return zpattern_r();
	case 0x64: return lspattern_r();
	case 0x68: return lsmode_r();
	case 0x6c: return aweight_r();
	case 0x70: return rwaux1_r();
	case 0x74: return rwaux2_r();
	case 0x78: return rwmask_r();
	case 0x7c: return smask_r<0>();
	case 0x80: return smask_r<1>();
	case 0x84: return xendi_r();
	case 0x88: return yendi_r();
	}
	return 0;
}

void sgi_lg1_device::go_w(offs_t offset, u32 data)
{
	rex_reg_w(offset << 2, data);
	if (!machine().side_effects_disabled())
	{
		// pixel data written through rwaux2 (the second half of a 64-bit
		// DMA word) supplies the next four pixels
		m_aux2_source = (offset << 2) == 0x74;
		do_rex_command();
		m_aux2_source = false;
	}
}

// the REX is pipelined: a GO read returns the register as it was and then
// starts the command, so software reads a command's result with the next
// read (pixel reads prime with a first GO read, or follow with a plain one)
u32 sgi_lg1_device::go_r(offs_t offset)
{
	u32 const data = rex_reg_r(offset << 2);
	if (!machine().side_effects_disabled())
		do_rex_command();
	return data;
}

// read one pixel, in window coordinates
u8 sgi_lg1_device::vram_r(int x, int y) const
{
	x += xywin_x();
	y += xywin_y();
	if (x < 0 || x >= int(x_res) || y < 0 || y >= 1024)
		return 0;
	u8 const pixel = plane_buffer()[y * x_res + x];
	return dbl4() ? (pixel >> (BIT(m_aux1, 4) * 4)) & 0x0f : pixel;
}

bool sgi_lg1_device::clip_pass(int x, int y) const
{
	if (plane_select() != 3)
	{
		unsigned const match = BIT(m_aux2, 8, 4);
		if (match && !BIT(match, m_cid[y * x_res + x] & 3))
			return false;
	}

	auto const inside = [this, x, y] (unsigned n)
	{
		u32 const mx = m_smask[n * 2];
		u32 const my = m_smask[n * 2 + 1];
		return x >= int(BIT(mx, 0, 10)) && x <= int(BIT(mx, 16, 10)) && y >= int(BIT(my, 0, 10)) && y <= int(BIT(my, 16, 10));
	};

	// an inside mask (bit 4 + n set) admits pixels within it, an outside
	// one pixels beyond it
	unsigned const enables = BIT(m_aux2, 0, 4);
	unsigned const insides = BIT(m_aux2, 4, 4);
	if (BIT(enables, 0) && inside(0) != BIT(insides, 0))
		return false;
	bool any_inside = false, in_one = false;
	for (unsigned n = 1; n < 4; n++)
	{
		if (!BIT(enables, n))
			continue;
		if (BIT(insides, n))
		{
			any_inside = true;
			in_one = in_one || inside(n);
		}
		else if (inside(n))
			return false;
	}
	return !any_inside || in_one;
}

// write one pixel through the logic operation and the write mask
void sgi_lg1_device::plot(int x, int y, u8 src)
{
	x += xywin_x();
	y += xywin_y();
	if (x < 0 || x >= int(x_res) || y < 0 || y >= 1024)
		return;
	if (!clip_pass(x, y))
		return;

	u8 &pixel = plane_buffer()[y * x_res + x];
	u8 const old = pixel;
	u8 const wrmask = m_wrmask & plane_mask();
	if (dbl4())
	{
		for (unsigned n = 0; n < 2; n++)
		{
			if (!BIT(m_aux1, 2 + n))
				continue;
			u8 const shift = n * 4;
			u8 const mask = (wrmask & 0x0f) << shift;
			pixel = (pixel & ~mask) | ((logic_op(src & 0x0f, (pixel >> shift) & 0x0f) << shift) & mask);
		}
	}
	else
		pixel = (pixel & ~wrmask) | (logic_op(src, pixel) & wrmask);

	// the clip id planes aren't displayed
	if (pixel != old && plane_select() != 3)
		m_damage.mark(x, y);
}

u8 sgi_lg1_device::logic_op(u8 src, u8 dst) const
{
	u8 result;
	switch (m_logicop & 15)
	{
	case 0:  result = 0; break;
	case 1:  result = src & dst; break;
	case 2:  result = src & ~dst; break;
	default: result = src; break;
	case 4:  result = ~src & dst; break;
	case 5:  result = dst; break;
	case 6:  result = src ^ dst; break;
	case 7:  result = src | dst; break;
	case 8:  result = ~(src | dst); break;
	case 9:  result = ~(src ^ dst); break;
	case 10: result = ~dst; break;
	case 11: result = src | ~dst; break;
	case 12: result = ~src; break;
	case 13: result = ~src | dst; break;
	case 14: result = ~(src & dst); break;
	case 15: result = 0xff; break;
	}
	return result;
}

// RGB mode packs the top bits of red, green and blue into a 3-3-2 pixel:
// red in bits 5-7, blue in 3-4 and green in 0-2; in 4-bit double-buffered
// mode a 1-2-1 pixel: red in bit 3, green in 1-2 and blue in 0. The colour
// comes from the colour registers or, with COLORAUX, from the aux data as
// a 32-bit 0xAABBGGRR pixel (IRIS GL's cpack format)
u8 sgi_lg1_device::pack_rgb(u8 r, u8 g, u8 b) const
{
	return dbl4()
		? u8(((r >> 4) & 0x08) | ((g >> 5) & 0x06) | ((b >> 7) & 0x01))
		: u8((r & 0xe0) | ((b >> 3) & 0x18) | ((g >> 5) & 0x07));
}

// the pixel for the current colour: its integer part, truncated (without
// dither, OpenGL biases red and green by just under half a step to round
// them), packed in RGB mode or a colour index from red.
//
// Dither (command bit 15): each channel keeps its top bits and goes up one
// step when the 4 bits below them exceed the entry of a 4x4 ordered matrix
// for the pixel (window x & 3, y & 3). The LG1's matrix isn't documented;
// this is the Newport (REX3) one, its successor's. In RGB mode the kept
// bits are 3/3/2 (1/2/1 in 4-bit mode); a colour index keeps all 8 bits
// and the 4 bits of fraction below them decide.
u8 sgi_lg1_device::current_color(u32 cmd, int x, int y) const
{
	static u8 const s_dither[4][4] = { { 0, 12, 3, 15 }, { 8, 4, 11, 7 }, { 2, 14, 1, 13 }, { 10, 6, 9, 5 } };

	bool const rgb = cmd & REX15_OP_FLAG_RGBMODE;
	if (!(cmd & REX15_OP_FLAG_DITHER))
		return rgb
			? pack_rgb(u8(m_colorcur[0] >> 11), u8(m_colorcur[1] >> 11), u8(m_colorcur[2] >> 11))
			: u8(m_colorcur[0] >> 11);

	u8 const threshold = s_dither[x & 3][y & 3];
	// the channel's top bits (as many as it keeps), stepped up when the 4
	// bits below them are above the threshold, then back in place as 8 bits
	auto const dither = [threshold] (u32 color, unsigned bits) -> u8
	{
		unsigned const max = (1U << bits) - 1;
		unsigned value = (color >> (19 - bits)) & max;
		if (value < max && ((color >> (15 - bits)) & 15) > threshold)
			value++;
		return u8(value << (8 - bits));
	};
	if (!rgb)
	{
		unsigned const index = (m_colorcur[0] >> 11) & 0xff;
		return u8((index < 0xff && ((m_colorcur[0] >> 7) & 15) > threshold) ? index + 1 : index);
	}
	return dbl4()
		? pack_rgb(dither(m_colorcur[0], 1), dither(m_colorcur[1], 2), dither(m_colorcur[2], 1))
		: pack_rgb(dither(m_colorcur[0], 3), dither(m_colorcur[1], 3), dither(m_colorcur[2], 2));
}

// shading (command bit 17): each step adds the slopes (signed, 8.11) to
// the current colour, for spans per pixel along x and for lines per step
// along the major axis
void sgi_lg1_device::shade_step()
{
	for (unsigned i = 0; i < 3; i++)
		m_colorcur[i] = (m_colorcur[i] + util::sext(m_slopecolor[i], 21)) & 0x000f'ffffU;
}

// colour compare: aux1 bits 6-8 hold the function (IRIS GL's zfunction
// values), passing when the new colour compares with the one in the
// frame buffer; IRIS GL uses it for zsource(ZSRC_COLOR), and the firmware's
// REX revision check uses greater (aux1 0x100)
// line stipple (command bit 11, or 18): the pattern's most significant
// bit enables the pixel; each pixel counts down the repeat count in lsmode
// bits 0-7, and at zero it reloads from bits 8-15 and the pattern rotates
// left one bit within its length, 17 + lsmode bits 16-19 (32 for IRIS GL's
// replicated 16-bit linestyles, 28 for the X server's 14-pixel dashes).
// With command bit 13 the registers carry the position on from one line
// or pixel to the next (IRIS GL's polylines, the X server's dashed lines a
// pixel per GO), except that a line's last pixel doesn't advance it (the
// next segment starts on that pixel); without it a line starts from the
// registers and leaves them as they were (OpenGL draws each row of a wide
// line from the same position)
bool sgi_lg1_device::line_stipple(u32 &pattern, u32 &mode)
{
	bool const on = BIT(pattern, 31);
	u32 count = mode & 0xff;
	if (count <= 1)
	{
		count = (mode >> 8) & 0xff;
		unsigned const length = 17 + BIT(mode, 16, 4);
		u32 const top = pattern >> (32 - length);
		u32 const rotated = ((top << 1) | (top >> (length - 1))) & util::make_bitmask<u32>(length);
		pattern = (rotated << (32 - length)) | (pattern & util::make_bitmask<u32>(32 - length));
	}
	else
		count--;
	mode = (mode & ~0xffU) | count;
	return on;
}

bool sgi_lg1_device::compare_pass(u8 src, u8 dst) const
{
	switch (BIT(m_aux1, 6, 3))
	{
	case 0: return false;
	case 1: return src < dst;
	case 2: return src == dst;
	case 3: return src <= dst;
	case 4: return src > dst;
	case 5: return src != dst;
	case 6: return src >= dst;
	default: return true;
	}
}

/*
 * Line mode (command bit 11 or 12; IRIS GL sets 11 for subpixel lines, 12
 * for lines in 32-pixel pieces, both for smooth lines): one pixel per step
 * along the major axis (x with STOPONX, y with STOPONY; a single pixel
 * with neither) from the start to the end coordinate, adding the minor
 * slope (signed, 15 fraction bits like the start coordinates) to the minor
 * coordinate each step. LENGTH32 stops after 32 pixels, with ENZPATTERN
 * masking them (most significant bit first; IRIS GL's software z-buffer
 * hides pixels this way), and XYCONTINUE carries on from the current
 * position, where the previous piece stopped (writing the start registers
 * also sets it). Antialiased passes (command bit 2) replace the low four
 * colour index bits (a 16-entry ramp) with a weight: from aweight, eight 4-bit
 * intensities indexed by coverage 0-7, the top three bits of the minor
 * fraction f (opcode 0) or 7 - f (opcode 1); or the low bits of rwaux1
 * (opcode 2). IRIS GL draws a one-pixel smooth line as two passes, opcode
 * 0 a row past the line's centre and opcode 1 half a row before it, wider
 * ones with opcode 2 rows of weight 0xf between, and a smooth point as
 * four single pixels with its computed coverages in rwaux1.
 */
void sgi_lg1_device::draw_line(u32 cmd, u8 color, int aa)
{
	// with STOPONX or STOPONY a line runs to its end in xend/yend (32
	// pixels at most for a LENGTH32 or pattern piece) and STOPONY makes it
	// y-major. Without them a GO takes one step along the axis the XMAJOR
	// bit picks, towards the end: IRIS GL draws software-blended and
	// software z-buffered lines a pixel at a time (a pattern step with a
	// zero pattern skips a pixel that fails its depth test)
	bool const stop = cmd & (REX15_OP_FLAG_STOPONX | REX15_OP_FLAG_STOPONY);
	bool const xmajor = stop ? !(cmd & REX15_OP_FLAG_STOPONY) : bool(cmd & REX15_OP_FLAG_XMAJOR);
	s32 const slope = util::sext(m_minorslope, 17);
	int const start = xmajor ? int(xnexti()) : int(ynexti());
	int const last = xmajor ? int(xendi_r()) : int(yendi_r());
	int const step = (last >= start) ? 1 : -1;
	bool const pattern = cmd & REX15_OP_FLAG_ENZPATTERN;
	bool const stipple = cmd & (REX15_OP_FLAG_ENLSPATTERN | REX15_OP_FLAG_FLINE);
	bool const shade = cmd & REX15_OP_FLAG_SHADE;
	unsigned const limit = !stop ? 1 : (pattern || (cmd & REX15_OP_FLAG_LENGTH32)) ? 32 : 4096;

	bool const cont = cmd & REX15_OP_FLAG_XYCONTINUE;
	int major = !cont ? start : int(s32(xmajor ? m_xcurf : m_ycurf) >> 15);
	u32 lspattern = m_lspattern, lsmode = m_lsmode;
	s32 minor = s32(xmajor ? (cont ? m_ycurf : m_ystart) : (cont ? m_xcurf : m_xstart));
	// a line that has finished draws nothing more
	if (stop && cont && (step > 0 ? major > last : major < last))
		return;

	for (unsigned n = 0; n < limit; n++)
	{
		// a one-step draw that isn't an antialiased pass rounds the minor
		// coordinate to the nearest pixel, as the single-pixel reads do:
		// IRIS GL steps its software z-buffer that way (error term starting
		// at minus half a pixel) and draws the pixels that passed back with
		// these. Antialiased passes (smooth points) keep the truncated one
		int const pix = (!stop && aa < 0) ? ((minor + 0x4000) >> 15) : (minor >> 15);
		int const x = xmajor ? major : pix;
		int const y = xmajor ? pix : major;
		u8 const base = (shade || (cmd & REX15_OP_FLAG_DITHER)) ? current_color(cmd, x, y) : color;
		u8 src = base;
		if (aa >= 0)
		{
			unsigned const f = (minor >> 12) & 7;
			u8 const weight = (aa == 0) ? BIT(m_aweight, 4 * f, 4) : (aa == 1) ? BIT(m_aweight, 4 * (7 - f), 4) : u8(m_rwaux1);
			src = (base & ~AA_MASK) | (weight & AA_MASK);
		}
		// command bit 13 carries the stipple position on in the registers
		// (except past a line's last pixel); without it a line starts from
		// them and leaves them as they were
		bool draw = true;
		if (stipple)
		{
			if (!(cmd & 0x2000))
				draw = line_stipple(lspattern, lsmode);
			else if (stop && major == last)
				draw = BIT(m_lspattern, 31);
			else
				draw = line_stipple(m_lspattern, m_lsmode);
		}
		if (!draw && lsopaque(cmd))
		{
			// double-dashed lines: the gaps in the background colour
			src = u8(m_colorback);
			draw = true;
		}
		else if (draw && pattern && !BIT(m_zpattern, 31 - n))
		{
			if (zopaque(cmd))
				src = u8(m_colorback);
			else
				draw = false;
		}
		if (draw && (cmd & REX15_OP_FLAG_COLORCOMP) && !compare_pass(src, vram_r(x, y)))
			draw = false;
		if (draw)
			plot(x, y, src);
		if (shade)
			shade_step();
		major += step;
		minor += slope;
		if (stop && major - step == last)
			break;
	}

	if (xmajor)
	{
		m_xcurf = u32(major) << 15;
		m_ycurf = u32(minor);
	}
	else
	{
		m_xcurf = u32(minor);
		m_ycurf = u32(major) << 15;
	}
	m_xcurri = m_xcurf >> 15;
	m_ycurri = m_ycurf >> 15;
}

// spans and readback leave an integer current position
void sgi_lg1_device::set_current(int x, int y)
{
	m_xcurri = x;
	m_ycurri = y;
	m_xcurf = u32(x) << 15;
	m_ycurf = u32(y) << 15;
}

// IRIX switches graphics contexts by reading the current position and
// colour, toggling, reading the programmed start and colour (with the other
// registers), and on restore writing the saved current values, toggling,
// then the programmed ones: the toggle swaps the two copies
void sgi_lg1_device::togglectxt_w(u32 data)
{
	m_togglectxt = data;
	std::swap(m_xstart, m_xcurf);
	std::swap(m_ystart, m_ycurf);
	for (unsigned i = 0; i < 3; i++)
		std::swap(m_color[i], m_colorcur[i]);
	m_xcurri = m_xcurf >> 15;
	m_ycurri = m_ycurf >> 15;
}

/*
 * The command register holds the opcode, mode flags and logic operation;
 * any access through the GO page runs it. Drawing steps from the start
 * towards the end coordinates in each axis (software orders them for the
 * direction it needs). Without BLOCK and STOPONX a draw writes one pixel;
 * with STOPONX it runs to the end of the span, and with BLOCK it then
 * wraps to the next row until the end row. Pattern draws use one 32-bit
 * zpattern word per GO (most significant bit first) and stop at the end of
 * a row; XYCONTINUE carries on from where the previous GO stopped.
 */
void sgi_lg1_device::do_rex_command()
{
	u32 const cmd = m_command;

	// a GO draws in the programmed colour, except that a shaded GO with
	// XYCONTINUE carries on with the colour the last one stepped to (the X
	// server writes a text colour after a NOP and then draws the glyphs as
	// XYCONTINUE pattern pieces)
	if (!(cmd & REX15_OP_FLAG_XYCONTINUE) || !(cmd & REX15_OP_FLAG_SHADE))
		load_current_color();

	// antialiased passes: bit 2 with opcode 0 (weighted by the minor axis
	// fraction), 1 (by one minus it) or 2 (the weight in rwaux1)
	int const aa = (cmd & REX15_OP_FLAG_ANTIALIAS) ? int(cmd & 3) : -1;

	switch (aa >= 0 ? REX15_OP_DRAW : (cmd & 3))
	{
	case 2:
		// without the antialias bit: no visible effect is known. IRIS GL
		// issues it before blended and z-buffered lines with whatever
		// rwaux1 holds (often a pixel just read), and before smooth lines
		// with 0xf there, so nothing drawn later can depend on rwaux1 here
		return;

	case REX15_OP_NOP:
		load_current_color();
		m_xcurf = m_xstart;
		m_ycurf = m_ystart;
		m_xcurri = xnexti();
		m_ycurri = ynexti();
		return;

	case REX15_OP_LDPIXEL:
		{
			// pixels are returned leftmost in the high byte: four in quad
			// mode, otherwise one in bits 24-31; in rwaux2 as well, so a
			// 64-bit DMA read (rwaux1 then rwaux2, each a GO) gets eight.
			// A BLOCK read steps through a rectangle like a host data
			// draw: at the end of a row the rest of the quad is left
			// empty and the next read starts the next row
			int x = (cmd & REX15_OP_FLAG_XYCONTINUE) ? int(m_xcurri) : int(xnexti());
			int y = (cmd & REX15_OP_FLAG_XYCONTINUE) ? int(m_ycurri) : int(ynexti());

			// a single-pixel read steps along a line like a one-step line
			// draw (the XMAJOR bit picks the axis, the minor axis moves by
			// minorslope, the position keeps its fraction): IRIS GL blends
			// lines in software by reading their pixels this way, then
			// drawing them back
			if (!(cmd & (REX15_OP_FLAG_QUADMODE | REX15_OP_FLAG_BLOCK)))
			{
				if (!(cmd & REX15_OP_FLAG_XYCONTINUE))
				{
					m_xcurf = m_xstart;
					m_ycurf = m_ystart;
				}
				// rounded to the nearest pixel, like a one-step draw
				m_rwaux1 = m_rwaux2 = u32(vram_r(int(s32(m_xcurf) + 0x4000) >> 15, int(s32(m_ycurf) + 0x4000) >> 15)) << 24;
				s32 const slope = util::sext(m_minorslope, 17);
				if (cmd & REX15_OP_FLAG_XMAJOR)
				{
					m_xcurf += (int(xendi_r()) >= int(xnexti())) ? 0x8000 : -0x8000;
					m_ycurf += slope;
				}
				else
				{
					m_ycurf += (int(yendi_r()) >= int(ynexti())) ? 0x8000 : -0x8000;
					m_xcurf += slope;
				}
				m_xcurri = s32(m_xcurf) >> 15;
				m_ycurri = s32(m_ycurf) >> 15;
				return;
			}

			int const x0 = int(xnexti());
			int const x1 = int(xendi_r());
			int const dx = (x1 >= x0) ? 1 : -1;
			int const dy = (int(yendi_r()) >= int(ynexti())) ? 1 : -1;
			unsigned const count = (cmd & REX15_OP_FLAG_QUADMODE) ? 4 : 1;
			u32 data = 0;
			unsigned n = 0;
			while (n < count)
			{
				data = (data << 8) | vram_r(x, y);
				n++;
				if ((cmd & REX15_OP_FLAG_BLOCK) && x == x1)
				{
					x = x0;
					y += dy;
					break;
				}
				x += dx;
			}
			data <<= 8 * (count - n);
			m_rwaux1 = m_rwaux2 = data << (8 * (4 - count));
			set_current(x, y);
		}
		return;

	case REX15_OP_DRAW:
		break;

	default:
		LOGMASKED(LOG_REX, "%s: unknown command: %08x\n", machine().describe_context(), cmd);
		return;
	}

	int const x0 = int(xnexti());
	int const y0 = int(ynexti());
	int const x1 = int(xendi_r());
	int const y1 = int(yendi_r());
	int const dx = (x1 >= x0) ? 1 : -1;
	int const dy = (y1 >= y0) ? 1 : -1;

	bool const pattern = cmd & REX15_OP_FLAG_ENZPATTERN;
	// the X server fills stippled areas a row per GO with the row's
	// stipple in lspattern (bit 11, opaque with bit 22)
	bool const xstipple = cmd & REX15_OP_FLAG_FLINE;
	bool const stipple = xstipple || (cmd & REX15_OP_FLAG_ENLSPATTERN);
	bool const block = cmd & REX15_OP_FLAG_BLOCK;
	bool const span = block || (cmd & REX15_OP_FLAG_STOPONX);
	bool const quadaux = (cmd & REX15_OP_FLAG_COLORAUX) && (cmd & REX15_OP_FLAG_QUADMODE);
	// host pixel data: each GO with XYCONTINUE supplies the next four
	// pixels; without it, the four repeat to the end of the span
	bool const hostdata = (cmd & REX15_OP_FLAG_COLORAUX) && (cmd & REX15_OP_FLAG_XYCONTINUE);
	u32 const auxdata = m_aux2_source ? m_rwaux2 : m_rwaux1;
	unsigned const limit = (pattern || (cmd & REX15_OP_FLAG_LENGTH32)) ? 32 : hostdata ? ((cmd & REX15_OP_FLAG_QUADMODE) ? 4 : 1) : (x_res * 1024);

	// block move offset from the destination to the source: signed 11-bit
	// x in bits 16-26 and y in bits 0-10
	int const mx = util::sext(m_xymove >> 16, 11);
	int const my = util::sext(m_xymove, 11);
	bool const rgb = cmd & REX15_OP_FLAG_RGBMODE;
	bool const shade = cmd & REX15_OP_FLAG_SHADE;
	// shaded or dithered colours change from pixel to pixel
	bool const percolor = shade || (cmd & REX15_OP_FLAG_DITHER);
	u8 const color = current_color(cmd, x0, y0);

	// lines: commands with a line bit, antialiased passes, and the other
	// non-block draws that step the minor axis, x-major ones (STOPONX with
	// bit 6) and y-major ones (STOPONY): OpenGL's integer lines set neither
	// line bit; its polygon spans (STOPONX without bit 6) don't step y.
	// An XYCONTINUE draw with neither STOPONX nor STOPONY is one step of a
	// line from the current position along the axis bit 6 picks, like a
	// single-pixel read: IRIS GL draws z-buffered blended lines back that
	// way, a pixel per GO, in both orientations. Spans ignore minorslope,
	// which can be left over from a line.
	// Host data and copies take the span path
	bool const stop = cmd & (REX15_OP_FLAG_STOPONX | REX15_OP_FLAG_STOPONY);
	bool const linear = !(cmd & REX15_OP_FLAG_BLOCK)
		&& ((cmd & REX15_OP_FLAG_STOPONY) || ((cmd & REX15_OP_FLAG_STOPONX) && (cmd & REX15_OP_FLAG_XMAJOR))
			|| (!stop && (cmd & REX15_OP_FLAG_XYCONTINUE)))
		&& !(cmd & (REX15_OP_FLAG_COLORAUX | REX15_OP_FLAG_LOGICSRC));
	// blocks and spans (STOPONX without bit 6) with bit 11 are stippled
	// fills, not lines
	bool const fill = (cmd & REX15_OP_FLAG_BLOCK)
		|| ((cmd & REX15_OP_FLAG_STOPONX) && !(cmd & (REX15_OP_FLAG_XMAJOR | REX15_OP_FLAG_LINE)));
	if (((cmd & (REX15_OP_FLAG_FLINE | REX15_OP_FLAG_LINE)) && !fill) || aa >= 0 || linear)
	{
		draw_line(cmd, color, aa);
		return;
	}

	int x = (cmd & REX15_OP_FLAG_XYCONTINUE) ? int(m_xcurri) : x0;
	int y = (cmd & REX15_OP_FLAG_XYCONTINUE) ? int(m_ycurri) : y0;

	// a block that has finished its last row, or a span that has reached
	// its end, draws nothing more
	if (block && (cmd & REX15_OP_FLAG_XYCONTINUE) && (dy > 0 ? y > y1 : y < y1))
		return;
	if (span && !block && (cmd & REX15_OP_FLAG_XYCONTINUE) && (dx > 0 ? x > x1 : x < x1))
		return;

	LOGMASKED(LOG_REX, "command %08x: %d,%d to %d,%d from %d,%d\n", cmd, x0, y0, x1, y1, x, y);

	for (unsigned n = 0; n < limit; n++)
	{
		bool draw = true;
		u8 src = percolor ? current_color(cmd, x, y) : color;
		if (stipple && !BIT(m_lspattern, 31 - ((x - x0) * dx & 31)))
		{
			if (lsopaque(cmd))
				src = u8(m_colorback);
			else
				draw = false;
		}
		else if (pattern)
		{
			if (!BIT(m_zpattern, 31 - n))
			{
				if (zopaque(cmd))
					src = u8(m_colorback);
				else
					draw = false;
			}
		}
		// a framebuffer source (block copy) takes precedence over aux
		// data: IRIS GL's rectcopy sets both
		else if (cmd & REX15_OP_FLAG_LOGICSRC)
			src = vram_r(x + mx, y + my);
		else if ((cmd & REX15_OP_FLAG_COLORAUX) && rgb)
			src = pack_rgb(u8(auxdata), u8(auxdata >> 8), u8(auxdata >> 16));
		else if (cmd & REX15_OP_FLAG_COLORAUX)
			src = (cmd & REX15_OP_FLAG_QUADMODE) ? u8(auxdata >> (24 - 8 * (n & 3))) : u8(auxdata >> 24);

		if (draw && (cmd & REX15_OP_FLAG_COLORCOMP) && !compare_pass(src, vram_r(x, y)))
			draw = false;

		if (draw)
			plot(x, y, src);
		if (shade)
			shade_step();

		if (!span)
		{
			// a single pixel, or four of host data in quad mode
			x += dx;
			if (quadaux && n < 3)
				continue;
			break;
		}

		if (x != x1)
		{
			x += dx;
			continue;
		}

		// end of the span
		if (!block)
		{
			// just past the end on the same row: a following XYCONTINUE
			// with a later end carries on (IRIX's OpenGL draws a bitmap row
			// as 8-pixel pattern pieces, moving the end each time), with
			// the same end it draws nothing
			x += dx;
			break;
		}
		if (y == y1)
		{
			// past the end, so a following XYCONTINUE draws nothing
			x = x0;
			y += dy;
			break;
		}
		x = x0;
		y += dy;
		// pattern and stipple rows take a new pattern word, and host data
		// rows start with a new quad (the rest of the current one is
		// discarded)
		if (pattern || xstipple || hostdata)
			break;
	}

	set_current(x, y);
}
