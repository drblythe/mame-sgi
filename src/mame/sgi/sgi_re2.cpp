// license:BSD-3-Clause
// copyright-holders:Patrick Mackinlay

/*
 * Silicon Graphics RE2 device.
 *
 * TODO:
 *   - z buffer r/w and function
 *   - dither
 *   - other pixel modes
 */

#include "emu.h"
#include "debugger.h"
#include "sgi_re2.h"

#define LOG_REG       (1U << 1)

//#define VERBOSE       (LOG_GENERAL|LOG_REG)
#include "logmacro.h"

static char const *const regname[] =
{
	nullptr,     nullptr,     nullptr,     nullptr,     "ENABRGB",   "BIGENDIAN", "FUNC",      "HADDR",
	"NOPUP",     "XYFRAC",    "RGB",       "YX",        "PUPDATA",   "PATL",      "PATH",      "DZI",
	"DZF",       "DR",        "DG",        "DB",        "Z",         "R",         "G",         "B",
	"STIP",      "STIPCOUNT", "DX",        "DY",        "NUMPIX",    "X",         "Y",         "IR",

	"RWDATA",    "PIXMASK",   "AUXMASK",   "WIDDATA",   "UAUXDATA",  "RWMODE",    "READBUF",   "PIXTYPE",
	"ASELECT",   "ALIGNPAT",  "ENABPAT",   "ENABSTIP",  "ENABDITH",  "ENABWID",   "CURWID",    "DEPTHFN",
	"REPSTIP",   "ENABLWID",  "FBOPTION",  "TOPSCAN",   "TESTMODE",  "TESTDATA",  "ZBOPTION",  "XZOOM",
	"UPACMODE",  "YMIN",      "YMAX",      "XMIN",      "XMAX",      "COLORCMP",  "MEGOPTION", nullptr,
};

static u32 const regmask[] =
{
	0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000001, 0x00000001, 0x0000000f, 0x00000003,
	0x00000001, 0x0000000f, 0x07ffffff, 0x003fffff, 0x00000003, 0x0000ffff, 0x0000ffff, 0x00ffffff,
	0x00003fff, 0x00ffffff, 0x000fffff, 0x000fffff, 0x00ffffff, 0x007fffff, 0x0007ffff, 0x0007ffff,
	0x0000ffff, 0x000000ff, 0x0000ffff, 0x0000ffff, 0x000007ff, 0x00000fff, 0x000007ff, 0x00000007,

	0xffffffff, 0x00ffffff, 0x000001ff, 0x0000000f, 0x0000000f, 0x00000007, 0x00000001, 0x00000003,
	0x0000003f, 0x00000001, 0x00000001, 0x00000001, 0x00000001, 0x00000001, 0x0000000f, 0x0000000f,
	0x000000ff, 0x00000001, 0x00000003, 0x0003ffff, 0x00000001, 0x00003fff, 0x00000001, 0x000000ff,
	0x00000003, 0x000007ff, 0x000007ff, 0x00000fff, 0x00000fff, 0x00000001, 0x00000001, 0x00000000,
};

ALLOW_SAVE_TYPE(sgi_re2_device::re_state);

DEFINE_DEVICE_TYPE(SGI_RE2, sgi_re2_device, "sgi_re2", "SGI Raster Engine 2")

sgi_re2_device::sgi_re2_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
	: device_t(mconfig, SGI_RE2, tag, owner, clock)
	, m_xmap(*this, "^xmap%u", 0U)
	, m_cursor(*this, "^cursor%u", 0U)
	, m_ramdac(*this, "^ramdac%u", 0U)
	, m_options_port(*this, "^options")
	, m_rdy_cb(*this)
	, m_drq_cb(*this)
	, m_rdy(false)
	, m_drq(false)
{
}

void sgi_re2_device::device_start()
{
	m_vram = std::make_unique<u32[]>(1280 * 1024);
	m_dram = std::make_unique<u32[]>(1280 * 1024);

	m_damage.reset();
	m_compose_cursor.set(0, -1, 0, -1);
	m_compose_visible.set(0, -1, 0, -1);
	std::fill(std::begin(m_cursor_generation), std::end(m_cursor_generation), ~u32(0));
	std::fill(&m_cursor_lut[0][0], &m_cursor_lut[0][0] + sizeof(m_cursor_lut), 0);
	std::fill(std::begin(m_xmap_generation), std::end(m_xmap_generation), ~u32(0));
	std::fill(&m_xmap_mode[0][0], &m_xmap_mode[0][0] + std::size(m_xmap_mode) * std::size(m_xmap_mode[0]), 0);
	for (rectangle &r : m_wid_area)
		r.set(0, -1, 0, -1);
	std::fill(&m_ramdac_lut[0][0], &m_ramdac_lut[0][0] + sizeof(m_ramdac_lut), 0);

	// save state
	for (unsigned i = 0; i < std::size(m_reg); i++)
		if (regmask[i])
			save_item(m_reg[i], regname[i]);

	save_item(NAME(m_state));
	save_item(NAME(m_ir_pending));
	save_item(NAME(m_rdy));
	save_item(NAME(m_drq));
	save_item(NAME(m_enabrgb));
	save_item(NAME(m_bigendian));
	save_item(NAME(m_func));
	save_item(NAME(m_nopup));
	save_item(NAME(m_pupdata));
	save_item(NAME(m_pat));
	save_item(NAME(m_dz));
	save_item(NAME(m_dr));
	save_item(NAME(m_dg));
	save_item(NAME(m_db));
	save_item(NAME(m_z));
	save_item(NAME(m_r));
	save_item(NAME(m_g));
	save_item(NAME(m_b));
	save_item(NAME(m_stip));
	save_item(NAME(m_stipcount));
	save_item(NAME(m_dx));
	save_item(NAME(m_dy));
	save_item(NAME(m_numpix));
	save_item(NAME(m_haddr));
	save_item(NAME(m_x));
	save_item(NAME(m_y));
	save_item(NAME(m_ir));
	save_item(NAME(m_clip.min_x));
	save_item(NAME(m_clip.max_x));
	save_item(NAME(m_clip.min_y));
	save_item(NAME(m_clip.max_y));
	save_pointer(NAME(m_vram), 1280 * 1024);
	save_pointer(NAME(m_dram), 1280 * 1024);
	save_item(NAME(m_vram_mask));
	save_item(NAME(m_dram_mask));

	// recompose the whole display from the restored memory
	machine().save().register_postload(save_prepost_delegate(
			[this] ()
			{
				m_damage.reset();
				std::fill(std::begin(m_cursor_generation), std::end(m_cursor_generation), ~u32(0));
				std::fill(std::begin(m_xmap_generation), std::end(m_xmap_generation), ~u32(0));
			}, "re2_postload"));

	set_rdy(true);
	set_drq(false);

	m_step = timer_alloc(FUNC(sgi_re2_device::step), this);
}

void sgi_re2_device::device_reset()
{
	u8 const options = m_options_port->read();
	// the options (bitplanes, z buffer) are read only here
	m_damage.reset();
	m_vram_mask = 0xffffffffU;
	// the z buffer option is fitted when the bit is clear
	m_dram_mask = (options & 0x10) ? 0 : 0xffffffff;

	m_state = IDLE;
	m_ir_pending = false;
	m_haddr = 0;

	set_rdy(true);
	set_drq(false);

	for (u32 &reg : m_reg)
		reg = 0;

	// reset register values indicate presence of RE2
	m_reg[REG_DZI] = 0;
	m_reg[REG_DZF] = ~u32(0);

	// raster operation copy
	m_reg[REG_FUNC] = 3;

	// FIXME: how is clipping disabled on reset?
	m_clip.set(0, 1279, 0, 1023);
}

u32 sgi_re2_device::reg_r(offs_t offset)
{
	u32 data = 0xffffffff & regmask[offset];

	// only some registers can be read
	switch (offset)
	{
	case REG_RWDATA:
		if (m_state == DMA_R)
		{
			data = m_reg[REG_RWDATA];
			read_buffer();
			step();
		}
		else
			logerror("rwdata read when empty\n");
		break;

	case REG_DZI:
	case REG_DZF:
	case REG_STIP:
	case REG_STIPCOUNT:
		data = m_reg[offset];
		LOGMASKED(LOG_REG, "reg_r register 0x%02x (%s) data 0x%x\n", offset, regname[offset], data);
		break;

	default:
		logerror("reg_r unhandled register 0x%02x\n", offset);
		break;
	}

	return data;
}

void sgi_re2_device::reg_w(offs_t offset, u32 data)
{
	if (regmask[offset])
	{
		m_reg[offset] = data & regmask[offset];

		if (offset != REG_RWDATA)
			LOGMASKED(LOG_REG, "reg_w register 0x%02x (%s) data 0x%x\n", offset, regname[offset], m_reg[offset]);

		// special case register handling
		switch (offset)
		{
		case REG_RGB:
			m_reg[REG_B] = (data & 0x000000ff) << 11;
			m_reg[REG_G] = (data & 0x0000ff00) << 3;
			m_reg[REG_R] = (data & 0x0fff0000) >> 5;
			break;

		case REG_YX:
			m_reg[REG_X] = (data & 0x00000fff) >> 0;
			m_reg[REG_Y] = (data & 0x007ff000) >> 12;
			break;

		case REG_IR:
			m_ir_pending = true;
			if (m_state == IDLE)
				step();
			break;

		case REG_RWDATA:
			if (m_state == DMA_W)
			{
				write_buffer();
				step();
			}
			break;

		case REG_YMIN:
		case REG_YMAX:
		case REG_XMIN:
		case REG_XMAX:
			m_clip.set(
				(m_reg[REG_XMIN] >> 3) * 5 + (m_reg[REG_XMIN] & 0x7),
				(m_reg[REG_XMAX] >> 3) * 5 + (m_reg[REG_XMAX] & 0x7),
				m_reg[REG_YMIN],
				m_reg[REG_YMAX]);
			break;
		}
	}
	else
		logerror("reg_w unhandled register 0x%02x data 0x%x\n", offset, data);
}

int sgi_re2_device::flush_r()
{
	if (m_state != EXECUTE)
		return 0;

	m_step->adjust(attotime::never);
	step();

	return 1;
}

void sgi_re2_device::step(s32 param)
{
	switch (m_state)
	{
	case IDLE:
		set_rdy(!m_ir_pending);
		if (m_ir_pending)
		{
			m_ir_pending = false;
			latch();
			m_state = EXECUTE;
			m_step->adjust(attotime::zero);
		}
		break;

	case EXECUTE:
		execute();
		if (m_state == IDLE)
			step();
		break;

	default:
		break;
	}
}

/*
 * An instruction takes the buffered registers when it starts, so writes
 * after its instruction register write are for the next instruction.
 */
void sgi_re2_device::latch()
{
	// load buffered registers
	m_enabrgb = bool(m_reg[REG_ENABRGB]);
	m_bigendian = bool(m_reg[REG_BIGENDIAN]);
	m_func[0] = BIT(m_reg[REG_FUNC], 0) ? ~u32(0) : 0;
	m_func[1] = BIT(m_reg[REG_FUNC], 1) ? ~u32(0) : 0;
	m_func[2] = BIT(m_reg[REG_FUNC], 2) ? ~u32(0) : 0;
	m_func[3] = BIT(m_reg[REG_FUNC], 3) ? ~u32(0) : 0;
	// starting pixel in the first packed word of a write buffer
	switch (m_reg[REG_UPACMODE])
	{
	case 1: m_haddr = m_reg[REG_HADDR] >> 1; break;
	case 3: m_haddr = m_reg[REG_HADDR]; break;
	default: m_haddr = 0; break;
	}
	m_nopup = bool(m_reg[REG_NOPUP]);
	// TODO: xyfrac
	m_pupdata = m_reg[REG_PUPDATA];
	m_pat = (m_reg[REG_PATH] << 16) | m_reg[REG_PATL];
	m_dz = (s64(u64(m_reg[REG_DZI]) << 40) >> 26) | m_reg[REG_DZF];
	m_dr = util::sext(m_reg[REG_DR], 24);
	m_dg = util::sext(m_reg[REG_DG], 20);
	m_db = util::sext(m_reg[REG_DB], 20);
	m_z = s64(u64(m_reg[REG_Z]) << 40) >> 26;
	m_r = m_reg[REG_R];
	m_g = m_reg[REG_G];
	m_b = m_reg[REG_B];
	m_stip = m_reg[REG_STIP];
	m_stipcount = m_reg[REG_STIPCOUNT];
	m_dx = s32(s16(m_reg[REG_DX]));
	m_dy = s32(s16(m_reg[REG_DY]));
	m_numpix = m_reg[REG_NUMPIX];
	m_x = ((m_reg[REG_X] >> 3) * 5 + (m_reg[REG_X] & 0x7)) << 14;
	m_y = m_reg[REG_Y] << 14;
	m_ir = m_reg[REG_IR];
}

void sgi_re2_device::execute()
{
	switch (m_ir)
	{
	case IR_SHADED:
		LOG("ri draw shaded span\n");
		draw_shaded_span();
		break;

	case IR_FLAT:
		LOG("ri draw 1x5 flat span\n");
		draw_flat_span(5);
		break;

	case IR_FLAT4:
		LOG("ri draw 1x20 flat span\n");
		if (m_reg[REG_MEGOPTION])
			draw_flat_span(20);
		else
		{
			/*
			 * With 256K video rams each pixel pipeline is four chips,
			 * each holding every fourth scan line, and the block write
			 * fills the span on the four scan lines of the aligned group
			 * containing Y (the microcode fills areas with a span every
			 * fourth scan line).
			 */
			unsigned const y = m_y >> 14;
			auto const x = m_x;
			auto const z = m_z;
			auto const r = m_r;
			auto const g = m_g;
			auto const b = m_b;
			auto const numpix = m_numpix;

			for (unsigned row = y & ~3U; row <= (y | 3U); row++)
			{
				m_x = x;
				m_y = row << 14;
				m_z = z;
				m_r = r;
				m_g = g;
				m_b = b;
				m_numpix = numpix;

				draw_flat_span(20);
			}

			m_y = y << 14;
		}
		break;

	case IR_TOPLINE:
		LOG("ri draw top of anti-aliased line\n");
		draw_line();
		break;

	case IR_BOTLINE:
		LOG("ri draw bottom of anti-aliased line\n");
		draw_line();
		break;

	case IR_READBUF:
		LOG("ri read buffer rwmode %d\n", m_reg[REG_RWMODE]);
		read_buffer();
		break;

	case IR_WRITEBUF:
		LOG("write buffer rwmode %d\n", m_reg[REG_RWMODE]);
		write_buffer();
		break;
	}
}

void sgi_re2_device::draw_shaded_span()
{
	u32 const mask = (m_reg[REG_AUXMASK] << 24) | m_reg[REG_PIXMASK];
	u32 const aux = m_nopup ?
		(m_reg[REG_WIDDATA] << 28) | (m_reg[REG_UAUXDATA] << 24) :
		(m_reg[REG_WIDDATA] << 28) | ((m_reg[REG_UAUXDATA] & 0x3) << 26) | (m_pupdata << 24);

	for (unsigned n = 0; m_numpix--; n++)
	{
		if (m_clip.contains(m_x >> 14, m_y >> 14))
		{
			if (pattern(m_x >> 14, n))
			{
				offs_t const offset = (m_y >> 14) * 0x500 + (m_x >> 14);
				if (wid(IR_SHADED, offset))
				{
					u32 const color = pixel();

					if (zcheck(offset, color))
					{
						vram_rop_w(offset, aux | color, mask);
						zwrite(offset);
					}
				}
			}
		}

		increment_span();
	}

	m_state = IDLE;
}

void sgi_re2_device::draw_flat_span(unsigned const n)
{
	u32 const mask = (m_reg[REG_AUXMASK] << 24) | m_reg[REG_PIXMASK];
	u32 const aux = m_nopup ?
		(m_reg[REG_WIDDATA] << 28) | (m_reg[REG_UAUXDATA] << 24) :
		(m_reg[REG_WIDDATA] << 28) | ((m_reg[REG_UAUXDATA] & 0x3) << 26) | (m_pupdata << 24);
	unsigned const x = m_x >> 14;
	unsigned const y = m_y >> 14;
	offs_t const offset = y * 0x500 + x;

	// the pixels are consecutive from X: the clip test must not follow
	// the per-group increment
	for (unsigned i = 0; i < m_numpix; i++)
	{
		if (m_clip.contains(x + i, y))
		{
			u32 const color = pixel();

			vram_w(offset + i, aux | color, mask);
			zwrite(offset + i);
		}

		if ((i % n) == 0)
			increment_color();
	}

	m_state = IDLE;
}

/*
 * Draw a line: each pixel is written unless outside the screen mask or
 * rejected by the stipple or window id checks. The stipple pattern's least
 * significant bit conditions STIPCOUNT pixel writes, then the pattern
 * rotates right and each following bit conditions REPSTIP pixel writes;
 * the pattern and count are left in their registers, so the stipple
 * continues through the segments of a polyline (and the rows of a glyph,
 * which the microcode draws as lines with the row's bits as the pattern).
 */
void sgi_re2_device::draw_line()
{
	u32 const mask = (m_reg[REG_AUXMASK] << 24) | m_reg[REG_PIXMASK];

	// XYFRAC holds the initial fraction of the minor (slower changing) axis
	if (std::abs(m_dx) < std::abs(m_dy))
		m_x |= m_reg[REG_XYFRAC] << 10;
	else
		m_y |= m_reg[REG_XYFRAC] << 10;

	u32 const aux = m_nopup ?
		(m_reg[REG_WIDDATA] << 28) | (m_reg[REG_UAUXDATA] << 24) :
		(m_reg[REG_WIDDATA] << 28) | ((m_reg[REG_UAUXDATA] & 0x3) << 26) | (m_pupdata << 24);

	/*
	 * Antialiasing: the three most significant fraction bits of the minor
	 * axis select a 4 bit weight, from the top or bottom half of the table
	 * for the top or bottom line instruction, which replaces each nibble of
	 * the 24 bit pixel that ASELECT selects, after the raster operation.
	 */
	static u8 const weights[2][8] =
	{
		{ 0x2, 0x4, 0x6, 0x7, 0x8, 0x9, 0xb, 0xd }, // top of line
		{ 0xd, 0xb, 0x9, 0x8, 0x7, 0x6, 0x4, 0x2 }, // bottom of line
	};
	u8 const aselect = m_reg[REG_ASELECT] & 0x3f;
	u8 const *const weight = weights[m_ir == IR_TOPLINE ? 0 : 1];
	bool const xminor = std::abs(m_dx) < std::abs(m_dy);

	while (m_numpix)
	{
		m_numpix--;

		bool write = true;
		if (m_reg[REG_ENABSTIP])
		{
			write = BIT(m_stip, 0);

			if (!--m_stipcount)
			{
				m_stip = (m_stip >> 1) | (m_stip << 15);
				m_stipcount = m_reg[REG_REPSTIP];
			}
		}

		if (write && m_clip.contains(m_x >> 14, m_y >> 14))
		{
			offs_t const offset = (m_y >> 14) * 0x500 + (m_x >> 14);
			if (wid(m_ir, offset))
			{
				u32 value = rop(aux | pixel(), m_vram[offset]);

				if (aselect)
				{
					u32 const w = weight[((xminor ? m_x : m_y) >> 11) & 7];
					for (unsigned n = 0; n < 6; n++)
						if (BIT(aselect, n))
							value = (value & ~(0xfU << (n * 4))) | (w << (n * 4));
				}

				// with COLORCMP the new pixel value (weight included) is compared
				if (zcheck(offset, value))
				{
					vram_w(offset, value, mask);
					zwrite(offset);
				}
			}
		}

		increment();
	}

	m_reg[REG_STIP] = m_stip;
	m_reg[REG_STIPCOUNT] = m_stipcount;

	m_state = IDLE;
}

void sgi_re2_device::increment()
{
	m_x += m_dx;
	m_y += m_dy;
	m_z += m_dz;

	m_r += m_dr;
	m_g += m_dg;
	m_b += m_db;
}

/*
 * Spans and the read and write buffer instructions work along the scan line
 * in Y, one pixel to the right at a time: DX and DY only step lines (the
 * microcode leaves a line's slopes in them).
 */
void sgi_re2_device::increment_span()
{
	m_x += 1 << 14;
	increment_color();
}

// the color and z values only (flat spans write consecutive pixels)
void sgi_re2_device::increment_color()
{
	m_z += m_dz;

	m_r += m_dr;
	m_g += m_dg;
	m_b += m_db;
}

void sgi_re2_device::read_buffer()
{
	if (m_numpix > 0)
	{
		// reads are not clipped, so they can start or run off the screen
		u32 const x = m_x >> 14;
		u32 const y = m_y >> 14;
		m_reg[REG_RWDATA] = (x < 1280 && y < 1024) ? read_pixel(y * 0x500 + x) : 0;

		increment_span();
		m_numpix--;

		m_state = DMA_R;
	}
	else
		m_state = IDLE;

	set_drq(m_state == DMA_R);
}

/*
 * Write buffer: each pixel of a word is written XZOOM times along the scan
 * line (the count is tested after the write, so 0 writes it once) and NUMPIX
 * counts the pixels written, not the ones received. Pixels left over in the
 * last word are ignored.
 */
void sgi_re2_device::write_buffer()
{
	if (m_state == DMA_W)
	{
		unsigned const zoom = std::max<u32>(m_reg[REG_XZOOM], 1);

		// a packed word may hold more pixels than remain, and the first
		// word's pixels start at HADDR
		unsigned const first = m_haddr;
		m_haddr = 0;
		for (unsigned i = first; i <= m_reg[REG_UPACMODE] && m_numpix > 0; i++)
		{
			u32 const data = unpack(m_reg[REG_RWDATA], i, m_reg[REG_UPACMODE]);

			for (unsigned n = 0; n < zoom && m_numpix > 0; n++)
			{
				if (m_clip.contains(m_x >> 14, m_y >> 14))
				{
					offs_t const offset = (m_y >> 14) * 0x500 + (m_x >> 14);

					// the window id check applies to the frame buffer, pup and
					// uaux planes only (frame buffer only on the base adapter)
					unsigned const rwmode = m_reg[REG_RWMODE];
					bool const checked = (rwmode == RWMODE_FB) || (rwmode == RWMODE_FB_P)
						|| (wid4() && (rwmode == RWMODE_PUP || rwmode == RWMODE_UAUX));

					// TODO: pattern
					if (!checked || wid(IR_WRITEBUF, offset))
						write_pixel(offset, data);
				}

				increment_span();
				m_numpix--;
			}
		}
	}

	if (m_numpix > 0)
		m_state = DMA_W;
	else
		m_state = IDLE;

	set_drq(m_state == DMA_W);
}

/*
 * Pixel data for read and write buffer. The bitplanes are kept as one word
 * per pixel with the window id in bits 31:28, uaux and pup in 27:24 (uaux
 * in 27:26 and pup in 25:24, or uaux in 27:24 without pup) and the frame
 * buffer in 23:0, and a separate z buffer word. The hardware has two 28-bit
 * ports: on the enhanced adapter the frame buffer port carries uaux, pup
 * and the frame buffer and the z port carries the window id and z; on the
 * base adapter the frame buffer port carries 8 frame buffer bits and the z
 * port carries pup in 27:26, a 2-bit window id in 25:24 and z.
 */
u32 sgi_re2_device::read_pixel(offs_t const offset) const
{
	bool const enhanced = fb24();
	bool const aux4 = wid4();
	u32 const fb = m_vram[offset];
	u32 const z = m_dram[offset] & 0x00ffffffU;

	switch (m_reg[REG_RWMODE])
	{
	case RWMODE_FB:
		{
			bool const buffer = m_reg[REG_READBUF] & 1;

			switch (m_reg[REG_PIXTYPE] & 3)
			{
			case 0: // rgb (8 bit 233 on the base adapter)
				return enhanced ? (fb & 0x00ffffffU) : (fb & 0xffU);
			case 1: // 12 bit rgb: the selected nibble of each byte, duplicated
				{
					u32 const n = (buffer ? (fb >> 4) : fb) & 0x000f0f0fU;
					return n | (n << 4);
				}
			case 2: // color index: 12 bits, or 8 bits on the base adapter
				return enhanced ? ((buffer ? (fb >> 12) : fb) & 0xfffU) : (fb & 0xffU);
			case 3: // 4 bit color index
				return (buffer ? (fb >> 4) : fb) & 0xfU;
			}
		}
		break;
	case RWMODE_PUP:
		return (fb >> 24) & 0x3U;
	case RWMODE_UAUX:
		return m_nopup ? ((fb >> 24) & 0xfU) : ((fb >> 26) & 0x3U);
	case RWMODE_ZB:
		return z;
	case RWMODE_WID:
		return (fb >> 28) & (aux4 ? 0xfU : 0x3U);
	case RWMODE_FB_P:
		return aux4 ? (fb & (enhanced ? 0x0fffffffU : 0x0f0000ffU)) : (fb & 0xffU);
	case RWMODE_ZB_P:
		return aux4 ?
			((fb & 0xf0000000U) >> 4) | z :
			((fb & 0x03000000U) << 2) | ((fb & 0x30000000U) >> 4) | z;
	}

	return 0;
}

void sgi_re2_device::write_pixel(offs_t const offset, u32 const data)
{
	bool const enhanced = fb24();
	bool const aux4 = wid4();
	u32 const auxmask = m_reg[REG_AUXMASK];
	u32 const pixmask = m_reg[REG_PIXMASK] & (enhanced ? 0x00ffffffU : 0xffU);
	u32 const widmask = aux4 ? ((auxmask >> 4) & 0xfU) << 28 : ((auxmask >> 4) & 0x3U) << 28;

	switch (m_reg[REG_RWMODE])
	{
	case RWMODE_FB:
		{
			u32 pixel = 0;

			switch (m_reg[REG_PIXTYPE] & 3)
			{
			case 0:
				if (enhanced)
					pixel = data & 0x00ffffffU;
				else if (m_enabrgb)
					// 8 bit rgb: b[7:6], g[7:5], r[7:5]
					pixel = ((data >> 16) & 0xc0U) | ((data >> 10) & 0x38U) | ((data >> 5) & 0x07U);
				else
					pixel = data & 0xffU;
				break;
			case 1: // 12 bit rgb: upper nibble of each component into both nibbles
				pixel = (data & 0x00f0f0f0U) | ((data >> 4) & 0x000f0f0fU);
				break;
			case 2: // color index
				pixel = enhanced ? ((data & 0xfffU) | ((data & 0xfffU) << 12)) : (data & 0xffU);
				break;
			case 3: // 4 bit color index
				pixel = (data & 0xfU) | ((data & 0xfU) << 4);
				break;
			}
			vram_rop_w(offset, pixel, pixmask);
		}
		break;
	case RWMODE_PUP:
		vram_rop_w(offset, (data & 0x3U) << 24, (auxmask & 0x3U) << 24);
		break;
	case RWMODE_UAUX:
		if (m_nopup)
			vram_rop_w(offset, (data & 0xfU) << 24, (auxmask & 0xfU) << 24);
		else
			vram_rop_w(offset, (data & 0x3U) << 26, (auxmask & 0xcU) << 24);
		break;
	case RWMODE_ZB:
		if (BIT(auxmask, 8))
			dram_w(offset, data);
		break;
	case RWMODE_WID:
		vram_rop_w(offset, (data & 0xfU) << 28, widmask);
		break;
	case RWMODE_FB_P:
		if (aux4)
			vram_rop_w(offset, data & 0x0fffffffU, pixmask | ((auxmask & 0xfU) << 24));
		else
			vram_rop_w(offset, data & 0xffU, pixmask);
		break;
	case RWMODE_ZB_P:
		if (aux4)
			vram_rop_w(offset, (data & 0x0f000000U) << 4, widmask);
		else
			vram_rop_w(offset, ((data & 0x0c000000U) >> 2) | ((data & 0x03000000U) << 4), ((auxmask & 0x3U) << 24) | widmask);
		if (BIT(auxmask, 8))
			dram_w(offset, data);
		break;
	}
}

u32 sgi_re2_device::unpack(u32 data, unsigned const n, u32 const mode) const
{
	switch (mode)
	{
	case 1: data = u16(data >> (16 * (1 - n))); break;
	case 3: data = u8(data >> (8 * (3 - n))); break;
	}

	return data;
}

bool sgi_re2_device::wid(unsigned const ir, offs_t const offset)
{
	if (!m_reg[REG_ENABWID])
		return true;

	if ((ir == IR_TOPLINE || ir == IR_BOTLINE) && !m_reg[REG_ENABLWID])
		return true;

	unsigned const wid = m_vram[offset] >> 28;

	// 2 or 4 wid bitplanes?
	if (wid4())
	{
		if (BIT(m_reg[REG_DEPTHFN], 3))
			return (wid & 0xe) == (m_reg[REG_CURWID] & 0xe);
		else
			return (wid & 0xf) == (m_reg[REG_CURWID] & 0xf);
	}
	else
		return (wid & 0x3) == (m_reg[REG_CURWID] & 0x3);
}

/*
 * Frame buffer pixel formation from the R, G and B registers (11 fraction
 * bits) for the pixel type, with the 4x4 ordered dither when enabled: an
 * RGB component's upper nibble is incremented when its lower nibble
 * exceeds the dither value, a color index's lower 8 bits when its 4 most
 * significant fraction bits do. The 24 bit frame buffer takes 24 bit RGB
 * (not dithered), 12 bit RGB and 12 bit color index, the 8 bit frame buffer
 * 8 bit (2-3-3 blue-green-red) RGB when ENABRGB is set, otherwise red only,
 * and 8 bit color index. Double buffered types are written to both
 * buffers' bits, the pixel mask selecting the buffer.
 */
u32 sgi_re2_device::pixel() const
{
	static u8 const matrix[4][4] =
	{
		{  0,  8,  2, 10 },
		{ 12,  4, 14,  6 },
		{  3, 11,  1,  9 },
		{ 15,  7, 13,  5 },
	};

	bool const dither = m_reg[REG_ENABDITH] & 1;
	unsigned const d = matrix[(m_y >> 14) & 3][(m_x >> 14) & 3];
	/*
	 * An RGB component is clamped to 0-255: a span's last pixels can be
	 * iterated slightly past the colours at its edges, and a component
	 * just below 0 would otherwise wrap to 255 (white or coloured specks
	 * along dark edges). The geometry engine microcode and the Turbo
	 * DSP program both leave such values to the RE2.
	 */
	auto const clamp = [](u32 acc) -> u32
	{
		s32 const c = s32(acc) >> 11;
		return (c < 0) ? 0U : (c > 0xff) ? 0xffU : u32(c);
	};
	auto const component = [dither, d](u32 c)
	{
		c &= 0xffU;
		if (dither && (c & 0xfU) > d && (c & 0xf0U) != 0xf0U)
			c += 0x10U;
		return c;
	};

	switch (m_reg[REG_PIXTYPE] & 3)
	{
	case 0: // rgb
		if (fb24())
			return clamp(m_r) | clamp(m_g) << 8 | clamp(m_b) << 16;
		else if (m_enabrgb)
			return (component(clamp(m_b)) & 0xc0U) | (component(clamp(m_g)) & 0xe0U) >> 2 | component(clamp(m_r)) >> 5;
		else
			return clamp(m_r);

	case 1: // 12 bit rgb
		{
			u32 const r = component(clamp(m_r)) >> 4;
			u32 const g = component(clamp(m_g)) >> 4;
			u32 const b = component(clamp(m_b)) >> 4;
			u32 const n = r | g << 8 | b << 16;
			return n | n << 4;
		}

	case 2: // color index
	case 3: // 4 bit color index
		{
			u32 index = m_r >> 11;
			if (dither && ((m_r >> 7) & 0xfU) > d)
				index = (index & ~0xffU) | ((index + 1) & 0xffU);

			if (m_reg[REG_PIXTYPE] & 1)
				return (index & 0xfU) | (index & 0xfU) << 4;
			else if (fb24())
				return (index & 0xfffU) | (index & 0xfffU) << 12;
			else
				return index & 0xffU;
		}
	}

	return 0;
}

/*
 * Z buffer or color comparison check: DEPTHFN bits 2-0 select which of
 * greater, equal and less pass (7, the default for no z buffering, always
 * passes). The new value is the Z register (24 bit two's complement)
 * compared with the z buffer, or with COLORCMP set (antialiased lines) the
 * new frame buffer pixel compared with the frame buffer, in the bitplanes
 * the pixel mask enables (a color index is formed in both buffers' bits, but
 * only one buffer is being drawn). With four window
 * id bitplanes DEPTHFN bit 3 makes a pixel whose window id LSB is set pass
 * (fast z clear: the z value there is invalid).
 */
bool sgi_re2_device::zcheck(offs_t const offset, u32 const color) const
{
	unsigned const fn = m_reg[REG_DEPTHFN];
	if ((fn & 7) == 7)
		return true;

	s32 a, b;
	if (m_reg[REG_COLORCMP] & 1)
	{
		u32 const fbmask = m_reg[REG_PIXMASK] & (fb24() ? 0x00ffffffU : 0xffU);
		a = color & fbmask;
		b = m_vram[offset] & fbmask;
	}
	else
	{
		if (wid4() && BIT(fn, 3) && BIT(m_vram[offset], 28))
			return true;

		a = util::sext(u32(m_z >> 14), 24);
		b = util::sext(m_dram[offset], 24);
	}

	return (BIT(fn, 0) && a < b) || (BIT(fn, 1) && a == b) || (BIT(fn, 2) && a > b);
}

bool sgi_re2_device::pattern(unsigned const x, unsigned const n) const
{
	if (!m_reg[REG_ENABPAT])
		return true;

	unsigned const index = (m_reg[REG_ALIGNPAT] ? x : n) % 32;

	return BIT(m_pat, 31 - index);
}

/*
 * Display composition. Only what may have changed is recomposed, as up to
 * a few rectangles (render_damage, in frame buffer coordinates): a frame
 * buffer write marks its pixel, a change to the XMAP2 colour maps or to
 * the RAMDAC tables marks everything, a change to the mode of a window id
 * (a double buffered window's buffer swap) marks the area that showed
 * that window id when last composed, and a change to the cursors marks
 * the area they cover now and the one they covered before. The screen
 * alternates between two bitmaps, so each mark is kept for both; a bitmap
 * not seen before is composed whole.
 */
#ifdef MAME_SGI_RENDER_DIRTY_RECTS
u32 sgi_re2_device::screen_update(screen_device &screen, bitmap_rgb32 &bitmap, rectangle const &cliprect, render_dirty_rects &dirty)
#else
u32 sgi_re2_device::screen_update(screen_device &screen, bitmap_rgb32 &bitmap, rectangle const &cliprect)
#endif
{
	rectangle const &visible = screen.visible_area();

	// frame buffer and screen coordinates: the frame buffer's row 1023 is
	// the top of the screen
	auto const to_screen = [&visible] (rectangle const &r)
	{
		return rectangle(visible.min_x + r.min_x, visible.min_x + r.max_x, visible.min_y + 1023 - r.max_y, visible.min_y + 1023 - r.min_y) & visible;
	};
	auto const to_memory = [&visible] (rectangle const &r)
	{
		return rectangle(r.min_x - visible.min_x, r.max_x - visible.min_x, 1023 - (r.max_y - visible.min_y), 1023 - (r.min_y - visible.min_y)) & rectangle(0, 1279, 0, 1023);
	};
	auto const grow = [] (rectangle &r, rectangle const &a)
	{
		if (r.empty())
			r = a;
		else if (!a.empty())
			r |= a;
	};

	// display state changes recompose everything
	bool all = false;
	for (unsigned i = 0; i < 5; i++)
	{
		u32 const generation = m_xmap[i]->generation();
		if (generation != m_xmap_generation[i])
		{
			m_xmap_generation[i] = generation;
			all = true;
		}
	}
	for (unsigned c = 0; c < 3; c++)
		for (unsigned i = 0; i < 256; i++)
		{
			u8 const level = m_ramdac[c]->lookup(i, 0);
			if (level != m_ramdac_lut[c][i])
			{
				m_ramdac_lut[c][i] = level;
				all = true;
			}
		}
	if (visible != m_compose_visible)
	{
		m_compose_visible = visible;
		all = true;
	}
	if (all)
		m_damage.mark_all();

	// which of the two bitmaps this is
	unsigned const slot = m_damage.slot(&bitmap);

	// the cursors' area, in screen coordinates
	rectangle cursor(0, -1, 0, -1);
	for (bt431_device *const c : m_cursor)
	{
		rectangle const area = c->bounds();
		if (area.empty())
			continue;
		if (cursor.empty())
			cursor = area;
		else
			cursor |= area;
	}

	// the cursors' look: their registers and RAM, and their colours (the
	// RAMDACs' overlay entries)
	bool cursor_changed = cursor != m_compose_cursor;
	for (unsigned i = 0; i < 2; i++)
	{
		u32 const generation = m_cursor[i]->generation();
		if (generation != m_cursor_generation[i])
		{
			m_cursor_generation[i] = generation;
			cursor_changed = true;
		}
	}
	for (unsigned c = 0; c < 3; c++)
		for (unsigned b = 1; b < 4; b++)
		{
			u8 const level = m_ramdac[c]->lookup(0, b);
			if (level != m_cursor_lut[c][b - 1])
			{
				m_cursor_lut[c][b - 1] = level;
				cursor_changed = true;
			}
		}

	// the area the cursors cover now is recomposed when they may look
	// different, and the area they covered before they moved
	if (cursor_changed && !cursor.empty())
		m_damage.mark(to_memory(cursor));
	if (cursor != m_compose_cursor)
	{
		if (!m_compose_cursor.empty())
			m_damage.mark(to_memory(m_compose_cursor));
		m_compose_cursor = cursor;
	}

	// mode registers of the five XMAP2s, by window id; the window ids
	// whose mode changed have their area recomposed
	u16 mode[5][16];
	u16 changed = 0;
	for (unsigned i = 0; i < 5; i++)
		for (unsigned w = 0; w < 16; w++)
		{
			mode[i][w] = m_xmap[i]->mode_r(w);
			if (mode[i][w] != m_xmap_mode[i][w])
			{
				m_xmap_mode[i][w] = mode[i][w];
				changed |= 1U << w;
			}
		}
	for (unsigned w = 0; w < 16; w++)
		if (BIT(changed, w))
			m_damage.mark(m_wid_area[w]);

	// the frame buffer bits each mode displays: the underlay condition
	// tests the displayed pixel, so in the double buffered modes only the
	// selected buffer
	u32 shown[5][16];
	for (unsigned i = 0; i < 5; i++)
		for (unsigned w = 0; w < 16; w++)
		{
			u16 const m = mode[i][w];
			bool const bs = BIT(m, sgi_xmap2_device::BIT_BS);

			switch (m & sgi_xmap2_device::MODE_DM)
			{
			case 0: shown[i][w] = 0x0000ffU; break;
			case 1: shown[i][w] = bs ? 0x0000f0U : 0x00000fU; break;
			case 2: shown[i][w] = bs ? 0xfff000U : 0x000fffU; break;
			case 5: shown[i][w] = bs ? 0xf0f0f0U : 0x0f0f0fU; break;
			default: shown[i][w] = 0xffffffU; break;
			}
		}

	// the area of each window id among the pixels composed now
	rectangle seen[16];
	for (rectangle &r : seen)
		r.set(0, -1, 0, -1);

	// a span of a row of the display, cursors included
	auto const compose_span = [&](u32 *const dest, int const screen_y, int const mem_y, int const x0, int const x1, bool const cursor_row)
	{
		u32 const *const row = &m_vram[mem_y * 0x500];
		int const end = std::min(x1, visible.max_x - visible.min_x);

		// the window ids' runs, in a pass of their own so the composing
		// loop stays as short as it can be
		{
			unsigned run_wid = row[x0] >> 28;
			int run_x = x0;
			for (int mem_x = x0 + 1; mem_x <= end; mem_x++)
				if ((row[mem_x] >> 28) != run_wid)
				{
					grow(seen[run_wid], rectangle(run_x, mem_x - 1, mem_y, mem_y));
					run_wid = row[mem_x] >> 28;
					run_x = mem_x;
				}
			grow(seen[run_wid], rectangle(run_x, end, mem_y, mem_y));
		}

		for (int mem_x = x0; mem_x <= end; mem_x++)
		{
			int const screen_x = visible.min_x + mem_x;
			unsigned const channel = mem_x % 5;
			u32 const data = row[mem_x];
			u16 const m = mode[channel][data >> 28];

			// default is 24 bit rgb single buffered
			rgb_t color = rgb_t(data >> 0, data >> 8, data >> 16);

			// check overlay or underlay
			if (((data >> 20) & m & sgi_xmap2_device::MODE_OE) || ((m & sgi_xmap2_device::MODE_UE) && !(data & shown[channel][data >> 28])))
				color = m_xmap[channel]->overlay_r(data >> 24);
			else
				switch (m & sgi_xmap2_device::MODE_DM)
				{
				case 0: // 8 bit indexed single buffered
					{
						u16 const index = BIT(m, sgi_xmap2_device::BIT_ME) ? ((m & sgi_xmap2_device::MODE_MC) >> 2) | u8(data) : u8(data);

						color = m_xmap[channel]->pen_color(index);
					}
					break;

				case 1: // 4 bit indexed double buffered
					{
						u8 const buffer = BIT(m, sgi_xmap2_device::BIT_BS) ? u8(data) >> 4 : data & 0x0f;
						u16 const index = BIT(m, sgi_xmap2_device::BIT_ME) ? ((m & sgi_xmap2_device::MODE_MC) >> 2) | buffer : buffer;

						color = m_xmap[channel]->pen_color(index);
					}
					break;

				case 2: // 12 bit indexed double buffered
					{
						u16 const buffer = u16(BIT(m, sgi_xmap2_device::BIT_BS) ? data >> 12 : data) & 0x0fff;
						u16 const index = BIT(m, sgi_xmap2_device::BIT_ME) ? ((m & sgi_xmap2_device::MODE_MC) >> 2) | (buffer & 0xff) : buffer;

						color = m_xmap[channel]->pen_color(index);
					}
					break;

				case 5: // 12 bit rgb double buffered
					color = BIT(m, sgi_xmap2_device::BIT_BS) ?
						rgb_t(
							((data >> 0x00) & 0xf0) | ((data >> 0x04) & 0x0f),
							((data >> 0x08) & 0xf0) | ((data >> 0x0c) & 0x0f),
							((data >> 0x10) & 0xf0) | ((data >> 0x14) & 0x0f)) :
						rgb_t(
							((data << 0x04) & 0xf0) | ((data >> 0x00) & 0x0f),
							((data >> 0x04) & 0xf0) | ((data >> 0x08) & 0x0f),
							((data >> 0x0c) & 0xf0) | ((data >> 0x10) & 0x0f));
					break;
				}

			// the cursors, only where they can be
			u8 const cursor_bits = (cursor_row && screen_x >= cursor.min_x && screen_x <= cursor.max_x) ?
				((m_cursor[0]->cur_r(screen_x, screen_y) ? 1 : 0) | (m_cursor[1]->cur_r(screen_x, screen_y) ? 2 : 0)) : 0;

			// apply the gamma ramp and output the pixel
			dest[screen_x] = cursor_bits ?
				rgb_t(
					m_ramdac[0]->lookup(color.r(), cursor_bits),
					m_ramdac[1]->lookup(color.g(), cursor_bits),
					m_ramdac[2]->lookup(color.b(), cursor_bits)) :
				rgb_t(m_ramdac_lut[0][color.r()], m_ramdac_lut[1][color.g()], m_ramdac_lut[2][color.b()]);
		}
	};

	// TODO: variable topscan row and column
	std::vector<rectangle> &area = m_damage_area;
	int const count = m_damage.take(slot, to_memory(visible), area);
#if MAME_SGI_RENDER_DAMAGE_VERIFY
	// compose the whole display again and compare (what was seen is kept)
	auto const verify = [&]()
	{
		rectangle const saved[16] = { seen[0], seen[1], seen[2], seen[3], seen[4], seen[5], seen[6], seen[7],
				seen[8], seen[9], seen[10], seen[11], seen[12], seen[13], seen[14], seen[15] };
		for (int i = 0; i < count; i++)
			m_verify.pixels += u64(area[i].width()) * area[i].height();
		for (int mem_y = 1023; mem_y >= 0; mem_y--)
		{
			int const screen_y = visible.min_y + 1023 - mem_y;
			if (screen_y > visible.max_y)
				continue;
			bool const cursor_row = !cursor.empty() && screen_y >= cursor.min_y && screen_y <= cursor.max_y;
			compose_span(m_verify.row.data(), screen_y, mem_y, 0, std::min(1279, visible.max_x - visible.min_x), cursor_row);
			u32 const *const have = &bitmap.pix(screen_y);
			for (int x = visible.min_x; x <= visible.max_x && x - visible.min_x < 1280; x++)
				if (m_verify.row[x] != have[x])
					m_verify.diffs++;
		}
		std::copy(std::begin(saved), std::end(saved), seen);
		m_verify.report("gr1");
	};
	if (!count)
		verify();
#endif
	if (!count)
		return UPDATE_HAS_NOT_CHANGED;
	for (int i = 0; i < count; i++)
	{
		rectangle const &r = area[i];
		for (int mem_y = r.max_y; mem_y >= r.min_y; mem_y--)
		{
			int const screen_y = visible.min_y + 1023 - mem_y;
			bool const cursor_row = !cursor.empty() && screen_y >= cursor.min_y && screen_y <= cursor.max_y;
			compose_span(&bitmap.pix(screen_y), screen_y, mem_y, r.min_x, r.max_x, cursor_row);
		}
#ifdef MAME_SGI_RENDER_DIRTY_RECTS
		dirty.add(to_screen(r));
#endif
	}

	// a window id's area grows with the pixels composed; after its buffer
	// swap the whole area was composed, so what was seen is all of it
	for (unsigned w = 0; w < 16; w++)
		if (BIT(changed, w))
			m_wid_area[w] = seen[w];
		else
			grow(m_wid_area[w], seen[w]);

#if MAME_SGI_RENDER_DAMAGE_VERIFY
	verify();
#endif
	return 0;
}
