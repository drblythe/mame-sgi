// license:BSD-3-Clause
// copyright-holders:Patrick Mackinlay

/*
 * Silicon Graphics Video Controller (VC1).
 *
 * TODO:
 *  - everything; this stub is only enough to pass power-on diagnostics
 */

#include "emu.h"
#include "vc1.h"

//#define VERBOSE (LOG_GENERAL)

#include "logmacro.h"

DEFINE_DEVICE_TYPE(SGI_VC1, sgi_vc1_device, "sgi_vc1", "SGI VC1")

sgi_vc1_device::sgi_vc1_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
	: device_t(mconfig, SGI_VC1, tag, owner, clock)
{
}

void sgi_vc1_device::device_start()
{
	m_ram = std::make_unique<u8[]>(0x8000); // TC55328J-35 32,768x8 CMOS STATIC RAM
	std::fill(std::begin(m_reg), std::end(m_reg), 0);
	std::fill(std::begin(m_xmap), std::end(m_xmap), 0);

	save_item(NAME(m_addr));
	save_item(NAME(m_reg));
	save_item(NAME(m_xmap));
	save_item(NAME(m_sysctl));

	save_pointer(NAME(m_ram), 0x8000);
}

void sgi_vc1_device::device_reset()
{
	m_addr = 0;
	m_sysctl = 0;
}

enum vc1_cmd : unsigned
{
	REGISTER  = 0, // video timing, cursor control, display id control, xmap control
	XMAP_MODE = 1,
	EXT_RAM   = 2,
	TEST      = 3, // test registers
	ADDR_LO   = 4,
	ADDR_HI   = 5,
	SYS_CTRL  = 6,
};

u8 sgi_vc1_device::read(offs_t offset)
{
	switch (offset)
	{
	case REGISTER:
		return m_reg[m_addr++];
	case XMAP_MODE:
		return m_xmap[m_addr++ & 0x7fU];
	case EXT_RAM:
		// reads step through the RAM like writes
		{
			u8 const data = m_ram[m_addr & 0x7fffU];
			if (!machine().side_effects_disabled())
				m_addr++;
			return data;
		}
	case TEST:
		return 2; // revision 1 (firmware reads revision + 1 in bits 0-2)
	case ADDR_LO:
		return u8(m_addr);
	case ADDR_HI:
		return m_addr >> 8;
	case SYS_CTRL:
		return m_sysctl;
	default:
		LOG("read offset %d\n", offset);
		return 0;
	}
}

enum vc1_reg : unsigned
{
	// video timing generator
	VID_EP       = 0x00,
	VID_LC       = 0x02,
	VID_SC       = 0x04,
	VID_TSA      = 0x06,
	VID_TSB      = 0x07,
	VID_TSC      = 0x08,
	VID_LP       = 0x09,
	VID_LS_EP    = 0x0b,
	VID_LR       = 0x0d,
	VID_FC       = 0x10,
	VID_ENABLE   = 0x14,

	// cursor generator
	CUR_EP       = 0x20,
	CUR_XL       = 0x22,
	CUR_YL       = 0x24,
	CUR_MODE     = 0x26,
	CUR_BX       = 0x27,
	CUR_LY       = 0x28,
	CUR_YC       = 0x2a,
	CUR_XC       = 0x2c,
	CUR_CC       = 0x2e,
	CUR_RC       = 0x30,

	// display id generation
	DID_EP       = 0x40,
	DID_END_EP   = 0x42,
	DID_HOR_DIV  = 0x44,
	DID_HOR_MOD  = 0x45,
	DID_LP       = 0x46,
	DID_LS_EP    = 0x48,
	DID_WC       = 0x4a,
	DID_RC       = 0x4c,
	DID_XL       = 0x4e,
	DID_XD5      = 0x50,
	DID_XM5      = 0x51,
	DID_DID      = 0x52,

	// control register
	BLKOUT_EVEN  = 0x60,
	BLKOUT_ODD   = 0x61,
	AUXVIDEO_MAP = 0x62,
};

static const u8 reg_mask[] =
{
	0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
	0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
	0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
	0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,

	0xff, 0xff, 0x07, 0xff, 0x0f, 0xff, 0xff, 0xff,
	0x07, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
	0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
	0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,

	0xff, 0xff, 0xff, 0xff, 0xff, 0x07, 0xff, 0xff,
	0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
	0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
	0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,

	0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
	0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
	0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
	0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
};

void sgi_vc1_device::write(offs_t offset, u8 data)
{
	switch (offset)
	{
	case REGISTER:
		if (m_addr < std::size(reg_mask))
		{
			if ((data & reg_mask[m_addr]) != m_reg[m_addr])
			{
				// the cursor registers (CUR_EP to CUR_RC) change only the cursor
				if (m_addr >= 0x20 && m_addr < 0x32)
					m_cursor_generation++;
				else
					m_generation++;
			}
			m_reg[m_addr] = data & reg_mask[m_addr];

			if (VERBOSE & LOG_GENERAL)
			{
				static const char *const reg_name[] =
				{
					"VID_EP", "", "VID_LC", "", "VID_SC", "", "VID_TSA", "VID_TSB",
					"VID_TSC", "VID_LP", nullptr, "VID_LS_EP", nullptr, "VID_LR", nullptr, nullptr,
					"VID_FC", "", nullptr, nullptr, "VID_ENABLE", "", nullptr, nullptr,
					nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr,

					"CUR_EP", "", "CUR_XL", "", "CUR_YL", "", "CUR_MODE", "CUR_BX",
					"CUR_LY", "", "CUR_YC", "", "CUR_XC", "", "CUR_CC", "",
					"CUR_RC", "", nullptr, nullptr, nullptr, nullptr, nullptr, nullptr,
					nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr,

					"DID_EP", "", "DID_END_EP", "", "DID_HOR_DIV", "DID_HOR_MOD", "DID_LP", "",
					"DID_LS_EP", "", "DID_WC", "", "DID_RC", "", "DID_XL", "",
					"DID_XD5", "DID_XM5", "DID_DID", "", nullptr, nullptr, nullptr, nullptr,
					nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr,

					"BLKOUT_EVEN", "BLKOUT_ODD", "AUXVIDEO_MAP", "", nullptr, nullptr, nullptr, nullptr,
					nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr,
					nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr,
					nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr,
				};

				if (!reg_name[m_addr])
					LOG("reg_w %s(0x%02x) data 0x%02x\n", "UNKNOWN", m_addr, m_reg[m_addr]);
				else if (std::string(reg_name[m_addr]).empty())
					LOG("reg_w %s(0x%02x) data 0x%04x\n", reg_name[m_addr - 1], m_addr - 1, u16(m_reg[m_addr - 1]) << 8 | m_reg[m_addr]);
				else if ((m_addr & 1) || !std::string(reg_name[m_addr + 1]).empty())
					LOG("reg_w %s(0x%02x) data 0x%02x\n", reg_name[m_addr], m_addr, m_reg[m_addr]);
			}
		}
		else
			LOG("write unknown register 0x%04x data 0x%02x\n", m_addr, data);
		m_addr++;
		break;
	case XMAP_MODE:
		m_xmap[m_addr++ & 0x7fU] = data;
		break;
	case EXT_RAM:
		if (m_ram[m_addr & 0x7fffU] != data)
		{
			// the cursor glyph: two planes of 32 rows of 4 bytes at CUR_EP
			if (u16(m_addr - cursor_ep()) < 0x100)
				m_cursor_generation++;
			else
				m_generation++;
			m_ram[m_addr & 0x7fffU] = data;
		}
		m_addr++;
		break;
	case ADDR_LO:
		m_addr = (m_addr & 0xff00U) | (data << 0);
		break;
	case ADDR_HI:
		m_addr = (m_addr & 0x00ffU) | (data << 8);
		break;
	case SYS_CTRL:
		if (data != m_sysctl)
		{
			LOG("sysctl 0x%02x\n", data);
			if ((data ^ m_sysctl) & 0x30)
				m_cursor_generation++;
			if ((data ^ m_sysctl) & ~0x30)
				m_generation++;
		}
		m_sysctl = data;
		break;
	default:
		LOG("write offset %d data 0x%02x\n", offset, data);
		break;
	}
}

/*
 * Video timing. The frame table at VID_EP is a word (the line count: the
 * VC1 stops there, the IRIX tables' end marker being lost when an odd-sized
 * table is loaded a word at a time), then
 * entries of a 16-bit line list address and an 8-bit count of lines that
 * use it, ending with address 0xffff. A line list is entries of state bytes
 * (more follow while bit 7 is clear) and a duration byte: bits 6-0 the
 * duration in 5-pixel units, bit 7 set on the line's last entry. Bit 1 of
 * an entry's first state byte is set over the active pixels. (The IRIX
 * PROM's tables: 1680 x 1065 with 1280 x 1024 active from pixel 350, line
 * 34, at 60 Hz; 1690 x 1064, from 360, 33, at 72 Hz.)
 */
bool sgi_vc1_device::timing(video_timing &t) const
{
	unsigned const RAM_SIZE = 0x8000;
	u16 fp = vid_ep() + 2;
	unsigned const lines = ram16(vid_ep());
	unsigned y = 0, htotal = 0;
	int x0 = -1, x1 = 0, y0 = -1, y1 = 0;
	unsigned active = 0;
	int last_sync = -1;
	u16 first_lp = 0; // the first active line's list
	for (unsigned entries = 0; entries < 256; entries++, fp += 3)
	{
		u16 lp = ram16(fp);
		u16 const line_lp = lp;
		unsigned const count = ram(fp + 2);
		if (lp == 0xffff || y >= lines)
			break;
		// one line of the list
		unsigned x = 0, sync = 0;
		int ax0 = -1, ax1 = 0;
		for (unsigned steps = 0; steps < RAM_SIZE; )
		{
			u8 state = ram(lp++);
			u8 const first = state;
			while (!(state & 0x80) && steps++ < RAM_SIZE)
				state = ram(lp++);
			u8 const duration = ram(lp++);
			unsigned const n = (duration & 0x7f) * 5;
			if (first & 0x20)
				sync += n;
			if (first & 0x02)
			{
				if (ax0 < 0)
					ax0 = x;
				ax1 = x + n;
			}
			x += n;
			steps++;
			if (duration & 0x80)
				break;
		}
		htotal = std::max(htotal, x);
		// a vertical sync line: sync (bit 5) over more than a quarter of the
		// line (horizontal sync alone is a few percent; interlaced formats
		// have half-line sync)
		if (count && sync * 4 > x)
			last_sync = y + count;
		if (ax0 >= 0 && count)
		{
			if (y0 < 0)
			{
				y0 = y;
				x0 = ax0;
				first_lp = line_lp;
				x1 = ax1;
			}
			y1 = y + count;
			active += count;
		}
		y += count;
	}
	// a table being loaded, or not one: its first word is the line count
	if (y0 < 0 || y != lines || htotal < 256 || htotal > 4096 || y < 256 || y > 2048)
		return false;
	t.htotal = htotal;
	t.vtotal = y;
	t.x0 = x0;
	t.width = x1 - x0;
	t.y0 = y0;
	t.height = y1 - y0;
	t.active_lines = active;
	// sync at the end of the frame comes before the next frame's lines
	t.sync_end = (last_sync > y0) ? last_sync - int(y) : last_sync;
	t.cursor_x0 = cursor_start(first_lp, x0);
	return true;
}

/*
 * Where the cursor's x count starts on a line, from two state signals of
 * its line list: bit 2 of the state bytes with (b & 0x53) == 0x50 and bit 2
 * of those with (b & 0x5b) == 0x13; the count starts where both are set,
 * the last time they become so at or before the active area (x0). Each
 * signal holds from one line into the next. The GR2 timing tables put it
 * 250 pixels before the active area at 60 Hz and 240 at 72 Hz, and the
 * cursor-workaround tables (line lists at 0x400, which IRIX selects while
 * the cursor is away from the left edge) at the active area itself: the
 * kernel adds those 250/240 to the cursor x it writes near the left edge.
 */
int sgi_vc1_device::cursor_start(u16 lp, int x0) const
{
	unsigned const RAM_SIZE = 0x8000;
	bool a = false, b = false;
	auto state = [&a, &b](u8 v)
	{
		if ((v & 0x53) == 0x50)
			a = BIT(v, 2);
		if ((v & 0x5b) == 0x13)
			b = BIT(v, 2);
	};
	// one pass for the signals at the line's end, one for the start
	int start = -1;
	for (unsigned pass = 0; pass < 2; pass++)
	{
		u16 p = lp;
		unsigned x = 0;
		bool prev = a && b;
		if (pass == 1 && prev)
			start = 0;
		for (unsigned steps = 0; steps < RAM_SIZE; steps++)
		{
			if (pass == 1 && int(x) > x0)
				break;
			u8 v;
			do
			{
				v = ram(p++);
				state(v);
			} while (!(v & 0x80) && ++steps < RAM_SIZE);
			u8 const duration = ram(p++);
			if (pass == 1)
			{
				bool const now = a && b;
				if (now && !prev)
					start = x;
				prev = now;
			}
			x += (duration & 0x7f) * 5;
			if (duration & 0x80)
				break;
		}
	}
	return start;
}
