// license:BSD-3-Clause
// copyright-holders:Patrick Mackinlay

#ifndef MAME_SGI_VC1_H
#define MAME_SGI_VC1_H

#pragma once

class sgi_vc1_device
	: public device_t
{
public:
	sgi_vc1_device(machine_config const &mconfig, char const *tag, device_t *owner, uint32_t clock);

	u8 read(offs_t offset);
	void write(offs_t offset, u8 data);

	// cursor generator state, for the board's screen update
	u8 sysctl() const { return m_sysctl; }
	// display ids: the frame table at DID_EP holds one line list pointer
	// per scan line. A list is a count followed by that many 16-bit entries,
	// in x order, each the x where a display id starts (pixels, bits 5-15)
	// and the id (bits 0-4); the X server gives windows with their own
	// colour map their own id. The entries increase in x; one that doesn't
	// ends the list (software pads lists with entries the VC1 reads ahead).
	// An id's mode is two bytes in the xmap table; the second gives the
	// pixel's display: bits 2-3 the RAMDAC palette; bit 0 clear for 8-bit
	// pixels, set for 4-bit ones (double-buffered windows), which show the
	// high nibble with bit 1 set (the buffer the X server swaps to) and use
	// the 16 entries of the palette that bits 4-7 select. Returns the
	// line's runs as start x and that mode byte (at most max), or 0
	// without display id tables
	u16 did_ep() const { return u16(m_reg[0x40]) << 8 | m_reg[0x41]; }
	u8 did_mode(unsigned id) const { return m_xmap[(id & 0x1f) * 2 + 1]; }
	// as above, also giving each run's display id when id isn't null
	unsigned line_runs(unsigned line, u16 *x, u8 *mode, unsigned max, u8 *id = nullptr) const
	{
		u16 const ep = did_ep();
		if (!ep)
			return 0;
		u16 const lp = ram16(ep + line * 2);
		unsigned const count = std::min<unsigned>(ram16(lp), max);
		unsigned runs = 0;
		for (unsigned i = 0; i < count; i++)
		{
			u16 const entry = ram16(lp + 2 + i * 2);
			if (runs && (entry >> 5) <= x[runs - 1])
				break;
			x[runs] = entry >> 5;
			if (id)
				id[runs] = entry & 0x1f;
			mode[runs++] = m_xmap[(entry & 0x1f) * 2 + 1];
		}
		return runs;
	}
	bool video_enabled() const { return m_sysctl & 0x04; } // cleared to blank the screen

	// change whenever anything shown changes, other than the display id
	// modes (compare did_mode()) and the cursor; and whenever the cursor
	// changes (its registers, glyph or enable bits)
	u32 generation() const { return m_generation; }
	u32 cursor_generation() const { return m_cursor_generation; }
	// the cursor shows only with both its function (0x20) and display (0x10)
	// bits: the IP12 PROM runs with 0x1d and an unloaded cursor, and the X
	// server clears both while it loads a new cursor glyph
	bool cursor_enabled() const { return (m_sysctl & 0x30) == 0x30; }
	// xmap control: the colour map (bits 4-5) and submap (bits 0-3) the
	// pop-up planes display through
	u8 auxvideo_map() const { return m_reg[0x62]; }
	u16 cursor_ep() const { return u16(m_reg[0x20]) << 8 | m_reg[0x21]; }
	u16 cursor_x() const { return u16(m_reg[0x22]) << 8 | m_reg[0x23]; }
	u16 cursor_y() const { return u16(m_reg[0x24]) << 8 | m_reg[0x25]; }
	u16 cursor_mode() const { return u16(m_reg[0x26]) << 8 | m_reg[0x27]; }
	// the video timing the frame table at VID_EP describes (see vc1.cpp):
	// totals and the active area, in pixels and lines; false when the table
	// doesn't describe a frame with an active area
	struct video_timing
	{
		unsigned htotal, vtotal;
		unsigned x0, width, y0, height;
		unsigned active_lines; // lines with active pixels (both fields of an interlaced frame)
		int sync_end;          // the line after the last vertical sync line before the active area
		int cursor_x0;         // the pixel of the active line where the cursor's x count starts (-1: none found)
	};
	u16 vid_ep() const { return u16(m_reg[0x00]) << 8 | m_reg[0x01]; }
	bool timing(video_timing &t) const;
	int cursor_start(u16 lp, int x0) const;
	u8 ram(u16 address) const { return m_ram[address & 0x7fffU]; }
	u16 ram16(u16 address) const { return u16(ram(address)) << 8 | ram(address + 1); }

protected:
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

private:
	u16 m_addr;
	u8 m_reg[128];
	u8 m_xmap[128];
	u8 m_sysctl;

	std::unique_ptr<u8[]> m_ram;
	u32 m_generation = 0;
	u32 m_cursor_generation = 0;
};

DECLARE_DEVICE_TYPE(SGI_VC1, sgi_vc1_device)

#endif // MAME_SGI_VC1_H
