// license:BSD-3-Clause
// copyright-holders:blythe

#ifndef MAME_SGI_SGI_GR2_H
#define MAME_SGI_SGI_GR2_H

#pragma once

#include "vc1.h"

#include "screen.h"

#include <deque>

/*
 * SGI GR2 (Express) graphics: the XS, XS24 and Elan boards of the IRIS
 * Indigo. The HQ2 command engine takes tokens from the graphics FIFO and,
 * with its GE sequencer, drives one or four GE7 geometry engines (SIMD,
 * one microcode); the RE3 raster engine draws into the frame buffer, and
 * the VC1, XMAP5s and Bt457/Bt479 DACs display it.
 */
class sgi_gr2_device
	: public device_t
{
public:
	sgi_gr2_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock = 0);

	auto write_vblank() { return m_vblank_cb.bind(); }

	void map(address_map &map) ATTR_COLD;

protected:
	virtual void device_add_mconfig(machine_config &config) override ATTR_COLD;
	virtual ioport_constructor device_input_ports() const override ATTR_COLD;
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

private:
	// the board options, as Machine Configuration offers them
	enum board : u8
	{
		BOARD_XS = 0,    // one GE7, 8 bitplanes
		BOARD_XS24 = 1,  // one GE7, 24 bitplanes
		BOARD_XS24Z = 2, // one GE7, 24 bitplanes, Z buffer
		BOARD_ELAN = 3,  // four GE7s, 24 bitplanes, Z buffer
	};

	u32 screen_update(screen_device &screen, bitmap_rgb32 &bitmap, rectangle const &cliprect);

	// host access
	u32 fifo_r(offs_t offset);
	void fifo_w(offs_t offset, u32 data);
	u32 hqucode_r(offs_t offset);
	void hqucode_w(offs_t offset, u32 data, u32 mem_mask);
	u32 ge_r(offs_t offset);
	void ge_w(offs_t offset, u32 data, u32 mem_mask);
	u32 hq_r(offs_t offset);
	void hq_w(offs_t offset, u32 data, u32 mem_mask);
	u32 bdvers_r(offs_t offset);
	u32 misc_r(offs_t offset);
	void misc_w(offs_t offset, u32 data, u32 mem_mask);

	unsigned ges() const { return m_board == BOARD_ELAN ? 4 : 1; }

	required_device<screen_device> m_screen;
	required_device<sgi_vc1_device> m_vc1;
	required_ioport m_config;
	devcb_write_line m_vblank_cb;

	u8 m_board;

	std::unique_ptr<u32[]> m_shram;   // shared data RAM, 32K words
	std::unique_ptr<u32[]> m_hqucode; // HQ2 microcode, 24-bit words
	std::unique_ptr<u32[]> m_ram0;    // per GE7: RAM0, 256 words
	// GE7 microcode, 103 bits per word: the datapath part D[102:0] in four
	// words (as RAM0 0xf8-0xfb present it, low word first) and the
	// sequencer part S[25:0] that HQ2 keeps
	std::unique_ptr<u32[]> m_geucode;

	u32 m_hq[0x48];                   // HQ2 registers 0x6a000-0x6a11f
	std::deque<std::pair<u16, u32>> m_fifo; // token, data
	u32 m_misc[0x200];                // clock, DACs, XMAP5s, RE3: logged stubs
};

DECLARE_DEVICE_TYPE(SGI_GR2, sgi_gr2_device)

#endif // MAME_SGI_SGI_GR2_H
