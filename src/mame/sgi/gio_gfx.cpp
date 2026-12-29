// license:BSD-3-Clause
// copyright-holders:blythe
/*
 * Graphics boards as cards for the graphics slot of the IRIS Indigo: the
 * entry board (LG1) and the Express family (GR2).
 *
 * The slot's window is 0x1f000000-0x1f3fffff. An Express board answers at
 * its start, the LG1 near its end. The slot's interrupt line 0 is the
 * Express's FIFO at its high-water mark, line 2 the vertical retrace.
 */

#include "emu.h"
#include "gio_gfx.h"

#include "light.h"
#include "sgi_gr2.h"

#include "sgi_status4x3.lh"
#include "sgi_status5x4.lh"

namespace {

class gio_lg1_device
	: public device_t
	, public device_gio64_card_interface
{
public:
	gio_lg1_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
		: device_t(mconfig, GIO_LG1, tag, owner, clock)
		, device_gio64_card_interface(mconfig, *this)
		, m_lg1(*this, "lg1")
	{
	}

	virtual void mem_map(address_map &map) override ATTR_COLD
	{
		map(0x3f'0000, 0x3f'7fff).m("lg1", FUNC(sgi_lg1_device::map));
	}

protected:
	virtual void device_start() override ATTR_COLD { }

	virtual void device_add_mconfig(machine_config &config) override ATTR_COLD
	{
		SGI_LG1(config, m_lg1);
		m_lg1->write_vblank().set([this](int state) { gio_interrupt<2>(state); });

		config.set_default_layout(layout_sgi_status4x3); // 1024x768
	}

private:
	required_device<sgi_lg1_device> m_lg1;
};

class gio_express_device
	: public device_t
	, public device_gio64_card_interface
{
public:
	virtual void mem_map(address_map &map) override ATTR_COLD
	{
		map(0x00'0000, 0x07'ffff).m("gr2", FUNC(sgi_gr2_device::map));
	}

	virtual bool drives_retrace() const override { return true; }

protected:
	gio_express_device(machine_config const &mconfig, device_type type, char const *tag, device_t *owner, u32 clock, unsigned board, unsigned revision = 3)
		: device_t(mconfig, type, tag, owner, clock)
		, device_gio64_card_interface(mconfig, *this)
		, m_gr2(*this, "gr2")
		, m_board(board)
		, m_revision(revision)
	{
	}

	virtual void device_start() override ATTR_COLD { }

	virtual void device_add_mconfig(machine_config &config) override ATTR_COLD
	{
		SGI_GR2(config, m_gr2);
		m_gr2->set_board(m_board);
		m_gr2->set_revision(m_revision);
		m_gr2->write_vblank().set([this](int state) { gio_interrupt<2>(state); });
		m_gr2->write_fifo().set([this](int state) { gio_interrupt<0>(state); });

		config.set_default_layout(layout_sgi_status5x4); // 1280x1024
	}

private:
	required_device<sgi_gr2_device> m_gr2;
	unsigned const m_board;
	unsigned const m_revision;
};

#define GIO_EXPRESS_CARD(Class, Type, Board) \
class Class : public gio_express_device \
{ \
public: \
	Class(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock) \
		: gio_express_device(mconfig, Type, tag, owner, clock, sgi_gr2_device::Board) \
	{ \
	} \
};

GIO_EXPRESS_CARD(gio_xs_device,      GIO_XS,      BOARD_XS)
GIO_EXPRESS_CARD(gio_xsz_device,     GIO_XSZ,     BOARD_XSZ)
GIO_EXPRESS_CARD(gio_xs24_device,    GIO_XS24,    BOARD_XS24)
GIO_EXPRESS_CARD(gio_xs24z_device,   GIO_XS24Z,   BOARD_XS24Z)
GIO_EXPRESS_CARD(gio_xz_device,      GIO_XZ,      BOARD_XZ)
GIO_EXPRESS_CARD(gio_elan_device,    GIO_ELAN,    BOARD_ELAN)
GIO_EXPRESS_CARD(gio_extreme_device, GIO_EXTREME, BOARD_EXTREME)

#undef GIO_EXPRESS_CARD

// the Indigo2's boards, by their revision: 4 the GR3, 5 to 8 the GU1, 9 to
// 11 the GR5, an XZ with four GE7s
#define GIO_EXPRESS_CARD(Class, Type, Board, Revision) \
class Class : public gio_express_device \
{ \
public: \
	Class(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock) \
		: gio_express_device(mconfig, Type, tag, owner, clock, sgi_gr2_device::Board, Revision) \
	{ \
	} \
};

GIO_EXPRESS_CARD(gio_gr3_elan_device,    GIO_GR3_ELAN,    BOARD_ELAN,    4)
GIO_EXPRESS_CARD(gio_gu1_extreme_device, GIO_GU1_EXTREME, BOARD_EXTREME, 6)
GIO_EXPRESS_CARD(gio_gr5_xz_device,      GIO_GR5_XZ,      BOARD_ELAN,    10)

#undef GIO_EXPRESS_CARD

} // anonymous namespace

DEFINE_DEVICE_TYPE_PRIVATE(GIO_LG1,     device_gio64_card_interface, gio_lg1_device,     "gio_lg1",     "SGI Indigo entry graphics (LG1)")
DEFINE_DEVICE_TYPE_PRIVATE(GIO_XS,      device_gio64_card_interface, gio_xs_device,      "gio_xs",      "SGI XS graphics (1 GE7, 8 bitplanes)")
DEFINE_DEVICE_TYPE_PRIVATE(GIO_XSZ,     device_gio64_card_interface, gio_xsz_device,     "gio_xsz",     "SGI XS graphics with Z buffer (1 GE7, 8 bitplanes)")
DEFINE_DEVICE_TYPE_PRIVATE(GIO_XS24,    device_gio64_card_interface, gio_xs24_device,    "gio_xs24",    "SGI XS24 graphics (1 GE7, 24 bitplanes)")
DEFINE_DEVICE_TYPE_PRIVATE(GIO_XS24Z,   device_gio64_card_interface, gio_xs24z_device,   "gio_xs24z",   "SGI XS24 graphics with Z buffer (1 GE7, 24 bitplanes)")
DEFINE_DEVICE_TYPE_PRIVATE(GIO_XZ,      device_gio64_card_interface, gio_xz_device,      "gio_xz",      "SGI XZ graphics (2 GE7s, 24 bitplanes, Z buffer)")
DEFINE_DEVICE_TYPE_PRIVATE(GIO_ELAN,    device_gio64_card_interface, gio_elan_device,    "gio_elan",    "SGI Elan graphics (4 GE7s, 24 bitplanes, Z buffer)")
DEFINE_DEVICE_TYPE_PRIVATE(GIO_EXTREME, device_gio64_card_interface, gio_extreme_device, "gio_extreme", "SGI Extreme graphics (8 GE7s, 24 bitplanes, Z buffer)")
DEFINE_DEVICE_TYPE_PRIVATE(GIO_GR3_ELAN,    device_gio64_card_interface, gio_gr3_elan_device,    "gio_gr3_elan",    "SGI Indigo2 Elan graphics (4 GE7s, 24 bitplanes, Z buffer)")
DEFINE_DEVICE_TYPE_PRIVATE(GIO_GU1_EXTREME, device_gio64_card_interface, gio_gu1_extreme_device, "gio_gu1_extreme", "SGI Indigo2 Extreme graphics (8 GE7s, 24 bitplanes, Z buffer)")
DEFINE_DEVICE_TYPE_PRIVATE(GIO_GR5_XZ,      device_gio64_card_interface, gio_gr5_xz_device,      "gio_gr5_xz",      "SGI Indigo2 XZ graphics (4 GE7s, 24 bitplanes, Z buffer)")

void indigo_gfx_cards(device_slot_interface &device)
{
	device.option_add("lg1",     GIO_LG1);
	device.option_add("xs",      GIO_XS);
	device.option_add("xsz",     GIO_XSZ);
	device.option_add("xs24",    GIO_XS24);
	device.option_add("xs24z",   GIO_XS24Z);
	device.option_add("xz",      GIO_XZ);
	device.option_add("elan",    GIO_ELAN);
	device.option_add("extreme", GIO_EXTREME);
}

void indigo2_gfx_cards(device_slot_interface &device)
{
	gio64_cards(device);
	device.option_add("xz",      GIO_GR5_XZ);
	device.option_add("elan",    GIO_GR3_ELAN);
	device.option_add("extreme", GIO_GU1_EXTREME);
}
