// license:BSD-3-Clause
// copyright-holders:Ryan Holtz
/***************************************************************************

  gio64.h - SGI GIO64 slot bus and GIO64 device emulation

***************************************************************************/

#ifndef MAME_BUS_GIO64_GIO64_H
#define MAME_BUS_GIO64_GIO64_H

#pragma once

class gio64_device;

class gio64_slot_device : public device_t, public device_slot_interface
{
public:
	enum slot_type_t : uint32_t
	{
		GIO64_SLOT_GFX  = 0,
		GIO64_SLOT_EXP0 = 1,
		GIO64_SLOT_EXP1 = 2,
	};

	// construction/destruction
	template <typename T, typename U>
	gio64_slot_device(const machine_config &mconfig, const char *tag, device_t *owner, T &&gio64_tag, slot_type_t slot_type, U &&opts, const char *dflt)
		: gio64_slot_device(mconfig, tag, owner, (uint32_t)0, slot_type)
	{
		set_options(std::forward<U>(opts), dflt, false);
		m_gio64.set_tag(std::forward<T>(gio64_tag));
	}
	gio64_slot_device(const machine_config &mconfig, const char *tag, device_t *owner, uint32_t clock, slot_type_t slot_type = GIO64_SLOT_EXP0);

protected:
	// device_t implementation
	virtual void device_validity_check(validity_checker &valid) const override;
	virtual void device_resolve_objects() override ATTR_COLD;
	virtual void device_start() override ATTR_COLD;

	// configuration
	required_device<gio64_device> m_gio64;
	slot_type_t const m_slot_type;
};

DECLARE_DEVICE_TYPE(GIO64_SLOT, gio64_slot_device)


// class representing interface-specific live GIO64 card
class device_gio64_card_interface : public device_interface
{
	friend class gio64_device;
public:
	// construction/destruction
	virtual ~device_gio64_card_interface();

	// inline configuration
	void set_gio64(gio64_device *gio64, gio64_slot_device::slot_type_t slot_type);

	virtual void mem_map(address_map &map) = 0;

	// whether interrupt line 2 is the vertical retrace itself, which the
	// Indigo2 latches, and not an interrupt the board holds until cleared
	virtual bool drives_retrace() const { return false; }

protected:
	device_gio64_card_interface(const machine_config &mconfig, device_t &device);

	virtual void interface_pre_start() override;

	// drive this card's GIO interrupt line N
	template <int N> void gio_interrupt(int state);

	gio64_device *m_gio64;
	gio64_slot_device::slot_type_t m_slot_type;
};


class gio64_device : public device_t,
	public device_memory_interface
{
	friend class device_gio64_card_interface;
public:
	// construction/destruction
	template <typename T>
	gio64_device(const machine_config &mconfig, const char *tag, device_t *owner, T &&cpu_tag)
		: gio64_device(mconfig, tag, owner, (uint32_t)0)
	{
	}

	gio64_device(const machine_config &mconfig, const char *tag, device_t *owner, uint32_t clock);

	// inline configuration
	template <int N> auto interrupt_cb() { return m_interrupt_cb[N].bind(); }

	virtual space_config_vector memory_space_config() const override;

	const address_space_config m_space_config;

	device_gio64_card_interface *get_gio64_card(int slot);

	template<typename T> void install_card(gio64_slot_device::slot_type_t slot_type, T &device, void (T::*map)(class address_map &map))
	{
		m_device_list[slot_type] = &device;
		install_card(space(0), 0, slot_type, device, map);
	}

	template<typename T> static void install_card(address_space &host, offs_t base, gio64_slot_device::slot_type_t slot_type, T &device, void (T::*map)(class address_map &map))
	{
		switch (slot_type)
		{
		case gio64_slot_device::GIO64_SLOT_GFX:  host.install_device(base | 0x000000, base | 0x3fffff, device, map); break;
		case gio64_slot_device::GIO64_SLOT_EXP0: host.install_device(base | 0x400000, base | 0x5fffff, device, map); break;
		case gio64_slot_device::GIO64_SLOT_EXP1: host.install_device(base | 0x600000, base | 0x9fffff, device, map); break;
		}
	}

	// a card in slot_type drives its interrupt line N; each bus line is
	// the OR of that line across the slots
	void slot_interrupt(gio64_slot_device::slot_type_t slot_type, int n, int state);

	// interrupt lines a slot's card is asserting, bit N for line N
	u8 slot_interrupts(gio64_slot_device::slot_type_t slot_type) const { return m_slot_irq[slot_type]; }

	u64 read(offs_t offset, u64 mem_mask);
	void write(offs_t offset, u64 data, u64 mem_mask);

	// the same for a machine with a 32-bit bus
	u32 read32(offs_t offset, u32 mem_mask);
	void write32(offs_t offset, u32 data, u32 mem_mask);

	// put the cards straight into the host's address space, where the bus is
	// at BASE, so that their registers are not looked up a second time in
	// the bus's own
	void install_cards(address_space &host, offs_t base);

protected:
	gio64_device(const machine_config &mconfig, device_type type, const char *tag, device_t *owner, uint32_t clock);

	// device_t implementation
	virtual void device_start() override ATTR_COLD;

	// internal state
	device_gio64_card_interface *m_device_list[3] = {}; // set as the slots resolve, before this device starts

private:
	devcb_write_line::array<3> m_interrupt_cb;
	u8 m_slot_irq[3];
};

template <int N> void device_gio64_card_interface::gio_interrupt(int state)
{
	m_gio64->slot_interrupt(m_slot_type, N, state);
}

DECLARE_DEVICE_TYPE(GIO64, gio64_device)


void gio64_cards(device_slot_interface &device);

#endif // MAME_BUS_GIO_GIO_H
