// license:BSD-3-Clause
// copyright-holders:Patrick Mackinlay

/*
 * Silicon Graphics CPU Control Gate Array (CTL1).
 *
 * This gate array theoretically supports up to 16x4 slots of 30-pin 1M or 4M
 * SIMMS with parity. SIMMs must be installed in banks of 4, and all installed
 * SIMMs must be the same capacity. The Personal IRIS 4D/20 and 4D/25 use this
 * device with 4 banks of SIMM slots.
 *
 * Sources:
 *  - VME-Eclipse CPU (VIP10) Specification, Silicon Graphics, Inc.
 *
 * TODO:
 *  - vme bus
 *  - irq5, fpu present
 */

#include "emu.h"
#include "ctl1.h"

#define LOG_PARITY (1U << 1)

//#define VERBOSE (LOG_PARITY)

#include "logmacro.h"

enum cpucfg_mask : u16
{
	CPUCFG_SERDATA = 0x0100, // serial memory data out
	CPUCFG_SIN     = 0x0200, // system init (reset)
	CPUCFG_RPAR    = 0x0400, // enable parity checking
	CPUCFG_SLA     = 0x0800, // enable slave accesses
	CPUCFG_ARB     = 0x1000, // enable vme arbiter
	CPUCFG_BAD     = 0x2000, // write bad parity
	CPUCFG_DOG     = 0x4000, // enable watchdog timer
	CPUCFG_FPER    = 0x8000, // fast peripheral cycle
};

enum memcfg_mask : u8
{
	MEMCFG_MEMSIZE  = 0x0f, // (n+1)/16 memory populated
	MEMCFG_4MRAM    = 0x10, // 4M DRAMs
	MEMCFG_TIMERDIS = 0x20, // disable timer (active low)
	MEMCFG_FMEM     = 0x40, // reduce cas pulse on reads
	MEMCFG_REFDIS   = 0x80, // disable memory refresh (active low)
};

enum parerr_mask : u8
{
	PARERR_GDMA  = 0x01,
	PARERR_DMA   = 0x02,
	PARERR_CPU   = 0x04,
	PARERR_VME   = 0x08,
	PARERR_B3    = 0x10,
	PARERR_B2    = 0x20,
	PARERR_B1    = 0x40,
	PARERR_B0    = 0x80,
	PARERR_BYTE  = 0xf0,
};

DEFINE_DEVICE_TYPE(SGI_CTL1, sgi_ctl1_device, "sgi_ctl1", "SGI CTL1")

sgi_ctl1_device::sgi_ctl1_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
	: device_t(mconfig, SGI_CTL1, tag, owner, clock)
	, m_bus(*this, finder_base::DUMMY_TAG, -1, 32)
	, m_simms(*this, "SIMMS")
	, m_serdin(*this, 0)
	, m_serdout(*this)
	, m_cpuberr(*this)
	, m_gdma_out_cb(*this)
	, m_gdma_full_cb(*this, 1)
{
}

// the largest simm bank (4x4M)
static constexpr u32 BANK_MAX = 1U << (3 + 21);

void sgi_ctl1_device::device_start()
{
	m_parity_bad = 0;

	// every bank is allocated at its largest size, so the save state does
	// not depend on the simm configuration (untouched pages stay unbacked)
	for (unsigned bank = 0; bank < 16; bank++)
	{
		u8 *const raw = static_cast<u8 *>(std::calloc(1, BANK_MAX));
		if (!raw)
			fatalerror("%s: can't allocate RAM bank %c\n", tag(), bank + 'A');
		m_ram[bank].reset(raw);
		save_pointer(NAME(m_ram[bank].get()), BANK_MAX, bank);
	}

	m_memcfg_state = 0;

	save_item(NAME(m_cpucfg));
	save_item(NAME(m_memcfg_state));
	save_item(NAME(m_erradr));
	save_item(NAME(m_parerr));
	save_item(NAME(m_refadr));
	save_item(NAME(m_refresh_timer));

	save_item(NAME(m_gdma_dabr));
	save_item(NAME(m_gdma_addr));
	save_item(NAME(m_gdma_burst));
	save_item(NAME(m_gdma_count));
	save_item(NAME(m_gdma_active));
	save_item(NAME(m_gdma_tomem));
	save_item(NAME(m_gdma_last));
	save_item(NAME(m_gdma_done));
	save_item(NAME(m_gdma_reset));

	machine().save().register_presave(save_prepost_delegate(
			[this] ()
			{
				m_memcfg_state = m_memcfg.has_value() ? (0x100 | m_memcfg.value()) : 0;
			}, "ctl1_presave"));

	// the bus mapping follows the restored memory configuration
	machine().save().register_postload(save_prepost_delegate(
			[this] ()
			{
				if (m_memcfg.has_value())
					m_bus->unmap_readwrite(0x0000'0000U, 0x0fff'ffffU);
				m_memcfg.reset();

				if (BIT(m_memcfg_state, 8))
					map_ram(m_memcfg_state & 0xff);
			}, "ctl1_postload"));
}

void sgi_ctl1_device::device_reset()
{
	m_cpucfg = 0;

	// unmap ram
	if (m_memcfg.has_value())
	{
		m_bus->unmap_readwrite(0x0000'0000U, 0x0fff'ffffU);
		m_memcfg.reset();
	}

	m_erradr = 0;
	m_parerr = 0;
	m_refadr = 0;

	m_refresh_timer = machine().time();

	m_gdma_dabr = 0;
	m_gdma_addr = 0;
	m_gdma_burst = 0;
	m_gdma_count = 0;
	m_gdma_active = false;
	m_gdma_tomem = false;
	m_gdma_last = false;
	m_gdma_done = false;
	m_gdma_reset = false;
}

u8 sgi_ctl1_device::clrerr_r(offs_t offset)
{
	m_parerr &= ~(PARERR_BYTE | (1U << offset));

	return 0;
}

void sgi_ctl1_device::clrerr_w(offs_t offset, u8 data)
{
	m_parerr &= ~(PARERR_BYTE | (1U << offset));
}

void sgi_ctl1_device::cpucfg_w(u16 data)
{
	LOG("cpucfg_w 0x%04x\n", data);

	m_serdout(BIT(data, 8));

	// reset system
	if (BIT(data, 9))
		machine().schedule_soft_reset();

	if ((m_cpucfg ^ data) & CPUCFG_RPAR)
		LOGMASKED(LOG_PARITY, "parity checking %d\n", BIT(data, 10));

	//BIT(data, 11); // enable slave accesses
	//BIT(data, 12); // enable vme arbiter

	if ((m_cpucfg ^ data) & CPUCFG_BAD)
	{
		LOGMASKED(LOG_PARITY, "write bad parity %d\n", BIT(data, 13));

		if ((data & CPUCFG_BAD) && !m_parity && m_memcfg.has_value())
		{
			unsigned const ram_size = ((m_memcfg.value() & MEMCFG_MEMSIZE) + 1) * ((m_memcfg.value() & MEMCFG_4MRAM) ? 16 : 4);

			LOGMASKED(LOG_PARITY, "bad parity activated %dM\n", ram_size);

			m_parity = std::make_unique<u8[]>(ram_size << (20 - 3));
			m_parity_mph = m_bus->install_readwrite_tap(0, (ram_size << 20) - 1, "parity",
				std::bind(&sgi_ctl1_device::parity_r, this, std::placeholders::_1, std::placeholders::_2, std::placeholders::_3),
				std::bind(&sgi_ctl1_device::parity_w, this, std::placeholders::_1, std::placeholders::_2, std::placeholders::_3));
		}
	}

	//BIT(data, 14); // enable watchdog timer
	//BIT(data, 15); // fast peripheral cycle

	m_cpucfg = data;
}

void sgi_ctl1_device::memcfg_w(u8 data)
{
	LOG("memcfg_w 0x%02x\n", data);

	if (!m_memcfg.has_value() || ((m_memcfg.value() ^ data) & (MEMCFG_4MRAM | MEMCFG_MEMSIZE)))
	{
		// remove existing mapping
		if (m_memcfg.has_value())
			m_bus->unmap_readwrite(0x0000'0000U, 0x0fff'ffffU);

		map_ram(data);
	}

	m_memcfg = data;
}

void sgi_ctl1_device::map_ram(u8 data)
{
	unsigned conf_size = (data & MEMCFG_4MRAM) ? 0x100'0000 : 0x40'0000;
	u16 const simms = m_simms->read();

	for (unsigned bank = 0; bank <= (data & MEMCFG_MEMSIZE); bank++)
	{
		unsigned const simm = BIT(simms, bank * 2, 2);

		if (simm)
		{
			unsigned inst_size = 1U << (simm + 21);
			unsigned const size = std::min(inst_size, conf_size);

			m_bus->install_ram(bank * conf_size, bank * conf_size + size - 1, (conf_size - 1) ^ (size - 1), m_ram[bank].get());
		}
	}

	m_memcfg = data;
}

u32 sgi_ctl1_device::refadr_r()
{
	if (m_memcfg.value() & MEMCFG_TIMERDIS)
	{
		// refresh cycle is generated every 64μs
		u64 const refreshes = (machine().time() - m_refresh_timer).as_ticks(15.625_kHz_XTAL);

		// each refresh cycle generates 4 sequential accesses
		// TODO: should the other factor be 1024 for 1M DRAM?
		return u32(m_refadr + refreshes * 4096 * 4);
	}
	else
		return m_refadr;
}

void sgi_ctl1_device::refadr_w(u32 data)
{
	m_refadr = data;
	m_refresh_timer = machine().time();
}

/*
 * Graphics dma moves words between memory and the graphics board through an
 * array of descriptors, two words each, one after another:
 *
 *   0x00  buffer physical address (within one page)
 *   0x04  byte count less 4 (bits 11-0), memory to graphics (bit 13; clear
 *         is graphics to memory), last descriptor of the transfer (bit 15)
 *
 * The descriptor array base register holds the address of the next
 * descriptor. A transfer stops after a descriptor marked last, leaving the
 * register at the following one, so the next start continues the array
 * (the IRIX GR1 driver transfers pixels a line at a time this way). Busy
 * and finished show in the system id register.
 *
 * Words to the graphics are written as fast as the graphics accepts them;
 * words from the graphics are written to memory as the graphics provides
 * them.
 */
void sgi_ctl1_device::gdma_start_w(u8 data)
{
	if (m_gdma_active || m_gdma_reset)
	{
		logerror("graphics dma start while %s\n", m_gdma_active ? "active" : "in reset");
		return;
	}

	m_gdma_active = true;
	m_gdma_done = false;
	m_gdma_last = false;
	m_gdma_count = 0;

	gdma_next();
	gdma_push();
}

// held in reset, the graphics dma stops and forgets a finished transfer
void sgi_ctl1_device::gdma_reset_w(int state)
{
	m_gdma_reset = state;
	if (state)
	{
		m_gdma_active = false;
		m_gdma_done = false;
		m_gdma_count = 0;
	}
}

// complete the current descriptor and load the next one
void sgi_ctl1_device::gdma_next()
{
	while (m_gdma_active && !m_gdma_count)
	{
		if (m_gdma_last)
		{
			m_gdma_active = false;
			m_gdma_last = false;
			m_gdma_done = true;
			return;
		}

		u32 const desc = m_gdma_dabr;
		u32 const count = m_bus->read_dword(desc + 0x04);

		m_gdma_addr = m_bus->read_dword(desc + 0x00);
		m_gdma_count = (count & 0xfff) + 4;
		m_gdma_tomem = !BIT(count, 13);
		m_gdma_last = BIT(count, 15);
		m_gdma_dabr = desc + 8;

		if (count & ~0x0000'afffU)
			logerror("graphics dma descriptor 0x%08x unsupported count 0x%08x\n", desc, count);
	}
}

// write words from memory to the graphics until it is full
void sgi_ctl1_device::gdma_push()
{
	while (m_gdma_active && !m_gdma_tomem)
	{
		if (m_gdma_full_cb())
			return;

		m_gdma_out_cb(m_bus->read_dword(m_gdma_addr));
		m_gdma_addr += 4;
		m_gdma_count = (m_gdma_count > 4) ? m_gdma_count - 4 : 0;

		if (!m_gdma_count)
			gdma_next();
	}
}

// write a word from the graphics to memory
void sgi_ctl1_device::gdma_w(u32 data)
{
	if (!gdma_ready_r())
	{
		logerror("graphics dma word 0x%08x while not ready\n", data);
		return;
	}

	m_bus->write_dword(m_gdma_addr, data);
	m_gdma_addr += 4;
	m_gdma_count = (m_gdma_count > 4) ? m_gdma_count - 4 : 0;

	if (!m_gdma_count)
	{
		gdma_next();
		gdma_push();
	}
}

void sgi_ctl1_device::parity_r(offs_t offset, u32 &data, u32 mem_mask)
{
	if (m_cpucfg & CPUCFG_RPAR)
	{
		bool error = false;
		for (unsigned byte = 0; byte < 4; byte++)
		{
			if (BIT(mem_mask, 24 - byte * 8, 8) && BIT(m_parity[offset >> 3], BIT(offset, 2) * 4 + byte))
			{
				m_parerr |= (PARERR_B0 >> byte) | PARERR_CPU;
				error = true;

				LOGMASKED(LOG_PARITY, "bad parity err 0x%08x byte %d count %d\n", offset, byte, m_parity_bad);
			}
		}

		if (error)
		{
			m_erradr = offset;
			m_cpuberr(1);
		}
	}
}

void sgi_ctl1_device::parity_w(offs_t offset, u32 &data, u32 mem_mask)
{
	if (m_cpucfg & CPUCFG_BAD)
	{
		for (unsigned byte = 0; byte < 4; byte++)
		{
			if (BIT(mem_mask, 24 - byte * 8, 8) && !BIT(m_parity[offset >> 3], BIT(offset, 2) * 4 + byte))
			{
				m_parity[offset >> 3] |= 1U << (BIT(offset, 2) * 4 + byte);
				m_parity_bad++;

				LOGMASKED(LOG_PARITY, "bad parity set 0x%08x byte %d count %d\n", offset, byte, m_parity_bad);
			}
		}
	}
	else
	{
		for (unsigned byte = 0; byte < 4; byte++)
		{
			if (BIT(mem_mask, 24 - byte * 8, 8) && BIT(m_parity[offset >> 3], BIT(offset, 2) * 4 + byte))
			{
				m_parity[offset >> 3] &= ~(1U << (BIT(offset, 2) * 4 + byte));
				m_parity_bad--;

				LOGMASKED(LOG_PARITY, "bad parity clr 0x%08x byte %d count %d\n", offset, byte, m_parity_bad);
			}
		}

		if (m_parity_bad == 0)
		{
			LOGMASKED(LOG_PARITY, "bad parity deactivated\n");

			m_parity_mph.remove();
			m_parity.reset();
		}
	}
}

static INPUT_PORTS_START(ctl1)
	PORT_START("VALID")
	PORT_CONFNAME(0x000f, 0x000f, "Valid Banks")

	PORT_START("SIMMS")
	PORT_CONFNAME(0x00000003, 0x00000001, "RAM bank A") PORT_CONDITION("VALID", 0x0001, EQUALS, 0x0001)
	PORT_CONFSETTING(0x00000000, "Empty")
	PORT_CONFSETTING(0x00000001, "4x1M")
	PORT_CONFSETTING(0x00000003, "4x4M")

	PORT_CONFNAME(0x0000000c, 0x00000004, "RAM bank B") PORT_CONDITION("VALID", 0x0002, EQUALS, 0x0002)
	PORT_CONFSETTING(0x00000000, "Empty")
	PORT_CONFSETTING(0x00000004, "4x1M")
	PORT_CONFSETTING(0x0000000c, "4x4M")

	PORT_CONFNAME(0x00000030, 0x00000010, "RAM bank C") PORT_CONDITION("VALID", 0x0004, EQUALS, 0x0004)
	PORT_CONFSETTING(0x00000000, "Empty")
	PORT_CONFSETTING(0x00000010, "4x1M")
	PORT_CONFSETTING(0x00000030, "4x4M")

	PORT_CONFNAME(0x000000c0, 0x00000040, "RAM bank D") PORT_CONDITION("VALID", 0x0008, EQUALS, 0x0008)
	PORT_CONFSETTING(0x00000000, "Empty")
	PORT_CONFSETTING(0x00000040, "4x1M")
	PORT_CONFSETTING(0x000000c0, "4x4M")


	PORT_CONFNAME(0x00000300, 0x00000000, "RAM bank E") PORT_CONDITION("VALID", 0x0010, EQUALS, 0x0010)
	PORT_CONFSETTING(0x00000000, "Empty")
	PORT_CONFSETTING(0x00000100, "4x1M")
	PORT_CONFSETTING(0x00000300, "4x4M")

	PORT_CONFNAME(0x00000c00, 0x00000000, "RAM bank F") PORT_CONDITION("VALID", 0x0020, EQUALS, 0x0020)
	PORT_CONFSETTING(0x00000000, "Empty")
	PORT_CONFSETTING(0x00000400, "4x1M")
	PORT_CONFSETTING(0x00000c00, "4x4M")

	PORT_CONFNAME(0x00003000, 0x00000000, "RAM bank G") PORT_CONDITION("VALID", 0x0040, EQUALS, 0x0040)
	PORT_CONFSETTING(0x00000000, "Empty")
	PORT_CONFSETTING(0x00001000, "4x1M")
	PORT_CONFSETTING(0x00003000, "4x4M")

	PORT_CONFNAME(0x0000c000, 0x00000000, "RAM bank H") PORT_CONDITION("VALID", 0x0080, EQUALS, 0x0080)
	PORT_CONFSETTING(0x00000000, "Empty")
	PORT_CONFSETTING(0x00004000, "4x1M")
	PORT_CONFSETTING(0x0000c000, "4x4M")


	PORT_CONFNAME(0x00030000, 0x00000000, "RAM bank I") PORT_CONDITION("VALID", 0x0100, EQUALS, 0x0100)
	PORT_CONFSETTING(0x00000000, "Empty")
	PORT_CONFSETTING(0x00010000, "4x1M")
	PORT_CONFSETTING(0x00030000, "4x4M")

	PORT_CONFNAME(0x000c0000, 0x00000000, "RAM bank J") PORT_CONDITION("VALID", 0x0200, EQUALS, 0x0200)
	PORT_CONFSETTING(0x00000000, "Empty")
	PORT_CONFSETTING(0x00040000, "4x1M")
	PORT_CONFSETTING(0x000c0000, "4x4M")

	PORT_CONFNAME(0x00300000, 0x00000000, "RAM bank K") PORT_CONDITION("VALID", 0x0400, EQUALS, 0x0400)
	PORT_CONFSETTING(0x00000000, "Empty")
	PORT_CONFSETTING(0x00100000, "4x1M")
	PORT_CONFSETTING(0x00300000, "4x4M")

	PORT_CONFNAME(0x00c00000, 0x00000000, "RAM bank L") PORT_CONDITION("VALID", 0x0800, EQUALS, 0x0800)
	PORT_CONFSETTING(0x00000000, "Empty")
	PORT_CONFSETTING(0x00400000, "4x1M")
	PORT_CONFSETTING(0x00c00000, "4x4M")


	PORT_CONFNAME(0x03000000, 0x00000000, "RAM bank M") PORT_CONDITION("VALID", 0x1000, EQUALS, 0x1000)
	PORT_CONFSETTING(0x00000000, "Empty")
	PORT_CONFSETTING(0x01000000, "4x1M")
	PORT_CONFSETTING(0x03000000, "4x4M")

	PORT_CONFNAME(0x0c000000, 0x00000000, "RAM bank N") PORT_CONDITION("VALID", 0x2000, EQUALS, 0x2000)
	PORT_CONFSETTING(0x00000000, "Empty")
	PORT_CONFSETTING(0x04000000, "4x1M")
	PORT_CONFSETTING(0x0c000000, "4x4M")

	PORT_CONFNAME(0x30000000, 0x00000000, "RAM bank O") PORT_CONDITION("VALID", 0x4000, EQUALS, 0x4000)
	PORT_CONFSETTING(0x00000000, "Empty")
	PORT_CONFSETTING(0x10000000, "4x1M")
	PORT_CONFSETTING(0x30000000, "4x4M")

	PORT_CONFNAME(0xc0000000, 0x00000000, "RAM bank P") PORT_CONDITION("VALID", 0x8000, EQUALS, 0x8000)
	PORT_CONFSETTING(0x00000000, "Empty")
	PORT_CONFSETTING(0x40000000, "4x1M")
	PORT_CONFSETTING(0xc0000000, "4x4M")

INPUT_PORTS_END

ioport_constructor sgi_ctl1_device::device_input_ports() const
{
	return INPUT_PORTS_NAME(ctl1);
}
