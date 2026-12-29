// license:BSD-3-Clause
// copyright-holders:Patrick Mackinlay

/*
 * Silicon Graphics Processor Interface Controller (PIC1).
 *
 * TODO:
 *  - parity
 *  - graphics dma stride/line count and graphics operand address
 *  - vme bus
 *
 */
#include "emu.h"
#include "pic1.h"

//#define VERBOSE (LOG_GENERAL|LOG_GDMA)

#define LOG_GDMA (1U << 1)

#include "logmacro.h"

DEFINE_DEVICE_TYPE(SGI_PIC1, sgi_pic1_device, "sgi_pic1", "SGI PIC1")

enum config_mask : u32
{
	CONFIG_RFE      = 0x0001, // refresh enable
	CONFIG_BIGEND   = 0x0002, // endianness
	CONFIG_DBE      = 0x0004, // enable data block refill
	CONFIG_IBE      = 0x0008, // enable instr block refill
	CONFIG_GDE      = 0x0010, // graphics dma complete int enable
	CONFIG_GSE      = 0x0020, // graphics dma sync enable
	CONFIG_FREF     = 0x0040, // fast refresh (giobus >= 33 mhz)
	CONFIG_DVMEBE   = 0x0080, // disable vme bus error
	CONFIG_OLDFREF  = 0x0080, // rfr for pre pic1.5 (rev <= b)
	CONFIG_GR2      = 0x0100, // gr2 giobus mode
	CONFIG_INIT     = 0x0200, // drive vme sysreset (will reset cpu)
	CONFIG_ENPAR    = 0x0400, // parity check on memory reads
	CONFIG_SLAVE    = 0x0800, // allow slave accesses to board
	CONFIG_ARB      = 0x1000, // enable vme arbiter function
	CONFIG_BADPAR   = 0x2000, // write bad parity
	CONFIG_DOG      = 0x4000, // enable watchdog timeout
	CONFIG_GRRESET  = 0x8000, // reset graphics subsystem
};

enum sid_mask : u32
{
	SID_FPPRES  = 0x0001, // fpu present (1=absent)
	SID_DMAERR  = 0x0004, // dma error
	SID_DMAIDLE = 0x0008, // dma ended
	SID_VMERMW  = 0x0020, // vme read-modify-write cycle active
	SID_REV     = 0x01c0, // chip revision

	SID_REVA    = 0x0000,
	SID_REVB    = 0x0040,
	SID_REVC    = 0x0080,
};

sgi_pic1_device::sgi_pic1_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
	: device_t(mconfig, SGI_PIC1, tag, owner, clock)
	, m_bus(*this, finder_base::DUMMY_TAG, -1, 32)
	, m_simms(*this, "SIMMS")
	, m_grreset_cb(*this)
	, m_gdma_out_cb(*this)
	, m_gdma_full_cb(*this, 1)
	, m_gdma_int_cb(*this)
	, m_memcfg{ 0x003f003f, 0x003f003f }
{
}

void sgi_pic1_device::cpucfg_w(u32 data)
{
	u32 const changed = m_cpucfg ^ data;

	m_cpucfg = data;

	if (changed & CONFIG_GRRESET)
		m_grreset_cb(BIT(data, 15));

	if ((changed & CONFIG_GDE) && !(data & CONFIG_GDE))
		m_gdma_int_cb(CLEAR_LINE);
}

static constexpr u32 BANK_MAX = 1U << (3 + 22);

void sgi_pic1_device::device_start()
{
	for (unsigned bank = 0; bank < 4; bank++)
	{
		u8 *const raw = static_cast<u8 *>(std::calloc(1, BANK_MAX));
		if (!raw)
			fatalerror("%s: can't allocate RAM bank %c\n", tag(), bank + 'A');
		m_ram[bank].reset(raw);
		save_pointer(NAME(m_ram[bank].get()), BANK_MAX, bank);

		m_mapped_base[bank] = 0;
		m_mapped_size[bank] = 0;
	}

	save_item(NAME(m_cpucfg));
	save_item(NAME(m_sid));
	save_item(NAME(m_memcfg));
	save_item(NAME(m_dabr));
	save_item(NAME(m_gdma_active));
	save_item(NAME(m_gdma_tomem));
	save_item(NAME(m_gdma_last));
	save_item(NAME(m_gdma_addr));
	save_item(NAME(m_gdma_count));
	save_item(NAME(m_gdma_gio));
	save_item(NAME(m_gdma_width));
	save_item(NAME(m_gdma_lines));
	save_item(NAME(m_gdma_stride));

	// the bus mapping follows the restored memory configuration
	machine().save().register_postload(save_prepost_delegate(
			[this] ()
			{
				for (unsigned offset = 0; offset < 2; offset++)
				{
					unmap_banks(offset);
					map_banks(offset);
				}
			}, "pic1_remap"));
}

void sgi_pic1_device::device_reset()
{
	u8 const simms = m_simms->read();

	// check installed memory
	unsigned bank16m = 0;
	for (unsigned bank = 0; bank < 4; bank++)
	{
		unsigned const size = BIT(simms, bank * 2, 2);

		if (size == 2)
			bank16m++;

		if (size)
			LOG("ram bank %c size %dM\n", bank + 'A', 1U << (size + 2));
		else
			LOG("ram bank %c empty\n", bank + 'A');
	}

	if (bank16m > 1)
		logerror("invalid memory configuration, at most one bank may contain 4M SIMMs\n");

	m_cpucfg = CONFIG_BIGEND;

	// assume memory configuration is invalidated by reset
	memcfg_w(0, 0x003f003f);
	memcfg_w(1, 0x003f003f);

	m_sid = SID_DMAIDLE | ((m_rev << 6) & SID_REV);

	m_dabr = 0;

	m_gdma_active = false;
	m_gdma_tomem = false;
	m_gdma_last = false;
	m_gdma_addr = 0;
	m_gdma_count = 0;
	m_gdma_gio = 0;
	m_gdma_width = 0;
	m_gdma_lines = 0;
	m_gdma_stride = 0;
	m_gdma_int_cb(CLEAR_LINE);
}

void sgi_pic1_device::map(address_map &map)
{
	// system registers
	map(0x0'0000, 0x0'0003).rw(FUNC(sgi_pic1_device::cpucfg_r), FUNC(sgi_pic1_device::cpucfg_w));
	//map(0x0'0004, 0x0'0007); // RSTCONFIG system mode register
	map(0x0'0008, 0x0'000b).r(FUNC(sgi_pic1_device::sid_r));

	// memory configuration registers
	map(0x1'0000, 0x1'0007).rw(FUNC(sgi_pic1_device::memcfg_r), FUNC(sgi_pic1_device::memcfg_w));
	//map(0x1'0100, 0x1'0103); // REFTIM0   refresh timer (wo)

	// memory parity error registers
	map(0x1'0200, 0x1'0203).nopr(); // PARERR    parity error register (ro)
	map(0x1'0204, 0x1'0207).nopr(); // CPUPARADR cpu parity error address (ro)
	map(0x1'0208, 0x1'020b).nopr(); // DMAPARADR dma slave parity error address (ro)
	map(0x1'0210, 0x1'0213).w(FUNC(sgi_pic1_device::parcl_ws));

	// gio bus config
	map(0x2'0000, 0x2'0003).nopw(); // GIO_SLOT0 slot 0 config register
	map(0x2'0004, 0x2'0007).nopw(); // GIO_SLOT1 slot 1 config register
	map(0x2'0008, 0x2'000b).nopw(); // GIO_BURST arbiter burst register
	map(0x2'000c, 0x2'000f).nopw(); // GIO_DELAY arbiter delay register

	// three-way transfer
	//map(0x7'0000, 0x7'0003); // TW_TRIG   3-way transfer trigger data
	//map(0x8'0000, 0x8'0003); // TW_STATUS 3-way status (ro)
	//map(0x8'0004, 0x8'0007); // TW_START  3-way transfer start address (ro)
	//map(0x8'0008, 0x8'000b); // TW_MASK   3-way transfer address mask
	//map(0x8'000c, 0x8'000f); // TW_SUBS   3-way transfer address substitute

	// graphics channel registers
	map(0xa'0000, 0xa'0003).rw(FUNC(sgi_pic1_device::dabr_r), FUNC(sgi_pic1_device::dabr_w));
	//map(0xa'0004, 0xa'0007); // buffer address (ro)
	//map(0xa'0008, 0xa'000b); // buffer length (ro)
	//map(0xa'000c, 0xa'000f); // graphics operand address (ro)
	//map(0xa'0010, 0xa'0013); // stride/line count (ro)
	//map(0xa'0014, 0xa'0017); // next descriptor pointer (ro)
	map(0xa'0100, 0xa'0103).w(FUNC(sgi_pic1_device::gdma_start_w));
}

/*
 * Graphics dma moves words between memory and the graphics board through a
 * chain of descriptors. Each descriptor is five words:
 *
 *   0x00  buffer physical address
 *   0x04  byte count (bits 11-0; bit 30 is a full 4096 byte page), graphics
 *         to memory (bit 13), last descriptor of the transfer (bit 15)
 *   0x08  graphics operand address
 *   0x0c  stride (bits 31-16: bytes from the end of one line to the start
 *         of the next) and line count (bits 15-0: lines - 1); each line is
 *         the byte count long
 *   0x10  next descriptor physical address
 *
 * The descriptor array base register holds the address of the next
 * descriptor. A transfer stops after a descriptor marked last, leaving the
 * register at the following descriptor, so the next start continues the
 * chain (the IRIX GR1 driver transfers pixels a line at a time this way).
 *
 * Words to the graphics are written as fast as the graphics accepts them;
 * words from the graphics are written to memory as the graphics provides
 * them.
 */
void sgi_pic1_device::gdma_start_w(u32 data)
{
	if (m_gdma_active)
	{
		logerror("graphics dma start while active (%s)\n", machine().describe_context());
		return;
	}

	LOGMASKED(LOG_GDMA, "graphics dma start descriptor 0x%08x (%s)\n", m_dabr, machine().describe_context());

	m_sid &= ~SID_DMAIDLE;
	m_gdma_int_cb(CLEAR_LINE);
	m_gdma_active = true;

	gdma_next();
	gdma_push();
}

// complete the current descriptor and load the next one
void sgi_pic1_device::gdma_next()
{
	while (m_gdma_active && !m_gdma_count)
	{
		if (m_gdma_last)
		{
			LOGMASKED(LOG_GDMA, "graphics dma complete\n");

			m_gdma_active = false;
			m_gdma_last = false;
			m_sid |= SID_DMAIDLE;

			if (m_cpucfg & CONFIG_GDE)
				m_gdma_int_cb(ASSERT_LINE);
			return;
		}

		u32 const desc = m_dabr;
		u32 const count = m_bus->read_dword(desc + 0x04);

		m_gdma_addr = m_bus->read_dword(desc + 0x00);
		m_gdma_count = BIT(count, 30) ? 0x1000 : (count & 0xfff);
		m_gdma_tomem = BIT(count, 13);
		m_gdma_last = BIT(count, 15);
		m_gdma_gio = m_bus->read_dword(desc + 0x08);
		u32 const lines = m_bus->read_dword(desc + 0x0c);
		m_gdma_width = m_gdma_count;
		m_gdma_lines = lines & 0xffff;
		m_gdma_stride = s16(lines >> 16);
		m_dabr = m_bus->read_dword(desc + 0x10);

		LOGMASKED(LOG_GDMA, "graphics dma descriptor 0x%08x address 0x%08x count 0x%x %s%s graphics address 0x%08x\n",
			desc, m_gdma_addr, m_gdma_count, m_gdma_tomem ? "to memory" : "from memory", m_gdma_last ? " last" : "", m_gdma_gio);

		if (count & ~0x4000'afffU)
			logerror("graphics dma descriptor 0x%08x unsupported count 0x%08x operand 0x%08x stride/lines 0x%08x\n",
				desc, count, m_bus->read_dword(desc + 0x08), lines);
	}
}

// one word moved: the next address, and the next line at the line's end
void sgi_pic1_device::gdma_step()
{
	m_gdma_addr += 4;
	m_gdma_count = (m_gdma_count > 4) ? m_gdma_count - 4 : 0;
	if (!m_gdma_count && m_gdma_lines)
	{
		m_gdma_lines--;
		m_gdma_addr += m_gdma_stride;
		m_gdma_count = m_gdma_width;
	}
}

// write words from memory to the graphics until it is full; when the
// descriptor names a graphics register (GR2's DMA register), move the
// words through that register, in either direction
void sgi_pic1_device::gdma_push()
{
	while (m_gdma_active && m_gdma_gio)
	{
		if (m_gdma_tomem)
			m_bus->write_dword(m_gdma_addr, m_bus->read_dword(m_gdma_gio));
		else
			m_bus->write_dword(m_gdma_gio, m_bus->read_dword(m_gdma_addr));
		gdma_step();

		if (!m_gdma_count)
			gdma_next();
	}

	while (m_gdma_active && !m_gdma_tomem)
	{
		if (m_gdma_full_cb())
			return;

		m_gdma_out_cb(m_bus->read_dword(m_gdma_addr));
		gdma_step();

		if (!m_gdma_count)
			gdma_next();
	}
}

// write a word from the graphics to memory
void sgi_pic1_device::gdma_w(u32 data)
{
	if (!gdma_ready_r())
	{
		logerror("graphics dma word 0x%08x while not ready (%s)\n", data, machine().describe_context());
		return;
	}

	m_bus->write_dword(m_gdma_addr, data);
	gdma_step();

	if (!m_gdma_count)
	{
		gdma_next();
		gdma_push();
	}
}

void sgi_pic1_device::memcfg_w(offs_t offset, u32 data)
{
	LOG("memcfg%d 0x%08x\n", offset, data);

	unmap_banks(offset);
	m_memcfg[offset] = data;
	map_banks(offset);
}

void sgi_pic1_device::unmap_banks(unsigned offset)
{
	for (unsigned bank = offset * 2; bank < offset * 2 + 2; bank++)
	{
		if (m_mapped_size[bank])
		{
			LOG("unmap bank %c 0x%08x to 0x%08x\n", bank + 'A', m_mapped_base[bank], m_mapped_base[bank] + m_mapped_size[bank] - 1);
			m_bus->unmap_readwrite(m_mapped_base[bank], m_mapped_base[bank] + m_mapped_size[bank] - 1);
			m_mapped_size[bank] = 0;
		}
	}
}

void sgi_pic1_device::map_banks(unsigned offset)
{
	for (unsigned i = 0; i < 2; i++)
	{
		unsigned const bank = offset * 2 + i;
		u32 const base = BIT(m_memcfg[offset], 16 - i * 16, 6) << 22;

		if (base != 0x3f)
		{
			unsigned const size = ram_size(bank);
			if (size)
			{
				LOG("remap bank %c 0x%08x to 0x%08x\n", bank + 'A', base, base + size - 1);
				m_bus->install_ram(base, base + size - 1, m_ram[bank].get());
				m_mapped_base[bank] = base;
				m_mapped_size[bank] = size;
			}
		}
	}
}

void sgi_pic1_device::parcl_ws(u32 data)
{
	LOG("clear parity error\n");
}

// return bytes available in a bank (minimum of installed and configured ram)
unsigned sgi_pic1_device::ram_size(unsigned bank) const
{
	unsigned const inst_size = BIT(m_simms->read(), bank * 2, 2);
	unsigned const conf_size = BIT(m_memcfg[bank >> 1], 24 - (bank & 1) * 16, 4);

	if (inst_size && conf_size)
		return std::min((conf_size + 1) << 22, 1U << (inst_size + 22));
	else
		return 0;
}

static INPUT_PORTS_START(pic1)
	PORT_START("VALID")
	PORT_CONFNAME(0x0f, 0x00, "Valid Banks")

	PORT_START("SIMMS")
	PORT_CONFNAME(0x03, 0x02, "RAM bank A") PORT_CONDITION("VALID", 0x01, EQUALS, 0x01)
	PORT_CONFSETTING(0x00, "Empty")
	PORT_CONFSETTING(0x01, "4x2M")
	PORT_CONFSETTING(0x02, "4x4M")
	PORT_CONFSETTING(0x03, "4x8M")

	PORT_CONFNAME(0x0c, 0x00, "RAM bank B") PORT_CONDITION("VALID", 0x02, EQUALS, 0x02)
	PORT_CONFSETTING(0x00, "Empty")
	PORT_CONFSETTING(0x04, "4x2M")
	PORT_CONFSETTING(0x08, "4x4M")
	PORT_CONFSETTING(0x0c, "4x8M")

	PORT_CONFNAME(0x30, 0x00, "RAM bank C") PORT_CONDITION("VALID", 0x04, EQUALS, 0x04)
	PORT_CONFSETTING(0x00, "Empty")
	PORT_CONFSETTING(0x10, "4x2M")
	PORT_CONFSETTING(0x20, "4x4M")
	PORT_CONFSETTING(0x30, "4x8M")

	PORT_CONFNAME(0xc0, 0x00, "RAM bank D") PORT_CONDITION("VALID", 0x08, EQUALS, 0x08)
	PORT_CONFSETTING(0x00, "Empty")
	PORT_CONFSETTING(0x40, "4x2M")
	PORT_CONFSETTING(0x80, "4x4M")
	PORT_CONFSETTING(0xc0, "4x8M")
INPUT_PORTS_END

ioport_constructor sgi_pic1_device::device_input_ports() const
{
	return INPUT_PORTS_NAME(pic1);
}
