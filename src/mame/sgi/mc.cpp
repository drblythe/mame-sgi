// license:BSD-3-Clause
// copyright-holders:Ryan Holtz
/*********************************************************************

    mc.cpp

    Silicon Graphics MC (Memory Controller) code

*********************************************************************/

#include "emu.h"
#include "mc.h"

#include "cpu/mips/mips3.h"

#include <cstdlib>

#define LOG_UNKNOWN     (1U << 1)
#define LOG_READS       (1U << 2)
#define LOG_WRITES      (1U << 3)
#define LOG_RPSS        (1U << 4)
#define LOG_WATCHDOG    (1U << 5)
#define LOG_MEMCFG      (1U << 6)
#define LOG_MEMCFG_EXT  (1U << 7)
#define LOG_EEPROM      (1U << 8)
#define LOG_DMA         (1U << 9)
#define LOG_DEFAULT     (LOG_READS | LOG_WRITES | LOG_RPSS | LOG_WATCHDOG | LOG_UNKNOWN)

#define VERBOSE         (0)
#include "logmacro.h"

// On by default. Registers the MIPS3 DRC's add_fastram() fast path for
// main RAM once PROM's boot-time autosizing settles. Correct operation
// depends on: discarding stale JIT code after a runtime fastram change;
// not flushing synchronously from inside a device register write; and
// the correct endianness byte-lane swizzle in mips3drc.cpp's fastram
// accessor for all access sizes (1/2/4 and 8 - a wrong size-8 swizzle
// causes a TLB-miss infinite loop). Measured effect: about 10% fewer
// host instructions and 6% fewer cycles to boot to login. A steady-state
// GL/REX3-heavy workload showed no change in the share of time spent in
// handler_entry_read/write_memory<3,0> (about 7% either way), likely
// because that traffic comes from background guest activity (X server,
// scheduler) rather than the already-compiled workload loop. Kept
// switchable (like nwd33c9x.h's MAME_SGI_SCSI_COARSE_SCHEDULE) so it can
// be turned off if a regression turns up.
#define MAME_SGI_RAM_FASTRAM

// Diagnostic, disabled by default: trace of DMA register writes and of each
// DMA transfer (parameters, translated source address, and the memory around
// the first source word at transfer time) to $MAME_SGI_REX3_HOSTDATA_LOG
// (shared with newport.cpp's host-data trace, appended line by line) once
// emulated time reaches $MAME_SGI_REX3_HOSTDATA_START seconds.
// #define MAME_SGI_MC_DMA_DIAG
#ifdef MAME_SGI_MC_DMA_DIAG
static FILE *mc_dma_diag_file(running_machine &machine)
{
	static FILE *file = nullptr;
	static bool opened = false;
	static double start = -1.0;
	if (start < 0.0)
	{
		const char *s = getenv("MAME_SGI_REX3_HOSTDATA_START");
		start = s ? atof(s) : 0.0;
	}
	if (machine.time().as_double() < start)
		return nullptr;
	if (!opened)
	{
		opened = true;
		if (const char *path = getenv("MAME_SGI_REX3_HOSTDATA_LOG"))
		{
			file = fopen(path, "a");
			if (file)
				setvbuf(file, nullptr, _IOLBF, 0);
		}
	}
	return file;
}
#endif

DEFINE_DEVICE_TYPE(SGI_MC, sgi_mc_device, "sgi_mc", "SGI Memory Controller")

sgi_mc_device::sgi_mc_device(const machine_config &mconfig, const char *tag, device_t *owner, uint32_t clock)
	: device_t(mconfig, SGI_MC, tag, owner, clock)
	, m_maincpu(*this, finder_base::DUMMY_TAG)
	, m_eeprom(*this, finder_base::DUMMY_TAG)
	, m_simms(*this, "SIMMS")
	, m_int_dma_done_cb(*this)
	, m_eisa_present(*this, true)
	, m_dma_timer(nullptr)
	, m_last_update_time(attotime::zero)
	, m_watchdog(0)
	, m_sys_id(0)
	, m_rpss_divider(0)
	, m_refcnt_preload(0)
	, m_refcnt(0)
	, m_gio64_arb_param(0)
	, m_arb_cpu_time(0)
	, m_arb_burst_time(0)
	, m_memcfg{}
	, m_cpu_mem_access_config(0)
	, m_gio_mem_access_config(0)
	, m_cpu_error_addr(0)
	, m_cpu_error_status(0)
	, m_gio_error_addr(0)
	, m_gio_error_status(0)
	, m_sys_semaphore(0)
	, m_gio_lock(0)
	, m_eisa_lock(0)
	, m_gio64_translate_mask(0)
	, m_gio64_substitute_bits(0)
	, m_dma_int_cause(0)
	, m_dma_control(0)
	, m_rpss_counter(0)
	, m_dma_mem_addr(0)
	, m_dma_size(0)
	, m_dma_stride(0)
	, m_dma_gio64_addr(0)
	, m_dma_mode(0)
	, m_dma_count(0)
	, m_dma_run(0)
	, m_eeprom_ctrl(0)
{
}

//-------------------------------------------------
//  device_start - device-specific startup
//-------------------------------------------------

void sgi_mc_device::device_start()
{
	m_sys_id = 0x03; // rev. C MC
	m_sys_id |= m_eisa_present() << 4;

	m_dma_timer = timer_alloc(FUNC(sgi_mc_device::perform_dma), this);
#ifdef MAME_SGI_RAM_FASTRAM
	m_fastram_settle_timer = timer_alloc(FUNC(sgi_mc_device::check_fastram_settle), this);
	m_fastram_committed = false;
	m_fastram_cpu = dynamic_cast<mips3_device *>(m_maincpu.target());
#endif
	m_dma_timer->adjust(attotime::never);

	save_item(NAME(m_last_update_time));
	save_item(NAME(m_cpu_control));
	save_item(NAME(m_watchdog));
	save_item(NAME(m_sys_id));
	save_item(NAME(m_rpss_divider));
	save_item(NAME(m_refcnt_preload));
	save_item(NAME(m_refcnt));
	save_item(NAME(m_gio64_arb_param));
	save_item(NAME(m_arb_cpu_time));
	save_item(NAME(m_arb_burst_time));
	save_item(NAME(m_memcfg));
	save_item(NAME(m_cpu_mem_access_config));
	save_item(NAME(m_gio_mem_access_config));
	save_item(NAME(m_cpu_error_addr));
	save_item(NAME(m_cpu_error_status));
	save_item(NAME(m_gio_error_addr));
	save_item(NAME(m_gio_error_status));
	save_item(NAME(m_sys_semaphore));
	save_item(NAME(m_gio_lock));
	save_item(NAME(m_eisa_lock));
	save_item(NAME(m_gio64_translate_mask));
	save_item(NAME(m_gio64_substitute_bits));
	save_item(NAME(m_dma_int_cause));
	save_item(NAME(m_dma_control));
	save_item(NAME(m_dma_tlb_entry_hi));
	save_item(NAME(m_dma_tlb_entry_lo));
	save_item(NAME(m_rpss_counter));
	save_item(NAME(m_dma_mem_addr));
	save_item(NAME(m_dma_size));
	save_item(NAME(m_dma_stride));
	save_item(NAME(m_dma_gio64_addr));
	save_item(NAME(m_dma_mode));
	save_item(NAME(m_dma_count));
	save_item(NAME(m_dma_run));
	save_item(NAME(m_eeprom_ctrl));
	save_item(NAME(m_semaphore));

	// MAME_SGI_RAM_SAVESTATE_FIX: allocate installed memory here (once, for
	// the device's whole lifetime) rather than in device_reset() - moved so
	// save_pointer() below can register it. Without this, main system RAM
	// is not part of the save state at all: device_reset() re-allocated
	// m_ram[] fresh
	// (make_unique value-initializes to zero) every device_reset() -
	// including the implicit one every -state LOAD performs on a brand-new
	// process - with no save_pointer() registration anywhere, so a -state
	// reload resumed CPU/COP0/device register state exactly as saved while
	// guest RAM silently reset to all-zero (for example, a return address
	// saved on the stack read back as 0x00000000 after a -state reload at
	// the same program point).
	//
	// Can't size these from the real SIMMS config here: ioport_port::read()
	// throws ("Input ports cannot be read at init time!", ioport.cpp) until
	// ioport_manager::m_safe_to_read goes true, which happens well after
	// device_start() (reading it from device_start() crashes). save_pointer()
	// must run before device_start() finishes (registration closes
	// immediately after - running_machine::start(), machine.cpp), so there
	// is no ordering that lets both a real ioport-sized allocation and
	// save-state registration happen together. Instead, always allocate
	// each bank at its true maximum (the size field read by memcfg_w() is
	// 3 bits - BIT(simms, bank*4, 3) - so 1U << (7+21) = 256MB is the
	// largest any bank can ever be asked to be). This is NOT headroom
	// above the real option table - it's the exact worst case once
	// memcfg_w()'s dual-rank handling is accounted for: a bank whose
	// installed-SIMM field encodes "dual rank" gets install_ram() called
	// TWICE from this same buffer (once per rank, at different offsets),
	// so even the highest NAMED INPUT_PORTS_START(mc) CONFSETTING,
	// "4x32M" (dual-rank), needs 2x its own 64MB inst_size = 128MB from
	// a SINGLE bank (with the default config, bank A only: size=0x04000000,
	// ranks=2, max_byte_offset=0x07ffffff = exactly 128MB). Every raw field
	// value the ioport can hold - including two, 0x7/0xf, that no
	// CONFSETTING names but the bit-width still represents - tops out at
	// exactly 256MB, matching this allocation with no headroom to spare. device_reset() below is unchanged apart from no longer
	// (re)allocating - it still reads the real SIMMS config and still
	// only install_ram()-maps the configured subset of each now-always-
	// present buffer; unused bytes just sit there unmapped and harmless,
	// like any oversized host allocation.
	//
	// MAME_SGI_RAM_CALLOC_FIX: calloc(), not make_unique<u8[]>.
	// make_unique<u8[]>(n)'s value-initialization compiles to an explicit,
	// unconditional byte-by-byte zero-write loop (confirmed via
	// disassembly) - it touches, and thus makes host-resident, every one
	// of these 4x256MB=1GB bytes immediately at device_start() time,
	// regardless of how much of it any bank's own CONFSETTING ever maps
	// into the guest's address space: RSS for this allocation is a
	// constant 1GB no matter what RAM is actually configured. calloc() is specified to return zeroed memory too (the
	// guest-visible content is identical either way - RAM still starts
	// zeroed, this is not a determinism change), but glibc recognizes a
	// calloc() request this large is serviced by a fresh mmap() (which
	// the kernel already guarantees is zero-filled) and skips the
	// redundant touch - pages the default config never
	// maps (3 of 4 banks, plus the untouched remainder of bank A's own
	// 256MB reservation above its real 128MB) stay as the shared,
	// non-resident zero-page until something actually writes to them.
	// With calloc(), RSS for this allocation drops to ~128MB, matching
	// what's actually mapped, with zero change to install_ram(), the
	// CONFSETTING menu, or save-state round-tripping (save_pointer()
	// below registers the same full-size buffer regardless of allocator,
	// so every byte - mapped or not - still saves/restores correctly).
	for (unsigned bank = 0; bank < 4; bank++)
	{
		u8 *raw = static_cast<u8 *>(std::calloc(1, 1U << (7 + 21)));
		if (!raw)
			fatalerror("sgi_mc_device: calloc failed allocating %u bytes for RAM bank %u\n", 1U << (7 + 21), bank);
		m_ram[bank].reset(raw);
		save_pointer(NAME(m_ram[bank].get()), 1U << (7 + 21), bank);
	}

	// MAME_SGI_RAM_SAVESTATE_FIX (part 2): save_item(NAME(m_memcfg)) above
	// correctly round-trips the raw m_memcfg[] values through a -state
	// save/load, but memcfg_w() (below)'s install_ram() mapping is a
	// SEPARATE, derived side effect on the address_space's handler tables -
	// it isn't recomputed just because the m_memcfg[] variables changed
	// during deserialization. device_reset() only ever calls memcfg_w()
	// with a literal 0 ("assume memory configuration is invalidated by
	// reset" - the driver's own comment); the real config only gets
	// (re)applied via memcfg_w() when the GUEST'S OWN code later writes it
	// through MMIO, which a continuous boot's PROM naturally does early in
	// POST, but a -state LOAD skips entirely (no MMIO write ever
	// happens - it's a snapshot resume, not a re-execution of PROM's init).
	// Confirmed live via a real repro: a presave hook
	// reading a specific RAM address showed a genuine, real value there
	// (0xBFC0F0E0) at the exact moment of save; a postload hook reading the
	// SAME address after reload showed 0x00000000 - the raw bytes DID
	// round-trip correctly (save_pointer() above is doing its job), but the
	// fresh process's own pre-load, config=0, "everything unmapped" address
	// mapping was still in effect, so reads through the CPU's address space
	// simply weren't reaching the correctly-restored buffer at all. Fix:
	// re-apply memcfg_w() with the just-restored m_memcfg[] values after
	// every load, so the mapping actually reflects what was live at save
	// time instead of the fresh process's own reset-time default.
	machine().save().register_postload(save_prepost_delegate(FUNC(sgi_mc_device::mame_sgi_ram_remap_postload), this));
}

void sgi_mc_device::mame_sgi_ram_remap_postload()
{
	memcfg_w(0, m_memcfg[0]);
	memcfg_w(1, m_memcfg[1]);
}

void sgi_mc_device::device_reset()
{
	m_cpu_control[0] = 0;
	m_cpu_control[1] = 0;
	m_watchdog = 0;
	m_rpss_divider = 0x0104;
	m_refcnt_preload = 0;
	m_refcnt = 0;
	m_gio64_arb_param = 0;
	m_arb_cpu_time = 0;
	m_arb_burst_time = 0;
	m_cpu_mem_access_config = 0;
	m_gio_mem_access_config = 0;
	m_cpu_error_addr = 0;
	m_cpu_error_status = 0;
	m_gio_error_addr = 0;
	m_gio_error_status = 0;
	m_sys_semaphore = 0;
	m_gio_lock = 0;
	m_eisa_lock = 0;
	m_gio64_translate_mask = 0;
	m_gio64_substitute_bits = 0;
	m_dma_int_cause = 0;
	m_dma_control = 0;
	for (int i = 0; i < 4; i++)
	{
		m_dma_tlb_entry_hi[i] = 0;
		m_dma_tlb_entry_lo[i] = 0;
	}
	m_rpss_counter = 0;
	m_dma_mem_addr = 0;
	m_dma_size = 0;
	m_dma_stride = 0;
	m_dma_gio64_addr = 0;
	m_dma_mode = 0;
	m_dma_count = 0;
	m_dma_run = 0;
	m_eeprom_ctrl = 0;
	memset(m_semaphore, 0, sizeof(uint32_t) * 16);

	m_space = &m_maincpu->space(AS_PROGRAM);

	// MAME_SGI_RAM_SAVESTATE_FIX: allocation itself now happens once in
	// device_start() (see its own comment) so save_pointer() has a stable
	// buffer to register - this only logs the already-allocated bank sizes
	// for parity with the removed allocation loop's own logging.
	{
		u16 const simms = m_simms->read();
		for (unsigned bank = 0; bank < 4; bank++)
		{
			u32 const size = BIT(simms, bank * 4, 3);
			if (size == 0)
				LOG("ram bank %c empty\n", bank + 'A');
			else
				LOG("ram bank %c size %dM (%s rank)\n",
					bank + 'A', 1U << (size + 1), BIT(simms, bank * 4 + 3) ? "dual" : "single");
		}
	}

	// assume memory configuration is invalidated by reset
	memcfg_w(0, 0);
	memcfg_w(1, 0);
}

void sgi_mc_device::set_cpu_buserr(uint32_t address, uint64_t mem_mask)
{
	m_cpu_error_addr = address;
	m_cpu_error_status = 0x00000400;
	uint64_t mask = 0x00000000000000ffULL;
	for (uint32_t bit = 0; bit < 8; bit++)
	{
		if (mem_mask & mask)
		{
			m_cpu_error_status |= (1 << bit);
		}
		mask <<= 8;
	}
}

uint32_t sgi_mc_device::dma_translate(uint32_t address)
{
	// DMA control bit 8 enables virtual address translation; without it the
	// memory address is physical
	if (!BIT(m_dma_control, 8))
		return address;

	for (int entry = 0; entry < 4; entry++)
	{
		if ((address & 0xffc00000) == (m_dma_tlb_entry_hi[entry] & 0xffc00000))
		{
			const uint32_t vpn_lo = (address & 0x003ff000) >> 12;
			// the low entry holds the page table's physical address >> 6
			// (bits 25:6, bit 1 valid), like the PTE's own frame number
			const uint32_t pte = m_space->read_dword(((m_dma_tlb_entry_lo[entry] & 0x03ffffc0) << 6) + (vpn_lo << 2));
			const uint32_t offset = address & 0xfff;
			return ((pte & 0x03ffffc0) << 6) + offset;
		}
	}
	return 0;
}

// The arbitration parameters hold the width of the graphics board (bit 1)
// and of the expansion slots (bits 2 and 3): 1 for 64 bits
bool sgi_mc_device::dma_gio32(uint32_t gio_addr) const
{
	if (gio_addr < 0x1f000000 || gio_addr >= 0x1fa00000)
		return false;
	return !BIT(m_gio64_arb_param, (gio_addr < 0x1f400000) ? 1 : (gio_addr < 0x1f600000) ? 2 : 3);
}

// A transfer sends its address once: a 32-bit board gets the two halves of
// a doubleword one after the other at the same address
uint64_t sgi_mc_device::dma_gio_read(uint32_t gio_addr, uint64_t mem_mask)
{
	if (!dma_gio32(gio_addr))
		return m_space->read_qword(gio_addr);

	uint64_t data = 0;
	if (uint32_t(mem_mask >> 32))
		data = uint64_t(m_space->read_dword(gio_addr)) << 32;
	if (uint32_t(mem_mask))
		data |= m_space->read_dword(gio_addr);
	return data;
}

void sgi_mc_device::dma_gio_write(uint32_t gio_addr, uint64_t data, uint64_t mem_mask)
{
	if (!dma_gio32(gio_addr))
	{
		m_space->write_qword(gio_addr, data, mem_mask);
		return;
	}

	if (uint32_t(mem_mask >> 32))
		m_space->write_dword(gio_addr, uint32_t(data >> 32), uint32_t(mem_mask >> 32));
	if (uint32_t(mem_mask))
		m_space->write_dword(gio_addr, uint32_t(data), uint32_t(mem_mask));
}

TIMER_CALLBACK_MEMBER(sgi_mc_device::perform_dma)
{
	uint32_t memory_addr = m_dma_mem_addr;
	uint32_t linecount = get_line_count();
	uint32_t zoomcount = get_zoom_count();
	uint32_t bytecount = get_byte_count();
	const uint32_t gio_addr = m_dma_gio64_addr;
	const uint32_t linewidth = get_line_width();
	const uint32_t linezoom = get_line_zoom();
	const uint32_t stride = get_stride();
#ifdef MAME_SGI_MC_DMA_DIAG
	if (FILE *f = mc_dma_diag_file(machine()))
	{
		const uint32_t phys = dma_translate(memory_addr);
		fprintf(f, "D t=%.6f mode=%x mem=%08x phys=%08x size=%08x stride=%08x count=%08x gio=%08x lines=%u zoom=%u bytes=%u width=%u lzoom=%u str=%d m8=%016llx m0=%016llx p8=%016llx\n",
				machine().time().as_double(), m_dma_mode, memory_addr, phys, m_dma_size, m_dma_stride, m_dma_count, gio_addr,
				linecount, zoomcount, bytecount, linewidth, linezoom, (int)stride,
				(unsigned long long)m_space->read_qword(phys - 8), (unsigned long long)m_space->read_qword(phys),
				(unsigned long long)m_space->read_qword(phys + 8));
	}
#endif
	m_dma_size &= 0x0000ffff;
	m_dma_count = 0;
	while (linecount > 0)
	{
		linecount--;
		while (zoomcount > 0)
		{
			zoomcount--;
			// lines to the GIO bus start at the 32-bit word holding the
			// first byte, with only the line's own bytes enabled: a 32-bit
			// device such as the LG1 takes the word whole (its X driver
			// offsets the destination by the address's low two bits to
			// match), the REX3 takes pixels from the enabled bytes alone
			uint32_t skew = 0;
			if (!(m_dma_mode & MODE_TO_HOST) && (m_dma_mode & MODE_DIR) && bytecount == linewidth)
			{
				skew = memory_addr & 3;
				memory_addr -= skew;
				bytecount += skew;
			}
			while (bytecount > 0)
			{
				if (m_dma_mode & MODE_TO_HOST)
				{
					if (m_dma_mode & MODE_FILL)
					{   // Fill mode
						m_space->write_dword(dma_translate(memory_addr), m_dma_gio64_addr);
						if (m_dma_mode & MODE_DIR)
							memory_addr += 4;
						else
							memory_addr -= 4;
						bytecount -= 4;
					}
					else
					{
						uint32_t length = 8;
						uint64_t shift = 56;
						if (bytecount < 8)
							length = bytecount;

						uint64_t data = dma_gio_read(gio_addr, ~u64(0) << (64 - 8 * length));
						for (uint32_t i = 0; i < length; i++)
						{
							m_space->write_byte(dma_translate(memory_addr), (uint8_t)(data >> shift));
							if (m_dma_mode & MODE_DIR)
								memory_addr++;
							else
								memory_addr--;
							shift -= 8;
						}

						bytecount -= length;
					}
				}
				else
				{
					uint32_t length = 8;
					uint64_t shift = 56;
					if (bytecount < 8)
						length = bytecount;

					uint64_t data = 0;
					for (uint32_t i = 0; i < length; i++)
					{
						data |= (uint64_t)m_space->read_byte(dma_translate(memory_addr)) << shift;
						if (m_dma_mode & MODE_DIR)
							memory_addr++;
						else
							memory_addr--;
						shift -= 8;
					}

					// a partial last word writes only its valid bytes, so a
					// 32-bit device sees just the half that carries data
					dma_gio_write(gio_addr, data, (~u64(0) << (64 - 8 * length)) & (~u64(0) >> (8 * skew)));
					skew = 0;
					bytecount -= length;
				}
			}
			bytecount = linewidth;

			if (zoomcount > 0)
			{
				if (m_dma_mode & MODE_DIR)
					memory_addr -= linewidth;
				else
					memory_addr += linewidth;
			}
		}
		zoomcount = linezoom;
		memory_addr += stride;
	}

	m_dma_mem_addr = memory_addr;

	m_dma_timer->adjust(attotime::never);
	m_dma_run |= (1 << 3);
	m_dma_run &= ~(1 << 6);
	if (BIT(m_dma_control, 4))
	{
		m_dma_int_cause |= (1 << 3);
		m_int_dma_done_cb(ASSERT_LINE);
	}
}

void sgi_mc_device::update_count()
{
	const uint32_t divide = (m_rpss_divider & 0xff) + 1;
	const uint32_t increment = (m_rpss_divider >> 8) & 0xff;
	const uint32_t freq = clock() / divide;
	const attotime elapsed = machine().scheduler().time() - m_last_update_time;
	/* Quantise elapsed to the clock frequency */
	const auto ticks = elapsed.as_ticks(freq);
	m_last_update_time += attotime::from_ticks(ticks, freq);
	m_rpss_counter += uint32_t(ticks * increment);
}

uint32_t sgi_mc_device::read(offs_t offset, uint32_t mem_mask)
{
	switch (offset & ~1)
	{
	case 0x0000/4:
	case 0x0008/4:
	{
		const uint32_t index = (offset >> 3) & 1;
		LOGMASKED(LOG_READS, "%s: CPU Control %d Read: %08x & %08x\n", machine().describe_context(), index, m_cpu_control[index], mem_mask);
		return m_cpu_control[index];
	}
	case 0x0010/4:
		LOGMASKED(LOG_WATCHDOG, "%s: Watchdog Timer Read: %08x & %08x\n", machine().describe_context(), m_watchdog, mem_mask);
		return m_watchdog;
	case 0x0018/4:
		LOGMASKED(LOG_READS, "%s: System ID Read: %08x & %08x\n", machine().describe_context(), m_sys_id, mem_mask);
		return m_sys_id;
	case 0x0028/4:
		LOGMASKED(LOG_RPSS, "%s: RPSS Divider Read: %08x & %08x\n", machine().describe_context(), m_rpss_divider, mem_mask);
		return m_rpss_divider;
	case 0x0030/4:
	{
		// Disabled - we don't have a dump from real hardware, and IRIX 5.x freaks out with default contents.
		uint32_t ret = (m_eeprom_ctrl & ~0x10);// | m_eeprom->do_read() << 4;
		LOGMASKED(LOG_READS, "%s: R4000 EEPROM Read: %08x & %08x\n", machine().describe_context(), ret, mem_mask);
		return ret;
	}
	case 0x0040/4:
		LOGMASKED(LOG_READS, "%s: Refresh Count Preload Read: %08x & %08x\n", machine().describe_context(), m_refcnt_preload, mem_mask);
		return m_refcnt_preload;
	case 0x0048/4:
		LOGMASKED(LOG_READS, "%s: Refresh Count Read: %08x & %08x\n", machine().describe_context(), m_refcnt, mem_mask);
		return m_refcnt;
	case 0x0080/4:
		LOGMASKED(LOG_READS, "%s: GIO64 Arbitration Param Read: %08x & %08x\n", machine().describe_context(), m_gio64_arb_param, mem_mask);
		return m_gio64_arb_param;
	case 0x0088/4:
		LOGMASKED(LOG_READS, "%s: Arbiter CPU Time Read: %08x & %08x\n", machine().describe_context(), m_arb_cpu_time, mem_mask);
		return m_arb_cpu_time;
	case 0x0098/4:
		LOGMASKED(LOG_READS, "%s: Arbiter Long Burst Time Read: %08x & %08x\n", machine().describe_context(), m_arb_burst_time, mem_mask);
		return m_arb_burst_time;
	case 0x00c0/4:
	case 0x00c8/4:
	{
		const uint32_t index = (offset >> 1) & 1;
		LOGMASKED(LOG_MEMCFG, "%s: Memory Configuration Register %d Read: %08x & %08x\n", machine().describe_context(), index, m_memcfg[index], mem_mask);
		return m_memcfg[index];
	}
	case 0x00d0/4:
		LOGMASKED(LOG_READS, "%s: CPU Memory Access Config Params Read: %08x & %08x\n", machine().describe_context(), m_cpu_mem_access_config, mem_mask);
		return m_cpu_mem_access_config;
	case 0x00d8/4:
		LOGMASKED(LOG_READS, "%s: GIO Memory Access Config Params Read: %08x & %08x\n", machine().describe_context(), m_gio_mem_access_config, mem_mask);
		return m_gio_mem_access_config;
	case 0x00e0/4:
		LOGMASKED(LOG_READS, "%s: CPU Error Address Read: %08x & %08x\n", machine().describe_context(), m_cpu_error_addr, mem_mask);
		return m_cpu_error_addr;
	case 0x00e8/4:
		LOGMASKED(LOG_READS, "%s: CPU Error Status Read: %08x & %08x\n", machine().describe_context(), m_cpu_error_status, mem_mask);
		return m_cpu_error_status;
	case 0x00f0/4:
		LOGMASKED(LOG_READS, "%s: GIO Error Address Read: %08x & %08x\n", machine().describe_context(), m_gio_error_addr, mem_mask);
		return m_gio_error_addr;
	case 0x00f8/4:
		LOGMASKED(LOG_READS, "%s: GIO Error Status Read: %08x & %08x\n", machine().describe_context(), m_gio_error_status, mem_mask);
		return m_gio_error_status;
	case 0x0100/4:
		LOGMASKED(LOG_READS, "%s: System Semaphore Read: %08x & %08x\n", machine().describe_context(), m_sys_semaphore, mem_mask);
		return m_sys_semaphore;
	case 0x0108/4:
		LOGMASKED(LOG_READS, "%s: GIO Lock Read: %08x & %08x\n", machine().describe_context(), m_gio_lock, mem_mask);
		return m_gio_lock;
	case 0x0110/4:
		LOGMASKED(LOG_READS, "%s: EISA Lock Read: %08x & %08x\n", machine().describe_context(), m_eisa_lock, mem_mask);
		return m_eisa_lock;
	case 0x0150/4:
		LOGMASKED(LOG_READS | LOG_DMA, "%s: GIO64 Translation Address Mask Read: %08x & %08x\n", machine().describe_context(), m_gio64_translate_mask, mem_mask);
		return m_gio64_translate_mask;
	case 0x0158/4:
		LOGMASKED(LOG_READS | LOG_DMA, "%s: GIO64 Translation Address Substitution Bits Read: %08x & %08x\n", machine().describe_context(), m_gio64_substitute_bits, mem_mask);
		return m_gio64_substitute_bits;
	case 0x0160/4:
		LOGMASKED(LOG_READS | LOG_DMA, "%s: DMA Interrupt Cause: %08x & %08x\n", machine().describe_context(), m_dma_int_cause, mem_mask);
		return m_dma_int_cause;
	case 0x0168/4:
		LOGMASKED(LOG_READS | LOG_DMA, "%s: DMA Control Read: %08x & %08x\n", machine().describe_context(), m_dma_control, mem_mask);
		return m_dma_control;
	case 0x0180/4:
		LOGMASKED(LOG_READS | LOG_DMA, "%s: DMA TLB Entry 0 High Read: %08x & %08x\n", machine().describe_context(), m_dma_tlb_entry_hi[0], mem_mask);
		return m_dma_tlb_entry_hi[0];
	case 0x0188/4:
		LOGMASKED(LOG_READS | LOG_DMA, "%s: DMA TLB Entry 0 Low Read: %08x & %08x\n", machine().describe_context(), m_dma_tlb_entry_lo[0], mem_mask);
		return m_dma_tlb_entry_lo[0];
	case 0x0190/4:
		LOGMASKED(LOG_READS | LOG_DMA, "%s: DMA TLB Entry 1 High Read: %08x & %08x\n", machine().describe_context(), m_dma_tlb_entry_hi[1], mem_mask);
		return m_dma_tlb_entry_hi[1];
	case 0x0198/4:
		LOGMASKED(LOG_READS | LOG_DMA, "%s: DMA TLB Entry 1 Low Read: %08x & %08x\n", machine().describe_context(), m_dma_tlb_entry_lo[1], mem_mask);
		return m_dma_tlb_entry_lo[1];
	case 0x01a0/4:
		LOGMASKED(LOG_READS | LOG_DMA, "%s: DMA TLB Entry 2 High Read: %08x & %08x\n", machine().describe_context(), m_dma_tlb_entry_hi[2], mem_mask);
		return m_dma_tlb_entry_hi[2];
	case 0x01a8/4:
		LOGMASKED(LOG_READS | LOG_DMA, "%s: DMA TLB Entry 2 Low Read: %08x & %08x\n", machine().describe_context(), m_dma_tlb_entry_lo[2], mem_mask);
		return m_dma_tlb_entry_lo[2];
	case 0x01b0/4:
		LOGMASKED(LOG_READS | LOG_DMA, "%s: DMA TLB Entry 3 High Read: %08x & %08x\n", machine().describe_context(), m_dma_tlb_entry_hi[3], mem_mask);
		return m_dma_tlb_entry_hi[3];
	case 0x01b8/4:
		LOGMASKED(LOG_READS | LOG_DMA, "%s: DMA TLB Entry 3 Low Read: %08x & %08x\n", machine().describe_context(), m_dma_tlb_entry_lo[3], mem_mask);
		return m_dma_tlb_entry_lo[3];
	case 0x1000/4:
		LOGMASKED(LOG_RPSS, "%s: RPSS Counter Read: %08x & %08x\n", machine().describe_context(), m_rpss_counter, mem_mask);
		update_count();
		return m_rpss_counter;
	case 0x2000/4:
	case 0x2008/4:
		LOGMASKED(LOG_READS | LOG_DMA, "%s: DMA Memory Address Read: %08x & %08x\n", machine().describe_context(), m_dma_mem_addr, mem_mask);
		return m_dma_mem_addr;
	case 0x2010/4:
		LOGMASKED(LOG_READS | LOG_DMA, "%s: DMA Line Count and Width Read: %08x & %08x\n", machine().describe_context(), m_dma_size, mem_mask);
		return m_dma_size;
	case 0x2018/4:
		LOGMASKED(LOG_READS | LOG_DMA, "%s: DMA Line Zoom and Stride Read: %08x & %08x\n", machine().describe_context(), m_dma_stride, mem_mask);
		return m_dma_stride;
	case 0x2020/4:
	case 0x2028/4:
		LOGMASKED(LOG_READS | LOG_DMA, "%s: DMA GIO64 Address Read: %08x & %08x\n", machine().describe_context(), m_dma_gio64_addr, mem_mask);
		return m_dma_gio64_addr;
	case 0x2030/4:
		LOGMASKED(LOG_READS | LOG_DMA, "%s: DMA Mode Write: %08x & %08x\n", machine().describe_context(), m_dma_mode, mem_mask);
		return m_dma_mode;
	case 0x2038/4:
		LOGMASKED(LOG_READS | LOG_DMA, "%s: DMA Zoom Count Read: %08x & %08x\n", machine().describe_context(), m_dma_count, mem_mask);
		return m_dma_count;
	case 0x2040/4:
		LOGMASKED(LOG_READS | LOG_DMA, "%s: DMA Start Read\n", machine().describe_context());
		return 0;
	case 0x2048/4:
	{
		if (!(m_dma_run & 0x40))
		{
			LOGMASKED(LOG_READS | LOG_DMA, "%s: DMA Run Read: %08x & %08x\n", machine().describe_context(), m_dma_run, mem_mask);
		}
		return m_dma_run;
	}
	case 0x10000/4:
	case 0x11000/4:
	case 0x12000/4:
	case 0x13000/4:
	case 0x14000/4:
	case 0x15000/4:
	case 0x16000/4:
	case 0x17000/4:
	case 0x18000/4:
	case 0x19000/4:
	case 0x1a000/4:
	case 0x1b000/4:
	case 0x1c000/4:
	case 0x1d000/4:
	case 0x1e000/4:
	case 0x1f000/4:
	{
		const uint32_t index = (offset - 0x4000) >> 10;
		const uint32_t data = m_semaphore[index];
		LOGMASKED(LOG_READS, "%s: Semaphore %d Read: %08x & %08x\n", machine().describe_context(), index, data, mem_mask);
		m_semaphore[index] = 1;
		return data;
	}
	default:
		LOGMASKED(LOG_READS | LOG_UNKNOWN, "%s: Unmapped MC read: %08x & %08x\n", machine().describe_context(), 0x1fa00000 + offset*4, mem_mask);
		return 0;
	}
	return 0;
}

void sgi_mc_device::write(offs_t offset, uint32_t data, uint32_t mem_mask)
{
#ifdef MAME_SGI_MC_DMA_DIAG
	if (offset >= 0x2000/4 && offset <= 0x2070/4)
		if (FILE *f = mc_dma_diag_file(machine()))
			fprintf(f, "R t=%.6f ctx=%s reg=%04x data=%08x mask=%08x\n", machine().time().as_double(),
					machine().describe_context().c_str(), offset * 4, data, mem_mask);
#endif
	switch (offset & ~1)
	{
	case 0x0000/4:
	case 0x0008/4:
	{
		const uint32_t index = (offset >> 1) & 1;
		LOGMASKED(LOG_WRITES, "%s: CPU Control %d Write: %08x & %08x\n", machine().describe_context(), index, data, mem_mask);
		m_cpu_control[index] = data;
		break;
	}
	case 0x0010/4:
		LOGMASKED(LOG_WATCHDOG, "%s: Watchdog Timer Clear\n", machine().describe_context());
		m_watchdog = 0;
		break;
	case 0x0028/4:
		LOGMASKED(LOG_RPSS, "%s: RPSS Divider Write: %08x & %08x\n", machine().describe_context(), data, mem_mask);
		update_count();
		m_rpss_divider = data;
		break;
	case 0x0030/4:
		LOGMASKED(LOG_WRITES, "%s: R4000 EEPROM Write: CS:%d, SCK:%d, SO:%d\n", machine().describe_context(),
			BIT(data, 1), BIT(data, 2), BIT(data, 3));
		m_eeprom_ctrl = data;
		m_eeprom->di_write(BIT(data, 3));
		m_eeprom->cs_write(BIT(data, 1));
		m_eeprom->clk_write(BIT(data, 2));
		break;
	case 0x0040/4:
		LOGMASKED(LOG_WRITES, "%s: Refresh Count Preload Write: %08x & %08x\n", machine().describe_context(), data, mem_mask);
		m_refcnt_preload = data;
		break;
	case 0x0080/4:
		LOGMASKED(LOG_WRITES, "%s: GIO64 Arbitration Param Write: %08x & %08x\n", machine().describe_context(), data, mem_mask);
		m_gio64_arb_param = data;
		break;
	case 0x0088/4:
		LOGMASKED(LOG_WRITES, "%s: Arbiter CPU Time Write: %08x & %08x\n", machine().describe_context(), data, mem_mask);
		m_arb_cpu_time = data;
		break;
	case 0x0098/4:
		LOGMASKED(LOG_WRITES, "%s: Arbiter Long Burst Time Write: %08x & %08x\n", machine().describe_context(), data, mem_mask);
		m_arb_burst_time = data;
		break;
	case 0x00c0/4:
	case 0x00c8/4:
	{
		static const char* const s_mem_size[32] = {
				"256Kx36", "512Kx36, 2 subbanks", "Invalid", "1Mx36", "Invalid", "Invalid", "Invalid", "2Mx36, 2 subbanks",
				"Invalid", "Invalid", "Invalid", "Invalid", "Invalid", "Invalid", "Invalid", "4Mx36",
				"Invalid", "Invalid", "Invalid", "Invalid", "Invalid", "Invalid", "Invalid", "Invalid",
				"Invalid", "Invalid", "Invalid", "Invalid", "Invalid", "Invalid", "Invalid", "8Mx36, 2 subbanks" };
		const uint32_t index = (offset >> 1) & 1;
		LOGMASKED(LOG_MEMCFG, "%s: Memory Configuration Register %d Write: %08x & %08x\n", machine().describe_context(), index, data, mem_mask);
		LOGMASKED(LOG_MEMCFG_EXT, "%s:     Bank %d, Base Address: %02x\n", machine().describe_context(), index, (data >> 16) & 0xff);
		LOGMASKED(LOG_MEMCFG_EXT, "%s:     Bank %d, SIMM Size: %02x (%s)\n", machine().describe_context(), index, (data >> 24) & 0x1f, s_mem_size[(data >> 24) & 0x1f]);
		LOGMASKED(LOG_MEMCFG_EXT, "%s:     Bank %d, Valid: %d\n", machine().describe_context(), index, BIT(data, 29));
		LOGMASKED(LOG_MEMCFG_EXT, "%s:     Bank %d, # Subbanks: %d\n", machine().describe_context(), index, BIT(data, 30) + 1);
		LOGMASKED(LOG_MEMCFG_EXT, "%s:     Bank %d, Base Address: %02x\n", machine().describe_context(), index+1, data & 0xff);
		LOGMASKED(LOG_MEMCFG_EXT, "%s:     Bank %d, SIMM Size: %02x (%s)\n", machine().describe_context(), index+1, (data >> 8) & 0x1f, s_mem_size[(data >> 8) & 0x1f]);
		LOGMASKED(LOG_MEMCFG_EXT, "%s:     Bank %d, Valid: %d\n", machine().describe_context(), index+1, BIT(data, 13));
		LOGMASKED(LOG_MEMCFG_EXT, "%s:     Bank %d, # Subbanks: %d\n", machine().describe_context(), index+1, BIT(data, 14) + 1);
		memcfg_w(index, data);
		break;
	}
	case 0x00d0/4:
		LOGMASKED(LOG_WRITES, "%s: CPU Memory Access Config Params Write: %08x & %08x\n", machine().describe_context(), data, mem_mask);
		m_cpu_mem_access_config = data;
		break;
	case 0x00d8/4:
		LOGMASKED(LOG_WRITES, "%s: GIO Memory Access Config Params Write: %08x & %08x\n", machine().describe_context(), data, mem_mask);
		m_gio_mem_access_config = data;
		break;
	case 0x00e8/4:
		LOGMASKED(LOG_WRITES, "%s: CPU Error Status Clear\n", machine().describe_context());
		m_maincpu->set_input_line(4, CLEAR_LINE);
		m_cpu_error_status = 0;
		break;
	case 0x00f8/4:
		LOGMASKED(LOG_WRITES, "%s: GIO Error Status Clear\n", machine().describe_context());
		m_maincpu->set_input_line(4, CLEAR_LINE);
		m_gio_error_status = 0;
		break;
	case 0x0100/4:
		LOGMASKED(LOG_WRITES, "%s: System Semaphore Write: %08x & %08x\n", machine().describe_context(), data, mem_mask);
		m_sys_semaphore = data;
		break;
	case 0x0108/4:
		LOGMASKED(LOG_WRITES, "%s: GIO Lock Write: %08x & %08x\n", machine().describe_context(), data, mem_mask);
		m_gio_lock = data;
		break;
	case 0x0110/4:
		LOGMASKED(LOG_WRITES, "%s: EISA Lock Write: %08x & %08x\n", machine().describe_context(), data, mem_mask);
		m_eisa_lock = data;
		break;
	case 0x0150/4:
		LOGMASKED(LOG_WRITES | LOG_DMA, "%s: GIO64 Translation Address Mask Write: %08x & %08x\n", machine().describe_context(), data, mem_mask);
		m_gio64_translate_mask = data;
		break;
	case 0x0158/4:
		LOGMASKED(LOG_WRITES | LOG_DMA, "%s: GIO64 Translation Address Substitution Bits Write: %08x & %08x\n", machine().describe_context(), data, mem_mask);
		m_gio64_substitute_bits = data;
		break;
	case 0x0160/4:
		LOGMASKED(LOG_WRITES | LOG_DMA, "%s: DMA Interrupt Cause Write: %08x & %08x\n", machine().describe_context(), data, mem_mask);
		m_dma_int_cause = data;
		if (m_dma_int_cause == 0)
			m_int_dma_done_cb(CLEAR_LINE);
		break;
	case 0x0168/4:
		LOGMASKED(LOG_WRITES | LOG_DMA, "%s: DMA Control Write: %08x & %08x\n", machine().describe_context(), data, mem_mask);
		m_dma_control = data;
		break;
	case 0x0180/4:
		LOGMASKED(LOG_WRITES | LOG_DMA, "%s: DMA TLB Entry 0 High Write: %08x & %08x\n", machine().describe_context(), data, mem_mask);
		m_dma_tlb_entry_hi[0] = data;
		break;
	case 0x0188/4:
		LOGMASKED(LOG_WRITES | LOG_DMA, "%s: DMA TLB Entry 0 Low Write: %08x & %08x\n", machine().describe_context(), data, mem_mask);
		m_dma_tlb_entry_lo[0] = data;
		break;
	case 0x0190/4:
		LOGMASKED(LOG_WRITES | LOG_DMA, "%s: DMA TLB Entry 1 High Write: %08x & %08x\n", machine().describe_context(), data, mem_mask);
		m_dma_tlb_entry_hi[1] = data;
		break;
	case 0x0198/4:
		LOGMASKED(LOG_WRITES | LOG_DMA, "%s: DMA TLB Entry 1 Low Write: %08x & %08x\n", machine().describe_context(), data, mem_mask);
		m_dma_tlb_entry_lo[1] = data;
		break;
	case 0x01a0/4:
		LOGMASKED(LOG_WRITES | LOG_DMA, "%s: DMA TLB Entry 2 High Write: %08x & %08x\n", machine().describe_context(), data, mem_mask);
		m_dma_tlb_entry_hi[2] = data;
		break;
	case 0x01a8/4:
		LOGMASKED(LOG_WRITES | LOG_DMA, "%s: DMA TLB Entry 2 Low Write: %08x & %08x\n", machine().describe_context(), data, mem_mask);
		m_dma_tlb_entry_lo[2] = data;
		break;
	case 0x01b0/4:
		LOGMASKED(LOG_WRITES | LOG_DMA, "%s: DMA TLB Entry 3 High Write: %08x & %08x\n", machine().describe_context(), data, mem_mask);
		m_dma_tlb_entry_hi[3] = data;
		break;
	case 0x01b8/4:
		LOGMASKED(LOG_WRITES | LOG_DMA, "%s: DMA TLB Entry 3 Low Write: %08x & %08x\n", machine().describe_context(), data, mem_mask);
		m_dma_tlb_entry_lo[3] = data;
		break;
	case 0x2000/4:
		LOGMASKED(LOG_WRITES | LOG_DMA, "%s: DMA Memory Address Write: %08x & %08x\n", machine().describe_context(), data, mem_mask);
		m_dma_mem_addr = data;
		break;
	case 0x2008/4:
		LOGMASKED(LOG_WRITES | LOG_DMA, "%s: DMA Memory Address + Default Params Write: %08x & %08x\n", machine().describe_context(), data, mem_mask);
		m_dma_mem_addr = data;
		break;
	case 0x2010/4:
		LOGMASKED(LOG_WRITES | LOG_DMA, "%s: DMA Line Count and Width Write: %08x & %08x\n", machine().describe_context(), data, mem_mask);
		m_dma_count &= 0xffff0000;
		m_dma_count |= data & 0x0000ffff;
		m_dma_size = data;
		break;
	case 0x2018/4:
		LOGMASKED(LOG_WRITES | LOG_DMA, "%s: DMA Line Zoom and Stride Write: %08x & %08x\n", machine().describe_context(), data, mem_mask);
		m_dma_count &= 0x0000ffff;
		m_dma_count |= data & 0x03ff0000;
		m_dma_stride = data;
		break;
	case 0x2020/4:
		LOGMASKED(LOG_WRITES | LOG_DMA, "%s: DMA GIO64 Address Write: %08x & %08x\n", machine().describe_context(), data, mem_mask);
		m_dma_gio64_addr = data;
		break;
	case 0x2028/4:
	{
		LOGMASKED(LOG_WRITES | LOG_DMA, "%s: DMA GIO64 Address Write + Start DMA: %08x & %08x\n", machine().describe_context(), data, mem_mask);
		m_dma_gio64_addr = data;
		m_dma_run |= 0x40;
		m_dma_timer->adjust(attotime::from_ticks(4, 33333333), 0, attotime::from_hz(33333333));
		break;
	}
	case 0x2030/4:
		LOGMASKED(LOG_WRITES | LOG_DMA, "%s: DMA Mode Write: %08x & %08x\n", machine().describe_context(), data, mem_mask);
		m_dma_mode = data;
		break;
	case 0x2038/4:
		LOGMASKED(LOG_WRITES | LOG_DMA, "%s: DMA Zoom Count + Byte Count Write: %08x & %08x\n", machine().describe_context(), data, mem_mask);
		m_dma_count = data;
		break;
	case 0x2040/4:
		LOGMASKED(LOG_WRITES | LOG_DMA, "%s: DMA Start Write: %08x & %08x\n", machine().describe_context(), data, mem_mask);
		if (data & 1)
		{
			m_dma_run |= 0x40;
			m_dma_timer->adjust(attotime::from_hz(33333333), 0, attotime::from_hz(33333333));
		}
		break;
	case 0x2070/4:
		LOGMASKED(LOG_WRITES | LOG_DMA, "%s: DMA GIO64 Address Write + Default Params Write + Start DMA: %08x & %08x\n", machine().describe_context(), data, mem_mask);
		m_dma_gio64_addr = data;
		m_dma_size = 0x0001000c;
		m_dma_stride = 0x00010000;
		m_dma_count = 0x0001000c;
		m_dma_mode = 0x00000028;
		m_dma_run |= 0x40;
		m_dma_timer->adjust(attotime::from_hz(33333333), 0, attotime::from_hz(33333333));
		break;
	case 0x10000/4:
	case 0x11000/4:
	case 0x12000/4:
	case 0x13000/4:
	case 0x14000/4:
	case 0x15000/4:
	case 0x16000/4:
	case 0x17000/4:
	case 0x18000/4:
	case 0x19000/4:
	case 0x1a000/4:
	case 0x1b000/4:
	case 0x1c000/4:
	case 0x1d000/4:
	case 0x1e000/4:
	case 0x1f000/4:
	{
		const uint32_t index = (offset - 0x10000/4) >> 10;
		LOGMASKED(LOG_WRITES, "%s: Semaphore %d Write: %08x & %08x\n", machine().describe_context(), index, data, mem_mask);
		m_semaphore[index] = data & 1;
		break;
	}
	default:
		LOGMASKED(LOG_WRITES | LOG_UNKNOWN, "%s: Unmapped MC write: %08x: %08x & %08x\n", machine().describe_context(), 0x1fa00000 + offset*4, data, mem_mask);
		break;
	}
}

/*
 * When the configured memory size for a bank exceeds the physical memory
 * installed in the bank, the physical memory is mirrored in the configured
 * range. When dual ranks are configured, the configured space is divided in
 * two and each rank of the installed memory mirrored in the corresponding
 * half. When the configured and installed number of ranks do not match, either
 * half of the installed memory will be inaccessible, or half of the configured
 * range will not be mapped to anything.
 *
 * The lowest 512KiB of whatever is mapped into physical memory segment 0
 * (address 0x0800'0000) is also mapped at address 0.
 */
void sgi_mc_device::memcfg_w(offs_t offset, u32 data)
{
#ifdef MAME_SGI_RAM_FASTRAM
	// Permanent safety check, not gated behind VERBOSE. Skipped during machine_phase::RESET, where pc() reads 0
	// (outside PROM ROM) before the CPU has resumed real execution.
	if (machine().phase() != machine_phase::RESET)
	{
		offs_t const pc = m_maincpu->pc();
		offs_t const pc_phys = pc & 0x1fff'ffffU;
		if (pc_phys < 0x1fc0'0000U || pc_phys > 0x1fc7'ffffU)
		{
			logerror("%s: WARNING - memcfg%d written from outside PROM ROM (pc=0x%08x) - "
				"this violates the assumption the add_fastram() registration relies on.\n",
				machine().describe_context(), offset, pc);
		}
	}

	// This call proves PROM is (re-)running its own RAM autosizing right
	// now - see check_fastram_settle()'s own header comment for why the
	// real registration+flush happens there, not here.
	m_fastram_committed = false;
	if (m_fastram_cpu)
		m_fastram_settle_timer->adjust(attotime::from_msec(1), 0, attotime::from_msec(1));
#endif

	LOGMASKED(LOG_MEMCFG, "memcfg%d 0x%08x\n", offset, data);

	 // remove existing mapping
	for (unsigned bank = 0; bank < 2; bank++)
	{
		// if previous memory configuration was valid, unmap the whole configured range
		if (BIT(m_memcfg[offset], 29 - bank * 16))
		{
			u32 const conf_base = BIT(m_memcfg[offset], 16 - bank * 16, 8) << 22;
			u32 const conf_size = (BIT(m_memcfg[offset], 24 - bank * 16, 5) + 1) << 22;

			LOGMASKED(LOG_MEMCFG, "unmap bank %c 0x%08x-0x%08x\n",
				offset * 2 + bank + 'A', conf_base, conf_base + conf_size - 1);
			m_space->unmap_readwrite(conf_base, conf_base + conf_size - 1);

			if (conf_base == 0x0800'0000U)
				m_space->unmap_readwrite(0x0000'0000, 0x0007'ffff);
		}
	}

	m_memcfg[offset] = data;

	u16 const simms = m_simms->read();

	// install ram into memory map
	for (unsigned bank = 0; bank < 2; bank++)
	{
		// bank configuration valid?
		if (!BIT(m_memcfg[offset], 29 - bank * 16))
			continue;

		// simms installed in bank?
		if (!BIT(simms, (offset * 2 + bank) * 4, 3))
			continue;

		// configured base, rank and size/rank
		u32 const conf_base = BIT(m_memcfg[offset], 16 - bank * 16, 8) << 22;
		unsigned const conf_rank = BIT(m_memcfg[offset], 30 - bank * 16);
		u32 const conf_size = (BIT(m_memcfg[offset], 24 - bank * 16, 5) + 1) << (22 - conf_rank);

		// installed rank and size/rank
		unsigned const inst_rank = BIT(simms, (offset * 2 + bank) * 4 + 3);
		u32 const inst_size = 1U << (BIT(simms, (offset * 2 + bank) * 4, 3) + 21 - inst_rank);

		// resulting number of ranks and size/rank
		unsigned const ranks = std::min(conf_rank, inst_rank) + 1;
		u32 const size = std::min(conf_size, inst_size);

		for (unsigned rank = 0; rank < ranks; rank++)
		{
			LOGMASKED(LOG_MEMCFG, "remap bank %c rank %d from 0x%08x-0x%08x mirror 0x%08x size 0x%08x offset 0x%08x\n",
				offset * 2 + bank + 'A', rank, conf_base + conf_size * rank, conf_base + conf_size * rank + size - 1, (conf_size - 1) ^ (size - 1), size, size * rank);
			m_space->install_ram(conf_base + conf_size * rank, conf_base + conf_size * rank + size - 1, (conf_size - 1) ^ (size - 1), &m_ram[offset * 2 + bank][size * rank]);
		}

		if (conf_base == 0x0800'0000U)
			m_space->install_ram(0x0000'0000, 0x0007'ffff, &m_ram[offset * 2 + bank][0]);
	}
}

#ifdef MAME_SGI_RAM_FASTRAM
// Deliberately NOT called from memcfg_w() itself - doing it there
// directly hit two bugs (stale JIT code after the fastram change, and
// flushing synchronously from inside a device register write). This
// timer is the only thing that ever touches fastram, and only fires
// from a genuine scheduler callback, never nested inside guest code.
TIMER_CALLBACK_MEMBER(sgi_mc_device::check_fastram_settle)
{
	if (machine().phase() == machine_phase::RESET)
		return;

	offs_t const pc_phys = m_maincpu->pc() & 0x1fff'ffffU;
	if (pc_phys >= 0x1fc0'0000U && pc_phys <= 0x1fc7'ffffU)
		return; // still inside PROM ROM - not settled yet, check again next tick

	rebuild_fastram();
	m_fastram_committed = true;
	m_fastram_settle_timer->adjust(attotime::never);
}

// Registers add_fastram() for every region the install loop above has
// ALREADY mapped via install_ram(). Design points: a full rebuild across
// both memcfg offsets; each region bounded to its real backing bytes
// rather than any mirrored window; MIPS3_MAX_FASTRAM=3 silently
// degrading past its limit is not a correctness issue. The hang once
// seen shortly after PROM hands off to the kernel was the size==8
// fastram accessor bug described at the top of this file.
void sgi_mc_device::rebuild_fastram()
{
	mips3_device &cpu = *m_fastram_cpu;
	cpu.clear_fastram(0);

	u16 const simms = m_simms->read();

	for (unsigned cfg = 0; cfg < 2; cfg++)
	{
		for (unsigned bank = 0; bank < 2; bank++)
		{
			if (!BIT(m_memcfg[cfg], 29 - bank * 16))
				continue;
			if (!BIT(simms, (cfg * 2 + bank) * 4, 3))
				continue;

			u32 const conf_base = BIT(m_memcfg[cfg], 16 - bank * 16, 8) << 22;
			unsigned const conf_rank = BIT(m_memcfg[cfg], 30 - bank * 16);
			u32 const conf_size = (BIT(m_memcfg[cfg], 24 - bank * 16, 5) + 1) << (22 - conf_rank);

			unsigned const inst_rank = BIT(simms, (cfg * 2 + bank) * 4 + 3);
			u32 const inst_size = 1U << (BIT(simms, (cfg * 2 + bank) * 4, 3) + 21 - inst_rank);

			unsigned const ranks = std::min(conf_rank, inst_rank) + 1;
			u32 const size = std::min(conf_size, inst_size);

			for (unsigned rank = 0; rank < ranks; rank++)
			{
				LOGMASKED(LOG_MEMCFG, "fastram bank %c rank %d from 0x%08x-0x%08x\n",
					cfg * 2 + bank + 'A', rank, conf_base + conf_size * rank, conf_base + conf_size * rank + size - 1);
				cpu.add_fastram(conf_base + conf_size * rank, conf_base + conf_size * rank + size - 1, false, &m_ram[cfg * 2 + bank][size * rank]);
			}

			if (conf_base == 0x0800'0000U)
			{
				LOGMASKED(LOG_MEMCFG, "fastram bank %c alias 0x00000000-0x0007ffff\n", cfg * 2 + bank + 'A');
				cpu.add_fastram(0x0000'0000, 0x0007'ffff, false, &m_ram[cfg * 2 + bank][0]);
			}
		}
	}

	cpu.invalidate_fastram_cache();
}
#endif

static INPUT_PORTS_START(mc)
	PORT_START("VALID")
	PORT_CONFNAME(0x0f, 0x00, "Valid Banks")

	PORT_START("SIMMS")
	PORT_CONFNAME(0x000f, 0x0003, "RAM bank A") PORT_CONDITION("VALID", 0x01, EQUALS, 0x01)
	PORT_CONFSETTING(0x0000, "Empty")
	PORT_CONFSETTING(0x0001, "4x1M")
	PORT_CONFSETTING(0x000a, "4x2M")
	PORT_CONFSETTING(0x0003, "4x4M")
	PORT_CONFSETTING(0x000c, "4x8M")
	PORT_CONFSETTING(0x0005, "4x16M")
	PORT_CONFSETTING(0x000e, "4x32M")

	PORT_CONFNAME(0x00f0, 0x0000, "RAM bank B") PORT_CONDITION("VALID", 0x02, EQUALS, 0x02)
	PORT_CONFSETTING(0x0000, "Empty")
	PORT_CONFSETTING(0x0010, "4x1M")
	PORT_CONFSETTING(0x00a0, "4x2M")
	PORT_CONFSETTING(0x0030, "4x4M")
	PORT_CONFSETTING(0x00c0, "4x8M")
	PORT_CONFSETTING(0x0050, "4x16M")
	PORT_CONFSETTING(0x00e0, "4x32M")

	PORT_CONFNAME(0x0f00, 0x0000, "RAM bank C") PORT_CONDITION("VALID", 0x04, EQUALS, 0x04)
	PORT_CONFSETTING(0x0000, "Empty")
	PORT_CONFSETTING(0x0100, "4x1M")
	PORT_CONFSETTING(0x0a00, "4x2M")
	PORT_CONFSETTING(0x0300, "4x4M")
	PORT_CONFSETTING(0x0c00, "4x8M")
	PORT_CONFSETTING(0x0500, "4x16M")
	PORT_CONFSETTING(0x0e00, "4x32M")

	PORT_CONFNAME(0xf000, 0x0000, "RAM bank D") PORT_CONDITION("VALID", 0x08, EQUALS, 0x08)
	PORT_CONFSETTING(0x0000, "Empty")
	PORT_CONFSETTING(0x1000, "4x1M")
	PORT_CONFSETTING(0xa000, "4x2M")
	PORT_CONFSETTING(0x3000, "4x4M")
	PORT_CONFSETTING(0xc000, "4x8M")
	PORT_CONFSETTING(0x5000, "4x16M")
	PORT_CONFSETTING(0xe000, "4x32M")
INPUT_PORTS_END

ioport_constructor sgi_mc_device::device_input_ports() const
{
	return INPUT_PORTS_NAME(mc);
}
