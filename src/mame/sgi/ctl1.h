// license:BSD-3-Clause
// copyright-holders:Patrick Mackinlay

#ifndef MAME_SGI_CTL1_H
#define MAME_SGI_CTL1_H

#pragma once

class sgi_ctl1_device
	: public device_t
{
public:
	sgi_ctl1_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock = 0);

	template <typename T> void set_bus(T &&tag, int spacenum) { m_bus.set_tag(std::forward<T>(tag), spacenum); }

	auto serdin() { return m_serdin.bind(); }
	auto serdout() { return m_serdout.bind(); }
	auto cpuberr() { return m_cpuberr.bind(); }

	// graphics dma: words to the graphics board, and its fifo full
	auto gdma_out() { return m_gdma_out_cb.bind(); }
	auto gdma_full() { return m_gdma_full_cb.bind(); }

	u8 clrerr_r(offs_t offset);
	u16 cpucfg_r() { return m_cpucfg; }
	u32 erradr_r() { m_cpuberr(0); return m_erradr; }
	u8 memcfg_r() { return m_memcfg.value_or(0); }
	u8 parerr_r() { return m_parerr; }
	u32 refadr_r();

	void clrerr_w(offs_t offset, u8 data);
	void cpucfg_w(u16 data);
	void memcfg_w(u8 data);
	void refadr_w(u32 data);

	// graphics dma registers and strobes
	u32 gdma_dabr_r() { return m_gdma_dabr; }
	void gdma_dabr_w(u32 data) { m_gdma_dabr = data; }
	u32 gdma_bufadr_r() { return m_gdma_addr; }
	void gdma_bufadr_w(u32 data) { m_gdma_addr = data; }
	u16 gdma_burst_r() { return m_gdma_burst; }
	void gdma_burst_w(u16 data) { m_gdma_burst = data; }
	u16 gdma_buflen_r() { return m_gdma_count; }
	void gdma_buflen_w(u16 data) { m_gdma_count = data; }
	void gdma_start_w(u8 data);
	void gdma_reset_w(int state);

	// graphics dma status: busy, finished, held in reset
	bool gdma_busy() const { return m_gdma_active; }
	bool gdma_done() const { return m_gdma_done; }
	bool gdma_in_reset() const { return m_gdma_reset; }

	// words from the graphics board
	int gdma_ready_r() { return m_gdma_active && m_gdma_tomem && m_gdma_count; }
	void gdma_w(u32 data);
	void gdma_drq_w(int state) { if (state) gdma_push(); }

protected:
	// device_t implementation
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;
	virtual ioport_constructor device_input_ports() const override ATTR_COLD;

private:
	void map_ram(u8 data);
	void parity_r(offs_t offset, u32 &data, u32 mem_mask);
	void parity_w(offs_t offset, u32 &data, u32 mem_mask);
	void gdma_next();
	void gdma_push();

	required_address_space m_bus;
	required_ioport m_simms;

	// i/o lines
	devcb_read_line m_serdin;
	devcb_write_line m_serdout;
	devcb_write_line m_cpuberr;
	devcb_write32 m_gdma_out_cb;
	devcb_read_line m_gdma_full_cb;

	// registers
	u16 m_cpucfg;
	std::optional<u8> m_memcfg;
	u32 m_erradr;
	u8 m_parerr;
	u32 m_refadr;

	// graphics dma
	u32 m_gdma_dabr;  // next descriptor
	u32 m_gdma_addr;  // buffer address
	u16 m_gdma_burst; // burst/delay
	u16 m_gdma_count; // bytes left in the buffer
	bool m_gdma_active;
	bool m_gdma_tomem; // graphics to memory
	bool m_gdma_last;
	bool m_gdma_done;
	bool m_gdma_reset;

	// other state
	struct calloc_deleter { void operator()(u8 *p) const noexcept { std::free(p); } };
	std::unique_ptr<u8[], calloc_deleter> m_ram[16];
	u16 m_memcfg_state; // memory configuration for save states (bit 8 set when configured)
	std::unique_ptr<u8[]> m_parity;
	memory_passthrough_handler m_parity_mph;
	u32 m_parity_bad;
	attotime m_refresh_timer;
};

DECLARE_DEVICE_TYPE(SGI_CTL1, sgi_ctl1_device)

#endif // MAME_SGI_CTL1_H
