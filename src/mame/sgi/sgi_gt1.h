// license:BSD-3-Clause
// copyright-holders:blythe

#ifndef MAME_SGI_SGI_GT1_H
#define MAME_SGI_SGI_GT1_H

#pragma once

#include "cpu/tms320c3x/tms320c3x.h"

#include <deque>
#include <vector>

/*
 * The Personal IRIS turbo graphics option: four TMS320C30 DSPs between the
 * GE5 and the RE2. The GE5 reaches the board through RE registers 0-4 and
 * the RE2 through the rest; the DSPs take commands from the GE5 in turn and
 * write RE2 registers.
 */
class sgi_gt1_device : public device_t
{
public:
	sgi_gt1_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock = 33'333'333);

	static constexpr unsigned DSPS = 4;

	// commands a DSP's input holds besides the one it is running (the
	// board's real buffering is not known; there are no FIFO chips on the
	// card, so it is taken to be small)
	static constexpr unsigned INPUT_DEPTH = 1;

	// the RE2's register interface and ready lines
	auto re_r() { return m_re_r.bind(); }
	auto re_w() { return m_re_w.bind(); }
	auto re_flush() { return m_re_flush.bind(); }
	void re_rdy_w(int state);
	void re_drq_w(int state) { m_re_drq = state; }

	// GE5 side: RE registers 0-4 when the board is installed
	void enable(bool state) { m_enabled = state; }
	bool enabled() const { return m_enabled; }
	u32 reg_r(offs_t offset);
	void reg_w(offs_t offset, u32 data);

	// the DSPs are working on commands: the GE5's reads of their memory wait
	bool busy();

	// the current DSP's command input is full: the GE5's first word of a
	// new command waits
	bool input_full();

	// keep the GE5 and the DSPs closely interleaved for a while
	void interleave();

	// RE2 writes from the DSPs are pending: the GE5's own RE2 accesses wait
	bool re_busy() { commit(); return !m_out.empty(); }

	// GE5 writes to the RE2, in order with the DSPs' writes
	void ge_re_w(offs_t offset, u32 data);

protected:
	virtual void device_add_mconfig(machine_config &config) override ATTR_COLD;
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

	template <unsigned N> void dsp_map(address_map &map) ATTR_COLD;

	// one DSP's view of the board
	template <unsigned N> u32 queue_r();
	template <unsigned N> u32 re2_r(offs_t offset);
	template <unsigned N> void re2_w(offs_t offset, u32 data);
	template <unsigned N> u32 turn_r();
	template <unsigned N> void turn_w(u32 data);
	template <unsigned N> void xf0_w(u8 state);
	template <unsigned N> void xf1_w(u8 state);

	void control_w(u32 data);
	void commit();
	void release(s64 send);
	bool turn_ready(unsigned n) const;
	void finish(unsigned n);
	void drain(s64 n);
	void stall(unsigned n);
	void flush();
	static u32 ieee_to_tms(u32 data);

private:
	required_device_array<tms320c30_device, DSPS> m_dsp;

	devcb_read32 m_re_r;
	devcb_write32 m_re_w;
	devcb_read_line m_re_flush;

	std::unique_ptr<u32[]> m_ram;

	bool m_enabled;
	u32 m_control;
	bool m_run[DSPS];               // released from reset
	u32 m_addr;

	/*
	 * The GE5 sends to one DSP at a time and moves to the next by reading
	 * the status register. Each send reserves a place in the RE2 output,
	 * which the DSP fills with the RE2 writes it makes while it holds the
	 * turn register.
	 */
	std::deque<std::pair<u32, s64>> m_queue[DSPS]; // word, send number if it starts one
	s64 m_started[DSPS];            // the send the DSP is working on, -1 none
	bool m_opened[DSPS];            // it has taken the turn for it
	u32 m_dispatch[DSPS];           // where the DSP reads a command's first word
	unsigned m_cur;
	bool m_new_send;
	std::vector<std::pair<u32, s64>> m_sending; // the send in progress, to m_cur
	bool m_stalled[DSPS];

	struct batch
	{
		bool done;
		std::vector<std::pair<u8, u32>> writes;
		bool released = true;       // the next send may start
		s64 prev = -1;              // the send before this one
	};
	std::deque<batch> m_out;
	u64 m_out_base;                 // send number of m_out.front()
	s64 m_last_send;                // the latest send, -1 none
	s64 m_open[DSPS];               // send whose RE2 writes the DSP is making, -1 none

	bool m_flushing;
	bool m_re_rdy;
	bool m_re_drq;
	bool m_xf0[DSPS];
	bool m_xf1[DSPS];
};

DECLARE_DEVICE_TYPE(SGI_GT1, sgi_gt1_device)

#endif // MAME_SGI_SGI_GT1_H
