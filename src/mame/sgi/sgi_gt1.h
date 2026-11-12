// license:BSD-3-Clause
// copyright-holders:blythe

#ifndef MAME_SGI_SGI_GT1_H
#define MAME_SGI_SGI_GT1_H

#pragma once

#include "cpu/tms320c3x/tms320c3x.h"

#include <deque>
#include <map>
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

	// one FIFO feeds all four DSPs; its depth is not known (the GE5's own
	// input FIFO on the GR1 is 512 words, and SGI's block diagram draws this
	// one with four parts, so 512 words of 32 bits plus tags is taken)
	static constexpr unsigned FIFO_WORDS = 512;

	// the RE2's register interface and ready lines
	auto re_r() { return m_re_r.bind(); }
	auto re_w() { return m_re_w.bind(); }
	auto re_flush() { return m_re_flush.bind(); }
	void re_rdy_w(int state);
	void re_drq_w(int state) { m_re_drq = state; }

	// the GE5's instruction count, and charging it time it waited
	std::function<u32()> m_ge_count;
	std::function<void(attotime)> m_ge_burn;

	// GE5 side: RE registers 0-4 when the board is installed
	void enable(bool state) { m_enabled = state; }
	bool enabled() const { return m_enabled; }
	u32 reg_r(offs_t offset);
	void reg_w(offs_t offset, u32 data);

	// the DSPs are working on commands: the GE5's reads of their memory wait
	bool busy();

	// the FIFO in front of the DSPs is full: the GE5's next word waits
	bool input_full();

	// when the GE5 would wait for the DSPs, run them on until cond() clears;
	// true if it still holds
	bool drive_while(std::function<bool()> const &cond);

	/*
	 * RE2 writes from the DSPs are pending, or may still come from commands
	 * sent before (a DSP with words to read, or working on a later command
	 * of a send whose last command finished, which has no place in the RE2
	 * output until it takes the turn): the GE5's own RE2 accesses wait.
	 */
	bool re_busy();

	// GE5 writes to the RE2, in order with the DSPs' writes
	void ge_re_w(offs_t offset, u32 data);

protected:
	virtual void device_add_mconfig(machine_config &config) override ATTR_COLD;
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;
	virtual void device_reset_after_children() override ATTR_COLD;

	template <unsigned N> void dsp_map(address_map &map) ATTR_COLD;

	// one DSP's view of the board
	template <unsigned N> u32 queue_r();
	template <unsigned N> u32 re2_r(offs_t offset);
	template <unsigned N> void re2_w(offs_t offset, u32 data);
	template <unsigned N> u32 turn_r();
	template <unsigned N> void turn_w(u32 data);
	template <unsigned N> void xf0_w(u8 state);
	template <unsigned N> void xf1_w(u8 state);
	template <unsigned N> u32 mem_r(offs_t offset);
	template <unsigned N> void mem_w(offs_t offset, u32 data, u32 mem_mask);

	void control_w(u32 data);
	void commit();
	void end_sending();
	void release(s64 send);
	bool preds_done(s64 send) const;
	bool turn_ready(unsigned n) const;
	void finish(unsigned n);
	void drain(s64 n);
	void stall(unsigned n);
	void flush();
	bool earlier_words(unsigned n) const;
	bool in_progress(unsigned n, s64 send) const { return send >= 0 && m_ge_sending && m_cur == n && m_last_send == send; }
	static u32 ieee_to_tms(u32 data);

	// shared memory values of sends with earlier sends still running
	s64 oldest_running() const;
	void fold_versions();

	// running the DSPs
	attotime ge_now();
	attotime vtime(unsigned n) const;
	attotime actor_time();
	bool runnable(unsigned n) const;
	void off_scheduler(unsigned n);
	void unblock(unsigned n, attotime when);
	void drive(attotime target);
	void sync_ge();
	void arm_tick();
	TIMER_CALLBACK_MEMBER(drive_tick);

private:
	// the DSPs run in steps of this length, so their shared memory accesses
	// keep their order in time; a timer runs them on while they have work;
	// while the GE5 sends they stay this far behind it
	// (STEP and TICK change only the host's work: drawing results and
	// rates are the same from 250 ns to 4 us and from 5 to 100 us)
	static constexpr attotime STEP = attotime::from_usec(4);
	static constexpr attotime TICK = attotime::from_usec(100);
	static constexpr attotime LAG = attotime::from_nsec(500);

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
	std::deque<attotime> m_qtime[DSPS]; // when the GE5 sent each queued word
	std::deque<u64> m_qseq[DSPS];       // each queued word's place in the GE5's output
	s64 m_started[DSPS];            // the send the DSP is working on, -1 none
	bool m_cont[DSPS];              // working on a later command of a finished send
	u32 m_dispatch[DSPS];           // where the DSP reads a command's first word
	unsigned m_cur;
	bool m_new_send;
	std::vector<std::pair<u32, s64>> m_sending; // the send in progress, to m_cur
	std::vector<attotime> m_sending_time;
	std::vector<u64> m_sending_seq;
	u64 m_word_seq;
	bool m_ge_sending;              // the GE5's last action was sending words
	bool m_stalled[DSPS];           // waiting for a command word
	bool m_turn_wait[DSPS];         // waiting for the RE2 turn

	struct batch
	{
		bool done;
		std::vector<std::pair<u8, u32>> writes;
		bool released = true;       // the next send may take the turn
	};
	std::deque<batch> m_out;
	u64 m_out_base;                 // send number of m_out.front()
	s64 m_last_send;                // the latest send, -1 none
	s64 m_open[DSPS];               // send whose RE2 writes the DSP is making, -1 none

	bool m_flushing;

	// a word's values written by sends that still have earlier sends
	// running, by send number
	std::map<offs_t, std::map<s64, u32>> m_ver;
	std::map<s64, std::vector<offs_t>> m_ver_by_send;

	// the GE5's own time: its instructions, or the scheduler's time if later
	attotime m_ge_clock;
	u32 m_ge_last;

	// the DSPs' own times, and the one running
	attotime m_v[DSPS];
	int m_running;
	bool m_driving;
	bool m_sched_off;
	emu_timer *m_drive_timer;
	bool m_tick_armed;

	bool m_re_rdy;
	bool m_re_drq;
	bool m_xf0[DSPS];
	bool m_xf1[DSPS];

	// save states: the queues, the RE2 output and the shared memory values
	// kept aside, packed into words
	static constexpr u32 STATE_WORDS = 1U << 18;
	std::unique_ptr<u32[]> m_state;
	u32 m_state_len;
	void pack_state();
	void unpack_state();
};

DECLARE_DEVICE_TYPE(SGI_GT1, sgi_gt1_device)

#endif // MAME_SGI_SGI_GT1_H
