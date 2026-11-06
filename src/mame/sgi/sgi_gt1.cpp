// license:BSD-3-Clause
// copyright-holders:blythe

/*
 * Silicon Graphics Personal IRIS turbo graphics option (GT1/GT2).
 *
 * Four TMS320C30 DSPs at 16.67MHz take graphics primitives from the GE5 in
 * round-robin order and feed drawing instructions to the RE2, which moves
 * from the GR1 to the GT1 board. The DSPs share an external memory, which
 * holds the downloaded program; each copies its time-critical code and its
 * variables into its own internal RAM at start-up. Commands pass state to
 * the next DSP through the shared memory (a line's last vertex and colour,
 * a saved context), some of it late in the command, so a DSP starts a
 * command only once the one before has drawn (or, drawing nothing, has
 * finished).
 *
 * GE5 side, RE registers 0-4 (the RE2 keeps 5 and up):
 *   0  write: control: bit 4 clear holds the DSPs in reset; with it set,
 *      bit n going from 0 to 1 releases DSP n (the start-up test releases
 *      them one at a time, and each numbers itself by the count it finds
 *      in memory); read: status, and the GE5's command words go to the
 *      next DSP from then on
 *   1  write: DSP memory address; read: status
 *   2  write: command word to the current DSP
 *   3  write: command word through the IEEE to TMS320C30 float converter
 *   4  DSP memory data, read or written at the address, which then
 *      increments
 *
 * DSP side:
 *   000000-007fff  shared memory
 *   008000         the DSP's command words (read; the DSP waits for one)
 *   804000-80403f  RE2 registers
 *   804040         RE2 turn: read before writing the RE2 for a command,
 *                  written after
 *   XF0            low when it takes a command, raised once it has taken in
 *                  its words (and while re-initializing)
 *   XF1            low while busy with a command
 *
 * The RE2 sees each command's writes together, in the order the GE5 sent
 * the commands, so primitives are drawn in order whichever DSP ran them;
 * the GE5's own RE2 accesses wait until those writes are done, and its
 * reads of the DSP memory until the DSPs have finished their commands. A
 * DSP reading RE2 registers (the line stipple position) gets them after
 * its own writes so far.
 *
 * TODO:
 *   - status register bits (read as the DSPs' XF0 and XF1 levels)
 *   - what the turn register does in hardware
 *   - how the hardware orders the DSPs: modelled strictly (a command
 *     waits for the one before to draw), which keeps polylines from
 *     overlapping, so vectors draw well below the real board's rate
 *   - DSP and bus timing
 */

#include "emu.h"
#include "sgi_gt1.h"

#define LOG_REG     (1U << 1)
#define LOG_QUEUE   (1U << 2)
#define LOG_RE      (1U << 3)
#define LOG_STALL   (1U << 4)

//#define VERBOSE (LOG_GENERAL|LOG_REG|LOG_QUEUE|LOG_RE|LOG_STALL)
#include "logmacro.h"

DEFINE_DEVICE_TYPE(SGI_GT1, sgi_gt1_device, "sgi_gt1", "SGI GT1 Turbo")

sgi_gt1_device::sgi_gt1_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock)
	: device_t(mconfig, SGI_GT1, tag, owner, clock)
	, m_dsp(*this, "dsp%u", 0U)
	, m_re_r(*this, 0)
	, m_re_w(*this)
	, m_re_flush(*this, 0)
	, m_enabled(false)
{
}

void sgi_gt1_device::device_add_mconfig(machine_config &config)
{
	TMS320C30(config, m_dsp[0], clock());
	TMS320C30(config, m_dsp[1], clock());
	TMS320C30(config, m_dsp[2], clock());
	TMS320C30(config, m_dsp[3], clock());

	m_dsp[0]->set_addrmap(AS_PROGRAM, &sgi_gt1_device::dsp_map<0>);
	m_dsp[1]->set_addrmap(AS_PROGRAM, &sgi_gt1_device::dsp_map<1>);
	m_dsp[2]->set_addrmap(AS_PROGRAM, &sgi_gt1_device::dsp_map<2>);
	m_dsp[3]->set_addrmap(AS_PROGRAM, &sgi_gt1_device::dsp_map<3>);

	m_dsp[0]->xf0().set(FUNC(sgi_gt1_device::xf0_w<0>));
	m_dsp[1]->xf0().set(FUNC(sgi_gt1_device::xf0_w<1>));
	m_dsp[2]->xf0().set(FUNC(sgi_gt1_device::xf0_w<2>));
	m_dsp[3]->xf0().set(FUNC(sgi_gt1_device::xf0_w<3>));
	m_dsp[0]->xf1().set(FUNC(sgi_gt1_device::xf1_w<0>));
	m_dsp[1]->xf1().set(FUNC(sgi_gt1_device::xf1_w<1>));
	m_dsp[2]->xf1().set(FUNC(sgi_gt1_device::xf1_w<2>));
	m_dsp[3]->xf1().set(FUNC(sgi_gt1_device::xf1_w<3>));
}

template <unsigned N> void sgi_gt1_device::dsp_map(address_map &map)
{
	map(0x00'0000, 0x00'7fff).lrw32(
		NAME([this](offs_t offset) { return m_ram[offset]; }),
		NAME([this](offs_t offset, u32 data, u32 mem_mask) { COMBINE_DATA(&m_ram[offset]); }));
	map(0x00'8000, 0x00'8000).r(FUNC(sgi_gt1_device::queue_r<N>));
	map(0x80'4000, 0x80'403f).rw(FUNC(sgi_gt1_device::re2_r<N>), FUNC(sgi_gt1_device::re2_w<N>));
	map(0x80'4040, 0x80'4040).rw(FUNC(sgi_gt1_device::turn_r<N>), FUNC(sgi_gt1_device::turn_w<N>));
}

void sgi_gt1_device::device_start()
{
	m_ram = std::make_unique<u32[]>(0x8000);

	save_pointer(NAME(m_ram), 0x8000);
	save_item(NAME(m_enabled));
	save_item(NAME(m_control));
	save_item(NAME(m_addr));

	m_control = 0;
	m_addr = 0;
	m_cur = 0;
	m_new_send = true;
	m_out_base = 0;
	m_last_send = -1;
	m_flushing = false;
	for (unsigned i = 0; i < DSPS; i++)
	{
		m_run[i] = false;
		m_started[i] = -1;
		m_opened[i] = false;
		m_open[i] = -1;
		m_stalled[i] = false;
		m_dispatch[i] = ~0U;
		m_xf0[i] = true;
		m_xf1[i] = true;
	}
}

void sgi_gt1_device::device_reset()
{
	m_re_rdy = true;
	m_re_drq = false;
	m_control = 0x1f;
	control_w(0);
}

void sgi_gt1_device::control_w(u32 data)
{
	u32 const old = m_control;
	m_control = data;

	/*
	 * Bit 4 clear holds every DSP in reset. With it set, a bit 0-3 going
	 * from 0 to 1 releases that DSP, which then runs until bit 4 clears:
	 * the start-up sequence releases them one at a time, and each takes
	 * the count of DSPs started before it, which it finds in memory, as its
	 * number.
	 */
	bool was[DSPS];
	for (unsigned i = 0; i < DSPS; i++)
	{
		was[i] = m_run[i];
		if (!BIT(data, 4))
			m_run[i] = false;
		else if (BIT(data, i) && !BIT(old, i))
			m_run[i] = true;
	}

	if (!BIT(data, 4))
	{
		// all held in reset: sends and pending RE2 writes are lost
		m_sending.clear();
		m_cur = 0;
		m_new_send = true;
		m_out.clear();
		m_out_base = 0;
		m_last_send = -1;
	}

	for (unsigned i = 0; i < DSPS; i++)
	{
		bool const run = m_run[i];

		if (run && !was[i])
		{
			// leaving reset, the DSP fetches the reset vector the host has
			// now put in memory
			LOG("dsp%u run\n", i);
			m_dsp[i]->reset();
			m_dsp[i]->set_input_line(INPUT_LINE_RESET, CLEAR_LINE);
		}
		else if (!run)
		{
			if (was[i])
				LOG("dsp%u stop at 0x%06x\n", i, m_dsp[i]->state_int(TMS320C3X_PC));

			m_queue[i].clear();
			for (s64 const send : { m_open[i], m_started[i] })
				if (send >= 0 && u64(send) >= m_out_base && u64(send) - m_out_base < m_out.size())
				{
					m_out[send - m_out_base].done = true;
					m_out[send - m_out_base].released = true;
				}
			m_started[i] = -1;
			m_opened[i] = false;
			m_open[i] = -1;
			m_stalled[i] = false;
			m_xf0[i] = true;
			m_xf1[i] = true;
			m_dsp[i]->resume(SUSPEND_REASON_HALT);
			m_dsp[i]->set_input_line(INPUT_LINE_RESET, ASSERT_LINE);
		}
	}
	flush();
}

u32 sgi_gt1_device::reg_r(offs_t offset)
{
	u32 data = 0;

	if (!machine().side_effects_disabled())
		commit();

	switch (offset)
	{
	case 0:
	case 1:
		// status: the DSPs' XF0 (bits 0-3) and XF1 (bits 4-7) levels
		for (unsigned i = 0; i < DSPS; i++)
			data |= (m_xf0[i] ? 1U << i : 0) | (m_xf1[i] ? 0x10U << i : 0);

		// reading the control register moves the sends on to the next DSP
		if (offset == 0 && !machine().side_effects_disabled())
		{
			m_cur = (m_cur + 1) % DSPS;
			m_new_send = true;
		}
		break;

	case 4:
		data = m_ram[m_addr & 0x7fff];
		if (!machine().side_effects_disabled())
			m_addr++;
		break;
	}

	LOGMASKED(LOG_REG, "reg_r %u 0x%08x (%s)\n", offset, data, machine().describe_context());

	return data;
}

void sgi_gt1_device::reg_w(offs_t offset, u32 data)
{
	LOGMASKED(LOG_REG, "reg_w %u 0x%08x (%s)\n", offset, data, machine().describe_context());

	if (offset != 2 && offset != 3)
		commit();

	switch (offset)
	{
	case 0:
		LOGMASKED(LOG_REG, "control 0x%x (%s)\n", data, machine().describe_context());
		control_w(data);
		break;

	case 1:
		m_addr = data;
		break;

	case 2:
	case 3:
		{
			s64 send = -1;
			if (m_new_send)
			{
				// a new send takes the next place in the RE2 output
				send = m_out_base + m_out.size();
				m_out.push_back(batch{ false, {}, false, m_last_send });
				m_last_send = send;
				m_new_send = false;
			}
			// held until the GE5 has sent the whole command
			m_sending.emplace_back(offset == 3 ? ieee_to_tms(data) : data, send);
			LOGMASKED(LOG_QUEUE, "send to dsp%u 0x%08x%s\n", m_cur, data, send >= 0 ? " (new)" : "");
		}
		break;

	case 4:
		m_ram[m_addr & 0x7fff] = data;
		m_addr++;
		break;
	}
}

/*
 * IEEE single precision to the TMS320C30's short floating point format:
 * an 8 bit two's complement exponent, then a sign and a 23 bit fraction,
 * the value being (-2 * sign + 1.fraction) * 2^exponent; zero has exponent
 * -128.
 */
u32 sgi_gt1_device::ieee_to_tms(u32 data)
{
	u32 const sign = BIT(data, 31);
	int exp = BIT(data, 23, 8);
	u32 frac = data & 0x7fffffU;

	if (exp == 0)
		return 0x8000'0000U;

	exp -= 127;
	if (sign)
	{
		if (frac)
			frac = (0x80'0000U - frac) & 0x7fffffU;
		else
			exp--;
	}

	if (exp > 127)
		return sign ? 0x7f80'0000U : 0x7f7f'ffffU;
	if (exp < -127)
		return 0x8000'0000U;

	return (u32(exp & 0xff) << 24) | (sign << 23) | frac;
}

template <unsigned N> u32 sgi_gt1_device::queue_r()
{
	if (machine().side_effects_disabled())
		return m_queue[N].empty() ? 0 : m_queue[N].front().first;

	if (m_queue[N].empty())
	{
		// waiting where it reads its commands: the last one is finished,
		// and if it never took the turn it wrote nothing to the RE2
		if (m_dsp[N]->state_int(TMS320C3X_PC) - 1 == m_dispatch[N] && m_started[N] >= 0)
		{
			finish(N);
			flush();
		}
		stall(N);
		return 0;
	}

	auto const [data, send] = m_queue[N].front();

	if (send >= 0)
	{
		// back where it reads a command's first word: the last one is
		// finished
		if (m_dsp[N]->state_int(TMS320C3X_PC) - 1 == m_dispatch[N])
			release(m_started[N]);

		// a new command waits until the DSP with the one before it has
		// released it, where it reads a command's first word (some other
		// reads sit in branch delay slots, which can't be run again)
		s64 const prev = m_out[send - m_out_base].prev;
		if (prev >= 0 && u64(prev) >= m_out_base && !m_out[prev - m_out_base].released
				&& m_dsp[N]->state_int(TMS320C3X_PC) - 1 == m_dispatch[N])
		{
			stall(N);
			return 0;
		}
	}

	m_queue[N].pop_front();

	if (send >= 0)
	{
		// a new command: the last one is finished
		if (m_started[N] >= 0)
		{
			finish(N);
			flush();
		}
		m_started[N] = send;
		m_opened[N] = false;
		m_dispatch[N] = m_dsp[N]->state_int(TMS320C3X_PC) - 1;
	}

	LOGMASKED(LOG_QUEUE, "dsp%u queue_r 0x%08x\n", N, data);

	return data;
}

/*
 * A DSP reading its command words before the GE5 has sent them waits: the
 * instruction is run again when it continues, which suits the reads the
 * program waits in (a single read into a register).
 */
void sgi_gt1_device::stall(unsigned n)
{
	LOGMASKED(LOG_STALL, "dsp%u stall at 0x%06x\n", n, m_dsp[n]->state_int(TMS320C3X_PC) - 1);

	m_stalled[n] = true;
	m_dsp[n]->set_state_int(TMS320C3X_PC, m_dsp[n]->state_int(TMS320C3X_PC) - 1);
	m_dsp[n]->suspend(SUSPEND_REASON_HALT, true);
}

/*
 * A DSP releases a send (the next send may start) once its last command
 * has drawn (written the turn register) or finished: commands pass state to
 * the next through the shared memory (a line's last vertex and colour, a
 * context), some of it late in the command.
 */
void sgi_gt1_device::release(s64 send)
{
	if (send < 0 || u64(send) < m_out_base || u64(send) - m_out_base >= m_out.size() || m_out[send - m_out_base].released)
		return;

	m_out[send - m_out_base].released = true;

	// DSPs waiting to start the next command check again
	for (unsigned i = 0; i < DSPS; i++)
	{
		if (m_stalled[i] && !m_queue[i].empty())
		{
			m_stalled[i] = false;
			m_dsp[i]->resume(SUSPEND_REASON_HALT);
		}
	}
}

template <unsigned N> void sgi_gt1_device::xf0_w(u8 state)
{
	m_xf0[N] = state;
}

template <unsigned N> void sgi_gt1_device::xf1_w(u8 state)
{
	m_xf1[N] = state;
}

/*
 * A DSP reads RE2 registers (the line stipple position) while it holds the
 * turn: the RE2 first gets the writes so far and finishes the instruction.
 */
template <unsigned N> u32 sgi_gt1_device::re2_r(offs_t offset)
{
	if (!machine().side_effects_disabled() && m_open[N] >= 0 && turn_ready(N))
	{
		drain(m_open[N]);
		m_re_flush();
	}

	return m_re_r(offset);
}

// the DSP has finished its send: its place in the RE2 output is complete
void sgi_gt1_device::finish(unsigned n)
{
	release(m_started[n]);
	// (its place may already be complete and written out)
	if (u64(m_started[n]) >= m_out_base)
		m_out[m_started[n] - m_out_base].done = true;
	if (m_open[n] == m_started[n])
		m_open[n] = -1;
	m_started[n] = -1;
}

// the RE2 output before the DSP's own is complete
bool sgi_gt1_device::turn_ready(unsigned n) const
{
	for (u64 s = m_out_base; s < u64(m_open[n]); s++)
		if (!m_out[s - m_out_base].done)
			return false;

	return true;
}

// write the RE2 output up to and including place n, letting the RE2 finish
// instructions first
void sgi_gt1_device::drain(s64 n)
{
	bool const flushing = m_flushing;
	m_flushing = true;

	while (!m_out.empty() && s64(m_out_base) <= n)
	{
		auto &writes = m_out.front().writes;

		while (!writes.empty())
		{
			auto const [reg, data] = writes.front();

			if (((reg == 0x20 && !m_re_rdy && !m_re_drq) || (reg != 0x20 && !m_re_rdy)) && !m_re_flush())
			{
				m_flushing = flushing;
				return;
			}

			writes.erase(writes.begin());
			m_re_w(reg, data);
		}

		// the DSP's own place stays, for its further writes
		if (s64(m_out_base) == n)
			break;

		m_out.pop_front();
		m_out_base++;
	}

	m_flushing = flushing;
}

template <unsigned N> void sgi_gt1_device::re2_w(offs_t offset, u32 data)
{
	LOGMASKED(LOG_RE, "dsp%u re2_w 0x%02x 0x%08x\n", N, offset, data);

	if (m_open[N] >= 0)
		m_out[m_open[N] - m_out_base].writes.emplace_back(offset, data);
	else
	{
		LOGMASKED(LOG_RE, "dsp%u re2_w outside turn\n", N);
		// outside the turn: in order after everything before it
		m_out.push_back(batch{ true, { { u8(offset), data } } });
		flush();
	}
}

template <unsigned N> u32 sgi_gt1_device::turn_r()
{
	LOGMASKED(LOG_RE, "dsp%u turn_r open %d started %d opened %d\n", N, int(m_open[N]), int(m_started[N]), m_opened[N]);
	if (!machine().side_effects_disabled() && m_open[N] < 0)
	{
		if (m_started[N] >= 0)
		{
			// the send's place, again for each turn its commands take
			m_open[N] = m_started[N];
			m_opened[N] = true;
		}
		else
		{
			// a turn without a command: the next place
			m_open[N] = m_out_base + m_out.size();
			m_out.push_back(batch{ false, {} });
		}
	}

	return 0;
}

template <unsigned N> void sgi_gt1_device::turn_w(u32 data)
{
	LOGMASKED(LOG_RE, "dsp%u turn_w open %d\n", N, int(m_open[N]));
	if (m_open[N] >= 0)
	{
		// the next send may start once this one has drawn (only after the
		// send's last command: one send can hold several)
		bool const last = m_queue[N].empty() || m_queue[N].front().second >= 0;
		if (last)
			release(m_open[N]);

		// the send's place stays open for later turns of its commands
		if (last || m_open[N] != m_started[N])
		{
			m_out[m_open[N] - m_out_base].done = true;
			flush();
		}
		m_open[N] = -1;
	}
}

/*
 * The DSPs and the GE5 share the DSPs' memory bus: a GE5 access waits while
 * a DSP is busy with a command (not waiting for the next one), so a result
 * the GE5 reads is complete.
 */
bool sgi_gt1_device::busy()
{
	commit();

	for (unsigned i = 0; i < DSPS; i++)
	{
		if (m_run[i] && (!m_stalled[i] || !m_queue[i].empty()))
			return true;
	}

	return false;
}

/*
 * A DSP takes a new command only once it is ready for it, so the GE5 can
 * get no more than INPUT_DEPTH commands ahead of each DSP: its next command
 * waits, and the FIFO in front of it fills, as on the board. Without this
 * the GE5 would run seconds ahead of the drawing (finish() reports only the
 * GE5's progress).
 */
bool sgi_gt1_device::input_full()
{
	if (!m_new_send || !m_sending.empty())
		return false;

	unsigned commands = 0;
	for (auto const &w : m_queue[m_cur])
		if (w.second >= 0)
			commands++;

	return commands >= INPUT_DEPTH;
}

/*
 * The GE5 and the DSPs hand work to each other many times per primitive
 * (a command to a DSP, the RE2 turn on to the next, the GE5 waiting for
 * room or for the DSPs' RE2 writes). Each hand-off reaches a device only
 * when the scheduler next runs it, so with the usual long time slices the
 * pipeline falls far behind the CPU, and a GL call that reads GE5 memory
 * soon after a finish (gl_getmatrix) can see state from commands still
 * queued. While the board is busy the slices are kept short.
 */
void sgi_gt1_device::interleave()
{
	machine().scheduler().add_quantum(attotime::from_usec(10), attotime::from_usec(200));
}

/*
 * The GE5 sends a command's words one after another and then does
 * something else (moves on to the next DSP, or accesses the board or the
 * RE2): the DSP gets the command then, so it never waits for a word in the
 * middle of one (some of those reads sit in branch delay slots, which can't
 * be run again).
 */
void sgi_gt1_device::commit()
{
	if (m_sending.empty())
		return;

	interleave();

	for (auto const &w : m_sending)
		m_queue[m_cur].push_back(w);
	m_sending.clear();

	if (m_stalled[m_cur])
	{
		m_stalled[m_cur] = false;
		m_dsp[m_cur]->resume(SUSPEND_REASON_HALT);
	}
}

void sgi_gt1_device::ge_re_w(offs_t offset, u32 data)
{
	commit();

	if (m_out.empty())
		m_re_w(offset, data);
	else
	{
		m_out.push_back(batch{ true, { { u8(offset), data } } });
		flush();
	}
}

void sgi_gt1_device::re_rdy_w(int state)
{
	m_re_rdy = state;
	if (state)
		flush();
}

/*
 * Write completed batches to the RE2 in order, waiting as the GE5 would for
 * the RE2 to be ready for its unbuffered registers.
 */
void sgi_gt1_device::flush()
{
	// writing the RE2 can change its ready line, which flushes again
	if (m_flushing)
		return;
	m_flushing = true;

	while (!m_out.empty() && m_out.front().done)
	{
		auto &writes = m_out.front().writes;

		while (!writes.empty())
		{
			auto const [reg, data] = writes.front();

			// the DSPs write span after span: each waits for the RE2 to be
			// ready, so an instruction isn't overwritten before it runs
			if ((reg == 0x20 && !m_re_rdy && !m_re_drq) || (reg != 0x20 && !m_re_rdy))
			{
				m_flushing = false;
				return;
			}

			writes.erase(writes.begin());
			m_re_w(reg, data);
		}

		m_out.pop_front();
		m_out_base++;
	}

	m_flushing = false;
}
