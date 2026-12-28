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
 * a saved context).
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
 * Ordering: one FIFO feeds the DSPs, so a DSP takes a command's first word
 * only once the words sent before it have been taken, and each word reaches
 * a DSP no earlier than the GE5 sent it. Commands run in parallel; each
 * takes the RE2 turn only once every command sent before it has drawn (or
 * finished), and the RE2 sees each command's writes together, in send
 * order, so primitives are drawn in order whichever DSP ran them. The GE5's
 * own RE2 accesses wait until the DSPs' writes are done, and its reads of
 * the DSP memory until the DSPs have finished their commands. A DSP reading
 * RE2 registers (the line stipple position) gets them after its own writes
 * so far. A DSP reading the FIFO while it is empty waits; the board inserts
 * wait states, but here the read is run again later, which can't be done in
 * a branch delay slot, so while the GE5 sends a command the DSPs are kept
 * LAG behind it (it sends a command's words closer together than that).
 *
 * The board runs its DSPs itself, outside the scheduler, keeping each one's
 * own time: before every GE5 access it runs them up to the GE5's time, when
 * the GE5 would wait for them it runs them on until the wait ends, and
 * while they have work a timer runs them up to the current time. They run
 * round robin in short steps, so their accesses to the shared memory keep
 * their order in time. A DSP waiting for input or its turn doesn't run; it
 * continues from the time of what ends the wait.
 *
 * TODO:
 *   - status register bits (read as the DSPs' XF0 and XF1 levels)
 *   - what the turn register does in hardware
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
	map(0x00'0000, 0x00'7fff).rw(FUNC(sgi_gt1_device::mem_r<N>), FUNC(sgi_gt1_device::mem_w<N>));
	map(0x00'8000, 0x00'8000).r(FUNC(sgi_gt1_device::queue_r<N>));
	map(0x80'4000, 0x80'403f).rw(FUNC(sgi_gt1_device::re2_r<N>), FUNC(sgi_gt1_device::re2_w<N>));
	map(0x80'4040, 0x80'4040).rw(FUNC(sgi_gt1_device::turn_r<N>), FUNC(sgi_gt1_device::turn_w<N>));
}

void sgi_gt1_device::device_start()
{
	m_ram = std::make_unique<u32[]>(0x8000);

	m_state = std::make_unique<u32[]>(STATE_WORDS);
	m_state_len = 0;

	save_pointer(NAME(m_ram), 0x8000);
	save_item(NAME(m_enabled));
	save_item(NAME(m_control));
	save_item(NAME(m_addr));
	save_item(NAME(m_run));
	save_item(NAME(m_started));
	save_item(NAME(m_cont));
	save_item(NAME(m_dispatch));
	save_item(NAME(m_cur));
	save_item(NAME(m_new_send));
	save_item(NAME(m_word_seq));
	save_item(NAME(m_ge_sending));
	save_item(NAME(m_stalled));
	save_item(NAME(m_turn_wait));
	save_item(NAME(m_out_base));
	save_item(NAME(m_last_send));
	save_item(NAME(m_open));
	save_item(NAME(m_ge_clock));
	save_item(NAME(m_ge_last));
	save_item(NAME(m_v));
	save_item(NAME(m_sched_off));
	save_item(NAME(m_tick_armed));
	save_item(NAME(m_re_rdy));
	save_item(NAME(m_re_drq));
	save_item(NAME(m_xf0));
	save_item(NAME(m_xf1));
	save_pointer(NAME(m_state), STATE_WORDS);
	save_item(NAME(m_state_len));

	machine().save().register_presave(save_prepost_delegate(FUNC(sgi_gt1_device::pack_state), this));
	machine().save().register_postload(save_prepost_delegate(FUNC(sgi_gt1_device::unpack_state), this));

	m_control = 0;
	m_addr = 0;
	m_cur = 0;
	m_new_send = true;
	m_word_seq = 0;
	m_ge_sending = false;
	m_out_base = 0;
	m_last_send = -1;
	m_flushing = false;
	m_ge_last = 0;
	m_running = -1;
	m_driving = false;
	m_sched_off = false;
	m_tick_armed = false;
	m_drive_timer = timer_alloc(FUNC(sgi_gt1_device::drive_tick), this);
	for (unsigned i = 0; i < DSPS; i++)
	{
		m_turn_wait[i] = false;
		m_run[i] = false;
		m_started[i] = -1;
		m_cont[i] = false;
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

void sgi_gt1_device::device_reset_after_children()
{
	// the DSPs' own resets enabled them in the scheduler
	for (unsigned i = 0; i < DSPS; i++)
		off_scheduler(i);
}

/*
 * The GE5's own time: it runs one instruction per 100 ns, and may have run
 * them in a catch-up, inside another device's time slice; after waiting,
 * the scheduler's time is later.
 */
attotime sgi_gt1_device::ge_now()
{
	device_execute_interface *const ex = machine().scheduler().currently_executing();
	attotime const local = ex ? ex->local_time() : machine().time();
	u32 const count = m_ge_count ? m_ge_count() : 0;
	// (anchored to the scheduler's time when first used, and after a long
	// run the GE5's own time slices account for)
	u32 const ran_instr = count - m_ge_last;
	attotime const ran = (m_ge_clock.is_zero() || ran_instr > 10'000) ? local : m_ge_clock + attotime::from_nsec(100) * ran_instr;
	m_ge_clock = std::max(ran, local);
	m_ge_last = count;
	return m_ge_clock;
}

attotime sgi_gt1_device::vtime(unsigned n) const
{
	if (m_running == int(n))
		return m_v[n] + m_dsp[n]->cycles_to_attotime(std::max(0, m_dsp[n]->run_progress()));
	return m_v[n];
}

// the time of whatever acts now: a running DSP, or the GE5
attotime sgi_gt1_device::actor_time()
{
	return m_running >= 0 ? vtime(m_running) : ge_now();
}

bool sgi_gt1_device::runnable(unsigned n) const
{
	return m_run[n] && !m_stalled[n] && !m_turn_wait[n];
}

/*
 * Keep a DSP away from the scheduler (a device reset enables it again). One
 * found running there is stopped at once.
 */
void sgi_gt1_device::off_scheduler(unsigned n)
{
	if (!m_dsp[n]->suspended(SUSPEND_REASON_DISABLE))
		m_dsp[n]->suspend(SUSPEND_REASON_DISABLE, true);
}

// a waiting DSP may continue, from the time of what ends its wait
void sgi_gt1_device::unblock(unsigned n, attotime when)
{
	if (m_v[n] < when)
		m_v[n] = when;
	arm_tick();
}

// run the DSPs that can run up to the target time, round robin in steps
void sgi_gt1_device::drive(attotime target)
{
	if (m_driving || machine().side_effects_disabled())
		return;
	if (!m_sched_off)
	{
		m_sched_off = true;
		for (unsigned i = 0; i < DSPS; i++)
			off_scheduler(i);
	}

	m_driving = true;
	for (unsigned guard = 0; guard < 1'000'000; guard++)
	{
		attotime lowest = attotime::never;
		for (unsigned i = 0; i < DSPS; i++)
			if (runnable(i) && m_v[i] < target && m_v[i] < lowest)
				lowest = m_v[i];
		if (lowest == attotime::never)
			break;

		attotime const goal = std::min(target, lowest + STEP);
		for (unsigned i = 0; i < DSPS; i++)
		{
			if (!runnable(i) || m_v[i] >= goal)
				continue;
			u64 const cycles = m_dsp[i]->attotime_to_cycles(goal - m_v[i]);
			if (!cycles)
			{
				m_v[i] = goal;
				continue;
			}
			m_running = i;
			int const used = m_dsp[i]->run_cycles(int(std::min<u64>(cycles, 1 << 20)));
			m_running = -1;
			if (used > 0)
				m_v[i] += m_dsp[i]->cycles_to_attotime(used);
			else if (runnable(i))
				m_v[i] = goal;
		}
	}
	m_driving = false;
}

/*
 * The GE5 accesses the board: the DSPs first catch up with it, staying a
 * little behind while it is sending. It sends the words of one of a DSP's
 * commands closer together than that, so a DSP never reaches a read of a
 * word in the middle of a command before the word is there (some of those
 * reads sit in branch delay slots, where a DSP can't wait); it waits only
 * where it reads a command's first word. Its time is unaffected: a word
 * reaches it no earlier than the GE5 sent it.
 */
void sgi_gt1_device::sync_ge()
{
	if (m_running < 0 && !machine().side_effects_disabled())
	{
		attotime const t = ge_now();
		drive(m_ge_sending ? (t > LAG ? t - LAG : attotime::zero) : t);
	}
}

bool sgi_gt1_device::drive_while(std::function<bool()> const &cond)
{
	if (m_driving)
		return cond();

	attotime const start = ge_now();
	attotime t = start;
	for (unsigned k = 0; k < 20'000 && cond(); k++)
	{
		// on from the earliest DSP that can run (some may be ahead)
		attotime lowest = attotime::never;
		for (unsigned i = 0; i < DSPS; i++)
			if (runnable(i) && m_v[i] < lowest)
				lowest = m_v[i];
		if (lowest == attotime::never)
			return true;
		t = std::max(t, lowest) + STEP;
		drive(t);
	}
	if (cond())
		return true;

	// the GE5 waited until then
	if (m_ge_burn && t > start)
		m_ge_burn(t - start);
	return false;
}

void sgi_gt1_device::arm_tick()
{
	if (!m_tick_armed && m_drive_timer)
	{
		m_tick_armed = true;
		m_drive_timer->adjust(TICK);
	}
}

TIMER_CALLBACK_MEMBER(sgi_gt1_device::drive_tick)
{
	m_tick_armed = false;
	attotime const t = machine().time();
	drive(m_ge_sending ? (t > LAG ? t - LAG : attotime::zero) : t);
	bool more = m_ge_sending;
	for (unsigned i = 0; i < DSPS; i++)
		more = more || runnable(i);
	if (more)
		arm_tick();
}

/*
 * The oldest send not yet released, or the next send number if none: its
 * writes, and those of sends before it, are seen by every DSP.
 */
s64 sgi_gt1_device::oldest_running() const
{
	for (size_t k = 0; k < m_out.size(); k++)
		if (!m_out[k].released)
			return s64(m_out_base + k);

	return s64(m_out_base + m_out.size());
}

/*
 * A DSP reads the shared memory as the commands sent before its own, and
 * its own, left it: a value written by a later send whose predecessors are
 * still running is kept aside until they have finished.
 */
template <unsigned N> u32 sgi_gt1_device::mem_r(offs_t offset)
{
	s64 const send = m_started[N];
	if (send < 0 || machine().side_effects_disabled())
		return m_ram[offset];

	u32 value = m_ram[offset];
	auto const v = m_ver.find(offset);
	if (v != m_ver.end())
	{
		auto it = v->second.upper_bound(send);
		if (it != v->second.begin())
			value = (--it)->second;
	}

	return value;
}

template <unsigned N> void sgi_gt1_device::mem_w(offs_t offset, u32 data, u32 mem_mask)
{
	s64 const send = m_started[N];
	if (send < 0)
	{
		COMBINE_DATA(&m_ram[offset]);
		return;
	}

	// the old value as this send sees it
	u32 value = m_ram[offset];
	auto const v = m_ver.find(offset);
	if (v != m_ver.end())
	{
		auto it = v->second.upper_bound(send);
		if (it != v->second.begin())
			value = (--it)->second;
	}
	COMBINE_DATA(&value);

	if (send <= oldest_running() && (m_ver.find(offset) == m_ver.end()))
	{
		// no command before it is running: everyone sees it
		m_ram[offset] = value;
		return;
	}

	auto &w = m_ver[offset];
	if (w.find(send) == w.end())
		m_ver_by_send[send].push_back(offset);
	w[send] = value;
}

/*
 * Fold the values written by sends that no running send precedes into
 * the memory, oldest first.
 */
void sgi_gt1_device::fold_versions()
{
	s64 const oldest = oldest_running();
	while (!m_ver_by_send.empty() && m_ver_by_send.begin()->first <= oldest)
	{
		auto const it = m_ver_by_send.begin();
		for (offs_t const offset : it->second)
		{
			auto const v = m_ver.find(offset);
			if (v == m_ver.end())
				continue;
			auto const w = v->second.find(it->first);
			if (w != v->second.end())
			{
				m_ram[offset] = w->second;
				v->second.erase(w);
			}
			if (v->second.empty())
				m_ver.erase(v);
		}
		m_ver_by_send.erase(it);
	}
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
		m_sending_time.clear();
		m_sending_seq.clear();
		m_cur = 0;
		m_new_send = true;
		m_out.clear();
		m_out_base = 0;
		m_last_send = -1;
		m_ver.clear();
		m_ver_by_send.clear();
		for (unsigned i = 0; i < DSPS; i++)
			m_turn_wait[i] = false;
	}

	for (unsigned i = 0; i < DSPS; i++)
	{
		if (m_run[i] && !was[i])
		{
			// leaving reset, the DSP fetches the reset vector the host has
			// now put in memory
			LOG("dsp%u run\n", i);
			m_v[i] = actor_time();
			arm_tick();
			m_dsp[i]->reset();
			off_scheduler(i);
		}
		else if (!m_run[i])
		{
			if (was[i])
				LOG("dsp%u stop at 0x%06x\n", i, m_dsp[i]->state_int(TMS320C3X_PC));

			m_queue[i].clear();
			m_qtime[i].clear();
			m_qseq[i].clear();
			for (s64 const send : { m_open[i], m_started[i] })
				if (send >= 0 && u64(send) >= m_out_base && u64(send) - m_out_base < m_out.size())
				{
					m_out[send - m_out_base].done = true;
					m_out[send - m_out_base].released = true;
				}
			m_started[i] = -1;
			m_cont[i] = false;
			m_open[i] = -1;
			m_stalled[i] = false;
			m_xf0[i] = true;
			m_xf1[i] = true;
			off_scheduler(i);
		}
	}
	flush();
}

/*
 * The DSP waits for more of its send while the GE5 is still sending;
 * anything else the GE5 does ends that, and a DSP waiting at its dispatch
 * then finishes the send.
 */
void sgi_gt1_device::end_sending()
{
	if (!m_ge_sending)
		return;
	m_ge_sending = false;
	if (m_stalled[m_cur])
	{
		m_stalled[m_cur] = false;
		unblock(m_cur, actor_time());
	}
}

u32 sgi_gt1_device::reg_r(offs_t offset)
{
	sync_ge();
	if (!machine().side_effects_disabled())
		end_sending();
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
			commit();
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
	sync_ge();
	LOGMASKED(LOG_REG, "reg_w %u 0x%08x (%s)\n", offset, data, machine().describe_context());

	if (offset != 2 && offset != 3)
	{
		commit();
		end_sending();
	}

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
				m_out.push_back(batch{ false, {}, false });
				m_last_send = send;
				m_new_send = false;
			}
			// each word reaches the DSP as it's sent, no earlier than then
			m_sending.emplace_back(offset == 3 ? ieee_to_tms(data) : data, send);
			m_sending_time.push_back(ge_now());
			m_sending_seq.push_back(m_word_seq++);
			commit();
			m_ge_sending = true;
			arm_tick();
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
 * -128. The fraction is kept when the exponent is zero: the microcode sends
 * the fill pattern's 16 bit words through the converter as they are, and the
 * DSPs store them to the RE2's 16 bit pattern registers.
 */
u32 sgi_gt1_device::ieee_to_tms(u32 data)
{
	u32 const sign = BIT(data, 31);
	int exp = BIT(data, 23, 8);
	u32 frac = data & 0x7fffffU;

	if (exp == 0)
		return 0x8000'0000U | frac;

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

// another DSP still holds words sent before the next one of this DSP's
bool sgi_gt1_device::earlier_words(unsigned n) const
{
	if (m_qseq[n].empty())
		return false;
	u64 const mine = m_qseq[n].front();
	for (unsigned i = 0; i < DSPS; i++)
		if (i != n && !m_qseq[i].empty() && m_qseq[i].front() < mine)
			return true;
	return false;
}

template <unsigned N> u32 sgi_gt1_device::queue_r()
{
	// (a DSP found running in the scheduler is taken off it)
	if (m_running != int(N) && !machine().side_effects_disabled())
		off_scheduler(N);
	if (machine().side_effects_disabled())
		return m_queue[N].empty() ? 0 : m_queue[N].front().first;

	bool const at_dispatch = m_dsp[N]->state_int(TMS320C3X_PC) - 1 == m_dispatch[N];
	if (m_queue[N].empty())
	{
		// waiting where it reads its commands: the last one is finished,
		// and if it never took the turn it wrote nothing to the RE2
		if (at_dispatch && m_started[N] >= 0 && !in_progress(N, m_started[N]))
		{
			finish(N);
			flush();
		}
		if (at_dispatch)
			m_cont[N] = false;
		stall(N);
		return 0;
	}

	auto const [data, send] = m_queue[N].front();

	if (send >= 0)
	{
		// back where it reads a command's first word: the last one is
		// finished
		if (at_dispatch)
			release(m_started[N]);

		// one FIFO feeds the DSPs: a command's words come out only after
		// those of the commands sent before it (it waits here, where it
		// reads a command's first word)
		if (earlier_words(N) && at_dispatch)
		{
			// its last command is finished meanwhile
			if (m_started[N] >= 0)
			{
				finish(N);
				flush();
			}
			stall(N);
			return 0;
		}
	}

	m_queue[N].pop_front();
	attotime const word_time = m_qtime[N].empty() ? attotime::zero : m_qtime[N].front();
	if (!m_qtime[N].empty())
		m_qtime[N].pop_front();
	if (!m_qseq[N].empty())
		m_qseq[N].pop_front();

	// a DSP waiting for these words to go may take its command
	for (unsigned i = 0; i < DSPS; i++)
		if (i != N && m_stalled[i] && !m_queue[i].empty() && m_queue[i].front().second >= 0 && !earlier_words(i))
		{
			m_stalled[i] = false;
			unblock(i, actor_time());
		}

	// the word reaches the DSP no earlier than the GE5 sent it
	attotime const local = vtime(N);
	if (word_time > local)
	{
		u64 const cycles = m_dsp[N]->attotime_to_cycles(word_time - local);
		if (cycles)
			m_dsp[N]->consume(int(std::min<u64>(cycles, 1'000'000)));
	}

	if (send >= 0)
	{
		// a new command: the last one is finished
		m_cont[N] = false;
		if (m_started[N] >= 0)
		{
			finish(N);
			flush();
		}
		m_started[N] = send;
		m_dispatch[N] = m_dsp[N]->state_int(TMS320C3X_PC) - 1;
	}
	else if (at_dispatch && m_started[N] < 0)
	{
		/*
		 * Another command of a send whose last command has finished: it
		 * has no place in the RE2 output until it takes the turn, so the
		 * GE5's own RE2 accesses wait until it's done.
		 */
		m_cont[N] = true;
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
	if (m_running == int(n))
		m_dsp[n]->stop_run();
}

/*
 * A send is released (the next send may take the turn) once its last
 * command has drawn (written the turn register) or finished.
 */
void sgi_gt1_device::release(s64 send)
{
	if (send < 0 || u64(send) < m_out_base || u64(send) - m_out_base >= m_out.size() || m_out[send - m_out_base].released)
		return;

	m_out[send - m_out_base].released = true;

	fold_versions();
	for (unsigned i = 0; i < DSPS; i++)
	{
		if (m_turn_wait[i] && preds_done(m_open[i]))
		{
			m_turn_wait[i] = false;
			unblock(i, actor_time());
		}
	}

	// DSPs waiting to start the next command check again
	for (unsigned i = 0; i < DSPS; i++)
	{
		if (m_stalled[i] && !m_queue[i].empty())
		{
			m_stalled[i] = false;
			unblock(i, actor_time());
		}
	}
}

// every send before this one is released
bool sgi_gt1_device::preds_done(s64 send) const
{
	for (u64 s = m_out_base; s < u64(send) && s - m_out_base < m_out.size(); s++)
		if (!m_out[s - m_out_base].released)
			return false;

	return true;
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
	LOGMASKED(LOG_RE, "dsp%u turn_r open %d started %d\n", N, int(m_open[N]), int(m_started[N]));
	if (machine().side_effects_disabled())
		return 0;

	if (m_open[N] < 0)
	{
		if (m_started[N] >= 0)
		{
			// the send's place, again for each turn its commands take
			m_open[N] = m_started[N];
		}
		else
		{
			// a turn without a command: the next place
			m_open[N] = m_out_base + m_out.size();
			m_out.push_back(batch{ false, {} });
		}
	}

	/*
	 * The turn comes once every command before has finished. Until then
	 * the read waits and is run again: the program reads and writes the
	 * turn register in delay slots of one branch, and the write must not
	 * follow a read that hasn't got the turn.
	 */
	if (m_started[N] >= 0 && m_open[N] == m_started[N] && !preds_done(m_open[N]))
	{
		m_turn_wait[N] = true;
		m_dsp[N]->set_state_int(TMS320C3X_PC, m_dsp[N]->state_int(TMS320C3X_PC) - 1);
		if (m_running == int(N))
			m_dsp[N]->stop_run();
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
		bool const last = (m_queue[N].empty() && !in_progress(N, m_open[N])) || (!m_queue[N].empty() && m_queue[N].front().second >= 0);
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
	sync_ge();
	commit();
	end_sending();

	if (!m_ver.empty())
		return true;

	for (unsigned i = 0; i < DSPS; i++)
	{
		if (m_run[i] && (!m_stalled[i] || !m_queue[i].empty()))
			return true;
	}

	return false;
}

bool sgi_gt1_device::re_busy()
{
	sync_ge();
	commit();
	end_sending();

	if (!m_out.empty())
		return true;

	for (unsigned i = 0; i < DSPS; i++)
		if (m_run[i] && (!m_queue[i].empty() || m_cont[i]))
			return true;

	return false;
}

/*
 * The GE5 waits, at any word, while the FIFO in front of the DSPs holds
 * FIFO_WORDS words no DSP has taken yet. Without this the GE5 would run
 * seconds ahead of the drawing (finish() reports only the GE5's progress).
 */
bool sgi_gt1_device::input_full()
{
	sync_ge();

	size_t words = m_sending.size();
	for (unsigned i = 0; i < DSPS; i++)
		words += m_queue[i].size();

	return words >= FIFO_WORDS;
}

// the words the GE5 has sent go to the current DSP's input
void sgi_gt1_device::commit()
{
	if (m_sending.empty())
		return;

	for (auto const &w : m_sending)
		m_queue[m_cur].push_back(w);
	for (auto const &t : m_sending_time)
		m_qtime[m_cur].push_back(t);
	for (auto const &q : m_sending_seq)
		m_qseq[m_cur].push_back(q);
	m_sending.clear();
	m_sending_time.clear();
	m_sending_seq.clear();

	if (m_stalled[m_cur])
	{
		m_stalled[m_cur] = false;
		unblock(m_cur, actor_time());
	}
	else
		arm_tick();
}

void sgi_gt1_device::ge_re_w(offs_t offset, u32 data)
{
	sync_ge();
	commit();
	end_sending();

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

/*
 * The variable-sized state, as words: each DSP's queue (word, send, time,
 * place in the GE5's output), the send in progress, the RE2 output
 * places with their writes, and the shared memory values kept aside.
 */
void sgi_gt1_device::pack_state()
{
	u32 n = 0;
	bool overflow = false;
	auto const put = [&] (u32 v) { if (n < STATE_WORDS) m_state[n++] = v; else overflow = true; };
	auto const put64 = [&] (u64 v) { put(u32(v)); put(u32(v >> 32)); };
	auto const put_time = [&] (attotime const &t) { put64(u64(t.seconds())); put64(u64(t.attoseconds())); };

	for (unsigned i = 0; i < DSPS; i++)
	{
		put(u32(m_queue[i].size()));
		for (size_t k = 0; k < m_queue[i].size(); k++)
		{
			put(m_queue[i][k].first);
			put64(u64(m_queue[i][k].second));
			put_time(k < m_qtime[i].size() ? m_qtime[i][k] : attotime::zero);
			put64(k < m_qseq[i].size() ? m_qseq[i][k] : 0);
		}
	}

	put(u32(m_sending.size()));
	for (size_t k = 0; k < m_sending.size(); k++)
	{
		put(m_sending[k].first);
		put64(u64(m_sending[k].second));
		put_time(m_sending_time[k]);
		put64(m_sending_seq[k]);
	}

	put(u32(m_out.size()));
	for (auto const &b : m_out)
	{
		put((b.done ? 1 : 0) | (b.released ? 2 : 0));
		put(u32(b.writes.size()));
		for (auto const &[reg, data] : b.writes)
		{
			put(reg);
			put(data);
		}
	}

	put(u32(m_ver.size()));
	for (auto const &[offset, values] : m_ver)
	{
		put(offset);
		put(u32(values.size()));
		for (auto const &[send, value] : values)
		{
			put64(u64(send));
			put(value);
		}
	}
	put(u32(m_ver_by_send.size()));
	for (auto const &[send, offsets] : m_ver_by_send)
	{
		put64(u64(send));
		put(u32(offsets.size()));
		for (offs_t const offset : offsets)
			put(offset);
	}

	if (overflow)
		logerror("save state: board state too large, not saved\n");
	m_state_len = overflow ? 0 : n;
}

void sgi_gt1_device::unpack_state()
{
	u32 n = 0;
	auto const get = [&] () { return n < m_state_len ? m_state[n++] : 0; };
	auto const get64 = [&] () { u64 const lo = get(); return lo | (u64(get()) << 32); };
	auto const get_time = [&] () { seconds_t const s = seconds_t(get64()); return attotime(s, attoseconds_t(get64())); };

	for (unsigned i = 0; i < DSPS; i++)
	{
		m_queue[i].clear();
		m_qtime[i].clear();
		m_qseq[i].clear();
		for (u32 k = get(); k > 0; k--)
		{
			u32 const word = get();
			s64 const send = s64(get64());
			m_queue[i].emplace_back(word, send);
			m_qtime[i].push_back(get_time());
			m_qseq[i].push_back(get64());
		}
	}

	m_sending.clear();
	m_sending_time.clear();
	m_sending_seq.clear();
	for (u32 k = get(); k > 0; k--)
	{
		u32 const word = get();
		s64 const send = s64(get64());
		m_sending.emplace_back(word, send);
		m_sending_time.push_back(get_time());
		m_sending_seq.push_back(get64());
	}

	m_out.clear();
	for (u32 k = get(); k > 0; k--)
	{
		u32 const flags = get();
		batch b{ bool(flags & 1), {}, bool(flags & 2) };
		for (u32 w = get(); w > 0; w--)
		{
			u8 const reg = u8(get());
			b.writes.emplace_back(reg, get());
		}
		m_out.push_back(std::move(b));
	}

	m_ver.clear();
	for (u32 k = get(); k > 0; k--)
	{
		offs_t const offset = get();
		auto &values = m_ver[offset];
		for (u32 v = get(); v > 0; v--)
		{
			s64 const send = s64(get64());
			values[send] = get();
		}
	}
	m_ver_by_send.clear();
	for (u32 k = get(); k > 0; k--)
	{
		auto &offsets = m_ver_by_send[s64(get64())];
		for (u32 o = get(); o > 0; o--)
			offsets.push_back(get());
	}

	m_running = -1;
	m_driving = false;
	m_flushing = false;
	for (unsigned i = 0; i < DSPS; i++)
		off_scheduler(i);
}
