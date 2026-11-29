// license:BSD-3-Clause
// copyright-holders:Patrick Mackinlay

/*
 * Silicon Graphics IP12 systems.
 *
 *   Year  Model   Board  Type  CPU    Clock  I/D Cache    Code Name(s)
 *   1991  4D/30   IP14   IP12  R3000  30MHz  64KiB/64KiB  Magnum
 *   1991  4D/35   IP12   IP12  R3000  36MHz  64KiB/64KiB  Magnum
 *   1991  Indigo  IP12   IP12  R3000  33MHz  32KiB/32KiB  Hollywood, 4DRPC, HP1
 *
 * TODO:
 *  - VME-based V30/V35
 *
 */

/*
 * WIP
 * ---
 * setenv bootmode d  # enable diagnostic output (bootmode c is normal)
 *
 * ide usage: report=5; <test>
 *
 * installing IRIX 4.0.5/5.3 (IRIX CDROM at SCSI ID 4):
 *  - boot -f dksc(0,4,8)sashIP12
 *  - boot -f dksc(0,4,7)stand/fx.IP12 --x
 *  - create root partition and label disk
 *  - use firmware option 2 and inst to install OS from CDROM
 *
 * after installation, disable windowing system (until graphics work):
 *  - shroot (or sh and prefix commands with chroot /root)
 *  - /etc/chkconfig -f windowsystem off
 *  - /etc/chkconfig -f xdm off
 *  - for IRIX 5.3, also edit /etc/inittab to spawn getty on console
 *
 */

#include "emu.h"
#include "cpu/mips/mips1.h"
#include "cpu/dsp56000/dsp56000.h"

#include "machine/dp8573a.h"
#include "machine/edlc.h"
#include "machine/eepromser.h"
#include "machine/input_merger.h"
#include "machine/nscsi_bus.h"
#include "machine/wd33c9x.h"
#include "machine/z80scc.h"

#include "bus/rs232/rs232.h"
#include "bus/rs232/hlemouse.h"
#include "bus/nscsi/cd.h"
#include "bus/nscsi/hd.h"
#include "sound/dac.h"
#include "speaker.h"

#include "audio_in.h"

#include "hpc1.h"
#include "int2.h"
#include "kbd.h"
#include "light.h"
#include "sgi_gr2.h"
#include "sgi_gr1.h"
#include "pic1.h"

#include "sgi_status4x3.lh"
#include "sgi_status5x4.lh"

//#define VERBOSE (LOG_GENERAL)
#include "logmacro.h"

namespace {

class ip12_state : public driver_device
{
public:
	ip12_state(const machine_config &mconfig, device_type type, const char *tag)
		: driver_device(mconfig, type, tag)
		, m_cpu(*this, "cpu")
		, m_pic(*this, "pic")
		, m_hpc(*this, "hpc")
		, m_int(*this, "int")
		, m_nvram(*this, "nvram")
		, m_rtc(*this, "rtc")
		, m_scsi(*this, "wd33c93a")
		, m_eth(*this, "eth")
		, m_scc(*this, "scc%u", 0U)
		, m_scc_irq(*this, "scc_irq")
		, m_dsp(*this, "dsp")
		, m_dsp_ram(*this, "dsp_ram", 0x8000 * 4, ENDIANNESS_BIG)
		, m_dsp_bank_lo(*this, "dsp_lo")
		, m_dsp_bank_hi(*this, "dsp_hi")
		, m_dsp_bank_y(*this, "dsp_y")
		, m_dac(*this, "dac%u", 0U)
		, m_adc(*this, "adc")
		, m_gfx(*this, "gfx")
		, m_gr1(*this, "gr1")
		, m_gr2(*this, "gr2")
		, m_status_led(*this, "status_led")
	{
	}

	void indigo(machine_config &config);
	void indigoe(machine_config &config);
	void pi4d30(machine_config &config);
	void pi4d35(machine_config &config);

protected:
	virtual void machine_start() override ATTR_COLD;
	virtual void machine_reset() override ATTR_COLD;

	void ip12(machine_config &config);
	void pi4d3x(machine_config &config);

	void ip12_map(address_map &map) ATTR_COLD;
	void indigo_map(address_map &map) ATTR_COLD;
	void indigoe_map(address_map &map) ATTR_COLD;
	void pi4d3x_map(address_map &map) ATTR_COLD;
	void pbus_map(address_map &map) ATTR_COLD;
	void dsp_miscsr_w(u8 data);
	void dsp_probe_check();
	void dsp_irqa_update();
	u32 dsp_counter_r();
	u64 dsp_idle_cycles();
	void dsp_p_map(address_map &map) ATTR_COLD;
	void dsp_x_map(address_map &map) ATTR_COLD;
	void dsp_y_map(address_map &map) ATTR_COLD;
	u16 audio_portb_r();
	void audio_portb_w(offs_t offset, u16 data, u16 mem_mask);
	void audio_ssi_tx(offs_t offset, u32 data);
	u32 audio_ssi_rx(offs_t offset);
	void audio_input_level(unsigned reg);
	double audio_rate() const;
	void vblank_w(int state);
	void clearvri_w(int state);

	required_device<r3000a_device> m_cpu;
	required_device<sgi_pic1_device> m_pic;
	required_device<hpc1_device> m_hpc;
	required_device<sgi_int2_device> m_int;
	required_device<eeprom_serial_93cxx_device> m_nvram;
	required_device<dp8572a_device> m_rtc;
	required_device<wd33c93a_device> m_scsi;
	required_device<seeq8003_device> m_eth;
	required_device_array<scc85c30_device, 3> m_scc;
	required_device<input_merger_any_high_device> m_scc_irq;
	required_device<dsp56001_device> m_dsp;
	memory_share_creator<u32> m_dsp_ram;
	memory_bank_creator m_dsp_bank_lo; // SRAM words 0-0x3fff
	memory_bank_creator m_dsp_bank_hi; // SRAM words 0x4000-0x7fff
	memory_bank_creator m_dsp_bank_y;  // all of the SRAM
	required_device_array<dac_16bit_r2r_twos_complement_device, 2> m_dac;
	required_device<sgi_audio_input_device> m_adc;
	optional_device<sgi_lg1_device> m_gfx; // the Indigo's LG1
	optional_device<sgi_gr1_device> m_gr1; // the 4D/30 and 4D/35's GR1
	optional_device<sgi_gr2_device> m_gr2; // an Indigo's Express (XS, XS24, Elan)

	// front panel LED: 1 green, 2 amber (IRIX's console LED bit)
	output_finder<> m_status_led;

	u8 m_dsp_miscsr = 0;
	bool m_dsp_hpc_irq = false;
	bool m_dsp_probe = false;

	// audio board (HAL1): Actel register file on DSP port B, headphone
	// gain MDACs, the channel of the next SSI word
	u8 m_hal1_reg[16] = {};
	u16 m_portb_in = 0;
	u16 m_portb_out = 0;
	u8 m_mdac[2] = {};
	u8 m_ssi_channel = 0;
	u16 m_ssi_left = 0;
	u8 m_ssi_rx_channel = 0;
	s16 m_adc_frame[2]{};
	bool m_vblank = false;
	bool m_vr_enable = false;
	bool m_vr_latch = false;

	/*
	 * board revisions according to NetBSD source:
	 *   0x0000-0x6000 -> IP12 4D/3x
	 *   0x7000        -> IP12 VIP12
	 *   0x8000-0xd000 -> IP12 HP1
	 *   0xe000-0xf000 -> IP12 HPLC
	 */
	u32 m_brdrev;

	static constexpr int PIC1_READ_WAIT = 33; // CPU cycles
};

void ip12_state::machine_start()
{
	m_status_led = 1;

	// An uncached read of a PIC1 register stalls the R3000 while it goes
	// out over the memory controller (about 1us here, an estimate). The
	// PROM and IRIX time a 1024-instruction loop against the 8254 with
	// such a read (their write buffer flush) in the measured interval, and
	// report 36 MHz for the Indigo's 33 MHz without it.
	m_cpu->space(AS_PROGRAM).install_read_tap(0x1fa0'0000, 0x1faf'ffff, "pic1_wait",
		[this](offs_t offset, u32 &data, u32 mem_mask)
		{
			if (!machine().side_effects_disabled())
				m_cpu->adjust_icount(-PIC1_READ_WAIT);
		});

	save_item(NAME(m_dsp_miscsr));
	save_item(NAME(m_dsp_hpc_irq));
	save_item(NAME(m_dsp_probe));
	save_item(NAME(m_hal1_reg));
	save_item(NAME(m_portb_in));
	save_item(NAME(m_portb_out));
	save_item(NAME(m_mdac));
	save_item(NAME(m_ssi_channel));
	save_item(NAME(m_ssi_left));
	save_item(NAME(m_ssi_rx_channel));
	save_item(NAME(m_adc_frame));
	save_item(NAME(m_vblank));
	save_item(NAME(m_vr_enable));
	save_item(NAME(m_vr_latch));

	m_dsp_bank_lo->set_base(&m_dsp_ram[0]);
	m_dsp_bank_hi->set_base(&m_dsp_ram[0x4000]);
	m_dsp_bank_y->set_base(&m_dsp_ram[0]);
	m_dsp->set_idle_loop(0xe164, 0xe16a, [this]() { return dsp_idle_cycles(); });

	// one DAC write per sample
	for (auto &dac : m_dac)
		dac->set_stream_sample_rate(48000);
}

void ip12_state::machine_reset()
{
	std::fill(std::begin(m_hal1_reg), std::end(m_hal1_reg), 0);
	m_portb_in = 0;
	m_portb_out = 0x4000;
	m_ssi_channel = m_ssi_rx_channel = 0;
	m_adc_frame[0] = m_adc_frame[1] = 0;
	audio_input_level(0);
	for (auto &dac : m_dac)
		dac->write(0);
}

// The vertical retrace interrupt (local I/O 1, GIO2) is latched at the
// start of each retrace. Bit 3 of the port configuration register
// (clr.retrace) gates it: clearing the bit clears and disables the latch,
// setting it enables the next retrace, which IRIX's LG1 and GR1 retrace
// handlers do after each one.
void ip12_state::vblank_w(int state)
{
	if (state && !m_vblank && m_vr_enable && !m_vr_latch)
	{
		m_vr_latch = true;
		m_int->lio1_w<sgi_int2_device::LIO1_GIO2>(1);
	}
	m_vblank = state;
}

void ip12_state::clearvri_w(int state)
{
	m_vr_enable = state;
	if (!state && m_vr_latch)
	{
		m_vr_latch = false;
		m_int->lio1_w<sgi_int2_device::LIO1_GIO2>(0);
	}
}

// HPC1 miscellaneous control and status: bit 0 holds the DSP56001 in reset,
// bit 1 drives /IRQA to the level in bit 2.
void ip12_state::dsp_miscsr_w(u8 data)
{
	bool const release = BIT(m_dsp_miscsr, 0) && !BIT(data, 0);
	m_dsp_miscsr = data;

	m_dsp->set_input_line(INPUT_LINE_RESET, BIT(data, 0) ? ASSERT_LINE : CLEAR_LINE);
	dsp_irqa_update();

	if (BIT(data, 0))
	{
		// the DSP drives the audio board's control lines: reset stops it
		m_hal1_reg[10] = 0;
		m_dsp->set_ssi_rate(0);
		m_adc->set_rate(0);
	}
	else if (release)
	{
		// the boot PROM's audio probe arms the mailbox with -1 first
		m_dsp_probe = (m_cpu->pc() >> 20) == 0xbfc && m_dsp_ram[0] == 0x00ff'ffffU;

		// the boot PROM gives a program it just started 50us to answer
		// through the SRAM: let the DSP catch up with the MIPS
		m_cpu->abort_timeslice();
		machine().scheduler().perfect_quantum(attotime::from_usec(200));
	}
}

// The boot PROM reads the mailbox once, 50us after starting its program,
// and lists the audio board only if the DSP reached state 1 or 2 and the
// Actel revision has bit 7 clear. IRIX treats an Indigo without audio as a
// V50 (VME, no audio), and 6.5 then hangs early in boot, so say so here.
void ip12_state::dsp_probe_check()
{
	m_dsp_probe = false;
	u32 const state = m_dsp_ram[0];
	u32 const rev = m_dsp_ram[1];
	if ((state != 1 && state != 2) || BIT(rev, 7))
	{
		osd_printf_error("%s: the boot PROM's audio probe failed (DSP state %06x, Actel revision %06x): IRIX will see no audio and configure this Indigo as a V50 (VME)\n",
			machine().describe_context(), state, rev);
		popmessage("Audio probe failed: IRIX will treat this Indigo as a V50");
	}
}

// /IRQA: the HPC1's DSP interrupt, or forced by MISCSR
void ip12_state::dsp_irqa_update()
{
	bool const forced = BIT(m_dsp_miscsr, 1) && !BIT(m_dsp_miscsr, 2);
	m_dsp->set_input_line(dsp56001_device::IRQA_LINE, (forced || m_dsp_hpc_irq) ? ASSERT_LINE : CLEAR_LINE);
}

// The DSP's external buses reach the 32K-word SRAM the MIPS sees at
// 0x1fbe0000: Y addresses through A0-A14, P and X with A14 inverted, so
// P/X:$C000-$FFFF and Y:$8000-$BFFF are the first 16K words and
// Y:$C000-$FFFF the second. Y:$FFE0-$FFED are the HPC1's DSP interface
// registers, Y:$FFFC/$FFFD the headphone gain MDACs.
void ip12_state::dsp_p_map(address_map &map)
{
	// banks, so the DSP reads the SRAM directly (A15 isn't decoded)
	map(0x0000, 0x3fff).mirror(0x8000).bankrw(m_dsp_bank_hi);
	map(0x4000, 0x7fff).mirror(0x8000).bankrw(m_dsp_bank_lo);
}

void ip12_state::dsp_x_map(address_map &map)
{
	dsp_p_map(map);
}

void ip12_state::dsp_y_map(address_map &map)
{
	map(0x0000, 0x7fff).mirror(0x8000).bankrw(m_dsp_bank_y);
	map(0xffe0, 0xffed).rw(m_hpc, FUNC(hpc1_device::dsp_r), FUNC(hpc1_device::dsp_w));
	map(0xffe5, 0xffe5).r(FUNC(ip12_state::dsp_counter_r));
	map(0xfffc, 0xfffd).lrw32(
		NAME([this](offs_t offset) { return m_mdac[offset]; }),
		NAME([this](offs_t offset, u32 data)
		{
			m_mdac[offset] = data;
			m_dac[offset]->set_output_gain(ALL_OUTPUTS, (data & 0xff) / 256.0);
		}));
}

// SGI's audio microcode (hdsp.lod) idles in a loop that reads the HPC1
// counter until it reaches a deadline it keeps at Y:$C137:
//   e164: clr b / move y:>$ffe5,b1 / sub a,b / move b1,b / tst b / jlt e164
// Polling it costs most of the DSP's instructions while no audio is moving.
// While the DSP is in that loop and the deadline is ahead, the time until
// it passes without executing the loop (up to each interrupt).
u32 ip12_state::dsp_counter_r()
{
	return m_hpc->dsp_r(hpc1_device::DSPIF_COUNTER_OFFSET);
}

u64 ip12_state::dsp_idle_cycles()
{
	static constexpr u32 loop[] = { 0x20001b, 0x5df000, 0x00ffe5, 0x20001c, 0x21af00, 0x20000b, 0x0af0a9, 0x00e164 };
	for (unsigned i = 0; i < std::size(loop); i++)
		if (m_dsp_ram[((0xe164 + i) & 0x7fff) ^ 0x4000] != loop[i])
			return 0;

	s32 const ticks = util::sext(m_dsp_ram[0xc137 & 0x7fff] - dsp_counter_r(), 24);
	if (ticks <= 0)
		return 0;

	// GIO clock ticks to DSP instruction cycles
	return u64(ticks) * (m_dsp->clock() / 2) / 33'333'333;
}

// Port B is the bus to the audio board's Actel: bits 0-7 data, bits 8-11
// register, bit 13 set for a write (clear: the Actel drives the register
// onto the data bits), bit 14 the active-low write strobe. Reads, as SGI's
// audio microcode uses them (no documentation of the Actel is known):
// register 5 is the board's revision key (bit 7 clear when the board is
// present), register 8 status (bits 2 and 3 busy after a command, bits 0-3
// the interrupt cause), register 3 received data. Nothing is busy or
// pending here, and no data arrives. Register 10 is the clock control:
// bit 0 starts the clocks ("go"), and the SSI word clock runs from then,
// left channel first, at the sample rate from the other bits (as IRIX's
// rates set them): a 48 kHz base, or 44.1 kHz with bit 2, divided by bits
// 4-6 plus one, by 1.5 more with bit 1. Bit 3 selects the AES clock, here
// taken as 48 kHz with no AES input (the boot PROM's tune, which sets it
// together with bit 2, is computed for 48 kHz).
u16 ip12_state::audio_portb_r()
{
	return m_portb_in;
}

void ip12_state::audio_portb_w(offs_t offset, u16 data, u16 mem_mask)
{
	unsigned const reg = (data >> 8) & 15;

	if (BIT(data, 13))
	{
		if (BIT(m_portb_out, 14) && !BIT(data, 14))
		{
			bool const was_running = BIT(m_hal1_reg[10], 0);
			m_hal1_reg[reg] = data & 0xff;

			if (reg <= 1)
				audio_input_level(reg);
			else if (reg == 10 && BIT(data, 0))
			{
				// two words (left, right) per sample, one DAC write per
				// sample
				double const rate = audio_rate();
				for (auto &dac : m_dac)
					dac->set_stream_sample_rate(u32(rate + 0.5));
				if (!was_running)
					m_ssi_channel = m_ssi_rx_channel = 0;
				m_adc->set_rate(u32(rate + 0.5));
				m_dsp->set_ssi_rate(u32(rate * 2 + 0.5));
			}
			else if (reg == 10)
			{
				m_dsp->set_ssi_rate(0);
				m_adc->set_rate(0);
			}
		}
		m_portb_in = 0;
	}
	else
		m_portb_in = (reg == 5) ? 0x0a : 0x00;

	m_portb_out = data;
}

// Registers 0 (left) and 1 (right) set the input level: bits 2-7 are an
// AD7118 logarithmic attenuator's code, 1.5 dB per step, muted from 60 up
// (IRIX writes its 0-255 input attenuation there). Register 0's bits 0-1
// select the input, 1 line and 2 microphone (SGI's audio diagnostics);
// both channels follow it here. The diagnostics put the gain ahead of the
// attenuator at 13 to 15.6 dB from line out to line in, and 12.3 to 19.4
// dB from headphone out to the microphone input. With the host input's
// full scale as line out's, the ADC sees it 14.3 dB (line) or 15.8 dB
// (microphone) up, less the attenuation.
void ip12_state::audio_input_level(unsigned reg)
{
	double const front = BIT(m_hal1_reg[0], 1) ? 15.8 : 14.3;
	for (unsigned ch = 0; ch < 2; ch++)
	{
		if (reg != ch && reg != 0)
			continue;
		unsigned const code = m_hal1_reg[ch] >> 2;
		m_adc->set_gain(ch, (code >= 60) ? 0.0 : std::pow(10.0, (front - 1.5 * code) / 20.0));
	}
}

// One word per slot from the SSI, left and right in turn, 24 bits with the
// sample in the most significant bits. Both DACs change together when the
// right word arrives, as a codec latches a whole frame.
void ip12_state::audio_ssi_tx(offs_t offset, u32 data)
{
	if (!m_ssi_channel)
		m_ssi_left = u16(data >> 8);
	else
	{
		m_dac[0]->write(m_ssi_left);
		m_dac[1]->write(u16(data >> 8));
	}
	m_ssi_channel ^= 1;
}

// The ADC's words to the SSI, left then right like the DAC's, the 16-bit
// sample in the most significant bits; a new frame for each left word.
u32 ip12_state::audio_ssi_rx(offs_t offset)
{
	if (!m_ssi_rx_channel)
		m_adc->read_frame(m_adc_frame);
	u32 const data = u32(u16(m_adc_frame[m_ssi_rx_channel])) << 8;
	m_ssi_rx_channel ^= 1;
	return data;
}

double ip12_state::audio_rate() const
{
	u8 const clock = m_hal1_reg[10];
	double rate = (BIT(clock, 2) && !BIT(clock, 3)) ? 44100.0 : 48000.0;
	rate /= ((clock >> 4) & 7) + 1;
	if (BIT(clock, 1))
		rate = rate * 2.0 / 3.0;
	return rate;
}


void ip12_state::ip12_map(address_map &map)
{
	// 0x0000'0000-0fff'ffff // local memory
	// 0x1000'0000-1eff'ffff // vme
	// 0x1f00'0000-1fbf'ffff // local i/o
	// 0x1fc0'0000-1fff'ffff // boot prom

	// 0x2000'0000-3fff'ffff // vme (normally inaccessible)
	// 0x4000'0000-ffff'ffff // unused (normally inaccessible), bus error (read) interrupt (write)

	map(0x1000'0000, 0x1eff'ffff).lr32([this]() { m_cpu->berr_w(1); return 0; }, "buserror"); // vme

	// 1f3f'0000-1f3f'7fff // lg1 (indigo_map)
	// 1f3f'8000-1f3f'ffff // lg2x2 second head

	// 0x1f40'0000-0x1f5'ffff gio slot 0
	// 0x1f60'0000-0x1f7'ffff gio slot 1

	//map(0x1f90'0000, 0x1f97'ffff); // hpc 3
	//map(0x1f98'0000, 0x1f9f'ffff); // hpc 2
	map(0x1fa0'0000, 0x1faf'ffff).m(m_pic, FUNC(sgi_pic1_device::map));
	//map(0x1fb0'0000, 0x1fb7'ffff); // hpc 1
	//map(0x1fb8'0000, 0x1fbf'ffff); // hpc 0

	map(0x1fb8'0000, 0x1fb8'ffff).m(m_hpc, FUNC(hpc1_device::map));
	map(0x1fb8'0100, 0x1fb8'011f).m(m_eth, FUNC(seeq8003_device::map)).umask32(0xff);
	map(0x1fb8'0120, 0x1fb8'0127).rw(m_scsi, FUNC(wd33c93a_device::indir_r), FUNC(wd33c93a_device::indir_w)).umask32(0xff00);
	map(0x1fb8'01c0, 0x1fb8'01ff).m(m_int, FUNC(sgi_int2_device::map)).umask32(0xff);
	map(0x1fb8'0d00, 0x1fb8'0d0f).rw(m_scc[0], FUNC(scc85c30_device::ab_dc_r), FUNC(scc85c30_device::ab_dc_w)).umask32(0xff);
	map(0x1fb8'0d10, 0x1fb8'0d1f).rw(m_scc[1], FUNC(scc85c30_device::ab_dc_r), FUNC(scc85c30_device::ab_dc_w)).umask32(0xff);
	map(0x1fb8'0d30, 0x1fb8'0d3f).noprw(); // TODO: left/right headphone gain mdacs
	map(0x1fb8'0e00, 0x1fb8'0e7f).rw(m_rtc, FUNC(dp8572a_device::read), FUNC(dp8572a_device::write)).umask32(0xff);

	map(0x1fbd'0000, 0x1fbd'0003).lr32([this]() { return m_brdrev; }, "board_rev"); // board revision register

	// DSP SRAM, 3xTC55328J-35 (24 bits x 32k), one word per 32 bits
	map(0x1fbe'0000, 0x1fbf'ffff).lrw32(
		NAME([this](offs_t offset)
		{
			if (offset == 0 && m_dsp_probe && !machine().side_effects_disabled())
				dsp_probe_check();
			return m_dsp_ram[offset];
		}),
		NAME([this](offs_t offset, u32 data) { m_dsp_ram[offset] = data & 0x00ff'ffffU; }));

	map(0x1fc0'0000, 0x1fc3'ffff).rom().region("prom", 0);
}

void ip12_state::indigo_map(address_map &map)
{
	ip12_map(map);

	map(0x1f3f'0000, 0x1f3f'7fff).m(m_gfx, FUNC(sgi_lg1_device::map));
}

void ip12_state::indigoe_map(address_map &map)
{
	ip12_map(map);

	map(0x1f00'0000, 0x1f07'ffff).m(m_gr2, FUNC(sgi_gr2_device::map));
}

void ip12_state::pi4d3x_map(address_map &map)
{
	ip12_map(map);

	// GR1 in the first of the four 64KiB windows the PROM probes for it
	map(0x1f00'0000, 0x1f00'7fff).m(m_gr1, FUNC(sgi_gr1_device::map)).mirror(0x8000);

	// a 512KiB PROM (256Kx16): the 4.0.1 Rev C image fills all of it, with
	// its graphics drivers' tables in the upper half
	map(0x1fc0'0000, 0x1fc7'ffff).rom().region("prom", 0);

	map(0x1fb8'0d20, 0x1fb8'0d2f).rw(m_scc[2], FUNC(scc85c30_device::ab_dc_r), FUNC(scc85c30_device::ab_dc_w)).umask32(0xff);
}

// HPC1 PBUS decode?
// 00100-0011f == 00040-00047 -> net
// 00120-00127 == 00048-00049 -> scsi
// 001c0-001ff == 00070-0007f -> int2
// 00d00-00d3f == 00340-0034f -> fff0-ffff  duart
// 00e00-00e7f == 00380-0039f -> ffc0-ffdf  rtc
// 60000-7ffff == 18000-1ffff -> 8000-ffff? ram
//
// Actel/AUD1 and audio adc/dac via DSP SCI
//
void ip12_state::pbus_map(address_map &map)
{
	map(0xffc0, 0xffdf).rw(m_rtc, FUNC(dp8572a_device::read), FUNC(dp8572a_device::write));

	map(0xfff0, 0xfff3).rw(m_scc[0], FUNC(scc85c30_device::ab_dc_r), FUNC(scc85c30_device::ab_dc_w));
	map(0xfff4, 0xfff7).rw(m_scc[1], FUNC(scc85c30_device::ab_dc_r), FUNC(scc85c30_device::ab_dc_w));
	map(0xfff8, 0xfffb).rw(m_scc[2], FUNC(scc85c30_device::ab_dc_r), FUNC(scc85c30_device::ab_dc_w));
	//map(0xfffc, 0xffff).rw(m_scc[3], FUNC(scc85c30_device::ab_dc_r), FUNC(scc85c30_device::ab_dc_w));
}

static DEVICE_INPUT_DEFAULTS_START(pi4d3x_pic1)
	DEVICE_INPUT_DEFAULTS("VALID", 0x0f, 0x0f)
DEVICE_INPUT_DEFAULTS_END

static DEVICE_INPUT_DEFAULTS_START(indigo_pic1)
	DEVICE_INPUT_DEFAULTS("VALID", 0x0f, 0x07)
	// three banks of four 8M SIMMs: 96M, the Indigo's maximum (one entry
	// per bank field)
	DEVICE_INPUT_DEFAULTS("SIMMS", 0x03, 0x03)
	DEVICE_INPUT_DEFAULTS("SIMMS", 0x0c, 0x0c)
	DEVICE_INPUT_DEFAULTS("SIMMS", 0x30, 0x30)
DEVICE_INPUT_DEFAULTS_END

static void scsi_devices(device_slot_interface &device)
{
	device.option_add("cdrom", NSCSI_CDROM_SGI_XM3301).machine_config(
		[](device_t *device)
		{
			downcast<nscsi_cdrom_device &>(*device).set_block_size(512);
		});
	device.option_add("harddisk", NSCSI_HARDDISK);
}

void ip12_state::ip12(machine_config &config)
{
	SGI_PIC1(config, m_pic);
	m_pic->set_bus(m_cpu, AS_PROGRAM);

	SGI_HPC1(config, m_hpc);
	m_hpc->set_addrmap(0, &ip12_state::pbus_map);
	m_hpc->set_gio(m_cpu, AS_PROGRAM);
	m_hpc->set_enet(m_eth);
	m_hpc->dsp_miscsr_w().set(FUNC(ip12_state::dsp_miscsr_w));
	m_hpc->dsp_irq_w().set([this](int state) { m_dsp_hpc_irq = state; dsp_irqa_update(); });
	m_hpc->cpu_dsp_irq_w().set(m_int, FUNC(sgi_int2_device::lio1_w<sgi_int2_device::LIO1_DSP>));
	m_hpc->dsp_ram_r().set([this](offs_t offset) { return m_dsp_ram[offset & 0x7fff]; });
	m_hpc->dsp_ram_w().set([this](offs_t offset, u32 data) { m_dsp_ram[offset & 0x7fff] = data & 0x00ff'ffffU; });
	m_hpc->int_w().set(m_int, FUNC(sgi_int2_device::lio0_w<sgi_int2_device::LIO0_ETHERNET>));
	m_hpc->dma_r_cb<0>().set(m_scsi, FUNC(wd33c93a_device::dma_r));
	m_hpc->dma_w_cb<0>().set(m_scsi, FUNC(wd33c93a_device::dma_w));
	m_hpc->eeprom_dati().set(m_nvram, FUNC(eeprom_serial_93cxx_device::do_read));
	m_hpc->eeprom_out().set(
		[this](u8 data)
		{
			// bit 0: the console LED, which turns the front LED amber
			m_status_led = BIT(data, 0) ? 2 : 1;
			m_nvram->di_write(BIT(data, 3));
			m_nvram->cs_write(BIT(data, 1));
			m_nvram->clk_write(BIT(data, 2));
		});

	SGI_INT2(config, m_int, 10_MHz_XTAL);
	m_int->write_intr<1>().set_inputline(m_cpu, INPUT_LINE_IRQ1);
	m_int->write_intr<2>().set_inputline(m_cpu, INPUT_LINE_IRQ2);
	m_int->write_intr<3>().set_inputline(m_cpu, INPUT_LINE_IRQ3);
	m_int->write_intr<4>().set_inputline(m_cpu, INPUT_LINE_IRQ4);
	m_int->write_intr<5>().set_inputline(m_cpu, INPUT_LINE_IRQ5);
	m_pic->gdma_int().set(m_int, FUNC(sgi_int2_device::lio0_w<sgi_int2_device::LIO0_GDMA>));
	// config bit 4 keeps the power on (the boot PROM sets it): clearing it
	// turns the machine off (IRIX itself never does; the power switch does).
	// A reset clears the register too, without turning the power off.
	m_int->write_led<3>().set(FUNC(ip12_state::clearvri_w));
	m_int->write_poweroff().set(
		[this](int state)
		{
			if (!state && machine().phase() == machine_phase::RUNNING)
			{
				logerror("software power off\n");
				machine().schedule_exit();
			}
		});
	// TODO: write_led outputs
	//
	//  0  scc.clk.sel      external clock on for hp1 port 0
	//  1  ser0.sel         rts/tx+ for hp1 port 0 (rts=1)
	//  2  ser1.sel         rts/tx+ for hp1 port 1 (rts=1)
	//  4  poweroff

	EEPROM_93C56_16BIT(config, m_nvram);

	DP8572A(config, m_rtc, 32.768_kHz_XTAL).set_use_utc(true);
	m_rtc->set_year_base(1970); // IRIX stores years since 1970
	// IRIX slews its own clock towards the chip's, which then keeps host time
	m_rtc->set_host_resync(attotime::from_seconds(15));

	auto &scsi(NSCSI_BUS(config, "scsi"));

	WD33C93A(config, m_scsi, 10_MHz_XTAL);
	scsi.set_external_device(0, m_scsi);
	m_scsi->irq_cb().set(m_int, FUNC(sgi_int2_device::lio0_w<sgi_int2_device::LIO0_SCSI>));
	m_scsi->drq_cb().set(m_hpc, FUNC(hpc1_device::write_drq<0>));

	NSCSI_CONNECTOR(config, "scsi:1", scsi_devices, "harddisk", false);
	NSCSI_CONNECTOR(config, "scsi:2", scsi_devices, nullptr, false);
	NSCSI_CONNECTOR(config, "scsi:3", scsi_devices, nullptr, false);
	NSCSI_CONNECTOR(config, "scsi:4", scsi_devices, "cdrom", false);
	NSCSI_CONNECTOR(config, "scsi:5", scsi_devices, nullptr, false);
	NSCSI_CONNECTOR(config, "scsi:6", scsi_devices, nullptr, false);
	NSCSI_CONNECTOR(config, "scsi:7", scsi_devices, nullptr, false);

	SEEQ8003(config, m_eth);
	m_eth->out_int_cb().set(m_hpc, FUNC(hpc1_device::write_int));
	m_eth->out_rxrdy_cb().set(m_hpc, FUNC(hpc1_device::write_drq<1>));
	m_hpc->dma_r_cb<1>().set(m_eth, FUNC(seeq8003_device::fifo_r));
	m_hpc->dma_w_cb<1>().set(m_eth, FUNC(seeq8003_device::fifo_w));

	// 24.576MHz
	// 22.5792MHz
	// 3.6720MHz
	input_merger_any_high_device &scc_irq(INPUT_MERGER_ANY_HIGH(config, "scc_irq"));
	scc_irq.output_handler().set(m_int, FUNC(sgi_int2_device::lio0_w<sgi_int2_device::LIO0_DUART>));

	// duart 0: keyboard/mouse ports
	SCC85C30(config, m_scc[0], 10_MHz_XTAL);
	m_scc[0]->configure_channels(3'686'400, 0, 3'686'400, 0);
	m_scc[0]->out_int_callback().set(scc_irq, FUNC(input_merger_any_high_device::in_w<0>));

	// the HLE keyboard by default, as on the IP20 ("keyboard_8031" runs the
	// keyboard's own firmware)
	sgi_kbd_port_device &kbd_port(SGI_KBD_PORT(config, "keyboard_port", indigo_sgi_kbd_devices, "keyboard"));
	rs232_port_device &mouse_port(RS232_PORT(config, "mouse_port"));
	mouse_port.option_set("mouse", SGI_HLE_SERIAL_MOUSE);
	m_scc[0]->out_txda_callback().set(kbd_port, FUNC(sgi_kbd_port_device::write_txd));
	kbd_port.rxd_handler().set(m_scc[0], FUNC(scc85c30_device::rxa_w));
	mouse_port.rxd_handler().set(m_scc[0], FUNC(scc85c30_device::rxb_w));

	// duart 1: serial ports
	SCC85C30(config, m_scc[1], 10_MHz_XTAL);
	// IRIX writes bursts faster than 9600 baud drains (channel B is the
	// serial console), so keep the bytes the real FIFOs would drop on
	// overrun, on both ports
	m_scc[1]->set_overflow_queue(0, true);
	m_scc[1]->set_overflow_queue(1, true);
	m_scc[1]->configure_channels(3'686'400, 0, 3'686'400, 0);
	m_scc[1]->out_int_callback().set(scc_irq, FUNC(input_merger_any_high_device::in_w<1>));

	// the board inverts the modem lines (RTS, DTR, CTS, DCD) between the SCC
	// and the connectors; IRIX's driver expects that
	rs232_port_device &rs232a(RS232_PORT(config, "rs232a", default_rs232_devices, nullptr));
	rs232_port_device &rs232b(RS232_PORT(config, "rs232b", default_rs232_devices, nullptr));
	m_scc[1]->out_txda_callback().set(rs232a, FUNC(rs232_port_device::write_txd));
	m_scc[1]->out_dtra_callback().set(rs232a, FUNC(rs232_port_device::write_dtr)).invert();
	m_scc[1]->out_rtsa_callback().set(rs232a, FUNC(rs232_port_device::write_rts)).invert();
	m_scc[1]->out_txdb_callback().set(rs232b, FUNC(rs232_port_device::write_txd));
	m_scc[1]->out_dtrb_callback().set(rs232b, FUNC(rs232_port_device::write_dtr)).invert();
	m_scc[1]->out_rtsb_callback().set(rs232b, FUNC(rs232_port_device::write_rts)).invert();
	rs232a.cts_handler().set(m_scc[1], FUNC(scc85c30_device::ctsa_w)).invert();
	rs232a.dcd_handler().set(m_scc[1], FUNC(scc85c30_device::dcda_w)).invert();
	rs232a.rxd_handler().set(m_scc[1], FUNC(scc85c30_device::rxa_w));
	rs232b.cts_handler().set(m_scc[1], FUNC(scc85c30_device::ctsb_w)).invert();
	rs232b.dcd_handler().set(m_scc[1], FUNC(scc85c30_device::dcdb_w)).invert();
	rs232b.rxd_handler().set(m_scc[1], FUNC(scc85c30_device::rxb_w));

	// duart 2: "Apple" RS-422 serial ports (4D/PI only)
	SCC85C30(config, m_scc[2], 10_MHz_XTAL); // Z8513010VSC ESCC
	m_scc[2]->configure_channels(3'686'400, 0, 3'686'400, 0);
	m_scc[2]->out_int_callback().set(scc_irq, FUNC(input_merger_any_high_device::in_w<2>));

	DSP56001(config, m_dsp, 20_MHz_XTAL);
	m_dsp->set_mode(2); // reset at P:$E000
	m_dsp->set_addrmap(AS_PROGRAM, &ip12_state::dsp_p_map);
	m_dsp->set_addrmap(AS_DATA, &ip12_state::dsp_x_map);
	m_dsp->set_addrmap(AS_IO, &ip12_state::dsp_y_map);
	m_dsp->portb_r().set(FUNC(ip12_state::audio_portb_r));
	m_dsp->portb_w().set(FUNC(ip12_state::audio_portb_w));
	m_dsp->ssi_tx().set(FUNC(ip12_state::audio_ssi_tx));
	m_dsp->ssi_rx().set(FUNC(ip12_state::audio_ssi_rx));

	SPEAKER(config, "speaker", 2).front();
	DAC_16BIT_R2R_TWOS_COMPLEMENT(config, m_dac[0], 0).add_route(ALL_OUTPUTS, "speaker", 1.0, 0);
	DAC_16BIT_R2R_TWOS_COMPLEMENT(config, m_dac[1], 0).add_route(ALL_OUTPUTS, "speaker", 1.0, 1);

	// the audio board's stereo input (microphone or line in)
	SGI_AUDIO_INPUT(config, m_adc);
	microphone_device &mic(MICROPHONE(config, "mic", 2));
	mic.front();
	mic.add_route(0, m_adc, 1.0, 0);
	mic.add_route(1, m_adc, 1.0, 1);

}

// The 4D/30 and 4D/35 NVRAM as their PROM initializes it, with an Ethernet
// address in place of the blank ff:ff:ff:ff:ff:ff (the layout and the
// reason are the Indigo's: see indigo_nvram).
static const u16 pi4d3x_nvram[] =
{
	0x6321, 0x3139, 0x322e, 0x302e, 0x322e, 0x3100, 0x0000, 0x0000,
	0x0000, 0x3936, 0x3030, 0x0031, 0x3230, 0x3000, 0x6700, 0x0000,
	0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x00ff,
	0xff71, 0x3000, 0x646b, 0x7363, 0x2830, 0x2c31, 0x2c38, 0x2973,
	0x6173, 0x6800, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
	0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
	0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
	0x0000, 0x0000, 0x0000, 0x0031, 0x3238, 0x0800, 0x6912, 0x3459,
	0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff,
	0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff,
	0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff,
	0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff,
	0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff,
	0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff,
	0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff,
	0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff,
};

void ip12_state::pi4d3x(machine_config &config)
{
	// IRIX 5.3 idle(), at the same address as in the Indigo kernel
	m_cpu->set_idle_branch(0x80015ac8, 0x1560fff2);

	ip12(config);
	config.set_default_layout(layout_sgi_status5x4);

	m_pic->set_input_default(DEVICE_INPUT_DEFAULTS_NAME(pi4d3x_pic1));
	// a 4D/35's hinv and gfxinfo report PIC revision 1.5
	m_pic->set_revision(2);
	m_nvram->default_data(pi4d3x_nvram, sizeof(pi4d3x_nvram));

	// GR1 graphics: FIFO full, geometry engine and vertical retrace on the
	// INT2 inputs named for them
	SGI_GR1(config, m_gr1);
	m_gr1->out_vblank().set(FUNC(ip12_state::vblank_w));
	m_gr1->out_vblank().append(m_int, FUNC(sgi_int2_device::vrstat_w));
	m_gr1->out_int().set(m_int, FUNC(sgi_int2_device::lio0_w<sgi_int2_device::LIO0_GIO1>));
	m_gr1->out_int_fifo().set(m_int, FUNC(sgi_int2_device::lio0_w<sgi_int2_device::LIO0_GIO0>));
	m_pic->grreset().set(m_gr1, FUNC(sgi_gr1_device::reset_w));

	// graphics dma between memory and the GE
	m_pic->gdma_out().set(m_gr1, FUNC(sgi_gr1_device::dma_w));
	m_pic->gdma_full().set(m_gr1, FUNC(sgi_gr1_device::dma_full_r));
	m_gr1->out_dma().set(m_pic, FUNC(sgi_pic1_device::gdma_w));
	m_gr1->dma_ready().set(m_pic, FUNC(sgi_pic1_device::gdma_ready_r));
	m_gr1->out_dma_drq().set(m_pic, FUNC(sgi_pic1_device::gdma_drq_w));

	// serial ports 3 and 4: as ports 1 and 2, keep the bytes IRIX's bursts
	// would overrun
	m_scc[2]->set_overflow_queue(0, true);
	m_scc[2]->set_overflow_queue(1, true);

	// serial port 4 (IRIX's ttyd4: channel A; as on the second chip,
	// channel B is the lower-numbered port)
	// FIXME: HSKO/HSKI/GPI
	rs232_port_device &rs232c(RS232_PORT(config, "rs232c", default_rs232_devices, nullptr));
	m_scc[2]->out_txda_callback().set(rs232c, FUNC(rs232_port_device::write_txd));
	rs232c.rxd_handler().set(m_scc[2], FUNC(z80scc_device::rxa_w));

	// serial port 3 (ttyd3: channel B)
	// FIXME: HSKO/HSKI/GPI
	rs232_port_device &rs232d(RS232_PORT(config, "rs232d", default_rs232_devices, nullptr));
	m_scc[2]->out_txdb_callback().set(rs232d, FUNC(rs232_port_device::write_txd));
	rs232d.rxd_handler().set(m_scc[2], FUNC(z80scc_device::rxb_w));
}

// The Indigo's NVRAM as its PROM initializes it (autoboot, console on the
// screen, the PROM's other defaults), with an Ethernet address in place of
// the blank ff:ff:ff:ff:ff:ff it leaves. The address is set at the factory
// on a real board, and this PROM has no command to set it, so without it
// IRIX's networking has nothing to work with. 16-bit words as the 93C56
// holds them: the first byte of each pair is the high half.
static const u16 indigo_nvram[] =
{
	0x6323, 0x3139, 0x322e, 0x302e, 0x322e, 0x3100, 0x0000, 0x0000,
	0x0000, 0x3936, 0x3030, 0x0031, 0x3230, 0x3000, 0x6700, 0x0000,
	0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0064,
	0xff46, 0x3000, 0x646b, 0x7363, 0x2830, 0x2c31, 0x2c38, 0x2973,
	0x6173, 0x6800, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
	0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
	0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
	0x0000, 0x0000, 0x0000, 0x0031, 0x3238, 0x0800, 0x6912, 0x3458,
	0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff,
	0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff,
	0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff,
	0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff,
	0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff,
	0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff,
	0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff,
	0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff, 0xffff,
};

void ip12_state::indigo(machine_config &config)
{
	R3000A(config, m_cpu, 66.0_MHz_XTAL / 2, 32768, 32768);
	m_cpu->set_addrmap(AS_PROGRAM, &ip12_state::indigo_map);
	// FIXME: route fpu interrupt via int2
	m_cpu->set_fpu(r3000a_device::MIPS_R3010A, INPUT_LINE_IRQ0);
	// IRIX 5.3 idle(): bnez t3 back to the top of its spin on the
	// per-CPU idle flag, cleared by the interrupt that makes work runnable
	m_cpu->set_idle_branch(0x80015ac8, 0x1560fff2);

	ip12(config);
	config.set_default_layout(layout_sgi_status4x3);

	SGI_LG1(config, m_gfx);
	m_gfx->write_vblank().set(FUNC(ip12_state::vblank_w));

	m_pic->set_input_default(DEVICE_INPUT_DEFAULTS_NAME(indigo_pic1));
	m_nvram->default_data(indigo_nvram, sizeof(indigo_nvram));

	m_brdrev = 0x8000;
}

// an Indigo with Express graphics (GR2) in place of LG1
void ip12_state::indigoe(machine_config &config)
{
	R3000A(config, m_cpu, 66.0_MHz_XTAL / 2, 32768, 32768);
	m_cpu->set_addrmap(AS_PROGRAM, &ip12_state::indigoe_map);
	// FIXME: route fpu interrupt via int2
	m_cpu->set_fpu(r3000a_device::MIPS_R3010A, INPUT_LINE_IRQ0);
	m_cpu->set_idle_branch(0x80015ac8, 0x1560fff2);

	ip12(config);
	config.set_default_layout(layout_sgi_status5x4); // 1280x1024

	SGI_GR2(config, m_gr2);
	m_gr2->write_vblank().set(FUNC(ip12_state::vblank_w));
	// the GR2 PROM code waits for retrace edges in VRSTAT
	m_gr2->write_vblank().append(m_int, FUNC(sgi_int2_device::vrstat_w));
	// FIFO full, as GR1's
	m_gr2->write_fifo().set(m_int, FUNC(sgi_int2_device::lio0_w<sgi_int2_device::LIO0_GIO0>));

	m_pic->set_input_default(DEVICE_INPUT_DEFAULTS_NAME(indigo_pic1));
	m_nvram->default_data(indigo_nvram, sizeof(indigo_nvram));

	m_brdrev = 0x8000;
}

void ip12_state::pi4d30(machine_config &config)
{
	R3000A(config, m_cpu, 30_MHz_XTAL, 65536, 65536);
	m_cpu->set_addrmap(AS_PROGRAM, &ip12_state::pi4d3x_map);
	// FIXME: route fpu interrupt via int2
	m_cpu->set_fpu(r3000a_device::MIPS_R3010A, INPUT_LINE_IRQ0);

	pi4d3x(config);

	m_brdrev = 0x0000;
}

void ip12_state::pi4d35(machine_config &config)
{
	R3000A(config, m_cpu, 36_MHz_XTAL, 65536, 65536);
	m_cpu->set_addrmap(AS_PROGRAM, &ip12_state::pi4d3x_map);
	// FIXME: route fpu interrupt via int2
	// 4D/35s report an R3010A revision 4.0
	m_cpu->set_fpu(r3000a_device::MIPS_R3010Av4, INPUT_LINE_IRQ0);

	pi4d3x(config);

	// FIXME: higher revisions fail scsi power fuse diagnostic
	m_brdrev = 0x0000;
}

ROM_START(indigo)
	ROM_REGION32_BE(0x40000, "prom", 0) // Am27C2048 128Kx16

	// dumped over serial connection from boot monitor and swapped
	ROM_SYSTEM_BIOS(0, "401-rev-c", "SGI Version 4.0.1 Rev C LG1/GR2, Jul 9, 1992")
	ROMX_LOAD("ip12prom.070-8088-xxx.u56", 0x000000, 0x040000, CRC(25ca912f) SHA1(94b3753d659bfe50b914445cef41290122f43880), ROM_GROUPWORD | ROM_REVERSE | ROM_BIOS(0))

	// dumped with EPROM programmer
	ROM_SYSTEM_BIOS(1, "401-rev-d", "SGI Version 4.0.1 Rev D LG1/GR2, Mar 24, 1992")
	ROMX_LOAD("ip12prom.070-8088-002.u56", 0x000000, 0x040000, CRC(ea4329ef) SHA1(b7d67d0e30ae8836892f7170dd4757732a0a3fd6), ROM_GROUPWORD | ROM_REVERSE | ROM_BIOS(1))

	ROM_SYSTEM_BIOS(2, "sni", "SGI Version 4.0.1 Rev C LG1/GR2,  Feb 14, 1992")
	ROMX_LOAD("070-8088-001__a.u56", 0x000000, 0x040000, CRC(40eae7a0) SHA1(d60ef74cf04a16d9dad6b9594a66724d944b1208), ROM_GROUPWORD | ROM_REVERSE | ROM_BIOS(2))
ROM_END

// the Express Indigo has the Indigo's PROM
#define rom_indigoe rom_indigo

ROM_START(pi4d30)
	ROM_REGION32_BE(0x80000, "prom", 0)
	ROM_SYSTEM_BIOS(0, "4.0.1c", "SGI Version 4.0.1 Rev C GR1/GR2/LG1,  Feb 14, 1992")
	ROMX_LOAD("ip14prom.bin", 0x000000, 0x080000, NO_DUMP, ROM_BIOS(0))
ROM_END

ROM_START(pi4d35)
	ROM_REGION32_BE(0x80000, "prom", 0) // TC574096D-120 (262,144x16-bit EEPROM)

	// Rev C carries the GE5 microcode its GR1 console needs; Rev D, a later
	// 256KiB build, dropped it and drives only LG1 and GR2 ("cannot open
	// console gfx(0)" with GR1), and 4.0 Rev A has GR1 and LG1 but no GR2
	ROM_DEFAULT_BIOS("4.0.1c")

	ROM_SYSTEM_BIOS(0, "4.0.1d", "SGI Version 4.0.1 Rev D LG1/GR2,  Mar 24, 1992")
	ROMX_LOAD("ip12prom.002be.u61", 0x000000, 0x040000, CRC(d35f105c) SHA1(3d08dfb961d7512bd8ed41cb6e01e89d14134f09), ROM_BIOS(0))

	ROM_SYSTEM_BIOS(1, "4.0.1c", "SGI Version 4.0.1 Rev C GR1/GR2/LG1,  Feb 14, 1992")
	ROMX_LOAD("ip12prom.070-8086-002.u61", 0x000000, 0x080000, CRC(543cfc3f) SHA1(a7331876f11bff40c960f822923503eca17191c5), ROM_BIOS(1))

	ROM_SYSTEM_BIOS(2, "4.0a", "SGI Version 4.0 Rev A IP12,  Aug 22, 1991")
	ROMX_LOAD("ip12prom.070-8045-002.u61", 0x000000, 0x040000, CRC(fe999bae) SHA1(eb054c365a6e018be3b9ae44169c0ffc6447c6f0), ROM_BIOS(2))
ROM_END

} // anonymous namespace

//   YEAR  NAME     PARENT  COMPAT  MACHINE  INPUT  CLASS       INIT        COMPANY             FULLNAME               FLAGS
COMP(1991, pi4d30,  0,      0,      pi4d30,  0,     ip12_state, empty_init, "Silicon Graphics", "Personal IRIS 4D/30", MACHINE_NO_SOUND | MACHINE_IMPERFECT_GRAPHICS)
COMP(1991, pi4d35,  0,      0,      pi4d35,  0,     ip12_state, empty_init, "Silicon Graphics", "Personal IRIS 4D/35", MACHINE_SUPPORTS_SAVE)
COMP(1991, indigo,  0,      0,      indigo,  0,     ip12_state, empty_init, "Silicon Graphics", "IRIS Indigo",         MACHINE_SUPPORTS_SAVE)
COMP(1991, indigoe, indigo, 0,      indigoe, 0,     ip12_state, empty_init, "Silicon Graphics", "IRIS Indigo (Express graphics)", MACHINE_NOT_WORKING)
