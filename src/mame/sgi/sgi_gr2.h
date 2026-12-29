// license:BSD-3-Clause
// copyright-holders:blythe

#ifndef MAME_SGI_SGI_GR2_H
#define MAME_SGI_SGI_GR2_H

#pragma once

#include "vc1.h"

#include "renderdamage.h"
#include "screen.h"

#include <deque>

/*
 * SGI GR2 (Express) graphics: the XS, XS24 and Elan boards of the IRIS
 * Indigo. The HQ2 command engine takes tokens from the graphics FIFO and,
 * with its GE sequencer, drives one or four GE7 geometry engines (SIMD,
 * one microcode); the RE3 raster engine draws into the frame buffer, and
 * the VC1, XMAP5s and Bt457/Bt479 DACs display it.
 */
class sgi_gr2_device
	: public device_t
{
public:
	// the board options, one of which set_board() chooses
	enum board : u8
	{
		BOARD_XS = 0,    // one GE7, 8 bitplanes
		BOARD_XS24 = 1,  // one GE7, 24 bitplanes
		BOARD_XS24Z = 2, // one GE7, 24 bitplanes, Z buffer
		BOARD_ELAN = 3,  // four GE7s, 24 bitplanes, Z buffer
		BOARD_XZ = 4,    // two GE7s, 24 bitplanes, Z buffer
		BOARD_XSZ = 5,   // one GE7, 8 bitplanes, Z buffer
		BOARD_EXTREME = 6, // eight GE7s, two RE3s (even and odd lines), 24 bitplanes, Z buffer
	};

	sgi_gr2_device(machine_config const &mconfig, char const *tag, device_t *owner, u32 clock = 0);

	void set_board(unsigned board) { m_board = board; }
	void set_revision(unsigned revision) { m_revision = revision; } // 3 the Indigo's boards, from 4 the Indigo2's

	auto write_vblank() { return m_vblank_cb.bind(); }
	auto write_fifo() { return m_fifo_cb.bind(); } // FIFO at its high-water mark

	void map(address_map &map) ATTR_COLD;

protected:
	virtual void device_add_mconfig(machine_config &config) override ATTR_COLD;
	virtual ioport_constructor device_input_ports() const override ATTR_COLD;
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;
	virtual void device_pre_save() override ATTR_COLD;
	virtual void device_post_load() override ATTR_COLD;

private:
	// one GE7's internal state (RAM0 is in m_ram0, visible to the host)
	struct ge7_state
	{
		u32 reg[16];
		u32 ram1[32];
		u32 ram2[32];
		u32 base, ptr;     // shared-RAM base and pointer
		u32 bus;           // internal bus (shared-RAM read data)
		u32 prev_bus;      // the bus in the previous word
		u32 out, mout;     // ALU and multiplier results of the previous word
		u32 o;             // output register O
		u32 o_next;        // O after the next word, when o_load
		bool o_load;
		// what each of the last two words leaves for the conditions and the
		// sort latches, which see the word two before ([0])
		struct stage
		{
			u8 flags = 0;      // N, Z, P, MN, MZ
			u8 slot = 0;       // the RAM0 slot register after it
			bool pass = false; // a pass (FPASSA/FPASSB)
			bool ra0op = false; // it read a RAM0 operand
		} pipe[2];
		u32 gbus[2];       // GE-bus data driven in the last two words
		u8 sort_mode, qsam, tsam;
		bool qsort = false, tsort = false; // sort controls: D90 quad selected, D91 triangle toggled on
		std::vector<bool> tsort_stack;   // the triangle-sort latch of each call level
		std::vector<u32> ptr_stack;      // the shared-RAM pointer at each call
		int tsort_restore = -1;          // the caller's latch, back after a return's delay slot
		bool annul_ret = false;     // ctl b: the return address's conditional call is not taken
		bool annul = false;
		bool entry = false;         // the first word of a dispatched routine
		u8 vswap, vbase;            // triangle sort: RAM0 slot pair toggle, slot the compares read
		bool vbase_op = false;      // the latched compare read a RAM0 operand
		u8 ra0slot;                 // slot of the last RAM0 access
		u32 mflags;                 // mode flags (special functions 0x79/0x7a)
		u32 cflags = 0;             // condition-flag register (conditions 0x20-0x3f)
		u32 sflags = 0;             // slot-status register (conditions 0x40-0x5f)
		u8 cor = 0, cand = 0x3f;    // clip outcodes since the last clear: OR and AND over the vertices
		u8 ccv = 0, ccn = 0;        // outcode bits of the current vertex, latches so far
		bool cancel_latch = false;  // the condition a special function 0x60-0x6b latched
		bool cancel = false;        // applied by 0x7d: this GE's RE3 commands are cancelled
		std::vector<std::tuple<u8, u8, u32>> deferred; // GE-bus receives held to the end (RAM 1/2, address, data)
		int ram0_wa = -1;  // RAM0 write in the pipeline: address, value
		u32 ram0_wv = 0;
		int ram0_wreg = -1; // its flag register (0x7b write: RAM0 address), else -1
		// several GEs: the offset of this GE's shared-RAM stores in a
		// per-GE section
		int secoff = 0;
		bool insec = false;           // between sequencer controls e and f
		std::vector<u16> stack;       // its return addresses in the pass
		// its RE3 writes in a several-GE pass: register (or RE3_DMA_WORD
		// for a funnel word), data
		std::vector<std::pair<u16, u32>> re3buf;
	};

	// a GE7 microword with its fields extracted
	struct ge7_word
	{
		enum : u8 { RX1 = 1, RX2 = 2, OLOAD = 4, OMPY = 8, REGBUS = 16, RE3 = 32, REGST = 64, D83 = 128 };

		u16 addr;
		u8 ctl, mem;
		u8 aluop, alua, alub, alua_reg, alub_reg;
		u8 mpyop, mpya, mpyb, mpya_reg, mpyb_reg;
		u8 sel, sort, ram0a, ram1a, ram2a;
		u8 d58;
		u8 regwe, regw, drive, ram0we, ram1we, ram2we;
		u8 re3_group, re3_reg, store_reg;
		u8 flags;
		// what the word does, worked out once at decode (enum ge7_plan)
		u16 plan;
		// the ALU A, ALU B, multiplier A and multiplier B operands: where
		// each comes from (enum ge7_opnd) and its offset, a byte offset into
		// the GE state or a RAM0 address
		u8 opdesc[4];
		u16 opoff[4];
	};

	// an operand source as decoded: bits 0-1 the kind, bits 4-6 the sort
	// modes (0-2) under which the operand is remapped and needs the
	// general path
	enum ge7_opnd : u8
	{
		OP_STATE = 0, // a u32 in the GE state at the offset
		OP_RAM0  = 1, // RAM0 at the address
		OP_ZERO  = 2, // the constant 0 (an undriven bus on ALU B)
		OP_SLOW  = 3, // the general path only
		OP_SORT1 = 1 << 5,
		OP_SORT2 = 1 << 6,
		OP_ALLSORT = 7 << 4
	};

	// the parts of a GE7 word that depend on the word alone
	enum ge7_plan : u16
	{
		P_MEMRD   = 1 << 0,  // shared RAM onto the internal bus
		P_COND    = 1 << 1,  // a conditional jump or call
		P_SPF     = 1 << 2,  // a sort-hardware special function
		P_RA0SLOT = 1 << 3,  // sets the RAM0 slot register
		P_UNCOND  = 1 << 4,  // an unconditional transfer (ends an annul)
		P_SORTCTL = 1 << 5,  // a sort control (D90/D91)
		P_PTRSTEP = 1 << 6,  // the pointer update of the memory code applies
		P_FLOATOP = 1 << 7,  // a float ALU op (Z from the magnitude)
		P_PASS    = 1 << 8,  // FPASSA/FPASSB
		P_RA0OP   = 1 << 9,  // an ALU operand from RAM0
		P_A2      = 1 << 10, // ALU A is the constant 2.0
		P_B2      = 1 << 11, // ALU B is the constant 2.0
		P_PTRBASE = 1 << 12, // can change a GE's pointer or base
		P_UNK     = 1 << 14, // a case ge_exec has no model for (ge_unhandled)
		P_PLAIN   = 1 << 13  // none of: a transfer, condition, sort, receive,
		                     // RE3 write, shared-RAM store or pointer move
	};

#ifdef MAME_SGI_RENDER_DIRTY_RECTS
	u32 screen_update(screen_device &screen, bitmap_rgb32 &bitmap, rectangle const &cliprect, render_dirty_rects &dirty);
#else
	u32 screen_update(screen_device &screen, bitmap_rgb32 &bitmap, rectangle const &cliprect);
#endif
	rgb_t xmap_pixel(u32 mode, u32 p, rgb_t const *ci) const;
	static u32 xmap_value(u32 mode, u32 p);

	// host access
	u32 fifo_r(offs_t offset);
	void fifo_w(offs_t offset, u32 data);
	u32 hqucode_r(offs_t offset);
	void hqucode_w(offs_t offset, u32 data, u32 mem_mask);
	u32 ge_r(offs_t offset);
	void ge_w(offs_t offset, u32 data, u32 mem_mask);
	u32 hq_r(offs_t offset);
	void hq_w(offs_t offset, u32 data, u32 mem_mask);
	u32 shram_r(offs_t offset);
	void shram_w(offs_t offset, u32 data, u32 mem_mask);
	void shram_log_flush();
	u32 bdvers_r(offs_t offset);
	void bdvers_w(offs_t offset, u32 data);
	void update_timing();
	u32 synth_clock() const;
	u32 pixel_clock() const;
	u32 dac_r(offs_t offset);
	void dac_w(offs_t offset, u32 data, u32 mem_mask);
	u32 xmap_r(offs_t offset);
	void xmap_w(offs_t offset, u32 data, u32 mem_mask);
	u32 misc_r(offs_t offset);
	void misc_w(offs_t offset, u32 data, u32 mem_mask);

	// HQ2 command engine, GE7s and RE3
	void hq_run();
	void hq_token_end();
	void hq_slot_status(u32 w);
	void ge_decode(unsigned pc);
	void ge_resume();
	void ge_tsort_restore(ge7_state &g);
	static constexpr u16 RE3_DMA_WORD = 0xffff; // a funnel word in a GE's RE3 buffer
	static constexpr u16 RE3_CANCELLED = 0xfffe; // a cancelled command there
	void ge_pass(u8 const *order, unsigned n, u16 pc);
	void ge_pass_loop();
	void ge_pass_end();
	u32 ge_drive(unsigned ge, ge7_word const &w) const;
	void ge_idle_rx(unsigned ge, ge7_word const &w);
	bool ge_drives(unsigned ge) const { return m_pass_drv < 0 || m_pass_drv == int(ge); }
	void ge_re3(unsigned ge, u16 reg, u32 data);
	void ge_re3_drain();
	u32 ge_rx(unsigned ge, bool ram1, unsigned adr, u32 rx, unsigned up);
	void hq_written(u8 mask, bool all);
	void hq_padded(u8 mask, bool on);
	bool hq_start_armed();
	void hq_dispatch(u16 pc);
	void hq_go(u32 w);
	void hq_launch(u8 const *order, unsigned n, bool go, bool consume);
	static bool hq_listed(u8 const *list, unsigned n, u8 ge) { return std::find(list, list + n, ge) != list + n; }
	void hq_run_tokens();
	void ge_time(size_t taken);
	void fifo_irq_update();
	unsigned fifo_count();
	TIMER_CALLBACK_MEMBER(seq_done);
	void hq_rotator(u32 w);
	u8 hq_targets(u32 w) const { return BIT(w, 14) ? u8((1U << ges()) - 1) : u8(1U << m_hq_rot); }
	void hq_ram0_write(u8 mask, unsigned a, u32 v);
	template <bool Plain> int ge_exec(ge7_word const &w, unsigned ge, u16 pc, u16 &target);
	int ge_step(ge7_word const &word, unsigned ge, u16 pc, u16 &target);
	void ge_step_all(ge7_word const &word, u16 pc, int *act, u16 *tgt);
	void re3_write(unsigned reg, u32 data);
	void re3_fill_fixed(u32 color);
	double re3_depth(unsigned hi) const;
	u32 re3_state_word(int x) const;
	bool re3_depth_test() const { return has_zbuffer() && BIT(m_re3[RE3_ZMODE], RE3_ZMODE_ENABLE) && BIT(m_re3[RE3_MODE], RE3_MODE_PIXEL); }
	void re3_triangle();
	void hq_slot(u32 w);
	unsigned hq_slot_base() const;
	u32 re3_colour() const;
	u32 re3_colour(int x, int y) const;
	u32 re3_rgb(u32 r, u32 g, u32 b, int x, int y) const;
	u32 re3_rgb_pixel(u32 r, u32 g, u32 b, int x, int y) const;
	// the IRIX HQ2 microcode is loaded (its first attribute routine is at
	// 0x304): the PROM's and the diagnostics' drawing take other RE3 paths
	// the caller description for a log line, built only when a log is open
	std::string log_context() const { return machine().allow_logging() ? machine().describe_context() : std::string(); }
	void ge_flush(unsigned ge);
	void hq_flag_write(u8 mask, unsigned dst, u32 v);
	u32 *ge_flag_reg(ge7_state &g, unsigned ram0a);
	void ge_ram0_commit(ge7_state &g, u32 *ram0);
	void ge_ram0_land(unsigned ge);
	std::string ge_unhandled(ge7_word const &w) const;
	void ge_unhandled_run(unsigned ge, u16 pc);
	void ge_unhandled_list();
	void re3_pattern_fixed(u32 bits);
	void re3_image_fixed(u32 pixels);
	void re3_line_fixed();
	void re3_gl_line(bool trig_minor = false, u32 trig = 0);
	void re3_aa_pair(int major, double m, bool xmajor, u32 const *shade = nullptr);
	void re3_shaded_put(u32 &px, u32 const *v, int x, int y);
	void re3_gl_plot(int x, int y);
	void re3_unpack(u32 px, u32 &r, u32 &g, u32 &b) const;
	u32 re3_blend(const u32 &px, u32 src) const;
	void re3_data_word(u32 data);
	void re3_command(u32 data);
	void re3_cancelled();
	void ge_re3_out(u16 reg, u32 data);
	void re3_put(u32 &px, u32 src);
	void re3_put_pixel(u32 &px, u32 src);
	u32 re3_dma_word(u32 data);
	u32 re3_dma(u32 data, bool write = true);
	int re3_dma_x0() const;
	unsigned re3_zoom() const;
	u32 re3_dma_pixel(u32 data, bool write);
	u32 re3_pack_abgr(u32 p) const;
	u32 re3_abgr_pixel(u32 p) const;

	// a pixel in the 8-bitplane board's formats (8-bit RGB or colour index,
	// or 4 bits a buffer): any pixel there, and on a 24-bitplane board a
	// pixel size (RE3 3.03 bits 11-10) below 2, its low 8 bits
	bool pixel8() const { return planes8() || (BIT(m_re3[RE3_MODE], RE3_MODE_PIX8, 2) < 2 && !BIT(m_re3[RE3_MODE], RE3_MODE_PIX24)); }
	// an RGB pixel of 4 bits a buffer (red, green 2 bits, blue): a
	// double-buffered window in those formats, RE3 3.03 bit 10 clear
	bool rgb4() const { return pixel8() && !BIT(m_re3[RE3_MODE], RE3_MODE_PIX8); }
	// an RGB pixel of 12 bits a buffer (green in bits 3-0, red 7-4, blue
	// 11-8; buffer 1 in bits 23-12): a double-buffered RGB window on a
	// 24-bitplane board, RE3 3.03 pixel size (bits 11-10) 2
	bool rgb12() const { return !planes8() && !BIT(m_re3[RE3_MODE], RE3_MODE_CI) && BIT(m_re3[RE3_MODE], RE3_MODE_PIX8, 2) == 2; }
	// a 24-bit RGB pixel (red bits 7-0, green 15-8, blue 23-16, as the X
	// server's 24-plane TrueColor visuals): a single-buffered RGB window on
	// a 24-bitplane board, RE3 3.03 bit 12 (GL's drawmode field 4)
	bool rgb24() const { return !planes8() && !BIT(m_re3[RE3_MODE], RE3_MODE_CI) && BIT(m_re3[RE3_MODE], RE3_MODE_PIX24); }
	// a 12-bit colour index pixel, one a buffer (buffer 1 in bits 23-12): a
	// colour index window on a 24-bitplane board, RE3 3.03 pixel size 2; an
	// index is written into both buffers, the write mask picking one
	bool ci12() const { return !planes8() && BIT(m_re3[RE3_MODE], RE3_MODE_CI) && BIT(m_re3[RE3_MODE], RE3_MODE_PIX8, 2) == 2; }
	u32 re3_ci(u32 v, int x, int y) const;
	u32 ci_pixel(u32 index) const { return ci12() ? (index & 0xfff) | (index & 0xfff) << 12 : index; }
	// the stipple RAM is loaded like a pattern, with 3.07 bits 1-0 = 3
	bool re3_stipple_load() const { return BIT(m_re3[RE3_XFERMODE], RE3_XFERMODE_STIPLOAD, 2) == 3; }
	// the stipple bit of frame-buffer pixel (x, row), the row counted from the
	// bottom; the RAM is screen-aligned (the GE rotates the GL pattern by the
	// window's origin), the most significant bit of each half the leftmost
	bool re3_stipple_bit(int x, int row) const
	{
		unsigned const y = unsigned(1023 - row) & 31;
		return BIT(m_re3_stipple[(y >> 1) | (x & 16)], (y & 1) * 16 + 15 - (x & 15));
	}
	bool planes8() const { return m_board == BOARD_XS || m_board == BOARD_XSZ; }
		unsigned ges() const { return (m_board == BOARD_EXTREME) ? 8 : (m_board == BOARD_ELAN) ? 4 : (m_board == BOARD_XZ) ? 2 : 1; }

	required_device<screen_device> m_screen;
	required_device<sgi_vc1_device> m_vc1;
	required_ioport m_config;
	devcb_write_line m_vblank_cb;
	devcb_write_line m_fifo_cb;
	bool m_fifo_irq = false;
	bool m_fin2_req = false;          // control bit 0 seen in this routine
	bool m_fin2_pass = false;         // finish flag 2 at the pass end
	emu_timer *m_seq_timer = nullptr;
	attotime m_seq_busy;              // the GE sequencer is busy until then
	attotime m_seq_tok;               // when the HQ takes the current token
	u64 m_seq_words = 0;              // words run, not yet timed
	std::deque<attotime> m_seq_leave; // when the FIFO words taken leave the FIFO

	u8 m_board;
	u8 m_revision = 3;

	std::unique_ptr<u32[]> m_shram;   // shared data RAM, 32K words
	std::unique_ptr<u32[]> m_tmem;    // GE addresses 0x8000-0xffff: tile memory
	// a GE memory word: shared RAM below 0x8000, tile memory above
	// GE shared-RAM access; the context window (a slot's size from
	// 0x6422, where the IRIX microcode addresses the current context) maps
	// to the current context's slot
	u32 &ge_mem(u32 a)
	{
		a &= 0xffff;
		if (a >= CTX_WINDOW && a < CTX_WINDOW + CTX_SLOT)
			a = (a - CTX_WINDOW + m_ctx_base) & 0xffff;
		return (a < 0x8000) ? m_shram[a] : m_tmem[a & 0x7fff];
	}
	static constexpr u32 CTX_WINDOW = 0x6422;
	static constexpr u32 CTX_SLOT = 0x488;
	u32 m_ctx_base = CTX_WINDOW;      // the current context's slot
	unsigned m_fifo_conv = 0;          // words of the element being converted
	unsigned m_fifo_conv_kind = 0;     // its conversion kind
	void fifo_convert(u16 token, u32 data);
	std::unique_ptr<u32[]> m_hqucode; // HQ2 microcode, 24-bit words
	std::unique_ptr<u32[]> m_ram0;    // per GE7: RAM0, 256 words
	// GE7 microcode, 103 bits per word: the datapath part D[102:0] in four
	// words (as RAM0 0xf8-0xfb present it, low word first) and the
	// sequencer part S[25:0] that HQ2 keeps
	std::unique_ptr<u32[]> m_geucode;
	std::vector<bool> m_ge_unk_seen; // unhandled words already reported running
	std::vector<bool> m_ge_unk_new;  // words loaded since the last dispatch
	bool m_ge_unk_pending = false;
	std::unique_ptr<ge7_word[]> m_gedecode;

	u32 m_hq[0x48];                   // HQ2 registers 0x6a000-0x6a11f
	std::deque<std::pair<u16, u32>> m_fifo; // token, data

	// the state of variable length (the FIFO, a suspended pass's stacks and
	// held writes), in words for the save state
	static constexpr u32 SAVE_WORDS = 0x10000;
	std::unique_ptr<u32[]> m_save_words;
	template <typename T> void sync_lists(T &&word);

	// command engine
	bool m_hq_running;                // unstalled
	bool m_hq_active;                 // inside a token routine
	bool m_hq_consumed;               // the token's own data word was moved
	bool m_hq_pending;               // the current FIFO word is still to be consumed (a plain MOVE read it, or the token's own word)
	u8 m_hq_rel;                      // GE RAM0 word of MOVE destination 0x120
	bool m_hq_slot_written;           // the current vertex slot was written since the last dispatch
	unsigned m_hq_vc = 0;              // vertices in the vertex buffer (0-4)
	bool m_hq_ctx_loaded = false;      // the token has loaded a context's HQ image
	u8 m_ge_mute = 0;                  // running GEs whose RE3 output is dropped
	bool m_hq_attr_run = false;        // in the attribute sequence
	u32 m_hq_attr_left = 0;            // active attributes still to run
	bool m_hq_attr_ran = false;        // the token has run an attribute sequence
	u16 m_hq_attr_ret = 0;             // where the sequence goes on
	u32 m_hq_attr_ctl = 0;             // the control word that started it
	u16 m_hq_vlatch = 0;               // routine for USEV vertices (LOADV, HQ command 0x32)
	// the HQ2 context (the IDE's 29-word image; IRIX keeps it at words
	// 0x163-0x17f of each context slot): dumped and loaded by the GE's
	// data funnel (start word bit 2), see hq_ctx_dump/hq_ctx_load
	static constexpr unsigned HQ_CTX_WORDS = 29;
	void hq_ctx_dump(u32 *img) const;
	void hq_ctx_load(u32 const *img);
	bool hq_swap_head() const;
	bool hq_swap_stop();
	u16 m_hq_cmdstore[6] = {};          // the command store (HQ command 0x34)
	u8 m_hq_cmdptr = 0;                 // its pointer
	u32 m_hq_datareg = 0;               // the last FIFO data word moved
	bool m_hq_susp = false;             // a routine waits for its operands (a context swap interrupted it)
	u16 m_hq_susp_pc = 0;               // where it goes on (the MOVE that met the swap)
	u16 m_hq_susp_token = 0;
	bool m_hq_susp_consumed = false, m_hq_susp_pending = false, m_hq_susp_attr_ran = false;
	int m_funnel_hq = -1;               // the HQ context funnel: -1 idle, 0 load, 1 dump
	u32 m_hq_ctl;                     // the last control word's bits
	u16 m_hq_disp;                    // the last dispatch's GE address
	bool m_hq_moved;                  // a MOVE since the last dispatch
	bool m_hq_rewind;                 // control bit 3: rewind the GE pointer at the next start
	bool m_hq_movedrun;               // a MOVE since then
	u8 m_hq_rot;                      // the GE rotator: the GE MOVEs go to
	u8 m_hq_rotbase = 0;              // the rotator at the last 0x1000/0x800-armed dispatch (MOVE source 4 counts from it)
	bool m_hq_wrapped;                // its wrap status (flow kinds 6/7)
	bool m_hq_bcast;                  // a control 0x1000/0x800 since the last dispatch
	u8 m_hq_lastload;                 // the GE last loaded alone
	bool m_hq_bcast_open;             // the last load went to every GE; flags follow it
	// which GEs a start runs (see hq_written): masks by GE, lists in the
	// order the GEs were closed
	u8 m_disp_valid = 0;              // RAM0 written by the HQ, not yet run
	u8 m_disp_tagged = 0;             // open under the pointer at the dispatch
	u8 m_disp_closed[8] = {};         // the pointer has stepped past
	u8 m_disp_nclosed = 0;
	u8 m_disp_armed[8] = {};          // closed and bound to the dispatch register
	u8 m_disp_narmed = 0;
	s32 m_disp_addr = -1;             // the dispatch register, -1 before the first dispatch
	bool m_disp_pending = false;      // a dispatch no go has taken yet
	bool m_disp_every = false;        // command codes 2 and 3: every GE
	u8 m_disp_pad = 0;                // marked empty with flag 0x88
	s8 m_disp_last = -1;              // the GE last written alone, or -1
	s8 m_disp_fresh = -1;             // the GE just marked with flag 0x88, or -1
	// the GE-bus receive's per-GE live bit: SEEN is set by a GE's first HQ
	// RAM0 data write since it last ran, LIVE_NEXT then takes the upstream
	// GE's SEEN (a write of one address and value to several GEs, a
	// broadcast, samples SEEN before it), and a start latches LIVE
	u8 m_ring_seen = 0;
	u8 m_ring_livenext = 0;
	u8 m_ring_live = 0;
	bool m_ring_keyed = false;
	u8 m_ring_keya = 0;
	u32 m_ring_keyv = 0;
	u8 m_ring_snap = 0;
	u16 m_hq_pc;
	u16 m_hq_token;
	u16 m_hq_ret[8];                  // HQ2 call stack
	u8 m_hq_sp;
	u32 m_hq_ram[0x200];              // MOVE destinations 0x80-0x1ff: HQ2 state

	ge7_state m_ge[8];

	// RE3
	// HQ2 state (MOVE destinations, m_hq_ram): the first address of each region
	enum : u16
	{
		HQ_VTX_DIRECT = 0x010, // a vertex's words, to the GE's RAM0 itself
		HQ_VTX_SLOT   = 0x130, // and through the vertex slot
		HQS_SLOTFLAG   = 0x080, // to 0x0ff
		HQS_CFLAG      = 0x088, // to 0x0ff
		HQS_RAM0       = 0x120, // to 0x13f
		HQS_ATTR       = 0x140, // to 0x14f
		HQS_ATTR_RAM0  = 0x160, // to 0x17f
		HQS_ACT_ATTR   = 0x180, // to 0x18f
		HQS_CUR_ATTR   = 0x190, // to 0x19f: the marks, 0x190 vertex data not handed over
		HQS_FLAG_REG   = 0x1a0, // to 0x1af
		HQS_CMD_STORE  = 0x1b3,
	};
	// HQ2 CTL instruction bits (instruction bits 20-0); several combine in one
	// CTL instruction
	enum : u32
	{
		HQCTL_SETFIN2  = 0x000001, // raise finish flag 2 at the routine end
		HQCTL_GERESET  = 0x000002, // ge_ptr and ge_ctr back to GE 0
		HQCTL_EMPTY    = 0x000004, // empty the vertex buffer
		HQCTL_REWIND   = 0x000008, // ge_ptr back to GE 0 at the next go
		HQCTL_SLOT0    = 0x000010, // vertex slot 0; with SLOT1: next slot
		HQCTL_GESTEP   = 0x000020, // ge_ptr to the next GE
		HQCTL_CTRSTEP  = 0x000040, // ge_ctr to the next GE
		HQCTL_SLOT1    = 0x000080, // vertex slot 1; with SLOT0: next slot
		HQCTL_FREESLOT = 0x000100, // with B20: the next free vertex slot
		HQCTL_B9       = 0x000200, // unknown: set in most start words
		HQCTL_GO       = 0x000400, // start the pending dispatch
		HQCTL_B11      = 0x000800, // with ALL (command code 3): start the closed GEs only; alone: unknown
		HQCTL_ALL      = 0x001000, // a go that finds no GE with data runs every GE
		HQCTL_ATTRSEQ  = 0x008000, // run the active attributes' routines
		HQCTL_ATTREND  = 0x010000, // end of an attribute routine
		HQCTL_B20      = 0x100000, // with FREESLOT: the next free slot
	};
	// GE7 sequencer control (word bits 25-22)
	enum : u8
	{
		GE7_CTL_CONT       = 0x00,
		GE7_CTL_JMPD       = 0x01,
		GE7_CTL_CALLD      = 0x02,
		GE7_CTL_JCD        = 0x03,
		GE7_CTL_CCALLD     = 0x04,
		GE7_CTL_JMP        = 0x05,
		GE7_CTL_CALL       = 0x06,
		GE7_CTL_JC         = 0x07,
		GE7_CTL_CCALL      = 0x08,
		GE7_CTL_RET        = 0x09,
		GE7_CTL_END        = 0x0a,
		GE7_CTL_RETB       = 0x0b,
		GE7_CTL_XD         = 0x0d,
	};
	// GE7 memory codes (bits 21-16)
	enum : u8
	{
		GE7_MEM_NONE       = 0x36,
		GE7_MEM_RD         = 0x3f,
		GE7_MEM_PTR_BUS    = 0x01,
		GE7_MEM_BASE_ST    = 0x02,
		GE7_MEM_FADDR      = 0x04,
		GE7_MEM_FCOUNT     = 0x05,
		GE7_MEM_TILE       = 0x06,
		GE7_MEM_FWAIT      = 0x34,
		GE7_MEM_FSTART     = 0x35,
	};
	// GE7 condition selects (D57-51 in conditional words; flag registers from MFLAG, CFLAG, SLOT)
	enum : u8
	{
		GE7_COND_MFLAG     = 0x00,
		GE7_COND_CFLAG     = 0x20,
		GE7_COND_SLOT      = 0x40,
		GE7_COND_N         = 0x60,
		GE7_COND_Z         = 0x62,
		GE7_COND_NN        = 0x63,
		GE7_COND_NZ        = 0x64,
		GE7_COND_NMN       = 0x68,
		GE7_COND_NMZ       = 0x69,
		GE7_COND_NP        = 0x6b,
		GE7_COND_T         = 0x77,
	};
	// GE7 clip tests (condition selects with D58)
	enum : u8
	{
		GE7_CLIP_INSIDE    = 0x69,
		GE7_CLIP_CLIP      = 0x66,
		GE7_CLIP_REJECT    = 0x67,
	};
	// GE7 special functions (D57-51 in other words)
	enum : u8
	{
		GE7_SPF_OUTCODE    = 0x60,
		GE7_SPF_OUTCLR     = 0x6a,
		GE7_SPF_PAIRTGL    = 0x6b,
		GE7_SPF_TLATCH     = 0x72,
		GE7_SPF_QLATCH     = 0x73,
		GE7_SPF_OUTMERGE   = 0x74,
		GE7_SPF_MFSET      = 0x79,
		GE7_SPF_MFCLR      = 0x7a,
		GE7_SPF_FLAGREG    = 0x7b,
		GE7_SPF_CANCEL     = 0x7d,
		GE7_SPF_CANCELCLR  = 0x7e,
	};
	// RE3 registers: group << 5 | register (group.register in the comments)
	enum re3_reg : u8
	{
		RE3_DXA          = 0x00, // 0.00
		RE3_DXB          = 0x08, // 0.08
		RE3_DXC          = 0x10, // 0.10
		RE3_XA           = 0x20, // 1.00
		RE3_XB           = 0x21, // 1.01
		RE3_XC           = 0x22, // 1.02
		RE3_YBOT         = 0x23, // 1.03
		RE3_YMID         = 0x24, // 1.04
		RE3_YTOP         = 0x25, // 1.05
		RE3_RED          = 0x40, // 2.00
		RE3_GREEN        = 0x41, // 2.01
		RE3_BLUE         = 0x42, // 2.02
		RE3_ALPHA        = 0x43, // 2.03
		RE3_ZHI          = 0x44, // 2.04
		RE3_ZLO          = 0x45, // 2.05
		RE3_DROW_R       = 0x46, // 2.06
		RE3_DROW_G       = 0x47, // 2.07
		RE3_DROW_B       = 0x48, // 2.08
		RE3_DROW_ZHI     = 0x4a, // 2.0a
		RE3_DROW_ZLO     = 0x4b, // 2.0b
		RE3_DROW1_R      = 0x4c, // 2.0c
		RE3_DROW1_G      = 0x4d, // 2.0d
		RE3_DROW1_B      = 0x4e, // 2.0e
		RE3_DROW1_ZHI    = 0x50, // 2.10
		RE3_DROW1_ZLO    = 0x51, // 2.11
		RE3_DX_R         = 0x52, // 2.12
		RE3_DX_G         = 0x53, // 2.13
		RE3_DX_B         = 0x54, // 2.14
		RE3_DX_ZHI       = 0x56, // 2.16
		RE3_DX_ZLO       = 0x57, // 2.17
		RE3_DATA         = 0x5e, // 2.1e
		RE3_CMD          = 0x5f, // 2.1f
		RE3_PLANEMASK    = 0x60, // 3.00
		RE3_ZMASK        = 0x61, // 3.01
		RE3_AUXMASK      = 0x62, // 3.02
		RE3_MODE         = 0x63, // 3.03
		RE3_LINEMODE     = 0x64, // 3.04
		RE3_ZMODE        = 0x65, // 3.05
		RE3_STENCIL      = 0x66, // 3.06
		RE3_XFERMODE     = 0x67, // 3.07
		RE3_CIDCTL       = 0x69, // 3.09
		RE3_READSRC      = 0x6b, // 3.0b
		RE3_LINESTYLE    = 0x6d, // 3.0d
		RE3_BGCOLOR      = 0x6e, // 3.0e
		RE3_PATCOLOR     = 0x6f, // 3.0f
		RE3_CIDREF       = 0x70, // 3.10
		RE3_SCRMASK_CTL  = 0x72, // 3.12
		RE3_SCRMASK_X    = 0x73, // 3.13
		RE3_SCRMASK_Y    = 0x74, // 3.14
		RE3_SCRMASK2_X   = 0x75, // 3.15
		RE3_SCRMASK2_Y   = 0x76, // 3.16
		RE3_LSSTATE1     = 0x7b, // 3.1b (line-stipple state; meaning not known)
		RE3_LSSTATE2     = 0x7c, // 3.1c (as 3.1b)
		RE3_AAWEIGHT_LO  = 0x7d, // 3.1d
		RE3_AAWEIGHT_HI  = 0x7e, // 3.1e
	};
	// RE3 register fields: the low bit
	enum : u8
	{
		RE3_MODE_LOGICOP       =  0, // 4 bits
		RE3_MODE_SFACTOR       =  4, // 3 bits
		RE3_MODE_DFACTOR       =  7, // 3 bits
		RE3_MODE_PIX8          = 10,
		RE3_MODE_PIX24         = 12,
		RE3_MODE_CI            = 13,
		RE3_MODE_OPAQUE        = 14,
		RE3_MODE_FLAT          = 15,
		RE3_MODE_STIPPLE       = 17, // polygon stipple from the stipple RAM
		RE3_MODE_DITHER        = 19,
		RE3_MODE_BLEND         = 21,
		RE3_MODE_PIXEL         = 22, // drawn pixel by pixel, depth tested; clear: a block fill
		RE3_MODE_LOGICEN       =  4,
		RE3_CMD_DIR            =  0,
		RE3_READSRC_BACK       =  3,
		RE3_LINESTYLE_COUNT    =  0, // 8 bits: the first bit's count (GE wide lines: repeat - 1 at the pattern start)
		RE3_LINESTYLE_PATTERN  =  8, // 16 bits
		RE3_SCRMASK_X_MIN      =  0, // 11 bits
		RE3_SCRMASK_X_MAX      = 11, // 11 bits
		RE3_SCRMASK_Y_MIN      =  0, // 10 bits
		RE3_SCRMASK_Y_MAX      = 10, // 10 bits
		RE3_ZMODE_FUNC         =  0, // 3 bits
		RE3_ZMODE_CLEAR        =  3,
		RE3_ZMODE_ENABLE       = 10,
		RE3_LINEMODE_REPEAT    =  0, // 8 bits: the line-stipple repeat factor
		RE3_LINEMODE_INTEGER   =  8, // the ends are taken as whole pixels (IRIS GL without subpixel)
		RE3_LINEMODE_WIDE      =  9,
		RE3_LINEMODE_AA        = 10, // 3 bits
		RE3_LINEMODE_SKIPLAST  = 13, // the last pixel is not drawn
		RE3_XFERMODE_STIPLOAD  =  0, // 2 bits: 3 loads the stipple RAM
		RE3_XFERMODE_HOSTSIZE  =  3, // 2 bits
		RE3_XFERMODE_PHASE     = 10, // 5 bits
		RE3_XFERMODE_ABGR      = 16,
		RE3_XFERMODE_TOFB      = 19,
		RE3_XFERMODE_DMA       = 20,
		RE3_CIDCTL_MASK        =  0, // 4 bits
		RE3_CIDCTL_TEST        =  4,
		RE3_CIDCTL_VALUE       =  8, // 4 bits
		RE3_CIDCTL_WRITE       = 12, // 4 bits
	};
	u32 m_re3[4 * 32];                // by re3_reg
	std::unique_ptr<u32[]> m_fb;      // 1280x1024, 24 bitplanes
	std::unique_ptr<u8[]> m_cid;      // the 4 clip-ID planes
	std::unique_ptr<u8[]> m_aux;      // the 4 aux planes (pop-up 1-0, overlay 3-2)
	std::unique_ptr<s32[]> m_zb;      // the Z planes (24-bit signed depth), Z boards only
	std::unique_ptr<u8[]> m_stencil;  // the 4 stencil planes, Z boards only
	bool m_re3_zpix = false;          // the pixel being written has a depth (a triangle)
	s32 m_re3_apix = -1;              // the pixel's interpolated alpha (8.11), -1 for 2.03
	s32 m_re3_zval = 0;               // its depth
	bool has_zbuffer() const { return m_board == BOARD_XSZ || m_board == BOARD_XS24Z || m_board == BOARD_XZ || m_board == BOARD_ELAN || m_board == BOARD_EXTREME; }
	bool m_re3_wait = false;          // a command waits for the write that starts it
	u32 m_re3_cmd = 0;                // the last command (2.1f)
	bool m_re3_xfer = false;          // the command came under a host transfer mode
	bool m_re3_first = false;         // no write since the command
	u32 m_re3_gl0[2] = {}, m_re3_gl2[2] = {}; // the first and last writes to 1.00 and 1.02 since the last command
	u32 m_re3_glc = 0;                  // the second write to 1.00 (a line's minor start)
	u32 m_re3_glxa = 0;                 // the last 1.00 before a line's end coordinates
	bool m_re3_gl1first = false;        // 1.01 came before the end coordinates (2D lines)
	u8 m_re3_gln0 = 0, m_re3_gln2 = 0;   // their counts (1.00 to 3, 1.02 to 2)
	bool m_gl_saved = false;            // the last GL line, for restarts at a new minor start
	bool m_gl_svxmajor = false;
	double m_gl_sv[5] = {};             // its x0, y0, x1, y1 and minor start
	bool m_re3_gl1 = false;             // 1.01 written since the last command
	u32 m_re3_gl1v = 0;                 // its value
	bool m_re3_glline = false;          // a GL line or point waits for the next write
	u32 m_re3_coords;                 // group 1 registers written since the last operation
	// the rectangle's registers, as bits of m_re3_coords
	static constexpr u32 RE3_RECT = 1U << (RE3_XA & 31) | 1U << (RE3_XB & 31) | 1U << (RE3_YBOT & 31) | 1U << (RE3_YMID & 31) | 1U << (RE3_YTOP & 31);
	// the edge x registers (a triangle's, or a GL point's x - 0.5, y, x + 0.5)
	static constexpr u32 RE3_EDGES = 1U << (RE3_XA & 31) | 1U << (RE3_XB & 31) | 1U << (RE3_XC & 31);
	int m_re3_rows;                   // pattern rows still to come
	u32 m_re3_stipple[32];            // polygon stipple RAM: screen rows (y down) 2k, 2k + 1 in each word's low, high half; columns 0-15 in words 0-15, 16-31 in 16-31
	unsigned m_re3_stip_pos;          // next stipple RAM word to load
	int m_re3_y;                      // next pattern row
	bool m_re3_image;                 // the words are 8-bit image pixels
	bool m_re3_host = false;          // the pixel being written came from the host
	bool m_re3_noblend = false;       // an antialiased line pixel, already blended by its weight
	mutable u32 m_re3_src[3]{};       // the last RGB colour computed, before dithering (8 bits each)
	mutable u32 m_re3_src_px = 0;     // and the pixel it gave
	mutable bool m_re3_src_valid = false;
	bool m_hq_skipdata = false;       // a token ended before its trailing data word arrived
	int m_re3_x;                      // next image column
	int m_re3_byte;                   // first pixel byte of the next image word
	bool m_re3_count_next = false;    // the next 2.1e is the data's count
	bool m_dma_active;                // a DMA span is open
	bool m_dma_fresh = false;         // no pixel through it yet: coordinate writes still place it
	u32 m_ls_pos = 0;                 // GL line stipple: pixels into the pattern
	bool m_dma_write;                 // host to frame buffer
	bool m_dma_span;                  // shaped like a span (one row), else a rectangle
	bool m_dma_left;                  // rows run leftwards
	unsigned m_dma_ppw;               // pixels a word: 1, 2 (16-bit) or 4 (8-bit)
	unsigned m_dma_phase;             // a packed row's first pixel in its word
	bool m_dma_mono;                  // one bit a pixel (stipple tiles)
	u32 m_dma_source = 0; // a DMA span's read source (3.0b)
	int m_dma_x, m_dma_y;             // next DMA pixel

	// shared-RAM <-> RE3 data funnel
	u32 m_funnel_count;               // words - 1
	u32 m_funnel_addr;                // shared-RAM address
	int m_funnel_armed;               // -1 idle, 0 RE3 to shram, 1 shram to RE3
	bool m_funnel_tile = false;       // tile mode (start bit 6)
	u32 m_funnel_param[0x11] = {};    // tile parameters by memory code

	// host <-> shared-RAM transfer through gedma (funnel start bit 11)
	bool m_shdma_armed;               // started, not yet waited on
	bool m_shdma_in;                  // host to shared RAM
	u32 m_shdma_addr;                 // next shared-RAM word
	u32 m_shdma_left;                 // words still to go

	// a wait for the host's words suspends the pass at the end of the word
	bool m_ge_stall;                  // the current word waits
	bool m_ge_susp;                   // the pass is suspended
	// the GE pass: one sequencer runs the routine on the GEs of a dispatch
	// (SIMD); an active-GE mask decides which GEs execute each word
	bool m_pass_on = false;           // a pass is running or suspended
	u16 m_pass_pc = 0;
	u8 m_pass_order[8] = {};          // its GEs, in load order (the first is the head)
	unsigned m_pass_n = 0;
	// a set of GEs (at most eight), held in place
	struct ge_set
	{
		u8 n = 0;
		u8 v[8] = {};
		ge_set() = default;
		ge_set(std::initializer_list<u8> l) { for (u8 const i : l) v[n++] = i; }
		u8 *begin() { return v; }
		u8 *end() { return v + n; }
		u8 const *begin() const { return v; }
		u8 const *end() const { return v + n; }
		size_t size() const { return n; }
		bool empty() const { return !n; }
		u8 operator[](size_t i) const { return v[i]; }
		void push_back(u8 i) { v[n++] = i; }
		void clear() { n = 0; }
	};
	ge_set m_pass_mask;               // the GEs executing, in GE order
	std::vector<ge_set> m_pass_frames; // the caller's mask at each call
	struct pass_join { u16 pc; ge_set wait; size_t depth; };
	std::vector<pass_join> m_pass_joins; // GEs waiting at a divergent jump's fall-through
	int m_pass_pend = -1;             // the target after a delay slot (0x10000 the end), or -1
	bool m_pass_pend_mask = false;    // the mask changes then
	ge_set m_pass_pend_to;            // to this
	ge_set m_pass_pend_movers; // the GEs that took the transfer
	bool m_pass_sec = false;          // in a per-GE section
	ge_set m_pass_sec_order; // its GEs, each running the body alone
	unsigned m_pass_sec_i = 0;
	u16 m_pass_sec_body = 0;
	ge_set m_pass_sec_outer; // the mask around it
	unsigned m_pass_steps = 0;
	int m_pass_drv = -1;              // the GE driving the shared data bus this word, or -1 outside a pass
	static constexpr int PASS_NO_DRIVER = 8; // no GE drives it
	int m_pass_head = -1;             // the pass's first GE
	u8 m_pass_done = 0;               // GEs that have come to the routine's end while others were suspended
	u8 m_pass_run = 0;                // the GEs executing this word
	u32 m_pass_snap[8] = {};          // each GE's GE bus two words earlier, at the start of the word
	u8 m_ring_up[8] = {};             // each GE's ring input this word: the nearest driving GE upstream
	bool m_ring_none = false;         // no GE drives the ring this word
	bool m_ring_idle = false;         // ... but an idle GE's slots are on it
	u8 m_ring_drives = 0;             // the driving set m_ring_up was made for (0: none yet)
	u8 m_pass_in = 0;                 // the GEs the pass started
	u16 m_pass_wpc[2] = {};           // its last two words (the drive of the GEs outside it)
	void funnel_tile();

	// XMAP5s: identical copies (the board splits pixels among five)
	struct xmap5_state
	{
		u16 addr;
		u8 count;                     // byte within a CLUT entry or misc
		u8 misc[5];
		u32 mode[32];
		u8 clut[0x2000][3];
	} m_xmap[5];
	rgb_t m_ci_pens[0x2000];          // the colour map through the DACs

	// display composition: what changed, in frame buffer coordinates (rows
	// count up from the bottom of the screen)
	render_damage m_damage;
	std::vector<rectangle> m_damage_area; // what one screen update composes
#if MAME_SGI_RENDER_DAMAGE_VERIFY
	render_damage_verify m_verify;
#endif
	bool m_colour_changed = true;     // colour map, DAC or misc register: everything shown
	rectangle m_compose_cursor;
	rectangle m_compose_visible;
	u32 m_vc1_generation = 0;
	u32 m_cursor_generation = 0;
	u32 m_did_mode[32] = {};
	rectangle m_did_area[32];         // the area showing each display ID
	void mark_pixel(size_t n);
	static constexpr u16 DATA_TOKEN = 0x1df; // the IRIX microcode's data token
	static constexpr u16 FIFO_LATCH = 0x8000; // a FIFO entry that sets the vertex latch (LOADV)
	static constexpr unsigned MAX_RUNS = 64; // display-ID runs a line
	// VC1 cursor position of the screen's top left pixel (from the timing)
	int m_cursor_x_offset = 0;
	int m_cursor_y_offset = 35;
	u8 m_monitor = 0;          // monitor type bit 0 (1: 72 Hz)
	u8 m_clock_src = 1;           // RD0: 1, 2 the crystals, 4 the synthesizer
	u8 m_synth[16] = {};          // the clock synthesizer's registers

	// Bt457 DACs: red, green, blue
	struct bt457_state
	{
		u8 addr;
		u8 ctrl[4];                   // read mask, blink mask, command, test
		u8 ram[256];
		u8 ovl[4];
	} m_dac[3];

	u32 m_misc[0x200];                // clock and other unmodelled registers

	// host shared-RAM read logging: repeated identical reads (polls) are
	// counted and logged once
	offs_t m_shlog_offset;
	u32 m_shlog_data;
	std::string m_shlog_context;
	unsigned m_shlog_count;
};

DECLARE_DEVICE_TYPE(SGI_GR2, sgi_gr2_device)

#endif // MAME_SGI_SGI_GR2_H
