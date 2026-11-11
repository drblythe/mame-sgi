// license:BSD-3-Clause
// copyright-holders:blythe
/***************************************************************************

    renderdamage.h

    What changed on a device's display since each of a screen's two
    bitmaps was last composed.

***************************************************************************/

#ifndef MAME_EMU_RENDERDAMAGE_H
#define MAME_EMU_RENDERDAMAGE_H

#pragma once

#include "rendertypes.h"

#include <algorithm>
#include <cstdio>
#include <iterator>
#include <vector>

// 1 checks every screen update of the devices that use render_damage:
// after composing what changed, each composes its whole display again
// into a scratch row and counts the pixels that differ from the bitmap
// (reported on stderr every 600 updates as RENDER_DAMAGE_VERIFY lines;
// any difference is a change that wasn't marked)
#ifndef MAME_SGI_RENDER_DAMAGE_VERIFY
#define MAME_SGI_RENDER_DAMAGE_VERIFY 0
#endif

// render_damage - the parts of a device's display that changed and still
// have to be composed into each of the two bitmaps a screen alternates
// between, as up to MAX_RECTS rectangles per bitmap: a mark grows a
// rectangle it is within NEAR pixels of (the pixels a drawing engine
// writes are mostly neighbours), or else starts one; when all are in use,
// the two that waste least area when merged are merged if that wastes
// little, and otherwise the bitmap's marks become rows, each with the
// span its marks cover (changes scattered over the display, where
// rectangles would merge into large areas that mostly didn't change).
// Marks collect in one pending list, which goes to both bitmaps when one
// is composed, so a pixel mark inside the last rectangle grown (or, in
// rows, any pixel mark) costs a comparison or two.
class render_damage
{
public:
	static constexpr int MAX_RECTS = 8;
	static constexpr int NEAR = 16;
	static constexpr s64 MERGE_WASTE = 64 * 64; // most a merge may add
	static constexpr int MAX_ROWS = 2048;

	render_damage() { reset(); }

	// forget the bitmaps: each is composed whole when next seen (start,
	// state load)
	void reset()
	{
		m_bitmap[0] = m_bitmap[1] = nullptr;
		mark_all();
	}

	void mark_all()
	{
		for (slot_damage &s : m_slot)
			s.set_all();
		m_pending.clear();
	}
	void mark(int x, int y)
	{
		if (m_pending.rows)
			m_pending.mark_row(y, x, x);
		else if (!m_pending.count || !m_pending.rect[m_pending.last].contains(x, y))
			m_pending.mark(rectangle(x, x, y, y));
	}
	void mark(const rectangle &r)
	{
		if (!r.empty())
			m_pending.mark(r);
	}

	// which of the two bitmaps a screen update draws into; one not seen
	// before has to be composed whole
	unsigned slot(const void *bitmap)
	{
		for (unsigned i = 0; i < 2; i++)
			if (m_bitmap[i] == bitmap)
				return i;
		unsigned const i = (m_bitmap[0] && !m_bitmap[1]) ? 1 : 0;
		m_bitmap[i] = bitmap;
		m_slot[i].set_all();
		return i;
	}

	// the rectangles still to compose into bitmap SLOT, inside AREA (row
	// spans for marks that became rows), none overlapping; the bitmap is up
	// to date afterwards. Returns their number.
	int take(unsigned slot, const rectangle &area, std::vector<rectangle> &out)
	{
		// the marks since the last composition, for both bitmaps
		for (slot_damage &p : m_slot)
			p.add(m_pending);
		m_pending.clear();

		slot_damage &s = m_slot[slot];
		out.clear();
		if (s.all)
		{
			if (!area.empty())
				out.push_back(area);
		}
		else if (s.rows)
		{
			// consecutive rows with the same span as one rectangle
			for (int y = s.row_min; y <= s.row_max; y++)
			{
				if (s.x0[y] > s.x1[y])
					continue;
				int y1 = y;
				while (y1 < s.row_max && s.x0[y1 + 1] == s.x0[y] && s.x1[y1 + 1] == s.x1[y])
					y1++;
				rectangle const r = rectangle(s.x0[y], s.x1[y], y, y1) & area;
				if (!r.empty())
					out.push_back(r);
				y = y1;
			}
		}
		else
		{
			for (int i = 0; i < s.count; i++)
			{
				rectangle const r = s.rect[i] & area;
				if (!r.empty())
					out.push_back(r);
			}
			for (size_t i = 0; i < out.size(); i++)
				for (size_t j = i + 1; j < out.size(); j++)
					if (!(out[i] & out[j]).empty())
					{
						out[i] |= out[j];
						out[j] = out.back();
						out.pop_back();
						j = i; // the grown one may overlap any other now
					}
		}
		s.clear();
		return int(out.size());
	}

private:
	struct slot_damage
	{
		bool all = false;
		bool rows = false;
		int count = 0;
		int last = 0;
		rectangle rect[MAX_RECTS];
		int row_min = 0, row_max = -1;
		u16 x0[MAX_ROWS]; // each row's span, empty when x0 > x1
		u16 x1[MAX_ROWS];

		slot_damage()
		{
			std::fill(std::begin(x0), std::end(x0), 0xffff);
			std::fill(std::begin(x1), std::end(x1), 0);
		}

		void clear()
		{
			if (rows && row_max >= row_min)
			{
				std::fill(x0 + row_min, x0 + row_max + 1, 0xffff);
				std::fill(x1 + row_min, x1 + row_max + 1, 0);
			}
			all = rows = false;
			count = last = 0;
			row_min = 0;
			row_max = -1;
		}
		void set_all() { clear(); all = true; }

		static s64 area(const rectangle &r) { return s64(r.width()) * r.height(); }

		void mark_row(int y, int sx0, int sx1)
		{
			if (y < 0 || y >= MAX_ROWS)
				return;
			sx0 = std::max(sx0, 0);
			sx1 = std::min(sx1, 0xfffe);
			if (sx0 < x0[y])
				x0[y] = sx0;
			if (sx1 > x1[y])
				x1[y] = sx1;
			if (row_max < row_min)
				row_min = row_max = y;
			else
			{
				row_min = std::min(row_min, y);
				row_max = std::max(row_max, y);
			}
		}
		void mark_rows(const rectangle &r)
		{
			for (int y = r.min_y; y <= r.max_y; y++)
				mark_row(y, r.min_x, r.max_x);
		}
		// from now on whole rows
		void to_rows()
		{
			rows = true;
			for (int i = 0; i < count; i++)
				mark_rows(rect[i]);
			count = last = 0;
		}

		void mark(const rectangle &r)
		{
			if (all)
				return;
			if (rows)
			{
				mark_rows(r);
				return;
			}
			if (count && rect[last].contains(r))
				return;
			for (int i = 0; i < count; i++)
				if (r.min_x <= rect[i].max_x + NEAR && r.max_x >= rect[i].min_x - NEAR &&
						r.min_y <= rect[i].max_y + NEAR && r.max_y >= rect[i].min_y - NEAR)
				{
					rect[i] |= r;
					last = i;
					return;
				}
			if (count < MAX_RECTS)
			{
				rect[count] = r;
				last = count++;
				return;
			}

			// full: merge the pair, the new one included, that wastes
			// least, if it wastes little; else rows
			rectangle cand[MAX_RECTS + 1];
			std::copy(std::begin(rect), std::end(rect), cand);
			cand[MAX_RECTS] = r;
			int bi = 0, bj = 1;
			s64 best = 0;
			for (int i = 0; i <= MAX_RECTS; i++)
				for (int j = i + 1; j <= MAX_RECTS; j++)
				{
					s64 const waste = area(cand[i] | cand[j]) - area(cand[i]) - area(cand[j]);
					if ((i == 0 && j == 1) || waste < best)
					{
						best = waste;
						bi = i;
						bj = j;
					}
				}
			if (best > MERGE_WASTE)
			{
				to_rows();
				mark_rows(r);
				return;
			}
			cand[bi] |= cand[bj];
			cand[bj] = cand[MAX_RECTS];
			std::copy(cand, cand + MAX_RECTS, rect);
			last = bi;
		}

		// another's marks
		void add(const slot_damage &o)
		{
			if (o.rows)
			{
				if (all)
					return;
				if (!rows)
					to_rows();
				for (int y = o.row_min; y <= o.row_max; y++)
					if (o.x0[y] <= o.x1[y])
						mark_row(y, o.x0[y], o.x1[y]);
			}
			else
				for (int i = 0; i < o.count; i++)
					mark(o.rect[i]);
		}
	};

	const void *m_bitmap[2];
	slot_damage m_slot[2];
	slot_damage m_pending;
};

#if MAME_SGI_RENDER_DAMAGE_VERIFY
// counts for MAME_SGI_RENDER_DAMAGE_VERIFY
struct render_damage_verify
{
	u64 updates = 0;
	u64 diffs = 0;
	u64 pixels = 0; // composed because they were marked
	u64 reported_diffs = 0;
	std::vector<u32> row = std::vector<u32>(4096);

	// every 600 updates, and at once when pixels first differ
	void report(const char *name)
	{
		if (!(++updates % 600) || (diffs && !reported_diffs))
			std::fprintf(stderr, "RENDER_DAMAGE_VERIFY %s updates=%llu diffs=%llu pixels/update=%.0f\n", name,
					(unsigned long long)updates, (unsigned long long)diffs, double(pixels) / updates);
		reported_diffs = diffs;
	}
};
#endif

#endif // MAME_EMU_RENDERDAMAGE_H
