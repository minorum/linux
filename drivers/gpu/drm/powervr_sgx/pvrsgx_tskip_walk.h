/* SPDX-License-Identifier: GPL-2.0-only */
/* Copyright © 2026 Andrew Haines */

/*
 * The tile walk of the SGX544 tile-skip measurement (pvrsgx_tskip.h), in the kernel and in
 * the PC tool that replays captures (drm/tests/powervr_sgx_tskip.c). Header-only.
 *
 * What it reads, from docs/porting/cores/sgx544-a31.md and sgx544_words.h only:
 * - the region array: an entry of three words a tile of the macrotile grid, each core its own
 *   array; word 0's b9 a tile outside the target, b10 a tile the TA put no object in ("no
 *   stream there", round 25), b16-23 and b0-7 the tile's column and row in 16-pixel units;
 *   word 1 the tile's control stream, in bytes from the PB's request base;
 * - a control stream block (64 bytes): a head word, then object words and object pointers,
 *   ended by 0xc0000000 (the forms at pvrsgx_tskip_stream(); learned from our own driver's
 *   captures on the tablet, 2026-12-19).
 * Anything else in a stream (a word of another form, a block with no end word) is not known:
 * the tile is counted "unparsed" and dirty, never guessed at.
 *
 * Which draw an object is from: the client's trailer (Mesa's SGX_TSKIP) gives each draw's
 * object PDS words; the object's block carries them (pvrsgx_tskip_object_draw()). An object
 * whose words match no draw makes its tile unparsed.
 */
#ifndef PVRSGX_TSKIP_WALK_H
#define PVRSGX_TSKIP_WALK_H

#ifdef __KERNEL__
#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/iosys-map.h>
#include <linux/ktime.h>
#include <linux/sprintf.h>
#include <linux/string.h>
#include <linux/types.h>
#include <linux/vmalloc.h>
#define tskip_now_ns()		ktime_get_ns()
#define tskip_zalloc(n)		vzalloc(n)
#define tskip_free(p)		vfree(p)
#define tskip_rgn_ptr(m, off)	((const u32 *)((const u8 *)(m).map.vaddr + (off)))
/* A core's region array as the walk reads it. */
struct pvrsgx_tskip_rgn {
	struct iosys_map map;
};
#endif
/*
 * Built outside the kernel (the PC tool), the includer defines the kernel types, BIT(),
 * GENMASK(), FIELD_GET(), ARRAY_SIZE(), the tskip_* helpers and struct pvrsgx_tskip_rgn first.
 */

/* ---- Mesa's trailer (sgx_tskip.h), the same words --------------------------------------- */
#define PVRSGX_TSKIP_MAGIC0_RAW		0x50494b53u
#define PVRSGX_TSKIP_MAGIC1_RAW		0x31544b53u
#define PVRSGX_TSKIP_TRAILER_SEARCH_WORDS 64u
enum pvrsgx_tskip_tr_word {
	PVRSGX_TSKIP_TR_MAGIC0,
	PVRSGX_TSKIP_TR_MAGIC1,
	PVRSGX_TSKIP_TR_VERSION,
	PVRSGX_TSKIP_TR_WORDS,
	PVRSGX_TSKIP_TR_PID,
	PVRSGX_TSKIP_TR_SEQ,
	PVRSGX_TSKIP_TR_PREV_SEQ,
	PVRSGX_TSKIP_TR_TARGET,
	PVRSGX_TSKIP_TR_SIZE,
	PVRSGX_TSKIP_TR_FLAGS,
	PVRSGX_TSKIP_TR_N_DRAWS,
	PVRSGX_TSKIP_TR_HEADER_WORDS,
};

#define PVRSGX_TSKIP_TR_FLAGS_HISTORY_FLAG BIT(0)
enum pvrsgx_tskip_dr_word {
	PVRSGX_TSKIP_DR_CHANGED,
	PVRSGX_TSKIP_DR_PDS_SECONDARY,
	PVRSGX_TSKIP_DR_PDS_PCTL,
	PVRSGX_TSKIP_DR_PDS_PRIMARY,
	PVRSGX_TSKIP_DR_WORDS,
};

#define PVRSGX_TSKIP_TR_WORDS_FOR(n)	(PVRSGX_TSKIP_TR_HEADER_WORDS + (n) * PVRSGX_TSKIP_DR_WORDS)

/* ---- the TA's output -------------------------------------------------------------------- */
#define PVRSGX_TSKIP_RGN_ENTRY_WORDS	3u
#define PVRSGX_TSKIP_RGN_W1_WORD	1u
#define PVRSGX_TSKIP_RGN_W0_Y_MASK	GENMASK(7, 0)
#define PVRSGX_TSKIP_RGN_W0_OUTSIDE_FLAG BIT(9)
#define PVRSGX_TSKIP_RGN_W0_EMPTY_FLAG	BIT(10)
#define PVRSGX_TSKIP_RGN_W0_X_MASK	GENMASK(23, 16)
#define PVRSGX_TSKIP_RGN_COORD_PX	16u
#define PVRSGX_TSKIP_TILE_PX		32u
#define PVRSGX_TSKIP_STREAM_HEAD_RAW	0x80000002u
/* a word's form, b30-31: the head 2 (its low bits seen 2-4: not known), an object word 1 */
#define PVRSGX_TSKIP_STREAM_CLASS_MASK	GENMASK(31, 30)
#define PVRSGX_TSKIP_STREAM_HEAD_CLASS	BIT(31)
#define PVRSGX_TSKIP_STREAM_OBJECT_CLASS BIT(30)
#define PVRSGX_TSKIP_STREAM_TERM_RAW	0xc0000000u
#define PVRSGX_TSKIP_STREAM_PTR_FLAG	BIT(26)
#define PVRSGX_TSKIP_STREAM_PTR_DWORDS_MASK GENMASK(25, 0)
/*
 * the words of one stream block (sgx544_words.h SGX544_STREAM_STRIDE_WORDS): no end word in
 * them is a form not known
 */
#define PVRSGX_TSKIP_STREAM_WORDS_MAX	16u

/*
 * ---- a capture record (sgx544_tskip_cap, debugfs pvrsgx_tskip_capture) -------------------
 * Its header, in u32 words; the data follow in this order: the region arrays (ncores x entries
 * x 3 words), the tail pointers (ncores x tail_core_bytes), the trailer (trailer_words), the
 * PB window (pb_bytes from pb_window_va).
 */
#define PVRSGX_TSKIP_CAP_MAGIC_RAW	0x434b5354u	/* "TSKC" */
#define PVRSGX_TSKIP_CAP_VERSION_VAL	1u
enum pvrsgx_tskip_cap_word {
	PVRSGX_TSKIP_CAP_MAGIC,
	PVRSGX_TSKIP_CAP_VERSION,
	PVRSGX_TSKIP_CAP_BYTES,		/* the record's, header included */
	PVRSGX_TSKIP_CAP_SCENE,		/* render scenes seen since load, from 1 */
	PVRSGX_TSKIP_CAP_TILES_X,
	PVRSGX_TSKIP_CAP_TILES_Y,
	PVRSGX_TSKIP_CAP_GRID,
	PVRSGX_TSKIP_CAP_MT_X,
	PVRSGX_TSKIP_CAP_MT_Y,
	PVRSGX_TSKIP_CAP_ENTRIES,
	PVRSGX_TSKIP_CAP_NCORES,
	PVRSGX_TSKIP_CAP_RGN0,		/* each core's region array's device address */
	PVRSGX_TSKIP_CAP_RGN1,
	PVRSGX_TSKIP_CAP_PB_BASE,	/* the PB's request base (BIF_TA_REQ_BASE) */
	PVRSGX_TSKIP_CAP_PB_VA,		/* the PB's first page */
	PVRSGX_TSKIP_CAP_PB_HALF,
	PVRSGX_TSKIP_CAP_PB_WINDOW_VA,	/* the window captured: the scene's half's first page */
	PVRSGX_TSKIP_CAP_PB_BYTES,
	PVRSGX_TSKIP_CAP_TAIL_VA,
	PVRSGX_TSKIP_CAP_TAIL_CORE_BYTES,
	PVRSGX_TSKIP_CAP_TRAILER_WORDS,
	PVRSGX_TSKIP_CAP_BG_BLOCK,	/* the client's background block (the 3D's request base) */
	PVRSGX_TSKIP_CAP_BG_COPY,	/* its copy in the PB's reach, or 0 */
	PVRSGX_TSKIP_CAP_RGN_NS,	/* the reads' times: the arrays, the tails, the PB window */
	PVRSGX_TSKIP_CAP_TAIL_NS,
	PVRSGX_TSKIP_CAP_PB_NS,
	PVRSGX_TSKIP_CAP_HEADER_WORDS = 32,
};

/* ---- the walk's limits ------------------------------------------------------------------ */
#define PVRSGX_TSKIP_DRAWS_MAX		128u
#define PVRSGX_TSKIP_MASK_WORDS		(PVRSGX_TSKIP_DRAWS_MAX / 32u)
#define PVRSGX_TSKIP_TILES_MAX		(64u * 64u)
#define PVRSGX_TSKIP_CORES_MAX		2u
#define PVRSGX_TSKIP_HIST_MAX		8u
/* marker_search's "none": every object is every draw's */
#define PVRSGX_TSKIP_MARK_NONE		0x7fffffff
#define PVRSGX_TSKIP_MARK_SEARCH_DEFAULT	64

/* A tile's draws and whether it could be read */
struct pvrsgx_tskip_tile {
	u32 mask[PVRSGX_TSKIP_MASK_WORDS];
	u8 objects;	/* any object seen (saturating count not kept) */
	u8 unparsed;	/* its streams not read whole, or an object from no known draw */
};

/* A target's last frame, per process (vm_key) */
struct pvrsgx_tskip_hist_entry {
	bool valid;
	u64 vm_key;
	u32 target, size, seq, n_draws, tiles, age;
	struct pvrsgx_tskip_tile *tiles_v;
};

struct pvrsgx_tskip_hist {
	struct pvrsgx_tskip_hist_entry e[PVRSGX_TSKIP_HIST_MAX];
	u32 age;
	struct pvrsgx_tskip_tile *cur;	/* the scene being walked */
};

/* One scene's inputs */
struct pvrsgx_tskip_scene {
	const u32 *trailer;
	u32 trailer_words;
	u32 tiles_x, tiles_y, entries, ncores;
	struct pvrsgx_tskip_rgn rgn_map[PVRSGX_TSKIP_CORES_MAX];
	u64 rgn_off[PVRSGX_TSKIP_CORES_MAX];
	u32 pb_base;		/* the request base the stream and object offsets count from */
	const u8 *pb;		/* the readable window of the PB */
	u32 pb_va, pb_bytes;
	u64 vm_key;
	/* words searched from an object pointer, or PVRSGX_TSKIP_MARK_NONE */
	s32 marker_search;
	/* PC tool only: each draw's object pointer range (the address-order marker), or NULL */
	const u32 *range_lo, *range_hi;
};

/* One scene's line */
struct pvrsgx_tskip_line {
	u32 scene, pid, seq, prev_seq, tiles, tiles_objects, tiles_empty, tiles_unparsed;
	u32 streams_outside, words_unknown, objects, objects_matched, draws, draws_changed;
	u32 history, dirty, skippable, entries_bad;
	u32 objects_searched;
	u32 late;	/* render scenes begun between this one's TA stage and its walk */
	u64 walk_ns, total_ns;
};

#define PVRSGX_TSKIP_LINE_HEADER \
	"scene pid seq prev_seq tiles tiles_objects tiles_empty tiles_unparsed streams_outside " \
	"words_unknown objects objects_matched draws draws_changed history dirty skippable " \
	"entries_bad walk_ns total_ns objects_searched late"
/* The longest line pvrsgx_tskip_line_print() writes: 20 u32s and 2 u64s, spaces, the NUL. */
#define PVRSGX_TSKIP_LINE_CHARS		288

/* One scene's line in PVRSGX_TSKIP_LINE_HEADER's order, as snprintf() returns. */
static inline int pvrsgx_tskip_line_print(char *buf, size_t len,
					  const struct pvrsgx_tskip_line *l)
{
	return snprintf(buf, len,
			"%u %u %u %u %u %u %u %u %u %u %u %u %u %u %u %u %u %u %llu %llu %u %u",
			l->scene, l->pid, l->seq, l->prev_seq, l->tiles, l->tiles_objects,
			l->tiles_empty, l->tiles_unparsed, l->streams_outside, l->words_unknown,
			l->objects, l->objects_matched, l->draws, l->draws_changed, l->history,
			l->dirty, l->skippable, l->entries_bad, (unsigned long long)l->walk_ns,
			(unsigned long long)l->total_ns, l->objects_searched, l->late);
}

static inline void pvrsgx_tskip_hist_free(struct pvrsgx_tskip_hist *h)
{
	for (u32 i = 0; i < PVRSGX_TSKIP_HIST_MAX; i++) {
		tskip_free(h->e[i].tiles_v);
		h->e[i].tiles_v = NULL;
		h->e[i].valid = false;
	}
	tskip_free(h->cur);
	h->cur = NULL;
}

/* The word at a PB device address, or false outside the window */
static inline bool pvrsgx_tskip_pb_word(const struct pvrsgx_tskip_scene *s, u32 va, u32 *w)
{
	u32 off = va - s->pb_va;

	if (va < s->pb_va || off + sizeof(u32) > s->pb_bytes || (off & 3))
		return false;
	memcpy(w, s->pb + off, sizeof(u32));
	return true;
}

/* The trailer's draw count, capped by DRAWS_MAX and by the draw records the trailer holds */
static inline u32 pvrsgx_tskip_n_draws(const struct pvrsgx_tskip_scene *s)
{
	u32 n, room;

	if (s->trailer_words < PVRSGX_TSKIP_TR_HEADER_WORDS)
		return 0;
	n = s->trailer[PVRSGX_TSKIP_TR_N_DRAWS];
	room = (s->trailer_words - PVRSGX_TSKIP_TR_HEADER_WORDS) / PVRSGX_TSKIP_DR_WORDS;
	if (n > room)
		n = room;
	return n < PVRSGX_TSKIP_DRAWS_MAX ? n : PVRSGX_TSKIP_DRAWS_MAX;
}

/* A small cache of object pointers' draws: the same object sits in many tiles' streams */
#define PVRSGX_TSKIP_OBJ_CACHE_N	256u
/* an object's PDS words: secondary, control, primary */
#define PVRSGX_TSKIP_PDS_WORDS		3u
struct pvrsgx_tskip_obj_cache {
	u32 ptr[PVRSGX_TSKIP_OBJ_CACHE_N];
	s16 draw[PVRSGX_TSKIP_OBJ_CACHE_N];
	u8 valid[PVRSGX_TSKIP_OBJ_CACHE_N];
};

/*
 * The draw an object is from, -1 for none known, -2 for "any" (marker search off). The
 * marker: an object's block starts with its draw's three PDS words (secondary, control,
 * primary), then its other words; the pointer names a word after them, how far after depending
 * on the object (15 words for the four-vertex background of sm_jelly; the SGX530 object layout
 * of sgx530-host-tiling.md, where the stream points at ISP word A, has the same order).
 * Captures 2026-12-19: searching forward instead finds the next object's draw. So the search:
 * the nearest of the marker_search words before the pointer where a draw's secondary word
 * starts its three PDS words in a row (96 bits matched).
 */
static inline int pvrsgx_tskip_object_draw(const struct pvrsgx_tskip_scene *s, u32 ptr_dwords,
					   struct pvrsgx_tskip_obj_cache *oc,
					   struct pvrsgx_tskip_line *l)
{
	u32 n = pvrsgx_tskip_n_draws(s), slot, word, w2;
	u32 va = s->pb_base + ptr_dwords * 4u;
	int d = -1;

	if (s->marker_search == PVRSGX_TSKIP_MARK_NONE)
		return -2;
	slot = (ptr_dwords ^ (ptr_dwords >> 6)) % PVRSGX_TSKIP_OBJ_CACHE_N;
	if (oc->valid[slot] && oc->ptr[slot] == ptr_dwords)
		return oc->draw[slot];
	l->objects_searched++;
	for (u32 o = PVRSGX_TSKIP_PDS_WORDS; d < 0 && o <= (u32)s->marker_search; o++) {
		if (o * 4u > va || !pvrsgx_tskip_pb_word(s, va - o * 4u, &word))
			break;
		for (u32 i = 0; i < n; i++) {
			const u32 *dw = s->trailer + PVRSGX_TSKIP_TR_HEADER_WORDS +
					i * PVRSGX_TSKIP_DR_WORDS;

			if (dw[PVRSGX_TSKIP_DR_PDS_SECONDARY] != word)
				continue;
			if (pvrsgx_tskip_pb_word(s, va - (o - 1) * 4u, &w2) &&
			    w2 == dw[PVRSGX_TSKIP_DR_PDS_PCTL] &&
			    pvrsgx_tskip_pb_word(s, va - (o - 2) * 4u, &w2) &&
			    w2 == dw[PVRSGX_TSKIP_DR_PDS_PRIMARY]) {
				d = i;
				break;
			}
		}
	}
	if (d < 0 && s->range_lo) {
		for (u32 i = 0; i < n && i < PVRSGX_TSKIP_DRAWS_MAX; i++) {
			if (ptr_dwords < s->range_lo[i] || ptr_dwords > s->range_hi[i])
				continue;
			if (d >= 0) {
				d = -1;	/* in two draws' ranges */
				break;
			}
			d = i;
		}
	}
	oc->valid[slot] = 1;
	oc->ptr[slot] = ptr_dwords;
	oc->draw[slot] = d;
	return d;
}

static inline void pvrsgx_tskip_mask_all(struct pvrsgx_tskip_tile *t, u32 n)
{
	for (u32 i = 0; i < n && i < PVRSGX_TSKIP_DRAWS_MAX; i++)
		t->mask[i / 32] |= BIT(i % 32);
}

/*
 * One tile's stream block into @t. Known word forms: the head (b31 set, b30 clear) first; an
 * object word (b30 set, b31 clear), skipped; an object pointer (b26 set, b30-31 clear; b0-25
 * the object's dword offset from the request base, which the marker search confirms; b27 and
 * b29 not known); the end word. Words of no known form (b26-31 clear: seen as the next
 * block's offset and as words after some objects) are not known: the tile is unparsed, but
 * the scan goes on, so a changed draw's object later in the block still marks the tile.
 */
static inline void pvrsgx_tskip_stream(const struct pvrsgx_tskip_scene *s, u32 w1,
				       struct pvrsgx_tskip_tile *t, struct pvrsgx_tskip_line *l,
				       struct pvrsgx_tskip_obj_cache *oc)
{
	u32 va = s->pb_base + w1, w, i;
	u32 n = pvrsgx_tskip_n_draws(s);

	if (!pvrsgx_tskip_pb_word(s, va, &w)) {
		l->streams_outside++;
		t->unparsed = 1;
		return;
	}
	if ((w & PVRSGX_TSKIP_STREAM_CLASS_MASK) != PVRSGX_TSKIP_STREAM_HEAD_CLASS) {
		l->words_unknown++;
		t->unparsed = 1;
		return;
	}
	for (i = 1; i < PVRSGX_TSKIP_STREAM_WORDS_MAX; i++) {
		int d;

		if (!pvrsgx_tskip_pb_word(s, va + i * 4u, &w))
			break;
		if (w == PVRSGX_TSKIP_STREAM_TERM_RAW)
			return;
		if ((w & PVRSGX_TSKIP_STREAM_CLASS_MASK) == PVRSGX_TSKIP_STREAM_OBJECT_CLASS)
			continue;
		if ((w & PVRSGX_TSKIP_STREAM_CLASS_MASK) || !(w & PVRSGX_TSKIP_STREAM_PTR_FLAG)) {
			/* a second head, or a word of no known form */
			l->words_unknown++;
			t->unparsed = 1;
			continue;
		}
		l->objects++;
		t->objects = 1;
		d = pvrsgx_tskip_object_draw(s, FIELD_GET(PVRSGX_TSKIP_STREAM_PTR_DWORDS_MASK, w),
					     oc, l);
		if (d == -2) {
			pvrsgx_tskip_mask_all(t, n);
		} else if (d < 0 || (u32)d >= PVRSGX_TSKIP_DRAWS_MAX) {
			t->unparsed = 1;
		} else {
			l->objects_matched++;
			t->mask[d / 32] |= BIT(d % 32);
		}
	}
	/* no end word in the block */
	l->words_unknown++;
	t->unparsed = 1;
}

static inline struct pvrsgx_tskip_hist_entry *
pvrsgx_tskip_hist_find(struct pvrsgx_tskip_hist *h, u64 vm_key, u32 target, bool *found)
{
	struct pvrsgx_tskip_hist_entry *old = &h->e[0];

	for (u32 i = 0; i < PVRSGX_TSKIP_HIST_MAX; i++) {
		struct pvrsgx_tskip_hist_entry *e = &h->e[i];

		if (e->valid && e->vm_key == vm_key && e->target == target) {
			*found = true;
			return e;
		}
		if (!e->valid || (old->valid && e->age < old->age))
			old = e;
	}
	*found = false;
	return old;
}

/*
 * The walk: every core's array, each tile's draws; then, against the target's last frame,
 * the dirty tiles: those a changed draw reaches now or reached then, those not read whole now
 * or then, every tile without a comparable last frame. Returns the time the reads ended
 * (tskip_now_ns()), before the comparison.
 */
static inline u64 pvrsgx_tskip_walk(const struct pvrsgx_tskip_scene *s,
				    struct pvrsgx_tskip_hist *h, struct pvrsgx_tskip_line *l)
{
	u32 tiles = s->tiles_x * s->tiles_y, n = 0;
	u32 changed[PVRSGX_TSKIP_MASK_WORDS] = {0}, changed_prev[PVRSGX_TSKIP_MASK_WORDS] = {0};
	struct pvrsgx_tskip_tile *cur;
	struct pvrsgx_tskip_hist_entry *e;
	bool found, history;
	u64 t_read;
	static struct pvrsgx_tskip_obj_cache oc_store;
	struct pvrsgx_tskip_obj_cache *oc = &oc_store;

	l->tiles = tiles;
	if (!tiles || tiles > PVRSGX_TSKIP_TILES_MAX || s->ncores > PVRSGX_TSKIP_CORES_MAX)
		return tskip_now_ns();
	if (!h->cur)
		h->cur = tskip_zalloc(PVRSGX_TSKIP_TILES_MAX * sizeof(*h->cur));
	if (!h->cur)
		return tskip_now_ns();
	cur = h->cur;
	memset(oc, 0, sizeof(*oc));
	memset(cur, 0, tiles * sizeof(*cur));
	if (s->trailer_words) {
		n = pvrsgx_tskip_n_draws(s);
		l->pid = s->trailer[PVRSGX_TSKIP_TR_PID];
		l->seq = s->trailer[PVRSGX_TSKIP_TR_SEQ];
		l->prev_seq = s->trailer[PVRSGX_TSKIP_TR_PREV_SEQ];
	}
	l->draws = n;

	for (u32 c = 0; c < s->ncores; c++) {
		const u32 *rgn = tskip_rgn_ptr(s->rgn_map[c], s->rgn_off[c]);

		for (u32 i = 0; i < s->entries; i++) {
			u32 w0 = rgn[i * PVRSGX_TSKIP_RGN_ENTRY_WORDS], tx, ty;

			if (w0 & PVRSGX_TSKIP_RGN_W0_OUTSIDE_FLAG)
				continue;
			tx = FIELD_GET(PVRSGX_TSKIP_RGN_W0_X_MASK, w0) * PVRSGX_TSKIP_RGN_COORD_PX /
			     PVRSGX_TSKIP_TILE_PX;
			ty = FIELD_GET(PVRSGX_TSKIP_RGN_W0_Y_MASK, w0) * PVRSGX_TSKIP_RGN_COORD_PX /
			     PVRSGX_TSKIP_TILE_PX;
			if (tx >= s->tiles_x || ty >= s->tiles_y) {
				l->entries_bad++;
				continue;
			}
			if (w0 & PVRSGX_TSKIP_RGN_W0_EMPTY_FLAG)
				continue;
			pvrsgx_tskip_stream(s, rgn[i * PVRSGX_TSKIP_RGN_ENTRY_WORDS +
						   PVRSGX_TSKIP_RGN_W1_WORD],
					    &cur[ty * s->tiles_x + tx], l, oc);
		}
	}
	t_read = tskip_now_ns();

	for (u32 t = 0; t < tiles; t++) {
		l->tiles_objects += cur[t].objects;
		l->tiles_unparsed += cur[t].unparsed;
		l->tiles_empty += !cur[t].objects && !cur[t].unparsed;
	}
	/* the changed draws now, and the last frame's draws that are gone or changed */
	for (u32 i = 0; i < n && i < PVRSGX_TSKIP_DRAWS_MAX; i++)
		if (s->trailer[PVRSGX_TSKIP_TR_HEADER_WORDS + i * PVRSGX_TSKIP_DR_WORDS +
			       PVRSGX_TSKIP_DR_CHANGED]) {
			changed[i / 32] |= BIT(i % 32);
			l->draws_changed++;
		}
	e = s->trailer_words ? pvrsgx_tskip_hist_find(h, s->vm_key,
						      s->trailer[PVRSGX_TSKIP_TR_TARGET], &found)
			     : NULL;
	history = e && found && e->tiles == tiles &&
		  e->size == s->trailer[PVRSGX_TSKIP_TR_SIZE] && e->seq == l->prev_seq &&
		  (s->trailer[PVRSGX_TSKIP_TR_FLAGS] & PVRSGX_TSKIP_TR_FLAGS_HISTORY_FLAG) &&
		  n <= PVRSGX_TSKIP_DRAWS_MAX && e->n_draws <= PVRSGX_TSKIP_DRAWS_MAX;
	l->history = history;
	if (history)
		for (u32 j = 0; j < e->n_draws; j++)
			if (j >= n || (changed[j / 32] & BIT(j % 32)))
				changed_prev[j / 32] |= BIT(j % 32);
	for (u32 t = 0; t < tiles; t++) {
		bool dirty = !history || cur[t].unparsed;

		for (u32 k = 0; !dirty && k < PVRSGX_TSKIP_MASK_WORDS; k++)
			dirty = (cur[t].mask[k] & changed[k]) ||
				(e->tiles_v[t].mask[k] & changed_prev[k]);
		if (!dirty && e->tiles_v[t].unparsed)
			dirty = true;
		l->dirty += dirty;
	}
	l->skippable = tiles - l->dirty;
	/* this frame becomes the target's last */
	if (e) {
		if (!e->tiles_v)
			e->tiles_v = tskip_zalloc(PVRSGX_TSKIP_TILES_MAX * sizeof(*e->tiles_v));
		if (e->tiles_v) {
			memcpy(e->tiles_v, cur, tiles * sizeof(*cur));
			e->valid = true;
			e->vm_key = s->vm_key;
			e->target = s->trailer[PVRSGX_TSKIP_TR_TARGET];
			e->size = s->trailer[PVRSGX_TSKIP_TR_SIZE];
			e->seq = l->seq;
			e->n_draws = n;
			e->tiles = tiles;
			e->age = ++h->age;
		} else {
			e->valid = false;
		}
	}
	return t_read;
}

#endif
