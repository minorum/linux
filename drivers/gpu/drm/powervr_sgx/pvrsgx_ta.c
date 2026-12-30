// SPDX-License-Identifier: GPL-2.0-only
/* Copyright © 2026 Andrew Haines */

/*
 * The SGX544's TA pass on the render path (sgx544-a31.md, "Driver integration
 * plan", step 4b): the kernel owns every structure the TA writes and the 3D
 * reads after it, and writes the TA's registers before the job's 3D set-up.
 *
 * The TA's PB is the device's parameter buffer. The DPM's free-list registers
 * are one set the microkernel does not switch between PBs, and the hand-over
 * gives the 3D the TA's live counters, so the two have to share one PB.
 */

#include <drm/drm_print.h>

#include <linux/delay.h>
#include <linux/iosys-map.h>
#include <linux/iopoll.h>
#include <linux/kernel.h>
#include <linux/mm.h>
#include <linux/slab.h>

#include <uapi/drm/powervr_sgx_drm.h>

#include "pvrsgx_device.h"
#include "pvrsgx_fw.h"
#include "pvrsgx_fwif.h"
#include "pvrsgx_job.h"
#include "pvrsgx_kobj.h"
#include "pvrsgx_mmu.h"
#include "pvrsgx_regs.h"
#include "pvrsgx_render.h"
#include "pvrsgx_ta.h"
#include "pvrsgx_transfer.h"
#include "pvrsgx_tskip.h"
#include "pvrsgx_vm.h"

/* The DPM's free-list load: the list, its page range, and the thresholds. */
#define SGX544_TA_DPM_FREE_RANGE	0x061c	/* last << 16 | first */
#define SGX544_TA_DPM_FREE_RANGE_LAST_BIT	16	/* the last page's field */
#define SGX544_TA_DPM_FREE_TAIL		0x0648	/* the last page's predecessor */
#define SGX544_TA_DPM_FREE_NEXT		0x0638	/* unused: the TA takes no page yet */
#define SGX544_TA_DPM_FREE_NEXT_NONE_VAL	0
#define SGX544_TA_DPM_TA_THRESH		0x0620	/* pages the TA may take */
#define SGX544_TA_DPM_ZLS_THRESH	0x0624	/* pages the ZLS may take */
#define SGX544_TA_DPM_PDS_THRESH	0x0628	/* pages the PDS may take */
#define SGX544_TA_DPM_THRESH_HIGH_SHIFT	16	/* set on the PDS threshold only */
#define SGX544_TA_DPM_THRESH_HIGH_FLAG	BIT(SGX544_TA_DPM_THRESH_HIGH_SHIFT)
#define SGX544_TA_DPM_CTL		0x0614	/* the DPM's control */
#define SGX544_TA_DPM_CTL_LOAD_VAL	0x100	/* load the free list */
#define SGX544_TA_DPM_STATE_CTL		0x0664	/* the state machine's control */
#define SGX544_TA_DPM_STATE_LOAD_VAL	3	/* load the state */
#define SGX544_TA_DPM_FREE_CTL		0x0684	/* the free list's control */
#define SGX544_TA_DPM_FREE_LOAD_VAL	1	/* load the free list */
#define SGX544_TA_DPM_SLOT		0x0630	/* the state table's slot */
#define SGX544_TA_DPM_SLOT_RENDER_VAL	8	/* the render's slot, as a working render's */
#define SGX544_TA_DPM_STATE_PAGE	0x062c	/* the DPM state page */
#define SGX544_TA_DPM_CLEAR_A		0x0694	/* the state and control clear */
#define SGX544_TA_DPM_CLEAR_B		0x0698
#define SGX544_TA_DPM_CLEAR_RUN_VAL	2	/* run it */
#define SGX544_TA_STATE_BYTES		PAGE_SIZE	/* one page, as the blit's is */
/* A render scene's own areas (scene_begin() and after), one page of the TA-data heap. */
#define SGX544_TA_SCENE_BYTES			PAGE_SIZE
#define SGX544_TA_SCENE_MASTER_OFF		0x000	/* master 0x4804's 0x100 bytes */
#define SGX544_TA_SCENE_DPM_OFF			0x100	/* each core's 0x0634 area */
#define SGX544_TA_SCENE_DPM_BYTES		0x80
#define SGX544_TA_SCENE_CTL_OFF			0x200	/* each core's 0x0230/0x0234 area */
#define SGX544_TA_SCENE_CTL_BYTES		0x100
/* Cores 0 and 1's 0x0634 areas sit below the control areas, any further core's after them. */
#define SGX544_TA_SCENE_DPM_LOW_CORES		2
#define SGX544_TA_SCENE_DPM_HIGH_OFF		\
	(SGX544_TA_SCENE_CTL_OFF + PVRSGX_SGX544_MAX_CORES * SGX544_TA_SCENE_CTL_BYTES)
static_assert(SGX544_TA_SCENE_DPM_OFF + SGX544_TA_SCENE_DPM_LOW_CORES * SGX544_TA_SCENE_DPM_BYTES <=
	      SGX544_TA_SCENE_CTL_OFF);
static_assert(SGX544_TA_SCENE_DPM_HIGH_OFF +
	      (PVRSGX_SGX544_MAX_CORES - SGX544_TA_SCENE_DPM_LOW_CORES) *
	      SGX544_TA_SCENE_DPM_BYTES <= SGX544_TA_SCENE_BYTES);
#define SGX544_TA_SCENE_CORE			0	/* the core the TA runs on */

/* The events a load or a pass ends on, and the waits for them. */
/* EVENT_STATUS2: the free list loaded */
#define SGX544_TA_EVENT_STATUS2_FREE_LOADED_SHIFT	0
#define SGX544_TA_EVENT_STATUS2_FREE_LOADED_FLAG BIT(SGX544_TA_EVENT_STATUS2_FREE_LOADED_SHIFT)
/* EVENT_STATUS2: the 3D took the free list */
#define SGX544_TA_EVENT_STATUS2_HANDOVER_DONE_SHIFT	1
#define SGX544_TA_EVENT_STATUS2_HANDOVER_DONE_FLAG BIT(SGX544_TA_EVENT_STATUS2_HANDOVER_DONE_SHIFT)
/* EVENT_STATUS: the TA finished */
#define SGX544_TA_EVENT_STATUS_TA_FINISHED_SHIFT	13
#define SGX544_TA_EVENT_STATUS_TA_FINISHED_FLAG BIT(SGX544_TA_EVENT_STATUS_TA_FINISHED_SHIFT)
/* EVENT_STATUS: b6 and b9, the state and control cleared (b8 is not part of it) */
#define SGX544_TA_EVENT_STATUS_CLEARED_SHIFT	6
#define SGX544_TA_EVENT_STATUS_CTL_CLEARED_SHIFT	9	/* the clear's second bit */
#define SGX544_TA_EVENT_STATUS_CLEARED_VAL \
	(BIT(SGX544_TA_EVENT_STATUS_CLEARED_SHIFT) | BIT(SGX544_TA_EVENT_STATUS_CTL_CLEARED_SHIFT))
/* The waits' timeouts and poll intervals. */
#define SGX544_TA_HANDSHAKE_WAIT_US	10000	/* 10 ms: a short register handshake */
#define SGX544_TA_HANDSHAKE_POLL_US	50	/* sleep between handshake reads */
#define SGX544_TA_FINISH_POLL_US	20	/* sleep between a TA finish's reads */
#define SGX544_TA_SPIN_US		200	/* a wait's spin before it sleeps (below) */
#define SGX544_TA_MASTER_LATE_US	1000	/* the master's TA finish, after the cores' */
#define SGX544_TA_WAIT_MS_DEFAULT	2000	/* TA finish wait: the SGX544's job timeout */
#define SGX544_TA_ERR_TIMEOUT		-ETIMEDOUT	/* a wait that never arrived */
#define SGX544_TA_SPIN_STEP_US		1	/* between reads while a wait spins */

/*
 * SGX544_TA_SPIN_US: how long each of the TA pass's waits spins, reading the
 * register about every microsecond, before it sleeps between reads. A sleep
 * costs a timer wake-up, tens to hundreds of microseconds on this CPU, and a
 * scene's pass waits a dozen times, mostly for handshakes that answer within
 * microseconds (docs/porting/ta-3d-overlap.md, stage 0: 200 took glmark2's
 * effect2d under Weston from 115 to 159 FPS). Once the spin is over, a TA
 * finish wait sleeps SGX544_TA_FINISH_POLL_US between reads.
 */

/*
 * read_poll_timeout() for the TA pass's waits: spinning (a read about every
 * SGX544_TA_SPIN_STEP_US) for the first SGX544_TA_SPIN_US, then sleeping
 * @sleep_us between reads, until @cond holds or @timeout_us has passed; a
 * last read after the time-out, as read_poll_timeout()'s. @sleep_before must
 * be false. Process context. Each argument is used once.
 */
#define ta_read_poll(op, val, cond, sleep_us, timeout_us, sleep_before, args...)		\
({												\
	u64 __sleep_us = (sleep_us), __timeout_us = (timeout_us);				\
	ktime_t __start = ktime_get();								\
	int __ret;										\
												\
	BUILD_BUG_ON(sleep_before);								\
	for (;;) {										\
		s64 __spent = ktime_us_delta(ktime_get(), __start);				\
		bool __expired = __spent > __timeout_us;					\
												\
		(val) = op(args);								\
		if (cond) {									\
			__ret = 0;								\
			break;									\
		}										\
		if (__expired) {								\
			__ret = -ETIMEDOUT;							\
			break;									\
		}										\
		if (__spent < SGX544_TA_SPIN_US)						\
			udelay(SGX544_TA_SPIN_STEP_US);						\
		else if (__sleep_us)								\
			usleep_range((__sleep_us >> 2) + 1, __sleep_us);			\
		else										\
			cpu_relax();								\
	}											\
	__ret;											\
})

/* The waits' names, for the log when one never arrives. */
#define SGX544_TA_WAIT_FREE_LIST	"free list load"
#define SGX544_TA_WAIT_CLEARED		"state clear"
#define SGX544_TA_WAIT_FINISHED		"TA finish"
#define SGX544_TA_WAIT_HANDOVER		"hand-over"

/* The tiling set, at the values a working render on this core was found to need. */
#define SGX544_TA_TILE_X		0x0204	/* a tile range's start: x, then y, then z */
/* the macrotile boundaries (pvrsgx_sgx544_tiling()) */
#define SGX544_TA_MTILE_X		0x0208
#define SGX544_TA_MTILE_Y		0x020c
#define SGX544_TA_TILE_WH		0x0210
#define SGX544_TA_MT_TILES		0x0214	/* the tiles of a macrotile */
#define SGX544_TA_TILE_TA_FLAGS		0x0218
#define SGX544_TA_TILE_RGN		0x021c	/* the region headers */
#define SGX544_TA_TILE_TAIL		0x0220	/* the tail pointers */
#define SGX544_TA_TILE_VDM		0x0238	/* the VDM control stream */
#define SGX544_TA_TILE_MISC		0x023c
#define SGX544_TA_TILE_COLOR		0x0240
#define SGX544_TA_TILE_COLOR2		0x0244
#define SGX544_TA_TILE_SCREEN		0x0248	/* (tiles y - 1) << 12 | (tiles x - 1) */
#define SGX544_TA_TILE_SAMPLES		0x0250
#define SGX544_TA_TILE_SAMPLE_POS	0x0254
#define SGX544_TA_TILE_SAMPLE_CTL	0x0258
#define SGX544_TA_TILE_EVENT		0x0274
#define SGX544_TA_TILE_TAIL_CTL		0x029c
/* The range's word is two fields, x at b0-15 and y at b16-31. */
#define SGX544_TA_TILE_RANGE_X_MASK	GENMASK(15, 0)
#define SGX544_TA_TILE_RANGE_X_SHIFT	0
#define SGX544_TA_TILE_RANGE_Y_SHIFT	16
#define SGX544_TA_TILE_NONE_VAL		0
/* 0x0204 of a 4x render: b30 and b31; what each one does is not known */
#define SGX544_TA_TILE_X_4X_RAW_MASK	GENMASK(31, 30)
#define SGX544_TA_TILE_RANGE_START_VAL	FIELD_PREP(SGX544_TA_TILE_RANGE_X_MASK, 0)	/* (0, 0) */
/*
 * 0x0210: the last tile of the render, x at b0 up and y at b12 up, in 32-pixel tiles
 * (the working 64x64 render's 0x1001 is tile (1, 1)); computed from the job's tile range
 * (sgx544-a31.md, "Fifteenth round").
 */
#define SGX544_TA_TILE_LAST_X_SHIFT	0
#define SGX544_TA_TILE_LAST_Y_SHIFT	12
#define SGX544_TA_TILE_TA_FLAGS_RENDER_VAL	0x01400000
#define SGX544_TA_TILE_MISC_RENDER_VAL	0xa2
#define SGX544_TA_TILE_COLOR_CLEAR_VAL	0x358637bd	/* 0x0240 and 0x0244: 1e-6 as a float */
#define SGX544_TA_TILE_SAMPLE_POS_CENTER_VAL	0xc0000000
#define SGX544_TA_TILE_SAMPLE_CTL_RENDER_VAL	0x100000
#define SGX544_TA_TILE_EVENT_RENDER_VAL	0x10000
#define SGX544_TA_TILE_TAIL_CTL_ON_VAL	1
/*
 * The screen size register: each side's pixels minus one, the height above the
 * width. It does not count tiles: the working render's 64x64 target reads
 * 0x0210 0x1001 (its 2 x 2 tiles of 32) and 0x0248 0x3f03f together, and
 * 0x3f03f is ((64 - 1) << 12) | (64 - 1) (sgx544-a31.md, "The tiling set").
 */
/*
 * Width at b0 up, the height above it. Where the width's field ends is not
 * known (the render's 64 is not wide enough to show it), so it is ORed in,
 * as before.
 */
#define SGX544_TA_SCREEN_WIDTH_SHIFT	0	/* pixels minus one */
#define SGX544_TA_SCREEN_HEIGHT_SHIFT	12

/* 0x0210: the job's last tile, its tile range's extent. */
static u32 ta_last_tile(const struct pvrsgx_job *job)
{
	const struct drm_powervr_sgx_cmd_transfer *t = &job->transfer.xfer.base;

	return (t->last_tile_y - t->first_tile_y) << SGX544_TA_TILE_LAST_Y_SHIFT |
	       (t->last_tile_x - t->first_tile_x) << SGX544_TA_TILE_LAST_X_SHIFT;
}

/* 0x0250: the sample positions of the job's render. */
static u32 ta_sample_pos(const struct pvrsgx_job *job)
{
	return job->transfer.samples > 1 ? PVRSGX_SGX544_SAMPLE_POS_4X_VAL :
					   PVRSGX_SGX544_SAMPLE_POS_1X_VAL;
}

/* 0x0248: the target's size the client named, in pixels. */
static u32 pvrsgx_ta_screen(const struct drm_powervr_sgx_ext_sgx544_ta *e)
{
	return ((e->height - 1) << SGX544_TA_SCREEN_HEIGHT_SHIFT) |
	       ((e->width - 1) << SGX544_TA_SCREEN_WIDTH_SHIFT);
}

/* The TA's kick, and the 3D's free list from the TA's live counters. */
#define SGX544_TA_KICK		0x0200	/* starting the TA */
#define SGX544_TA_KICK_RUN_VAL	1
#define SGX544_TA_DPM_3D_FREE_LIST	0x0600
#define SGX544_TA_DPM_3D_FREE_HEAD	0x0604
#define SGX544_TA_DPM_3D_FREE_PREV	0x064c
#define SGX544_TA_DPM_3D_FREE_START	0x0660
#define SGX544_TA_DPM_3D_FREE_CTL	0x0664	/* 5 for the 3D, 3 for the TA's load */
#define SGX544_TA_DPM_3D_FREE_CTL_3D_VAL	5
#define SGX544_TA_DPM_3D_FREE_RUN	0x0680	/* the free list's own control, for the 3D */
#define SGX544_TA_DPM_3D_FREE_RUN_VAL	1
#define SGX544_TA_DPM_3D_HEAD	0x070c	/* the 3D's free-list head page */

/*
 * The TA's pass runs on core 0 alone. MASTER_CORE's b0-1 hold the number of
 * enabled cores minus one, and the power-up leaves both cores on; with both on
 * the master shares the TA out, the second core has no TA state, and the pass
 * ends in a page fault at 0x20 by the TA requestor instead of TA_FINISHED
 * (sgx544-a31.md, RT1 against RT2). The 3D after the hand-over runs on both, as
 * the copy does, so the value the pass found is put back at its end.
 */
#define SGX544_TA_MASTER_CORE	SGX544_CR_MASTER_CORE
#define SGX544_TA_MASTER_ONE_CORE_VAL	0u	/* one core enabled: core 0 */

/*
 * The tail pointers, sized from the tile range. A tile has two words, the
 * stream's length and place, then its end (sgx544-a31.md, rounds 12 and
 * 13), but the TA writes a little past two words a tile: with one word a
 * tile 2048 x 1536 faulted 0x20 past two words a tile of core 1's, and
 * with two words 2048 x 2048 hung (round 32).
 * Sixteen bytes a tile runs every size to 2048 x 2048.
 */
#define SGX544_TA_TAIL_BYTES		16
/*
 * A scene with per-core arrays: the 3D's per-frame buffer, which each core's
 * 0x050c names, after the cores' tail pointers in the same page (O, the
 * hardware's two-core render; sgx544-a31.md, "Twenty-seventh round"). Its
 * contents are the hardware's; it starts zeroed.
 */
#define SGX544_TA_FRAME_BUF_BYTES	0x200

/*
 * Bring-up (SGX544, default 0 = the device's own size): cap the TA's parameter
 * buffer at this many pages, the DPM's thresholds and the free list following
 * it. A working TA run's size can then be tried without rebuilding
 * (sgx544-a31.md, "The TA stall against the working TA"). Every
 * context gets that size, whatever it asks for (pvrsgx_pb_get()).
 */
#if IS_ENABLED(CONFIG_DRM_POWERVR_SGX_BRINGUP_PROBES)
static unsigned int pvrsgx_sgx544_ta_pb_pages;
module_param_named(sgx544_ta_pb_pages, pvrsgx_sgx544_ta_pb_pages, uint, 0444);
MODULE_PARM_DESC(sgx544_ta_pb_pages, "Bring-up (SGX544): cap the TA's parameter buffer at this many pages, its thresholds and free list following (default 0: the device's own size)");
#else
static const unsigned int pvrsgx_sgx544_ta_pb_pages;
#endif

/* sgx544_ta_pb_pages: no cap, the device's own size. */
#define SGX544_TA_PB_PAGES_NONE		0u
/* The smallest request pvrsgx_pb_get() takes: it reads 0 as "the default". */
#define SGX544_TA_PB_REQ_MIN		1u

/*
 * What the TA asks the parameter buffer for. The cap counts the PB's extra
 * pages, which the request does not, and never grows past the device's own
 * size; 0 leaves the request to pvrsgx_pb_get()'s default.
 */
u32 pvrsgx_ta_pb_req_pages(const struct pvrsgx_device *sdev)
{
	u32 cap = PVRSGX_PROBE(pvrsgx_sgx544_ta_pb_pages);
	u32 req;

	if (cap == SGX544_TA_PB_PAGES_NONE)
		return SGX544_TA_PB_PAGES_NONE;
	req = cap > PB_EXTRA_PAGES ? cap - PB_EXTRA_PAGES : SGX544_TA_PB_REQ_MIN;
	return min_t(u32, req, pvrsgx_pb_default_pages(sdev));
}

/*
 * Bring-up (SGX544, default 0 = off): after a TA pass that finished, list the
 * nonzero words of what the TA wrote into kernel-owned memory, which the client
 * can't see: the tail pointers, the DPM state page and the parameter buffer
 * (sgx544-a31.md, "TA bring-up"). At most this many words in all are listed.
 */
/* the tail words logged: 2 x 2 tiles, 2 words each */
#define SGX544_TA_TAIL_LOG_BYTES	0x20
#if IS_ENABLED(CONFIG_DRM_POWERVR_SGX_BRINGUP_PROBES)
static unsigned int pvrsgx_sgx544_ta_dump_words;
module_param_named(sgx544_ta_dump_words, pvrsgx_sgx544_ta_dump_words, uint, 0644);
MODULE_PARM_DESC(sgx544_ta_dump_words, "Bring-up (SGX544): after a TA pass, log up to this many nonzero words of the PB, tail pointers and state page (default 0: off)");
#else
static const unsigned int pvrsgx_sgx544_ta_dump_words;
#endif

/*
 * Bring-up (SGX544, default 0 = off): also point the 3D's request base at the PB
 * for the TA pass, as the hardware's working TA pass has it (0x0c90 and 0x0cac
 * the same). The microkernel sets 0x0cac again at the 3D kick, from the command.
 */
#if IS_ENABLED(CONFIG_DRM_POWERVR_SGX_BRINGUP_PROBES)
static unsigned int pvrsgx_sgx544_ta_3d_base;
module_param_named(sgx544_ta_3d_base, pvrsgx_sgx544_ta_3d_base, uint, 0644);
MODULE_PARM_DESC(sgx544_ta_3d_base, "Bring-up (SGX544): set the 3D request base to the PB's for the TA pass (default 0: off)");
#else
static const unsigned int pvrsgx_sgx544_ta_3d_base;
#endif

/*
 * Bring-up (SGX544, default 0): register values the hardware's working TA pass has
 * at its kick that this pass doesn't write, a bit each (sgx544-a31.md, "Fifth round"):
 * b0 0x0228 and 0x022c = 0x1ff; b1 the tail pointers 0x200 bytes (2 words per tile);
 * b2 the DPM set: 0x0600 = the free list, 0x0604 = 5, 0x064c = 0x10000,
 * 0x0660 = 0x10003; b3 0x063c = 3 and 0x0644 = the PB's last page (the working
 * pass's 0x138e is its own PB's: as given here it sent the DPM past ours, run i7);
 * b4 the triggers 0x0684, 0x0694 and 0x0698 back to 0 after their waits, and
 * 0x0cd0 = 0x13, as the working pass has them at its kick; b5 the tail pointers
 * at the region headers + 0x1000 instead, where the blit keeps a page of its own
 * and reports what the TA wrote; b6 0x0218 = 0, the working scene's draw kick's
 * form (its 0x01400000 is the closing kick's, sgx544-a31.md "Sixth round"); b7
 * 0x0224 = a zeroed 0x200 bytes (the kernel tail page + 0x800: use with b5), the
 * working TA command's slot after the tail base, register a guess.
 *
 * b8 the master's per-scene buffer: 0x4804 = the kernel tail page + 0xc00
 * (0x100 zeroed bytes: use with b5, the dump lists what lands there), 0x4800 =
 * 0x1fff, 0x4808 = 4, 0x480c = 0xffffffff, as the working draw kick has them; b9 the
 * TA-side PDS, coefficient-store and USSE code-cache invalidates before the kick
 * (written, then 50 us, then their done bits logged and acknowledged); b10 a pulse
 * of the soft reset's TA bit before the DPM clear, as an SGX545 first kick does.
 *
 * sgx544_ta_kick2_off (bytes, default 0 = none): after the first kick finishes, a
 * second, closing kick of the same stream from this offset (its terminate frame),
 * with 0x0218 in the closing form, as the working scene runs: no DPM clear or load
 * between the two, the hand-over after the second.
 */
#define SGX544_TA_KICK_SET_EXTENT_FLAG	BIT(0)
#define SGX544_TA_KICK_SET_TAIL_FLAG	BIT(1)
#define SGX544_TA_KICK_SET_DPM_FLAG	BIT(2)
#define SGX544_TA_KICK_SET_DPM_LAST_FLAG	BIT(3)
#define SGX544_TA_KICK_SET_IDLE_FLAG	BIT(4)
#define SGX544_TA_KICK_SET_CLIENT_TAIL_FLAG	BIT(5)
#define SGX544_TA_CLIENT_TAIL_OFF	0x1000
#define SGX544_TA_KICK_SET_DRAW_FLAGS_FLAG	BIT(6)
#define SGX544_TA_TILE_TA_FLAGS_DRAW_VAL	0
#define SGX544_TA_KICK_SET_ZERO_BUF_FLAG	BIT(7)
#define SGX544_TA_ZERO_BUF_REG		0x0224
#define SGX544_TA_ZERO_BUF_OFF		0x800
#define SGX544_TA_KICK_SET_MASTER_BUF_FLAG	BIT(8)
#define SGX544_TA_KICK_SET_INVAL_FLAG	BIT(9)
#define SGX544_TA_KICK_SET_TA_RESET_FLAG	BIT(10)
/* b11: the SLC step (0x4d34 = 0x22, poll, ack) after each TA kick, before the tail is read */
#define SGX544_TA_KICK_SET_SLC_AFTER_FLAG	BIT(11)
#define SGX544_MASTER_4800		0x4800
#define SGX544_MASTER_4800_RAW		0x1fff
#define SGX544_MASTER_SCENE_BUF		0x4804
#define SGX544_MASTER_SCENE_BUF_OFF	0xc00
#define SGX544_MASTER_4808		0x4808
#define SGX544_MASTER_4808_RAW		4
#define SGX544_MASTER_480C		0x480c
#define SGX544_MASTER_480C_RAW		0xffffffff
#define SGX544_CR_USE_INVAL		0x0a08
#define SGX544_CR_INV_DONE		0x0138
#define SGX544_CR_INV_DONE_CLEAR	0x0140
#define SGX544_INVAL_RUN_VAL		1
#define SGX544_INVAL_SETTLE_US		50
/*
 * Bring-up (SGX544, default 0): the hardware's own order for a first (draw) kick,
 * a bit each (sgx544-a31.md, "Eighth round"):
 * b0 the tiling set before the DPM clear, and the first-kick clear: 0x0380 = 1
 *    (the region-array requester), the slot, 0x0694 = 0x0698 = 2, 0x024c = 1, a
 *    wait for EVENT_STATUS b6, b9 and b20, a wait for EVENT_STATUS2 b5; each core's
 *    0x0274 = 0x10000; then 0x0218 with b24 added;
 * b1 the master's clear handshake: master 0x435c = 1 and 0x4368 = 1 before the
 *    clear, then polls of master 0x4360 b0 and 0x436c b0, master 0x4370 = 1, and
 *    0x0750 = master 0x4820;
 * b2 0x0a04 = 0x0aa0 = 0x0388 = 0, 0x0a74 b26-29 = 3 (as 0x0c000000), 0x0c74 b9 clear;
 * b3 the first kick's cache invalidates, before the clear: 0x0810 (EVENT_STATUS2 b7),
 *    0x0808 (EVENT_STATUS b26), 0x0ad0 and 0x0ae0 (0x0138 & 3), then 0x0a08;
 * b4 with sgx544_ta_kick2_off, the store after the draw kick: 0x062c the state page,
 *    0x0694 = 1 (EVENT_STATUS b4), 0x0634 an 0x80-byte area, 0x0698 = 1, 0x0230 an
 *    0x100-byte area, 0x024c = 4, 0x0220 the tail base, 0x0224 = 0x40000000, a wait
 *    for EVENT_STATUS b7, b10 and b19, then the master's command 4 on its buffer;
 * b5 with sgx544_ta_kick2_off, the load before the closing kick: 0x062c, 0x0694 = 4
 *    (EVENT_STATUS b5), 0x0634, 0x0698 = 4, 0x0234 the same 0x100-byte area,
 *    0x024c = 2, the master's command 2, then 0x0750 = master 0x4820.
 * b6 the free list's load in the hardware's form: 0x0614 = the PB descriptor's PDS
 *    threshold (not 0x100), 0x0664 = 1 (not 3), master 0x480c = 0xffffffff first;
 * b7 the SLC step with the invalidates (b3): 0x4d34 = 0x22, a poll of 0x4d10 b2,
 *    0x4d14 = 4.
 * The areas sit in the kernel tail page (use with sgx544_ta_kick_set b5, which
 * moves the tail pointers out of it), the master's buffer at its + 0xc00.
 */
#define SGX544_TA_FIRST_SEQ_CLEAR_FLAG		BIT(0)
#define SGX544_TA_FIRST_SEQ_MASTER_FLAG		BIT(1)
#define SGX544_TA_FIRST_SEQ_ZEROS_FLAG		BIT(2)
#define SGX544_TA_RGN_REQUESTER			0x0380
#define SGX544_TA_RGN_REQUESTER_RUN_VAL		1
#define SGX544_TA_CLEAR_KICK			0x024c
#define SGX544_TA_CLEAR_KICK_CLEAR_VAL		1
#define SGX544_TA_EVENT_STATUS_FIRST_CLEARED_SHIFT	20
#define SGX544_TA_EVENT_STATUS_FIRST_CLEARED_VAL \
	(SGX544_TA_EVENT_STATUS_CLEARED_VAL | BIT(SGX544_TA_EVENT_STATUS_FIRST_CLEARED_SHIFT))
#define SGX544_TA_EVENT_STATUS2_CLEAR_DONE_SHIFT	5
#define SGX544_TA_EVENT_STATUS2_CLEAR_DONE_FLAG	BIT(SGX544_TA_EVENT_STATUS2_CLEAR_DONE_SHIFT)
#define SGX544_TA_WAIT_FIRST_CLEARED		"first-kick clear"
#define SGX544_TA_WAIT_CLEAR_DONE		"first-kick clear, second event"
#define SGX544_TA_DPM_SLOT_RUN_FLAG		BIT(0)
#define SGX544_TA_TA_FLAGS_KICK_FLAG		BIT(24)
#define SGX544_MASTER_435C			0x435c
#define SGX544_MASTER_CMD_STATUS		0x4360
#define SGX544_MASTER_CMD			0x4368
#define SGX544_MASTER_CMD_DONE			0x436c
#define SGX544_MASTER_CMD_ACK			0x4370
#define SGX544_MASTER_CMD_CLEAR_VAL		1
#define SGX544_MASTER_CMD_BIT0_FLAG		BIT(0)
#define SGX544_MASTER_4820			0x4820
#define SGX544_TA_DPM_0750			0x0750
#define SGX544_MASTER_POLL_US			10
#define SGX544_MASTER_POLL_TRIES		1000
#define SGX544_CR_0A04				0x0a04
#define SGX544_CR_0AA0				0x0aa0
#define SGX544_CR_0388				0x0388
#define SGX544_CR_0A74_FIELD_MASK		GENMASK(29, 26)
#define SGX544_CR_0A74_FIELD_RAW		0x0c000000
#define SGX544_CR_0C74				0x0c74
#define SGX544_CR_0C74_B9_FLAG			BIT(9)
#define SGX544_CR_ZERO_VAL			0
#define SGX544_TA_FIRST_SEQ_INVAL_FLAG		BIT(3)
#define SGX544_TA_FIRST_SEQ_STORE_FLAG		BIT(4)
#define SGX544_TA_FIRST_SEQ_LOAD_FLAG		BIT(5)
#define SGX544_CR_0810				0x0810
#define SGX544_CR_0808				0x0808
#define SGX544_TA_EVENT_STATUS2_0810_DONE_FLAG	BIT(7)
#define SGX544_TA_EVENT_STATUS_0808_DONE_FLAG	BIT(26)
#define SGX544_CR_INV_DONE_TA_MASK		GENMASK(1, 0)
#define SGX544_TA_WAIT_INVAL			"cache invalidate"
#define SGX544_TA_DPM_STATE_STORE		0x0634
#define SGX544_TA_CTL_STORE			0x0230
#define SGX544_TA_CTL_LOAD			0x0234
#define SGX544_TA_STORE_0224			0x0224
#define SGX544_TA_STORE_0224_RAW		0x40000000
#define SGX544_TA_DPM_STORE_VAL			1
#define SGX544_TA_DPM_LOAD_VAL			4
#define SGX544_TA_CLEAR_KICK_LOAD_VAL		2
#define SGX544_TA_CLEAR_KICK_STORE_VAL		4
#define SGX544_TA_EVENT_STATUS_STORED_SHIFT	4
#define SGX544_TA_EVENT_STATUS_LOADED_SHIFT	5
/* EVENT_STATUS: the TA's control stored (b7), the TPC flushed (b10), the OTPM flushed (b19) */
#define SGX544_TA_EVENT_STATUS_CTL_STORED_SHIFT		7
#define SGX544_TA_EVENT_STATUS_CTL_STORED_FLAG	BIT(SGX544_TA_EVENT_STATUS_CTL_STORED_SHIFT)
#define SGX544_TA_EVENT_STATUS_TPC_FLUSHED_SHIFT	10
#define SGX544_TA_EVENT_STATUS_TPC_FLUSHED_FLAG	BIT(SGX544_TA_EVENT_STATUS_TPC_FLUSHED_SHIFT)
#define SGX544_TA_EVENT_STATUS_OTPM_FLUSHED_SHIFT	19
#define SGX544_TA_EVENT_STATUS_OTPM_FLUSHED_FLAG BIT(SGX544_TA_EVENT_STATUS_OTPM_FLUSHED_SHIFT)
#define SGX544_TA_EVENT_STATUS_STORE_DONE_VAL \
	(SGX544_TA_EVENT_STATUS_CTL_STORED_FLAG | SGX544_TA_EVENT_STATUS_TPC_FLUSHED_FLAG | \
	 SGX544_TA_EVENT_STATUS_OTPM_FLUSHED_FLAG)
#define SGX544_TA_WAIT_STORE			"store"
#define SGX544_TA_WAIT_LOAD			"load"
#define SGX544_MASTER_CMD_LOAD_VAL		2
#define SGX544_MASTER_CMD_STORE_VAL		4
#define SGX544_TA_FIRST_SEQ_PB_LOAD_FLAG	BIT(6)
#define SGX544_TA_FIRST_SEQ_SLC_FLAG		BIT(7)
#define SGX544_TA_DPM_STATE_LOAD_HW_VAL		1
#define SGX544_CR_SLC_CMD			0x4d34
#define SGX544_CR_SLC_CMD_RAW			0x22
#define SGX544_CR_SLC_STATUS			0x4d10
#define SGX544_CR_SLC_STATUS_DONE_FLAG		BIT(2)
#define SGX544_CR_SLC_ACK			0x4d14
#define SGX544_CR_SLC_ACK_RAW			4
#define SGX544_TA_AREA_DPM_OFF			0x200	/* 0x0634's 0x80 bytes */
#define SGX544_TA_AREA_CTL_OFF			0x400	/* 0x0230/0x0234's 0x100 bytes */
#if IS_ENABLED(CONFIG_DRM_POWERVR_SGX_BRINGUP_PROBES)
static unsigned int pvrsgx_sgx544_ta_first_seq;
module_param_named(sgx544_ta_first_seq, pvrsgx_sgx544_ta_first_seq, uint, 0644);
MODULE_PARM_DESC(sgx544_ta_first_seq, "Bring-up (SGX544): b0 tiling set then first-kick clear, b1 master clear handshake, b2 zeros and 0x0c74 b9 (default 0)");
#else
static const unsigned int pvrsgx_sgx544_ta_first_seq;
#endif

/* A register of the master's bank, on a core that has no master (one-core SGX544). */
static bool ta_no_master(const struct pvrsgx_device *sdev, u32 reg)
{
	return !sdev->family->mp && reg >= SGX544MP_BANK_SIZE && reg < 2 * SGX544MP_BANK_SIZE;
}

/* Poll a register for a bit, logging (not failing) a timeout: bring-up. */
static void ta_poll_log(struct pvrsgx_device *sdev, u32 reg, u32 flag)
{
	u32 v = 0;

	if (ta_no_master(sdev, reg))
		return;
	for (int i = 0; i < SGX544_MASTER_POLL_TRIES; i++) {
		v = sgx_rd(sdev, reg);
		if (v & flag)
			return;
		udelay(SGX544_MASTER_POLL_US);
	}
	drm_info(&sdev->base, "ta: 0x%04x never showed 0x%x (0x%08x)\n", reg, flag, v);
}

static void ta_wr(struct pvrsgx_device *sdev, u32 reg, u32 val);

/* The master's command @cmd on its buffer (b1 2 4: clear, load, store), as the clear's. */
static void ta_master_cmd(struct pvrsgx_device *sdev, struct pvrsgx_ta_ctx *ta, u32 cmd)
{
	ta_wr(sdev, SGX544_MASTER_SCENE_BUF, kobj_va(ta->tail) + SGX544_MASTER_SCENE_BUF_OFF);
	ta_wr(sdev, SGX544_MASTER_CMD, cmd);
	ta_poll_log(sdev, SGX544_MASTER_CMD_DONE, cmd);
	ta_wr(sdev, SGX544_MASTER_CMD_ACK, cmd);
}

#if IS_ENABLED(CONFIG_DRM_POWERVR_SGX_BRINGUP_PROBES)
static unsigned int pvrsgx_sgx544_ta_kick2_off;
module_param_named(sgx544_ta_kick2_off, pvrsgx_sgx544_ta_kick2_off, uint, 0644);
MODULE_PARM_DESC(sgx544_ta_kick2_off, "Bring-up (SGX544): a second, closing TA kick of the stream from this byte offset (default 0: none)");
#else
static const unsigned int pvrsgx_sgx544_ta_kick2_off;
#endif
#define SGX544_TA_TRIGGER_IDLE_VAL	0
#define SGX544_CR_0CD0			0x0cd0
#define SGX544_CR_0CD0_RESET_RAW	0x13
#define SGX544_TA_TILE_EXTENT_X		0x0228
#define SGX544_TA_TILE_EXTENT_Y		0x022c
#define SGX544_TA_TILE_EXTENT_RAW	0x1ff
#define SGX544_TA_TAIL_HW_BYTES		0x200
#define SGX544_TA_DPM_0604_RAW		5
#define SGX544_TA_DPM_064C_RAW		0x10000
#define SGX544_TA_DPM_0660_RAW		0x10003
#define SGX544_TA_DPM_063C		0x063c
#define SGX544_TA_DPM_063C_RAW		3
#define SGX544_TA_DPM_063C_KEEP_VAL	0	/* the 3D returns no page */
#define SGX544_TA_DPM_063C_RELEASE_VAL	3	/* its scene's pages, at the commit */
#define SGX544_TA_WAIT_RELEASE		"the pages' release"
#define SGX544_CR_MASTER_EVENT_PDS_ENABLE_B0_FLAG	BIT(0)
#define SGX544_TA_DPM_COMMIT			0x06a4	/* 1: commit 0x063c */
#define SGX544_TA_DPM_COMMIT_RUN_VAL		1
#define SGX544_TA_EVENT_STATUS_COMMIT_FLAG	BIT(0)
#define SGX544_TA_DPM_0644		0x0644
#if IS_ENABLED(CONFIG_DRM_POWERVR_SGX_BRINGUP_PROBES)
static unsigned int pvrsgx_sgx544_ta_kick_set;
module_param_named(sgx544_ta_kick_set, pvrsgx_sgx544_ta_kick_set, uint, 0644);
MODULE_PARM_DESC(sgx544_ta_kick_set, "Bring-up (SGX544): b0 0x0228/0x022c = 0x1ff, b1 0x200-byte tail pointers, b2 the DPM set, b3 0x063c/0x0644, b4 triggers idle and 0x0cd0, b5 client tail pointers, b6 0x0218 = 0, b7 0x0224 buffer, b8 master scene buffer, b9 invalidates, b10 TA reset pulse, b11 SLC step after each kick, at the TA kick (default 0)");
#else
static const unsigned int pvrsgx_sgx544_ta_kick_set;
#endif

/* Nonzero words of one kernel object, up to *left of them; returns how many there were. */
static u32 ta_dump_kobj(struct pvrsgx_device *sdev, const char *what, struct pvrsgx_kobj *o,
			u32 bytes, u32 *left)
{
	const u32 *w = kobj_cpu(o);
	u32 n = 0;

	for (u32 i = 0; i < bytes / 4; i++) {
		if (!w[i])
			continue;
		if (n++ < *left)
			drm_info(&sdev->base, "ta dump: %s 0x%08x 0x%08x\n", what, kobj_va(o) +
				 i * 4,
				 w[i]);
	}
	drm_info(&sdev->base, "ta dump: %s 0x%08x, %u nonzero words of %u\n", what, kobj_va(o), n,
		 bytes / 4);
	*left -= min(n, *left);
	return n;
}

/* Bring-up (sgx544_ta_kick_set b11): the SLC step after a TA kick. */
static void ta_slc_after(struct pvrsgx_device *sdev)
{
	if (!(PVRSGX_PROBE(pvrsgx_sgx544_ta_kick_set) & SGX544_TA_KICK_SET_SLC_AFTER_FLAG))
		return;
	ta_wr(sdev, SGX544_CR_SLC_CMD, SGX544_CR_SLC_CMD_RAW);
	ta_poll_log(sdev, SGX544_CR_SLC_STATUS, SGX544_CR_SLC_STATUS_DONE_FLAG);
	ta_wr(sdev, SGX544_CR_SLC_ACK, SGX544_CR_SLC_ACK_RAW);
}

/* Bring-up: the client's tail-pointer words at one point of the pass (sgx544_ta_dump_words). */
static void ta_tail_log(struct pvrsgx_device *sdev, struct pvrsgx_ta_ctx *ta, const char *when)
{
	u32 w[SGX544_TA_TAIL_LOG_BYTES / 4], h[4];

	if (!ta->tail_obj)
		return;
	iosys_map_memcpy_from(w, &ta->tail_map, ta->tail_off, sizeof(w));
	/* the region headers' first words, the page below: is the mapping current? */
	iosys_map_memcpy_from(h, &ta->tail_map, ta->tail_off - SGX544_TA_CLIENT_TAIL_OFF,
			      sizeof(h));
	drm_info(&sdev->base, "ta tail %s: %08x %08x %08x %08x %08x %08x %08x %08x; headers %08x %08x %08x %08x\n",
		 when, w[0], w[1], w[2], w[3], w[4], w[5], w[6], w[7], h[0], h[1], h[2], h[3]);
}

static void ta_dump(struct pvrsgx_job *job)
{
	struct pvrsgx_device *sdev = job->ctx->sdev;
	struct pvrsgx_ta_ctx *ta = job->transfer.ta;
	u32 left = PVRSGX_PROBE(pvrsgx_sgx544_ta_dump_words);

	if (!left)
		return;
	ta_dump_kobj(sdev, "tail", ta->tail, (u32)ta->tail->node.size, &left);
	ta_dump_kobj(sdev, "state", ta->state, (u32)ta->state->node.size, &left);
	ta_dump_kobj(sdev, "pb", ta->pb->buf, (u32)ta->pb->buf->node.size, &left);
	{
		const u32 *fl = kobj_cpu(ta->pb->freelist) + ta->first;

		drm_info(&sdev->base, "ta dump: free list from page %u: 0x%08x 0x%08x 0x%08x 0x%08x\n",
			 ta->first, fl[0], fl[1], fl[2], fl[3]);
	}
}

/*
 * Bring-up (SGX544, default 0): give the 3D the PB's request base, as the
 * hardware's render has it, so that the stream offsets the TA writes into the
 * region headers (from the PB's base) are read against the same base. The
 * background block, addressed from that base too (in 16-byte units, 24 bits),
 * is copied into the 3D-params heap, inside its reach (sgx544-a31.md, "Twelfth
 * round").
 */
#if IS_ENABLED(CONFIG_DRM_POWERVR_SGX_BRINGUP_PROBES)
static unsigned int pvrsgx_sgx544_ta_bg_in_pb;
module_param_named(sgx544_ta_bg_in_pb, pvrsgx_sgx544_ta_bg_in_pb, uint, 0644);
MODULE_PARM_DESC(sgx544_ta_bg_in_pb, "Bring-up (SGX544): the 3D's request base the PB's, the background block copied into its reach (default 0: off)");
#else
static const unsigned int pvrsgx_sgx544_ta_bg_in_pb;
#endif
#define SGX544_TA_BG_BYTES		0x100	/* the background block, rounded up */

/* The BO (referenced) and offset that hold [addr, addr + bytes) in the job's VM, or NULL. */
static struct drm_gem_object *ta_client_bo(struct pvrsgx_vm *vm, u64 addr, u64 bytes, u64 *off)
{
	struct drm_gem_object *obj = NULL;
	struct drm_gpuva *va;

	mutex_lock(&vm->lock);
	va = drm_gpuva_find_first(&vm->gpuvm, addr, bytes);
	if (va && va->va.addr <= addr && addr + bytes <= va->va.addr + va->va.range) {
		obj = va->gem.obj;
		*off = va->gem.offset + (addr - va->va.addr);
		drm_gem_object_get(obj);
	}
	mutex_unlock(&vm->lock);
	return obj;
}

/* The client's background block into ta->bg, read through its BO's mapping. */
static int ta_bg_copy(struct pvrsgx_device *sdev, struct pvrsgx_vm *vm, struct pvrsgx_ta_ctx *ta,
		      u64 addr)
{
	struct iosys_map map;
	u64 off = 0;
	struct drm_gem_object *obj = ta_client_bo(vm, addr, SGX544_TA_BG_BYTES, &off);
	int err;

	if (!obj)
		return -EINVAL;
	err = pvrsgx_kobj_new(sdev, &ta->bg, PVRSGX_KRANGE_3DPARAMS, SGX544_TA_BG_BYTES, 0, vm);
	if (!err)
		err = drm_gem_vmap(obj, &map);
	if (!err) {
		iosys_map_memcpy_from(kobj_cpu(ta->bg), &map, off, SGX544_TA_BG_BYTES);
		drm_gem_vunmap(obj, &map);
	}
	drm_gem_object_put(obj);
	return err;
}

/*
 * Bring-up (sgx544_ta_render_dpm b5, below): each 3D core's 0x04c0 names one
 * zeroed 0x1000-byte page of TA data for the render, as the hardware's render
 * does (O 2026-12-15: both cores the same page, every render). Read back after
 * the job.
 */
#if IS_ENABLED(CONFIG_DRM_POWERVR_SGX_BRINGUP_PROBES)
static unsigned int pvrsgx_sgx544_ta_render_dpm;
#else
static const unsigned int pvrsgx_sgx544_ta_render_dpm;
#endif
#define SGX544_TA_RENDER_DPM_04C0_FLAG		BIT(5)
#define SGX544_TA_04C0_BYTES			0x1000
#define SGX544_CR_3D_04C0			0x04c0
#define SGX544_CORE0_3D_04C0			0x84c0
#define SGX544_CORE1_3D_04C0			0xc4c0
#define SGX544_TA_04C0_LOG_WORDS		64u

int pvrsgx_ta_job_init(struct pvrsgx_job *job)
{
	struct pvrsgx_device *sdev = job->ctx->sdev;
	struct pvrsgx_transfer_job *tj = &job->transfer;
	const struct drm_powervr_sgx_ext_sgx544_ta *e = &tj->xfer.sgx544_ta;
	struct pvrsgx_vm *vm = job->ctx->vm;
	struct pvrsgx_ta_ctx *ta;
	u32 tiles_x, tiles_y, big, m, err, ncores, tail_bytes;
	struct pvrsgx_sgx544_tiling tiling;
	bool scene = tj->scene.nkicks;

	if (sdev->family->core != PVRSGX_CORE_SGX544 || !e->vdm_addr)
		return 0;	/* no TA: the transfer is a 3D-only render, as before */

	ta = kzalloc_obj(*ta, GFP_KERNEL);
	if (!ta)
		return -ENOMEM;
	job->transfer.ta = ta;

	/* The tiles of the render's surface, from the command's tile range. */
	tiles_x = tj->xfer.base.last_tile_x - tj->xfer.base.first_tile_x + 1;
	tiles_y = tj->xfer.base.last_tile_y - tj->xfer.base.first_tile_y + 1;
	/*
	 * The tail pointers are a square of the larger side of the macrotile grid,
	 * rounded up to a power of two.
	 */
	pvrsgx_sgx544_tiling(tiles_x, tiles_y, tj->samples, &tiling);
	m = tiling.grid * max(tiling.mt_x, tiling.mt_y) * tiling.split - 1;
	for (big = 1; m; m >>= 1)
		big <<= 1;

	ta->pb = pvrsgx_pb_get(sdev, pvrsgx_ta_pb_req_pages(sdev));
	if (IS_ERR(ta->pb)) {
		err = PTR_ERR(ta->pb);
		ta->pb = NULL;
		goto fail;
	}
	err = pvrsgx_pb_map(vm, ta->pb);
	if (err)
		goto fail;
	ta->first = ta->pb->first;
	ta->last = ta->pb->last;

	/* Each TA core's tail pointers, then the per-frame buffer with per-core arrays. */
	ta->tail_core_bytes = (scene || (PVRSGX_PROBE(pvrsgx_sgx544_ta_kick_set) &
					 SGX544_TA_KICK_SET_TAIL_FLAG)) ?
			      max_t(u32, big * big * SGX544_TA_TAIL_BYTES,
				    SGX544_TA_TAIL_HW_BYTES) :
			      big * big * SGX544_TA_TAIL_BYTES;
	ncores = scene ? tj->scene.ncores : PVRSGX_SGX544_TA_CORES;
	tail_bytes = ta->tail_core_bytes * ncores;
	if (ncores > PVRSGX_SGX544_TA_CORES) {
		ta->frame_off = tail_bytes;
		tail_bytes += SGX544_TA_FRAME_BUF_BYTES;
	}
	err = pvrsgx_kobj_new(sdev, &ta->state, PVRSGX_KRANGE_TADATA, SGX544_TA_STATE_BYTES, 0, vm);
	err = err ?: pvrsgx_kobj_new(sdev, &ta->tail, PVRSGX_KRANGE_TADATA, tail_bytes, 0, vm);
	if (err)
		goto fail;
	if (ta->frame_off)
		memset((u8 *)kobj_cpu(ta->tail) + ta->frame_off, 0, SGX544_TA_FRAME_BUF_BYTES);
	/*
	 * A transfer's: freed after a later transfer, not a render, has
	 * finished. Counted against renders, which a TA transfer never runs,
	 * each job's pair would keep its pages and its VM until a restart or
	 * unbind.
	 */
	ta->state->transfer = true;
	ta->tail->transfer = true;
	/*
	 * A render's scene always gives the 3D the PB's base (sgx544-a31-plan.md,
	 * stage 7), so its background block is always copied into its reach.
	 */
	if (scene) {
		err = pvrsgx_kobj_new(sdev, &ta->areas, PVRSGX_KRANGE_TADATA, SGX544_TA_SCENE_BYTES,
				      0, vm);
		if (err)
			goto fail;
		ta->areas->transfer = true;
		if (PVRSGX_PROBE(pvrsgx_sgx544_ta_render_dpm) & SGX544_TA_RENDER_DPM_04C0_FLAG) {
			err = pvrsgx_kobj_new(sdev, &ta->buf_04c0, PVRSGX_KRANGE_TADATA,
					      SGX544_TA_04C0_BYTES, 0, vm);
			if (err)
				goto fail;
			memset(kobj_cpu(ta->buf_04c0), 0, SGX544_TA_04C0_BYTES);
			ta->buf_04c0->transfer = true;
		}
	}
	if (scene || PVRSGX_PROBE(pvrsgx_sgx544_ta_bg_in_pb)) {
		err = ta_bg_copy(sdev, vm, ta, tj->xfer.base.bg_block_addr);
		if (err)
			goto fail;
		ta->bg->transfer = true;
	}
	/* Bring-up: the client's tail pointers, mapped to be logged during the pass. */
	if (PVRSGX_PROBE(pvrsgx_sgx544_ta_dump_words) &&
	    (PVRSGX_PROBE(pvrsgx_sgx544_ta_kick_set) & SGX544_TA_KICK_SET_CLIENT_TAIL_FLAG)) {
		u64 a = tj->xfer.sgx544_transfer_regions.region_headers_addr;

		/* the headers' page and the tail pointers' after it, one BO */
		ta->tail_obj = ta_client_bo(vm, a, SGX544_TA_CLIENT_TAIL_OFF +
					    SGX544_TA_TAIL_LOG_BYTES,
					    &ta->tail_off);
		ta->tail_off += SGX544_TA_CLIENT_TAIL_OFF;
		if (ta->tail_obj && drm_gem_vmap(ta->tail_obj, &ta->tail_map)) {
			drm_gem_object_put(ta->tail_obj);
			ta->tail_obj = NULL;
		}
	}

	/* the tile-skip measurement's client buffers, mapped when it is on */
	pvrsgx_tskip_job_init(job);
	return 0;

fail:
	pvrsgx_ta_job_fini(job);
	return err;
}

void pvrsgx_ta_job_fini(struct pvrsgx_job *job)
{
	struct pvrsgx_device *sdev = job->ctx->sdev;
	struct pvrsgx_ta_ctx *ta = job->transfer.ta;

	if (!ta)
		return;
	/* Never sent to the GPU: freed now. Sent: after the job has finished. */
	pvrsgx_kobj_drop_sent(sdev, &ta->tail, ta->sent);
	if (ta->areas)
		pvrsgx_kobj_drop_sent(sdev, &ta->areas, ta->sent);
	if (ta->buf_04c0) {
		u32 left = SGX544_TA_04C0_LOG_WORDS;

		if (ta->sent)
			ta_dump_kobj(sdev, "0x04c0 page", ta->buf_04c0, SGX544_TA_04C0_BYTES,
				     &left);
		pvrsgx_kobj_drop_sent(sdev, &ta->buf_04c0, ta->sent);
	}
	if (ta->bg)
		pvrsgx_kobj_drop_sent(sdev, &ta->bg, ta->sent);
	if (ta->tail_obj) {
		drm_gem_vunmap(ta->tail_obj, &ta->tail_map);
		drm_gem_object_put(ta->tail_obj);
	}
	pvrsgx_kobj_drop_sent(sdev, &ta->state, ta->sent);
	pvrsgx_tskip_job_fini(job);
	if (ta->pb) {
		pvrsgx_pb_put(ta->pb);
		ta->pb = NULL;
	}
	kfree(ta);
	job->transfer.ta = NULL;
}

/*
 * How long a TA finish wait may take, in ms. A real vertex workload can run
 * for hundreds of milliseconds, far past a 10 ms register handshake; 0 keeps
 * the default. The wait is in pvrsgx_run_job()'s process context.
 */
static unsigned int ta_wait_ms = SGX544_TA_WAIT_MS_DEFAULT;
module_param(ta_wait_ms, uint, 0444);
MODULE_PARM_DESC(ta_wait_ms,
		 "How long a TA finish wait may take before the job fails and the GPU is reset, in ms (default 2000; 0 uses the default)");

static u64 ta_finish_timeout_us(void)
{
	unsigned int ms = READ_ONCE(ta_wait_ms);

	return (u64)(ms ?: SGX544_TA_WAIT_MS_DEFAULT) * USEC_PER_MSEC;
}

/*
 * Wait for every bit of @mask in @reg, then clear them through the register's
 * own host clear, and return what was read. Every caller runs in
 * pvrsgx_run_job(), the scheduler's run_job work: process context with no
 * spinlock held, so the poll sleeps between reads. The IRQ path only reports
 * the microkernel's SW_EVENT (pvrsgx_irq()), not the TA's finish bit, so
 * there is no interrupt to wait on.
 */
static u32 ta_wait_mask(struct pvrsgx_device *sdev, u32 reg, u32 mask, unsigned long poll_us,
			u64 timeout_us)
{
	u32 clr = reg == SGX_CR_EVENT_STATUS2 ? SGX_CR_EVENT_HOST_CLEAR2 : SGX_CR_EVENT_HOST_CLEAR;
	u32 st;

	ta_read_poll(sgx_rd, st, (st & mask) == mask, poll_us, timeout_us, false,
		     sdev, reg);
	sgx_wr(sdev, clr, st & mask);
	return st;
}

/* Wait for a short register handshake; what was read, for the caller's log. */
u32 pvrsgx_ta_wait(struct pvrsgx_device *sdev, u32 reg, u32 mask)
{
	return ta_wait_mask(sdev, reg, mask, SGX544_TA_HANDSHAKE_POLL_US,
			    SGX544_TA_HANDSHAKE_WAIT_US);
}

/*
 * One register of the TA's pass, logged as it is written: the next run's log
 * can be diffed against the list the TA was found to work with.
 */
static void ta_wr(struct pvrsgx_device *sdev, u32 reg, u32 val)
{
	if (ta_no_master(sdev, reg))
		return;
	drm_dbg(&sdev->base, "ta: 0x%04x = 0x%08x\n", reg, val);
	sgx_wr(sdev, reg, val);
}

/* The master's DPM word handed to the core; without a master the core keeps its own. */
static void ta_dpm_0750(struct pvrsgx_device *sdev)
{
	if (sdev->family->mp)
		ta_wr(sdev, SGX544_TA_DPM_0750, sgx_rd(sdev, SGX544_MASTER_4820));
}

/*
 * The last tile and the macrotile registers, from the job's tile range
 * (pvrsgx_sgx544_tiling(); sgx544-a31.md, rounds 15, 17 and 32).
 */
static void ta_wr_tiling(struct pvrsgx_device *sdev, const struct pvrsgx_job *job)
{
	const struct drm_powervr_sgx_cmd_transfer *t = &job->transfer.xfer.base;
	struct pvrsgx_sgx544_tiling tiling;

	pvrsgx_sgx544_tiling(t->last_tile_x - t->first_tile_x + 1,
			     t->last_tile_y - t->first_tile_y + 1,
			     job->transfer.samples, &tiling);
	ta_wr(sdev, SGX544_TA_MTILE_X, tiling.mtile_x);
	ta_wr(sdev, SGX544_TA_MTILE_Y, tiling.mtile_y);
	ta_wr(sdev, SGX544_TA_TILE_WH, ta_last_tile(job));
	ta_wr(sdev, SGX544_TA_MT_TILES, tiling.mt_tiles);
}

/*
 * sgx544_debug (default 0, none): the SGX544 TA pass's logs, a bit each.
 * b0 DPM: the DPM's list and page counters at each scene's start (after the
 *   list's load) and after its TA, to follow what the DPM keeps from one frame
 *   to the next (sgx544-a31.md round 40);
 * b1 DPM_RENDER_END: the same five counters once more when the completion
 *   path finds the render done, with no TA stage running (sgx544_overlap < 2).
 *   Their change from "after the hand-over" is what the 3D's page return and
 *   the end of render commit did to the TA's side (docs/porting/
 *   ta-3d-overlap.md, Q1, Q6). Either of b0 and b1 logs at every point b0 does;
 * b2 AREAS: at each scene's start, the job's areas page and what 0x0634,
 *   0x0230 and 0x0234 held before the scene wrote them;
 * b3 DCU: the events, clock gates and BIF state before each DCU invalidate,
 *   and what its wait saw (a time-out's log always has the before-snapshot);
 * b4 STORE: each render scene store's registers and events before it starts,
 *   and what its wait read and how long it took.
 */
#define SGX544_DEBUG_DPM_SHIFT			0
#define SGX544_DEBUG_DPM_FLAG			BIT(SGX544_DEBUG_DPM_SHIFT)
#define SGX544_DEBUG_DPM_RENDER_END_SHIFT	1
#define SGX544_DEBUG_DPM_RENDER_END_FLAG	BIT(SGX544_DEBUG_DPM_RENDER_END_SHIFT)
#define SGX544_DEBUG_AREAS_SHIFT		2
#define SGX544_DEBUG_AREAS_FLAG			BIT(SGX544_DEBUG_AREAS_SHIFT)
#define SGX544_DEBUG_DCU_SHIFT			3
#define SGX544_DEBUG_DCU_FLAG			BIT(SGX544_DEBUG_DCU_SHIFT)
#define SGX544_DEBUG_STORE_SHIFT		4
#define SGX544_DEBUG_STORE_FLAG			BIT(SGX544_DEBUG_STORE_SHIFT)
static unsigned int pvrsgx_sgx544_debug;
module_param_named(sgx544_debug, pvrsgx_sgx544_debug, uint, 0644);
MODULE_PARM_DESC(sgx544_debug, "SGX544 TA pass logs, a bit each: b0 the DPM counters at each scene, b1 also at the render's end, b2 the scene's store and load areas, b3 each DCU invalidate, b4 each scene store (default 0: none)");

/* Whether sgx544_debug asks for any of . */
static bool sgx544_debug(unsigned int flags)
{
	return READ_ONCE(pvrsgx_sgx544_debug) & flags;
}

static void ta_dpm_log(struct pvrsgx_device *sdev, const char *when)
{
	if (!sgx544_debug(SGX544_DEBUG_DPM_FLAG | SGX544_DEBUG_DPM_RENDER_END_FLAG))
		return;
	drm_info(&sdev->base,
		 "ta: dpm %s: 0x0700 0x%08x 0x070c 0x%08x 0x0710 0x%08x 0x0724 0x%08x 0x072c 0x%08x\n",
		 when, sgx_rd(sdev, SGX544_TA_DPM_HEAD), sgx_rd(sdev, SGX544_TA_DPM_3D_HEAD),
		 sgx_rd(sdev, SGX544_TA_DPM_PREV), sgx_rd(sdev, SGX544_TA_DPM_TAKEN),
		 sgx_rd(sdev, SGX544_TA_DPM_TAKEN2));
}

/*
 * The last render scenes' TA-data objects, to name the owner of a fault page
 * (docs/log/entries/2026-12-17-2230-sgx544-glmark2-resets.md,
 * "The stuck TPC flush"): which scene's state page, tail
 * pointers or areas the TA touched, and in which VM. run_job runs one job at a
 * time (the scheduler's credit limit is 1), so the ring needs no lock.
 * ta_fault_owner_log() names the owner on a TA wait's time-out.
 */
#define SGX544_TA_SCENE_RING_LEN	16
struct sgx544_ta_scene_rec {
	u64 seq;		/* the scene's number since the module loaded, from 1 */
	u32 pd;			/* its VM's directory */
	u32 screen;		/* its 0x0248, the tiles */
	u32 state, tail, tail_bytes, areas;
};

static struct sgx544_ta_scene_rec sgx544_ta_scene_ring[SGX544_TA_SCENE_RING_LEN];
static u64 sgx544_ta_scene_seq;

static const struct sgx544_ta_scene_rec *sgx544_ta_scene_rec_get(u64 seq)
{
	const struct sgx544_ta_scene_rec *r =
		&sgx544_ta_scene_ring[seq % SGX544_TA_SCENE_RING_LEN];

	return seq && r->seq == seq ? r : NULL;
}

/* @addr's offset in the object at @base of @bytes, or -1 when it is not in it. */
static s64 scene_rec_off(u32 addr, u32 base, u32 bytes)
{
	return base && addr >= base && addr - base < bytes ? (s64)(addr - base) : -1;
}

static void ta_fault_owner_log(struct pvrsgx_device *sdev)
{
	u32 stat = sgx_rd(sdev, SGX_CR_BIF_INT_STAT);
	u32 addr = sgx_rd(sdev, SGX_CR_BIF_FAULT) & sdev->cr->bif_fault_addr;
	const struct sgx544_ta_scene_rec *cur = sgx544_ta_scene_rec_get(sgx544_ta_scene_seq);
	u64 now = sgx544_ta_scene_seq;
	bool found = false;

	if (!(stat & sdev->cr->bif_int_stat_fault_req))
		return;
	for (u64 seq = now; seq && seq + SGX544_TA_SCENE_RING_LEN > now; seq--) {
		const struct sgx544_ta_scene_rec *r = sgx544_ta_scene_rec_get(seq);
		const char *what = NULL;
		s64 off;

		if (!r)
			break;
		off = scene_rec_off(addr, r->state, SGX544_TA_STATE_BYTES);
		if (off >= 0) {
			what = "state page";
		} else {
			off = scene_rec_off(addr, r->tail, r->tail_bytes);
			if (off >= 0) {
				what = "tail pointers";
			} else {
				off = scene_rec_off(addr, r->areas, SGX544_TA_SCENE_BYTES);
				if (off >= 0)
					what = "areas";
			}
		}
		if (!what)
			continue;
		found = true;
		drm_err(&sdev->base,
			"ta: fault page 0x%08x is scene %llu's %s + 0x%llx (%llu scenes back; its pd 0x%08x, screen 0x%08x; this scene's pd 0x%08x, screen 0x%08x)\n",
			addr, r->seq, what, off, now - seq, r->pd, r->screen,
			cur ? cur->pd : 0, cur ? cur->screen : 0);
	}
	if (!found)
		drm_err(&sdev->base, "ta: fault page 0x%08x is in none of the last %u scenes' TA objects\n",
			addr, SGX544_TA_SCENE_RING_LEN);
}

/* For a job page fault's report (pvrsgx_timedout_job()): the same owner search. */
void pvrsgx_ta_fault_owner(struct pvrsgx_device *sdev)
{
	if (sdev->family->core == PVRSGX_CORE_SGX544)
		ta_fault_owner_log(sdev);
}

/*
 * What the TA and the DPM say about a pass that stopped, on a wait that never
 * arrived: the second event register, the core's clock gates (which units are
 * still clocked), the BIF's outstanding-memory-read count, and the DPM's live
 * page state -- the words the hand-over reads (sgx544-a31.md, "The TA stall
 * against the working TA"), and each core's own events (round 40). The BIF's
 * fault state follows, from the driver's own fault report, against @pd, the
 * job's directory.
 */
static void ta_status_log(struct pvrsgx_device *sdev, u32 pd)
{
	drm_err(&sdev->base,
		"ta: EVENT_STATUS2 0x%08x, CLKGATESTATUS 0x%08x, BIF_MEM_REQ_STAT 0x%08x\n",
		sgx_rd(sdev, SGX_CR_EVENT_STATUS2), sgx_rd(sdev, sdev->cr->clkgatestatus),
		sgx_rd(sdev, SGX_CR_BIF_MEM_REQ_STAT));
	drm_err(&sdev->base,
		"ta: DPM 0x0700 0x%08x 0x070c 0x%08x 0x0710 0x%08x 0x0724 0x%08x 0x072c 0x%08x\n",
		sgx_rd(sdev, SGX544_TA_DPM_HEAD), sgx_rd(sdev, SGX544_TA_DPM_3D_HEAD),
		sgx_rd(sdev, SGX544_TA_DPM_PREV), sgx_rd(sdev, SGX544_TA_DPM_TAKEN),
		sgx_rd(sdev, SGX544_TA_DPM_TAKEN2));
	for (u32 c = 0; c < sdev->num_cores; c++)
		drm_err(&sdev->base,
			"ta: core %u: EVENT_STATUS 0x%08x, EVENT_STATUS2 0x%08x, CLKGATESTATUS 0x%08x\n",
			c, sgx_rd_core(sdev, c, SGX_CR_EVENT_STATUS),
			sgx_rd_core(sdev, c, SGX_CR_EVENT_STATUS2),
			sgx_rd_core(sdev, c, sdev->cr->clkgatestatus));
	pvrsgx_ta_hang_log(sdev);
	pvrsgx_bif_fault_log(sdev, pd);
	ta_fault_owner_log(sdev);
}

/*
 * Why a TA didn't finish, when the DPM ran out of pages. The bits stay for the host to read
 * only with an image that leaves it the TA's events (PVRSGX_UKFW_HOST_TA_EVENTS).
 */
#define SGX544_TA_EVENT_STATUS_OOM_MASK	GENMASK(2, 1)
static void ta_oom_log(struct pvrsgx_device *sdev, u32 st)
{
	if (!(st & SGX544_TA_EVENT_STATUS_OOM_MASK))
		return;
	sgx_wr(sdev, SGX_CR_EVENT_HOST_CLEAR, st & SGX544_TA_EVENT_STATUS_OOM_MASK);
	drm_err(&sdev->base, "ta: the parameter buffer ran out of pages: the scene is too large for it\n");
}

/*
 * Wait for @mask in @reg through ta_wait_mask(). -ETIMEDOUT when the event
 * never arrives, logged once with the wait's name, the status that was read and
 * what the TA and the DPM say; @pd is the job's directory, for the fault report.
 */
static int ta_wait_timeout(struct pvrsgx_device *sdev, u32 reg, u32 mask, const char *what,
			   u32 pd, unsigned long poll_us, u64 timeout_us)
{
	u32 st = ta_wait_mask(sdev, reg, mask, poll_us, timeout_us);

	drm_dbg(&sdev->base, "ta: %s 0x%08x\n", what, st);
	if ((st & mask) == mask)
		return 0;
	drm_err(&sdev->base, "ta: %s timed out (0x%04x & 0x%08x, read 0x%08x)\n", what, reg, mask,
		st);
	if (reg == SGX_CR_EVENT_STATUS)
		ta_oom_log(sdev, st);
	ta_status_log(sdev, pd);
	return SGX544_TA_ERR_TIMEOUT;
}

/* A short register handshake: 10 ms, as the probe's waits are. */
static int ta_wait(struct pvrsgx_device *sdev, u32 reg, u32 mask, const char *what, u32 pd)
{
	return ta_wait_timeout(sdev, reg, mask, what, pd, SGX544_TA_HANDSHAKE_POLL_US,
			       SGX544_TA_HANDSHAKE_WAIT_US);
}

/* The TA's workload wait: ta_wait_ms, not a handshake's 10 ms. */
static int ta_wait_finish(struct pvrsgx_device *sdev, u32 reg, u32 mask, const char *what, u32 pd)
{
	return ta_wait_timeout(sdev, reg, mask, what, pd, SGX544_TA_FINISH_POLL_US,
			       ta_finish_timeout_us());
}

void pvrsgx_ta_handover(struct pvrsgx_device *sdev, u32 base)
{
	u32 head = sgx_rd(sdev, SGX544_TA_DPM_HEAD), prev = sgx_rd(sdev, SGX544_TA_DPM_PREV);
	u32 taken = sgx_rd(sdev, SGX544_TA_DPM_TAKEN), taken2 = sgx_rd(sdev, SGX544_TA_DPM_TAKEN2);

	if (!base)
		base = sgx_rd(sdev, SGX544_TA_DPM_FREE_LIST);
	ta_wr(sdev, SGX544_TA_DPM_3D_FREE_LIST, base);
	ta_wr(sdev, SGX544_TA_DPM_3D_FREE_HEAD, head);
	ta_wr(sdev, SGX544_TA_DPM_3D_FREE_PREV, prev << SGX544_TA_PAGE_SHIFT);
	ta_wr(sdev, SGX544_TA_DPM_3D_FREE_START,
	      taken >> SGX544_TA_PAGE_SHIFT |
	      (taken2 >> SGX544_TA_PAGE_SHIFT) << SGX544_TA_PAGE_SHIFT);
	ta_wr(sdev, SGX544_TA_DPM_3D_FREE_CTL, SGX544_TA_DPM_3D_FREE_CTL_3D_VAL);
	ta_wr(sdev, SGX544_TA_DPM_3D_FREE_RUN, SGX544_TA_DPM_3D_FREE_RUN_VAL);
}

/* The directory the TA's requests go through, as the kick will find it. */
static void ta_dir_log(struct pvrsgx_device *sdev)
{
	u32 bank0 = sdev->cr->bif_bank0;

	drm_dbg(&sdev->base, "ta: dir list 0 0x%08x, BIF_BANK0 0x%08x (bank 0)\n",
		sgx_rd(sdev, SGX_CR_BIF_DIR_LIST_BASE0), bank0 ? sgx_rd(sdev, bank0) : 0);
	for (u32 c = 0; c < sdev->num_cores; c++) {
		u32 b = pvrsgx_core_bank(sdev, c);

		drm_dbg(&sdev->base, "ta: dir list 0 0x%08x, BIF_BANK0 0x%08x (core %u)\n",
			sgx_rd(sdev, b + SGX_CR_BIF_DIR_LIST_BASE0),
			bank0 ? sgx_rd(sdev, b + bank0) : 0, c);
	}
}

/*
 * The TA's registers, in the order the tablet ran them (sgx544-a31.md, "A TA
 * pass"): the BIF put on the job's directory, the DPM's free-list load, the
 * state page and the clear, the tiling set at the kernel's addresses, the kick,
 * then the hand-over to the 3D. The 3D's own registers come after, from
 * pvrsgx_transfer_sgx544_setup().
 *
 * What each register does beyond its name is not known; the values are the
 * working render's, carried over as they were.
 *
 * A wait that never arrives ends the pass here: the hand-over would give the 3D
 * the TA's half-made counters, and the 3D writing through that free list hangs
 * the SoC. The caller fails the job and resets the core.
 */
static int ta_pass(struct pvrsgx_job *job)
{
	struct pvrsgx_device *sdev = job->ctx->sdev;
	struct pvrsgx_ta_ctx *ta = job->transfer.ta;
	const struct drm_powervr_sgx_ext_sgx544_ta *e = &job->transfer.xfer.sgx544_ta;
	u32 pd = pvrsgx_mmu_pd_addr(job->ctx->vm->mmu);
	u32 seq = PVRSGX_PROBE(pvrsgx_sgx544_ta_first_seq);
	u32 err;

	ta->sent = true;

	/* The DPM's free list, as new: the PB's own range and thresholds. */
	pvrsgx_pb_freelist_reset(ta->pb);
	ta_wr(sdev, SGX544_TA_DPM_FREE_LIST, kobj_va(ta->pb->freelist));
	ta_wr(sdev, SGX544_TA_DPM_FREE_RANGE, ta->last << SGX544_TA_PAGE_SHIFT | ta->first);
	ta_wr(sdev, SGX544_TA_DPM_FREE_TAIL, (ta->last - 1) << SGX544_TA_PAGE_SHIFT);
	ta_wr(sdev, SGX544_TA_DPM_FREE_NEXT, SGX544_TA_DPM_FREE_NEXT_NONE_VAL);
	ta_wr(sdev, SGX544_TA_DPM_TA_THRESH, ta->pb->ta_pages);
	ta_wr(sdev, SGX544_TA_DPM_ZLS_THRESH, ta->pb->zls_pages);
	ta_wr(sdev, SGX544_TA_DPM_PDS_THRESH, ta->pb->zls_pages | SGX544_TA_DPM_THRESH_HIGH_FLAG);
	if (seq & SGX544_TA_FIRST_SEQ_PB_LOAD_FLAG) {
		ta_wr(sdev, SGX544_TA_DPM_CTL,
		      ((struct pvrsgx_fw_pb_desc *)kobj_cpu(ta->pb->desc))->pds_threshold);
		ta_wr(sdev, SGX544_MASTER_480C, SGX544_MASTER_480C_RAW);
		ta_wr(sdev, SGX544_TA_DPM_STATE_CTL, SGX544_TA_DPM_STATE_LOAD_HW_VAL);
	} else {
		ta_wr(sdev, SGX544_TA_DPM_CTL, SGX544_TA_DPM_CTL_LOAD_VAL);
		ta_wr(sdev, SGX544_TA_DPM_STATE_CTL, SGX544_TA_DPM_STATE_LOAD_VAL);
	}
	ta_wr(sdev, SGX544_TA_DPM_FREE_CTL, SGX544_TA_DPM_FREE_LOAD_VAL);
	err = ta_wait(sdev, SGX_CR_EVENT_STATUS2, SGX544_TA_EVENT_STATUS2_FREE_LOADED_FLAG,
		      SGX544_TA_WAIT_FREE_LIST, pd);
	if (err)
		return err;

	/* The state table's slot and the state page. */
	ta_wr(sdev, SGX544_TA_DPM_SLOT, SGX544_TA_DPM_SLOT_RENDER_VAL);
	ta_wr(sdev, SGX544_TA_DPM_STATE_PAGE, kobj_va(ta->state));

	if (PVRSGX_PROBE(pvrsgx_sgx544_ta_kick_set) & SGX544_TA_KICK_SET_TA_RESET_FLAG) {
		u32 sr = sgx_rd(sdev, SGX_CR_SOFT_RESET);

		ta_wr(sdev, SGX_CR_SOFT_RESET, sr | SGX_CR_SOFT_RESET_TA_RESET);
		ta_wr(sdev, SGX_CR_SOFT_RESET, sr & ~SGX_CR_SOFT_RESET_TA_RESET);
	}

	/* The state and control clear (b0 of sgx544_ta_first_seq: after the tiling set). */
	if (!(seq & SGX544_TA_FIRST_SEQ_CLEAR_FLAG)) {
		ta_wr(sdev, SGX544_TA_DPM_CLEAR_A, SGX544_TA_DPM_CLEAR_RUN_VAL);
		ta_wr(sdev, SGX544_TA_DPM_CLEAR_B, SGX544_TA_DPM_CLEAR_RUN_VAL);
		err = ta_wait(sdev, SGX_CR_EVENT_STATUS, SGX544_TA_EVENT_STATUS_CLEARED_VAL,
			      SGX544_TA_WAIT_CLEARED, pd);
		if (err)
			return err;
	}

	/* The TA's request base and the tiling set, at the kernel's addresses. */
	ta_wr(sdev, SGX_CR_BIF_TA_REQ_BASE, ta->pb->base);
	if (PVRSGX_PROBE(pvrsgx_sgx544_ta_3d_base))
		ta_wr(sdev, SGX_CR_BIF_3D_REQ_BASE, ta->pb->base);
	ta_wr(sdev, SGX544_TA_TILE_X, job->transfer.samples > 1 ?
	      SGX544_TA_TILE_X_4X_RAW_MASK : SGX544_TA_TILE_NONE_VAL);
	ta_wr_tiling(sdev, job);
	ta_wr(sdev, SGX544_TA_TILE_TA_FLAGS, SGX544_TA_TILE_TA_FLAGS_RENDER_VAL);
	/*
	 * The region array: the TA marks it and the 3D walks it, so both take the
	 * one address the client gave (sgx544-a31.md, step 4b's design).
	 */
	ta_wr(sdev, SGX544_TA_TILE_RGN, (u32)job->transfer.xfer.sgx544_transfer_regions
								.region_headers_addr);
	ta_wr(sdev, SGX544_TA_TILE_TAIL, kobj_va(ta->tail));
	ta_wr(sdev, SGX544_TA_TILE_VDM, (u32)e->vdm_addr);
	ta_wr(sdev, SGX544_TA_TILE_MISC, SGX544_TA_TILE_MISC_RENDER_VAL);
	ta_wr(sdev, SGX544_TA_TILE_COLOR, SGX544_TA_TILE_COLOR_CLEAR_VAL);
	ta_wr(sdev, SGX544_TA_TILE_COLOR2, SGX544_TA_TILE_COLOR_CLEAR_VAL);
	ta_wr(sdev, SGX544_TA_TILE_SCREEN, pvrsgx_ta_screen(e));
	ta_wr(sdev, SGX544_TA_TILE_SAMPLES, ta_sample_pos(job));
	ta_wr(sdev, SGX544_TA_TILE_SAMPLE_POS, SGX544_TA_TILE_SAMPLE_POS_CENTER_VAL);
	ta_wr(sdev, SGX544_TA_TILE_SAMPLE_CTL, SGX544_TA_TILE_SAMPLE_CTL_RENDER_VAL);
	ta_wr(sdev, SGX544_TA_TILE_EVENT, SGX544_TA_TILE_EVENT_RENDER_VAL);
	ta_wr(sdev, SGX544_TA_TILE_TAIL_CTL, SGX544_TA_TILE_TAIL_CTL_ON_VAL);

	if (PVRSGX_PROBE(pvrsgx_sgx544_ta_kick_set) & SGX544_TA_KICK_SET_MASTER_BUF_FLAG) {
		ta_wr(sdev, SGX544_MASTER_4800, SGX544_MASTER_4800_RAW);
		ta_wr(sdev, SGX544_MASTER_SCENE_BUF, kobj_va(ta->tail) +
		      SGX544_MASTER_SCENE_BUF_OFF);
		ta_wr(sdev, SGX544_MASTER_4808, SGX544_MASTER_4808_RAW);
		ta_wr(sdev, SGX544_MASTER_480C, SGX544_MASTER_480C_RAW);
		drm_info(&sdev->base, "ta: master 0x4800-0x480c read back 0x%08x 0x%08x 0x%08x 0x%08x\n",
			 sgx_rd(sdev, SGX544_MASTER_4800), sgx_rd(sdev, SGX544_MASTER_SCENE_BUF),
			 sgx_rd(sdev, SGX544_MASTER_4808), sgx_rd(sdev, SGX544_MASTER_480C));
	}
	if (PVRSGX_PROBE(pvrsgx_sgx544_ta_kick_set) & SGX544_TA_KICK_SET_INVAL_FLAG) {
		u32 done;

		ta_wr(sdev, SGX_CR_PDS_INV0, SGX544_INVAL_RUN_VAL);
		ta_wr(sdev, SGX_CR_PDS_INV_CSC, SGX544_INVAL_RUN_VAL);
		ta_wr(sdev, SGX544_CR_USE_INVAL, SGX544_INVAL_RUN_VAL);
		udelay(SGX544_INVAL_SETTLE_US);
		done = sgx_rd(sdev, SGX544_CR_INV_DONE);
		drm_info(&sdev->base, "ta: invalidate done bits 0x%08x\n", done);
		ta_wr(sdev, SGX544_CR_INV_DONE_CLEAR, done);
	}
	if (PVRSGX_PROBE(pvrsgx_sgx544_ta_kick_set) & SGX544_TA_KICK_SET_ZERO_BUF_FLAG)
		ta_wr(sdev, SGX544_TA_ZERO_BUF_REG, kobj_va(ta->tail) + SGX544_TA_ZERO_BUF_OFF);
	if (PVRSGX_PROBE(pvrsgx_sgx544_ta_kick_set) & SGX544_TA_KICK_SET_DRAW_FLAGS_FLAG)
		ta_wr(sdev, SGX544_TA_TILE_TA_FLAGS, SGX544_TA_TILE_TA_FLAGS_DRAW_VAL);
	if (PVRSGX_PROBE(pvrsgx_sgx544_ta_kick_set) & SGX544_TA_KICK_SET_CLIENT_TAIL_FLAG)
		ta_wr(sdev, SGX544_TA_TILE_TAIL,
		      (u32)job->transfer.xfer.sgx544_transfer_regions.region_headers_addr +
		      SGX544_TA_CLIENT_TAIL_OFF);
	if (PVRSGX_PROBE(pvrsgx_sgx544_ta_kick_set) & SGX544_TA_KICK_SET_IDLE_FLAG) {
		ta_wr(sdev, SGX544_TA_DPM_FREE_CTL, SGX544_TA_TRIGGER_IDLE_VAL);
		ta_wr(sdev, SGX544_TA_DPM_CLEAR_A, SGX544_TA_TRIGGER_IDLE_VAL);
		ta_wr(sdev, SGX544_TA_DPM_CLEAR_B, SGX544_TA_TRIGGER_IDLE_VAL);
		ta_wr(sdev, SGX544_CR_0CD0, SGX544_CR_0CD0_RESET_RAW);
	}
	if (PVRSGX_PROBE(pvrsgx_sgx544_ta_kick_set) & SGX544_TA_KICK_SET_EXTENT_FLAG) {
		ta_wr(sdev, SGX544_TA_TILE_EXTENT_X, SGX544_TA_TILE_EXTENT_RAW);
		ta_wr(sdev, SGX544_TA_TILE_EXTENT_Y, SGX544_TA_TILE_EXTENT_RAW);
	}
	if (PVRSGX_PROBE(pvrsgx_sgx544_ta_kick_set) & SGX544_TA_KICK_SET_DPM_FLAG) {
		ta_wr(sdev, SGX544_TA_DPM_3D_FREE_LIST, kobj_va(ta->pb->freelist));
		ta_wr(sdev, SGX544_TA_DPM_3D_FREE_HEAD, SGX544_TA_DPM_0604_RAW);
		ta_wr(sdev, SGX544_TA_DPM_3D_FREE_PREV, SGX544_TA_DPM_064C_RAW);
		ta_wr(sdev, SGX544_TA_DPM_3D_FREE_START, SGX544_TA_DPM_0660_RAW);
	}
	if (PVRSGX_PROBE(pvrsgx_sgx544_ta_kick_set) & SGX544_TA_KICK_SET_DPM_LAST_FLAG) {
		ta_wr(sdev, SGX544_TA_DPM_063C, SGX544_TA_DPM_063C_RAW);
		ta_wr(sdev, SGX544_TA_DPM_0644, ta->last);
	}

	if (seq & SGX544_TA_FIRST_SEQ_ZEROS_FLAG) {
		ta_wr(sdev, SGX544_CR_0A04, SGX544_CR_ZERO_VAL);
		ta_wr(sdev, SGX544_CR_0AA0, SGX544_CR_ZERO_VAL);
		ta_wr(sdev, SGX544_CR_0388, SGX544_CR_ZERO_VAL);
		ta_wr(sdev, SGX544_CR_0A74, (sgx_rd(sdev,
						    SGX544_CR_0A74) & ~SGX544_CR_0A74_FIELD_MASK) |
		      SGX544_CR_0A74_FIELD_RAW);
		ta_wr(sdev, SGX544_CR_0C74, sgx_rd(sdev, SGX544_CR_0C74) & ~SGX544_CR_0C74_B9_FLAG);
	}
	if (seq & SGX544_TA_FIRST_SEQ_CLEAR_FLAG) {
		u32 ta_flags = sgx_rd(sdev, SGX544_TA_TILE_TA_FLAGS);

		if (seq & SGX544_TA_FIRST_SEQ_INVAL_FLAG) {
			u32 done = 0;

			ta_wr(sdev, SGX544_CR_0810, SGX544_INVAL_RUN_VAL);
			err = ta_wait(sdev, SGX_CR_EVENT_STATUS2,
				      SGX544_TA_EVENT_STATUS2_0810_DONE_FLAG,
				      SGX544_TA_WAIT_INVAL, pd);
			if (err)
				return err;
			ta_wr(sdev, SGX544_CR_0808, SGX544_INVAL_RUN_VAL);
			err = ta_wait(sdev, SGX_CR_EVENT_STATUS,
				      SGX544_TA_EVENT_STATUS_0808_DONE_FLAG,
				      SGX544_TA_WAIT_INVAL, pd);
			if (err)
				return err;
			ta_wr(sdev, SGX_CR_PDS_INV0, SGX544_INVAL_RUN_VAL);
			ta_wr(sdev, SGX_CR_PDS_INV_CSC, SGX544_INVAL_RUN_VAL);
			for (int i = 0; i < SGX544_MASTER_POLL_TRIES; i++) {
				done = sgx_rd(sdev, SGX544_CR_INV_DONE);
				if ((done & SGX544_CR_INV_DONE_TA_MASK) ==
				    SGX544_CR_INV_DONE_TA_MASK)
					break;
				udelay(SGX544_MASTER_POLL_US);
			}
			ta_wr(sdev, SGX544_CR_INV_DONE_CLEAR, SGX544_CR_INV_DONE_TA_MASK);
			ta_wr(sdev, SGX544_CR_USE_INVAL, SGX544_INVAL_RUN_VAL);
			if (seq & SGX544_TA_FIRST_SEQ_SLC_FLAG) {
				ta_wr(sdev, SGX544_CR_SLC_CMD, SGX544_CR_SLC_CMD_RAW);
				ta_poll_log(sdev, SGX544_CR_SLC_STATUS,
					    SGX544_CR_SLC_STATUS_DONE_FLAG);
				ta_wr(sdev, SGX544_CR_SLC_ACK, SGX544_CR_SLC_ACK_RAW);
			}
			drm_info(&sdev->base, "ta: first-kick invalidates, 0x0138 0x%08x\n", done);
		}
		if (seq & SGX544_TA_FIRST_SEQ_MASTER_FLAG) {
			ta_wr(sdev, SGX544_MASTER_435C, SGX544_MASTER_CMD_CLEAR_VAL);
			ta_wr(sdev, SGX544_MASTER_CMD, SGX544_MASTER_CMD_CLEAR_VAL);
		}
		ta_wr(sdev, SGX544_TA_RGN_REQUESTER, SGX544_TA_RGN_REQUESTER_RUN_VAL);
		ta_wr(sdev, SGX544_TA_DPM_SLOT,
		      (sgx_rd(sdev, SGX544_TA_DPM_SLOT) & ~SGX544_TA_DPM_SLOT_RUN_FLAG) |
		      SGX544_TA_DPM_SLOT_RENDER_VAL);
		ta_wr(sdev, SGX544_TA_DPM_CLEAR_A, SGX544_TA_DPM_CLEAR_RUN_VAL);
		ta_wr(sdev, SGX544_TA_DPM_CLEAR_B, SGX544_TA_DPM_CLEAR_RUN_VAL);
		ta_wr(sdev, SGX544_TA_CLEAR_KICK, SGX544_TA_CLEAR_KICK_CLEAR_VAL);
		err = ta_wait(sdev, SGX_CR_EVENT_STATUS, SGX544_TA_EVENT_STATUS_FIRST_CLEARED_VAL,
			      SGX544_TA_WAIT_FIRST_CLEARED, pd);
		if (err)
			return err;
		err = ta_wait(sdev, SGX_CR_EVENT_STATUS2, SGX544_TA_EVENT_STATUS2_CLEAR_DONE_FLAG,
			      SGX544_TA_WAIT_CLEAR_DONE, pd);
		if (err)
			return err;
		if (seq & SGX544_TA_FIRST_SEQ_MASTER_FLAG) {
			ta_poll_log(sdev, SGX544_MASTER_CMD_STATUS, SGX544_MASTER_CMD_BIT0_FLAG);
			ta_poll_log(sdev, SGX544_MASTER_CMD_DONE, SGX544_MASTER_CMD_BIT0_FLAG);
			ta_wr(sdev, SGX544_MASTER_CMD_ACK, SGX544_MASTER_CMD_CLEAR_VAL);
			ta_dpm_0750(sdev);
		}
		ta_wr(sdev, SGX544_TA_TILE_EVENT, SGX544_TA_TILE_EVENT_RENDER_VAL);
		for (u32 c = 0; c < sdev->num_cores; c++)
			sgx_wr_core(sdev, c, SGX544_TA_TILE_EVENT, SGX544_TA_TILE_EVENT_RENDER_VAL);
		ta_wr(sdev, SGX544_TA_TILE_TA_FLAGS, ta_flags | SGX544_TA_TA_FLAGS_KICK_FLAG);
		drm_info(&sdev->base, "ta: first-kick clear done; 0x0218 0x%08x 0x0750 0x%08x\n",
			 sgx_rd(sdev, SGX544_TA_TILE_TA_FLAGS), sgx_rd(sdev, SGX544_TA_DPM_0750));
	}

	/* The kick, and the wait for the TA to finish. */
	ta_dir_log(sdev);
	ta_tail_log(sdev, ta, "before the kick");
	ta_wr(sdev, SGX544_TA_KICK, SGX544_TA_KICK_RUN_VAL);
	err = ta_wait_finish(sdev, SGX_CR_EVENT_STATUS, SGX544_TA_EVENT_STATUS_TA_FINISHED_FLAG,
			     SGX544_TA_WAIT_FINISHED, pd);
	if (err)
		return err;
	ta_slc_after(sdev);
	ta_tail_log(sdev, ta, "after the draw kick");

	/* Bring-up: the closing kick of the working scene's two (sgx544_ta_kick2_off). */
	if (PVRSGX_PROBE(pvrsgx_sgx544_ta_kick2_off) && (seq & SGX544_TA_FIRST_SEQ_STORE_FLAG)) {
		u32 tail = sgx_rd(sdev, SGX544_TA_TILE_TAIL);

		ta_wr(sdev, SGX544_TA_DPM_STATE_PAGE, kobj_va(ta->state));
		ta_wr(sdev, SGX544_TA_DPM_CLEAR_A, SGX544_TA_DPM_STORE_VAL);
		err = ta_wait(sdev, SGX_CR_EVENT_STATUS, BIT(SGX544_TA_EVENT_STATUS_STORED_SHIFT),
			      SGX544_TA_WAIT_STORE, pd);
		if (err)
			return err;
		ta_wr(sdev, SGX544_TA_DPM_STATE_STORE, kobj_va(ta->tail) + SGX544_TA_AREA_DPM_OFF);
		ta_wr(sdev, SGX544_TA_DPM_CLEAR_B, SGX544_TA_DPM_STORE_VAL);
		ta_wr(sdev, SGX544_TA_CTL_STORE, kobj_va(ta->tail) + SGX544_TA_AREA_CTL_OFF);
		ta_wr(sdev, SGX544_TA_CLEAR_KICK, SGX544_TA_CLEAR_KICK_STORE_VAL);
		ta_wr(sdev, SGX544_TA_TILE_TAIL, tail);
		ta_wr(sdev, SGX544_TA_STORE_0224, SGX544_TA_STORE_0224_RAW);
		err = ta_wait(sdev, SGX_CR_EVENT_STATUS, SGX544_TA_EVENT_STATUS_STORE_DONE_VAL,
			      SGX544_TA_WAIT_STORE, pd);
		if (err)
			return err;
		ta_master_cmd(sdev, ta, SGX544_MASTER_CMD_STORE_VAL);
		drm_info(&sdev->base, "ta: store done\n");
		ta_slc_after(sdev);
		ta_tail_log(sdev, ta, "after the store");
	}
	if (PVRSGX_PROBE(pvrsgx_sgx544_ta_kick2_off) && (seq & SGX544_TA_FIRST_SEQ_LOAD_FLAG)) {
		ta_wr(sdev, SGX544_TA_DPM_STATE_PAGE, kobj_va(ta->state));
		ta_wr(sdev, SGX544_TA_DPM_CLEAR_A, SGX544_TA_DPM_LOAD_VAL);
		err = ta_wait(sdev, SGX_CR_EVENT_STATUS, BIT(SGX544_TA_EVENT_STATUS_LOADED_SHIFT),
			      SGX544_TA_WAIT_LOAD, pd);
		if (err)
			return err;
		ta_wr(sdev, SGX544_TA_DPM_STATE_STORE, kobj_va(ta->tail) + SGX544_TA_AREA_DPM_OFF);
		ta_wr(sdev, SGX544_TA_DPM_CLEAR_B, SGX544_TA_DPM_LOAD_VAL);
		ta_wr(sdev, SGX544_TA_CTL_LOAD, kobj_va(ta->tail) + SGX544_TA_AREA_CTL_OFF);
		ta_wr(sdev, SGX544_TA_CLEAR_KICK, SGX544_TA_CLEAR_KICK_LOAD_VAL);
		udelay(SGX544_INVAL_SETTLE_US);
		drm_info(&sdev->base, "ta: load: EVENT_STATUS 0x%08x\n",
			 sgx_rd(sdev, SGX_CR_EVENT_STATUS));
		ta_master_cmd(sdev, ta, SGX544_MASTER_CMD_LOAD_VAL);
		ta_dpm_0750(sdev);
	}
	if (PVRSGX_PROBE(pvrsgx_sgx544_ta_kick2_off)) {
		ta_wr(sdev, SGX544_TA_TILE_TA_FLAGS, SGX544_TA_TILE_TA_FLAGS_RENDER_VAL);
		ta_wr(sdev, SGX544_TA_TILE_VDM,
		      (u32)e->vdm_addr + PVRSGX_PROBE(pvrsgx_sgx544_ta_kick2_off));
		ta_wr(sdev, SGX544_TA_KICK, SGX544_TA_KICK_RUN_VAL);
		err = ta_wait_finish(sdev, SGX_CR_EVENT_STATUS,
				     SGX544_TA_EVENT_STATUS_TA_FINISHED_FLAG,
				     SGX544_TA_WAIT_FINISHED, pd);
		if (err)
			return err;
		ta_slc_after(sdev);
		ta_tail_log(sdev, ta, "after the closing kick");
	}

	/* The 3D's free list from the TA's live counters. */
	pvrsgx_ta_handover(sdev, 0);
	err = ta_wait(sdev, SGX_CR_EVENT_STATUS2, SGX544_TA_EVENT_STATUS2_HANDOVER_DONE_FLAG,
		      SGX544_TA_WAIT_HANDOVER, pd);
	if (!err)
		ta_tail_log(sdev, ta, "after the hand-over");
	if (!err)
		ta_dump(job);
	return err;
}

/*
 * A render's scene (sgx544-a31-plan.md, stage 7, "The SGX544 render job"): the
 * steps of the plan pvrsgx_sgx544_ta_plan() made at submit, which
 * pvrsgx_sgx544_ta_run() calls in order. Each is the register sequence the
 * bring-up proved (sgx544_ta_first_seq 255, sgx544_ta_kick_set b6,
 * sgx544_ta_kick2_off: runs m1-o255 and the twelfth round), as code: a render
 * reads none of those parameters. The store and load areas and the master's
 * buffer are the job's own (@areas), apart from the tail pointers.
 */

static u32 scene_area(struct pvrsgx_ta_ctx *ta, u32 off, u32 bytes, u32 core)
{
	if (off == SGX544_TA_SCENE_DPM_OFF && core >= SGX544_TA_SCENE_DPM_LOW_CORES)
		return kobj_va(ta->areas) + SGX544_TA_SCENE_DPM_HIGH_OFF +
		       (core - SGX544_TA_SCENE_DPM_LOW_CORES) * bytes;
	return kobj_va(ta->areas) + off + core * bytes;
}

/* One register in core @core's bank, logged as ta_wr()'s are. */
static void ta_wr_core(struct pvrsgx_device *sdev, u32 core, u32 reg, u32 val)
{
	drm_dbg(&sdev->base, "ta: core %u 0x%04x = 0x%08x\n", core, reg, val);
	sgx_wr_core(sdev, core, reg, val);
}

/* A scene with per-core arrays: every core runs the TA, each on its own. */
static bool scene_per_core(const struct pvrsgx_sgx544_ta_scene *s)
{
	return s->ncores > PVRSGX_SGX544_TA_CORES;
}

/* Core @core's tail pointers. */
static u32 scene_tail(struct pvrsgx_ta_ctx *ta, u32 core)
{
	return kobj_va(ta->tail) + core * ta->tail_core_bytes;
}

/* The master's command @cmd on the scene's buffer (1 clear, 2 load, 4 store). */
static void scene_master_cmd(struct pvrsgx_device *sdev, struct pvrsgx_ta_ctx *ta, u32 cmd)
{
	ta_wr(sdev, SGX544_MASTER_SCENE_BUF, scene_area(ta, SGX544_TA_SCENE_MASTER_OFF, 0, 0));
	ta_wr(sdev, SGX544_MASTER_CMD, cmd);
	ta_poll_log(sdev, SGX544_MASTER_CMD_DONE, cmd);
	ta_wr(sdev, SGX544_MASTER_CMD_ACK, cmd);
}

/*
 * The store and load area registers, 0x0634 (the DPM's control area), 0x0230
 * (the TA's control store) and 0x0234 (its load), are one set in bank 0 and
 * each core's bank, kept from one job to the next (docs/log/entries/
 * 2026-12-17-2230-sgx544-glmark2-resets.md, "Stale DPM area registers").
 * The first kick's clear (0x0694 = 0x0698 = 2, 0x024c = 1) and the first
 * store's 0x0694 = 1 run before scene_store() names this scene's areas, so
 * without these writes they act on the last job's areas: a page of another
 * context's VM, or one a restart has unmapped. So:
 * - scene_begin() writes all three, in bank 0 and every core's bank, with
 *   0x062c, before the first kick's clear (the order a working first kick
 *   has, docs/UKERNEL.md, "A first kick");
 * - scene_store() writes 0x0634 before 0x0694 = 1 as well as after its wait;
 * - a per-core scene's store wait for b7/b10/b19 is done when the master or
 *   every core has the bits, as scene_kick_wait()'s for b13, with the bits
 *   cleared on the master and the cores before the store starts.
 * sgx544_debug b2 logs, at each scene's start, the job's areas page and what
 * the three registers held before it wrote them.
 */

/* The cores whose banks hold area registers: the device's, at most the scene's maximum. */
static u32 scene_area_cores(struct pvrsgx_device *sdev)
{
	return min_t(u32, sdev->num_cores, PVRSGX_SGX544_MAX_CORES);
}

/* @reg = core 0's area in bank 0, and each core's own area in its bank. */
static void scene_area_wr(struct pvrsgx_device *sdev, struct pvrsgx_ta_ctx *ta, u32 reg, u32 off,
			  u32 bytes)
{
	ta_wr(sdev, reg, scene_area(ta, off, bytes, SGX544_TA_SCENE_CORE));
	for (u32 c = 0; c < scene_area_cores(sdev); c++)
		ta_wr_core(sdev, c, reg, scene_area(ta, off, bytes, c));
}

static void scene_area_log(struct pvrsgx_device *sdev, struct pvrsgx_job *job,
			   struct pvrsgx_ta_ctx *ta)
{
	if (!sgx544_debug(SGX544_DEBUG_AREAS_FLAG))
		return;
	drm_info(&sdev->base,
		 "ta: areas: scene %llu pd 0x%08x screen 0x%08x: job 0x%08x (state 0x%08x tail 0x%08x + 0x%x); before: bank 0 0x0634 0x%08x 0x0230 0x%08x 0x0234 0x%08x\n",
		 sgx544_ta_scene_seq, pvrsgx_mmu_pd_addr(job->ctx->vm->mmu),
		 pvrsgx_ta_screen(&job->transfer.xfer.sgx544_ta),
		 kobj_va(ta->areas), kobj_va(ta->state), kobj_va(ta->tail),
		 (u32)ta->tail->node.size,
		 sgx_rd(sdev, SGX544_TA_DPM_STATE_STORE), sgx_rd(sdev, SGX544_TA_CTL_STORE),
		 sgx_rd(sdev, SGX544_TA_CTL_LOAD));
	for (u32 c = 0; c < scene_area_cores(sdev); c++)
		drm_info(&sdev->base, "ta: areas: before: core %u 0x0634 0x%08x 0x0230 0x%08x 0x0234 0x%08x\n",
			 c, sgx_rd_core(sdev, c, SGX544_TA_DPM_STATE_STORE),
			 sgx_rd_core(sdev, c, SGX544_TA_CTL_STORE),
			 sgx_rd_core(sdev, c, SGX544_TA_CTL_LOAD));
}

/*
 * Bring-up (SGX544 render scene, default none): reg,value pairs written at the
 * end of scene_begin(), before the first kick, over the kernel's own values: to
 * try the TA registers that decide where the DPM files a scene's pages
 * (sgx544-a31.md, "Twenty-third round").
 */
#define SGX544_TA_SCENE_REGS_WORDS	32
#if IS_ENABLED(CONFIG_DRM_POWERVR_SGX_BRINGUP_PROBES)
static unsigned int pvrsgx_sgx544_ta_scene_regs[SGX544_TA_SCENE_REGS_WORDS];
static int pvrsgx_sgx544_ta_scene_regs_n;
module_param_array_named(sgx544_ta_scene_regs, pvrsgx_sgx544_ta_scene_regs, uint,
			 &pvrsgx_sgx544_ta_scene_regs_n, 0644);
MODULE_PARM_DESC(sgx544_ta_scene_regs, "Bring-up (SGX544): reg,value pairs written before a render scene's first TA kick (default none)");
#else
static const unsigned int pvrsgx_sgx544_ta_scene_regs[SGX544_TA_SCENE_REGS_WORDS];
static const int pvrsgx_sgx544_ta_scene_regs_n;
#endif
#define SGX544_TA_SCENE_REG_PAIR_WORDS	2
#define SGX544_TA_SCENE_REG_MAX		0x10000

/*
 * Bring-up (SGX544 render scene, round 24):
 * sgx544_ta_load_sel: 0x0664 at the scene's free-list load, in place of
 *   SGX544_TA_DPM_STATE_LOAD_HW_VAL (0: that value). The hardware's microkernel
 *   writes 3 or 7 there, never 1 (O 2026-12-15).
 * sgx544_ta_scene_pre b0: the 3D's side of the DPM loaded (the hand-over form)
 *   once before the first TA kick, as the hardware's is always loaded then.
 */
#if IS_ENABLED(CONFIG_DRM_POWERVR_SGX_BRINGUP_PROBES)
static unsigned int pvrsgx_sgx544_ta_load_sel;
module_param_named(sgx544_ta_load_sel, pvrsgx_sgx544_ta_load_sel, uint, 0644);
MODULE_PARM_DESC(sgx544_ta_load_sel, "Bring-up (SGX544): 0x0664 at a render scene's free-list load (default 0: 1)");
#else
static const unsigned int pvrsgx_sgx544_ta_load_sel;
#endif
#if IS_ENABLED(CONFIG_DRM_POWERVR_SGX_BRINGUP_PROBES)
static unsigned int pvrsgx_sgx544_ta_scene_pre;
module_param_named(sgx544_ta_scene_pre, pvrsgx_sgx544_ta_scene_pre, uint, 0644);
MODULE_PARM_DESC(sgx544_ta_scene_pre, "Bring-up (SGX544): b0 the 3D's DPM side loaded before a render scene's first TA kick (default 0)");
#else
static const unsigned int pvrsgx_sgx544_ta_scene_pre;
#endif
#define SGX544_TA_SCENE_PRE_3D_LOAD_FLAG	BIT(0)

/*
 * SGX544 overlap (default 0): 0x0664 at the free-list load of a scene whose TA
 * starts while another scene's 3D, on the other PB half, is running; 0 keeps
 * the serial value (sgx544_ta_load_sel's). The DDK writes a mask of which PBs
 * differ there (docs/UKERNEL.md, "0x664"); with halves the TA's and the 3D's
 * lists differ, so 5 (b0 and b2) is the candidate to A/B against the default
 * (docs/porting/ta-3d-overlap.md, unknown U1).
 */
static unsigned int pvrsgx_sgx544_ovl_load_sel;
module_param_named(sgx544_ovl_load_sel, pvrsgx_sgx544_ovl_load_sel, uint, 0644);
MODULE_PARM_DESC(sgx544_ovl_load_sel, "SGX544 overlap: 0x0664 at a TA free-list load made while another scene's 3D runs (default 0: the serial value)");

/* The free list's load, the state page, the TA's base and the tiling set, the zeros. */
/*
 * The scene's start-up writes outside the TA's own set (0x0a04, 0x0aa0, 0x0388,
 * 0x0a74's field, 0x0c74 b9), which the 3D's kick writes too (0x0a74): with a
 * 3D running they may belong to it (docs/porting/ta-3d-overlap.md, unknown U2).
 */
static void scene_begin_late(struct pvrsgx_device *sdev)
{
	ta_wr(sdev, SGX544_CR_0A04, SGX544_CR_ZERO_VAL);
	ta_wr(sdev, SGX544_CR_0AA0, SGX544_CR_ZERO_VAL);
	ta_wr(sdev, SGX544_CR_0388, SGX544_CR_ZERO_VAL);
	ta_wr(sdev, SGX544_CR_0A74, (sgx_rd(sdev, SGX544_CR_0A74) & ~SGX544_CR_0A74_FIELD_MASK) |
	      SGX544_CR_0A74_FIELD_RAW);
	ta_wr(sdev, SGX544_CR_0C74, sgx_rd(sdev, SGX544_CR_0C74) & ~SGX544_CR_0C74_B9_FLAG);
}

/*
 * SGX544 overlap (default 0): 1 leaves scene_begin_late()'s writes, when a 3D
 * is running beside the scene's TA, to the scene's 3D stage (unknown U2's A/B).
 */
static unsigned int pvrsgx_sgx544_ovl_begin_late;
module_param_named(sgx544_ovl_begin_late, pvrsgx_sgx544_ovl_begin_late, uint, 0644);
MODULE_PARM_DESC(sgx544_ovl_begin_late, "SGX544 overlap: a TA beside a running 3D leaves 0x0a04/0x0aa0/0x0388/0x0a74/0x0c74 to its own 3D stage (default 0: written at the scene's start as always)");

/*
 * Bring-up: a wait between the free list's load and the rest of the scene's
 * start, beside a running 3D, so that the 3D's returns come before the TA takes
 * its first page: the order the hang needs, on purpose.
 */
static unsigned int pvrsgx_sgx544_ovl_load_wait_us;
module_param_named(sgx544_ovl_load_wait_us, pvrsgx_sgx544_ovl_load_wait_us, uint, 0644);
MODULE_PARM_DESC(sgx544_ovl_load_wait_us, "Bring-up (SGX544 overlap): microseconds to wait after the free list's load of a TA beside a running 3D (default 0; at most 100000)");
#define SGX544_OVL_LOAD_WAIT_MAX_US	100000u
#define SGX544_OVL_LOAD_WAIT_SLACK_US	100u

/*
 * SGX544 overlap: the DPM's two state slots (ta-3d-single-list.md, section 10). 0x0630's b0
 * is the slot of the scene being started, b1 the 3D's, b2 the TA's; 0x062c and 0x0674 are
 * the slots' state pages.
 * 0 (default): the TA on slot 0, its state moved to slot 1 at the hand-over, b1 left at 0.
 * 1: the same, and b1 and 0x0674 name slot 1 for the 3D.
 * 2: the TA on the slot the 3D does not have, no move: the 3D goes on with the TA's slot.
 */
static unsigned int pvrsgx_sgx544_ovl_slots;
module_param_named(sgx544_ovl_slots, pvrsgx_sgx544_ovl_slots, uint, 0444);
MODULE_PARM_DESC(sgx544_ovl_slots, "SGX544 overlap, on trial: the DPM state slots of the TA and the 3D (default 0: 0x0630 names slot 0 for both; 1: the 3D's is slot 1, where the hand-over moves the state; 2: opposite slots by turns, no move)");
#define SGX544_OVL_SLOTS_MOVED_VAL	1u
#define SGX544_OVL_SLOTS_TURNS_VAL	2u
#define SGX544_TA_DPM_SLOT_3D_FLAG	BIT(1)
#define SGX544_TA_DPM_SLOT_TA_FLAG	BIT(2)
#define SGX544_TA_DPM_STATE_PAGE1	0x0674	/* slot 1's state page (0x062c is slot 0's) */

/* 0x0630 at a scene's start: its slot for the TA, the 3D's left as it is. */
static u32 scene_slot_word(struct pvrsgx_device *sdev, const struct pvrsgx_ta_ctx *ta)
{
	u32 v = SGX544_TA_DPM_SLOT_RENDER_VAL;

	if (pvrsgx_sgx544_ovl_slots)
		v |= sgx_rd(sdev, SGX544_TA_DPM_SLOT) & SGX544_TA_DPM_SLOT_3D_FLAG;
	if (ta->slot)
		v |= SGX544_TA_DPM_SLOT_RUN_FLAG | SGX544_TA_DPM_SLOT_TA_FLAG;
	return v;
}

static void scene_state_page(struct pvrsgx_device *sdev, const struct pvrsgx_ta_ctx *ta)
{
	ta_wr(sdev, ta->slot ? SGX544_TA_DPM_STATE_PAGE1 : SGX544_TA_DPM_STATE_PAGE,
	      kobj_va(ta->state));
}

/* Bring-up: check the free list in memory (scene_list_check(), scene_half_log()). */
static unsigned int pvrsgx_sgx544_ovl_list_check;
module_param_named(sgx544_ovl_list_check, pvrsgx_sgx544_ovl_list_check, uint, 0644);
MODULE_PARM_DESC(sgx544_ovl_list_check, "Bring-up (SGX544 overlap): check the one free list in memory at each hand-over, or with sgx544_pb_halves log where a half's list leaves it (default 0)");

/*
 * sgx544_pb_halves: follow the links of @ta's half in memory from its first page.
 * A list as it was loaded has every page of the half, the last one's link the
 * end marker; a link to the other half is one a 3D's return wrote.
 */
static void scene_half_log(struct pvrsgx_device *sdev, const struct pvrsgx_ta_ctx *ta,
			   const char *when)
{
	const u32 *fl = kobj_cpu(ta->pb->freelist);
	u32 page = ta->first, next = page, n, pages = ta->last - ta->first + 1;

	if (!ta->pb->halves || !READ_ONCE(pvrsgx_sgx544_ovl_list_check))
		return;
	for (n = 0; n < pages; n++) {
		page = next;
		next = READ_ONCE(fl[page]) & SGX544_TA_PAGE_LOW_MASK;
		if (next < ta->first || next > ta->last)
			break;
	}
	drm_info(&sdev->base, "ta: half 0x%x-0x%x %s: page 0x%x, %u after the first, links to 0x%x\n",
		 ta->first, ta->last, when, page, n, next);
}

#define SGX544_TA_DPM_CLEAR_STATE_VAL		2	/* 0x0694: a clear */
#define SGX544_TA_EVENT_CLEARED_FLAG		BIT(SGX544_TA_EVENT_STATUS_CLEARED_SHIFT)

/* The DPM's steps of a page release (pvrsgx_pb_release_run()), on the slot the TA has. */
struct scene_release_ctx {
	struct pvrsgx_device *sdev;
	u32 pd;
};

static int scene_dpm_state(struct scene_release_ctx *c, u32 op, u32 done)
{
	struct pvrsgx_device *sdev = c->sdev;

	ta_wr(sdev, SGX544_CR_0C74, sgx_rd(sdev, SGX544_CR_0C74) & ~SGX544_CR_0C74_B9_FLAG);
	ta_wr(sdev, SGX544_TA_DPM_CLEAR_A, op);
	return ta_wait(sdev, SGX_CR_EVENT_STATUS, done, SGX544_TA_WAIT_RELEASE, c->pd);
}

static int dpm_release_store(void *priv, u32 page)
{
	struct scene_release_ctx *c = priv;

	ta_wr(c->sdev, SGX544_TA_DPM_STATE_PAGE, page);
	return scene_dpm_state(c, SGX544_TA_DPM_STORE_VAL,
			       BIT(SGX544_TA_EVENT_STATUS_STORED_SHIFT));
}

static int dpm_release_clear(void *priv)
{
	return scene_dpm_state(priv, SGX544_TA_DPM_CLEAR_STATE_VAL, SGX544_TA_EVENT_CLEARED_FLAG);
}

static int dpm_release_load(void *priv, u32 page)
{
	struct scene_release_ctx *c = priv;

	ta_wr(c->sdev, SGX544_TA_DPM_STATE_PAGE, page);
	return scene_dpm_state(c, SGX544_TA_DPM_LOAD_VAL, BIT(SGX544_TA_EVENT_STATUS_LOADED_SHIFT));
}

static int dpm_release_pages(void *priv)
{
	struct scene_release_ctx *c = priv;
	struct pvrsgx_device *sdev = c->sdev;
	u32 m = sgx_rd(sdev, SGX544_CR_MASTER_EVENT_PDS_ENABLE);
	int err;

	/* (none left from before: the microkernel may leave this event alone) */
	ta_wr(sdev, SGX_CR_EVENT_HOST_CLEAR, SGX544_TA_EVENT_STATUS_COMMIT_FLAG);
	ta_wr(sdev, SGX544_CR_MASTER_EVENT_PDS_ENABLE,
	      m & ~SGX544_CR_MASTER_EVENT_PDS_ENABLE_B0_FLAG);
	ta_wr(sdev, SGX544_TA_DPM_063C, SGX544_TA_DPM_063C_RELEASE_VAL);
	ta_wr(sdev, SGX544_TA_DPM_COMMIT, SGX544_TA_DPM_COMMIT_RUN_VAL);
	err = ta_wait(sdev, SGX_CR_EVENT_STATUS, SGX544_TA_EVENT_STATUS_COMMIT_FLAG,
		      SGX544_TA_WAIT_RELEASE, c->pd);
	ta_wr(sdev, SGX544_CR_MASTER_EVENT_PDS_ENABLE, m);
	ta_wr(sdev, SGX544_TA_DPM_063C, SGX544_TA_DPM_063C_KEEP_VAL);
	return err;
}

static const struct pvrsgx_pb_release_ops release_ops = {
	.store = dpm_release_store,
	.clear = dpm_release_clear,
	.load = dpm_release_load,
	.release = dpm_release_pages,
};

/*
 * With an image that leaves it to the host (PVRSGX_UKFW_RELEASE_BY_HOST): return the
 * pages of the last scene's 3D to the free list. Neither a TA nor a 3D may run. @ta: the scene
 * whose TA has run since, whose state the DPM has now, or NULL. A reset drops the debt.
 */
static int scene_release(struct pvrsgx_device *sdev, const struct pvrsgx_pb *pb,
			 const struct pvrsgx_ta_ctx *ta, u32 pd)
{
	struct scene_release_ctx c = { .sdev = sdev, .pd = pd };

	if (sdev->ovl.release_gen != sdev->fw_gen + 1)
		return 0;
	sdev->ovl.release_gen = 0;
	/* (without the one list no TA runs before the release: the state is the 3D's) */
	return pvrsgx_pb_release_run(&release_ops, &c, pvrsgx_pb_state_va(pb),
				     ta && pb->one_list && ta->live_3d ? kobj_va(ta->state) : 0);
}

/* @r's pages as a new free list, the count 0, loaded into the DPM's TA side. */
static int scene_list_load(struct pvrsgx_device *sdev, struct pvrsgx_ta_ctx *ta,
			   const struct pvrsgx_pb_range *r, u32 pd)
{
	u32 load_sel;
	int err;

	/* the list's memory as its registers below say it is (round 39) */
	pvrsgx_pb_freelist_reset_range(ta->pb, r);
	/* The free list in the hardware's form (sgx544-a31.md, "Tenth round"). */
	ta_wr(sdev, SGX544_TA_DPM_FREE_LIST, kobj_va(ta->pb->freelist));
	ta_wr(sdev, SGX544_TA_DPM_FREE_RANGE, ta->last << SGX544_TA_PAGE_SHIFT | ta->first);
	ta_wr(sdev, SGX544_TA_DPM_FREE_TAIL, (ta->last - 1) << SGX544_TA_PAGE_SHIFT);
	ta_wr(sdev, SGX544_TA_DPM_FREE_NEXT, SGX544_TA_DPM_FREE_NEXT_NONE_VAL);
	ta_wr(sdev, SGX544_TA_DPM_TA_THRESH, r->ta_pages);
	ta_wr(sdev, SGX544_TA_DPM_ZLS_THRESH, r->zls_pages);
	ta_wr(sdev, SGX544_TA_DPM_PDS_THRESH, r->zls_pages | SGX544_TA_DPM_THRESH_HIGH_FLAG);
	ta_wr(sdev, SGX544_TA_DPM_CTL, r->pds_pages);
	ta_wr(sdev, SGX544_MASTER_480C, SGX544_MASTER_480C_RAW);
	load_sel = PVRSGX_PROBE(pvrsgx_sgx544_ta_load_sel) ?: SGX544_TA_DPM_STATE_LOAD_HW_VAL;
	/* sgx544_ovl_load_sel: another value while a 3D on the other half runs (unknown U1) */
	if (ta->live_3d && READ_ONCE(pvrsgx_sgx544_ovl_load_sel))
		load_sel = READ_ONCE(pvrsgx_sgx544_ovl_load_sel);
	ta_wr(sdev, SGX544_TA_DPM_STATE_CTL, load_sel);
	ta_wr(sdev, SGX544_TA_DPM_FREE_CTL, SGX544_TA_DPM_FREE_LOAD_VAL);
	err = ta_wait(sdev, SGX_CR_EVENT_STATUS2, SGX544_TA_EVENT_STATUS2_FREE_LOADED_FLAG,
		      SGX544_TA_WAIT_FREE_LIST, pd);
	if (err)
		return err;
	sdev->ovl.list_gen = sdev->fw_gen + 1;
	sdev->ovl.list_scenes = 0;
	sdev->ovl.list_3d = false;
	WRITE_ONCE(sdev->ovl.list_drain, false);
	sdev->ovl.list_loads++;
	return 0;
}

/* sgx544_ovl_list_check: the free list as it is before this scene takes a page, in order. */
static void scene_list_order(struct pvrsgx_device *sdev, struct pvrsgx_pb *pb)
{
	u32 head = sgx_rd(sdev, SGX544_TA_DPM_HEAD), page = head & SGX544_TA_PAGE_LOW_MASK;
	u32 tail = head >> SGX544_TA_PAGE_SHIFT, total = pb->last - pb->first + 1;
	const u32 *fl = kobj_cpu(pb->freelist);

	pb->order_pages = 0;
	while (page >= pb->first && page <= pb->last && pb->order_pages < total) {
		pb->order[pb->order_pages++] = page;
		if (page == tail)
			break;
		page = READ_ONCE(fl[page]) & SGX544_TA_PAGE_LOW_MASK;
	}
}

static int scene_begin(void *priv, const struct pvrsgx_sgx544_ta_scene *s)
{
	struct pvrsgx_job *job = priv;
	struct pvrsgx_device *sdev = job->ctx->sdev;
	struct pvrsgx_ta_ctx *ta = job->transfer.ta;
	u32 pd = pvrsgx_mmu_pd_addr(job->ctx->vm->mmu);
	struct sgx544_ta_scene_rec *rec;
	struct pvrsgx_pb_range r;
	u32 wait_us;
	bool carry;
	int err;

	ta->sent = true;
	if (!ta->live_3d) {
		err = scene_release(sdev, ta->pb, NULL, pd);
		if (err)
			return err;
	}
	/* this scene in the ring ta_fault_owner_log() searches */
	rec = &sgx544_ta_scene_ring[++sgx544_ta_scene_seq % SGX544_TA_SCENE_RING_LEN];
	*rec = (struct sgx544_ta_scene_rec){
		.seq = sgx544_ta_scene_seq, .pd = pd,
		.screen = pvrsgx_ta_screen(&job->transfer.xfer.sgx544_ta),
		.state = kobj_va(ta->state), .tail = kobj_va(ta->tail),
		.tail_bytes = (u32)ta->tail->node.size, .areas = kobj_va(ta->areas),
	};
	/*
	 * The scene's pages: the whole PB, or with sgx544_pb_halves the half the
	 * scene before it did not take, which that scene's 3D may still be
	 * reading (docs/porting/ta-3d-overlap.md, "Parameter buffer").
	 */
	ta->half = ta->pb->halves ? sgx544_ta_scene_seq % PVRSGX_PB_HALVES : 0;
	pvrsgx_pb_range(ta->pb, ta->half, &r);
	ta->first = r.first;
	ta->last = r.last;
	/*
	 * With one list for both (sgx544_ovl_one_list), beside a 3D: the list as it is.
	 * Every page the TA takes is at its head, every page a 3D returns goes to its
	 * end, so a page is never in two scenes at once.
	 */
	carry = ta->pb->one_list && ta->live_3d && sdev->ovl.list_gen == sdev->fw_gen + 1;
	if (carry) {
		sdev->ovl.list_carried++;
	} else {
		err = scene_list_load(sdev, ta, &r, pd);
		if (err)
			return err;
	}
	if (PVRSGX_PROBE(pvrsgx_sgx544_ta_scene_pre) & SGX544_TA_SCENE_PRE_3D_LOAD_FLAG) {
		pvrsgx_ta_handover(sdev, 0);
		err = ta_wait(sdev, SGX_CR_EVENT_STATUS2,
			      SGX544_TA_EVENT_STATUS2_HANDOVER_DONE_FLAG,
			      SGX544_TA_WAIT_HANDOVER, pd);
		if (err)
			return err;
		drm_info(&sdev->base,
			 "ta: 3D side loaded before the TA: 0x0604 0x%08x 0x0660 0x%08x\n",
			 sgx_rd(sdev, SGX544_TA_DPM_3D_FREE_HEAD),
			 sgx_rd(sdev, SGX544_TA_DPM_3D_FREE_START));
	}

	if (READ_ONCE(pvrsgx_sgx544_ovl_list_check) && ta->pb->one_list && ta->pb->order)
		scene_list_order(sdev, ta->pb);
	sdev->ovl.list_load_ns = ktime_get_ns();
	wait_us = min(READ_ONCE(pvrsgx_sgx544_ovl_load_wait_us), SGX544_OVL_LOAD_WAIT_MAX_US);
	if (ta->live_3d && wait_us)
		usleep_range(wait_us, wait_us + SGX544_OVL_LOAD_WAIT_SLACK_US);
	ta_dpm_log(sdev, "loaded");
	scene_half_log(sdev, ta, "loaded");
	ta->slot = pvrsgx_sgx544_ovl_slots == SGX544_OVL_SLOTS_TURNS_VAL &&
		   !(sgx_rd(sdev, SGX544_TA_DPM_SLOT) & SGX544_TA_DPM_SLOT_3D_FLAG);
	ta_wr(sdev, SGX544_TA_DPM_SLOT, scene_slot_word(sdev, ta));
	scene_state_page(sdev, ta);
	/* The scene's own store and load areas before anything uses them (see above). */
	scene_area_log(sdev, job, ta);
	scene_area_wr(sdev, ta, SGX544_TA_DPM_STATE_STORE, SGX544_TA_SCENE_DPM_OFF,
		      SGX544_TA_SCENE_DPM_BYTES);
	scene_area_wr(sdev, ta, SGX544_TA_CTL_STORE, SGX544_TA_SCENE_CTL_OFF,
		      SGX544_TA_SCENE_CTL_BYTES);
	scene_area_wr(sdev, ta, SGX544_TA_CTL_LOAD, SGX544_TA_SCENE_CTL_OFF,
		      SGX544_TA_SCENE_CTL_BYTES);

	/* The tiling set: core 0's region headers, the first kick's stream, a draw's 0x0218. */
	ta_wr(sdev, SGX_CR_BIF_TA_REQ_BASE, ta->pb->base);
	ta_wr(sdev, SGX544_TA_TILE_X, job->transfer.samples > 1 ?
	      SGX544_TA_TILE_X_4X_RAW_MASK : SGX544_TA_TILE_NONE_VAL);
	ta_wr_tiling(sdev, job);
	ta_wr(sdev, SGX544_TA_TILE_TA_FLAGS, SGX544_TA_TILE_TA_FLAGS_DRAW_VAL);
	ta_wr(sdev, SGX544_TA_TILE_RGN, s->region_headers[SGX544_TA_SCENE_CORE]);
	ta_wr(sdev, SGX544_TA_TILE_TAIL, scene_tail(ta, SGX544_TA_SCENE_CORE));
	/*
	 * Per-core arrays: the write above reaches every core; each core's own
	 * region headers and tail pointers then go in its bank (O, the hardware's
	 * two-core TA: 0x821c and 0xc21c apart, 0x8220 and 0xc220 apart).
	 */
	for (u32 c = 0; scene_per_core(s) && c < s->ncores; c++) {
		ta_wr_core(sdev, c, SGX544_TA_TILE_RGN, s->region_headers[c]);
		ta_wr_core(sdev, c, SGX544_TA_TILE_TAIL, scene_tail(ta, c));
	}
	ta_wr(sdev, SGX544_TA_TILE_VDM, s->kick[0].vdm);
	ta_wr(sdev, SGX544_TA_TILE_MISC, SGX544_TA_TILE_MISC_RENDER_VAL);
	ta_wr(sdev, SGX544_TA_TILE_COLOR, SGX544_TA_TILE_COLOR_CLEAR_VAL);
	ta_wr(sdev, SGX544_TA_TILE_COLOR2, SGX544_TA_TILE_COLOR_CLEAR_VAL);
	ta_wr(sdev, SGX544_TA_TILE_SCREEN, pvrsgx_ta_screen(&job->transfer.xfer.sgx544_ta));
	ta_wr(sdev, SGX544_TA_TILE_SAMPLES, ta_sample_pos(job));
	ta_wr(sdev, SGX544_TA_TILE_SAMPLE_POS, SGX544_TA_TILE_SAMPLE_POS_CENTER_VAL);
	ta_wr(sdev, SGX544_TA_TILE_SAMPLE_CTL, SGX544_TA_TILE_SAMPLE_CTL_RENDER_VAL);
	ta_wr(sdev, SGX544_TA_TILE_EVENT, SGX544_TA_TILE_EVENT_RENDER_VAL);
	ta_wr(sdev, SGX544_TA_TILE_TAIL_CTL, SGX544_TA_TILE_TAIL_CTL_ON_VAL);
	/* Bring-up (sgx544_ta_kick_set b0): the hardware's render has 0x0228/0x022c = 0x1ff. */
	if (PVRSGX_PROBE(pvrsgx_sgx544_ta_kick_set) & SGX544_TA_KICK_SET_EXTENT_FLAG) {
		ta_wr(sdev, SGX544_TA_TILE_EXTENT_X, SGX544_TA_TILE_EXTENT_RAW);
		ta_wr(sdev, SGX544_TA_TILE_EXTENT_Y, SGX544_TA_TILE_EXTENT_RAW);
	}

	/* sgx544_ovl_begin_late: beside a running 3D, the 3D stage writes these instead (U2) */
	if (ta->live_3d && READ_ONCE(pvrsgx_sgx544_ovl_begin_late))
		ta->begin_late = true;
	else
		scene_begin_late(sdev);
	for (int i = 0;
	     i + SGX544_TA_SCENE_REG_PAIR_WORDS <= PVRSGX_PROBE(pvrsgx_sgx544_ta_scene_regs_n);
	     i += SGX544_TA_SCENE_REG_PAIR_WORDS) {
		u32 reg = pvrsgx_sgx544_ta_scene_regs[i], v = pvrsgx_sgx544_ta_scene_regs[i + 1];

		if (reg < SGX544_TA_SCENE_REG_MAX && !(reg & 3)) {
			ta_wr(sdev, reg, v);
			drm_info(&sdev->base, "ta: scene reg 0x%04x = 0x%08x (reads 0x%08x)\n",
				 reg, v,
				 sgx_rd(sdev, reg));
		}
	}
	return 0;
}

/*
 * The data cache (DCU) invalidate at a scene's first clear: 0x0810 = 1, done in
 * EVENT_STATUS2 b7 (docs/log/entries/2026-12-17-2230-sgx544-glmark2-resets.md,
 * "The DCU-invalidate race"). The microkernel runs beside
 * this host-driven TA: every event task it runs, the 1 kHz timer's included,
 * writes EVENT_HOST_CLEAR2 = b7 in bank 0 before dispatching
 * (ukernel/ukernel.py, the dispatcher's DCU acknowledge), so a done bit that
 * lands between two of the host's reads can be cleared before the host sees
 * it. The timeouts read 0 in the master's EVENT_STATUS2 while both cores held
 * b7. The bank-0 clear does not reach the cores' banks, so a core's b7 stays
 * set until its own EVENT_HOST_CLEAR2 is written.
 * So each core's b7 is cleared first, and b7 on the master or on every core
 * is taken as done.
 * sgx544_debug b3 logs each invalidate.
 */
#define SGX544_TA_DCU_MAX_CORES			4
#define SGX544_TA_WAIT_DCU			"DCU invalidate"
#define SGX544_TA_DCU_ONE_CORE_US		300	/* one core: see scene_dcu_inval() */

/* What the registers held just before an invalidate. */
struct sgx544_ta_dcu_snap {
	u32 ev2, clkgate, bif_int;
	u32 core_ev2[SGX544_TA_DCU_MAX_CORES], core_clkgate[SGX544_TA_DCU_MAX_CORES];
};

static void scene_dcu_snap(struct pvrsgx_device *sdev, struct sgx544_ta_dcu_snap *sn)
{
	sn->ev2 = sgx_rd(sdev, SGX_CR_EVENT_STATUS2);
	sn->clkgate = sgx_rd(sdev, sdev->cr->clkgatestatus);
	sn->bif_int = sgx_rd(sdev, SGX_CR_BIF_INT_STAT);
	for (u32 c = 0; c < min_t(u32, sdev->num_cores, SGX544_TA_DCU_MAX_CORES); c++) {
		sn->core_ev2[c] = sgx_rd_core(sdev, c, SGX_CR_EVENT_STATUS2);
		sn->core_clkgate[c] = sgx_rd_core(sdev, c, sdev->cr->clkgatestatus);
	}
}

static void scene_dcu_snap_log(struct pvrsgx_device *sdev, const char *when,
			       const struct sgx544_ta_dcu_snap *sn, bool err)
{
	u32 n = min_t(u32, sdev->num_cores, SGX544_TA_DCU_MAX_CORES);
	char cores[96];
	int len = 0;

	cores[0] = 0;
	for (u32 c = 0; c < n && len < (int)sizeof(cores); c++)
		len += scnprintf(cores + len, sizeof(cores) - len, "; core %u 0x%08x/0x%08x", c,
				 sn->core_ev2[c], sn->core_clkgate[c]);
	if (err)
		drm_err(&sdev->base,
			"ta: %s %s: EVENT_STATUS2 0x%08x, CLKGATESTATUS 0x%08x, BIF_INT_STAT 0x%08x%s (core EVENT_STATUS2/CLKGATESTATUS)\n",
			SGX544_TA_WAIT_DCU, when, sn->ev2, sn->clkgate, sn->bif_int, cores);
	else
		drm_info(&sdev->base,
			 "ta: %s %s: EVENT_STATUS2 0x%08x, CLKGATESTATUS 0x%08x, BIF_INT_STAT 0x%08x%s (core EVENT_STATUS2/CLKGATESTATUS)\n",
			 SGX544_TA_WAIT_DCU, when, sn->ev2, sn->clkgate, sn->bif_int, cores);
}

static bool scene_cores_have2(struct pvrsgx_device *sdev, u32 mask)
{
	for (u32 c = 0; c < sdev->num_cores; c++)
		if ((sgx_rd_core(sdev, c, SGX_CR_EVENT_STATUS2) & mask) != mask)
			return false;
	return true;
}

static void scene_cores_clear2(struct pvrsgx_device *sdev, u32 mask)
{
	for (u32 c = 0; c < sdev->num_cores; c++)
		sgx_wr_core(sdev, c, SGX_CR_EVENT_HOST_CLEAR2, mask);
}

/* The DCU invalidate and its wait. */
static int scene_dcu_inval(struct pvrsgx_device *sdev, u32 pd)
{
	const u32 mask = SGX544_TA_EVENT_STATUS2_0810_DONE_FLAG;
	const bool each = sgx544_debug(SGX544_DEBUG_DCU_FLAG);
	struct sgx544_ta_dcu_snap before, after;
	bool on_cores = false;
	ktime_t t0;
	u32 st;
	int err;

	scene_cores_clear2(sdev, mask);
	scene_dcu_snap(sdev, &before);
	if (each)
		scene_dcu_snap_log(sdev, "before", &before, false);
	t0 = ktime_get();
	ta_wr(sdev, SGX544_CR_0810, SGX544_INVAL_RUN_VAL);
	err = ta_read_poll(sgx_rd, st,
			   (st & mask) == mask || (on_cores = scene_cores_have2(sdev, mask)),
			   SGX544_TA_HANDSHAKE_POLL_US,
			   sdev->family->mp ? SGX544_TA_HANDSHAKE_WAIT_US :
					      SGX544_TA_DCU_ONE_CORE_US, false,
			   sdev, SGX_CR_EVENT_STATUS2);
	if (!err) {
		sgx_wr(sdev, SGX_CR_EVENT_HOST_CLEAR2, st & mask);
		scene_cores_clear2(sdev, mask);
		if (sdev->family->mp && (st & mask) != mask && on_cores)
			dev_info_ratelimited(sdev->base.dev,
					     "ta: %s done on every core, not the master (0x%04x read 0x%08x)\n",
					     SGX544_TA_WAIT_DCU, SGX_CR_EVENT_STATUS2, st);
		if (each)
			drm_info(&sdev->base, "ta: %s done in %lld us, master 0x%08x%s\n",
				 SGX544_TA_WAIT_DCU,
				 ktime_us_delta(ktime_get(),
						t0), st, on_cores ? ", on the cores" : "");
		return 0;
	}
	/*
	 * One core: bank 0 is the core, so the microkernel's timer task, which
	 * clears b7 every millisecond, can take this invalidate's done bit
	 * before the host reads it, and no other bank keeps a copy. The
	 * invalidate itself takes microseconds: it is done long before now.
	 */
	if (!sdev->family->mp)
		return 0;
	scene_dcu_snap(sdev, &after);
	scene_dcu_snap_log(sdev, "before", &before, true);
	scene_dcu_snap_log(sdev, "at the time-out", &after, true);
	drm_err(&sdev->base, "ta: %s timed out (0x%04x & 0x%08x, read 0x%08x)\n",
		SGX544_TA_WAIT_DCU,
		SGX_CR_EVENT_STATUS2, mask, st);
	ta_status_log(sdev, pd);
	return SGX544_TA_ERR_TIMEOUT;
}

/* The first kick's invalidates and SLC step, the DPM clear and the master's handshake. */
static int scene_first_clear(void *priv, const struct pvrsgx_sgx544_ta_scene *s)
{
	struct pvrsgx_job *job = priv;
	struct pvrsgx_device *sdev = job->ctx->sdev;
	struct pvrsgx_ta_ctx *ta = job->transfer.ta;
	u32 pd = pvrsgx_mmu_pd_addr(job->ctx->vm->mmu);
	u32 done = 0;
	int err;

	err = scene_dcu_inval(sdev, pd);
	if (err)
		return err;
	ta_wr(sdev, SGX544_CR_0808, SGX544_INVAL_RUN_VAL);
	err = ta_wait(sdev, SGX_CR_EVENT_STATUS, SGX544_TA_EVENT_STATUS_0808_DONE_FLAG,
		      SGX544_TA_WAIT_INVAL, pd);
	if (err)
		return err;
	ta_wr(sdev, SGX_CR_PDS_INV0, SGX544_INVAL_RUN_VAL);
	ta_wr(sdev, SGX_CR_PDS_INV_CSC, SGX544_INVAL_RUN_VAL);
	for (int i = 0; i < SGX544_MASTER_POLL_TRIES; i++) {
		done = sgx_rd(sdev, SGX544_CR_INV_DONE);
		if ((done & SGX544_CR_INV_DONE_TA_MASK) == SGX544_CR_INV_DONE_TA_MASK)
			break;
		udelay(SGX544_MASTER_POLL_US);
	}
	ta_wr(sdev, SGX544_CR_INV_DONE_CLEAR, SGX544_CR_INV_DONE_TA_MASK);
	ta_wr(sdev, SGX544_CR_USE_INVAL, SGX544_INVAL_RUN_VAL);
	ta_wr(sdev, SGX544_CR_SLC_CMD, SGX544_CR_SLC_CMD_RAW);
	ta_poll_log(sdev, SGX544_CR_SLC_STATUS, SGX544_CR_SLC_STATUS_DONE_FLAG);
	ta_wr(sdev, SGX544_CR_SLC_ACK, SGX544_CR_SLC_ACK_RAW);

	/*
	 * The master's clear acts on the buffer 0x4804 names: the scene's own,
	 * named before it (the bring-up left 0x4804 as the last job had it).
	 */
	ta_wr(sdev, SGX544_MASTER_SCENE_BUF, scene_area(ta, SGX544_TA_SCENE_MASTER_OFF, 0, 0));
	ta_wr(sdev, SGX544_MASTER_435C, SGX544_MASTER_CMD_CLEAR_VAL);
	ta_wr(sdev, SGX544_MASTER_CMD, SGX544_MASTER_CMD_CLEAR_VAL);
	ta_wr(sdev, SGX544_TA_RGN_REQUESTER, SGX544_TA_RGN_REQUESTER_RUN_VAL);
	ta_wr(sdev, SGX544_TA_DPM_SLOT,
	      (sgx_rd(sdev, SGX544_TA_DPM_SLOT) & ~SGX544_TA_DPM_SLOT_RUN_FLAG) |
	      scene_slot_word(sdev, ta));
	ta_wr(sdev, SGX544_TA_DPM_CLEAR_A, SGX544_TA_DPM_CLEAR_RUN_VAL);
	ta_wr(sdev, SGX544_TA_DPM_CLEAR_B, SGX544_TA_DPM_CLEAR_RUN_VAL);
	ta_wr(sdev, SGX544_TA_CLEAR_KICK, SGX544_TA_CLEAR_KICK_CLEAR_VAL);
	err = ta_wait(sdev, SGX_CR_EVENT_STATUS, SGX544_TA_EVENT_STATUS_FIRST_CLEARED_VAL,
		      SGX544_TA_WAIT_FIRST_CLEARED, pd);
	if (err)
		return err;
	err = ta_wait(sdev, SGX_CR_EVENT_STATUS2, SGX544_TA_EVENT_STATUS2_CLEAR_DONE_FLAG,
		      SGX544_TA_WAIT_CLEAR_DONE, pd);
	if (err)
		return err;
	ta_poll_log(sdev, SGX544_MASTER_CMD_STATUS, SGX544_MASTER_CMD_BIT0_FLAG);
	ta_poll_log(sdev, SGX544_MASTER_CMD_DONE, SGX544_MASTER_CMD_BIT0_FLAG);
	ta_wr(sdev, SGX544_MASTER_CMD_ACK, SGX544_MASTER_CMD_CLEAR_VAL);
	ta_dpm_0750(sdev);
	ta_wr(sdev, SGX544_TA_TILE_EVENT, SGX544_TA_TILE_EVENT_RENDER_VAL);
	for (u32 c = 0; c < sdev->num_cores; c++)
		sgx_wr_core(sdev, c, SGX544_TA_TILE_EVENT, SGX544_TA_TILE_EVENT_RENDER_VAL);
	return 0;
}

/*
 * A TA shared over the cores finishes on each core's EVENT_STATUS b13, which
 * nothing else clears; the master's own b13 (what a one-core pass waits for)
 * is now and then never raised although every core's is, the master reading
 * 0x00200100 to the end. The rate grows with the scene: one 2048x1536 frame
 * in 20 to 60, a 64x64 one-core pass never (round 40). So the pass is done
 * when the master's bit or every core's has come, and the cores' bits are
 * cleared after each kick's wait (cleared just before the kick, the master
 * missed its bit ten times as often).
 */
/* Every core's EVENT_STATUS has every bit of @mask. */
static bool scene_cores_have(struct pvrsgx_device *sdev, u32 mask)
{
	for (u32 c = 0; c < sdev->num_cores; c++)
		if ((sgx_rd_core(sdev, c, SGX_CR_EVENT_STATUS) & mask) != mask)
			return false;
	return true;
}

static void scene_cores_clear_mask(struct pvrsgx_device *sdev, u32 mask)
{
	for (u32 c = 0; c < sdev->num_cores; c++)
		sgx_wr_core(sdev, c, SGX_CR_EVENT_HOST_CLEAR, mask);
}

static bool scene_cores_finished(struct pvrsgx_device *sdev)
{
	return scene_cores_have(sdev, SGX544_TA_EVENT_STATUS_TA_FINISHED_FLAG);
}

static void scene_cores_clear(struct pvrsgx_device *sdev)
{
	scene_cores_clear_mask(sdev, SGX544_TA_EVENT_STATUS_TA_FINISHED_FLAG);
}

/*
 * A per-core scene's store wait: b7, b10 and b19
 * on the master, or on every core, as scene_kick_wait()'s for b13. The master
 * read 0x00280180 (no b10) at the glmark2 timeouts while both cores had
 * 0x780; nothing cleared the cores' store bits before, so scene_store() now
 * clears them before the store starts, and a core's bits here are this
 * store's. A handshake, so the short timeout.
 */
static int scene_store_wait(struct pvrsgx_device *sdev, u32 pd)
{
	const u32 mask = SGX544_TA_EVENT_STATUS_STORE_DONE_VAL;
	u32 st;
	int err;

	err = ta_read_poll(sgx_rd, st, (st & mask) == mask || scene_cores_have(sdev, mask),
			   SGX544_TA_HANDSHAKE_POLL_US, SGX544_TA_HANDSHAKE_WAIT_US, false,
			   sdev, SGX_CR_EVENT_STATUS);
	if (!err && (st & mask) != mask) {
		u32 first = st;

		/* (the master's bits may follow the cores' by a little, as b13's do) */
		if (ta_read_poll(sgx_rd, st, (st & mask) == mask, SGX544_TA_HANDSHAKE_POLL_US,
				 SGX544_TA_MASTER_LATE_US, false, sdev, SGX_CR_EVENT_STATUS))
			dev_info_ratelimited(sdev->base.dev,
					     "ta: %s done on every core, not the master (0x%04x read 0x%08x, then 0x%08x)\n",
					     SGX544_TA_WAIT_STORE, SGX_CR_EVENT_STATUS, first, st);
	}
	if (err) {
		/* logged before the clears, so the cores' bits are as the wait left them */
		drm_err(&sdev->base,
			"ta: %s timed out on the master and every core (0x%04x & 0x%08x, read 0x%08x)\n",
			SGX544_TA_WAIT_STORE, SGX_CR_EVENT_STATUS, mask, st);
		ta_status_log(sdev, pd);
	}
	sgx_wr(sdev, SGX_CR_EVENT_HOST_CLEAR, st & mask);
	scene_cores_clear_mask(sdev, mask);
	return err ? SGX544_TA_ERR_TIMEOUT : 0;
}

/*
 * What the checks found, for the test scripts: how many, how many found the list wrong,
 * the most pages in use at a hand-over, and the most still in use after a serial render; then
 * how often a TA waited for a 3D's pages (scene_oom_wait()).
 */
enum list_stat { LIST_STAT_CHECKS, LIST_STAT_BAD, LIST_STAT_PEAK, LIST_STAT_LEFT, LIST_STAT_OOM,
		LIST_STAT_COUNT };
static unsigned int sgx544_ovl_list_stats[LIST_STAT_COUNT];
module_param_array(sgx544_ovl_list_stats, uint, NULL, 0444);
MODULE_PARM_DESC(sgx544_ovl_list_stats, "sgx544_ovl_list_check's results, read only: checks, lists found wrong, the most pages in use at a hand-over, the most left in use after a serial render, how often a TA waited for a 3D's pages");

#define SGX544_TA_EVENT_STATUS_OOM_MASK	GENMASK(2, 1)	/* DPM out of memory, MT and global */
#define SGX544_CR_0A74_TA_PAUSE_FLAG	BIT(0)
#define SGX544_TA_DPM_RESUME		0x069c
#define SGX544_TA_DPM_RESUME_RUN_VAL	1
/* the DPM's head unchanged this long: the TA is paused */
#define SGX544_TA_SETTLE_US		50
#define SGX544_TA_SETTLE_READS		200	/* at most so many reads */
#define SGX544_TA_OOM_POLL_US		100
#define SGX544_TA_WAIT_OOM_LOAD		"free list load after out of memory"

/*
 * The TA ran out of pages (EVENT_STATUS b1 or b2; only an image that leaves the host its events
 * shows them here). Beside a 3D, or with a 3D's pages still owed, some are to come: the TA is
 * paused, the 3D waited for, its pages returned, the TA's side of the list loaded again from the
 * live counters, and the TA goes on (the order of the microkernel's k_oom). With nothing owed
 * the scene is larger than the buffer (-ENOSPC): nobody is to wait for.
 */
static int scene_oom_wait(struct pvrsgx_device *sdev, const struct pvrsgx_ta_ctx *ta, u32 pd)
{
	u32 head, last, reads = 0;
	int err;
	bool busy;

	sgx_wr(sdev, SGX_CR_EVENT_HOST_CLEAR, SGX544_TA_EVENT_STATUS_OOM_MASK);
	if (sdev->ovl.release_gen != sdev->fw_gen + 1) {
		drm_err_ratelimited(&sdev->base, "ta: the scene needs more pages than the buffer has\n");
		return -ENOSPC;
	}
	sgx544_ovl_list_stats[LIST_STAT_OOM]++;
	ta_wr(sdev, SGX544_CR_0A74, sgx_rd(sdev, SGX544_CR_0A74) | SGX544_CR_0A74_TA_PAUSE_FLAG);
	head = sgx_rd(sdev, SGX544_TA_DPM_HEAD);
	do {
		last = head;
		udelay(SGX544_TA_SETTLE_US);
		head = sgx_rd(sdev, SGX544_TA_DPM_HEAD);
	} while (head != last && ++reads < SGX544_TA_SETTLE_READS);
	if (head != last)
		return -ETIMEDOUT;
	err = read_poll_timeout(pvrsgx_job_gpu_busy, busy, !busy, SGX544_TA_OOM_POLL_US,
				ta_finish_timeout_us(), false, sdev);
	if (err)
		return err;
	err = scene_release(sdev, ta->pb, ta, pd);
	if (err)
		return err;
	ta_wr(sdev, SGX544_TA_DPM_FREE_RANGE, sgx_rd(sdev, SGX544_TA_DPM_HEAD));
	ta_wr(sdev, SGX544_TA_DPM_FREE_TAIL, sgx_rd(sdev,
						    SGX544_TA_DPM_PREV) << SGX544_TA_PAGE_SHIFT);
	ta_wr(sdev, SGX544_TA_DPM_FREE_NEXT,
	      sgx_rd(sdev, SGX544_TA_DPM_TAKEN) >> SGX544_TA_PAGE_SHIFT |
	      (sgx_rd(sdev, SGX544_TA_DPM_TAKEN2) >> SGX544_TA_PAGE_SHIFT) << SGX544_TA_PAGE_SHIFT);
	ta_wr(sdev, SGX544_TA_DPM_FREE_CTL, SGX544_TA_DPM_FREE_LOAD_VAL);
	err = ta_wait(sdev, SGX_CR_EVENT_STATUS2, SGX544_TA_EVENT_STATUS2_FREE_LOADED_FLAG,
		      SGX544_TA_WAIT_OOM_LOAD, pd);
	ta_wr(sdev, SGX544_CR_0A74, sgx_rd(sdev, SGX544_CR_0A74) & ~SGX544_CR_0A74_TA_PAUSE_FLAG);
	if (!err)
		ta_wr(sdev, SGX544_TA_DPM_RESUME, SGX544_TA_DPM_RESUME_RUN_VAL);
	return err;
}

/*
 * The TA's finish wait for a per-core scene. Like ta_wait_mask()'s callers it
 * runs in pvrsgx_run_job()'s process context, so the poll sleeps between reads.
 */
static int scene_kick_wait(struct pvrsgx_device *sdev, const struct pvrsgx_ta_ctx *ta, u32 pd)
{
	u32 oom = sdev->fw.features & PVRSGX_UKFW_HOST_EVENTS ?
			SGX544_TA_EVENT_STATUS_OOM_MASK : 0;
	u32 st;
	int err;

again:
	err = ta_read_poll(sgx_rd, st,
			   (st & (SGX544_TA_EVENT_STATUS_TA_FINISHED_FLAG | oom)) ||
			   scene_cores_finished(sdev),
			   SGX544_TA_FINISH_POLL_US, ta_finish_timeout_us(), false,
			   sdev, SGX_CR_EVENT_STATUS);
	if (!err && (st & oom) && !(st & SGX544_TA_EVENT_STATUS_TA_FINISHED_FLAG)) {
		err = scene_oom_wait(sdev, ta, pd);
		/* (too large: the finish wait alone from here, so that one time-out ends it) */
		if (err == -ENOSPC) {
			oom = 0;
			err = 0;
		}
		if (!err)
			goto again;
	}
	sgx_wr(sdev, SGX_CR_EVENT_HOST_CLEAR, st & SGX544_TA_EVENT_STATUS_TA_FINISHED_FLAG);
	if (!err) {
		/* (the master's bit mostly follows the cores' by a little) */
		if (!(st & SGX544_TA_EVENT_STATUS_TA_FINISHED_FLAG) &&
		    ta_read_poll(sgx_rd, st, st & SGX544_TA_EVENT_STATUS_TA_FINISHED_FLAG,
				 SGX544_TA_HANDSHAKE_POLL_US, SGX544_TA_MASTER_LATE_US, false,
				 sdev, SGX_CR_EVENT_STATUS))
			drm_dbg(&sdev->base, "ta: the cores finished, the master did not\n");
		sgx_wr(sdev, SGX_CR_EVENT_HOST_CLEAR, st & SGX544_TA_EVENT_STATUS_TA_FINISHED_FLAG);
		return 0;
	}
	drm_err(&sdev->base, "ta: %s timed out on every core (0x%04x read 0x%08x)\n",
		SGX544_TA_WAIT_FINISHED, SGX_CR_EVENT_STATUS, st);
	ta_oom_log(sdev, st);
	ta_status_log(sdev, pd);
	return SGX544_TA_ERR_TIMEOUT;
}

/*
 * The store wait's TPC flush (b10) never came in the glmark2 resets, and the
 * fault page was in the TA-data heap (docs/log/entries/
 * 2026-12-17-2230-sgx544-glmark2-resets.md, "The stuck TPC flush").
 * The driver stored a scene's TA state only between its kicks, never after
 * the closing kick, while the working driver stores the TA's current scene
 * (0x024c = 4, the OTPM and TPC flushes) under that scene's own BIF context
 * before a kick of another scene (docs/UKERNEL.md, "At every kick"). So the
 * TPC could still hold the last scene's tail-pointer lines, with that scene's
 * addresses, at the next scene's first store. Now scene_store() runs after the
 * closing kick as well, in the scene's own VM. The bisect (the same log entry)
 * showed the cure: with it, no TA-store fault in two-size runs or glmark2.
 * sgx544_debug b4 logs each store.
 */

static int scene_store(void *priv, const struct pvrsgx_sgx544_ta_scene *s, u32 k);

/* Kick @k: 0x0218 (and the stream, past the first), the kick, the wait for the TA. */
static int scene_kick(void *priv, const struct pvrsgx_sgx544_ta_scene *s, u32 k)
{
	struct pvrsgx_job *job = priv;
	struct pvrsgx_device *sdev = job->ctx->sdev;
	int err;

	ta_wr(sdev, SGX544_TA_TILE_TA_FLAGS, s->kick[k].ta_flags);
	if (k)
		ta_wr(sdev, SGX544_TA_TILE_VDM, s->kick[k].vdm);
	ta_dir_log(sdev);
	/* (the master's too: a bit that came late would end the next wait at once) */
	if (scene_per_core(s))
		sgx_wr(sdev, SGX_CR_EVENT_HOST_CLEAR, SGX544_TA_EVENT_STATUS_TA_FINISHED_FLAG);
	sdev->ovl.ta_kick_ns = ktime_get_ns();
	ta_wr(sdev, SGX544_TA_KICK, SGX544_TA_KICK_RUN_VAL);
	if (scene_per_core(s))
		err = scene_kick_wait(sdev, job->transfer.ta,
				      pvrsgx_mmu_pd_addr(job->ctx->vm->mmu));
	else
		err = ta_wait_finish(sdev, SGX_CR_EVENT_STATUS,
				     SGX544_TA_EVENT_STATUS_TA_FINISHED_FLAG,
				     SGX544_TA_WAIT_FINISHED,
				     pvrsgx_mmu_pd_addr(job->ctx->vm->mmu));
	/* Per-core arrays: what each core's TA left, and whether a fault came with it. */
	if (scene_per_core(s))
		drm_dbg(&sdev->base,
			"ta: kick %u: events cores 0x%08x 0x%08x, BIF int stat 0x%08x fault 0x%08x\n",
			k, sgx_rd_core(sdev, 0, SGX_CR_EVENT_STATUS),
			 sgx_rd_core(sdev, 1, SGX_CR_EVENT_STATUS),
			 sgx_rd(sdev, SGX_CR_BIF_INT_STAT), sgx_rd(sdev, SGX_CR_BIF_FAULT));
	scene_cores_clear(sdev);
	/*
	 * A store after the closing kick too, so the TA's tail pointer and OTPM
	 * caches are written back while this scene's VM is the BIF's, not at the
	 * next scene's first store in another VM.
	 */
	if (!err && k == s->nkicks - 1)
		err = scene_store(priv, s, k);
	return err;
}

/* After a draw kick: the DPM state and the TA's control stored, the master's command 4. */
static int scene_store(void *priv, const struct pvrsgx_sgx544_ta_scene *s, u32 k)
{
	struct pvrsgx_job *job = priv;
	struct pvrsgx_device *sdev = job->ctx->sdev;
	struct pvrsgx_ta_ctx *ta = job->transfer.ta;
	u32 pd = pvrsgx_mmu_pd_addr(job->ctx->vm->mmu);
	u32 tail = sgx_rd(sdev, SGX544_TA_TILE_TAIL);
	bool wait_cores = scene_per_core(s);
	bool log = sgx544_debug(SGX544_DEBUG_STORE_FLAG);
	ktime_t t0 = 0;
	int err;

	if (log) {
		drm_info(&sdev->base,
			 "ta: store: scene %llu kick %u: 0x0220 bank 0 0x%08x cores 0x%08x 0x%08x, 0x0230 cores 0x%08x 0x%08x, events master 0x%08x cores 0x%08x 0x%08x\n",
			 sgx544_ta_scene_seq, k, tail,
			 sgx_rd_core(sdev, 0, SGX544_TA_TILE_TAIL),
			 sgx_rd_core(sdev, 1, SGX544_TA_TILE_TAIL),
			 sgx_rd_core(sdev, 0, SGX544_TA_CTL_STORE),
			 sgx_rd_core(sdev, 1, SGX544_TA_CTL_STORE),
			 sgx_rd(sdev, SGX_CR_EVENT_STATUS),
			 sgx_rd_core(sdev, 0, SGX_CR_EVENT_STATUS),
			 sgx_rd_core(sdev, 1, SGX_CR_EVENT_STATUS));
		t0 = ktime_get();
	}
	/* (a per-core scene: no bit left from an earlier store ends the wait) */
	if (wait_cores) {
		sgx_wr(sdev, SGX_CR_EVENT_HOST_CLEAR, SGX544_TA_EVENT_STATUS_STORE_DONE_VAL);
		scene_cores_clear_mask(sdev, SGX544_TA_EVENT_STATUS_STORE_DONE_VAL);
	}
	scene_state_page(sdev, ta);
	/* 0x0634 is this scene's before the state store */
	ta_wr(sdev, SGX544_TA_DPM_STATE_STORE, scene_area(ta, SGX544_TA_SCENE_DPM_OFF,
							  SGX544_TA_SCENE_DPM_BYTES,
							  SGX544_TA_SCENE_CORE));
	for (u32 c = 0; scene_per_core(s) && c < s->ncores; c++)
		ta_wr_core(sdev, c, SGX544_TA_DPM_STATE_STORE,
			   scene_area(ta, SGX544_TA_SCENE_DPM_OFF, SGX544_TA_SCENE_DPM_BYTES, c));
	ta_wr(sdev, SGX544_TA_DPM_CLEAR_A, SGX544_TA_DPM_STORE_VAL);
	err = ta_wait(sdev, SGX_CR_EVENT_STATUS, BIT(SGX544_TA_EVENT_STATUS_STORED_SHIFT),
		      SGX544_TA_WAIT_STORE, pd);
	if (err)
		return err;
	ta_wr(sdev, SGX544_TA_DPM_STATE_STORE, scene_area(ta, SGX544_TA_SCENE_DPM_OFF,
							  SGX544_TA_SCENE_DPM_BYTES,
							  SGX544_TA_SCENE_CORE));
	/* Per-core arrays: each core's DPM area (a bank-0 write leaves core 1's at 0, run p3). */
	for (u32 c = 0; scene_per_core(s) && c < s->ncores; c++)
		ta_wr_core(sdev, c, SGX544_TA_DPM_STATE_STORE,
			   scene_area(ta, SGX544_TA_SCENE_DPM_OFF, SGX544_TA_SCENE_DPM_BYTES, c));
	ta_wr(sdev, SGX544_TA_DPM_CLEAR_B, SGX544_TA_DPM_STORE_VAL);
	ta_wr(sdev, SGX544_TA_CTL_STORE,
	      scene_area(ta, SGX544_TA_SCENE_CTL_OFF, SGX544_TA_SCENE_CTL_BYTES,
			 SGX544_TA_SCENE_CORE));
	/* Per-core arrays: each core's control stored in its own area (O, one word per core). */
	for (u32 c = 0; scene_per_core(s) && c < s->ncores; c++)
		ta_wr_core(sdev, c, SGX544_TA_CTL_STORE,
			   scene_area(ta, SGX544_TA_SCENE_CTL_OFF, SGX544_TA_SCENE_CTL_BYTES, c));
	ta_wr(sdev, SGX544_TA_CLEAR_KICK, SGX544_TA_CLEAR_KICK_STORE_VAL);
	ta_wr(sdev, SGX544_TA_TILE_TAIL, tail);
	for (u32 c = 0; scene_per_core(s) && c < s->ncores; c++)
		ta_wr_core(sdev, c, SGX544_TA_TILE_TAIL, scene_tail(ta, c));
	if (scene_per_core(s))
		drm_dbg(&sdev->base,
			"ta: store: 0x0230 0x%08x cores 0x%08x 0x%08x master 0x%08x; 0x0220 cores 0x%08x 0x%08x; 0x0634 cores 0x%08x 0x%08x; 0x062c cores 0x%08x 0x%08x\n",
			 sgx_rd(sdev, SGX544_TA_CTL_STORE),
			 sgx_rd_core(sdev, 0, SGX544_TA_CTL_STORE),
			 sgx_rd_core(sdev, 1, SGX544_TA_CTL_STORE),
			 sgx_rd(sdev, SGX544_CR_MASTER_CORE + SGX544_TA_CTL_STORE),
			 sgx_rd_core(sdev, 0, SGX544_TA_TILE_TAIL),
			 sgx_rd_core(sdev, 1, SGX544_TA_TILE_TAIL),
			 sgx_rd_core(sdev, 0, SGX544_TA_DPM_STATE_STORE),
			 sgx_rd_core(sdev, 1, SGX544_TA_DPM_STATE_STORE),
			 sgx_rd_core(sdev, 0, SGX544_TA_DPM_STATE_PAGE),
			 sgx_rd_core(sdev, 1, SGX544_TA_DPM_STATE_PAGE));
	ta_wr(sdev, SGX544_TA_STORE_0224, SGX544_TA_STORE_0224_RAW);
	if (wait_cores)
		err = scene_store_wait(sdev, pd);
	else
		err = ta_wait(sdev, SGX_CR_EVENT_STATUS, SGX544_TA_EVENT_STATUS_STORE_DONE_VAL,
			      SGX544_TA_WAIT_STORE, pd);
	if (log)
		drm_info(&sdev->base,
			 "ta: store: scene %llu kick %u: %s after %lld us, events master 0x%08x cores 0x%08x 0x%08x\n",
			 sgx544_ta_scene_seq, k, err ? "timed out" : "done",
			 ktime_us_delta(ktime_get(), t0), sgx_rd(sdev, SGX_CR_EVENT_STATUS),
			 sgx_rd_core(sdev, 0, SGX_CR_EVENT_STATUS),
			 sgx_rd_core(sdev, 1, SGX_CR_EVENT_STATUS));
	if (err)
		return err;
	scene_master_cmd(sdev, ta, SGX544_MASTER_CMD_STORE_VAL);
	return 0;
}

/* Before kick @k past the first: the stored state loaded back, the master's command 2. */
static int scene_load(void *priv, const struct pvrsgx_sgx544_ta_scene *s, u32 k)
{
	struct pvrsgx_job *job = priv;
	struct pvrsgx_device *sdev = job->ctx->sdev;
	struct pvrsgx_ta_ctx *ta = job->transfer.ta;
	int err;

	scene_state_page(sdev, ta);
	ta_wr(sdev, SGX544_TA_DPM_CLEAR_A, SGX544_TA_DPM_LOAD_VAL);
	err = ta_wait(sdev, SGX_CR_EVENT_STATUS, BIT(SGX544_TA_EVENT_STATUS_LOADED_SHIFT),
		      SGX544_TA_WAIT_LOAD, pvrsgx_mmu_pd_addr(job->ctx->vm->mmu));
	if (err)
		return err;
	ta_wr(sdev, SGX544_TA_DPM_STATE_STORE, scene_area(ta, SGX544_TA_SCENE_DPM_OFF,
							  SGX544_TA_SCENE_DPM_BYTES,
							  SGX544_TA_SCENE_CORE));
	/* Per-core arrays: each core's DPM area (a bank-0 write leaves core 1's at 0, run p3). */
	for (u32 c = 0; scene_per_core(s) && c < s->ncores; c++)
		ta_wr_core(sdev, c, SGX544_TA_DPM_STATE_STORE,
			   scene_area(ta, SGX544_TA_SCENE_DPM_OFF, SGX544_TA_SCENE_DPM_BYTES, c));
	ta_wr(sdev, SGX544_TA_DPM_CLEAR_B, SGX544_TA_DPM_LOAD_VAL);
	ta_wr(sdev, SGX544_TA_CTL_LOAD,
	      scene_area(ta, SGX544_TA_SCENE_CTL_OFF, SGX544_TA_SCENE_CTL_BYTES,
			 SGX544_TA_SCENE_CORE));
	for (u32 c = 0; scene_per_core(s) && c < s->ncores; c++)
		ta_wr_core(sdev, c, SGX544_TA_CTL_LOAD,
			   scene_area(ta, SGX544_TA_SCENE_CTL_OFF, SGX544_TA_SCENE_CTL_BYTES, c));
	ta_wr(sdev, SGX544_TA_CLEAR_KICK, SGX544_TA_CLEAR_KICK_LOAD_VAL);
	udelay(SGX544_INVAL_SETTLE_US);
	scene_master_cmd(sdev, ta, SGX544_MASTER_CMD_LOAD_VAL);
	ta_dpm_0750(sdev);
	return 0;
}

/*
 * A render scene's DPM state, the per-macrotile page lists, moved over to the
 * 3D's context before the hand-over, which a 3D crossing a macrotile boundary
 * returns pages from (sgx544-a31.md, "Eighteenth round"; every render job since
 * round 28): 0x0630 the slot less b3 and 0x062c the scene's state page; a clear
 * with b0 toggled; 0x065c = 1; a store; a clear; a load with b0 toggled;
 * 0x065c = 0 (scene_dpm_move()).
 *
 * Bring-up (SGX544 render job, default 0): more of the DPM work a working
 * render does around the 3D's free-list load, before its 3D starts.
 *  b0: none (the move above, which every render job now runs).
 *  b1: after the hand-over: 0x063c = 2, committed (master 0x4a58 b0 clear, 0x06a4 = 1, a wait
 *      for EVENT_STATUS b0, acked, 0x4a58 back), and 0x0658 = 1.
 *  b2: before the hand-over: master 0x4800's b31 set.
 *  b3: without b1: 0x0658 = 1 alone, after the hand-over.
 *  b4: without b1: b1's commit alone, 0x0658 left as it is.
 *  b5: each 3D core's 0x04c0 a zeroed page (SGX544_TA_RENDER_DPM_04C0_FLAG
 *      above), written with the hand-over.
 */
#if IS_ENABLED(CONFIG_DRM_POWERVR_SGX_BRINGUP_PROBES)
module_param_named(sgx544_ta_render_dpm, pvrsgx_sgx544_ta_render_dpm, uint, 0644);
MODULE_PARM_DESC(sgx544_ta_render_dpm, "Bring-up (SGX544): more of the render's DPM steps around the hand-over: b0 none (the move is always done), b1 0x063c = 2 committed and 0x0658 = 1, b2 master 0x4800 b31, b3 0x0658 = 1 alone, b4 the commit alone, b5 each core's 0x04c0 a zeroed page (default 0)");
#endif
#define SGX544_TA_RENDER_DPM_COMMIT_FLAG	BIT(1)
#define SGX544_TA_RENDER_DPM_MASTER_FLAG	BIT(2)
#define SGX544_TA_RENDER_DPM_0658_FLAG		BIT(3)	/* 0x0658 = 1 alone, without b1's commit */
#define SGX544_TA_RENDER_DPM_COMMIT_ONLY_FLAG	BIT(4)	/* b1's commit without its 0x0658 = 1 */
#define SGX544_TA_DPM_SLOT_B3_FLAG		BIT(3)	/* cleared for the move */
#define SGX544_TA_DPM_065C			0x065c	/* 1 while the state is moved */
#define SGX544_TA_DPM_065C_MOVE_VAL		1
#define SGX544_TA_DPM_065C_OFF_VAL		0
#define SGX544_TA_WAIT_MOVE			"the state's move to the 3D"
#define SGX544_TA_DPM_063C_RENDER_VAL		2
/* EVENT_STATUS b0, "DPM 3D memory free": the commit's event (0x4a58 b0 masks it meanwhile) */
#define SGX544_MASTER_EVENT_STATUS		0x412c	/* the master's and each core's copies */
#define SGX544_CORE0_EVENT_STATUS		0x812c
#define SGX544_CORE1_EVENT_STATUS		0xc12c
#define SGX544_TA_WAIT_COMMIT			"0x063c's commit"
#define SGX544_TA_DPM_0658			0x0658	/* 1 for a render, 0 for a transfer */
#define SGX544_TA_DPM_0658_RENDER_VAL		1
#define SGX544_MASTER_4800_B31_FLAG		BIT(31)

/*
 * A hang's state, read once nothing moves any more (docs/porting/ta-3d-overlap.md,
 * "The hangs"): which phase stopped, and whether the page count, the DPM's slots
 * or the microkernel's own count of events is what it waits on.
 */
/* The microkernel's control block, words (ukernel/cores/sgx544.py, sgx545.py). */
#define UKCTL_XFER_WORD			0x15	/* the context of the 3D in flight, or 0 */
/* b0 the end of the render still to come, b1 the pages freed */
#define UKCTL_XR_WAIT_WORD		0x2b
#define UKCTL_XR_FREE_ACKS_WORD		0x2c	/* pages-freed events since the kick */
#define UKCTL_XR_FREE_AFTER_END_WORD	0x2d	/* those of them after the render's end */
#define UKCTL_XR_END_LOG_WORD		0x3c	/* 0x063c as the render's end found it, low half */
static_assert((UKCTL_XR_END_LOG_WORD + 1) * sizeof(u32) <= sizeof(struct pvrsgx_fw_ta3d_ctl));

static u32 ukctl_word(struct pvrsgx_device *sdev, u32 word)
{
	return READ_ONCE(((const u32 *)sdev->fw.cpu[PVRSGX_FW_TA3DCTL])[word]);
}

/* @then, in us before @now; -1 when it never happened. */
static s64 hang_us_ago(u64 now, u64 then)
{
	return then ? div_s64((s64)(now - then), NSEC_PER_USEC) : -1;
}

void pvrsgx_ta_hang_log(struct pvrsgx_device *sdev)
{
	static const u16 regs[] = {
		SGX544_TA_DPM_SLOT, SGX544_TA_DPM_STATE_PAGE, SGX544_TA_DPM_STATE_PAGE1,
		SGX544_TA_DPM_063C, SGX544_TA_DPM_0658, SGX544_TA_DPM_065C,
		SGX544_TA_DPM_FREE_RANGE, SGX544_TA_DPM_FREE_TAIL, SGX544_TA_DPM_FREE_NEXT,
		SGX544_TA_DPM_TA_THRESH, SGX544_TA_DPM_ZLS_THRESH, SGX544_TA_DPM_PDS_THRESH,
		SGX544_TA_DPM_3D_FREE_HEAD, SGX544_TA_DPM_3D_FREE_PREV, SGX544_TA_DPM_3D_FREE_START,
		SGX544_TA_DPM_3D_FREE_CTL, SGX544_TA_DPM_HEAD, SGX544_TA_DPM_3D_HEAD,
		SGX544_TA_DPM_PREV, SGX544_TA_DPM_TAKEN, SGX544_TA_DPM_TAKEN2,
		SGX544_CR_0A74, SGX544_MASTER_EVENT_STATUS,
	};
	const struct pvrsgx_overlap *ovl = &sdev->ovl;
	u64 now = ktime_get_ns();
	char line[ARRAY_SIZE(regs) * sizeof(" 0000=00000000")];
	int n = 0;

	if (sdev->family->core != PVRSGX_CORE_SGX544)
		return;
	for (u32 i = 0; i < ARRAY_SIZE(regs); i++)
		n += scnprintf(line + n, sizeof(line) - n, " %04x=%08x", regs[i],
			       sgx_rd(sdev, regs[i]));
	drm_err(&sdev->base, "hang: regs%s\n", line);
	drm_err(&sdev->base,
		"hang: microkernel 3D context 0x%08x waits 0x%x, pages-freed events %u (%u after the end), end found 0x%08x\n",
		ukctl_word(sdev, UKCTL_XFER_WORD), ukctl_word(sdev, UKCTL_XR_WAIT_WORD),
		ukctl_word(sdev, UKCTL_XR_FREE_ACKS_WORD),
		ukctl_word(sdev, UKCTL_XR_FREE_AFTER_END_WORD),
		ukctl_word(sdev, UKCTL_XR_END_LOG_WORD));
	drm_err(&sdev->base,
		"hang: scene %llu, overlapped %llu deferred %llu held %llu, list loaded %llu carried %llu, 3D stage waiting %d; us ago: list loaded %lld, TA kicked %lld, 3D kicked %lld, last done %lld\n",
		sgx544_ta_scene_seq, ovl->overlapped, ovl->deferred, ovl->held,
		ovl->list_loads, ovl->list_carried, !!READ_ONCE(ovl->pending),
		hang_us_ago(now, ovl->list_load_ns), hang_us_ago(now, ovl->ta_kick_ns),
		hang_us_ago(now, ovl->kick_3d_ns), hang_us_ago(now, ovl->done_ns));
}

/* b0's steps: the scene's DPM state over to the 3D's context. */
static int scene_dpm_move(struct pvrsgx_device *sdev, struct pvrsgx_ta_ctx *ta, u32 pd)
{
	u32 slot = sgx_rd(sdev, SGX544_TA_DPM_SLOT) & ~SGX544_TA_DPM_SLOT_B3_FLAG;
	int err;

	ta_wr(sdev, SGX544_TA_DPM_SLOT, slot);
	ta_wr(sdev, SGX544_TA_DPM_STATE_PAGE, kobj_va(ta->state));
	/* clear, b0 toggled */
	ta_wr(sdev, SGX544_TA_DPM_SLOT, slot ^ SGX544_TA_DPM_SLOT_RUN_FLAG);
	ta_wr(sdev, SGX544_TA_DPM_CLEAR_A, SGX544_TA_DPM_CLEAR_STATE_VAL);
	err = ta_wait(sdev, SGX_CR_EVENT_STATUS, SGX544_TA_EVENT_CLEARED_FLAG, SGX544_TA_WAIT_MOVE,
		      pd);
	ta_wr(sdev, SGX544_TA_DPM_SLOT, slot);
	if (err)
		return err;
	ta_wr(sdev, SGX544_TA_DPM_065C, SGX544_TA_DPM_065C_MOVE_VAL);
	/* store */
	ta_wr(sdev, SGX544_CR_0C74, sgx_rd(sdev, SGX544_CR_0C74) & ~SGX544_CR_0C74_B9_FLAG);
	ta_wr(sdev, SGX544_TA_DPM_CLEAR_A, SGX544_TA_DPM_STORE_VAL);
	err = ta_wait(sdev, SGX_CR_EVENT_STATUS, BIT(SGX544_TA_EVENT_STATUS_STORED_SHIFT),
		      SGX544_TA_WAIT_MOVE, pd);
	if (err)
		return err;
	/* clear */
	ta_wr(sdev, SGX544_TA_DPM_CLEAR_A, SGX544_TA_DPM_CLEAR_STATE_VAL);
	err = ta_wait(sdev, SGX_CR_EVENT_STATUS, SGX544_TA_EVENT_CLEARED_FLAG, SGX544_TA_WAIT_MOVE,
		      pd);
	if (err)
		return err;
	/* load, b0 toggled */
	ta_wr(sdev, SGX544_TA_DPM_SLOT, slot ^ SGX544_TA_DPM_SLOT_RUN_FLAG);
	ta_wr(sdev, SGX544_CR_0C74, sgx_rd(sdev, SGX544_CR_0C74) & ~SGX544_CR_0C74_B9_FLAG);
	ta_wr(sdev, SGX544_TA_DPM_CLEAR_A, SGX544_TA_DPM_LOAD_VAL);
	err = ta_wait(sdev, SGX_CR_EVENT_STATUS, BIT(SGX544_TA_EVENT_STATUS_LOADED_SHIFT),
		      SGX544_TA_WAIT_MOVE, pd);
	ta_wr(sdev, SGX544_TA_DPM_SLOT, slot);
	if (err)
		return err;
	ta_wr(sdev, SGX544_TA_DPM_065C, SGX544_TA_DPM_065C_OFF_VAL);
	drm_dbg(&sdev->base, "ta: DPM state moved to the 3D\n");
	return 0;
}

/*
 * The scene's DPM state, kept in the PB for its release after its 3D, when its own page may be
 * gone. A copy by the CPU: the move's store writes the first two words alone, the others are
 * from the TA's stores, and a release with those two returns two pages.
 */
#define SGX544_TA_DPM_STATE_COPY_WORDS	64u	/* every scene so far has its last at word 33 */
static void scene_state_keep(struct pvrsgx_device *sdev, const struct pvrsgx_ta_ctx *ta)
{
	const u32 *from = kobj_cpu(ta->state);
	u32 *to = pvrsgx_pb_state_cpu(ta->pb);

	for (u32 i = 0; i < SGX544_TA_DPM_STATE_COPY_WORDS; i++)
		WRITE_ONCE(to[i], READ_ONCE(from[i]));
	wmb();	/* in memory before the DPM is told to load it */
	if (!READ_ONCE(pvrsgx_sgx544_ovl_list_check))
		return;
	for (u32 i = SGX544_TA_DPM_STATE_COPY_WORDS; i < SGX544_TA_STATE_BYTES / sizeof(u32); i++) {
		if (!READ_ONCE(from[i]))
			continue;
		sgx544_ovl_list_stats[LIST_STAT_BAD]++;
		drm_err_ratelimited(&sdev->base,
				    "ta: the DPM state has word %u, past the part kept\n", i);
		break;
	}
}

/* sgx544_ovl_slots: 0x0630 b1 names the slot that has this scene's state, for its 3D. */
static void scene_slot_3d(struct pvrsgx_device *sdev, const struct pvrsgx_ta_ctx *ta)
{
	bool slot1 = ta->slot || pvrsgx_sgx544_ovl_slots == SGX544_OVL_SLOTS_MOVED_VAL;
	u32 v = sgx_rd(sdev, SGX544_TA_DPM_SLOT);

	if (!pvrsgx_sgx544_ovl_slots)
		return;
	if (slot1)
		ta_wr(sdev, SGX544_TA_DPM_STATE_PAGE1, kobj_va(ta->state));
	ta_wr(sdev, SGX544_TA_DPM_SLOT, slot1 ? v | SGX544_TA_DPM_SLOT_3D_FLAG :
						v & ~SGX544_TA_DPM_SLOT_3D_FLAG);
}

/* b1's steps: 0x063c = 2, committed, and 0x0658 = 1 (with @render_0658). */
static int scene_dpm_commit(struct pvrsgx_device *sdev, u32 pd, bool render_0658)
{
	u32 m = sgx_rd(sdev, SGX544_CR_MASTER_EVENT_PDS_ENABLE);
	int err;

	ta_wr(sdev, SGX544_TA_DPM_063C, SGX544_TA_DPM_063C_RENDER_VAL);
	ta_wr(sdev, SGX544_CR_MASTER_EVENT_PDS_ENABLE,
	      m & ~SGX544_CR_MASTER_EVENT_PDS_ENABLE_B0_FLAG);
	ta_wr(sdev, SGX544_TA_DPM_COMMIT, SGX544_TA_DPM_COMMIT_RUN_VAL);
	err = ta_wait(sdev, SGX_CR_EVENT_STATUS, SGX544_TA_EVENT_STATUS_COMMIT_FLAG,
		      SGX544_TA_WAIT_COMMIT, pd);
	if (err)
		drm_err(&sdev->base, "ta: commit: 0x412c 0x%08x 0x812c 0x%08x 0xc12c 0x%08x\n",
			sgx_rd(sdev, SGX544_MASTER_EVENT_STATUS),
			sgx_rd(sdev, SGX544_CORE0_EVENT_STATUS),
			sgx_rd(sdev, SGX544_CORE1_EVENT_STATUS));
	ta_wr(sdev, SGX544_CR_MASTER_EVENT_PDS_ENABLE, m);
	if (err)
		return err;
	if (render_0658)
		ta_wr(sdev, SGX544_TA_DPM_0658, SGX544_TA_DPM_0658_RENDER_VAL);
	drm_info(&sdev->base, "ta: 0x063c committed%s\n", render_0658 ? ", 0x0658 = 1" : "");
	return 0;
}

/*
 * sgx544_ovl_list_check, with sgx544_ovl_one_list: walk the free list in memory at each hand-over,
 * where no TA and no 3D runs, from its head to its end. It must reach the end
 * with no page twice and none outside the PB, and the pages not on it must be as
 * many as the DPM counts in use: then no page in use is also free. Nor may it
 * have a page this scene took (scene_list_order()): a release of the wrong scene's pages
 * leaves the links and the count right.
 */

static void scene_list_check(struct pvrsgx_device *sdev, struct pvrsgx_pb *pb, u32 used,
			     enum list_stat stat)
{
	u32 ends = sgx_rd(sdev, SGX544_TA_DPM_HEAD);
	struct pvrsgx_pb_list l = {
		.links = kobj_cpu(pb->freelist), .first = pb->first, .last = pb->last,
		.head = ends & SGX544_TA_PAGE_LOW_MASK, .tail = ends >> SGX544_TA_PAGE_SHIFT,
		.used = used, .order = pb->order,
		.order_pages = pb->one_list && stat == LIST_STAT_PEAK ? pb->order_pages : 0,
		.seen = pb->seen,
	};
	const char *bad = pvrsgx_pb_list_check(&l);

	sgx544_ovl_list_stats[LIST_STAT_CHECKS]++;
	sgx544_ovl_list_stats[stat] = max(sgx544_ovl_list_stats[stat], used);
	if (bad) {
		sgx544_ovl_list_stats[LIST_STAT_BAD]++;
		drm_err_ratelimited(&sdev->base, "ta: the free list %s: scene %llu, at page 0x%x after %u, end 0x%x, %u of %u in use\n",
				    bad, sgx544_ta_scene_seq, l.page, l.pages, l.tail, used,
				    pb->last - pb->first + 1);
	} else {
		drm_info_once(&sdev->base, "ta: the free list checked: %u free, %u in use\n",
			      l.pages, used);
	}
}

/*
 * The one list at a hand-over, when nothing takes from it or returns to it: is
 * it due a load as new (pvrsgx_pb_list_due())? The next scene then waits for an
 * idle GPU (pvrsgx_prepare_job()).
 */
static void scene_list_look(struct pvrsgx_device *sdev, struct pvrsgx_pb *pb)
{
	u32 used = sgx_rd(sdev, SGX544_TA_DPM_TAKEN) >> SGX544_TA_PAGE_SHIFT;

	if (READ_ONCE(pvrsgx_sgx544_ovl_list_check) && !pb->halves)
		scene_list_check(sdev, pb, used, LIST_STAT_PEAK);
	if (!pb->one_list)
		return;
	sdev->ovl.list_scenes++;
	if (pvrsgx_pb_list_due(pb->last - pb->first + 1, used, sdev->ovl.list_scenes))
		WRITE_ONCE(sdev->ovl.list_drain, true);
}

/*
 * From the completion path, a serial render found done with nothing else running: its
 * counters logged, the list checked. Every page should be back.
 */
void pvrsgx_ta_render_end(struct pvrsgx_device *sdev)
{
	struct pvrsgx_pb *pb = READ_ONCE(sdev->pb);

	if (sdev->family->core != PVRSGX_CORE_SGX544)
		return;
	if (sgx544_debug(SGX544_DEBUG_DPM_RENDER_END_FLAG))
		ta_dpm_log(sdev, "after the render");
	if (READ_ONCE(pvrsgx_sgx544_ovl_list_check) && pb && !pb->halves)
		scene_list_check(sdev, pb, sgx_rd(sdev,
						  SGX544_TA_DPM_TAKEN) >> SGX544_TA_PAGE_SHIFT,
				 LIST_STAT_LEFT);
}

/* The 3D's free list from the TA's live counters. */
/*
 * SGX544 overlap with the one free list (sgx544_ovl_one_list): 0x0664 is the mask of which of the
 * host's, the TA's and the 3D's parameter buffers differ. The hand-over writes 5 (the TA's and
 * the 3D's differ) and loads the 3D's side again for every scene, as with a list per scene.
 * b0: 0x0664 = 0 after the hand-over's load, as both sides have the one list then.
 * b1: the 3D's side is loaded once for each load of the list, not at every hand-over.
 */
static unsigned int pvrsgx_sgx544_ovl_one_pb;
module_param_named(sgx544_ovl_one_pb, pvrsgx_sgx544_ovl_one_pb, uint, 0444);
MODULE_PARM_DESC(sgx544_ovl_one_pb, "SGX544 overlap, on trial: with sgx544_ovl_one_list, b0: 0x0664 names one buffer for the TA and the 3D after the hand-over; b1: the 3D's side loaded once for each list load (default 0)");
#define SGX544_OVL_ONE_PB_SAME_FLAG	BIT(0)
#define SGX544_OVL_ONE_PB_ONCE_FLAG	BIT(1)
#define SGX544_TA_DPM_3D_FREE_CTL_SAME_VAL	0

/* The hand-over's load of the 3D's side, or with the one list none when it has it. */
static int scene_load_3d_side(struct pvrsgx_device *sdev, const struct pvrsgx_pb *pb, u32 pd)
{
	u32 one = pb->one_list ? pvrsgx_sgx544_ovl_one_pb : 0;
	int err;

	if ((one & SGX544_OVL_ONE_PB_ONCE_FLAG) && sdev->ovl.list_3d)
		return 0;
	pvrsgx_ta_handover(sdev, 0);
	err = ta_wait(sdev, SGX_CR_EVENT_STATUS2, SGX544_TA_EVENT_STATUS2_HANDOVER_DONE_FLAG,
		      SGX544_TA_WAIT_HANDOVER, pd);
	if (err)
		return err;
	sdev->ovl.list_3d = true;
	if (one & SGX544_OVL_ONE_PB_SAME_FLAG)
		ta_wr(sdev, SGX544_TA_DPM_3D_FREE_CTL, SGX544_TA_DPM_3D_FREE_CTL_SAME_VAL);
	return 0;
}

static int scene_handover(void *priv, const struct pvrsgx_sgx544_ta_scene *s)
{
	struct pvrsgx_job *job = priv;
	struct pvrsgx_device *sdev = job->ctx->sdev;
	u32 pd = pvrsgx_mmu_pd_addr(job->ctx->vm->mmu);
	u32 rd = PVRSGX_PROBE(pvrsgx_sgx544_ta_render_dpm);
	int err;

	if (pvrsgx_sgx544_ovl_slots != SGX544_OVL_SLOTS_TURNS_VAL) {
		err = scene_dpm_move(sdev, job->transfer.ta, pd);
		if (err)
			return err;
	}
	if (job->transfer.ta->pb->one_list)
		scene_state_keep(sdev, job->transfer.ta);
	scene_slot_3d(sdev, job->transfer.ta);
	if (rd & SGX544_TA_RENDER_DPM_MASTER_FLAG)
		ta_wr(sdev, SGX544_MASTER_4800, sgx_rd(sdev, SGX544_MASTER_4800) |
		      SGX544_MASTER_4800_B31_FLAG);
	if (job->transfer.ta->buf_04c0) {
		u32 va = kobj_va(job->transfer.ta->buf_04c0);

		for (u32 c = 0; c < sdev->num_cores; c++)
			ta_wr(sdev, SGX544MP_CORE_BANK(c) + SGX544_CR_3D_04C0, va);
		drm_info(&sdev->base, "ta: 0x04c0 page 0x%08x: 0x84c0 0x%08x 0xc4c0 0x%08x\n", va,
			 sgx_rd(sdev, SGX544_CORE0_3D_04C0), sgx_rd(sdev, SGX544_CORE1_3D_04C0));
	}
	ta_dpm_log(sdev, "after the TA");
	scene_half_log(sdev, job->transfer.ta, "after the TA");
	scene_list_look(sdev, job->transfer.ta->pb);
	err = scene_load_3d_side(sdev, job->transfer.ta->pb, pd);
	/* Between the TA and the 3D: what may start the event program, or the host's IRQ, on b0. */
	drm_dbg(&sdev->base,
		"ta: event enables: master 0x4a58 0x%08x, cores 0x%08x 0x%08x; 0x0130 0x%08x 0x%08x 0x%08x\n",
		 sgx_rd(sdev, SGX544_CR_MASTER_EVENT_PDS_ENABLE),
		 sgx_rd_core(sdev, 0, sdev->cr->event_pds_enable),
		 sgx_rd_core(sdev, 1, sdev->cr->event_pds_enable),
		 sgx_rd(sdev, SGX_CR_EVENT_HOST_ENABLE),
		 sgx_rd_core(sdev, 0, SGX_CR_EVENT_HOST_ENABLE),
		 sgx_rd_core(sdev, 1, SGX_CR_EVENT_HOST_ENABLE));
	if (!err && (rd & (SGX544_TA_RENDER_DPM_COMMIT_FLAG |
			   SGX544_TA_RENDER_DPM_COMMIT_ONLY_FLAG))) {
		err = scene_dpm_commit(sdev, pd, rd & SGX544_TA_RENDER_DPM_COMMIT_FLAG);
		job->transfer.dpm_committed = !err;
	} else if (!err && (rd & SGX544_TA_RENDER_DPM_0658_FLAG)) {
		ta_wr(sdev, SGX544_TA_DPM_0658, SGX544_TA_DPM_0658_RENDER_VAL);
	}
	if (!err && (sdev->fw.features & PVRSGX_UKFW_RELEASE_BY_HOST))
		sdev->ovl.release_gen = sdev->fw_gen + 1;
	ta_dpm_log(sdev, "after the hand-over");
	if (!err)
		ta_dump(job);
	return err;
}

static const struct pvrsgx_sgx544_ta_ops scene_ops = {
	.begin = scene_begin,
	.first_clear = scene_first_clear,
	.load = scene_load,
	.kick = scene_kick,
	.store = scene_store,
	.handover = scene_handover,
};

/*
 * The TA's pass on core 0 alone, whatever MASTER_CORE held before it: the
 * second core's copy of the tiling set stays at its reset value, and a TA the
 * master shares out does not finish (SGX544_TA_MASTER_ONE_CORE above). The
 * value is put back whether the pass finished or not, so the 3D and the next
 * job find the cores they were given.
 */
int pvrsgx_ta_setup(struct pvrsgx_job *job)
{
	struct pvrsgx_device *sdev = job->ctx->sdev;
	u32 cores;
	int err;

	if (!job->transfer.ta)
		return 0;

	cores = sgx_rd(sdev, SGX544_TA_MASTER_CORE);
	/* A scene with per-core arrays runs on every core, as the 3D does. */
	if (!job->transfer.scene.nkicks || !scene_per_core(&job->transfer.scene))
		ta_wr(sdev, SGX544_TA_MASTER_CORE, SGX544_TA_MASTER_ONE_CORE_VAL);
	/* A render's scene, or a transfer's pass with the bring-up parameters. */
	err = job->transfer.scene.nkicks ?
	      pvrsgx_sgx544_ta_run(&job->transfer.scene, &scene_ops, job) : ta_pass(job);
	ta_wr(sdev, SGX544_TA_MASTER_CORE, cores);
	return err;
}

/* The TA stage's plan step for the hand-over: nothing; pvrsgx_ta_setup_3d() runs it. */
static int scene_handover_later(void *priv, const struct pvrsgx_sgx544_ta_scene *s)
{
	struct pvrsgx_job *job = priv;

	job->transfer.ta->handover_pending = true;
	return 0;
}

static const struct pvrsgx_sgx544_ta_ops scene_ops_ta = {
	.begin = scene_begin,
	.first_clear = scene_first_clear,
	.load = scene_load,
	.kick = scene_kick,
	.store = scene_store,
	.handover = scene_handover_later,
};

bool pvrsgx_ta_scene_per_core(const struct pvrsgx_job *job)
{
	return job->transfer.ta && job->transfer.scene.nkicks &&
	       scene_per_core(&job->transfer.scene);
}

/*
 * The TA stage. MASTER_CORE as pvrsgx_ta_setup() has it: a per-core scene
 * never writes it, so one running beside another job's 3D leaves that 3D's
 * cores alone; a one-core scene writes it and so never overlaps a 3D (run_job
 * gives it the scheduler's every credit).
 */
int pvrsgx_ta_setup_ta(struct pvrsgx_job *job)
{
	struct pvrsgx_device *sdev = job->ctx->sdev;
	u32 cores;
	int err;

	if (!job->transfer.ta)
		return 0;
	if (!job->transfer.scene.nkicks)
		return pvrsgx_ta_setup(job);
	cores = sgx_rd(sdev, SGX544_TA_MASTER_CORE);
	if (!scene_per_core(&job->transfer.scene))
		ta_wr(sdev, SGX544_TA_MASTER_CORE, SGX544_TA_MASTER_ONE_CORE_VAL);
	job->transfer.ta->handover_pending = false;
	job->transfer.ta->begin_late = false;
	err = pvrsgx_sgx544_ta_run(&job->transfer.scene, &scene_ops_ta, job);
	ta_wr(sdev, SGX544_TA_MASTER_CORE, cores);
	return err;
}

/* The 3D stage: the hand-over, with MASTER_CORE as the TA stage had it. */
int pvrsgx_ta_setup_3d(struct pvrsgx_job *job)
{
	struct pvrsgx_device *sdev = job->ctx->sdev;
	struct pvrsgx_ta_ctx *ta = job->transfer.ta;
	u32 cores;
	int err;

	if (!ta || !ta->handover_pending)
		return 0;
	ta->handover_pending = false;
	cores = sgx_rd(sdev, SGX544_TA_MASTER_CORE);
	if (!scene_per_core(&job->transfer.scene))
		ta_wr(sdev, SGX544_TA_MASTER_CORE, SGX544_TA_MASTER_ONE_CORE_VAL);
	/* no TA runs, and the 3D before this one has ended */
	err = scene_release(sdev, ta->pb, ta, pvrsgx_mmu_pd_addr(job->ctx->vm->mmu));
	if (err) {
		ta_wr(sdev, SGX544_TA_MASTER_CORE, cores);
		return err;
	}
	if (ta->begin_late) {
		ta->begin_late = false;
		scene_begin_late(sdev);
	}
	err = scene_handover(job, &job->transfer.scene);
	ta_wr(sdev, SGX544_TA_MASTER_CORE, cores);
	return err;
}
