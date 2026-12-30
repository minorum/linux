// SPDX-License-Identifier: GPL-2.0-only
/* Copyright © 2026 Joseph Telaak */

/*
 * Loading and starting the microkernel: the buffers, constants, PDS programs
 * and init scripts it needs.
 *
 * The host interface is version 1 of the microkernel's own
 * (DRM_POWERVR_SGX_FW_IF_V1). The microkernel file (a .usse file, format 1,
 * docs/USSE-FORMAT.md) lists its entry points and patch sites.
 */

#include <drm/drm_print.h>

#include <linux/bitfield.h>
#include <linux/crc32.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/pci.h>
#include <linux/seq_buf.h>
#include <linux/seq_file.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/string.h>

#include <uapi/drm/powervr_sgx_drm.h>

#include "pvrsgx_ccb.h"
#include "pvrsgx_core.h"
#include "pvrsgx_device.h"
#include "pvrsgx_fw.h"
#include "pvrsgx_fwif.h"
#include "pvrsgx_kobj.h"
#include "pvrsgx_mmu.h"
#include "pvrsgx_pds.h"
#include "pvrsgx_pds_interleave.h"

/* The microkernel file's header. */
#define UKFW_MAGIC0		0x35584753	/* "SGX5" */
#define UKFW_MAGIC1		0x4e524b55	/* "UKRN" */
#define UKFW_HEADER_MIN		0x60
#define UKFW_FORMAT_MAJOR	1
#define UKFW_IF_MAJOR		1
/* The interface word: the major version at b16-31, the minor at b0-15. */
#define UKFW_IFACE_MAJOR_MASK	GENMASK(31, 16)
#define UKFW_IFACE_MINOR_MASK	GENMASK(15, 0)
/* The isa word: the instruction set the image is for; 0 in older files, read as USSE1. */
#define UKFW_ISA_USSE1		1
#define UKFW_ISA_USSE2		2
#define UKFW_FEATURES		(PVRSGX_UKFW_CLEANUP_V2 | PVRSGX_UKFW_SECURE | \
				 PVRSGX_UKFW_DONE_SEQ | PVRSGX_UKFW_SINGLE_CONTEXT | \
				 PVRSGX_UKFW_VIS_RESULTS | PVRSGX_UKFW_SGX530_ZLS | \
				 PVRSGX_UKFW_DCU_INVAL | PVRSGX_UKFW_RENDER_3D | \
				 PVRSGX_UKFW_HOST_TA_EVENTS | PVRSGX_UKFW_RELEASE_BY_HOST | \
				 PVRSGX_UKFW_HOST_EVENTS)
/* Bits 16-31: the microkernel's own build variants, nothing the host must know. */
#define UKFW_FEATURES_PRIVATE	GENMASK(31, 16)
#define UKFW_ALIGN_BYTES	0x10	/* a 16-byte instruction alignment, left after the PDS */
#define UKFW_MAX_IMAGE	(CODE_ARENA_SIZE - PDS_BYTES - UKFW_ALIGN_BYTES)

struct ukfw_header {
	__le32 magic[2];
	__le32 header_size;
	__le32 interface;
	__le32 features;
	__le32 image_size;
	__le32 image_crc32;
	__le32 n_entries;
	__le32 entries_off;
	__le32 n_patches;
	__le32 patches_off;
	__le32 core_rev;
	/* major << 16 | minor; 0 in files older than the field, read as 1.0 */
	__le32 format;
	__le32 isa;
	__le32 reserved[2];
	char build_id[32];
};

struct ukfw_pair {
	__le32 a, b;
};

enum ukfw_patch_value {
	UKFW_TA3DCTL = 1,
	UKFW_HOSTCTL,
	UKFW_CCBCTL,
	UKFW_CCB,
	UKFW_MISC,
	UKFW_PDTABLE,	/* single-context cores only */
	UKFW_EMITPDS,	/* the emitted PDS program's address >> 4; SGX544 only */
};

/* The isa word each core table instruction set takes. */
static const u32 ukfw_isa_of[] = {
	[PVRSGX_ISA_SGX545] = UKFW_ISA_USSE1,
	[PVRSGX_ISA_USSE2] = UKFW_ISA_USSE2,
};

/* Whether an image's isa word fits a core that runs isa. */
static bool ukfw_isa_ok(enum pvrsgx_isa isa, u32 word)
{
	return isa < ARRAY_SIZE(ukfw_isa_of) && (word ?: UKFW_ISA_USSE1) == ukfw_isa_of[isa];
}

/* The entry table's programs: 0-4 the entry PDS programs, 5 the emitted worker. */
#define UKFW_PROG_WORKER	5
/* UKFW_EMITPDS's value: the emitted program's address in 16-byte units. */
#define UKFW_EMITPDS_UNIT_SHIFT	4

/* The POWER command: data word 1. */
#define POWER_OFF			1
/* The POWER command's argument words (its data). */
#define PVRSGX_KCMD_POWER_WORDS		6

/* The microkernel's timer runs at 1 kHz. */
#define UKERNEL_TIMER_HZ	1000

/*
 * The host control block's timer word: the event timer's period in core clocks,
 * which the microkernel loads into SGX_CR_EVENT_TIMER when it starts.
 */
static u32 uk_timer_clock(const struct pvrsgx_device *sdev)
{
	return pvrsgx_clock_hz(sdev) / UKERNEL_TIMER_HZ;
}

/*
 * The waits of a start and a stop: the init task's, as the host hands the
 * init status to the microkernel (EDM launch); INIT_COMPLETE and
 * POWEROFF_COMPLETE, half a second; the clocks' gate after a power-off, 100
 * to 200 us a look, 500 looks; and the bus master's release before a
 * restart, 10 ms.
 */
#define PVRSGX_EDM_INIT_RUN_MS		20
#define PVRSGX_INIT_TIMEOUT_US		500000
#define PVRSGX_POWEROFF_CLOCKS_WAIT_US	100
#define PVRSGX_POWEROFF_CLOCKS_POLLS	500
#define PVRSGX_FW_RESTART_BUS_MASTER_US	10000

/* The kernel data arena's buffers, in the order the microkernel's patch values name them. */
#define CCB_BUF_BYTES		0x2000	/* PVRSGX_CCB_SLOTS commands */
#define CCBCTL_BUF_BYTES	0x8
#define KICKER_BUF_BYTES	0x4
#define MISC_BUF_BYTES		0x54

/* The PDS programs' source sizes, as the image build lays them out. */
#define PDS0_BYTES		0x18
#define PDS1_BYTES		0x38
#define PDS2_BYTES		0x18
#define PDS3_BYTES		0x100
#define PDS4_BYTES		0x68

#define KDATA_CCB_OFF		0x0000
#define KDATA_CCBCTL_OFF	0x2000
#define KDATA_KICKER_OFF	0x2010
#define KDATA_TA3DCTL_OFF	0x3000
/* Right after the control block, which fills 0x3000-0x30ff. */
#define KDATA_HOSTCTL_OFF	0x3100
#define KDATA_HOSTCTL_BYTES	0x44
#define KDATA_MISC_OFF		0x3160

/* The code arena: the PDS source programs, then the image. */
#define KCODE_PDS0_OFF		0x000
#define KCODE_PDS1_OFF		0x020
#define KCODE_PDS2_OFF		0x060
#define KCODE_PDS3_OFF		0x090
#define KCODE_PDS4_OFF		0x190

/*
 * Where each buffer lives: its offset in the kernel data or code arena, and
 * its size.
 */
static const struct {
	bool code;
	u32 offset, size;
} layout[PVRSGX_FW_NBUF] = {
	[PVRSGX_FW_CCB] = { false, KDATA_CCB_OFF, CCB_BUF_BYTES },
	[PVRSGX_FW_CCBCTL] = { false, KDATA_CCBCTL_OFF, CCBCTL_BUF_BYTES },
	[PVRSGX_FW_KICKER] = { false, KDATA_KICKER_OFF, KICKER_BUF_BYTES },
	[PVRSGX_FW_TA3DCTL] = { false, KDATA_TA3DCTL_OFF, sizeof(struct pvrsgx_fw_ta3d_ctl) },
	[PVRSGX_FW_HOSTCTL] = { false, KDATA_HOSTCTL_OFF, KDATA_HOSTCTL_BYTES },
	[PVRSGX_FW_MISC] = { false, KDATA_MISC_OFF, MISC_BUF_BYTES },
	/* The image at 0, then the PDS programs from its end. */
	[PVRSGX_FW_UKERNEL] = { true, 0x0000, 0 },
	[PVRSGX_FW_PDS0] = { true, KCODE_PDS0_OFF, PDS0_BYTES },
	[PVRSGX_FW_PDS1] = { true, KCODE_PDS1_OFF, PDS1_BYTES },
	[PVRSGX_FW_PDS2] = { true, KCODE_PDS2_OFF, PDS2_BYTES },
	[PVRSGX_FW_PDS3] = { true, KCODE_PDS3_OFF, PDS3_BYTES },
	[PVRSGX_FW_PDS4] = { true, KCODE_PDS4_OFF, PDS4_BYTES },
};

static_assert(KDATA_TA3DCTL_OFF + sizeof(struct pvrsgx_fw_ta3d_ctl) <= KDATA_HOSTCTL_OFF);

#define PDS_BYTES	0x200

#define DATA_ARENA_SIZE	0xe000
#define CODE_ARENA_SIZE	0xe000

/*
 * Real EDM init (docs/porting/cores/sgx530-edm-path.md): start the open
 * microkernel on a single-context core (the SGX530) through the §9 bare-DOUTU
 * launch folded into the real init. The §9 launch writes the task's code base
 * 15 with data-master 3, which makes it the EDM requestor, so EDMPROTECT admits
 * its stores (confirmed on hardware: the control block commits under EDMPROTECT).
 * The microkernel owns its own state; the host owns ui32InitStatus and does not
 * wait on it. On by default: the other launch's DOUTU declares no temporaries
 * by the SGX530's packing, where the stock declares 32 for every microkernel
 * task. Only a single-context core acts on it, so the SGX545 path is
 * unaffected.
 */
bool pvrsgx_edm_init = true;
module_param_named(edm_init, pvrsgx_edm_init, bool, 0444);
MODULE_PARM_DESC(edm_init, "Start the open microkernel via the §9 launch folded into real init (single-context cores; default on)");

/* Bring-up probe (SGX530): a value for 0xa74 in place of the init script's (0 = the script's). */
static unsigned int probe_a74;
module_param(probe_a74, uint, 0444);
MODULE_PARM_DESC(probe_a74, "Bring-up (SGX530): value written to 0xa74 at init instead of the script's (default 0, off)");
static unsigned int probe_a58, probe_clkgate;
module_param(probe_a58, uint, 0444);
MODULE_PARM_DESC(probe_a58, "Bring-up (SGX530): event PDS enable value instead of the core's (default 0, off)");
module_param(probe_clkgate, uint, 0444);
MODULE_PARM_DESC(probe_clkgate, "Bring-up (SGX530): CLKGATECTL value at start instead of the core's (default 0, off)");

/* Bring-up probe (SGX530): the EDM launch's event PDS data and info words (0 = the default). */
static unsigned int probe_edm_data, probe_edm_info;
module_param(probe_edm_data, uint, 0444);
MODULE_PARM_DESC(probe_edm_data, "Bring-up (SGX530, edm_init): event PDS data word instead of 3 (default 0, off)");
module_param(probe_edm_info, uint, 0444);
MODULE_PARM_DESC(probe_edm_info, "Bring-up (SGX530, edm_init): event PDS info word instead of 0x13d01 (default 0, off)");

/*
 * Bring-up probe (SGX530, SGX531, SGX544): extra init writes, reg,value pairs,
 * after the core's script.
 */
/* A reg,value pair is two words; the parameter takes 256 of them, 128 pairs. */
#define PROBE_INIT_PAIR_WORDS		2
#define PROBE_INIT_REGS_WORDS		256
/* A register is a word-aligned offset inside the core's register window. */
#define PROBE_INIT_REG_ALIGN_MASK	GENMASK(1, 0)
#define PROBE_INIT_REG_MAX_SGX544	0x10000	/* the SGX544's register window */
#define PROBE_INIT_REG_MAX_SGX530	0x4000	/* the SGX530's, half of it */

static unsigned int probe_init[PROBE_INIT_REGS_WORDS];
static int probe_init_n;
module_param_array(probe_init, uint, &probe_init_n, 0444);
MODULE_PARM_DESC(probe_init, "Bring-up (SGX530, SGX531, SGX544): reg,value pairs (up to 128) written after the init script, at every start (default none)");

/*
 * The SGX544's cache units (docs/porting/cores/sgx544-a31.md, "Cache units";
 * the register uses are to test): 0x0814 = 0xffff turns the data cache (DCU)
 * on, with 0x0800, 0x0804 and 0x0818 at their init values. Then the DCU is
 * invalidated once (0x0810 = 1, EVENT_STATUS2 b7 when done, cleared through
 * EVENT_HOST_CLEAR2), so no line from before is taken for host-written
 * memory. The microkernel invalidates it again at each event and before each
 * transfer (ukernel/cores/sgx544.py, EVENT_DCU_INVAL); an image built with
 * UK_DCU_INVAL=0 doesn't, and declares no PVRSGX_UKFW_DCU_INVAL, so the host's
 * invalidate is the only one it gets.
 */
static const struct pvrsgx_core_init_reg sgx544_cache_init[] = {
	{ SGX544_CR_0800, SGX544_CR_0800_INIT },
	{ SGX544_CR_0804, SGX544_CR_0804_INIT },
	{ SGX544_CR_0818, 0 },
	{ SGX544_CR_0814, SGX544_CR_0814_INIT },
};

static int sgx544_cache_on(struct pvrsgx_device *sdev)
{
	u32 st;
	int err;

	if (sdev->family->core != PVRSGX_CORE_SGX544)
		return 0;
	for (u32 i = 0; i < ARRAY_SIZE(sgx544_cache_init); i++)
		sgx_wr(sdev, sgx544_cache_init[i].reg, sgx544_cache_init[i].val);
	/*
	 * The invalidate is the host's only when the microkernel doesn't do it
	 * itself (PVRSGX_UKFW_DCU_INVAL); one that does invalidates at the start of
	 * every event task and before each transfer's 3D kick.
	 */
	if (sdev->fw.features & PVRSGX_UKFW_DCU_INVAL)
		return 0;
	sgx_wr(sdev, SGX544_CR_DCU_INVAL, SGX544_CR_DCU_INVAL_START);
	err = read_poll_timeout_atomic(sgx_rd, st, st & SGX544_CR_EVENT_STATUS2_DCU_INVAL_FLAG, 1,
				       10000, false, sdev, SGX_CR_EVENT_STATUS2);
	sgx_wr(sdev, SGX_CR_EVENT_HOST_CLEAR2, SGX544_CR_EVENT_STATUS2_DCU_INVAL_FLAG);
	if (err)
		drm_err(&sdev->base, "data cache invalidate did not complete (EVENT_STATUS2 0x%08x)\n",
			st);
	return err;
}

/* Behind DRM_POWERVR_SGX_BRINGUP_PROBES: a normal build writes probe_init in the init script. */
#if IS_ENABLED(CONFIG_DRM_POWERVR_SGX_BRINGUP_PROBES)
static bool probe_init_late;
module_param(probe_init_late, bool, 0644);
MODULE_PARM_DESC(probe_init_late, "Bring-up: write probe_init when the first job after a microkernel start is sent, not in the init script before the init kick (default off)");
#else
static const bool probe_init_late;
#endif

/* The bring-up init writes: probe_init's pairs (SGX530, SGX531, SGX544). */
static void probe_init_write(struct pvrsgx_device *sdev, const char *when)
{
	u32 core = sdev->family->core;
	u32 limit = PROBE_INIT_REG_MAX_SGX530;

	if (core == PVRSGX_CORE_SGX544)
		limit = PROBE_INIT_REG_MAX_SGX544;

	if (core != PVRSGX_CORE_SGX530 && core != PVRSGX_CORE_SGX531 &&
	    core != PVRSGX_CORE_SGX544)
		return;

	for (int i = 0; i + PROBE_INIT_PAIR_WORDS <= probe_init_n; i += PROBE_INIT_PAIR_WORDS) {
		if (probe_init[i] >= limit || probe_init[i] & PROBE_INIT_REG_ALIGN_MASK)
			continue;
		drm_warn(&sdev->base, "probe: init 0x%04x = 0x%08x%s\n",
			 probe_init[i], probe_init[i + 1], when);
		sgx_wr(sdev, probe_init[i], probe_init[i + 1]);
	}
}

/*
 * In the init script, or with probe_init_late (and a microkernel to send jobs
 * to) at the first job after the start instead: pvrsgx_probe_init_late().
 */
void pvrsgx_probe_init_regs(struct pvrsgx_device *sdev)
{
	if (READ_ONCE(probe_init_late) && !sdev->hw_only) {
		sdev->probe_init_pending = true;
		return;
	}
	probe_init_write(sdev, "");
}

/* run_job, before the command is sent: the deferred writes, once per start. */
void pvrsgx_probe_init_late(struct pvrsgx_device *sdev)
{
	if (!sdev->probe_init_pending)
		return;
	sdev->probe_init_pending = false;
	probe_init_write(sdev, " (at the first job)");
}

static bool probe_530(struct pvrsgx_device *sdev, unsigned int v)
{
	return v && sdev->family->core == PVRSGX_CORE_SGX530;
}

static u32 *fw_words(struct pvrsgx_device *sdev, enum pvrsgx_fw_buf b)
{
	return sdev->fw.cpu[b];
}

/* The TA3D control block as the microkernel left it (in-flight slot, PB state). */
void pvrsgx_fw_dump(struct seq_buf *sb, struct pvrsgx_device *sdev, unsigned int b,
		    const char *name)
{
	const u32 *w = fw_words(sdev, b);

	seq_buf_printf(sb, "%s @ 0x%08x:", name, sdev->fw.addr[b]);
	for (u32 i = 0; i < layout[b].size / 4; i++)
		seq_buf_printf(sb, "%s%08x", i % 8 ? " " : "\n  ", READ_ONCE(w[i]));
	seq_buf_puts(sb, "\n");
}

u32 pvrsgx_fw_hostctl(struct pvrsgx_device *sdev, unsigned int word)
{
	return READ_ONCE(fw_words(sdev, PVRSGX_FW_HOSTCTL)[word]);
}

void pvrsgx_fw_hostctl_set(struct pvrsgx_device *sdev, unsigned int word, u32 v)
{
	WRITE_ONCE(fw_words(sdev, PVRSGX_FW_HOSTCTL)[word], v);
}

/*
 * The microkernel's limm placeholder: word 0 is 0x?dbeef in its bits 0-20,
 * word 1's bits 4-8 and 12-17 clear, and a patch's value goes into them.
 */
#define UKFW_LIMM_WORDS			2	/* a limm instruction */
#define UKFW_LIMM_W0_VALUE_MASK		GENMASK(20, 0)
#define UKFW_LIMM_W0_PLACEHOLDER	0x0dbeef
/* Word 1's value bits: 21-25 of the value (b4-8), 26-31 (b12-17). */
#define UKFW_LIMM_W1_LO_MASK		GENMASK(8, 4)
#define UKFW_LIMM_W1_LO_FROM_VAL	21	/* the value's bits 21-25 fill the low part */
#define UKFW_LIMM_W1_HI_MASK		GENMASK(17, 12)
#define UKFW_LIMM_W1_HI_FROM_VAL	26	/* the value's bits 26-31 fill the high part */

/*
 * Fill one of the microkernel's limm placeholders (word 0 0x?dbeef, the value
 * bits of word 1 clear): bits 0-20 to word 0, 21-25 to word 1 bits 4-8, 26-31
 * to word 1 bits 12-17.
 */
static int fw_limm(struct pvrsgx_device *sdev, u32 off, u32 v)
{
	u32 *i = (u32 *)((u8 *)sdev->fw.cpu[PVRSGX_FW_UKERNEL] + off);
	bool ok = (i[0] & UKFW_LIMM_W0_VALUE_MASK) == UKFW_LIMM_W0_PLACEHOLDER &&
		  !(i[1] & (UKFW_LIMM_W1_LO_MASK | UKFW_LIMM_W1_HI_MASK));

	if (off > sdev->fw.image_size - sizeof(u32) * UKFW_LIMM_WORDS || !ok) {
		drm_err(&sdev->base, "%s: no patch placeholder at +0x%x\n", sdev->fw.name, off);
		return -EINVAL;
	}
	/* Word 0 keeps everything above its value (the opcode). */
	i[0] = (i[0] & ~UKFW_LIMM_W0_VALUE_MASK) | (v & UKFW_LIMM_W0_VALUE_MASK);
	i[1] = (i[1] & ~(UKFW_LIMM_W1_LO_MASK | UKFW_LIMM_W1_HI_MASK)) |
	       FIELD_PREP(UKFW_LIMM_W1_LO_MASK, v >> UKFW_LIMM_W1_LO_FROM_VAL) |
	       FIELD_PREP(UKFW_LIMM_W1_HI_MASK, v >> UKFW_LIMM_W1_HI_FROM_VAL);
	return 0;
}

/*
 * The microkernel's control block, rebuilt at every start: after a reset it
 * must not find the previous run's render in flight.
 */
static void ta3dctl_fill(struct pvrsgx_device *sdev)
{
	struct pvrsgx_fw_ta3d_ctl *t = sdev->fw.cpu[PVRSGX_FW_TA3DCTL];
	struct pvrsgx_fw *f = &sdev->fw;

	memset(t, 0, sizeof(*t));
	t->self = f->addr[PVRSGX_FW_TA3DCTL];
	t->host_ctl = f->addr[PVRSGX_FW_HOSTCTL];
	t->ccb_ctl = f->addr[PVRSGX_FW_CCBCTL];
	t->ccb = f->addr[PVRSGX_FW_CCB];
	t->kernel_pd = pvrsgx_mmu_pd_addr(sdev->kernel_mmu);
	/* A fresh microkernel counts finished jobs from 0, and no earlier no-op. */
	WRITE_ONCE(sdev->done_seq, 0);
	WRITE_ONCE(sdev->noops_seen, READ_ONCE(sdev->noops_sent));
}

/*
 * An MP core's PDS programs (the SGX544MP2; docs/porting/cores/sgx544-a31.md,
 * "The first task ran" and "Ten memory operations per event task"). The event
 * program is the bare DOUTU the stage-4 task ran: 8-word data blocks, the
 * core entry's three DOUTU words with the entry, in 8-byte instructions
 * (usse2-isa.md, "DOUTU entry"), at b4 of word 0. For an image with a worker
 * entry, the program its event task emits follows, 16-byte aligned: data
 * DOUTU0 DOUTU1 0 0, then DOUTU (0x07000185) and halt, DOUTU0 the worker in
 * 8-byte instructions << 4 | 0xf, DOUTU1 1, the words that ran. Programs 1-4
 * have no use here and are not built; the event program's data runs into
 * their room. The image sits at code base 15's window base, so an offset in
 * the image is one in the window.
 */
#define MP_EMIT_PDS_OFF		0x40
#define MP_EMIT_PDS_WORDS	6
/* The emitted program's words: data DOUTU0 DOUTU1 0 0, then DOUTU and HALT. */
#define MP_EMIT_WORD_DOUTU0	0
#define MP_EMIT_WORD_DOUTU1	1
#define MP_EMIT_WORD_ZERO0	2
#define MP_EMIT_WORD_ZERO1	3
#define MP_EMIT_WORD_DOUTU	4
#define MP_EMIT_WORD_HALT	5
/* DOUTU0's code base: the worker sits in code base 15's window. */
#define MP_EMIT_WORKER_CODE_BASE	15
/* The DOUTU that starts the worker (0x07000185). */
#define MP_EMIT_DOUTU_INSN_VAL	0x07000185

static_assert(MP_EMIT_PDS_OFF + 4 * MP_EMIT_PDS_WORDS <= PDS_BYTES);

static void fw_build_mp(struct pvrsgx_device *sdev, u32 event, s64 worker)
{
	const struct pvrsgx_core_edm_task *et = sdev->family->edm_task;
	unsigned int ndata = pvrsgx_pds_doutu_data(sdev);
	struct pvrsgx_pds p = pvrsgx_pds_prog(sdev, PVRSGX_FW_PDS0, ndata);
	struct pvrsgx_fw *f = &sdev->fw;
	u32 *emit;

	/* The data, the MOVS and the halt, before the emitted program. */
	WARN_ON(4 * (ndata + 2) > MP_EMIT_PDS_OFF);
	p.w[pvrsgx_pds_ds_word(PDS_D0(0), false)] =
		et->doutu[0] | (event / PDS_BYTES_PER_INSN << PDS_DOUTU_CODE_OFF_BIT);
	p.w[pvrsgx_pds_ds_word(PDS_D0(1), false)] = et->doutu[1];
	p.w[pvrsgx_pds_ds_word(PDS_D1(0), false)] = et->doutu[2];
	pvrsgx_pds_movs(&p, PDS_DOUTU, PDS_D0(0), PDS_D0(1), PDS_D1(0), PDS_D0(0));
	pvrsgx_pds_halt(&p);

	if (worker < 0)
		return;
	emit = (u32 *)((u8 *)f->cpu[PVRSGX_FW_PDS0] + MP_EMIT_PDS_OFF);
	/* DOUTU0: the worker in 8-byte instructions at b4, its code base at b0-3. */
	emit[MP_EMIT_WORD_DOUTU0] = (u32)worker / PDS_BYTES_PER_INSN << PDS_DOUTU_CODE_OFF_BIT |
				    MP_EMIT_WORKER_CODE_BASE;
	emit[MP_EMIT_WORD_DOUTU1] = 1;
	emit[MP_EMIT_WORD_ZERO0] = 0;
	emit[MP_EMIT_WORD_ZERO1] = 0;
	emit[MP_EMIT_WORD_DOUTU] = MP_EMIT_DOUTU_INSN_VAL;
	emit[MP_EMIT_WORD_HALT] = PDS_INSN_HALT;
	f->emit_pds = f->addr[PVRSGX_FW_PDS0] + MP_EMIT_PDS_OFF;
}

static void show_km(struct seq_file *m, const struct pvrsgx_kmem *km, const char *name)
{
	if (km && km->size && !km->mmu)
		seq_printf(m, "  0x%08x-0x%08x %s\n", km->dev_addr, km->dev_addr + km->size - 1,
			   name);
}

/* For debugfs fwmap: the firmware's own arenas and buffers, and the probe pages. */
void pvrsgx_fw_show_map(struct seq_file *m, struct pvrsgx_device *sdev)
{
	static const char *const names[PVRSGX_FW_NBUF] = {
		[PVRSGX_FW_CCB] = "kernel CCB", [PVRSGX_FW_CCBCTL] = "kernel CCB control",
		[PVRSGX_FW_KICKER] = "kicker word", [PVRSGX_FW_TA3DCTL] = "control block",
		[PVRSGX_FW_HOSTCTL] = "host control", [PVRSGX_FW_MISC] = "misc info",
		[PVRSGX_FW_UKERNEL] = "microkernel image", [PVRSGX_FW_PDS0] = "PDS program 0",
		[PVRSGX_FW_PDS1] = "PDS program 1", [PVRSGX_FW_PDS2] = "PDS program 2",
		[PVRSGX_FW_PDS3] = "PDS program 3", [PVRSGX_FW_PDS4] = "PDS program 4",
	};
	const struct pvrsgx_fw *f = &sdev->fw;

	show_km(m, &f->data, "data arena");
	show_km(m, &f->code, "code arena");
	for (int b = 0; b < PVRSGX_FW_NBUF; b++) {
		u32 size = b == PVRSGX_FW_UKERNEL ? f->image_size :
			   sdev->family->edm_task && b == PVRSGX_FW_PDS0 ? MP_EMIT_PDS_OFF :
			   layout[b].size;

		/* An MP core builds program 0 only; the emitted program is in 1's room. */
		if (sdev->family->edm_task && b > PVRSGX_FW_PDS0)
			continue;
		if (f->cpu[b] && size)
			seq_printf(m, "    0x%08x-0x%08x %s\n", f->addr[b], f->addr[b] + size - 1,
				   names[b]);
	}
	if (f->emit_pds)
		seq_printf(m, "    0x%08x-0x%08x emitted PDS program\n", f->emit_pds,
			   f->emit_pds + 4 * MP_EMIT_PDS_WORDS - 1);
	show_km(m, &f->pdtable, "directory table");
	show_km(m, &f->probe_kpage, "probe_kpage");
	for (int k = 0; k < ARRAY_SIZE(sdev->probe_list); k++)
		if (sdev->probe_list[k])
			seq_printf(m, "  0x%08x-0x%08x probe_list_page (%s directory)\n",
				   sdev->probe_list[k]->dev_addr,
				   sdev->probe_list[k]->dev_addr + sdev->probe_list[k]->size - 1,
				   k >= PVRSGX_PROBE_LIST_ADDRS ? "firmware" : "idle");
}

/*
 * The open microkernel's entry programs and patches, from its file header.
 * A PDS program it doesn't list enters where program 0 does: its event entry
 * dispatches every event itself.
 */
static int fw_build_open(struct pvrsgx_device *sdev)
{
	static const enum pvrsgx_fw_buf value_buf[] = {
		[UKFW_TA3DCTL] = PVRSGX_FW_TA3DCTL,
		[UKFW_HOSTCTL] = PVRSGX_FW_HOSTCTL,
		[UKFW_CCBCTL] = PVRSGX_FW_CCBCTL,
		[UKFW_CCB] = PVRSGX_FW_CCB,
		[UKFW_MISC] = PVRSGX_FW_MISC,
	};
	struct pvrsgx_fw *f = &sdev->fw;
	u32 entry[5];
	s64 worker = -1;
	int err = 0;

	/* The header check guarantees program 0 is listed. */
	for (u32 i = 0; i < f->n_entries; i++)
		if (!f->entries[i][0])
			memset32(entry, f->entries[i][1], ARRAY_SIZE(entry));
	for (u32 i = 0; i < f->n_entries; i++) {
		if (f->entries[i][0] == UKFW_PROG_WORKER)
			worker = f->entries[i][1];
		else
			entry[f->entries[i][0]] = f->entries[i][1];
	}
	f->emit_pds = 0;
	/* The SGX544's event program, on one core or more. */
	if (!sdev->family->edm_task && worker >= 0) {
		drm_err(&sdev->base, "%s: a worker entry on a core that doesn't emit\n", f->name);
		return -EINVAL;
	}
	if (sdev->family->edm_task) {
		fw_build_mp(sdev, entry[0], worker);
	} else {
		for (u32 p = 0; p < ARRAY_SIZE(entry); p++)
			pvrsgx_pds_entry(sdev, PVRSGX_FW_PDS0 + p, entry[p]);
	}

	for (u32 i = 0; i < f->n_patches && !err; i++) {
		u32 v = f->patches[i][1];

		if (v == UKFW_PDTABLE && !f->pdtable.pages) {
			drm_err(&sdev->base, "%s: a PD table patch on a multi-context core\n",
				f->name);
			return -EINVAL;
		}
		if (v == UKFW_EMITPDS && !f->emit_pds) {
			drm_err(&sdev->base, "%s: an emitted-program patch with no worker entry\n",
				f->name);
			return -EINVAL;
		}
		err = fw_limm(sdev, f->patches[i][0],
			      v == UKFW_PDTABLE ? f->pdtable.dev_addr :
			      v == UKFW_EMITPDS ?
			      (f->emit_pds >> UKFW_EMITPDS_UNIT_SHIFT) : f->addr[value_buf[v]]);
	}
	if (err)
		return err;
	return 0;
}

/* Upload and patch the microkernel and assemble its entry programs. */
static int fw_build(struct pvrsgx_device *sdev, const u8 *image)
{
	struct pvrsgx_fw *f = &sdev->fw;

	memcpy(f->cpu[PVRSGX_FW_UKERNEL], image, f->image_size);

	return fw_build_open(sdev);
}

/* Copy n pairs at off of the file, or NULL if they run past its end. */
static u32 (*ukfw_table(const u8 *data, size_t size, u32 off, u32 n))[2]
{
	const struct ukfw_pair *src = (const void *)(data + off);
	u32 (*t)[2];

	if (!n || n > 64 || off > size || n * sizeof(*src) > size - off || !IS_ALIGNED(off, 4))
		return NULL;
	t = kmalloc_array(n, sizeof(*t), GFP_KERNEL);
	if (!t)
		return NULL;
	for (u32 i = 0; i < n; i++) {
		t[i][0] = le32_to_cpu(src[i].a);
		t[i][1] = le32_to_cpu(src[i].b);
	}
	return t;
}

/*
 * The microkernel file: check the header and take
 * its image and tables into f. -ENOENT if data is not one; on -EINVAL, *why
 * says what is wrong. f's tables and image are the caller's to free either way.
 */
static int ukfw_parse(const u8 *data, size_t size, struct pvrsgx_fw *f, const char **why)
{
	const struct ukfw_header *h = (const void *)data;
	u32 hsize, isize, iface, format;
	bool entry0 = false;

	if (size < UKFW_HEADER_MIN || le32_to_cpu(h->magic[0]) != UKFW_MAGIC0 ||
	    le32_to_cpu(h->magic[1]) != UKFW_MAGIC1)
		return -ENOENT;
	format = le32_to_cpu(h->format);
	*why = "file format not supported";
	if (format && format >> 16 != UKFW_FORMAT_MAJOR)
		return -EINVAL;
	*why = "instruction set not supported";
	if (le32_to_cpu(h->isa) > UKFW_ISA_USSE2)
		return -EINVAL;
	hsize = le32_to_cpu(h->header_size);
	isize = le32_to_cpu(h->image_size);
	iface = le32_to_cpu(h->interface);
	f->features = le32_to_cpu(h->features);
	*why = "bad sizes";
	if (hsize < UKFW_HEADER_MIN || !IS_ALIGNED(hsize, 8) || hsize > size ||
	    !isize || !IS_ALIGNED(isize, 8) || isize > size - hsize || isize > UKFW_MAX_IMAGE)
		return -EINVAL;
	*why = "interface or features not supported";
	if (FIELD_GET(UKFW_IFACE_MAJOR_MASK, iface) != UKFW_IF_MAJOR ||
	    (f->features & ~(UKFW_FEATURES | UKFW_FEATURES_PRIVATE)))
		return -EINVAL;
	*why = "image CRC mismatch";
	if (crc32_le(~0, data + hsize, isize) != ~le32_to_cpu(h->image_crc32))
		return -EINVAL;

	*why = "bad entry or patch table";
	f->n_entries = le32_to_cpu(h->n_entries);
	f->n_patches = le32_to_cpu(h->n_patches);
	f->entries = ukfw_table(data, size, le32_to_cpu(h->entries_off), f->n_entries);
	if (f->n_patches)
		f->patches = ukfw_table(data, size, le32_to_cpu(h->patches_off), f->n_patches);
	if (!f->entries || (f->n_patches && !f->patches))
		return -EINVAL;
	for (u32 i = 0; i < f->n_entries; i++) {
		if (f->entries[i][0] > UKFW_PROG_WORKER || f->entries[i][1] >= isize ||
		    !IS_ALIGNED(f->entries[i][1], 8))
			return -EINVAL;
		entry0 |= !f->entries[i][0];
	}
	for (u32 i = 0; i < f->n_patches; i++) {
		if (f->patches[i][0] > isize - 8 || !IS_ALIGNED(f->patches[i][0], 8) ||
		    f->patches[i][1] < UKFW_TA3DCTL || f->patches[i][1] > UKFW_EMITPDS)
			return -EINVAL;
	}
	if (!entry0)
		return -EINVAL;

	f->image_size = isize;
	f->image = kmemdup(data + hsize, isize, GFP_KERNEL);
	return f->image ? 0 : -ENOMEM;
}

static int ukfw_load(struct pvrsgx_device *sdev, const struct firmware *fw)
{
	const struct ukfw_header *h = (const void *)fw->data;
	struct pvrsgx_fw *f = &sdev->fw;
	const char *why = "";
	u32 iface;
	int err;

	err = ukfw_parse(fw->data, fw->size, f, &why);
	if (err == -EINVAL)
		drm_err(&sdev->base, "%s: %s\n", f->name, why);
	if (err)
		return err;
	if (!ukfw_isa_ok(sdev->family->isa, le32_to_cpu(h->isa))) {
		drm_err(&sdev->base, "%s: an image for USSE%u, this core runs USSE%u\n", f->name,
			le32_to_cpu(h->isa) ?: UKFW_ISA_USSE1, ukfw_isa_of[sdev->family->isa]);
		return -EINVAL;
	}
	/*
	 * Secure mode keeps the firmware out of every client directory, which a
	 * single-context core can't do: there the image must not claim it.
	 */
	if (pvrsgx_core_single_context(sdev->family)) {
		if ((f->features & (PVRSGX_UKFW_SECURE | PVRSGX_UKFW_SINGLE_CONTEXT)) !=
		    PVRSGX_UKFW_SINGLE_CONTEXT) {
			drm_err(&sdev->base, "%s: not an image for a single-context core\n",
				f->name);
			return -EINVAL;
		}
	} else if (f->features & PVRSGX_UKFW_SINGLE_CONTEXT) {
		drm_err(&sdev->base, "%s: an image for a single-context core\n", f->name);
		return -EINVAL;
	} else if (!(f->features & PVRSGX_UKFW_SECURE)) {
		drm_err(&sdev->base, "%s: not a secure-mode image; clients would reach the firmware\n",
			f->name);
		return -EINVAL;
	}
	iface = le32_to_cpu(h->interface);
	if (h->core_rev && le32_to_cpu(h->core_rev) != sdev->core_rev)
		drm_warn(&sdev->base, "%s: validated on core revision 0x%x, this is 0x%x\n",
			 f->name, le32_to_cpu(h->core_rev), sdev->core_rev);
	drm_info(&sdev->base, "%s: open microkernel %.32s, interface %u.%u, features 0x%x\n",
		 f->name, h->build_id, (u32)FIELD_GET(UKFW_IFACE_MAJOR_MASK, iface),
		 (u32)FIELD_GET(UKFW_IFACE_MINOR_MASK, iface), f->features);
	return 0;
}

/*
 * Single-context cores: the microkernel loads list 0 from this table, by the
 * slot a HW context names, so no directory address it loads is GPU-writable.
 * Read-only on the GPU, between the code arena and the kernel code objects.
 * Every slot no VM holds names the firmware's directory.
 */
#define PDTABLE_OFFSET	0xf000
#define PDTABLE_SLOTS	(SGX_MMU_PAGE_SIZE / sizeof(u32))

/* The PD table sits past the code arena, inside the kernel code heap's first 64 KiB. */
static_assert(PDTABLE_OFFSET >= CODE_ARENA_SIZE);
static_assert(SZ_64K - SGX_MMU_PAGE_SIZE >= PDTABLE_OFFSET);

static int pdtable_init(struct pvrsgx_device *sdev)
{
	struct pvrsgx_fw *f = &sdev->fw;
	int err;

	if (!pvrsgx_core_single_context(sdev->family))
		return 0;
	err = pvrsgx_kmem_alloc(sdev, &f->pdtable,
				pvrsgx_heaps(sdev)->kernel_code.base + PDTABLE_OFFSET,
				SGX_MMU_PAGE_SIZE, SGX_MMU_PTE_READONLY, 0);
	if (err)
		return err;
	memset32(f->pdtable.cpu, pvrsgx_mmu_pd_addr(sdev->kernel_mmu), PDTABLE_SLOTS);
	return 0;
}

/* A slot naming directory pd, for a new VM; its HW contexts carry the slot. */
int pvrsgx_fw_pd_slot_get(struct pvrsgx_device *sdev, u32 pd)
{
	int slot = ida_alloc_range(&sdev->fw.pd_slots, 1, PDTABLE_SLOTS - 1, GFP_KERNEL);

	if (slot < 0)
		return slot;
	WRITE_ONCE(((u32 *)sdev->fw.pdtable.cpu)[slot], pd);
	/* In memory before any command names the slot. */
	wmb();
	/* And not a stale line in the GPU's data cache, should the table be read through it. */
	mutex_lock(&sdev->ccb_lock);
	sdev->fw.cache_control |= PVRSGX_CC_INVAL_DATA;
	mutex_unlock(&sdev->ccb_lock);
	return slot;
}

/* The VM is gone: its slot names the firmware's directory again. */
void pvrsgx_fw_pd_slot_put(struct pvrsgx_device *sdev, int slot)
{
	WRITE_ONCE(((u32 *)sdev->fw.pdtable.cpu)[slot], pvrsgx_mmu_pd_addr(sdev->kernel_mmu));
	/* The slot names the firmware's directory before another VM can take it. */
	wmb();
	ida_free(&sdev->fw.pd_slots, slot);
}

/*
 * Bring-up probe (SGX530, default off): map one page at this firmware-heap
 * address, word i holding PROBE_KPAGE_WORD(i), an address in the unmapped hole
 * below the kernel code heap; the hang dump prints the words that changed. A
 * read of the page then shows up as a fault at the word's value.
 */
static unsigned int probe_kpage;
module_param(probe_kpage, uint, 0444);
MODULE_PARM_DESC(probe_kpage, "Bring-up (SGX530): firmware-heap address to map a patterned page at (default 0, off)");
/* With bit 0 of probe_kpage set: every word of the page is this value instead. */
static unsigned int probe_kpage_fill;
module_param(probe_kpage_fill, uint, 0444);
MODULE_PARM_DESC(probe_kpage_fill, "Bring-up (SGX530): with probe_kpage bit 0 set, the value of every word of its page (default 0)");

static int probe_kpage_init(struct pvrsgx_device *sdev)
{
	struct pvrsgx_kmem *km = &sdev->fw.probe_kpage;
	int err;

	if (!probe_530(sdev, probe_kpage))
		return 0;
	err = pvrsgx_kmem_alloc(sdev, km, probe_kpage & ~(SGX_MMU_PAGE_SIZE - 1),
				SGX_MMU_PAGE_SIZE, 0, 0);
	if (err)
		return err;
	for (u32 i = 0; i < SGX_MMU_PAGE_SIZE / 4; i++)
		((u32 *)km->cpu)[i] = probe_kpage & 1 ? probe_kpage_fill : PROBE_KPAGE_WORD(i);
	sdev->fw.probe_kpage_fill = probe_kpage & 1;
	sdev->fw.probe_kpage_val = probe_kpage_fill;
	drm_warn(&sdev->base, "probe: page at 0x%08x, %s 0x%08x\n", km->dev_addr,
		 probe_kpage & 1 ? "every word" : "word 0", ((u32 *)km->cpu)[0]);
	return 0;
}

/* The arenas and the built image, once the file is loaded. */
static int fw_arenas(struct pvrsgx_device *sdev)
{
	const struct pvrsgx_heap_layout *h = pvrsgx_heaps(sdev);
	struct pvrsgx_fw *f = &sdev->fw;
	u32 pds_base;
	int err;

	f->interface = DRM_POWERVR_SGX_FW_IF_V1;

	/*
	 * The PTE flags: data read-write and EDM-protected where the core allows
	 * it, code read-only.
	 */
	err = pvrsgx_kmem_alloc(sdev, &f->data, h->kernel_data.base, DATA_ARENA_SIZE,
				SGX_MMU_PTE_CACHECONSISTENT |
				(pvrsgx_data_edmprotect(sdev->family) ?
				 SGX_MMU_PTE_EDMPROTECT : 0), 0);
	if (err)
		return err;
	err = pvrsgx_kmem_alloc(sdev, &f->code, h->kernel_code.base, CODE_ARENA_SIZE,
				SGX_MMU_PTE_READONLY, 0);
	if (err)
		return err;
	err = pdtable_init(sdev);
	err = err ?: probe_kpage_init(sdev);
	if (err)
		return err;

	pds_base = ALIGN(f->image_size, UKFW_ALIGN_BYTES);
	for (int b = 0; b < PVRSGX_FW_NBUF; b++) {
		struct pvrsgx_kmem *km = layout[b].code ? &f->code : &f->data;
		u32 off = layout[b].offset;

		if (b >= PVRSGX_FW_PDS0 && b <= PVRSGX_FW_PDS4)
			off += pds_base;
		f->addr[b] = km->dev_addr + off;
		f->cpu[b] = (u8 *)km->cpu + off;
	}
	return fw_build(sdev, f->image);
}

/*
 * Bring-up (SGX544): another microkernel image, so that a test never overwrites the
 * default's file. The path request_firmware() takes, below /lib/firmware.
 */
static char *pvrsgx_sgx544_fw_name;
module_param_named(sgx544_fw_name, pvrsgx_sgx544_fw_name, charp, 0444);
MODULE_PARM_DESC(sgx544_fw_name, "Bring-up (SGX544): load this microkernel image in place of the default (default: none)");

/* The file under its name, else under its deprecated one; sgx544_fw_name's alone if given. */
static int fw_request(struct pvrsgx_device *sdev, const struct firmware **fw)
{
	const struct pvrsgx_core_info *c = sdev->core;
	int err;

	if (sdev->family->core == PVRSGX_CORE_SGX544 && pvrsgx_sgx544_fw_name &&
	    *pvrsgx_sgx544_fw_name) {
		sdev->fw.name = pvrsgx_sgx544_fw_name;
		return request_firmware(fw, pvrsgx_sgx544_fw_name, sdev->base.dev);
	}
	sdev->fw.name = c->fw_name;
	err = firmware_request_nowarn(fw, c->fw_name, sdev->base.dev);
	if (!err || !c->fw_legacy)
		return err;
	err = firmware_request_nowarn(fw, c->fw_legacy, sdev->base.dev);
	if (err)
		return err;
	sdev->fw.name = c->fw_legacy;
	drm_warn(&sdev->base, "%s: deprecated name, install the file as %s\n",
		 c->fw_legacy, c->fw_name);
	return 0;
}

int pvrsgx_fw_init(struct pvrsgx_device *sdev)
{
	struct pvrsgx_fw *f = &sdev->fw;
	const struct firmware *fw;
	int err;

	ida_init(&f->pd_slots);
	err = fw_request(sdev, &fw);
	if (err) {
		drm_err(&sdev->base, "no microkernel: %s (%d)\n", f->name, err);
		return err;
	}
	err = ukfw_load(sdev, fw);
	if (err == -ENOENT)
		drm_err(&sdev->base, "%s: not a microkernel file\n", f->name);
	release_firmware(fw);
	if (err)
		return err;
	return fw_arenas(sdev);
}

void pvrsgx_fw_fini(struct pvrsgx_device *sdev)
{
	kfree(sdev->fw.entries);
	kfree(sdev->fw.patches);
	sdev->fw.entries = NULL;
	sdev->fw.patches = NULL;
	kfree(sdev->fw.image);
	sdev->fw.image = NULL;
	pvrsgx_kmem_free(sdev, &sdev->fw.probe_kpage);
	pvrsgx_kmem_free(sdev, &sdev->fw.pdtable);
	pvrsgx_kmem_free(sdev, &sdev->fw.code);
	pvrsgx_kmem_free(sdev, &sdev->fw.data);
	ida_destroy(&sdev->fw.pd_slots);
}

/* USE_CODE_BASE's data master for the pixel windows and for the microkernel's. */
#define USE_CODE_BASE_DM_PIXEL		1
#define USE_CODE_BASE_DM_UKERNEL	3

static u32 use_code_base(struct pvrsgx_device *sdev, u32 n)
{
	return sdev->cr->use_code_base0 + 4 * n;
}

/* A code base's data master at b0-1 of its field; the register puts it higher. */
#define USE_CODE_BASE_DM_MASK		GENMASK(1, 0)

/* A code base's value: the address in the core's unit, and the data master. */
static u32 use_code_base_val(struct pvrsgx_device *sdev, u64 addr, u32 dm)
{
	const struct pvrsgx_core_regs *cr = sdev->cr;

	/* The address at b0, below the data master's field. */
	return (u32)(addr >> cr->use_code_base_addr_shift) |
	       (FIELD_PREP(USE_CODE_BASE_DM_MASK, dm) << cr->use_code_base_dm_shift);
}

/*
 * The event program's address as the event PDS base register takes it. A core
 * without EDM_VERTEX_PDSADDR_FULL_RANGE holds 26 bits there, the 64 MiB above
 * PDS_EXEC_BASE that PDS code may lie in: taken as an offset from that base,
 * which is an assumption.
 */
static u32 event_pds_addr(struct pvrsgx_device *sdev)
{
	u32 a = ALIGN_DOWN(sdev->fw.addr[PVRSGX_FW_PDS0], UKFW_ALIGN_BYTES);

	if (!(sdev->family->features & PVRSGX_FEATURE_EDM_VERTEX_PDSADDR_FULL_RANGE))
		a -= pvrsgx_heaps(sdev)->pds_pixel.base;
	return a;
}

/* Where the event PDS registers are a guess, the address must read back before any kick. */
static int check_event_pds(struct pvrsgx_device *sdev)
{
	u32 want = event_pds_addr(sdev), got;

	if (!sdev->family->event_pds_guessed)
		return 0;
	got = sgx_rd(sdev, pvrsgx_event_bank(sdev) + sdev->cr->event_pds_base);
	if (got != want) {
		drm_err(&sdev->base,
			"event PDS base 0x%04x reads 0x%08x, not 0x%08x; not starting the microkernel\n",
			sdev->cr->event_pds_base, got, want);
		return -EIO;
	}
	return 0;
}

/* Init script part 2: the core's script, then the bases. */
static int init_script_part2(struct pvrsgx_device *sdev)
{
	const struct pvrsgx_core_family *fam = sdev->family;
	const struct pvrsgx_heap_layout *h = pvrsgx_heaps(sdev);
	const struct pvrsgx_core_regs *cr = sdev->cr;
	const struct pvrsgx_core_edm_task *et = fam->edm_task;
	struct pvrsgx_fw *f = &sdev->fw;
	u32 ev = pvrsgx_event_bank(sdev);
	int err;

	for (u32 i = 0; i < fam->num_init_regs; i++) {
		u32 val = fam->init_regs[i].val;

		if (probe_a74 && fam->core == PVRSGX_CORE_SGX530 &&
		    fam->init_regs[i].reg == 0xa74) {
			drm_warn(&sdev->base, "probe: 0xa74 = 0x%08x\n", probe_a74);
			val = probe_a74;
		}
		sgx_wr(sdev, fam->init_regs[i].reg, val);
	}
	err = sgx544_cache_on(sdev);
	if (err)
		return err;
	/*
	 * The pipes on: EUR_CR_POWER = 0 in bank 0 and every core's bank, as in a
	 * stock transfer (docs/porting/cores/sgx544-a31.md, "Ours stuck against
	 * the stock, bank by bank"). And 0x0040 = 0xff in the same banks, which the
	 * stock holds there and ours 0 ("The working copy's registers against
	 * ours").
	 */
	if (fam->core == PVRSGX_CORE_SGX544) {
		sgx_wr(sdev, SGX544_CR_POWER, 0);
		sgx_wr(sdev, SGX544_CR_0040, SGX544_CR_0040_INIT);
		for (u32 c = 0; c < sdev->num_cores; c++) {
			sgx_wr_core(sdev, c, SGX544_CR_POWER, 0);
			sgx_wr_core(sdev, c, SGX544_CR_0040, SGX544_CR_0040_INIT);
		}
	}
	pvrsgx_probe_init_regs(sdev);
	/*
	 * Code bases 0-9 the pixel shader heap, 10-13 the vertex shader heap, 15
	 * ours. A client's PDS program can name any of them, so 14 is a second
	 * name for 0 rather than whatever it held.
	 */
	for (u32 i = 0; i < PVRSGX_USSE_PIXEL_BASES; i++)
		sgx_wr(sdev, use_code_base(sdev, PVRSGX_USSE_PIXEL_BASE_INDEX + i),
		       use_code_base_val(sdev, h->usse_pixel.base + (i << h->usse_window_log2),
					 USE_CODE_BASE_DM_PIXEL));
	sgx_wr(sdev, use_code_base(sdev, PVRSGX_USSE_SPARE_BASE_INDEX),
	       use_code_base_val(sdev, h->usse_pixel.base, USE_CODE_BASE_DM_PIXEL));
	for (u32 i = 0; i < PVRSGX_USSE_VERTEX_BASES; i++)
		sgx_wr(sdev, use_code_base(sdev, PVRSGX_USSE_VERTEX_BASE_INDEX + i),
		       use_code_base_val(sdev, h->usse_vertex.base + (i << h->usse_window_log2),
					 0));
	sgx_wr(sdev, use_code_base(sdev, PVRSGX_USSE_UKERNEL_BASE_INDEX),
	       use_code_base_val(sdev, h->kernel_code.base, USE_CODE_BASE_DM_UKERNEL));
	/* An MP part: core 0's own copy too, as the stage-4 task had it. */
	if (ev)
		sgx_wr(sdev, ev + use_code_base(sdev, PVRSGX_USSE_UKERNEL_BASE_INDEX),
		       use_code_base_val(sdev, h->kernel_code.base, USE_CODE_BASE_DM_UKERNEL));
	sgx_wr_opt(sdev, cr->pds_exec_base, h->pds_pixel.base);
	sgx_wr_opt(sdev, cr->cr_b30, SGX544_CR_0B30_INIT);	/* unnamed; its start value */
	sgx_wr(sdev, SGX_CR_EVENT_KICKER, f->addr[PVRSGX_FW_KICKER]);
	/*
	 * An MP part: the event program for every core through bank 0, which
	 * reaches each core's copy (the hardware's init does so; core 1's is
	 * otherwise 0), then core 0's own below.
	 */
	if (ev && et) {
		sgx_wr(sdev, cr->event_pds_base, event_pds_addr(sdev));
		sgx_wr(sdev, cr->event_pds_data0, et->event_pds_data0);
		sgx_wr(sdev, cr->event_pds_data1, et->event_pds_data1);
	}
	sgx_wr(sdev, ev + cr->event_pds_base, event_pds_addr(sdev));
	if (pvrsgx_core_edm_launch(fam)) {
		/* §9 event-control words for the EDM launch (edm-path.md §2). */
		sgx_wr(sdev, cr->event_pds_data0,
		       probe_530(sdev,
				 probe_edm_data) ? probe_edm_data : fam->event_pds_data[0]);
		sgx_wr(sdev, cr->event_pds_data1,
		       probe_530(sdev,
				 probe_edm_info) ? probe_edm_info : fam->event_pds_data[1]);
	} else if (et) {
		/* The SGX544's, in core 0's bank: the values the stage-4 task ran with. */
		sgx_wr(sdev, ev + cr->event_pds_data0, et->event_pds_data0);
		sgx_wr(sdev, ev + cr->event_pds_data1, et->event_pds_data1);
	} else {
		sgx_wr(sdev, cr->event_pds_data0, 1);
		sgx_wr(sdev, cr->event_pds_data1, 6);
	}
	/* Before the events are enabled, so a wrong guess starts nothing. */
	err = check_event_pds(sdev);
	if (err)
		return err;
	sgx_wr(sdev, ev + cr->event_pds_enable,
	       et ? et->event_pds_enable :
	       probe_530(sdev, probe_a58) ? probe_a58 : cr->event_pds_enable_all);
	if (fam->core == PVRSGX_CORE_SGX544 && fam->mp)
		sgx_wr(sdev, SGX544_CR_MASTER_EVENT_PDS_ENABLE,
		       pvrsgx_fw_master_events(sdev->fw.features));
	return 0;
}

u32 pvrsgx_fw_master_events(u32 features)
{
	u32 v = SGX544_CR_MASTER_EVENT_PDS_ENABLE_RAW;

	if (features & PVRSGX_UKFW_HOST_TA_EVENTS)
		v &= ~SGX544_CR_MASTER_EVENT_PDS_ENABLE_TA_MASK;
	if (features & PVRSGX_UKFW_HOST_EVENTS)
		v &= ~SGX544_CR_MASTER_EVENT_PDS_ENABLE_HOST_MASK;
	return v;
}

static void deinit_script(struct pvrsgx_device *sdev)
{
	const struct pvrsgx_core_regs *cr = sdev->cr;
	u32 ev = pvrsgx_event_bank(sdev);

	/* An MP part: the master's enable, core 0's event program and code base 15 copy first. */
	if (sdev->family->core == PVRSGX_CORE_SGX544 && sdev->family->mp)
		sgx_wr(sdev, SGX544_CR_MASTER_EVENT_PDS_ENABLE, 0);
	if (ev) {
		sgx_wr(sdev, ev + cr->event_pds_enable, 0);
		sgx_wr(sdev, ev + cr->event_pds_base, 0);
		sgx_wr(sdev, ev + cr->event_pds_data0, 0);
		sgx_wr(sdev, ev + cr->event_pds_data1, 0);
		sgx_wr(sdev, ev + use_code_base(sdev, PVRSGX_USSE_UKERNEL_BASE_INDEX), 0);
	}
	sgx_wr(sdev, cr->event_pds_enable, 0);
	sgx_wr(sdev, cr->event_pds_base, 0);
	sgx_wr(sdev, cr->event_pds_data0, 0);
	sgx_wr(sdev, cr->event_pds_data1, 0);
	sgx_wr(sdev, use_code_base(sdev, PVRSGX_USSE_UKERNEL_BASE_INDEX), 0);
	sgx_wr(sdev, SGX_CR_EVENT_HOST_ENABLE, 0);
	sgx_wr(sdev, SGX_CR_EVENT_HOST_ENABLE2, 0);
	sgx_wr(sdev, SGX_CR_CLKGATECTL, 0);
	sgx_wr_opt(sdev, cr->clkgatectl2, 0);
}

/*
 * Every unit and the BIF into reset, the units first. The BIF then takes back
 * the reads they had in flight before it goes into reset too: a BIF reset with
 * reads outstanding can leave the next start's first fetch faulting.
 */
static void reset_drained(struct pvrsgx_device *sdev)
{
	const struct pvrsgx_core_regs *cr = sdev->cr;
	const u32 m = cr->bif_mem_req_stat_reads ?: SGX_CR_BIF_MEM_REQ_STAT_READS;
	u32 reads = 0, left = 0;

	sgx_wr(sdev, SGX_CR_SOFT_RESET, cr->soft_reset_cores);
	sgx_rd(sdev, SGX_CR_SOFT_RESET);
	if (cr->bif_mem_req_stat) {
		reads = sgx_rd(sdev, cr->bif_mem_req_stat) & m;
		if (reads && read_poll_timeout(sgx_rd, left, !(left & m), 20, 10000, false,
					       sdev, cr->bif_mem_req_stat))
			drm_warn(&sdev->base, "BIF reset with %u reads in flight\n", left & m);
		left &= m;
	}
	drm_dbg_driver(&sdev->base, "reset: %u reads in flight, %u at the BIF reset\n",
		       reads, left);
	sgx_wr(sdev, SGX_CR_SOFT_RESET, cr->soft_reset_bif | cr->soft_reset_cores);
	sgx_rd(sdev, SGX_CR_SOFT_RESET);
}

/* The data cache invalidate before a kick: a look every 1 us, for 1 ms at most. */
#define KICK_DC_INVAL_POLL_US		1
#define KICK_DC_INVAL_TIMEOUT_US	1000

/*
 * Before a kick, on a core that reads the kicker word through its data cache
 * (PVRSGX_QUIRK_KICKER_DC_INVAL): invalidate it. What the kick announces may
 * already be in the GPU's hands, so the caller kicks either way; a kick not
 * taken is left to the job's timeout.
 */
void pvrsgx_fw_kick_inval(struct pvrsgx_device *sdev)
{
	u32 st;

	if (!(sdev->family->quirks & PVRSGX_QUIRK_KICKER_DC_INVAL))
		return;
	sgx_wr(sdev, SGX535_CR_0804, SGX535_CR_0804_INIT | SGX535_CR_0804_DC_INVAL);
	if (read_poll_timeout_atomic(sgx_rd, st, st & SGX535_CR_EVENT_STATUS_DC_INVAL_DONE,
				     KICK_DC_INVAL_POLL_US, KICK_DC_INVAL_TIMEOUT_US, false,
				     sdev, SGX_CR_EVENT_STATUS))
		drm_err_ratelimited(&sdev->base, "kick: data cache invalidate not done\n");
	sgx_wr(sdev, SGX_CR_EVENT_HOST_CLEAR, SGX535_CR_EVENT_STATUS_DC_INVAL_DONE);
}

/*
 * The clocks at start: the DPM's on, every other unit's gated automatically;
 * or every unit's on (PVRSGX_QUIRK_CLOCKS_ON).
 */
static u32 clkgatectl_start(struct pvrsgx_device *sdev)
{
	const struct pvrsgx_core_regs *cr = sdev->cr;

	if (sdev->family->quirks & PVRSGX_QUIRK_CLOCKS_ON)
		return SGX_CLKG_ALL(cr->clkgatectl_units, SGX_CLKG_ON);
	return (SGX_CLKG_ALL(cr->clkgatectl_units, SGX_CLKG_AUTO) & ~cr->clkgatectl_dpm) |
	       field_prep(cr->clkgatectl_dpm, SGX_CLKG_ON);
}

/*
 * Start: clocks, init script part 1, reset, part 2, then the first event kick,
 * and the microkernel's init entry sets INIT_COMPLETE.
 */
int pvrsgx_fw_start(struct pvrsgx_device *sdev)
{
	const struct pvrsgx_core_regs *cr = sdev->cr;
	u32 *hc = fw_words(sdev, PVRSGX_FW_HOSTCTL);
	bool first = !sdev->fw_started, was_powered = READ_ONCE(sdev->powered);
	int err;

	WRITE_ONCE(sdev->powered, true);

	/*
	 * A restart starts from a fresh image and empty arenas: the microkernel
	 * changes both as it runs, and a module reload (which recovers) is
	 * exactly this.
	 */
	if (!first) {
		sdev->fw_gen++;
		/*
		 * After a hang the clocks are on and the cores may be busy. After a
		 * clean stop (runtime suspend) they are gated and quiet already, and
		 * a register read there can hang the SoC.
		 */
		if (was_powered) {
			/* What an unload and reload (which recovers) does in between. */
			deinit_script(sdev);
			reset_drained(sdev);
			/* Behind gma500 bus mastering is the display's too: leave it. */
			if (sdev->pdev)
				pci_clear_master(sdev->pdev);
			fsleep(PVRSGX_FW_RESTART_BUS_MASTER_US);
			if (sdev->pdev)
				pci_set_master(sdev->pdev);
		}
		memset(sdev->fw.data.cpu, 0, sdev->fw.data.size);
		memset(sdev->fw.code.cpu, 0, sdev->fw.code.size);
		err = fw_build(sdev, sdev->fw.image);
		if (err)
			return err;
		/*
		 * Nothing the old run pointed at matters any more. Freeing can take
		 * locks a fence waiter holds, so the reap work does it, not a reset.
		 */
		WRITE_ONCE(sdev->restarts, sdev->restarts + 1);
		queue_work(sdev->free_wq, &sdev->reap_work);
	}
	memset(hc, 0, layout[PVRSGX_FW_HOSTCTL].size);
	/* The rate now, not at probe: it may have changed while the GPU was off. */
	pvrsgx_clock_read(sdev);
	hc[HOSTCTL_UK_TIMER_CLOCK] = uk_timer_clock(sdev);
	if (first)
		drm_info(&sdev->base, "microkernel timer word %u (core clock %u Hz / %u Hz)\n",
			 hc[HOSTCTL_UK_TIMER_CLOCK], pvrsgx_clock_hz(sdev), UKERNEL_TIMER_HZ);
	hc[HOSTCTL_FLAGS] = HOSTCTL_HOST_BGBLOCK;
	/* The power status starts clear at every start. */
	hc[HOSTCTL_POWER_STATUS] = 0;
	pvrsgx_ccb_reset(sdev);
	ta3dctl_fill(sdev);
	/* The first command invalidates the directory cache, keeping what a reap queued. */
	mutex_lock(&sdev->ccb_lock);
	sdev->fw.cache_control |= PVRSGX_CC_INVAL_BIF_PD;
	mutex_unlock(&sdev->ccb_lock);

	sgx_wr(sdev, SGX_CR_CLKGATECTL, probe_530(sdev, probe_clkgate) ? probe_clkgate :
	       clkgatectl_start(sdev));
	sgx_wr_opt(sdev, cr->clkgatectl2, SGX_CLKG_ALL(cr->clkgatectl2_units, SGX_CLKG_AUTO));
	sgx_wr(sdev, pvrsgx_event_bank(sdev) + cr->event_pds_enable, 0);
	sgx_wr(sdev, SGX_CR_EVENT_TIMER, 0);

	pvrsgx_reset(sdev, true);

	/* The count a reset leaves, or 1 where a kick with count 0 isn't taken. */
	*(u32 *)sdev->fw.cpu[PVRSGX_FW_KICKER] =
		sdev->family->quirks & PVRSGX_QUIRK_KICKER_INIT_ONE ? 1 : 0;
	err = init_script_part2(sdev);
	if (err)
		return err;

	hc[HOSTCTL_INIT_STATUS] = 0;
	/* The image and the host control block are in memory before the kick. */
	wmb();
	/* The init kick; a core with one kick register (BRN_22934) takes it there. */
	if (cr->event_kick2) {
		sgx_wr(sdev, pvrsgx_event_bank(sdev) + cr->event_kick2, cr->event_kick2_now);
	} else {
		pvrsgx_fw_kick_inval(sdev);
		sgx_wr(sdev, SGX_CR_EVENT_KICK, SGX_CR_EVENT_KICK_NOW);
	}

	if (pvrsgx_edm_init && pvrsgx_core_single_context(sdev->family)) {
		/*
		 * EDM real init (edm-path.md §2/§6): the init task runs under the §9
		 * launch, does its init, and ends. The one event entry dispatches on
		 * ui32InitStatus (0 = run init, non-zero = handlers); the microkernel
		 * normally sets it, but the host owns it here, so give the init task
		 * time to run, then the host writes INIT_COMPLETE and does NOT wait
		 * (the wait could never complete under the open model).
		 */
		msleep(PVRSGX_EDM_INIT_RUN_MS);
		if (sgx_rd(sdev, SGX_CR_BIF_INT_STAT) & cr->bif_int_stat_fault_req) {
			drm_err(&sdev->base,
				"microkernel did not start (EDM launch faulted: BIF int 0x%x fault 0x%x, event status 0x%x)\n",
				sgx_rd(sdev, SGX_CR_BIF_INT_STAT), sgx_rd(sdev, SGX_CR_BIF_FAULT),
				sgx_rd(sdev, SGX_CR_EVENT_STATUS));
			return -EIO;
		}
		WRITE_ONCE(hc[HOSTCTL_INIT_STATUS], HOSTCTL_INIT_COMPLETE);
		/* The flag is in memory before the next event dispatches on it. */
		wmb();
		drm_info(&sdev->base,
			 "EDM init: event status 0x%08x, BIF int 0x%x, timer 0x%08x\n",
			 sgx_rd(sdev, SGX_CR_EVENT_STATUS), sgx_rd(sdev, SGX_CR_BIF_INT_STAT),
			 sgx_rd(sdev, SGX_CR_EVENT_TIMER));
	} else {
		err = pvrsgx_poll(sdev, &hc[HOSTCTL_INIT_STATUS], HOSTCTL_INIT_COMPLETE,
				  HOSTCTL_INIT_COMPLETE, PVRSGX_INIT_TIMEOUT_US);
		if (err) {
			u32 fault = sgx_rd(sdev, SGX_CR_BIF_FAULT), pde = 0, pte = 0;

			/* The firmware's own mapping of the faulting page, if it faulted. */
			pvrsgx_mmu_lookup(sdev->kernel_mmu, fault & cr->bif_fault_addr, &pde, &pte);
			drm_err(&sdev->base,
				"microkernel did not start (init status 0x%x, event status 0x%x; BIF int 0x%x fault 0x%x req 0x%x; PDE 0x%x PTE 0x%x)\n",
				hc[HOSTCTL_INIT_STATUS], sgx_rd(sdev, SGX_CR_EVENT_STATUS),
				sgx_rd(sdev, SGX_CR_BIF_INT_STAT), fault,
				sgx_rd(sdev, SGX_CR_BIF_MEM_REQ_STAT), pde, pte);
			return err;
		}
	}
	WRITE_ONCE(sdev->uk_lockups, 0);
	WRITE_ONCE(sdev->fw_running, true);
	sdev->fw_started = true;
	if (first || sdev->reset_count != sdev->reset_logged) {
		drm_info(&sdev->base, "microkernel started%s\n", first ? "" : " again");
		sdev->reset_logged = sdev->reset_count;
	}
	return 0;
}

/*
 * Every unit and the BIF held in reset, without the microkernel: no GPU memory
 * access after this returns. For a hang, before the jobs' memory can go, and
 * when the device is lost.
 */
void pvrsgx_fw_halt(struct pvrsgx_device *sdev)
{
	reset_drained(sdev);
	if (sdev->pdev)
		pci_clear_master(sdev->pdev);
}

/* How many full starts a restart tries before the device is lost. */
#define RESTART_TRIES	3

/*
 * Start the microkernel again, after a hang or a runtime suspend. A start
 * that fails can be followed by one that works: halt and try again.
 */
int pvrsgx_fw_restart(struct pvrsgx_device *sdev)
{
	for (int i = 1;; i++) {
		int err = pvrsgx_fw_start(sdev);

		if (!err || i == RESTART_TRIES)
			return err;
		drm_warn(&sdev->base, "microkernel did not start (try %d of %d); trying again\n",
			 i, RESTART_TRIES);
		pvrsgx_fw_halt(sdev);
		/* The next start's reset clears the BIF's fault state. */
		WRITE_ONCE(sdev->faulted, false);
	}
}

/*
 * Around a change of the core clock's rate, with no job on the GPU and under
 * reset_lock: stop the microkernel's timer, its only other wake-up, and wait
 * until every unit has gated its clock. Unpause in either case.
 */
int pvrsgx_fw_pause(struct pvrsgx_device *sdev)
{
	const struct pvrsgx_core_regs *cr = sdev->cr;
	u32 status;
	int err;

	if (!sdev->fw_running || sdev->lost)
		return -EIO;
	sgx_wr(sdev, SGX_CR_EVENT_TIMER, 0);
	/* The DPM's clock too, which a start leaves on. */
	sgx_wr(sdev, SGX_CR_CLKGATECTL, SGX_CLKG_ALL(cr->clkgatectl_units, SGX_CLKG_AUTO));
	err = read_poll_timeout(sgx_rd, status, !status, PVRSGX_POWEROFF_CLOCKS_WAIT_US,
				PVRSGX_POWEROFF_CLOCKS_WAIT_US * PVRSGX_POWEROFF_CLOCKS_POLLS,
				false, sdev, cr->clkgatestatus);
	pvrsgx_irq_sync(sdev);
	return err;
}

/* The timer again, at the period the rate now gives. */
void pvrsgx_fw_unpause(struct pvrsgx_device *sdev)
{
	u32 *hc = fw_words(sdev, PVRSGX_FW_HOSTCTL);

	if (!sdev->fw_running || sdev->lost)
		return;
	pvrsgx_clock_read(sdev);
	WRITE_ONCE(hc[HOSTCTL_UK_TIMER_CLOCK], uk_timer_clock(sdev));
	sgx_wr(sdev, SGX_CR_CLKGATECTL, clkgatectl_start(sdev));
	sgx_wr(sdev, SGX_CR_EVENT_TIMER, SGX_CR_EVENT_TIMER_RUN_FLAG |
	       FIELD_PREP(SGX_CR_EVENT_TIMER_PERIOD_MASK, uk_timer_clock(sdev)));
}

/* Ask the microkernel to power off, then hold the cores in reset. */
void pvrsgx_fw_stop(struct pvrsgx_device *sdev)
{
	const struct pvrsgx_core_regs *cr = sdev->cr;
	u32 *hc = fw_words(sdev, PVRSGX_FW_HOSTCTL);
	u32 data[PVRSGX_KCMD_POWER_WORDS] = { 0, POWER_OFF };

	if (sdev->fw_running) {
		bool clocks_on = sdev->family->quirks & PVRSGX_QUIRK_CLOCKS_ON;

		if (clocks_on || (pvrsgx_edm_init && pvrsgx_core_single_context(sdev->family))) {
			/*
			 * EDM bring-up stop. The DDK power-off (KCMD_POWER + the
			 * POWER_STATUS poll) completes on the 530 — the microkernel is the
			 * EDM requestor, so k_power's store commits — but it then gates the
			 * clocks, and deinit_script's register writes on the gated OMAP3
			 * ti-sysc target-module bus-error (the same idle-SGX fault that
			 * blocks a cold probe), wedging the unload. So stop host-side with
			 * the clocks still up: drop power, drain the IRQ, run deinit_script,
			 * then soft-reset. (A clean power-off that re-enables the clocks
			 * before deinit_script can replace this once validated.)
			 * A core with its clocks forced on stops the same way: its
			 * power-off would gate them before deinit_script writes a
			 * USE register.
			 */
			if (clocks_on) {
				sgx_wr(sdev, SGX_CR_CLKGATECTL,
				       SGX_CLKG_ALL(cr->clkgatectl_units, SGX_CLKG_ON));
				sgx_rd(sdev, SGX_CR_CLKGATECTL);
			}
			WRITE_ONCE(sdev->powered, false);
			pvrsgx_irq_sync(sdev);
			deinit_script(sdev);
			WRITE_ONCE(sdev->fw_running, false);
			sgx_wr(sdev, SGX_CR_SOFT_RESET, cr->soft_reset_bif | cr->soft_reset_cores);
			sgx_rd(sdev, SGX_CR_SOFT_RESET);
			return;
		}
		if (pvrsgx_ccb_send(sdev, PVRSGX_KCMD_POWER, data, NULL) ||
		    pvrsgx_poll(sdev, &hc[HOSTCTL_POWER_STATUS], HOSTCTL_POWMAN_POWEROFF_COMPLETE,
				HOSTCTL_POWMAN_POWEROFF_COMPLETE, PVRSGX_INIT_TIMEOUT_US))
			drm_warn(&sdev->base, "microkernel did not power off\n");
		/* Wait for the clocks to gate; the DPM's stays on. */
		for (int i = 0; i < PVRSGX_POWEROFF_CLOCKS_POLLS; i++) {
			if (!(sgx_rd(sdev, cr->clkgatestatus) & ~cr->clkgatestatus_dpm))
				break;
			usleep_range(PVRSGX_POWEROFF_CLOCKS_WAIT_US,
				     2 * PVRSGX_POWEROFF_CLOCKS_WAIT_US);
		}
		WRITE_ONCE(sdev->powered, false);
		pvrsgx_irq_sync(sdev);
		deinit_script(sdev);
		WRITE_ONCE(sdev->fw_running, false);
		sgx_wr(sdev, SGX_CR_SOFT_RESET, cr->soft_reset_bif | cr->soft_reset_cores);
		sgx_rd(sdev, SGX_CR_SOFT_RESET);
	} else if (READ_ONCE(sdev->powered)) {
		/* A failed start: the clocks are on, the microkernel isn't. */
		WRITE_ONCE(sdev->powered, false);
		pvrsgx_irq_sync(sdev);
		deinit_script(sdev);
		sgx_wr(sdev, SGX_CR_SOFT_RESET, cr->soft_reset_bif | cr->soft_reset_cores);
		sgx_rd(sdev, SGX_CR_SOFT_RESET);
	}
}

#if IS_ENABLED(CONFIG_DRM_POWERVR_SGX_KUNIT_TEST)
#include "tests/pvrsgx_fw_test.c"
#include "tests/pvrsgx_equiv_test.c"
#endif
