/* SPDX-License-Identifier: GPL-2.0-only */
/* Copyright © 2026 Joseph Telaak */

#ifndef PVRSGX_CORE_H
#define PVRSGX_CORE_H

#include <linux/bits.h>
#include <linux/types.h>

struct pvrsgx_cmd_core;

/*
 * The core ids the driver tells apart, as the SGX numbers them (struct
 * pvrsgx_family::core, read from the core's ID register and from the device
 * tree's binding). The SGX545's revs (1014, 10131) are a different field.
 */
#define PVRSGX_CORE_SGX530	530	/* TI OMAP3630, single context */
#define PVRSGX_CORE_SGX531	531	/* MediaTek MT8377, single context */
#define PVRSGX_CORE_SGX535	535	/* Intel CE4100 */
#define PVRSGX_CORE_SGX544	544	/* Allwinner A31's SGX544MP2, two cores */
#define PVRSGX_CORE_SGX545	545	/* Intel CE5300, Cedarview, Clover Trail */

/*
 * Core features, as the SGX_FEATURE_* names of the GPL sgxfeaturedefs.h.
 * Only those the driver's design depends on are listed.
 */
/* One page directory per client: BIF directory lists beyond list 0. */
#define PVRSGX_FEATURE_MULTIPLE_MEM_CONTEXTS	BIT(0)
/* EUR_CR_EVENT_KICK1..3 next to EUR_CR_EVENT_KICK. */
#define PVRSGX_FEATURE_MULTI_EVENT_KICK		BIT(1)
/* The PDS data store interleaves DS0 and DS1 two words at a time. */
#define PVRSGX_FEATURE_PDS_DATA_INTERLEAVE_2DWORDS	BIT(2)
/*
 * The EDM reaches PDS code anywhere. Without it, the kernel code and PDS
 * vertex heaps lie within 64 MiB above the PDS pixel heap (PDS_EXEC_BASE):
 * the GPL sgxconfig.h refuses any other layout.
 */
#define PVRSGX_FEATURE_EDM_VERTEX_PDSADDR_FULL_RANGE	BIT(3)
/*
 * A DOUTU's word 0 holds the code offset in bytes at b4, not the offset / 8
 * (SGX530, hardware: docs/PDS.md "DOUTU word 0 on the SGX530").
 */
#define PVRSGX_FEATURE_DOUTU_OFFSET_BYTES	BIT(4)
/*
 * The 3D's pixel-event PDS address (0xa5c) is an offset from PDS_EXEC_BASE,
 * not a device address (SGX530: docs/porting/cores/sgx530.md, 3D-only).
 */
#define PVRSGX_FEATURE_PDS_EVENT_OFFSET		BIT(5)
/*
 * An import's cache maintenance goes through the DMA API on its attachment's
 * mapping, not through the exporter's CPU mapping (SGX530: a non-coherent ARM
 * SoC, where drm_clflush_virt_range() doesn't exist).
 */
#define PVRSGX_FEATURE_IMPORT_DMA_SYNC		BIT(6)

/* Errata the kernel works around (the GPL headers' FIX_HW_BRN_*). */
/* A BIF directory or table invalidate and a data invalidate never in one command. */
#define PVRSGX_QUIRK_BRN_28889			BIT(0)
/*
 * A kick whose kicker count is 0 (the count after a ring of 256, from the
 * count's start at reset) is never taken: the count skips 0.
 */
#define PVRSGX_QUIRK_KICKER_SKIP_ZERO		BIT(1)
/*
 * BRN_23944: a soft reset with a BIF page fault pending can hang the BIF, so
 * the BIF is paused and the fault cleared first.
 */
#define PVRSGX_QUIRK_BRN_23944			BIT(2)
/*
 * The core reads the kicker word through its data cache: the cache is
 * invalidated before each kick, or the core sees the count it read last and
 * doesn't take the kick (SGX535).
 */
#define PVRSGX_QUIRK_KICKER_DC_INVAL		BIT(3)
/*
 * Every unit's clock forced on, not gated automatically: automatic gating is
 * untried, and a USE register access while gated hung the core (SGX535).
 */
#define PVRSGX_QUIRK_CLOCKS_ON			BIT(4)
/* The init kick isn't taken with the kicker count a reset leaves, 0: it carries 1. */
#define PVRSGX_QUIRK_KICKER_INIT_ONE		BIT(5)

/* The USSE instruction set, for the shader validator's tables. */
enum pvrsgx_isa {
	PVRSGX_ISA_SGX545,
	/* SGX543, 544, 554: no table yet, so the validator refuses every word. */
	PVRSGX_ISA_USSE2,
};

/* A device-virtual range, [base, end). */
struct pvrsgx_va_range {
	u64 base;
	u64 end;
};

/*
 * struct pvrsgx_heap_layout - Where every heap sits
 *
 * Device-wide, the same in every VM. The kernel heaps (kernel code, kernel
 * data, sync) are whole 4 MiB directory entries.
 */
struct pvrsgx_heap_layout {
	struct pvrsgx_va_range params_3d;
	struct pvrsgx_va_range ta_data;
	struct pvrsgx_va_range sync;
	struct pvrsgx_va_range pds_pixel;
	struct pvrsgx_va_range kernel_code;
	struct pvrsgx_va_range pds_vertex;
	struct pvrsgx_va_range kernel_data;
	struct pvrsgx_va_range usse_pixel;
	struct pvrsgx_va_range usse_vertex;
	struct pvrsgx_va_range general;
	struct pvrsgx_va_range texture;
	/* The largest PB, in pages, the 3D parameters heap holds. */
	u32 pb_max_pages;
	/*
	 * Log2 of the bytes each USE code base window covers: how far a DOUTU's
	 * code offset reaches from its base, and what phas.i targets count from.
	 */
	u32 usse_window_log2;
};

/* Part flags (&struct pvrsgx_part). */
/*
 * Nothing on this part can power the graphics island back once it is gated:
 * ACPI's GFX0 _PS0 only writes GDDS, the island belongs to the P-Unit's APM
 * block and the driver has no APM hand-over yet. It then keeps the device
 * awake for as long as it is bound.
 */
#define PVRSGX_PART_ISLAND_ALWAYS_ON	BIT(0)
/*
 * The SGX has no interrupt line of its own: it is bit 18 of the display
 * engine's interrupt registers in the same BAR 0, and that block signals the
 * CPU by MSI (Interrupt Pin reads 0). gma500 does this on Cedarview; on Clover
 * Trail no display driver exists, so powervr_sgx owns that one bit.
 */
#define PVRSGX_PART_VDC_IRQ		BIT(1)

/**
 * struct pvrsgx_part - What a board adds to the core it has
 *
 * Several parts carry the same SGX545 and differ in where its window sits and
 * in who manages its power. The bus glue picks the entry, and the core number
 * from it: the PCI id table's driver_data is the index.
 */
struct pvrsgx_part {
	/** @name: The part, as "Intel Clover Trail", for the log. */
	const char *name;
	/** @core: Its core's number, as the family table names it (545). */
	unsigned int core;
	/** @regs_off: Offset of the SGX's window inside BAR 0. */
	u32 regs_off;
	/**
	 * @clock_hz: The SGX's clock on this part, for the microkernel's timer;
	 * 0 takes the core entry's. Parts with the same core revision differ
	 * here, so it can't live in the core table.
	 */
	u32 clock_hz;
	/** @flags: PVRSGX_PART_*. */
	u32 flags;
};

/* Registers whose values move while the GPU works (pvrsgx_core_regs.dpm_progress). */
#define PVRSGX_DPM_PROGRESS_REGS	4

/*
 * struct pvrsgx_core_regs - Registers that move or change between SGX5xx cores
 *
 * The other registers in pvrsgx_regs.h sit at the same offsets with the same
 * fields on SGX535, 540, 544 and 545 (the GPL sgx5xxdefs.h). A register
 * a core lacks is 0.
 */
struct pvrsgx_core_regs {
	u32 core_id;
	u32 core_revision;
	u32 clkgatectl_units;		/* every gating field of CLKGATECTL */
	u32 clkgatectl_dpm;		/* CLKGATECTL's DPM field */
	u32 clkgatectl2;
	u32 clkgatectl2_units;
	u32 clkgatestatus;
	u32 clkgatestatus_dpm;
	u32 clkgatectlovr;
	u32 pds_inv2;			/* SGX530 only (0 elsewhere) */
	u32 pds_inv3;
	u32 soft_reset_bif;
	u32 soft_reset_cores;		/* every unit's reset but the BIF's */
	u32 event_kick2;
	u32 event_kick2_now;
	bool host_kick2;		/* the CCB doorbell is event_kick2, not EVENT_KICK */
	u32 use_code_base0;
	u32 pds_exec_base;
	u32 pds_pc_base;		/* the PDS program counter, a debug read (0 if unnamed) */
	u32 bif_int_stat_fault_req;
	u32 bif_int_stat_fault_type;
	u32 bif_fault_addr;		/* BIF_FAULT's address field */
	u32 bif_bank_set;
	u32 bif_bank0;
	u32 bif_ctrl_inval;		/* the directory cache invalidate, if not BIF_CTRL's */
	u32 bif_ctrl_inval_all;
	u32 bif_mem_req_stat;		/* BIF_MEM_REQ_STAT, 0 if unknown */
	u32 bif_mem_req_stat_reads;	/* its reads field, 0 for the SGX545's */
	u32 use_code_base_dm_shift;	/* USE_CODE_BASE's data-master field */
	u32 use_code_base_addr_shift;	/* USE_CODE_BASE's address unit, log2 bytes */
	u32 cr_b30;			/* unnamed, 0x100 at start on the SGX545 */
	/* Not in the GPL header (pvrsgx_hw.h). */
	u32 event_pds_enable;
	u32 event_pds_enable_all;
	u32 event_pds_base;
	u32 event_pds_data0;
	u32 event_pds_data1;
	u32 edm_task_reg0;
	u32 edm_task_reg1;
	/* The DPM's page state, which moves while the GPU works (0: unknown). */
	u32 dpm_progress[PVRSGX_DPM_PROGRESS_REGS];
};

/* One write of a core's init script. */
struct pvrsgx_core_init_reg {
	u16 reg;
	u32 val;
};

/**
 * struct pvrsgx_core_mp - A multi-core part's register window
 *
 * The window is made of banks: bank 0 at offset 0, where the single-core
 * layout is and where some writes reach every core; the master's registers;
 * and one bank per core. Registers a core holds for itself (its directory
 * lists, BIF_BANK0) are written and read through the core's own bank.
 */
struct pvrsgx_core_mp {
	/** @window: Bytes of register window the bus glue maps. */
	u32 window;
	/** @bank_size: Bytes per bank. */
	u32 bank_size;
	/** @core0: Core 0's bank; core i's follows at i * @bank_size. */
	u32 core0;
	/** @max_cores: Core banks the window has room for. */
	u32 max_cores;
	/** @master_core_id: The master's core ID register. */
	u32 master_core_id;
	/** @master_core_id_cores: Its number-of-cores field. */
	u32 master_core_id_cores;
	/**
	 * @clocks_on: Master writes, in order, that switch the cores' clocks
	 * on; until they are done, reading bank 0 or a core bank hangs the bus.
	 */
	const struct pvrsgx_core_init_reg *clocks_on;
	/** @num_clocks_on: Entries in @clocks_on. */
	unsigned int num_clocks_on;
	/** @master_soft_reset: The master's soft reset, pulsed to reset every unit and core. */
	u32 master_soft_reset;
	/** @master_soft_reset_all: What the pulse sets in it. */
	u32 master_soft_reset_all;
	/** @master_bif_ctrl: The master's BIF control, cleared during the pulse. */
	u32 master_bif_ctrl;
	/** @slc_ctrl: The master's system-level cache control, 0 with no system cache. */
	u32 slc_ctrl;
	/**
	 * @slc_ctrl_init: What @slc_ctrl takes after the reset, with its
	 * invalidate requests enabled.
	 */
	u32 slc_ctrl_init;
	/** @slc_ctrl_bypass: The master's system-level cache bypass, 0 with no system cache. */
	u32 slc_ctrl_bypass;
	/**
	 * @slc_ctrl_bypass_init: What @slc_ctrl_bypass takes after the reset,
	 * caching what it can.
	 */
	u32 slc_ctrl_bypass_init;
};

/**
 * struct pvrsgx_core_edm_task - Bring-up: one EDM task started by the host
 *
 * The defaults of a bring-up core's debugfs "edm_task" (pvrsgx_edm_task.c):
 * an event PDS program that is one DOUTU, started with EVENT_KICK2 in core
 * 0's bank, and the registers that show whether the task ran. Its event PDS
 * values and DOUTU words are also what the microkernel's start uses on that
 * core (pvrsgx_fw.c, on the SGX544's start).
 */
struct pvrsgx_core_edm_task {
	/** @event_pds_data0: EVENT_PDS_DATA0. */
	u32 event_pds_data0;
	/** @event_pds_data1: EVENT_PDS_DATA1. */
	u32 event_pds_data1;
	/** @event_pds_enable: EVENT_PDS_ENABLE while the task is kicked. */
	u32 event_pds_enable;
	/** @doutu: The DOUTU's three words; word 0 without the code offset. */
	u32 doutu[3];
	/**
	 * @doutu_offset_bytes: Word 0 takes the code offset in bytes at b4,
	 * not in 8-byte instructions at b4. A guess where a core's field
	 * isn't known (the SGX544's: only offset 0 is confirmed).
	 */
	bool doutu_offset_bytes;
	/** @use_code_base_dm: The data master code base 15 names. */
	u32 use_code_base_dm;
	/**
	 * @edm_busy: Two registers whose XOR counts the EDM tasks in flight;
	 * either alone may be nonzero at idle.
	 */
	u32 edm_busy[2];
	/**
	 * @bif_req_names: Names of BIF_INT_STAT's fault requestor bits, where
	 * known, for the run's report.
	 */
	const char *bif_req_names[16];
};

/* BIF_FAULT's fields: the requestor's CID at b0-3, its SB at b4-8, the page above. */
#define PVRSGX_BIF_FAULT_CID_MASK		GENMASK(3, 0)
#define PVRSGX_BIF_FAULT_SB_MASK		GENMASK(8, 4)

/**
 * struct pvrsgx_core_family - What one SGX5xx core design has in common
 *
 * Every revision and part of the core shares these. The bus says which core
 * to expect, since even SGX_CR_CORE_ID moves between cores.
 */
struct pvrsgx_core_family {
	/** @name: The core, as "SGX545". */
	const char *name;
	/** @core: Its number, as the bus glue names it: 545 for SGX545. */
	unsigned int core;
	/** @core_id: Expected SGX_CR_CORE_ID. */
	u32 core_id;
	/** @regs: Where its registers and fields are. */
	const struct pvrsgx_core_regs *regs;
	/** @features: PVRSGX_FEATURE_*. */
	u32 features;
	/** @isa: Its USSE instruction set. */
	enum pvrsgx_isa isa;
	/** @num_dir_lists: BIF directory lists (SGX_FEATURE_BIF_NUM_DIRLISTS). */
	u32 num_dir_lists;
	/** @va_bits: Device-virtual address bits (SGX_FEATURE_ADDRESS_SPACE_SIZE). */
	u32 va_bits;
	/** @heaps: The device-virtual layout, within @va_bits. */
	const struct pvrsgx_heap_layout *heaps;
	/** @mp: The banks and master of a multi-core part, or NULL for one core. */
	const struct pvrsgx_core_mp *mp;
	/** @quirks: PVRSGX_QUIRK_*. */
	u32 quirks;
	/**
	 * @rtds_line: The line a dataset's microkernel structures are packed
	 * to, each slice on its own, or 0 for an object each (pvrsgx_render.c).
	 */
	u32 rtds_line;
	/**
	 * @job_timeout_ms: How long a job may run before the GPU is reset, or 0
	 * for the driver's default (pvrsgx_job.c).
	 */
	u32 job_timeout_ms;
	/**
	 * @event_pds_guessed: The event PDS registers are a guess, not yet
	 * confirmed on this core: refuse to kick if the program address
	 * doesn't read back.
	 */
	bool event_pds_guessed;
	/**
	 * @data_no_edmprotect: Map the kernel data arena without EDMPROTECT. A
	 * bring-up stopgap for the SGX530, whose microkernel task's stores to an
	 * EDMPROTECT page fault. It runs only with @unisolated, which already
	 * gives up client isolation on such a core.
	 */
	bool data_no_edmprotect;
	/**
	 * @unisolated: Client isolation is open on this core: client code is taken
	 * unvalidated, and a client can reach the firmware and the other clients'
	 * commands. A property of the core: a single-context core with it runs
	 * only with allow_unisolated, and a gated core only with its own module
	 * option (pvrsgx_core_enabled(), docs/CORES.md).
	 */
	bool unisolated;
	/**
	 * @edm_launch: The microkernel enters through the EDM launch event
	 * program and its event PDS data words (pvrsgx_pds.c, pvrsgx_fw.c),
	 * whatever edm_init says: what started the SGX535's microkernel.
	 */
	bool edm_launch;
	/**
	 * @event_pds_data: EVENT_PDS_DATA0 and 1 for the EDM launch
	 * (pvrsgx_core_edm_launch()). DATA0 is the event program's data rows.
	 */
	u32 event_pds_data[2];
	/** @tile_w_log2: log2 of a tile's width in pixels (tiles are 16 high). */
	u32 tile_w_log2;
	/** @screen_y_shift: Where the TA command's screen size word puts h - 1. */
	u32 screen_y_shift;
	/** @te_aa: The TA command's TE anti-aliasing word, single sampled. */
	u32 te_aa;
	/** @vdm_ctl: The TA command's VDM control word. */
	u32 vdm_ctl;
	/**
	 * @pixel_event_cfg: The 3D's 0xa64, next to the pixel-event program's
	 * address and rows: 1 on the SGX545, 0x4000 on the SGX544. On the SGX530
	 * its attribute size (b13-21) is 128, room for the end-of-tile task's
	 * DMA'd PBE words (docs/porting/cores/sgx530.md).
	 */
	u32 pixel_event_cfg;
	/**
	 * @xfer_dms_ctl: Transfer command word 101 (+0x194), which the
	 * microkernel ORs into DMS_CTRL's partition fields (b22-26). Its bits
	 * are not understood beyond the counts here: on the SGX530, 7 pixel
	 * partitions stall a transfer after a few tiles, and 3 vertex and
	 * 3 pixel do not. The SGX535 takes the SGX530's: the most tiles per job
	 * of the values tried on a CE4100 (docs/porting/cores/sgx535.md). The
	 * SGX544's field is b22-25, and a plain transfer's is b25 alone, which
	 * starts the pixel side's PDS fetch (sgx544-a31.md, "Cache units").
	 */
	u32 xfer_dms_ctl;
	/** @cmds: What its client commands are checked against (pvrsgx_cmd_defs.c). */
	const struct pvrsgx_cmd_core *cmds;
	/** @init_regs: Init script part 2's register writes, in order. */
	const struct pvrsgx_core_init_reg *init_regs;
	/** @num_init_regs: Entries in @init_regs. */
	unsigned int num_init_regs;
	/** @edm_task: Bring-up: debugfs edm_task's defaults, or NULL for none. */
	const struct pvrsgx_core_edm_task *edm_task;
};

/**
 * struct pvrsgx_core_info - One SGX5xx part this driver supports
 *
 * A new part of a known core is a new entry; a new core is a new
 * &struct pvrsgx_core_family as well. The microkernel host interface and the
 * client heaps are the same across the family.
 */
struct pvrsgx_core_info {
	/** @family: The core design. */
	const struct pvrsgx_core_family *family;
	/** @name: What the part is called in the log. */
	const char *name;
	/** @core_rev: Expected SGX_CR_CORE_REVISION. */
	u32 core_rev;
	/** @clock_hz: Core clock, for the microkernel's timer. */
	u32 clock_hz;
	/** @fw_name: The open microkernel under /lib/firmware, a .usse file. */
	const char *fw_name;
	/** @fw_legacy: The same file's deprecated name, tried second. */
	const char *fw_legacy;
	/**
	 * @cpu_latency_us: A CPU wake-up latency limit held while jobs are in
	 * flight (pvrsgx_job.c), or 0 for none.
	 */
	u32 cpu_latency_us;
};

/*
 * One memory context: the microkernel, TA, 3D and 2D all translate through
 * directory list 0, so the firmware heaps are in every VM's directory.
 */
static inline bool pvrsgx_core_single_context(const struct pvrsgx_core_family *f)
{
	return !(f->features & PVRSGX_FEATURE_MULTIPLE_MEM_CONTEXTS);
}

extern bool pvrsgx_edm_init;
extern bool pvrsgx_allow_unisolated;

/* Whether the microkernel enters through the EDM launch (pvrsgx_pds.c). */
static inline bool pvrsgx_core_edm_launch(const struct pvrsgx_core_family *f)
{
	return f->edm_launch || (pvrsgx_edm_init && pvrsgx_core_single_context(f));
}

/*
 * Whether the microkernel-written data is mapped EDM-protected: the firmware
 * data arena (pvrsgx_fw.c) and the KDATA kernel objects (pvrsgx_kobj.c: CCB
 * control, RT data, render details, the PB descriptor) must use the same rule.
 * A core that opts out (data_no_edmprotect) still protects it under edm_init,
 * where the §9 launch makes the microkernel the EDM requestor — EDMPROTECT then
 * admits its writes while keeping client tasks (single-context: every VM sees
 * the firmware heaps) out.
 */
static inline bool pvrsgx_data_edmprotect(const struct pvrsgx_core_family *f)
{
	return !f->data_no_edmprotect || pvrsgx_edm_init;
}

const struct pvrsgx_core_family *pvrsgx_core_family_get(unsigned int core);
bool pvrsgx_core_family_usable(const struct pvrsgx_core_family *f);
bool pvrsgx_core_enabled(unsigned int core, const char **param);
const struct pvrsgx_core_info *pvrsgx_core_lookup(const struct pvrsgx_core_family *family,
						  u32 core_id, u32 core_rev);

#endif /* PVRSGX_CORE_H */
