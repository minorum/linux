/* SPDX-License-Identifier: GPL-2.0-only */
/* Copyright © 2026 Joseph Telaak */

#ifndef PVRSGX_DEVICE_H
#define PVRSGX_DEVICE_H

#include <drm/drm_device.h>
#include <drm/drm_file.h>
#include <drm/drm_mm.h>
#include <drm/gpu_scheduler.h>

#include <linux/device.h>
#include <linux/idr.h>
#include <linux/io.h>
#include <linux/list.h>
#include <linux/mutex.h>
#include <linux/pm_qos.h>
#include <linux/spinlock.h>
#include <linux/types.h>
#include <linux/workqueue.h>
#include <linux/xarray.h>

#include "pvrsgx_cache.h"
#include "pvrsgx_core.h"
#include "pvrsgx_gputime.h"
#include "pvrsgx_hw.h"

/*
 * A bring-up probe parameter's value. With DRM_POWERVR_SGX_BRINGUP_PROBES
 * the probe is a module parameter, read once; without, it is a constant of
 * its default and the code it guards folds away.
 */
#if IS_ENABLED(CONFIG_DRM_POWERVR_SGX_BRINGUP_PROBES)
#define PVRSGX_PROBE(v)		READ_ONCE(v)
#else
#define PVRSGX_PROBE(v)		(v)
#endif

/* Device-wide ranges for kernel-owned objects. */
enum pvrsgx_krange {
	PVRSGX_KRANGE_KDATA,	/* firmware only */
	PVRSGX_KRANGE_KCODE,	/* firmware only */
	PVRSGX_KRANGE_SYNC,	/* firmware only */
	PVRSGX_KRANGE_3DPARAMS,	/* firmware and the owner's VM */
	PVRSGX_KRANGE_TADATA,	/* firmware and the owner's VM */
	PVRSGX_KRANGE_COUNT
};

struct clk_bulk_data;
struct devfreq;
struct firmware;
struct pvrsgx_core_info;
struct reset_control;
struct gma500_sgx_device;
struct pci_dev;
struct pvrsgx_mmu;
struct pvrsgx_pb;
struct pvrsgx_vm;

/**
 * struct pvrsgx_kmem - Kernel-owned memory at a fixed device address
 *
 * Mapped in the firmware's page directory only, never in a client's. The CPU
 * mapping is write-combined.
 */
struct pvrsgx_kmem {
	/** @mmu: Directory it is mapped in; NULL (the default) is the firmware's. */
	struct pvrsgx_mmu *mmu;
	/** @dev_addr: Device address. */
	u32 dev_addr;
	/** @size: Size in bytes, a whole number of pages. */
	u32 size;
	/** @npages: Number of pages. */
	unsigned int npages;
	/** @pages: The pages, below 4 GiB. */
	struct page **pages;
	/** @cpu: Write-combined kernel mapping. */
	void *cpu;
};

/* probe_list_page: at most this many addresses. */
#define PVRSGX_PROBE_LIST_ADDRS	4

/* Firmware-visible buffers, in allocation order. */
enum pvrsgx_fw_buf {
	PVRSGX_FW_CCB,		/* kernel CCB: 256 commands */
	PVRSGX_FW_CCBCTL,	/* its write and read offsets */
	PVRSGX_FW_KICKER,	/* EUR_CR_EVENT_KICKER target */
	PVRSGX_FW_TA3DCTL,	/* the microkernel's control block */
	PVRSGX_FW_HOSTCTL,	/* host control block */
	PVRSGX_FW_MISC,		/* misc info the microkernel may fill */
	PVRSGX_FW_UKERNEL,	/* USSE microkernel */
	PVRSGX_FW_PDS0,		/* PDS programs that enter it */
	PVRSGX_FW_PDS1,
	PVRSGX_FW_PDS2,
	PVRSGX_FW_PDS3,
	PVRSGX_FW_PDS4,
	PVRSGX_FW_NBUF
};

/**
 * struct pvrsgx_fw - The running microkernel and what it reads
 */
struct pvrsgx_fw {
	/** @data: Kernel data heap: control blocks, CCB. */
	struct pvrsgx_kmem data;
	/** @code: Kernel code heap: microkernel and its PDS programs. */
	struct pvrsgx_kmem code;
	/** @pdtable: Single-context cores: the directory of each VM by slot, GPU read-only. */
	struct pvrsgx_kmem pdtable;
	/** @probe_kpage: Bring-up (SGX530): a patterned page in a firmware heap hole. */
	struct pvrsgx_kmem probe_kpage;
	/** @probe_kpage_fill: Set when every word of @probe_kpage holds @probe_kpage_val. */
	bool probe_kpage_fill;
	/** @probe_kpage_val: That value. */
	u32 probe_kpage_val;
	/** @pd_slots: The @pdtable slots VMs hold. */
	struct ida pd_slots;
	/** @addr: Device address of each buffer. */
	u32 addr[PVRSGX_FW_NBUF];
	/** @cpu: CPU address of each buffer. */
	void *cpu[PVRSGX_FW_NBUF];
	/** @cache_control: Invalidates to request with the next command. */
	u32 cache_control;
	/** @interface: DRM_POWERVR_SGX_FW_IF_*. */
	u32 interface;
	/** @name: Firmware file the image came from. */
	const char *name;
	/** @image: The microkernel as loaded, for restarts. */
	u8 *image;
	/** @image_size: Bytes of USSE code in @image. */
	u32 image_size;
	/** @features: PVRSGX_UKFW_* the microkernel's file header declares. */
	u32 features;
	/** @entries: The microkernel's entry table (PDS program, offset), or NULL. */
	u32 (*entries)[2];
	/** @n_entries: Entries in @entries. */
	u32 n_entries;
	/** @patches: The microkernel's patch table (offset, value), or NULL. */
	u32 (*patches)[2];
	/** @n_patches: Entries in @patches. */
	u32 n_patches;
	/**
	 * @emit_pds: Device address of the PDS program the event task emits
	 * (an image with a worker entry, SGX544 only), or 0.
	 */
	u32 emit_pds;
};

/* Display engine interrupt registers (gma500 psb_drv.h) and the SGX's bit. */
#define PVRSGX_VDC_INT_ENABLE		0x20A0
#define PVRSGX_VDC_INT_IDENTITY		0x20A4
#define PVRSGX_VDC_INT_MASK		0x20A8
#define PVRSGX_VDC_IRQ_SGX		BIT(18)

/**
 * struct pvrsgx_kobj_gone - An unmapped kernel object, for a fault's dump.
 * @start: Its device address.
 * @size: Its size in bytes.
 * @creator: Who made it.
 * @ccb_issued: Kernel CCB commands issued when it was unmapped.
 * @range: Its &enum pvrsgx_krange.
 * @transfer: A transfer context's.
 */
struct pvrsgx_kobj_gone {
	u32 start, size;
	unsigned long creator;
	u64 ccb_issued;
	u8 range;
	bool transfer;
};

/**
 * struct pvrsgx_device - The SGX545
 */
struct pvrsgx_device {
	/** @base: The DRM device. */
	struct drm_device base;
	/** @pdev: The SGX PCI function (CE5300), or NULL behind gma500 (Cedarview). */
	struct pci_dev *pdev;
	/** @gma_sgx: The gma500 auxiliary device behind which the SGX sits, or NULL. */
	struct gma500_sgx_device *gma_sgx;
	/** @irq_work: The interrupt's bottom half behind gma500, which owns the line. */
	struct work_struct irq_work;

	/** @regs: The core registers (BAR 0). */
	void __iomem *regs;
	/** @vdc: The display engine's registers when it carries the SGX's interrupt, or NULL. */
	void __iomem *vdc;
	/** @irq: Its interrupt. */
	int irq;

	/**
	 * @hw_only: Bring-up of a core with no microkernel (the SGX544, with
	 * pvrsgx_of.c's sgx544_bringup=1): every power-up resets it and sets up
	 * its BIF and the host's events, and only debugfs reaches it.
	 */
	bool hw_only;
	/** @power_ups: Power-ups of a @hw_only core since load (debugfs). */
	u32 power_ups;
	/**
	 * @soc: On a device tree SoC whose GPU node has its own clocks and reset
	 * (pvrsgx_of.c), those, switched with runtime PM; otherwise empty.
	 */
	struct pvrsgx_soc_power {
		/** @soc.clks: The clocks, in the order they are enabled. */
		struct clk_bulk_data *clks;
		/** @soc.num_clks: How many; 0 when there is nothing to switch. */
		int num_clks;
		/**
		 * @soc.core_clk: The core clock, whose rate the microkernel's timer
		 * follows (pvrsgx_clock_read()), or NULL when there is none to read.
		 */
		struct clk *core_clk;
		/** @soc.rst: The GPU's reset, or NULL for none. */
		struct reset_control *rst;
		/** @soc.settle_us: Wait after the power domain is up, before the reset. */
		u32 settle_us;
		/**
		 * @soc.dramcom: The A31's DRAM masters' words (pvrsgx_of.c), checked at
		 * each power-up, or NULL.
		 */
		void __iomem *dramcom;
		/** @soc.dramcom_bad: The words found wrong at the last check, one bit each. */
		u32 dramcom_bad;
		/** @soc.on: Clocks enabled and the reset deasserted. */
		bool on;
	} soc;

	/** @devfreq: Picks the core clock's rate (pvrsgx_devfreq_init()), or NULL. */
	struct devfreq *devfreq;

	/** @part: This board's part: its window's place and its power. */
	const struct pvrsgx_part *part;
	/** @family: The core the bus says is there, set before the probe reads a register. */
	const struct pvrsgx_core_family *family;
	/** @heaps: Bring-up only: a layout in place of @family's (NULL: @family's). */
	const struct pvrsgx_heap_layout *heaps;
	/** @heaps_probe: Where @heaps points when it is set. */
	struct pvrsgx_heap_layout heaps_probe;
	/** @cr: Its registers that move between cores (@family's). */
	const struct pvrsgx_core_regs *cr;
	/** @core: What the driver knows about this part. */
	const struct pvrsgx_core_info *core;
	/** @core_id: SGX_CR_CORE_ID. */
	u32 core_id;
	/** @core_rev: SGX_CR_CORE_REVISION. */
	u32 core_rev;
	/** @num_cores: Cores behind the window: 1, or the master's count on an MP part. */
	u32 num_cores;

	/** @kernel_mmu: Page directory the microkernel translates through. */
	struct pvrsgx_mmu *kernel_mmu;
	/** @idle_mmu: Empty directory for list 0 while no job runs (multi-context cores). */
	struct pvrsgx_mmu *idle_mmu;
	/** @reset_mmu: Scratch directory that absorbs faults during reset. */
	struct pvrsgx_mmu *reset_mmu;
	/** @reset_page: The page every address of @reset_mmu maps. */
	struct page *reset_page;
	/**
	 * @probe_list: Bring-up scratch pages (probe_list_page): the idle directory's,
	 * then the firmware's, PVRSGX_PROBE_LIST_ADDRS addresses each.
	 */
	struct pvrsgx_kmem *probe_list[2 * PVRSGX_PROBE_LIST_ADDRS];

	/** @fw: The microkernel and its buffers. */
	struct pvrsgx_fw fw;
	/** @fw_running: The microkernel has started and takes commands. */
	bool fw_running;
	/** @uk_lockups: The microkernel's lockup count, as last reported. */
	u32 uk_lockups;
	/**
	 * @powered: The SGX is clocked and its registers may be read. Off between
	 * a stop and the next start: a read of an unclocked CE5300 block can hang
	 * the bus, and the interrupt line is shared.
	 */
	bool powered;
	/** @fw_started: The microkernel has run since load; later starts are restarts. */
	bool fw_started;
	/**
	 * @clock_rate_hz: The core clock's rate as last read (probe and every
	 * microkernel start), or 0 when it couldn't be read: the part's or the
	 * core's table value stands in then (pvrsgx_clock_hz()).
	 */
	u32 clock_rate_hz;
	/** @probe_init_pending: probe_init_late: the bring-up init writes wait for a job. */
	bool probe_init_pending;
	/** @fw_gen: Restarts (resets and runtime resumes) since load. */
	u32 fw_gen;
	/** @lost: Firmware failed to restart; every job fails with -EIO. */
	bool lost;
	/**
	 * @reset_lock: Serializes a GPU reset, from stopping the scheduler to
	 * starting it, with unbind, system sleep and the fault check.
	 */
	struct mutex reset_lock;
	/** @quiesced: System sleep holds the GPU; a timeout then finds no hang. */
	bool quiesced;
	/** @faulted: The BIF reported a page fault; the running job ends with -EFAULT. */
	bool faulted;

	/** @ccb_lock: Serializes kernel CCB writers. */
	struct mutex ccb_lock;
	/** @ccb_spin: Keeps @ccb_issued and the write offset in step for readers. */
	spinlock_t ccb_spin;
	/** @ccb_issued: Commands written to the kernel CCB since load, across restarts. */
	u64 ccb_issued;
	/** @ccb_reset_seq: @ccb_issued at the ring's last reset (under @ccb_spin). */
	u64 ccb_reset_seq;
	/** @inval_lock: Protects @inval_waits. */
	spinlock_t inval_lock;
	/** @inval_waits: &struct pvrsgx_inval_wait for invalidates not yet taken. */
	struct list_head inval_waits;

	/** @sched: The one scheduler; one job on the GPU at a time. */
	struct drm_gpu_scheduler sched;
	/** @fence_context: Context of the hardware fences. */
	u64 fence_context;
	/** @done_lock: Keeps completions in order while imports are flushed. */
	struct mutex done_lock;
	/** @fence_lock: Protects @fence_seqno and @active. */
	spinlock_t fence_lock;
	/** @fence_seqno: Last hardware fence seqno. */
	u32 fence_seqno;
	/** @active: Jobs handed to the firmware, oldest first. */
	struct list_head active;
	/** @last_fence: Hardware fence of the job last sent to the firmware. */
	struct dma_fence *last_fence;
	/**
	 * @ovl: SGX544 TA/3D overlap (docs/porting/ta-3d-overlap.md). @ovl.mode
	 * is sgx544_overlap as the scheduler was made with it.
	 */
	struct pvrsgx_overlap {
		/** @ovl.mode: PVRSGX_OVL_* (pvrsgx_job.c). */
		u32 mode;
		/**
		 * @ovl.one_list: The mode was picked by the image (sgx544_overlap=-1)
		 * and is overlap: PBs take the one free list (sgx544_ovl_one_list=-1).
		 */
		bool one_list;
		/**
		 * @ovl.pending: The job whose TA stage has run and whose 3D stage
		 * waits for the 3D before it to finish, or NULL. Under @done_lock.
		 */
		struct pvrsgx_job *pending;
		/** @ovl.last_vm: The VM of the job last run; compared, never dereferenced. */
		const void *last_vm;
		/**
		 * @ovl.pd_3d: PVRSGX_OVL_ANY_VM: the directory the 3D last kicked
		 * translates through on its own list, or 0.
		 */
		u32 pd_3d;
		/** @ovl.overlapped: TA stages begun beside a running 3D. */
		u64 overlapped;
		/** @ovl.deferred: 3D stages left to the completion path. */
		u64 deferred;
		/** @ovl.held: Jobs held back to run alone (another VM's 3D in flight). */
		u64 held;
		/**
		 * @ovl.turn: PVRSGX_OVL_SAME_VM: the scheduled fence of the held job
		 * that runs next, before any other, or NULL. Of the run_job work alone.
		 */
		struct dma_fence *turn;
		/*
		 * When the last scene's free list was loaded, its TA last kicked,
		 * the last 3D kicked and the last jobs found done, for
		 * pvrsgx_ta_hang_log().
		 */
		/** @ovl.list_load_ns: The last scene's free list loaded. */
		u64 list_load_ns;
		/** @ovl.ta_kick_ns: Its TA last kicked. */
		u64 ta_kick_ns;
		/** @ovl.kick_3d_ns: The last 3D kicked. */
		u64 kick_3d_ns;
		/** @ovl.done_ns: The last jobs found done. */
		u64 done_ns;
		/* The one free list (sgx544_ovl_one_list). */
		/** @ovl.list_gen: The microkernel run the one free list was loaded in. */
		u32 list_gen;
		/** @ovl.list_scenes: The scenes that took pages from it since. */
		u32 list_scenes;
		/**
		 * @ovl.list_drain: The next scene must wait for an idle GPU and
		 * load it again.
		 */
		bool list_drain;
		/** @ovl.list_3d: The DPM's 3D side was loaded from the list since. */
		bool list_3d;
		/**
		 * @ovl.release_gen: The microkernel run in which a 3D was set up whose
		 * pages the host has still to return (scene_release()), or 0.
		 */
		u32 release_gen;
		/** @ovl.list_loads, @ovl.list_carried: Scenes that loaded it, that did not. */
		u64 list_loads, list_carried;
	} ovl;
#if IS_ENABLED(CONFIG_DEBUG_FS)
	/** @dbg_render: The last render submitted, for debugfs "render". */
	struct pvrsgx_render_dbg {
		/** @dbg_render.lock: Protects the fields below. */
		spinlock_t lock;
		/** @dbg_render.rtds: Its dataset, a reference. */
		struct pvrsgx_rt_dataset *rtds;
		/** @dbg_render.kicked: The dataset of the last kick written; never dereferenced. */
		const void *kicked;
		/** @dbg_render.cmd_off: That kick's TA command in its context's ring. */
		u32 cmd_off;
		/** @dbg_render.entry: That kick's RT-data entry. */
		u32 entry;
	} dbg_render;
#endif
	/**
	 * @wq: Runs @poll_work, which signals fences: the queue has a rescuer
	 * and never waits on memory reclaim.
	 */
	struct workqueue_struct *wq;
	/**
	 * @free_wq: Runs @reap_work and the jobs' final puts, which take
	 * reservations and free memory: never the queue that signals fences.
	 */
	struct workqueue_struct *free_wq;
	/**
	 * @sched_wq: The scheduler's run_job and free_job work, ordered and
	 * high priority; NULL before the scheduler is set up.
	 */
	struct workqueue_struct *sched_wq;
	/** @poll_work: Checks completions while jobs are out. */
	struct delayed_work poll_work;

	/** @reset_count: GPU resets since load. */
	u32 reset_count;
	/** @reset_logged: @reset_count at the last "started" message (resumes are quiet). */
	u32 reset_logged;

	/** @pb: The parameter buffer every render context shares (pvrsgx_render.c). */
	struct pvrsgx_pb *pb;
	/** @pb_lock: Serializes @pb's creation. */
	struct mutex pb_lock;

	/**
	 * @pool: Write-combined pages kept for the next kmem (pvrsgx_kmem_alloc())
	 * or pooled object (pvrsgx_gem.c), at most 8 MiB and the bo_pool_mb
	 * parameter's, given back under memory pressure (@pool.shrinker).
	 */
	struct {
		/** @pool.lock: Protects @pool.pages and @pool.count. */
		spinlock_t lock;
		/** @pool.pages: The pages, on their lru. */
		struct list_head pages;
		/** @pool.count: How many. */
		unsigned long count;
		/** @pool.shrinker: Gives them back to the system. */
		struct shrinker *shrinker;
		/** @pool.node: On the list a smaller bo_pool_mb trims. */
		struct list_head node;
	} pool;

	/** @kobj_lock: Protects @krange, @graveyard, @kobj_unmapped, @kobj_gone and @krange_top. */
	struct mutex kobj_lock;
	/** @krange: Allocators of the device-wide kernel object ranges. */
	struct drm_mm krange[PVRSGX_KRANGE_COUNT];
	/** @graveyard: Released kernel objects the firmware may still read. */
	struct list_head graveyard;
	/** @kobj_unmapped: Unmapped kernel objects waiting for a BIF TLB invalidate. */
	struct list_head kobj_unmapped;
	/** @kobj_gone: The last kernel objects unmapped, for a fault's dump (a ring). */
	struct pvrsgx_kobj_gone kobj_gone[128];
	/** @krange_top: The highest end each range's objects have reached. */
	u32 krange_top[PVRSGX_KRANGE_COUNT];
	/** @kobj_gone_next: The next @kobj_gone entry to write. */
	unsigned int kobj_gone_next;
	/** @renders_submitted: Render jobs handed to the firmware, for reaping @graveyard. */
	u64 renders_submitted;
	/** @transfers_submitted: Likewise for transfer jobs (under @kobj_lock). */
	u64 transfers_submitted;
	/**
	 * @done_seq: Completions accounted since the microkernel started, against
	 * its count (pvrsgx_fw_ta3d_ctl.done_seq; under @fence_lock).
	 */
	u32 done_seq;
	/**
	 * @noops_sent: No-ops the kernel sent that are not jobs (the BIF part of a
	 * split invalidate). A counting microkernel counts them too.
	 */
	u32 noops_sent;
	/** @noops_seen: @noops_sent as of the last job signaled (under @fence_lock). */
	u32 noops_seen;
	/** @restarts: Microkernel restarts; graveyard entries from before one can go. */
	u32 restarts;
	/** @coredump_work: Hands a hang's dump to devcoredump, outside the reset. */
	struct work_struct coredump_work;
	/** @coredump: The dump waiting for @coredump_work, or NULL (@fence_lock). */
	void *coredump;
	/** @coredump_len: Its length. */
	size_t coredump_len;
	/** @renders_done: Render jobs the firmware has finished. */
	u64 renders_done;
	/**
	 * @renders_at_power_up: @renders_done when the GPU last powered up
	 * (probe, system resume), for %DRM_POWERVR_SGX_STATE_RENDERED (@fence_lock).
	 */
	u64 renders_at_power_up;
	/** @transfers_done: Transfer jobs the firmware has finished (under @fence_lock). */
	u64 transfers_done;
	/** @reap_work: Frees @graveyard entries a later render made safe. */
	struct work_struct reap_work;
	/**
	 * @reap_lock: One reap at a time. A reap holds the objects it took off
	 * @graveyard on a list of its own until it puts them on @kobj_unmapped,
	 * so a full reap (unbind) running beside it would miss them.
	 */
	struct mutex reap_lock;

	/** @live_node: In the module's list of devices whose release hasn't run (pvrsgx_drv.c). */
	struct list_head live_node;
	/**
	 * @live: What can keep the DRM device from its release, counted for the
	 * unload's report (pvrsgx_live_report()) and the status dump.
	 */
	struct pvrsgx_live_counts {
		/** @live.files: Open DRM files. */
		atomic_t files;
		/** @live.vms: VMs not yet freed. Each holds the DRM device (drm_gpuvm). */
		atomic_t vms;
		/** @live.vm_frees: Deferred unmaps and teardowns, each holding the DRM device. */
		atomic_t vm_frees;
		/** @live.contexts: Contexts not yet freed. Each holds its VM. */
		atomic_t contexts;
		/** @live.jobs: Jobs created and not yet freed. Each holds its context. */
		atomic_t jobs;
	} live;
	/** @vm_list_lock: Protects @vm_list. */
	spinlock_t vm_list_lock;
	/** @vm_list: Every VM not yet freed (&pvrsgx_vm.live_node), for the unload's report. */
	struct list_head vm_list;
	/** @prewarm_work: Makes @pb and fills @pool after probe (pvrsgx_device_prewarm()). */
	struct work_struct prewarm_work;

	/** @irq_count: SW_EVENT interrupts taken (debugfs). */
	atomic_t irq_count;
	/**
	 * @irq_late: SW_EVENTs found by looking again after clearing the
	 * display's latch, which no MSI of their own announced (debugfs).
	 */
	atomic_t irq_late;
	/**
	 * @timer: Bring-up: the host's event timer, run from debugfs on a
	 * @hw_only core; the interrupt handler counts it and stops it.
	 */
	struct pvrsgx_event_timer {
		/** @timer.left: Interrupts still to take before it stops; 0 when not armed. */
		atomic_t left;
		/** @timer.count: Timer interrupts taken since load. */
		atomic_t count;
		/** @timer.status: Bank 0's EVENT_STATUS at the first interrupt of the last run. */
		u32 status;
		/** @timer.status_after: EVENT_STATUS once the last run had stopped it. */
		u32 status_after;
		/** @timer.period: The last run's period, in core clocks. */
		u32 period;
		/** @timer.wanted: Interrupts the last run asked for. */
		u32 wanted;
		/** @timer.got: Interrupts it took. */
		u32 got;
		/** @timer.us: How long it ran. */
		u32 us;
	} timer;
	/** @pm_pinned: Runtime PM is held active (single-context bring-up). */
	bool pm_pinned;
	/** @cpu_latency: The core's CPU latency limit while jobs are in flight. */
	struct pvrsgx_cpu_latency {
		/** @cpu_latency.req: The request, active while held. */
		struct pm_qos_request req;
		/** @cpu_latency.release: Drops it a while after the last job. */
		struct delayed_work release;
		/** @cpu_latency.lock: Orders adding and removing the request. */
		struct mutex lock;
		/** @cpu_latency.jobs: Jobs submitted and not yet freed. */
		atomic_t jobs;
		/** @cpu_latency.us: The limit, or 0 for none. */
		u32 us;
	} cpu_latency;
	/** @gputime: Completed job timing samples for debugfs (pvrsgx_gputime.c). */
	struct pvrsgx_gputime_ring gputime;
#if IS_ENABLED(CONFIG_DRM_POWERVR_SGX_KUNIT_TEST)
	/** @test_wr: KUnit only: sees every register write before it lands. */
	void (*test_wr)(struct pvrsgx_device *sdev, u32 reg, u32 val);
#endif
};

#define to_pvrsgx_device(drm) container_of_const(drm, struct pvrsgx_device, base)

/*
 * A file's limits: every context and RT dataset takes kernel memory from
 * device-wide ranges, so one client may not take them all.
 */
#define PVRSGX_MAX_FILE_CONTEXTS	64
#define PVRSGX_MAX_FILE_RTDS		64

/**
 * struct pvrsgx_file - Per-open state
 */
struct pvrsgx_file {
	/** @sdev: The device. */
	struct pvrsgx_device *sdev;
	/** @vms: VM contexts by handle. */
	struct xarray vms;
	/** @contexts: Contexts by handle. */
	struct xarray contexts;
	/** @rtds: RT datasets by handle. */
	struct xarray rtds;
	/** @usage: GPU time, for fdinfo. */
	struct pvrsgx_usage *usage;
	/**
	 * @submit_lock: Read across SUBMIT_JOBS, from its context lookups to its
	 * pushes; written to take a context out of @contexts, so none is
	 * destroyed under a submit that found it.
	 */
	struct rw_semaphore submit_lock;
};

static inline struct pvrsgx_file *to_pvrsgx_file(struct drm_file *file)
{
	return file->driver_priv;
}

static inline u32 sgx_rd(struct pvrsgx_device *sdev, u32 reg)
{
	return ioread32(sdev->regs + reg);
}

static inline void sgx_wr(struct pvrsgx_device *sdev, u32 reg, u32 val)
{
#if IS_ENABLED(CONFIG_DRM_POWERVR_SGX_KUNIT_TEST)
	if (sdev->test_wr)
		sdev->test_wr(sdev, reg, val);
#endif
	iowrite32(val, sdev->regs + reg);
}

/*
 * Core i's own bank on an MP part, to add to a register's offset; 0 (bank 0)
 * on a single core.
 */
static inline u32 pvrsgx_core_bank(const struct pvrsgx_device *sdev, unsigned int core)
{
	const struct pvrsgx_core_mp *mp = sdev->family->mp;

	return mp ? mp->core0 + core * mp->bank_size : 0;
}

/*
 * Where the event PDS registers, the kicks and the microkernel's run: core 0's
 * bank on an MP part (docs/porting/cores/sgx544-a31.md, "The event PDS
 * registers": the stock driver kicks there), bank 0 on a single core.
 */
static inline u32 pvrsgx_event_bank(const struct pvrsgx_device *sdev)
{
	return pvrsgx_core_bank(sdev, 0);
}

static inline u32 sgx_rd_core(struct pvrsgx_device *sdev, unsigned int core, u32 reg)
{
	return sgx_rd(sdev, pvrsgx_core_bank(sdev, core) + reg);
}

static inline void sgx_wr_core(struct pvrsgx_device *sdev, unsigned int core, u32 reg, u32 val)
{
	sgx_wr(sdev, pvrsgx_core_bank(sdev, core) + reg, val);
}

/*
 * What list 0 holds while no job runs: an empty directory, or on a
 * single-context core the firmware's, since the microkernel translates
 * through list 0 too.
 */
static inline struct pvrsgx_mmu *pvrsgx_idle_mmu(const struct pvrsgx_device *sdev)
{
	return pvrsgx_core_single_context(sdev->family) ? sdev->kernel_mmu : sdev->idle_mmu;
}

/* The core's device-virtual layout. */
static inline const struct pvrsgx_heap_layout *pvrsgx_heaps(const struct pvrsgx_device *sdev)
{
	return sdev->heaps ?: sdev->family->heaps;
}

/* A register from the core table: 0 is one the core lacks, never written. */
/* A pixel-event PDS program's address as the 3D takes it (0xa5c). */
static inline u32 pvrsgx_pds_event_addr(const struct pvrsgx_device *sdev, u64 addr)
{
	if (sdev->family->features & PVRSGX_FEATURE_PDS_EVENT_OFFSET)
		return (u32)(addr - pvrsgx_heaps(sdev)->pds_pixel.base);
	return (u32)addr;
}

static inline void sgx_wr_opt(struct pvrsgx_device *sdev, u32 reg, u32 val)
{
	if (reg)
		sgx_wr(sdev, reg, val);
}

/*
 * The microkernel translates through the last directory list; TA, 3D and
 * host requests through list 0, which the microkernel points at the job's
 * page directory.
 */
static inline u32 pvrsgx_dirlist_edm(const struct pvrsgx_device *sdev)
{
	return sdev->family->num_dir_lists - 1;
}

int pvrsgx_kmem_alloc(struct pvrsgx_device *sdev, struct pvrsgx_kmem *km,
		      u32 dev_addr, u32 size, u32 pte_flags, gfp_t gfp);
void pvrsgx_kmem_free(struct pvrsgx_device *sdev, struct pvrsgx_kmem *km);
void pvrsgx_kmem_release(struct pvrsgx_device *sdev, struct pvrsgx_kmem *km);
int pvrsgx_kmem_pool_init(struct pvrsgx_device *sdev);
void pvrsgx_bo_pool_default(void);
bool pvrsgx_bo_pooled(void);
unsigned int pvrsgx_pool_take(struct pvrsgx_device *sdev, struct page **pages, unsigned int n);
void pvrsgx_pool_give(struct pvrsgx_device *sdev, struct page **pages, unsigned int n);
void pvrsgx_kmem_pool_fini(struct pvrsgx_device *sdev);
void pvrsgx_share_fw_heaps(struct pvrsgx_device *sdev, struct pvrsgx_mmu *mmu);

int pvrsgx_device_init(struct pvrsgx_device *sdev);
void pvrsgx_device_prewarm(struct pvrsgx_device *sdev);
void pvrsgx_device_unplug(struct pvrsgx_device *sdev);
void pvrsgx_hw_reset(struct pvrsgx_device *sdev);
void pvrsgx_bif_fault_log(struct pvrsgx_device *sdev, u32 client_pd);
void pvrsgx_hw_start(struct pvrsgx_device *sdev);
void pvrsgx_hw_stop(struct pvrsgx_device *sdev);
void pvrsgx_hw_unplug(struct pvrsgx_device *sdev);
void pvrsgx_event_timer_run(struct pvrsgx_device *sdev, u32 period, u32 n);
void pvrsgx_irq_sync(struct pvrsgx_device *sdev);
void pvrsgx_reset(struct pvrsgx_device *sdev, bool recovery);
void pvrsgx_bif_dir_list0(struct pvrsgx_device *sdev, u32 pd);
void pvrsgx_probe_list3d(struct pvrsgx_device *sdev, u32 list, u32 pd, bool bank0);
u32 pvrsgx_reset_bif_value(struct pvrsgx_device *sdev, u32 i);
int pvrsgx_poll(struct pvrsgx_device *sdev, const u32 *addr, u32 mask, u32 val,
		unsigned int timeout_us);

/* The SGX's clock from the tables: the part's when it names one, else the core entry's. */
static inline u32 pvrsgx_clock_table_hz(const struct pvrsgx_device *sdev)
{
	if (sdev->part && sdev->part->clock_hz)
		return sdev->part->clock_hz;
	return sdev->core->clock_hz;
}

/* The SGX's clock: the core clock's rate as last read, else the tables'. */
static inline u32 pvrsgx_clock_hz(const struct pvrsgx_device *sdev)
{
	if (sdev->clock_rate_hz)
		return sdev->clock_rate_hz;
	return pvrsgx_clock_table_hz(sdev);
}

void pvrsgx_clock_read(struct pvrsgx_device *sdev);

#endif /* PVRSGX_DEVICE_H */
