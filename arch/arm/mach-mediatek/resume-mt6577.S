/* SPDX-License-Identifier: GPL-2.0-only */
/* Physical entries for MT6577 Cortex-A9 power-down. */
#include <linux/linkage.h>

	.arch	armv7-a
	.arm
	.text
	.align	2

#ifdef CONFIG_MTK_MT8377_RESUME_TEST
ENTRY(mt6577_cpu1_resume)
	cpsid	if
	/*
	 * The direct reset vector skips both ROM and secondary_startup.
	 * Invalidate the powered-down CPU's private cache before allowing
	 * the generic resume path to turn it on.
	 */
	bl	v7_invalidate_l1

	/* CPU0 clears CPU1_STATE after scu_cpu_power_enable(). */
	ldr	r0, =0xc0009024		@ MCUSYS MCU_PWR_CTL1
1:	ldr	r1, [r0]
	tst	r1, #(3 << 24)
	bne	1b
	dsb	sy
	isb
	b	cpu_resume_arm
ENDPROC(mt6577_cpu1_resume)
#endif

/*
 * No translation, cache or stack. Keep both samples in ordinary DRAM
 * cleaned by soft_restart(). Resolve the slot relative to this code so
 * that the kernel's linear mapping is never used with the MMU off.
 */
.Ltrace:
	.word	mt6577_wfi_trace - .Ltrace

	.macro	trace_addr
	adr	r4, .Ltrace
	ldr	r5, [r4]
	add	r4, r4, r5
	.endm

#define SAMPLE_SIZE	56
/* Layout of struct mt6577_wfi_sample. r4 points at this sample. */
.Lsample:
	ldr	r0, =0xc000a000		@ SCU
	ldr	r1, [r0]
	ldr	r2, [r0, #8]
	ldr	r3, [r0, #0x100]	@ GIC CPU interface
	stmia	r4!, {r1-r3}
	ldr	r0, =0xc000b000		@ GIC distributor
	ldr	r1, [r0]
	ldr	r0, =0xc000e000		@ PL310
	ldr	r2, [r0, #0x100]
	ldr	r3, [r0, #0x104]
	stmia	r4!, {r1-r3}
	ldr	r0, =0xc0009024		@ MCU_PWR_CTL1
	ldr	r1, [r0]
	ldr	r0, =0xc0006600		@ SC_APMCU_PWRCTL
	ldr	r2, [r0]
	mrc	p15, 0, r3, c1, c0, 1	@ ACTLR
	stmia	r4!, {r1-r3}
	mrc	p15, 0, r1, c1, c0, 0	@ SCTLR
	str	r1, [r4], #4
	ldr	r0, =0xc000a000
	ldr	r1, [r0, #0x40]		@ SCU address filter
	ldr	r2, [r0, #0x44]
	stmia	r4!, {r1-r2}
	ldr	r1, [r0, #0x50]		@ SCU access controls
	ldr	r2, [r0, #0x54]
	stmia	r4!, {r1-r2}
	bx	lr

ENTRY(mt6577_cpu0_wfi)
	cpsid	if
	trace_addr
	bl	.Lsample
	mov	r0, #0
	str	r0, [r4, #SAMPLE_SIZE]	@ clear fallthrough before WFI
	dsb	sy
	isb
	wfi
	mov	r0, #1
	str	r0, [r4, #SAMPLE_SIZE]	@ no reset, take the same vector
	dsb	sy
	ldr	pc, =0xffff0000
ENDPROC(mt6577_cpu0_wfi)

ENTRY(mt6577_cpu0_resume)
	cpsid	if
	mrc	p15, 0, r0, c0, c0, 5
	tst	r0, #0xff
	bne	mt6577_reset_park
	bl	v7_invalidate_l1
	trace_addr
	mov	r6, r4
	add	r4, r4, #SAMPLE_SIZE
	bl	.Lsample
	dsb	sy

	/* Only a genuine cluster reset needs SCU context restored. */
	ldr	r1, [r4]		@ continued past WFI
	cmp	r1, #0
	bne	cpu_resume_arm
	ldr	r1, [r6, #28]		@ power request before WFI
	and	r1, r1, #3
	cmp	r1, #3
	bne	cpu_resume_arm
	ldr	r1, [r6, #SAMPLE_SIZE]	@ control sampled on entry
	tst	r1, #1
	bne	cpu_resume_arm

	/* No other CPU is powered. Invalidate the SCU before joining it. */
	ldr	r0, =0xc000a000
	movw	r1, #0xffff
	str	r1, [r0, #0xc]
	add	r3, r6, #40
	ldmia	r3!, {r1-r2}
	str	r1, [r0, #0x40]
	str	r2, [r0, #0x44]
	ldmia	r3!, {r1-r2}
	str	r1, [r0, #0x50]
	str	r2, [r0, #0x54]
	ldr	r1, [r6, #4]
	str	r1, [r0, #8]
	ldr	r1, [r6]
	str	r1, [r0]
	dsb	sy
	isb
	b	cpu_resume_arm
ENDPROC(mt6577_cpu0_resume)

/* ROM_PD remains set until system reset. Never leave a stale stack live. */
ENTRY(mt6577_reset_park)
	cpsid	if
1:	wfi
	b	1b
ENDPROC(mt6577_reset_park)
