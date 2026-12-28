/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Modecom MT8377 DDR3 transition. No memory access outside on-chip SRAM
 * and MMIO between the bus drain and the final refresh check.
 */
#include <linux/linkage.h>
#include <linux/errno.h>

#include "mt8377-ddr-sram.h"

	.arch	armv7-a
	.arm

/*
 * Called at the physical alias with the ARM identity map installed,
 * IRQs masked, CPU1 off, L1 clean and PL310 disabled. r0 is the physical
 * SRAM address, r1/r2 are (MAINPLL MHz << 16 | CON0), r3 carries tRFC.
 */
	.pushsection .idmap.text, "ax"
	.balign	32
ENTRY(mt8377_ddr_idmap)
	push	{r4-r11, lr}
	mrs	r4, cpsr
	cpsid	aif
	mrc	p15, 0, r5, c1, c0, 0
	mrc	p15, 0, r6, c12, c0, 0
	mov	r7, sp
	add	sp, r0, #MT8377_SRAM_SIZE
	mcr	p15, 0, r0, c12, c0, 0
	bic	r8, r5, #0x3800		@ V, I, Z
	bic	r8, r8, #5		@ C, M
	dsb	sy
	mcr	p15, 0, r8, c1, c0, 0
	isb
	mov	r8, #0
	mcr	p15, 0, r8, c7, c5, 0
	mcr	p15, 0, r8, c7, c5, 6
	dsb	sy
	isb
	push	{r4-r7}
	add	r12, r0, #32
	blx	r12

	/* This instruction must be mapped at the same address with M=1. */
	pop	{r4-r7}
	mov	sp, r7
	mov	r8, #0
	mcr	p15, 0, r8, c7, c5, 0
	mcr	p15, 0, r8, c7, c5, 6
	mcr	p15, 0, r6, c12, c0, 0
	dsb	sy
	mcr	p15, 0, r5, c1, c0, 0
	isb
	msr	cpsr_cx, r4
	pop	{r4-r11, pc}
ENDPROC(mt8377_ddr_idmap)
	.popsection

	.text
	.balign	32
	.macro	match base, off, expected, fail=.Lbusy
	ldr	r0, [\base, #\off]
	ldr	r1, =\expected
	cmp	r0, r1
	blne	\fail
	.endm

	.macro	match16 offset, expected, fail=.Lbusy
	add	r12, r6, #(\offset & ~255)
	ldrh	r0, [r12, #(\offset & 255)]
	movw	r1, #\expected
	cmp	r0, r1
	blne	\fail
	.endm

	.macro	reject cond, failure
#ifdef CONFIG_MTK_MT8377_DRAMC_KUNIT_TEST
	bl\cond	\failure
#else
	b\cond	\failure
#endif
	.endm

	.macro	delay us, fail=.Lreset
	ldr	r0, =(\us * 13)
	bl	.Ldelay
	reject	eq, \fail
	.endm

	.macro	store reg, base, off
	str	\reg, [\base, #\off]
	dsb	sy
	ldr	r0, [\base, #\off]
	cmp	r0, \reg
	reject	ne, .Lreset
	.endm

	/* All branches and literal loads in this range are PC-relative. */
	.globl	mt8377_ddr_sram
mt8377_ddr_sram:
	.rept	8
	b	.Lreset
	.endr
#ifdef CONFIG_MTK_MT8377_DRAMC_KUNIT_TEST
	/* Only the first KiB survived the loader on an observed warm reset.
	 * A fresh SRAM copy clears this record on every attempt. Keep the
	 * failed counter sample and fatal branch separate from the stack.
	 */
	b	.Ltrace
	.space	0x100 - (. - mt8377_ddr_sram)
.Ltrace:
	add	r12, r0, #0x40
	stm	r12, {r1-r3}
	movw	r0, #0x8377
	str	r0, [r12, #12]
#endif
	push	{lr}
	mov	r8, r1
	mov	r9, r2
	mov	r10, r3
	ldr	r4, =0xc0003000		@ EMI
	ldr	r5, =0xc0004000		@ DRAMC
	ldr	r6, =0xc0007000		@ APMIXEDSYS
	ldr	r7, =0xc1002048		@ free-running GPT2, 13 MHz

	/* The exclusive CCF vote, ICC and CPU hotplug locks precede the
	 * physical checks. A sampled idle bus alone is never sufficient.
	 */
	mrc	p15, 0, r0, c1, c0, 0
	ldr	r1, =0x3805
	tst	r0, r1
	blne	.Lbusy
	mrs	r0, cpsr
	and	r0, r0, #0x1c0
	cmp	r0, #0x1c0
	blne	.Lbusy
	ldr	r12, =0xc0009000
	ldr	r0, [r12, #0x24]	@ CPU1 and NEON1 power
	ldr	r1, =0x0300ff0f
	and	r0, r0, r1
	ldr	r1, =0x0300770f
	cmp	r0, r1
	blne	.Lbusy
	ldr	r12, =0xc000a000
	ldr	r0, [r12, #8]		@ SCU CPU1 power mode
	and	r0, r0, #0x300
	cmp	r0, #0x300
	blne	.Lbusy
	ldr	r12, =0xc000e000
	match	r12, 0x100, 0		@ PL310 disabled
	ldr	r12, =0xc0006000
	match	r12, 0x520, 0x0f	@ CPU cluster on, both MM domains off
	ldr	r12, =0xc0001000
	match	r12, 0, 0x259		@ CPU on ARMPLL, AXI on MAINPLL
	match	r12, 4, 0x18		@ /6
	match	r12, 8, 0
	match	r12, 0xc, 1
	ldr	r0, [r12, #0x14]
	tst	r0, #1
	blne	.Lbusy
	match	r12, 0x220, 0x1e0	@ modem isolation, including ACK
	ldr	r0, [r12, #0x224]
	ldr	r1, =0x07ff01f0
	and	r0, r0, r1
	ldr	r1, =0x01e001f0
	cmp	r0, r1
	blne	.Lbusy

	/* No UART, APDMA, I2C, ADC, NFI or managed storage traffic.
	 * Preserve the independent USB PIO console and the modem gates.
	 */
	ldr	r12, =0xc1000000
	match	r12, 0x18, 0xffffffff
	ldr	r0, [r12, #0x10]
	ldr	r1, =0xff2e9403
	and	r2, r0, r1
	cmp	r2, r1
	blne	.Lbusy
	/* The unclaimed SD slot can retain a clock with SDCBUSY high.
	 * Require the reset mode and no programmed transfer. Never gate it.
	 */
	tst	r0, #(1 << 16)
	bne	.Lslot_ok
	ldr	r12, =0xc1230000
	match	r12, 0x00, 0x98
	match	r12, 0x10, 0
	match	r12, 0x14, 0
	match	r12, 0x98, 0x6000
	match	r12, 0x9c, 0
	ldr	r12, =0xc1000000
	ldr	r0, [r12, #0x10]
.Lslot_ok:
	and	r0, r0, #0x7c
	cmp	r0, #0x7c		@ all PWM channels gated
	beq	.Lpwm_ok
	cmp	r0, #0x54		@ only PWM2 and the common FIFO gate
	blne	.Lbusy
	ldr	r12, =0xc1008000
	ldr	r0, [r12]
	cmp	r0, #0
	beq	.Lpwm_ok
	cmp	r0, #2
	blne	.Lbusy
	match	r12, 0x50, 0x7e08	@ disconnected inherited FIFO only
	ldr	r12, =0xc0005000
	ldr	r0, [r12, #0xcd0]	@ GPIO66 owned as a panel control
	tst	r0, #(7 << 3)
	blne	.Lbusy
.Lpwm_ok:
	match	r7, -8, 0x31
	match	r7, -4, 0
	ldr	r0, [r7]
	mov	r2, #1024
.Ltick:
	ldr	r1, [r7]
	cmp	r0, r1
	bne	.Lrunning
	subs	r2, r2, #1
	bne	.Ltick
	bl	.Lbusy
.Lrunning:
	match16	0x048, 0
	match16	0x124, 0x16
	match16	0x128, 0x652
	match16	0x200, 0x1310
	match16	0x204, 0x16
	match16	0x208, 0x600
	match16	0xb0c, 0xc000		@ MM on its separate source
	add	r12, r6, #0x100
	ldrh	r0, [r12, #0x20]
	uxth	r1, r8
	cmp	r0, r1
	blne	.Lbusy
	match	r5, 0, 0x22f74563
	match	r5, 4, 0xf00401e1
	match	r5, 8, 0x0040683f
	ldr	r0, [r5, #0x44]
	ldr	r1, =0x9f808ca0
	bfi	r1, r10, #16, #5
	cmp	r0, r1
	blne	.Lbusy
	uxtb	r0, r10
	cmp	r0, #MT8377_TRFC_BOOT
	ldr	r1, =MT8377_DFS_PD
	biceq	r1, r1, #2
	ldr	r0, [r5, #0x1dc]
	cmp	r0, r1
	blne	.Lbusy
	match	r5, 0x48, 0xd10d
	match	r5, 0x7c, 0xa08632dd
	match	r5, 0xd8, 0x80300900
	match	r5, 0xe4, 0xa2
	match	r5, 0xf0, 0
	match	r5, 0xf4, 0x01000000
	match	r5, 0x1e0, 0x68000000
	match	r5, 0x1e4, 0x100
	match	r4, 0, 0x312e
	match	r4, 0x60, 0x500
	match	r4, 0x400, 0
	match	r5, 0x1d8, 0xc80000
	ldr	r0, [r4, #0x4e0]
	ldr	r1, [r4, #0x4e8]
	orr	r0, r0, r1
	ldr	r1, =0x1fffff
	tst	r0, r1
	blne	.Lbusy

	/* Require a real CPU read on both EMI counters before trusting zero
	 * traffic. LR points into the identity-mapped return stub in DRAM.
	 */
	mov	r2, #1
	str	r2, [r4, #0x400]
	dsb	sy
	/* WACT counts 64-bit units. One uncached 32-bit read can leave
	 * it at zero even when TACT has advanced.
	 */
	.irp	offset, 0, 4, 8, 12, 16, 20, 24, 28
	ldr	r0, [lr, #\offset]
	.endr
	dsb	sy
	ldr	r11, [r4, #0x410]
	ldr	r2, [r4, #0x420]
	cmp	r11, #0
	cmpne	r2, #0
	bleq	.Lunmonitor_busy
	orr	r11, r11, r2, lsl #16
	mov	r0, #0
	bl	.Lwindow
	cmp	r0, #0
	blne	.Lunmonitor_busy
	bl	.Lsilent
	cmp	r0, #0
	blne	.Lunmonitor_busy
#ifdef CONFIG_MTK_MT8377_DRAMC_KUNIT_TEST
	tst	r10, #(1 << 24)		@ isolation and return control
	bne	.Ldry
#endif
	mov	r2, #0x100
	store	r2, r4, 0x60		@ close EMI before requesting SR
#ifdef CONFIG_MTK_MT8377_DRAMC_KUNIT_TEST
	tst	r10, #(1 << 25)		@ self-refresh only
	beq	.Lrun
	bl	.Lenter
	bl	.Lexit
	mov	r2, #0x500
	store	r2, r4, 0x60
.Ldry:
	mvn	r3, #(EAGAIN - 1)
	b	.Lfinish
.Lrun:
#endif
	/* Normalize the boot tRFC and slow DLL exit before changing CK.
	 * A non-nominal pair always passes through the measured high point.
	 */
	uxtb	r0, r10
	cmp	r0, #MT8377_TRFC_BOOT
	bne	.Lnormalized
	bl	.Lenter
	mov	r0, #MT8377_TRFC_HIGH
	bl	.Ltiming
	ldr	r2, =MT8377_DFS_PD
	store	r2, r5, 0x1dc
	bl	.Lexit
.Lnormalized:
	ldr	r3, =MT8377_PLL_HIGH
	cmp	r8, r3
	beq	.Ldown
	bl	.Lenter
	mov	r0, #MT8377_TRFC_HIGH
	bl	.Ltiming		@ lengthen before speeding up
	ldr	r3, =MT8377_PLL_HIGH
	bl	.Lclock
	bl	.Lcheck_sr
	bl	.Lexit
.Ldown:
	cmp	r8, r9
	beq	.Lopen
	bl	.Lenter
	mov	r3, r9
	bl	.Lclock
	ubfx	r0, r10, #8, #5
	bl	.Ltiming		@ shorten only at the slower clock
	bl	.Lcheck_sr
	bl	.Lexit
.Lopen:
	bl	.Lsilent
	cmp	r0, #0
	reject	ne, .Lreset
	mov	r2, #0x500
	store	r2, r4, 0x60
	mov	r3, #0
	b	.Lfinish
.Lunmonitor_busy:
#ifdef CONFIG_MTK_MT8377_DRAMC_KUNIT_TEST
	ldr	r12, =(MT8377_SRAM_BASE + MT8377_SRAM_CODE)
	stm	r12, {r0-r3, lr}
	dsb	sy
#endif
	mvn	r3, #(EBUSY - 1)
.Lfinish:
	mov	r2, #0
	store	r2, r4, 0x400
	mov	r0, r3
	pop	{pc}
.Lbusy:
#ifdef CONFIG_MTK_MT8377_DRAMC_KUNIT_TEST
	ldr	r12, =(MT8377_SRAM_BASE + MT8377_SRAM_CODE)
	stm	r12, {r0-r3, lr}
	dsb	sy
#endif
	mvn	r0, #(EBUSY - 1)
	pop	{pc}

.Lsilent:
	ldr	r0, [r4, #0x410]
	uxth	r1, r11
	eor	r0, r0, r1
	ldr	r1, [r4, #0x420]
	eor	r1, r1, r11, lsr #16
	orr	r0, r0, r1
	bx	lr

.Ltiming:
	ldr	r2, [r5, #0x44]
	bfi	r2, r0, #16, #5
	store	r2, r5, 0x44
	bx	lr

.Lenter:
	push	{lr}
	ldr	r2, =0xf40401e1
	store	r2, r5, 4
	delay	100
	pop	{lr}
.Lcheck_sr:
	push	{lr}
	mov	r0, #1
	bl	.Lwindow
	cmp	r0, #0
	reject	ne, .Lreset
	match	r5, 4, 0xf40401e1, .Lreset
	bl	.Lsilent
	cmp	r0, #0
	reject	ne, .Lreset
	pop	{pc}

.Lexit:
	push	{lr}
	ldr	r2, =0xf00401e1
	store	r2, r5, 4
	delay	100
	mov	r0, #0
	bl	.Lwindow
	cmp	r0, #0
	reject	ne, .Lreset
	match	r5, 4, 0xf00401e1, .Lreset
	bl	.Lsilent
	cmp	r0, #0
	reject	ne, .Lreset
	pop	{pc}

	/* r3 = target. No DRAMC access from MEMPLL_PD to PLL_CON2 restore. */
.Lclock:
	push	{lr}
	match	r4, 0x60, 0x100, .Lreset
	match	r5, 4, 0xf40401e1, .Lreset
	match	r5, 0xe4, 0xa2, .Lreset
	match16	0x048, 0, .Lreset
	match16	0x200, 0x1310, .Lreset
	mov	r0, #0x40
	strh	r0, [r6, #0x48]		@ MEMPLL software control
	dsb	sy
	delay	200
	match16	0x048, 0x40, .Lreset
	add	r12, r6, #0x200
	movw	r0, #0x1311
	strh	r0, [r12]
	dsb	sy
	delay	200
	match16	0x200, 0x1311, .Lreset
	add	r12, r6, #0x100
	strh	r3, [r12, #0x20]
	dsb	sy
	delay	240
	ldrh	r0, [r12, #0x20]
	uxth	r1, r3
	cmp	r0, r1
	reject	ne, .Lreset
	match16	0x124, 0x16, .Lreset
	add	r12, r6, #0x200
	movw	r0, #0x1310
	strh	r0, [r12]
	dsb	sy
	delay	500
	match16	0x200, 0x1310, .Lreset
	mov	r0, #0
	strh	r0, [r6, #0x48]
	dsb	sy
	delay	500
	match16	0x048, 0, .Lreset
	match16	0x200, 0x1310, .Lreset
	mov	r8, r3
	pop	{pc}

	/* A dead GPT must not strand the CPU with EMI isolated. Allow
	 * 4096 consecutive reads with no progress. Z reports a stall.
	 */
.Ldelay:
	push	{r3, r12}
	ldr	r1, [r7]
	mov	r12, r1
	mov	r3, #4096
1:	ldr	r2, [r7]
	cmp	r2, r12
	movne	r12, r2
	movne	r3, #4096
	subseq	r3, r3, #1
	beq	2f
	sub	r2, r2, r1
	cmp	r2, r0
	blo	1b
2:	cmp	r3, #0
	pop	{r3, r12}
	bx	lr

	/* Compare independent reads in the same time domain. REFCLK runs
	 * at twice the GPT rate. Subtract the sum of the two surrounding
	 * timestamps to get its offset from GPT, modulo 2^32.
	 */
	.macro	reference offset
	ldr	r2, [r7]
	ldr	r0, [r5, #0x2b4]
	ldr	r1, [r7]
	add	r2, r2, r1
	sub	\offset, r0, r2
	.endm

	/* Require two offsets within eight ticks at each end of the window.
	 * On disagreement a third read must agree with one of them. Return
	 * the last real sample (r0), its adjacent refresh count (r1) and
	 * timestamp (r2). HI means no agreement. A persistent step still
	 * fails the independent 10 ms comparison.
	 */
.Lreference:
	push	{r3, r4, r8, r12, lr}
	reference r3
	reference r4
	ldr	r8, [r5, #0x2b8]
	sub	r1, r3, r4
	add	r1, r1, #8
	cmp	r1, #16
	bls	.Lsampled
	reference r12
	ldr	r8, [r5, #0x2b8]
	sub	r3, r3, r12
	sub	r4, r4, r12
#ifdef CONFIG_MTK_MT8377_DRAMC_KUNIT_TEST
	ldr	r1, =(MT8377_SRAM_BASE + 0x50)
	str	r3, [r1]
	str	r4, [r1, #4]
	ldr	r12, [sp, #36]		@ r8 saved by .Lwindow
	lsr	r12, r12, #16
	str	r12, [r1, #8]
	str	r11, [r1, #12]
#endif
	add	r1, r3, #8
	cmp	r1, #16
	addhi	r1, r4, #8
	cmphi	r1, #16
.Lsampled:
	mov	r1, r8
	pop	{r3, r4, r8, r12, pc}

	/* Verify more than the request bit. Require a live 26 MHz
	 * reference, idle and EMI deltas at the actual AXI rate, and either
	 * no external refresh or a restored 124-reference-tick period.
	 */
.Lwindow:
	push	{r4-r11, lr}
	mov	r11, r0
	ldr	r9, [r7]
	ldr	r12, [r4, #0x408]
	ldr	r6, [r5, #0x2b0]
	bl	.Lreference
	reject	hi, .Linvalid
	mov	r3, r0
	mov	r10, r1
	mov	r8, r2
	delay	10000, .Linvalid
	ldr	r0, [r7]
	sub	r9, r0, r9
	ldr	r0, [r4, #0x408]
	sub	r12, r0, r12
	ldr	r0, [r5, #0x2b0]
	sub	r6, r0, r6
	bl	.Lreference
	reject	hi, .Linvalid
	sub	r3, r0, r3
	sub	r10, r1, r10
	sub	r2, r2, r8
	ldr	r8, [sp, #16]
	lsr	r8, r8, #16
	match	r4, 0x400, 1, .Linvalid
	ldr	r0, =130000
	sub	r0, r9, r0
	cmp	r0, #256
	reject	hi, .Linvalid
	ldr	r0, =260000
	sub	r0, r2, r0
	cmp	r0, #512
	reject	hi, .Linvalid
	sub	r0, r3, r2
	add	r0, r0, #16
	cmp	r0, #32
	reject	hi, .Linvalid
	mov	r0, #78			@ 13 MHz * 6
	mul	r1, r12, r0
	mls	r1, r9, r8, r1
	add	r1, r1, #(78 * 128)
	cmp	r1, #(78 * 256)
	reject	hi, .Linvalid
	cmp	r11, #0
	beq	.Lrefresh
	cmp	r10, #0
	reject	ne, .Linvalid
	sub	r0, r12, r6
	add	r0, r0, #128
	cmp	r0, #256
	reject	hi, .Linvalid
	b	.Lvalid
.Lrefresh:
	cmp	r6, r12
	reject	hs, .Linvalid
	cmp	r10, #2000
	reject	lo, .Linvalid
	mov	r0, #124
	mls	r1, r10, r0, r3
	add	r1, r1, #124
	cmp	r1, #248
	reject	hi, .Linvalid
.Lvalid:
	mov	r0, #0
	pop	{r4-r11, pc}
.Linvalid:
#ifdef CONFIG_MTK_MT8377_DRAMC_KUNIT_TEST
	/* r3, r6, r8-r12 are refclk, idle, MHz, ticks, refresh, SR, AXI. */
	mov	r5, r2			@ local REFCLK interval
	ldr	r2, =(MT8377_SRAM_BASE + 0x60)
	stm	r2, {r0-r12, lr}
	ldr	r0, [sp, #32]		@ caller of .Lwindow
	str	r0, [r2, #56]
#endif
	mov	r0, #1
	pop	{r4-r11, pc}

	/* Never fetch from unconfirmed DRAM. Use the same legacy system
	 * reset sequence as mtk_wdt_restart(), entirely from SRAM.
	 */
.Lreset:
	cpsid	aif
#ifdef CONFIG_MTK_MT8377_DRAMC_KUNIT_TEST
	ldr	sp, =(MT8377_SRAM_BASE + 0xa0)
	stm	sp, {r0-r12, lr}
	mrs	r0, cpsr
	str	r0, [sp, #56]
	movw	r0, #0xdead
	str	r0, [sp, #60]
	dsb	sy
#endif
	@ Exception modes have banked SPs.
	ldr	sp, =(MT8377_SRAM_BASE + MT8377_SRAM_SIZE)
	ldr	r7, =0xc1002048
	ldr	r4, =0xc0000000
	movw	r0, #0x1971
	strh	r0, [r4, #8]
	ldrh	r0, [r4]
	bic	r0, r0, #9
	movw	r1, #0x2214
	orr	r0, r0, r1
	strh	r0, [r4]
	dsb	sy
	/* Even a stalled GPT must reach SWRST. */
	ldr	r0, =(110 * 13)
	bl	.Ldelay
1:	movw	r0, #0x1209
	strh	r0, [r4, #0x14]
	dsb	sy
	ldr	r0, =(5000 * 13)
	bl	.Ldelay
	b	1b
	.ltorg
	.globl	mt8377_ddr_sram_end
mt8377_ddr_sram_end:
	.section .note.GNU-stack, "", %progbits
