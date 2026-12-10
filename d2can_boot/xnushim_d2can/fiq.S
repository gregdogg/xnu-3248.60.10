/*
 * MSM8960 (SGH-I747M / d2can) tbd FIQ handler & Krait QGIC / KPSS DGT timebase.
 * Banked GICv1: GICD = 0x02000000, GICC = 0x02002000.
 * KPSS TMR (0x0200A000): DGT_MATCH_VAL (+0x20), DGT_COUNT_VAL (+0x24), PPI 2 = ID 18.
 */
	.syntax unified
	.arm
	.global exy_fiq
exy_fiq:
	mrc	p15, 0, r9, c0, c0, 5	@ MPIDR
	and	r9, r9, #3		@ cpu_id (0..3)
	ldr	sp, =gicc
	ldr	sp, [sp]
	ldr	r12, [sp, #0x0c]	@ GICC_IAR
	ubfx	sp, r12, #0, #10
	cmp	sp, #18			@ PPI 2 (ID 18) = KPSS DGT match
	bne	4f
	mvn	sp, #0			@ Push DGT_MATCH_VAL far ahead to deassert level PPI 2
	str	sp, [r10, #0x20]
	dsb
4:
	ldr	sp, =gicc
	ldr	sp, [sp]
	str	r12, [sp, #0x10]	@ GICC_EOIR
	ubfx	sp, r12, #0, #10	@ Re-raise SGI if IPI acked in FIQ
	cmp	sp, #16
	bhs	2f
	mov	r12, #1
	lsl	r12, r12, r9
	orr	sp, sp, r12, lsl #16
	orr	sp, sp, #0x8000		@ NSATT = 1 (group 1 IRQ)
	ldr	r12, =gicd
	ldr	r12, [r12]
	dsb
	str	sp, [r12, #0xf00]
2:
	ldr	sp, =exy_fiq_sample
	add	r12, sp, r9, lsl #2
	ldr	r12, [r12, #16]
	add	r12, r12, #1
	add	sp, sp, r9, lsl #2
	str	r12, [sp, #16]
	cmp	r9, #0
	bne	3f
	ldr	sp, =exy_fiq_sample
	str	lr, [sp]
	ldr	r12, [sp, #4]
	add	r12, r12, #1
	str	r12, [sp, #4]
	ldr	r12, [r10, #0x24]	@ DGT_COUNT_VAL
	str	r12, [sp, #8]
	mrs	r12, spsr
	str	r12, [sp, #12]
3:
	mrs	r12, spsr
	tst	r12, #0x80		@ IRQs masked? Defer tick via self-IPI
	beq	1f
	ldr	r12, [r8, #0x30]
	tst	r12, #0x80000000
	beq	1f
	ldr	r12, =gicd
	ldr	r12, [r12]
	mov	sp, #1
	lsl	sp, sp, r9
	lsl	sp, sp, #16
	orr	sp, sp, #0x8000
	dsb
	str	sp, [r12, #0xf00]
1:
	mvn	sp, #0
	str	sp, [r8, #0x70]
	ldr	r9, =exy_fiq
	ldr	pc, =0x800c6c4c		@ generic fleh_fiq
	.ltorg

/* 64-bit monotonic timebase from 32-bit DGT_COUNT_VAL (r12 = kpss_tmr VA) */
	.global	exy_get_timebase
exy_get_timebase:
	ldr	r12, [r3, #0x84]
	ldr	r0, [r12, #0x24]	@ DGT_COUNT_VAL (32-bit)
	ldr	r2, =dgt_wrap_state
	ldrd	r2, r3, [r2]		@ r2 = last_lo, r3 = hi_count
	cmp	r0, r2
	addlo	r3, r3, #1
	mov	r1, r3
	ldr	r2, [r3, #0x50]
	adds	r0, r0, r2
	ldr	r2, [r3, #0x54]
	adc	r1, r1, r2
	bx	lr

	.global	exy_get_decrementer
exy_get_decrementer:
	ldr	r12, [r3, #0x84]
	ldr	r0, [r12, #0x24]
	ldr	r2, =dgt_wrap_state
	ldrd	r2, r3, [r2]
	cmp	r0, r2
	addlo	r3, r3, #1
	mov	r1, r3
	ldrh	r12, [r3, #0]
	and	r12, r12, #3
	ldr	r2, =exy_deadline
	add	r12, r2, r12, lsl #3
	ldrd	r2, r3, [r12]
	subs	r0, r2, r0
	sbcs	r1, r3, r1
	movlt	r0, #0
	bxlt	lr
	cmp	r1, #0
	cmpeq	r0, #0x80000000
	mvnhs	r0, #0x80000000
	bx	lr
	.ltorg

	.global	exy_smp_entry
exy_smp_entry:
	b	.

	.data
	.balign	8
	.global	dgt_wrap_state
dgt_wrap_state:
	.word	0, 0
	.balign	32
	.global	exy_fiq_sample
exy_fiq_sample:
	.word	0, 0, 0, 0, 0, 0, 0, 0
	.space	64
	.space	68
