/*
 * Copyright 2013, winocm. <winocm@icloud.com>
 * All rights reserved.
 * 
 * Redistribution and use in source and binary forms, with or without modification,
 * are permitted provided that the following conditions are met:
 * 
 *   Redistributions of source code must retain the above copyright notice, this
 *   list of conditions and the following disclaimer.
 * 
 *   Redistributions in binary form must reproduce the above copyright notice, this
 *   list of conditions and the following disclaimer in the documentation and/or
 *   other materials provided with the distribution.
 * 
 *   If you are going to use this software in any form that does not involve
 *   releasing the source to this project or improving it, let me know beforehand.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND
 * ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
 * WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR
 * ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
 * (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 * LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON
 * ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
 * SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */
/*
 * ARM system startup
 */

#include <arm/arch.h>
#include <arm/asm_help.h>
#include <assym.s>
#include <mach/arm/asm.h>
#include <arm/PlatformConfigs.h>

/*
 * During system initialization, there are two possible methods of
 * initial bootstrap.
 *
 * The old BootKit loader prepared the initial virtual memory mappings
 * for the kernel. When we boot using a shim loader, we don't get this
 * luxury, so we have to do it ourselves. Isn't that quite fun?
 *
 *  - r0 = kernel boot-args structure.
 *
 * The boot-args structure will be updated to then be virtual.
 */

EnterARM(_start)
    /* The loader may have left interrupts enabled. */
    cpsid   if

    /* If the MMU is already on (BootKit-style loader), go the quick way. */
    mrc     p15, 0, r4, c1, c0, 0
    tst     r4, #0x1
    bne     mmu_initialized

mmu_reinitialize:
    /*
     * The loader jumped here with the MMU off, so this code runs at its
     * physical address, physBase + (VA - virtBase). Build a section-mapped
     * L1 table at topOfKernelData that maps:
     *
     *  - the kernel window: virtBase .. virtBase+memSize -> physBase ..
     *  - the boot framebuffer (boot_args Video), identity, strongly ordered,
     *    so dbg_mark() works until arm_vm_init() replaces this table;
     *  - the 2 MB this code runs from, identity, for the MMU switch.
     *
     * physBase and virtBase may differ (MSM8960 d2can: 0x80300000 and
     * 0x80000000), and then the identity sections fall inside the kernel
     * window. They are written last, so they win while the MMU comes on,
     * and are put back to their window mapping once this code runs at its
     * virtual address.
     *
     * Registers: r0 boot_args (physical), r4 L1 table (physical),
     * r6 section template, r9 first identity section, r10 virtBase,
     * r11 physBase, r12 memSize.
     */

    /* Domain 0: client. */
    mov     r4, #0x1
    mcr     p15, 0, r4, c3, c0, 0
    isb     sy

    /* Invalidate TLBs and I-cache; TTBCR = 0 (TTBR0 translates everything). */
    mov     r4, #0
    mcr     p15, 0, r4, c8, c7, 0
    mcr     p15, 0, r4, c7, c5, 0
    mcr     p15, 0, r4, c2, c0, 2

    ldr     r4, [r0, #BOOT_ARGS_TOP_OF_KERNEL]
    ldr     r10, [r0, #BOOT_ARGS_VIRTBASE]
    ldr     r11, [r0, #BOOT_ARGS_PHYSBASE]

    /*
     * The window is mapped in 1 MB sections: round memSize down to 1 MB and
     * store it back so arm_vm_init() uses the same size. A zero size would
     * never end the mapping loop below.
     */
    ldr     r12, [r0, #BOOT_ARGS_MEMSIZE]
    mov     r12, r12, lsr #20
    movs    r12, r12, lsl #20
L_bad_memsize:
    beq     L_bad_memsize
    str     r12, [r0, #BOOT_ARGS_MEMSIZE]

    /* Clear the L1 table: RAM past the loaded image is not zeroed. */
    mov     r5, r4
    add     r7, r4, #0x4000
    mov     r8, #0
    mov     r9, #0
L_clear_l1:
    stmia   r5!, {r8, r9}
    cmp     r5, r7
    blo     L_clear_l1

    /* Section descriptor: cacheable, bufferable, privileged read/write. */
    mov     r6, #0xE
    orr     r6, r6, #0x400

    /* Kernel window. */
    mov     r1, r11
    mov     r7, r10, lsr #20
    add     r5, r4, r7, lsl #2
    mov     r7, r12
L_map_window:
    orr     r8, r1, r6
    str     r8, [r5], #4
    add     r1, r1, #_1MB
    subs    r7, r7, #_1MB
    bne     L_map_window

    /*
     * Boot framebuffer: identity map the 6 MB from its base, skipping any
     * section inside the window. In DRAM (0x80000000 up on MSM8960) as Normal
     * non-cacheable (TEX=001): scan-out still sees every write, and the
     * loader's exception catcher, which sits in these sections after the
     * telemetry block, can be executed (instruction fetches from Strongly-
     * ordered memory are not guaranteed). Anything below stays strongly
     * ordered, since it may be device space. Never XN (bit 4 clear).
     */
    ldr     r1, [r0, #BOOT_ARGS_VIDEO_BASE]
    movs    r1, r1, lsr #20
    beq     L_map_code
    add     r2, r1, #6
    cmp     r2, #0x1000
    movhi   r2, #0x1000
    mov     r3, r10, lsr #20
    add     r9, r3, r12, lsr #20
L_map_fb:
    cmp     r1, r3
    blo     L_map_fb_store
    cmp     r1, r9
    blo     L_map_fb_next
L_map_fb_store:
    mov     r8, r1, lsl #20
    orr     r8, r8, #0x400
    orr     r8, r8, #0x2
    cmp     r1, #0x800
    orrhs   r8, r8, #0x1000
    str     r8, [r4, r1, lsl #2]
L_map_fb_next:
    add     r1, r1, #1
    cmp     r1, r2
    blo     L_map_fb

L_map_code:
    /* Identity map the section this code runs from, and the next one. */
    mov     r9, pc, lsr #20
    add     r5, r4, r9, lsl #2
    mov     r8, r9, lsl #20
    orr     r8, r8, r6
    str     r8, [r5]
    add     r8, r8, #_1MB
    str     r8, [r5, #4]

    /* TTBR0: inner non-cacheable walks, outer write-back. */
    dsb     sy
    orr     r5, r4, #0x18
    mcr     p15, 0, r5, c2, c0, 0
    mov     r5, #0
    mcr     p15, 0, r5, c8, c7, 0
    dsb     sy
    isb     sy

    /* Start the MMU. */
    mrc     p15, 0, r3, c1, c0, 0
    orr     r3, r3, #1
    mcr     p15, 0, r3, c1, c0, 0
    isb     sy

    /* Continue at the virtual address. */
    adr     r3, start_trampoline
    sub     r3, r3, r11
    add     r3, r3, r10
    bx      r3
start_trampoline:
    /*
     * Put back the window entries that the identity sections replaced.
     * The L1 table is inside the window: write it at its virtual address.
     */
    sub     r5, r4, r11
    add     r5, r5, r10
    mov     r3, r10, lsr #20
    add     r2, r3, r12, lsr #20
    mov     r1, r9
    add     r8, r9, #2
L_fix_identity:
    cmp     r1, r3
    blo     L_fix_next
    cmp     r1, r2
    bhs     L_fix_next
    sub     r7, r1, r3
    add     r7, r11, r7, lsl #20
    orr     r7, r7, r6
    str     r7, [r5, r1, lsl #2]
L_fix_next:
    add     r1, r1, #1
    cmp     r1, r8
    blo     L_fix_identity
    dsb     sy
    mov     r1, #0
    mcr     p15, 0, r1, c8, c7, 0
    mcr     p15, 0, r1, c7, c5, 6       /* branch predictor: code moved */
    dsb     sy
    isb     sy

    /* boot_args becomes a virtual pointer. */
    sub     r0, r0, r11
    add     r0, r0, r10

#ifdef _ARM_ARCH_7
    /*
     * VBAR Note:
     * The exception vectors are mapped high also at 0xFFFF0000 for compatibility purposes.
     */

    /* Set low vectors. */
    mrc     p15, 0, r4, c1, c0, 0
    bic     r4, r4, #(1 << 13)
    mcr     p15, 0, r4, c1, c0, 0

    /* Set NS-VBAR to ExceptionVectorsBase */
    ldr     r4, =_ExceptionVectorsBase
    mcr     p15, 0, r4, c12, c0, 0

#else

    /* Now, the vectors could be mapped low. Fix that. */
    mrc     p15, 0, r4, c1, c0, 0
    orr     r4, r4, #(1 << 13)
    mcr     p15, 0, r4, c1, c0, 0

#endif

    /*
     * MMU initialization end. ------------------------------------
     */

mmu_initialized:
    ldr     r4, =_sectionOffset
    mov     r5, #0
    str     r5, [r4]
    /*
     * Zero out the frame pointer so that the kernel fp tracer
     * doesn't go farther than it needs to.
     */
    mov     r7, #0

#if __ARM_PROCESSOR_CLASS_CORTEX_A9__ && !defined(BOARD_CONFIG_MSM8960_TOUCHPAD)
    /* Enable automatic-clock gating (Cortex-A9 only; faults on Krait). */
    mrc     p15, 0, r4, c15, c0, 0
    orr     r4, r4, #1
    mcr     p15, 0, r4, c15, c0, 0
#endif
#ifdef _ARM_ARCH_7
    /* Ensure VBAR points to ExceptionVectorsBase even when MMU was pre-enabled */
    mrc     p15, 0, r4, c1, c0, 0
    bic     r4, r4, #(1 << 13)
    mcr     p15, 0, r4, c1, c0, 0
    ldr     r4, =_ExceptionVectorsBase
    mcr     p15, 0, r4, c12, c0, 0
#endif

    /* Enable unaligned memory access and caching */
#ifdef _ARM_ARCH_7
    mov     r4, #0
    mcr     p15, 0, r4, c7, c5, 6   /* BPIALL: no stale predictions once Z is set */
    dsb     sy
    isb     sy
#endif
    mrc     p15, 0, r4, c1, c0, 0
    orr     r4, r4, #(1 << 22)  /* Force unaligned accesses, fixes OMAP boot. */
    bic     r4, r4, #(1 << 1)
    orr     r4, r4, #(1 << 23)  /* Unaligned memory access */
    orr     r4, r4, #(1 << 12)  /* Enable I-cache */
#ifdef _ARM_ARCH_7
    orr     r4, r4, #(1 << 11)  /* Z: branch prediction, as Apple's and Linux's start-up code set it */
#endif
    mcr     p15, 0, r4, c1, c0, 0
#ifdef _ARM_ARCH_7
    isb     sy
#endif

    /* Invalid Data/Inst TLB */
    mov     r4, #0
    mcr     p15, 0, r4, c8, c7, 0

    /* Invalidate caches */
    mcr     p15, 0, r4, c7, c5, 0

    /* Set CONTEXIDR to 0, kernel ASID. */
    mcr     p15, 0, r4, c13, c0, 1

    /* Set up initial sp. */
    ldr     sp, =_intstack_top

    /* Boot to arm_init(boot_args); it never returns. */
    ldr     r1, =_arm_init
    bx      r1

/**
 * sleep_test
 */
EnterARM(sleep_test)
    /* Get physical base. */
    ldr     r8, [r1, #BOOT_ARGS_PHYSBASE]
    ldr     r9, [r1, #BOOT_ARGS_VIRTBASE]
    ldr     r4, [r1, #BOOT_ARGS_TOP_OF_KERNEL]

    /* Set new page tables. (kernel bootstrap page table) */
    orr     r6, r4, #0x18
    mcr     p15, 0, r6, c2, c0, 0
    mcr     p15, 0, r6, c2, c0, 1

    sub     r4, r4, r8
    add     r4, r4, r9

    /* Create boot page table entry for trampoline. */
    ldr     r10, [r1, #BOOT_ARGS_MEMSIZE]
    mov     r6, #0xE
    mov     r1, #1
    orr     r6, r6, r1, lsl#10
    add     r5, r4, r8, lsr#18
    orr     r11, r8, r6
    str     r11, [r5]

    /* Clear unified TLB */
    mov     r1, #0
    mcr     p15, 0, r1, c8, c7, 0
#ifdef _ARM_ARCH_7
    isb     sy
#endif

    /* Clear MMU-EN bit in SCTLR */
    mrc     p15, 0, r11, c1, c0, 0
    bic     r11, r11, #1
#ifdef _ARM_ARCH_7
    isb     sy
#endif

    /* Jump to physical trampoline. */
    adr     r4, sleep_tramp
    sub     r4, r4, r9
    add     r4, r4, r8
    bx      r4
sleep_tramp:
    cpsid   if, #0x13
    mcr     p15, 0, r11, c1, c0, 0
    nop
    nop
    nop
    nop
    bx      r2


/*
 * Initial stack
 */
.data
.align 4
.globl _intstack_top
.globl _intstack
_intstack:
.space (8192), 0
_intstack_top:

/*
 * ARM SMP stack.
 */
.globl _debstack_top
.globl _debstack
_debstack:
.space (8192), 0
_debstack_top:

