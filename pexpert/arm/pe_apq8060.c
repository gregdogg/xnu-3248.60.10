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
 * Copyright (c) 2008, Google Inc.
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *  * Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 *  * Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 *  * Neither the name of Google, Inc. nor the names of its contributors
 *    may be used to endorse or promote products derived from this
 *    software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT
 * OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF
 * SUCH DAMAGE.
 */

#if defined(BOARD_CONFIG_MSM8960_TOUCHPAD)

/*
 * Qualcomm MSM8960 (Krait) board support, as on the Samsung SGH-I747M (d2can).
 *
 *  - Timebase: the KPSS DGT counter, free running at 27 MHz / 4 = 6.75 MHz,
 *    extended to 64 bits in software (it wraps every 636 s).
 *    Linux msm8960 layout: DGT registers from +0x24 (MATCH, COUNT, ENABLE,
 *    CLEAR), divider at +0x34; measured on d2can by gregdogg/d2xnu.
 *  - Tick: the DGT match, re-armed 1/100 s ahead of the count, interrupt
 *    ID 17 (PPI 1) on the QGIC.
 *  - Console: the framebuffer the loader leaves scanning out (MDP4 DMA_P),
 *    passed in boot_args Video, plus a RAM log ring that survives a reset.
 *  - Reset: KPSS watchdog 0 bite.
 *
 * There is no UART on this phone, so uart_putc only logs and draws.
 */

#include <mach/mach_types.h>
#include <kern/clock.h>           /* clock_sec_t for IOPlatformExpert.h */

#include <IOKit/IOPlatformExpert.h>

#include <pexpert/pexpert.h>
#include <pexpert/arm/protos.h>
#include <pexpert/arm/boot.h>

#include <machine/machine_routines.h>

#include <vm/pmap.h>
#include <arm/pmap.h>

#include "pe_apq8060.h"

#define KPRINTF_PREFIX  "PE_MSM8960: "

#define HwReg(x) *((volatile uint32_t *)(x))

#define DGT_HZ              6750000u    /* DGT_CLK_CTL = 3: 27 MHz PXO / 4 */
#define DGT_CLK_DIV_4       3u
#define TICK_HZ             100u
#define DGT_TICK            ((DGT_HZ + TICK_HZ / 2) / TICK_HZ)
#define INT_DGT_MATCH       (GIC_PPI_START + 1)     /* ID 17 (irqs-8960.h: PPI 1) */
#define GIC_SPURIOUS        1020u

/* KPSS watchdog 0, in the same 4 KB block as the timers. */
#define WDT0_RST            0x38
#define WDT0_EN             0x40
#define WDT0_BARK_TIME      0x4C
#define WDT0_BITE_TIME      0x5C

extern void rtclock_intr(arm_saved_state_t * regs);
extern void irq_iokit_dispatch(uint32_t irq);   /* osfmk/arm/trap.c */
extern void rtc_configure(uint64_t hz);
extern void dbg_fb_set(uintptr_t base, uint32_t stride, uint32_t width,
                       uint32_t height, uint32_t depth);
extern void vcputc(int l, int u, int c);

vm_offset_t gTouchpadqGICCPUBase;
vm_offset_t gTouchPadqGICDistributerBase;
vm_offset_t gTouchPadTimerBase;

/*
 * RAM log: the same layout as the m0xnu shim's exy_log, so the same tools
 * read it from a RAM dump after a watchdog reset. The loader reports its
 * physical address (symbol _msm_log).
 */
#define MSM_LOG_MAGIC   0x474f4c58u     /* "XLOG" */
#define MSM_LOG_SIZE    0x40000u
struct {
    uint32_t magic, pos;
    char buf[MSM_LOG_SIZE];
} msm_log __attribute__((aligned(64)));

/*
 * Warm-reset telemetry: mkxnu_d2can_3248.py passes tlm=<PA> for a block in
 * a carveout that TWRP's kernel leaves alone (0x88700000 on d2can).
 * msm_log itself sits in RAM that TWRP reuses, so the console is mirrored
 * into the block's ring as well. Layout, shared with the packer:
 *   +0x0000  header: magic "XTLM", version, boot count, build id
 *   +0x0100  current boot's record; XNU owns +0x60..+0x6f
 *   +0x1000  console ring, TLM_RING_SIZE bytes
 * The mapping is uncached, so every store is already in RAM.
 */
#define TLM_MAGIC       0x4D4C5458u     /* "XTLM" */
#define TLM_VERSION     1u
#define TLM_REC         0x100u
#define TLM_RING        0x1000u
#define TLM_RING_SIZE   0x40000u
#define TLM_K_MAGIC     0x4E52454Bu     /* "KERN" */

struct tlm_kern {
    volatile uint32_t magic, stage, pos, ticks;
};
static struct tlm_kern *tlm_k;
static volatile char *tlm_ring;

/* 1 attached, 2 framebuffer, 3 interrupt controller, 4 timebase, 5 first tick */
static void tlm_stage(uint32_t n)
{
    if (tlm_k && tlm_k->stage < n)
        tlm_k->stage = n;
}

/*
 * MDP4 panel refresh. A video-mode panel scans DMA_P's buffer out by itself;
 * a command-mode one (DSI video and LCDC timing engines both off) only shows
 * a new frame when DMA_P is started, so the tick pushes one out at 25 Hz.
 */
#define MDP_BASE_PA         0x05100000
#define MDP_DMA_P_START     0x0000C
#define MDP_LCDC_EN         0xC0000
#define MDP_DSI_VIDEO_EN    0xE0000
#define MDP_KICK_TICKS      (TICK_HZ / 25)
static vm_offset_t mdp_start_reg;
static uint32_t mdp_kick_count;

static inline void mdp_kick(void)
{
    if (mdp_start_reg)
        HwReg(mdp_start_reg) = 1;
}

static boolean_t clock_initialized = FALSE;

/* Interrupts off around the 64-bit timebase update; returns the old CPSR. */
static inline uint32_t msm_irq_save(void)
{
    uint32_t cpsr;
    __asm__ volatile("mrs %0, cpsr\n\tcpsid if" : "=r"(cpsr) :: "memory");
    return cpsr;
}

static inline void msm_irq_restore(uint32_t cpsr)
{
    __asm__ volatile("msr cpsr_c, %0" :: "r"(cpsr) : "memory");
}

/* --- Timebase (DGT) ------------------------------------------------------ */

static uint32_t dgt_last, dgt_high;

uint64_t TouchPad_get_timebase(void)
{
    uint32_t cpsr, now;
    uint64_t v;

    if (!clock_initialized)
        return 0;

    cpsr = msm_irq_save();
    now = HwReg(gTouchPadTimerBase + DGT_COUNT_VAL);
    if (now < dgt_last)
        dgt_high++;
    dgt_last = now;
    v = ((uint64_t)dgt_high << 32) | now;
    msm_irq_restore(cpsr);
    return v;
}

/* --- Tick (DGT match) --------------------------------------------------- */

/*
 * The DGT is both the timebase and the tick: it never stops or resets after
 * timebase_init, and the tick re-arms DGT_MATCH_VAL relative to the count,
 * as the m0xnu shim does. The match interrupt is level triggered: moving
 * MATCH away from COUNT deasserts it.
 */
static boolean_t tick_enabled;

static inline void dgt_match_far(void)
{
    /* A full 32-bit lap (about 636 s) away. */
    HwReg(gTouchPadTimerBase + DGT_MATCH_VAL) =
        HwReg(gTouchPadTimerBase + DGT_COUNT_VAL) - 1;
}

static inline void dgt_match_arm(void)
{
    HwReg(gTouchPadTimerBase + DGT_MATCH_VAL) =
        HwReg(gTouchPadTimerBase + DGT_COUNT_VAL) + DGT_TICK;
}

/* DGT ticks until the next tick interrupt. */
uint64_t TouchPad_timer_value(void)
{
    if (!gTouchPadTimerBase)
        return 0;
    return (uint32_t)(HwReg(gTouchPadTimerBase + DGT_MATCH_VAL) -
                      HwReg(gTouchPadTimerBase + DGT_COUNT_VAL));
}

void TouchPad_timer_enabled(int enable)
{
    if (!gTouchPadTimerBase)
        return;
    /* Never touches DGT_ENABLE: that would stop the timebase. */
    dgt_match_far();
    tick_enabled = enable ? TRUE : FALSE;
    if (tick_enabled)
        dgt_match_arm();
}

void TouchPad_timebase_init(void)
{
    uint32_t a, b, spins;

    gPEClockFrequencyInfo.timebase_frequency_hz = DGT_HZ;
    rtc_configure(DGT_HZ);

    /* DGT: free running, no clear-on-match; match parked far ahead. */
    HwReg(gTouchPadTimerBase + DGT_ENABLE) = 0;
    HwReg(gTouchPadTimerBase + DGT_CLK_CTL) = DGT_CLK_DIV_4;
    HwReg(gTouchPadTimerBase + DGT_MATCH_VAL) = ~0u;
    HwReg(gTouchPadTimerBase + DGT_CLEAR) = 1;
    HwReg(gTouchPadTimerBase + DGT_ENABLE) = DGT_ENABLE_EN;

    dgt_last = HwReg(gTouchPadTimerBase + DGT_COUNT_VAL);
    dgt_high = 0;
    clock_initialized = TRUE;

    /* A stopped timebase hangs the first delay(): say so on the console. */
    a = HwReg(gTouchPadTimerBase + DGT_COUNT_VAL);
    for (spins = 0, b = a; b == a && spins < 10000000u; spins++)
        b = HwReg(gTouchPadTimerBase + DGT_COUNT_VAL);
    if (b == a)
        kprintf(KPRINTF_PREFIX "DGT counter at %p is not counting\n",
                (void *)(gTouchPadTimerBase + DGT_COUNT_VAL));

    /* Periodic tick; the interrupt is delivered once interrupts are enabled. */
    TouchPad_timer_enabled(TRUE);
    HwReg(gTouchPadqGICDistributerBase + GIC_DIST_ENABLE_SET + (INT_DGT_MATCH / 32) * 4) =
        1u << (INT_DGT_MATCH % 32);

    tlm_stage(4);
    kprintf(KPRINTF_PREFIX "timebase %u Hz (DGT +0x%x), tick %u Hz (DGT match, irq %u)\n",
            DGT_HZ, MSM_DGT_BASE, TICK_HZ, INT_DGT_MATCH);
}

/* --- Interrupts (QGIC) --------------------------------------------------- */

static void qgic_dist_init(void)
{
    vm_offset_t d = gTouchPadqGICDistributerBase;
    uint32_t i, num_irq, cpumask = 0x01010101u;

    HwReg(d + GIC_DIST_CTRL) = 0;

    num_irq = ((HwReg(d + GIC_DIST_CTR) & 0x1f) + 1) * 32;

    /* SPIs edge triggered (2 config bits each, 16 per word). PPIs keep
     * their reset configuration: the DGT match PPI is level triggered. */
    for (i = 32; i < num_irq; i += 16)
        HwReg(d + GIC_DIST_CONFIG + i / 4) = 0xffffffff;

    /* Every SPI to CPU 0. */
    for (i = 32; i < num_irq; i += 4)
        HwReg(d + GIC_DIST_TARGET + i) = cpumask;

    /* One priority for everything. */
    for (i = 0; i < num_irq; i += 4)
        HwReg(d + GIC_DIST_PRI + i) = 0xa0a0a0a0;

    /* All off and not pending, then SGIs on. */
    for (i = 0; i < num_irq; i += 32) {
        HwReg(d + GIC_DIST_ENABLE_CLEAR + i / 8) = 0xffffffff;
        HwReg(d + GIC_DIST_PENDING_CLEAR + i / 8) = 0xffffffff;
    }
    HwReg(d + GIC_DIST_ENABLE_SET) = 0xffff;

    HwReg(d + GIC_DIST_CTRL) = 0x1;
}

static void qgic_cpu_init(void)
{
    HwReg(gTouchpadqGICCPUBase + GIC_CPU_PRIMASK) = 0xf0;
    HwReg(gTouchpadqGICCPUBase + GIC_CPU_CTRL) = 0x1;
}

void TouchPad_interrupt_init(void)
{
    assert(gTouchPadqGICDistributerBase && gTouchpadqGICCPUBase);
    qgic_dist_init();
    qgic_cpu_init();
    tlm_stage(3);
}

void TouchPad_handle_interrupt(void *context)
{
    uint32_t iar = HwReg(gTouchpadqGICCPUBase + GIC_CPU_INTACK);
    uint32_t irq_no = iar & 0x3ff;

    if (irq_no >= GIC_SPURIOUS)
        return;

    if (irq_no == INT_DGT_MATCH) {
        /* Deassert the level interrupt before EOI, then re-arm. */
        dgt_match_far();
        if (tick_enabled)
            dgt_match_arm();
        /* Pet the watchdog in case the loader left it running. */
        HwReg(gTouchPadTimerBase + WDT0_RST) = 1;
        if (tlm_k) {
            tlm_k->ticks++;
            tlm_stage(5);
        }
        if (mdp_start_reg && ++mdp_kick_count >= MDP_KICK_TICKS) {
            mdp_kick_count = 0;
            mdp_kick();
        }
        (void) TouchPad_get_timebase();         /* keeps the DGT wrap count */
        rtclock_intr((arm_saved_state_t *) context);
    } else if (irq_no >= GIC_PPI_START) {
        irq_iokit_dispatch(irq_no);
    }
    /* SGIs (IPIs): uniprocessor, nothing to do. */

    HwReg(gTouchpadqGICCPUBase + GIC_CPU_EOI) = iar;
}

/* --- Console ------------------------------------------------------------- */

static void msm_log_putc(char c)
{
    uint32_t p = msm_log.pos;

    msm_log.buf[p % MSM_LOG_SIZE] = c;
    msm_log.pos = p + 1;
    msm_log.magic = MSM_LOG_MAGIC;
    if (tlm_ring) {
        p = tlm_k->pos;
        tlm_ring[p % TLM_RING_SIZE] = c;
        tlm_k->pos = p + 1;
    }
}

/* Attach to the loader's telemetry block and replay what is logged so far. */
static void tlm_attach(void)
{
    uint32_t pa = 0, i, n;
    vm_offset_t va;

    if (!PE_parse_boot_argn("tlm", &pa, sizeof(pa)) || !pa || (pa & PAGE_MASK))
        return;
    va = ml_io_map(pa, TLM_RING + TLM_RING_SIZE);
    if (!va || *(volatile uint32_t *)va != TLM_MAGIC ||
        *(volatile uint32_t *)(va + 4) != TLM_VERSION)
        return;
    tlm_k = (struct tlm_kern *)(va + TLM_REC + 0x60);
    tlm_k->ticks = 0;
    tlm_k->stage = 0;
    if (tlm_k->magic != TLM_K_MAGIC) {
        /* arm_init could not reach the block: start the ring with msm_log. */
        n = msm_log.pos < MSM_LOG_SIZE ? msm_log.pos : MSM_LOG_SIZE;
        for (i = msm_log.pos - n; i != msm_log.pos; i++)
            ((volatile char *)(va + TLM_RING))[(i - (msm_log.pos - n)) % TLM_RING_SIZE] =
                msm_log.buf[i % MSM_LOG_SIZE];
        tlm_k->pos = n;
    }   /* else: carry on after arm_init's early console text */
    tlm_k->magic = TLM_K_MAGIC;
    tlm_ring = (volatile char *)(va + TLM_RING);
    {
        /* arm_init's checkpoints and PE_early_puts() resume here. */
        extern volatile uint32_t *dbg_tlm;
        dbg_tlm = (volatile uint32_t *)(va + TLM_REC);
    }
    tlm_stage(1);
    kprintf(KPRINTF_PREFIX "telemetry at PA 0x%x, console mirrored\n", pa);
}

/* Clean the log to RAM, so a RAM dump after a watchdog reset can read it. */
static void msm_log_flush(void)
{
    uintptr_t p = (uintptr_t)&msm_log, end = p + sizeof(msm_log);

    for (p &= ~31u; p < end; p += 32)
        __asm__ volatile("mcr p15, 0, %0, c7, c10, 1" :: "r"(p) : "memory");
    __asm__ volatile("dsb" ::: "memory");
}

void TouchPad_putc(char c)
{
    msm_log_putc(c);
    if (c == '\n')
        vcputc(0, 0, '\r');
    vcputc(0, 0, c);
    /* No tick before the timebase is up or with interrupts off (panic): refresh per line. */
    if (c == '\n' && mdp_start_reg && (!clock_initialized || !ml_get_interrupts_enabled()))
        mdp_kick();
}

int TouchPad_getc(void)
{
    return -1;          /* no UART */
}

void TouchPad_uart_init(void)
{
    gTouchPadqGICDistributerBase = ml_io_map(MSM_GIC_DIST_BASE, PAGE_SIZE);
    gTouchpadqGICCPUBase = ml_io_map(MSM_GIC_CPU_BASE, PAGE_SIZE);
    gTouchPadTimerBase = ml_io_map(MSM_TMR_BASE, PAGE_SIZE);
    if (!tlm_k)
        tlm_attach();
}

/*
 * The loader passes the framebuffer it leaves scanning out (MDP4 DMA_P on
 * d2can) as a physical address in boot_args Video; map it uncached, since
 * the display controller reads RAM directly.
 */
void TouchPad_framebuffer_init(void)
{
    char tempbuf[16];
    vm_offset_t pa = PE_state.video.v_baseAddr, va;
    uint32_t depth = PE_state.video.v_depth & 0xFF;
    vm_size_t size = (vm_size_t)PE_state.video.v_rowBytes * PE_state.video.v_height;

    if (!pa || !size || (depth != 16 && depth != 24 && depth != 32) ||
        PE_state.video.v_rowBytes < PE_state.video.v_width * (depth / 8)) {
        kprintf(KPRINTF_PREFIX "no usable boot framebuffer (base 0x%lx depth %u)\n",
                (unsigned long)pa, depth);
        PE_state.video.v_baseAddr = 0;
        PE_state.video.v_depth = 0;
        return;
    }

    va = ml_io_map(trunc_page(pa), round_page(size + (pa & PAGE_MASK)));
    va += pa & PAGE_MASK;
    PE_state.video.v_baseAddr = va;
    PE_state.video.v_depth = depth;

    dbg_fb_set(va, PE_state.video.v_rowBytes, PE_state.video.v_width,
               PE_state.video.v_height, depth);

    /*
     * Opt-in (-mdp-kick, the loader's --kick): restarting DMA_P only helps a
     * command-mode panel. d2can's S6E8AA0 is a DSI video-mode panel that aboot
     * has powered off, so it would only cost a register write per tick.
     */
    if (PE_parse_boot_argn("-mdp-kick", tempbuf, sizeof(tempbuf))) {
        vm_offset_t lcdc = ml_io_map(MDP_BASE_PA + MDP_LCDC_EN, PAGE_SIZE);
        vm_offset_t dsiv = ml_io_map(MDP_BASE_PA + MDP_DSI_VIDEO_EN, PAGE_SIZE);
        if (!(HwReg(lcdc) & 1) && !(HwReg(dsiv) & 1)) {
            mdp_start_reg = ml_io_map(MDP_BASE_PA, PAGE_SIZE) + MDP_DMA_P_START;
            kprintf(KPRINTF_PREFIX "command-mode panel: DMA_P refreshed at %u Hz\n",
                    TICK_HZ / MDP_KICK_TICKS);
        }
    }

    if (PE_parse_boot_argn("-graphics-mode", tempbuf, sizeof(tempbuf)))
        initialize_screen((void *) &PE_state.video, kPEGraphicsMode);
    else
        initialize_screen((void *) &PE_state.video, kPETextMode);

    tlm_stage(2);
    kprintf(KPRINTF_PREFIX "framebuffer %lux%lu %u bpp, PA 0x%lx -> VA 0x%lx\n",
            PE_state.video.v_width, PE_state.video.v_height, depth,
            (unsigned long)pa, (unsigned long)va);
}

/* --- Reset --------------------------------------------------------------- */

int TouchPad_halt_restart(unsigned int type)
{
    switch (type) {
    case kPEHaltCPU:
    case kPERestartCPU:
    case kPEUPSDelayHaltCPU:
    case kPEPanicRestartCPU:
        break;
    default:
        return 0;
    }

    /* There is no PMIC driver to power off: halt resets too, like the shim. */
    msm_log_flush();
    if (gTouchPadTimerBase) {
        HwReg(gTouchPadTimerBase + WDT0_EN) = 0;
        HwReg(gTouchPadTimerBase + WDT0_RST) = 1;
        HwReg(gTouchPadTimerBase + WDT0_BARK_TIME) = 0x100;
        HwReg(gTouchPadTimerBase + WDT0_BITE_TIME) = 0x200;
        HwReg(gTouchPadTimerBase + WDT0_EN) = 1;
    }
    for (;;)
        __asm__ volatile("wfi");
}

void PE_init_SocSupport_TouchPad(void)
{
    gPESocDispatch.uart_getc = TouchPad_getc;
    gPESocDispatch.uart_putc = TouchPad_putc;
    gPESocDispatch.uart_init = TouchPad_uart_init;

    gPESocDispatch.interrupt_init = TouchPad_interrupt_init;
    gPESocDispatch.timebase_init = TouchPad_timebase_init;

    gPESocDispatch.get_timebase = TouchPad_get_timebase;

    gPESocDispatch.handle_interrupt = TouchPad_handle_interrupt;

    gPESocDispatch.timer_value = TouchPad_timer_value;
    gPESocDispatch.timer_enabled = TouchPad_timer_enabled;

    gPESocDispatch.framebuffer_init = TouchPad_framebuffer_init;

    TouchPad_uart_init();
    TouchPad_framebuffer_init();

    PE_halt_restart = TouchPad_halt_restart;
    PE_kputc = TouchPad_putc;
    extern boolean_t disableConsoleOutput;
    disableConsoleOutput = FALSE;
}

void PE_init_SocSupport_stub(void)
{
    PE_early_puts("PE_init_SocSupport: Initializing for Qualcomm MSM8960\n");
    PE_init_SocSupport_TouchPad();
}

#endif /* BOARD_CONFIG_MSM8960_TOUCHPAD */
