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
 * ARM processor init
 */

#include <mach/mach_types.h>
#include <arm/pmap.h>
#include <arm/cpu_data.h>
#include <pexpert/arm/boot.h>
#include <pexpert/arm/protos.h>
#include <arm/armops.h>
#include <arm/misc_protos.h>
#include <kern/startup.h>
#include "proc_reg.h"
#include <arm/dbg_fb.h>

int debug_task;

volatile uint8_t *dbg_fb_base;
uint32_t dbg_fb_stride, dbg_fb_bpp, dbg_fb_width, dbg_fb_height;

/**
 * dbg_fb_set
 *
 * Point the dbg_mark() checkpoints at a framebuffer (base 0 turns them off).
 * Depth is in bits per pixel; only 16, 24 and 32 are drawn.
 */
void dbg_fb_set(uintptr_t base, uint32_t stride, uint32_t width,
                uint32_t height, uint32_t depth)
{
    uint32_t bpp = (depth & 0xFF) / 8;

    dbg_fb_base = NULL;
    if (!base || bpp < 2 || bpp > 4 || stride < width * bpp)
        return;
    dbg_fb_stride = stride;
    dbg_fb_bpp = bpp;
    dbg_fb_width = width;
    dbg_fb_height = height;
    dbg_fb_base = (volatile uint8_t *)base;
}

volatile uint32_t *dbg_tlm;

#define TLM_MAGIC       0x4D4C5458u     /* "XTLM": the loader's block */
#define TLM_K_MAGIC     0x4E52454Bu     /* "KERN" */
#define TLM_REC         0x100u
#define TLM_RING        0x1000u
#define TLM_RING_SIZE   0x40000u
#define TLM_SPAN        0x81000u        /* the loader's exception catcher follows the block */
#define TLM_EVEC_MAGIC  0x43455658u     /* "XVEC" at catcher + 0x20 */
#define TLM_TEST_MAGIC  0x54534554u     /* "TEST": self-test request ... */
#define TLM_PASS_MAGIC  0x53534150u     /* ... "PASS": the catcher's answer */
/* Header words +0x20..+0x2C (this boot only; the stub clears them): spin test. */
#define TLM_H_NSUB      (0x20u / 4)     /* sub-checkpoints written this boot */
#define TLM_H_CYC_ENTRY (0x24u / 4)     /* PMCCNTR (cycles / 64) as the trampoline enters XNU */
#define TLM_H_CYC_KERN  (0x28u / 4)     /* PMCCNTR at attach */
#define TLM_H_CYC_LAST  (0x2Cu / 4)     /* PMCCNTR at the last sub-checkpoint */

static inline uint32_t dbg_pmccntr(void)
{
    uint32_t v;
    __asm__ volatile("mrc p15, 0, %0, c9, c13, 0" : "=r"(v));
    return v;
}

uint32_t dbg_tlm_vbar;                  /* catcher in use as VBAR, or 0 */

/*
 * Use the loader's telemetry block from tlm=<hex PA> in the command line if
 * locore.s mapped it: identity, within 6 MB of the framebuffer's section and
 * outside the kernel window.
 */
/* Whether the boot command line holds the word w (whole word, space separated). */
static int dbg_cmdline_has(const char *cmdline, const char *w)
{
    uint32_t i, j;

    for (i = 0; i < BOOT_LINE_LENGTH && cmdline[i]; i++) {
        if (i && cmdline[i - 1] != ' ')
            continue;
        for (j = 0; w[j] && i + j < BOOT_LINE_LENGTH && cmdline[i + j] == w[j]; j++)
            ;
        if (!w[j] && (i + j >= BOOT_LINE_LENGTH || cmdline[i + j] == ' ' || !cmdline[i + j]))
            return 1;
    }
    return 0;
}

void dbg_tlm_attach(const char *cmdline, uintptr_t fb, uintptr_t virt, uint32_t memsize)
{
    uintptr_t pa = 0;
    uint32_t sec, i;
    volatile uint32_t *blk;

    dbg_tlm = NULL;
    for (i = 0; cmdline[i] && i < BOOT_LINE_LENGTH - 6; i++) {
        if ((i == 0 || cmdline[i - 1] == ' ') && cmdline[i] == 't' && cmdline[i + 1] == 'l' &&
            cmdline[i + 2] == 'm' && cmdline[i + 3] == '=' && cmdline[i + 4] == '0' &&
            (cmdline[i + 5] == 'x' || cmdline[i + 5] == 'X')) {
            for (i += 6; i < BOOT_LINE_LENGTH; i++) {
                char c = cmdline[i];
                uint32_t d = (c >= '0' && c <= '9') ? c - '0' :
                             (c >= 'a' && c <= 'f') ? c - 'a' + 10 :
                             (c >= 'A' && c <= 'F') ? c - 'A' + 10 : 16;
                if (d > 15)
                    break;
                pa = (pa << 4) | d;
            }
            break;
        }
    }
    if (!pa || (pa & 0xFFF) || !fb)
        return;
    sec = pa >> 20;
    if (sec - (fb >> 20) >= 6 || ((sec >= (virt >> 20)) && (sec < ((virt + memsize) >> 20))))
        return;
    blk = (volatile uint32_t *)pa;
    if (blk[0] != TLM_MAGIC)
        return;
    dbg_tlm = blk + TLM_REC / 4;
    dbg_tlm[DBG_TLM_K_POS] = 0;
    dbg_tlm[DBG_TLM_K_MAGIC] = TLM_K_MAGIC;
    blk[TLM_H_CYC_KERN] = dbg_pmccntr();
    dbg_tlm_sub(0x11);
    if (dbg_cmdline_has(cmdline, "-tlmnovbar")) {     /* A/B test: keep XNU's own vectors */
        dbg_tlm_sub(0x15);
        return;
    }

    /*
     * locore.s pointed VBAR at XNU's vectors, whose handlers need state set
     * up later in arm_init: until arm_vm_init use the loader's catcher, which
     * records the fault in the block (same identity-mapped section).
     */
    if (((pa + TLM_SPAN) >> 20) == sec &&
        ((volatile uint32_t *)(pa + TLM_SPAN))[8] == TLM_EVEC_MAGIC) {
        dbg_tlm_vbar = pa + TLM_SPAN;
        __asm__ volatile("mcr p15, 0, %0, c12, c0, 0\n\tisb" :: "r"(dbg_tlm_vbar) : "memory");
        dbg_tlm_sub(0x12);
        /*
         * Self-test with the MMU on: an undefined instruction (UND mode, its
         * own sp, so nothing of ours is touched); the catcher answers PASS
         * and returns after it. A hang here means it cannot run.
         */
        dbg_tlm[DBG_TLM_K_TEST] = TLM_TEST_MAGIC;
        __asm__ volatile("dsb\n\tudf #0xfe" ::: "memory", "cc");
        if (dbg_tlm[DBG_TLM_K_TEST] == TLM_PASS_MAGIC)
            dbg_tlm_sub(0x13);
    }
}

/* Last sub-checkpoint reached (decoder: K_SUBS). */
void dbg_tlm_sub(uint32_t n)
{
    volatile uint32_t *r = dbg_tlm;

    if (r) {
        volatile uint32_t *h = r - TLM_REC / 4;

        r[DBG_TLM_K_SUB] = n;
        h[TLM_H_CYC_LAST] = dbg_pmccntr();      /* when (decoder: clock) */
        h[TLM_H_NSUB]++;
        __asm__ volatile("dsb" ::: "memory");
    }
}

void dbg_tlm_putc(char c)
{
    volatile uint32_t *r = dbg_tlm;
    uint32_t p;

    if (!r)
        return;
    dbg_tlm_sub(0x31);
    p = r[DBG_TLM_K_POS];
    ((volatile char *)r - TLM_REC + TLM_RING)[p % TLM_RING_SIZE] = c;
    dbg_tlm_sub(0x32);
    r[DBG_TLM_K_POS] = p + 1;
    dbg_tlm_sub(0x33);
}

extern uint8_t *irqstack;

extern int disableConsoleOutput, serialmode;

/**
 * arm_processor_identify
 *
 * Print out information about the currently executing processor.
 */
void arm_processor_identify(void)
{
    get_cachetype_cp15();
    identify_arm_cpu();
}

/**
 * arm_init
 *
 * Initialize the core ARM subsystems, this routine is called from the
 * boot loader. A basic identity mapping is created in __start, however,
 * arm_vm_init will create new mappings.
 */
void arm_init(boot_args * args)
{
    cpu_data_t *bootProcessorData;
    processor_t bootProcessor;
    uint32_t baMaxMem;
    uint64_t maxMem;
    thread_t thread;

    /*
     * We are in. Boot checkpoints go to the loader's framebuffer, which
     * locore.s identity-maps until arm_vm_init() replaces its page table.
     */
    dbg_fb_set(args->Video.v_baseAddr, args->Video.v_rowBytes,
               args->Video.v_width, args->Video.v_height, args->Video.v_depth);
    dbg_tlm_attach(args->CommandLine, args->Video.v_baseAddr, args->virtBase, args->memSize);
    PE_early_puts("arm_init: starting up\n");
    dbg_mark(1);

    /*
     * arm_init is only called on processor #0, the others will enter using arm_slave_init. 
     */
    bootProcessor = cpu_processor_alloc(TRUE);
    if (!bootProcessor) {
        panic("cpu_processor_alloc failed\n");
    }

    /*
     * Pin the processor information to CPU #0. 
     */
    PE_early_puts("arm_init: calling cpu_bootstrap\n");
    cpu_bootstrap();
    dbg_mark(2);

    /*
     * Initialize core processor data. 
     */
    bootProcessorData = current_cpu_datap();

    bootProcessorData->cpu_number = 0;
    bootProcessorData->cpu_active_stack = (vm_offset_t)&irqstack;
    bootProcessorData->cpu_phys_number = 0;
    bootProcessorData->cpu_preemption_level = 1;
    bootProcessorData->cpu_interrupt_level = 0;
    bootProcessorData->cpu_running = 1;
    bootProcessorData->cpu_pending_ast = AST_NONE;

    /*
     * Initialize the core thread subsystem (This sets up a template
     * which will then be used to initialize the rest of the thread
     * system later.)
     *
     * Additionally, this also sets the current kernel thread register
     * to our bootstrap thread.
     */
    PE_early_puts("arm_init: calling thread_bootstrap\n");
    thread_bootstrap();
    dbg_mark(3);

    /*
     * CPU initialization. 
     */
    PE_early_puts("arm_init: calling cpu_init\n");
    cpu_init();
    dbg_mark(4);

    /*
     * Mach processor bootstrap. 
     */
    PE_early_puts("arm_init: calling processor_bootstrap\n");
    processor_bootstrap();
    dbg_mark(5);

    /*
     * Initialize the ARM platform expert. 
     */
    PE_early_puts("arm_init: calling PE_init_platform\n");
    PE_init_platform(FALSE, (void *) args);

    /*
     * Initialize kprintf, but no VM is running yet. 
     */
    dbg_mark(6);
    PE_init_kprintf(FALSE);
    dbg_mark(7);

    /*
     * Set maximum memory size based on boot-args. 
     */
    if (!PE_parse_boot_argn("maxmem", &baMaxMem, sizeof(baMaxMem)))
        maxMem = 0;
    else
        maxMem = (uint64_t) baMaxMem *(1024 * 1024);

    /*
     * After this, we'll no longer be using physical mappings created by the bootloader. 
     */
    arm_vm_init(maxMem, args);
    dbg_mark(8);

    /*
     * Kernel early bootstrap. 
     */
    kernel_early_bootstrap();
    dbg_mark(9);

    /*
     * PE platform init. 
     */
    PE_init_platform(TRUE, (void *) args);
    dbg_mark(10);

    /*
     * Enable I+D cache. 
     */
    char tempbuf[16];

    if (PE_parse_boot_argn("-no-cache", tempbuf, sizeof(tempbuf))) {
        kprintf("cache: No caching enabled (I+D).\n");
    } else {
        kprintf("cache: initializing i+dcache ... ");
        cache_initialize();
        kprintf("done\n");
    }

    /*
     * Specify serial mode. 
     */
    dbg_mark(11);
    serialmode = 0;
    if (PE_parse_boot_argn("serial", &serialmode, sizeof(serialmode))) {
        /*
         * We want a serial keyboard and/or console 
         */
        kprintf("Serial mode specified: %08X\n", serialmode);
    }

    if (serialmode & 1) {
        (void) switch_to_serial_console();
        disableConsoleOutput = FALSE;   /* Allow printfs to happen */
    }

    /*
     * Start system timers.
     */
    thread = current_thread();
    thread->machine.preempt_count = 1;
    thread->machine.cpu_data = cpu_datap(cpu_number());
    thread->kernel_stack = (vm_offset_t)irqstack;
    timer_start(&thread->system_timer, mach_absolute_time());
    dbg_mark(12);

    /*
     * Processor identification.
     */
    arm_processor_identify();
    dbg_mark(13);

    /*
     * VFP/float initialization. 
     */
    init_vfp();
    dbg_mark(14);

    /*
     * Machine startup. 
     */
    dbg_mark(15);
    machine_startup();

    /*
     * If we return, something very bad is happening. 
     */
    panic("20:02:14 <DHowett> wwwwwwwat is HAAAAAAAPPENING\n");

    /*
     * Last chance. 
     */
    while (1) ;
}
