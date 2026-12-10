/*
 * Copyright (c) 2000-2007 Apple Inc. All rights reserved.
 *
 * @APPLE_OSREFERENCE_LICENSE_HEADER_START@
 * 
 * This file contains Original Code and/or Modifications of Original Code
 * as defined in and that are subject to the Apple Public Source License
 * Version 2.0 (the 'License'). You may not use this file except in
 * compliance with the License. The rights granted to you under the License
 * may not be used to create, or enable the creation or redistribution of,
 * unlawful or unlicensed copies of an Apple operating system, or to
 * circumvent, violate, or enable the circumvention or violation of, any
 * terms of an Apple operating system software license agreement.
 * 
 * Please obtain a copy of the License at
 * http://www.opensource.apple.com/apsl/ and read it before using this file.
 * 
 * The Original Code and all software distributed under the License are
 * distributed on an 'AS IS' basis, WITHOUT WARRANTY OF ANY KIND, EITHER
 * EXPRESS OR IMPLIED, AND APPLE HEREBY DISCLAIMS ALL SUCH WARRANTIES,
 * INCLUDING WITHOUT LIMITATION, ANY WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE, QUIET ENJOYMENT OR NON-INFRINGEMENT.
 * Please see the License for the specific language governing rights and
 * limitations under the License.
 * 
 * @APPLE_OSREFERENCE_LICENSE_HEADER_END@
 */

/*
 * @OSF_COPYRIGHT@
 */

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
 * ARM machine routines
 */

#include <arm/machine_routines.h>
#include <arm/io_map_entries.h>
#include <arm/cpu_affinity.h>
#include <mach/processor.h>
#include <kern/processor.h>
#include <kern/machine.h>
#include <kern/cpu_data.h>
#include <kern/cpu_number.h>
#include <kern/thread.h>

#include <vm/pmap.h>

#include <arm/trap.h>
#include <mach/vm_param.h>
#include <arm/pmap.h>

#include <pexpert/arm/boot.h>

#include <arm/cpuid.h>

#define DBG(x...)	kprintf("DBG: " x)

uint32_t MutexSpin;
uint32_t LockTimeOut;

/**
 * ml_io_map
 *
 * Map memory mapped IO space to a virtual address.
 */
vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size)
{
    return (io_map(phys_addr, size, VM_WIMG_IO));
}

/**
 * ml_static_malloc
 *
 * Unused.
 */
vm_offset_t ml_static_malloc(__unused vm_size_t size)
{
    return ((vm_offset_t) NULL);
}

/**
 * ml_vtophys
 *
 * Shim for kvtophys.
 */
vm_offset_t ml_vtophys(vm_offset_t vaddr)
{
    return (vm_offset_t) kvtophys(vaddr);
}

/**
 * ml_stack_remaining
 *
 * return the remaining kernel stack size
 */
vm_offset_t ml_stack_remaining(void)
{
    uintptr_t local = (uintptr_t)&local;

    if (ml_at_interrupt_context() != 0) {
        return (local - (current_cpu_datap()->cpu_int_stack_top - INTSTACK_SIZE));
    } else {
        return (local - current_thread()->kernel_stack);
    }
}

/**
 * ml_init_interrupt
 *
 * Set interrupts enabled to true.
 */
void ml_init_interrupt(void)
{
    (void) ml_set_interrupts_enabled(TRUE);
}

/**
 * ml_cpu_up
 *
 * This is called from the machine-independent routine cpu_up()
 * to perform machine-dependent info updates. Defer to cpu_thread_init().
 */
void ml_cpu_up(void)
{
    (void) hw_atomic_add(&machine_info.physical_cpu, 1);
    (void) hw_atomic_add(&machine_info.logical_cpu, 1);
    return;
}

/**
 * ml_cpu_down
 *
 * This is called from the machine-independent routine cpu_down()
 * to perform machine-dependent info updates.
 */
void ml_cpu_down(void)
{
    (void) hw_atomic_sub(&machine_info.physical_cpu, 1);
    (void) hw_atomic_sub(&machine_info.logical_cpu, 1);
    return;
}

/**
 * ml_cpu_cache_size
 *
 * Get the cpu memory size based on the level requested.
 * 0 == ram, 1 == L1 cache, 2 == L2 cache, ect.
 */
uint64_t ml_cpu_cache_size(unsigned int level)
{
    if (level == 0) {
        return machine_info.max_mem;
    } else if ( 1 <= level && level <= MAX_CACHE_DEPTH) {
        return arm_processor_id.cache_levels[level - 1].size;
    } else {
        return 0;
    }
}

/**
 * ovbcopy
 *
 * Overlapped bcopy.
 */
void ovbcopy(void *from, void *to, vm_size_t bytes)
{
    bcopy(from, to, bytes);
}

/**
 * bzero_phys
 *
 * Zero out a physical address. 
 */
void bzero_phys(addr64_t src64, uint32_t bytes)
{
#ifndef __LP64__
    bzero((void *)phys_to_virt((uint32_t) src64), bytes);
#else
    bzero((void *)phys_to_virt((uint64_t) src64), bytes);
#endif
}

/**
 * bcopy_phys
 *
 * The equivalent of bzero_phys but with additional copying features.
 * (patent pending)
 */
void bcopy_phys(addr64_t src64, addr64_t dst64, vm_size_t bytes)
{
#ifndef __LP64__
    bcopy((void *)phys_to_virt((uint32_t) src64), (void *)phys_to_virt((uint32_t) dst64), bytes);
#else
    bcopy((void *)phys_to_virt((uint64_t) src64), (void *)phys_to_virt((uint64_t) dst64), bytes);
#endif
    return;
}

/**
 * ml_init_lock_timeout
 */
void ml_init_lock_timeout(void)
{
    uint64_t abstime;
    uint32_t mtxspin;
    uint64_t default_timeout_ns = NSEC_PER_SEC >> 2;
    uint32_t slto;
    uint32_t prt;

    if (PE_parse_boot_argn("slto_us", &slto, sizeof(slto)))
        default_timeout_ns = slto * NSEC_PER_USEC;

    /*
     * LockTimeOut is absolutetime
     */
    nanoseconds_to_absolutetime(default_timeout_ns, &abstime);
    LockTimeOut = (uint32_t) abstime;

    if (PE_parse_boot_argn("mtxspin", &mtxspin, sizeof(mtxspin))) {
        if (mtxspin > USEC_PER_SEC >> 4)
            mtxspin = USEC_PER_SEC >> 4;
        nanoseconds_to_absolutetime(mtxspin * NSEC_PER_USEC, &abstime);
    } else {
        nanoseconds_to_absolutetime(10 * NSEC_PER_USEC, &abstime);
    }

    MutexSpin = (unsigned int) abstime;
}

/**
 * ml_get_max_cpus
 *
 * Since this is a uniprocessor system, we return 0.
 */
int ml_get_max_cpus(void)
{
    return (machine_info.max_cpus);
}

void ml_init_max_cpus(unsigned long max_cpus)
{
    machine_info.max_cpus = max_cpus;
    machine_info.physical_cpu_max = max_cpus;
    machine_info.logical_cpu_max = max_cpus;
    return;
}

void ml_install_interrupt_handler(void *nub, int source, void *target,
                                  IOInterruptHandler handler, void *refCon)
{
    boolean_t current_state;
    cpu_data_t *datap;

    current_state = ml_get_interrupts_enabled();

    datap = current_cpu_datap();
    assert(datap);
    datap->nub = nub;
    datap->target = target;
    datap->handler = handler;
    datap->refCon = refCon;

    (void) ml_set_interrupts_enabled(current_state);

    initialize_screen(NULL, kPEAcquireScreen);
}

/**
 * ml_processor_register
 *
 * Register a processor with the system and add it to the master list.
 */

/*
 * initialize and bring up the CPU.
 */
kern_return_t ml_processor_register(cpu_id_t cpu_id,
                                    processor_t * processor_out,
                                    ipi_handler_t * ipi_handler)
{
    cpu_data_t *cdp = cpu_datap(master_cpu);

    /*
     * Single-CPU port: only the boot processor can be registered.  Record
     * the platform's IOCPU so cpu_machine_init() can call back into it via
     * PE_cpu_machine_init(), and hand back the boot processor_t.  There are
     * no inter-processor interrupts, so there is no IPI handler.
     */
    if (cpu_id == NULL || cdp->cpu_id != NULL)
        return KERN_FAILURE;

    cdp->cpu_id = cpu_id;
    *processor_out = cdp->cpu_processor;
    *ipi_handler = NULL;

    return KERN_SUCCESS;
}

/*
 * Stubbed.
 */
void ml_thread_policy(__unused thread_t thread, __unused unsigned policy_id,
                      __unused unsigned policy_info)
{

}

int ml_get_max_affinity_sets(void)
{
    return 1;
}

processor_set_t ml_affinity_to_pset(uint32_t affinity_num)
{
    return processor_pset(master_processor);
}

vm_offset_t ml_static_ptovirt(vm_offset_t paddr)
{
    return phys_to_virt(paddr);
}

void ml_get_power_state(boolean_t * icp, boolean_t * pidlep)
{
    *pidlep = FALSE;
}

void machine_track_platform_idle(boolean_t entry)
{
    return;
}

void ml_static_mfree(vm_offset_t vaddr, vm_size_t size)
{
    addr64_t vaddr_cur;
    ppnum_t ppn;
    uint32_t freed_pages = 0;
    assert(vaddr >= VM_MIN_KERNEL_ADDRESS);

    assert((vaddr & (PAGE_SIZE-1)) == 0); /* must be page aligned */

    /* Disconnect all mappings for the pages. */
    for (vaddr_cur = vaddr;
         vaddr_cur < round_page_64(vaddr+size);
         vaddr_cur += PAGE_SIZE) {
        ppn = pmap_find_phys(kernel_pmap, vaddr_cur);
        if (ppn != (vm_offset_t)NULL) {
                kernel_pmap->stats.resident_count++;
            if (kernel_pmap->stats.resident_count >
                kernel_pmap->stats.resident_max) {
                kernel_pmap->stats.resident_max =
                    kernel_pmap->stats.resident_count;
            }
            pmap_remove(kernel_pmap, vaddr_cur, vaddr_cur+PAGE_SIZE);
            freed_pages++;
        }
    }

#if DEBUG
    kprintf("ml_static_mfree: Released 0x%x pages at VA %p, size:0x%llx, last ppn: 0x%x\n", freed_pages, (void *)vaddr, (uint64_t)size, ppn);
#endif
}

/*
 *	kvtophys(addr)
 *
 *	Convert a kernel virtual address to a physical address
 */
addr64_t kvtophys(vm_offset_t addr)
{
    pmap_paddr_t pa;
    pa = ((pmap_paddr_t) pmap_extract(kernel_pmap, addr));
    return (addr64_t) pa;
}

/*
 *	Routine:        ml_nofault_copy
 *	Function:	Perform a physical mode copy if the source and
 *			destination have valid translations in the kernel pmap.
 *			If translations are present, they are assumed to
 *			be wired; i.e. no attempt is made to guarantee that the
 *			translations obtained remained valid for
 *			the duration of the copy process.
 */

vm_size_t ml_nofault_copy(vm_offset_t virtsrc, vm_offset_t virtdst, vm_size_t size)
{
    addr64_t cur_phys_dst, cur_phys_src;
    uint32_t count, nbytes = 0;

    while (size > 0) {
        if (!(cur_phys_src = kvtophys(virtsrc)))
            break;
        if (!(cur_phys_dst = kvtophys(virtdst)))
            break;
        if (!pmap_valid_page(atop(cur_phys_dst))
            || !pmap_valid_page(atop(cur_phys_src)))
            break;
        count = (uint32_t) (PAGE_SIZE - (cur_phys_src & PAGE_MASK));
        if (count > (PAGE_SIZE - (cur_phys_dst & PAGE_MASK)))
            count = (uint32_t) (PAGE_SIZE - (cur_phys_dst & PAGE_MASK));
        if (count > size)
            count = (uint32_t) size;

        bcopy_phys(cur_phys_src, cur_phys_dst, count);

        nbytes += count;
        virtsrc += count;
        virtdst += count;
        size -= count;
    }

    return nbytes;
}

/*
 *	Routine:        ml_validate_nofault
 *	Function:	Check that every page of [virtsrc, virtsrc + size) has a
 *			kernel translation to managed memory, so it can be read
 *			without faulting.  Used from debugger context (stackshot),
 *			so it uses the lock-free hardware VA->PA translation
 *			rather than pmap_extract(), which takes the pmap lock.
 */
boolean_t ml_validate_nofault(vm_offset_t virtsrc, vm_size_t size)
{
    while (size > 0) {
        ppnum_t pn = pmap_find_phys_fvtp(kernel_pmap, (addr64_t) virtsrc);
        vm_size_t count;

        if (pn == 0 || !pmap_valid_page(pn))
            return FALSE;

        count = PAGE_SIZE - (virtsrc & PAGE_MASK);
        if (count > size)
            count = size;
        virtsrc += count;
        size -= count;
    }
    return TRUE;
}

boolean_t ml_thread_is64bit(thread_t thread)
{
    return FALSE;
}

/*
 *  Routine:        ml_cpu_get_info
 *  Function:
 */
extern int arm_pdcache_line_size, arm_pdcache_size, arm_picache_size;

void ml_cpu_get_info(ml_cpu_info_t * ml_cpu_info)
{
    if (ml_cpu_info == 0)
        return;

    ml_cpu_info->vector_unit = 1;

    ml_cpu_info->cache_line_size = arm_processor_id.cache_levels[0].linesize;

    ml_cpu_info->l1_icache_size = arm_processor_id.cache_levels[0].size;
    ml_cpu_info->l1_dcache_size = arm_processor_id.cache_levels[0].size;

    ml_cpu_info->l2_settings = (arm_processor_id.cache_levels[1].size > 0) ? 1 : 0;
    ml_cpu_info->l2_cache_size = (arm_processor_id.cache_levels[1].size > 0) ? arm_processor_id.cache_levels[1].size : 0xFFFFFFFF;

    ml_cpu_info->l3_settings = 0;
    ml_cpu_info->l3_cache_size = 0xFFFFFFFF;

    return;
}

boolean_t ml_delay_should_spin(uint64_t interval)
{
    return FALSE;
}

/*
 * Not right now.
 */
boolean_t ml_at_interrupt_context(void)
{
    boolean_t ret;
    cpu_data_t* datap = current_cpu_datap();
    assert(datap);

    ret = (datap->cpu_interrupt_level) ? TRUE : FALSE;

    return(ret);
}

/**
 * ml_cpu_cache_sharing
 */
uint64_t ml_cpu_cache_sharing(unsigned int level)
{
    return 1;
}

/*
 * ml_phys_read_*.
 */

#define ml_phys_read_write_comb_gen(ret, cast, type, suffix)        \
    ret ml_phys_read ##suffix (type paddr) {                        \
        return (ret)(*(cast*)(phys_to_virt(paddr)));                \
    }                                                               \
    void ml_phys_write ##suffix (type paddr, ret data) {            \
        (*(volatile cast*)(phys_to_virt(paddr))) = (cast)data;      \
    }

ml_phys_read_write_comb_gen(unsigned int, unsigned char, vm_offset_t, _byte)
ml_phys_read_write_comb_gen(unsigned int, unsigned char, addr64_t, _byte_64)

ml_phys_read_write_comb_gen(unsigned int, unsigned short, vm_offset_t, _half)
ml_phys_read_write_comb_gen(unsigned int, unsigned short, addr64_t, _half_64)

ml_phys_read_write_comb_gen(unsigned int, unsigned int, vm_offset_t,)
ml_phys_read_write_comb_gen(unsigned int, unsigned int, addr64_t, _64)
ml_phys_read_write_comb_gen(unsigned int, unsigned int, vm_offset_t, _word)
ml_phys_read_write_comb_gen(unsigned int, unsigned int, addr64_t, _word_64)

ml_phys_read_write_comb_gen(unsigned long long, unsigned long long, vm_offset_t, _double) 
ml_phys_read_write_comb_gen(unsigned long long, unsigned long long, addr64_t, _double_64)

/*
 * ml_probe_read: read a word at physical address paddr (exported KPI).
 * ml_phys_read() goes through the kernel's linear map of RAM, so only
 * addresses inside physical memory can be read; anything else (device
 * space, a word crossing a page) is refused rather than faulting.
 */
boolean_t ml_probe_read(vm_offset_t paddr, unsigned int *val)
{
    if ((paddr & 3) || (PAGE_SIZE - (paddr & PAGE_MASK)) < 4)
        return FALSE;
    if (paddr < gPhysBase || paddr - gPhysBase > gPhysSize - 4)
        return FALSE;
    *val = ml_phys_read(paddr);
    return TRUE;
}

/* current_act: exported KPI name for current_thread(). */
thread_t current_act(void);
thread_t current_act(void)
{
    return current_thread();
}

/*
 * XNU-3248 machine interfaces.  These replace stubs.s entries that would
 * have panicked (several are reachable from user space or from spin loops).
 */
#include <kern/thread_call.h>
#include <kern/timer_queue.h>
#include <kern/task.h>

extern void timer_queue_expire_rescan(void *arg);

/* Nothing on this platform can stall a CPU long enough to excuse a timeout. */
boolean_t machine_timeout_suspended(void)
{
    return FALSE;
}

static boolean_t ml_timer_evaluation_in_progress = FALSE;
uint32_t ml_timer_eager_evaluations;
uint64_t ml_timer_eager_evaluation_max;
decl_simple_lock_data(static, ml_timer_evaluation_slock);
static boolean_t ml_timer_evaluation_slock_inited = FALSE;

/* Eagerly evaluate all pending timer and thread callouts. */
void ml_timer_evaluate(void)
{
    uint64_t te_start, te_end;
    boolean_t istate;

    if (!ml_timer_evaluation_slock_inited) {
        simple_lock_init(&ml_timer_evaluation_slock, 0);
        ml_timer_evaluation_slock_inited = TRUE;
    }

    te_start = mach_absolute_time();
    simple_lock(&ml_timer_evaluation_slock);
    ml_timer_evaluation_in_progress = TRUE;
    thread_call_delayed_timer_rescan_all();

    /* Single CPU: run the rescan here, as the IPI handler would. */
    istate = ml_set_interrupts_enabled(FALSE);
    timer_queue_expire_rescan(NULL);
    ml_set_interrupts_enabled(istate);

    ml_timer_evaluation_in_progress = FALSE;
    ml_timer_eager_evaluations++;
    te_end = mach_absolute_time();
    ml_timer_eager_evaluation_max = MAX(ml_timer_eager_evaluation_max, (te_end - te_start));
    simple_unlock(&ml_timer_evaluation_slock);
}

boolean_t ml_timer_forced_evaluation(void)
{
    return ml_timer_evaluation_in_progress;
}

void ml_gpu_stat_update(uint64_t gpu_ns_delta)
{
    current_thread()->machine.thread_gpu_ns += gpu_ns_delta;
}

uint64_t ml_gpu_stat(thread_t t)
{
    return t->machine.thread_gpu_ns;
}

/* No task-wide machine state (x86 uses this for debug registers). */
kern_return_t machine_task_get_state(__unused task_t task, __unused int flavor,
                                     __unused thread_state_t state,
                                     __unused mach_msg_type_number_t *state_count)
{
    return KERN_INVALID_ARGUMENT;
}

kern_return_t machine_task_set_state(__unused task_t task, __unused int flavor,
                                     __unused thread_state_t state,
                                     __unused mach_msg_type_number_t state_count)
{
    return KERN_INVALID_ARGUMENT;
}

/* ARMv7 has no trace flag; ptrace(PT_STEP) gets EINVAL instead of a panic. */
kern_return_t thread_setsinglestep(__unused thread_t thread, __unused int on)
{
    return KERN_FAILURE;
}

/* TLB invalidation is synchronous on this single-CPU port. */
void handle_pending_TLB_flushes(void)
{
}

/* No platform-abstraction details to add to a panic report. */
void panic_display_pal_info(void)
{
}
