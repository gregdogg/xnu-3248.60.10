/*
 * Copyright (c) 2000 Apple Computer, Inc. All rights reserved.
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
#include <mach/mach_types.h>
#include <mach/vm_attributes.h>
#include <mach/vm_param.h>
#include <libsa/types.h>

#include <kdp/kdp_core.h>
#include <kdp/kdp_internal.h>
#include <mach-o/loader.h>
#include <mach/thread_status.h>
#include <arm/thread.h>
#include <kern/thread.h>

#include <mach/machine/vm_types.h>
#include <arm/pmap.h>

boolean_t kdp_trans_off;

int kdp_dump_trap(int type, arm_saved_state_t * regs);

static const arm_state_hdr_t thread_flavor_array[] = {
    {ARM_THREAD_STATE, ARM_THREAD_STATE_COUNT}
};

/* CPSR value reported for a blocked kernel thread: SVC mode, IRQ/FIQ masked. */
#define KDP_ARM_KERNEL_CPSR	0x000000D3

/*
 * Fill the kernel register context of 'thread' into 'ts' (pre-zeroed).
 *
 * - Current thread: capture the live frame here so the core file has a
 *   usable backtrace for the thread that is taking the dump.  Inlined so
 *   that the frame and return address belong to kern_collectth_state().
 * - Blocked thread with a kernel stack: Switch_context (cswitch.s) saved
 *   r4-r12, sp and lr with "stmia {r4-lr}" at machine.iss + 16, i.e. into
 *   iss->r[4..12], iss->sp, iss->lr.  Execution resumes at lr.
 *   r0-r3 are caller-saved and not preserved by the switch.
 * - Threads blocked with a continuation have no kernel stack and no
 *   meaningful register state; they are left zeroed.
 */
static inline __attribute__((always_inline)) void
kdp_arm_collect_kernel_regs(thread_t thread, arm_thread_state_t *ts)
{
    if (thread == current_thread()) {
        uint32_t sp, cpsr;

        __asm__ volatile ("mov %0, sp" : "=r" (sp));
        __asm__ volatile ("mrs %0, cpsr" : "=r" (cpsr));

        ts->r[7] = (uint32_t)(uintptr_t)__builtin_frame_address(0);  /* Darwin ARM frame pointer */
        ts->sp   = sp;
        ts->lr   = (uint32_t)(uintptr_t)__builtin_return_address(0);
        ts->pc   = (uint32_t)(uintptr_t)&kern_collectth_state;
        ts->cpsr = cpsr;
        return;
    }

    if (thread->kernel_stack != 0 && thread->machine.iss != NULL) {
        const arm_saved_state_t *ss = thread->machine.iss;
        unsigned int r;

        for (r = 4; r <= 12; r++)
            ts->r[r] = ss->r[r];
        ts->sp   = ss->sp;
        ts->lr   = ss->lr;
        ts->pc   = ss->lr;
        ts->cpsr = KDP_ARM_KERNEL_CPSR;
    }
}

void
kern_collectth_state_size(uint32_t *tstate_count, size_t *ptstate_size)
{
    unsigned int i;
    size_t tstate_size = 0;

    for (i = 0; i < sizeof(thread_flavor_array) / sizeof(thread_flavor_array[0]); i++)
        tstate_size += sizeof(arm_state_hdr_t) +
            (thread_flavor_array[i].count * sizeof(int));

    *tstate_count = 1;
    *ptstate_size = sizeof(struct thread_command) + tstate_size;
}

void
kern_collectth_state(thread_t thread, void *buffer, size_t size, void **iter)
{
    size_t hoffset;
    size_t tstate_size;
    uint32_t tstate_count;
    unsigned int i;
    struct thread_command *tc;

    /* Only the current thread is reported; there is no next thread. */
    *iter = NULL;

    /*
     *  Fill in thread command structure.
     */
    hoffset = 0;

    if (hoffset + sizeof(struct thread_command) > size)
        return;

    kern_collectth_state_size(&tstate_count, &tstate_size);
    tc = (struct thread_command *) ((uintptr_t) buffer + hoffset);
    tc->cmd = LC_THREAD;
    tc->cmdsize = (uint32_t) tstate_size;
    hoffset += sizeof(struct thread_command);
    /*
     * Follow with a struct thread_state_flavor and
     * the appropriate thread state struct for each
     * thread state flavor.
     */
    for (i = 0; i < sizeof(thread_flavor_array) / sizeof(thread_flavor_array[0]); i++) {

        if (hoffset + sizeof(arm_state_hdr_t) > size)
            return;

        *(arm_state_hdr_t *) ((uintptr_t) buffer + hoffset) = thread_flavor_array[i];
        hoffset += sizeof(arm_state_hdr_t);

        if (hoffset + thread_flavor_array[i].count * sizeof(int) > size)
            return;

        /*
         * Locate and obtain the non-volatile register context
         * for this kernel thread.
         */
        if (thread_flavor_array[i].flavor == ARM_THREAD_STATE) {
            arm_thread_state_t *tstate =
                (arm_thread_state_t *) ((uintptr_t) buffer + hoffset);

            bzero(tstate, ARM_THREAD_STATE_COUNT * sizeof(int));
            kdp_arm_collect_kernel_regs(thread, tstate);
        } else {
            void *tstate = (void *) ((uintptr_t) buffer + hoffset);

            bzero(tstate, thread_flavor_array[i].count * sizeof(int));
        }

        hoffset += thread_flavor_array[i].count * sizeof(int);
    }
}

/*
 *
 */
/*
 * If set, the debugger translates source addresses through this pmap
 * instead of kernel_pmap (stackshot uses it to read task memory).
 */
pmap_t kdp_pmap = 0;

addr64_t kdp_vtophys(pmap_t pmap, addr64_t va)
{
    addr64_t pa;
    ppnum_t pp;

    /*
     * The hardware-assisted lookup only translates the current address
     * space, so other pmaps take the (lock-free) page table walk.
     */
    if (pmap == kernel_pmap)
        pp = pmap_find_phys_fvtp(pmap, va);
    else
        pp = pmap_find_phys(pmap, va);
    if (!pp)
        return 0;               /* Just return if no translation */

    pa = ((addr64_t) pp << PAGE_SHIFT) | (va & PAGE_MASK);
    return (pa);
}

/* Intended to be called from the kernel trap handler if an unrecoverable fault
 * occurs during a crashdump (which shouldn't happen since we validate mappings
 * and so on). This should be reworked to attempt some form of recovery.
 */
int kdp_dump_trap(int type, __unused arm_saved_state_t * saved_state)
{
    printf("An unexpected trap (type %d) occurred during the system dump, terminating.\n",
           type);
    kdp_send_crashdump_pkt(KDP_EOF, NULL, 0, ((void *) 0));
    abort_panic_transfer();
    kdp_flag &= ~KDP_PANIC_DUMP_ENABLED;
    kdp_flag &= ~PANIC_CORE_ON_NMI;
    kdp_flag &= ~PANIC_LOG_DUMP;

    kdp_reset();

    kdp_raise_exception(EXC_BAD_ACCESS, 0, 0, kdp.saved_state);
    return (0);
}

mach_vm_size_t kdp_machine_vm_read(mach_vm_address_t src, caddr_t dst, mach_vm_size_t len)
{
    addr64_t cur_virt_src, cur_virt_dst;
    addr64_t cur_phys_src, cur_phys_dst;
    unsigned resid, cnt;
    unsigned int dummy;
    pmap_t pmap;

#if 0
    kprintf("kdp_machine_vm_read1: src %llx dst %llx len %x - %08X %08X\n", src, dst, len,
            ((unsigned long *) src)[0], ((unsigned long *) src)[1]);
#endif

    cur_virt_src = (addr64_t) src;
    cur_virt_dst = (addr64_t) (intptr_t) dst;

    if (kdp_trans_off) {
        resid = len;            /* Get the length to copy */

        while (resid != 0) {

            if ((cur_phys_dst = kdp_vtophys(kernel_pmap, cur_virt_dst)) == 0)
                goto exit;

            cnt = 4096 - (cur_virt_src & 0xFFF);    /* Get length left on page */
            if (cnt > (4096 - (cur_virt_dst & 0xFFF)))
                cnt = 4096 - (cur_virt_dst & 0xFFF);

            if (cnt > resid)
                cnt = resid;

            bcopy_phys(cur_virt_src, cur_phys_dst, cnt);    /* Copy stuff over */

            cur_virt_src += cnt;
            cur_virt_dst += cnt;
            resid -= cnt;
        }

    } else {

        resid = len;

        while (resid != 0) {
            /*
             * Always translate the destination using the kernel_pmap. 
             */
            if ((cur_phys_dst = kdp_vtophys(kernel_pmap, cur_virt_dst)) == 0)
                goto exit;

            if ((cur_phys_src = kdp_vtophys(kdp_pmap ? kdp_pmap : kernel_pmap,
                                            cur_virt_src)) == 0)
                goto exit;

            cnt = 4096 - (cur_virt_src & 0xFFF);    /* Get length left on page */
            if (cnt > (4096 - (cur_virt_dst & 0xFFF)))
                cnt = 4096 - (cur_virt_dst & 0xFFF);

            if (cnt > resid)
                cnt = resid;

#if 0
            kprintf("kdp_machine_vm_read2: pmap %08X, virt %016LLX, phys %016LLX\n",
                    pmap, cur_virt_src, cur_phys_src);
#endif

            bcopy_phys(cur_phys_src, cur_phys_dst, cnt);    /* Copy stuff over */

            cur_virt_src += cnt;
            cur_virt_dst += cnt;
            resid -= cnt;
        }
    }
 exit:
#if 0
    kprintf("kdp_machine_vm_read: ret %08X\n", len - resid);
#endif
    return (len - resid);
}

mach_vm_size_t
kdp_machine_phys_read(kdp_readphysmem64_req_t * rq __unused, caddr_t dst __unused,
                      uint16_t lcpu __unused)
{
    return 0;                   /* unimplemented */
}

mach_vm_size_t
kdp_machine_phys_write(kdp_writephysmem64_req_t * rq __unused, caddr_t src __unused,
                       uint16_t lcpu __unused)
{
    return 0;                   /* unimplemented */
}

mach_vm_size_t
kdp_machine_vm_write(caddr_t src, mach_vm_address_t dst, mach_vm_size_t len)
{
    addr64_t cur_virt_src, cur_virt_dst;
    addr64_t cur_phys_src, cur_phys_dst;
    unsigned resid, cnt;
    unsigned int dummy;
    pmap_t pmap;

    cur_virt_src = (addr64_t) src;
    cur_virt_dst = (addr64_t) (intptr_t) dst;

    if (kdp_trans_off) {
        return 0;
    } else {
        resid = len;
        while (resid != 0) {
            /*
             * Always translate the destination using the kernel_pmap. 
             */
            if ((cur_phys_dst = kdp_vtophys(kernel_pmap, cur_virt_dst)) == 0)
                goto exit;

            if ((cur_phys_src = kdp_vtophys(kernel_pmap, cur_virt_src)) == 0)
                goto exit;

            cnt = 4096 - (cur_virt_src & 0xFFF);    /* Get length left on page */
            if (cnt > (4096 - (cur_virt_dst & 0xFFF)))
                cnt = 4096 - (cur_virt_dst & 0xFFF);

            if (cnt > resid)
                cnt = resid;

            bcopy_phys(cur_phys_src, cur_phys_dst, cnt);    /* Copy stuff over */

            cur_virt_src += cnt;
            cur_virt_dst += cnt;
            resid -= cnt;
        }
    }
 exit:
#if 0
    kprintf("kdp_machine_vm_read: ret %08X\n", len - resid);
#endif
    return (len - resid);
}
