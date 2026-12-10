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
 * ARM commpage support. Time is still broken though, willfix.
 */

#include <mach/mach_types.h>
#include <mach/machine.h>
#include <mach/vm_map.h>
#include <machine/commpage.h>
#include <machine/pmap.h>
#include <kern/processor.h>
#include <vm/vm_map.h>
#include <vm/vm_kern.h>
#include <machine/cpu_capabilities.h>

extern uint64_t max_mem;

void *common_page_ptr = NULL;
decl_simple_lock_data(static,commpage_active_cpus_lock)

void commpage_update_active_cpus(void)
{
    if(!common_page_ptr)
        return;

    /* Lock the lock and update the global page value */
    simple_lock(&commpage_active_cpus_lock);
    /* NCPUS is byte 2 of CPU_CAPABILITIES: byte stores, the shifts follow at 0x24. */
    *(volatile uint8_t*)_COMM_PAGE_NCPUS = (uint8_t)processor_avail_count;
    *(volatile uint8_t*)_COMM_PAGE_ACTIVE_CPUS = (uint8_t)processor_avail_count;

    /* Done. */
    simple_unlock(&commpage_active_cpus_lock);
}

/*
 * The ARM commpage layout (osfmk/arm/cpu_capabilities.h) has no slots for
 * kdebug_enable or the ATM diagnostic config, so there is nothing to
 * publish: user space sees tracing as disabled and uses the slow paths.
 */
void commpage_update_kdebug_enable(void)
{
}

void commpage_update_atm_diagnostic_config(__unused uint32_t diagnostic_config)
{
}

void commpage_populate(void)
{
    /* Map the commonpage first. */
    pmap_create_sharedpage();

    /* Set the commonpage PtrValue. */
    common_page_ptr = (void*)_COMM_PAGE_BASE_ADDRESS;

    /*
     * The page is zeroed by pmap_create_sharedpage(): TIMEOFDAY_DATA,
     * TIMEBASE_OFFSET and USER_TIMEBASE stay 0, so libSystem takes the
     * gettimeofday() syscall and the mach_absolute_time() trap (r12 = -3).
     */
    *(uint32_t*)_COMM_PAGE_CPU_CAPABILITIES = kUP | (1u << kNumCPUsShift);
    *(uint16_t*)_COMM_PAGE_VERSION = _COMM_PAGE_THIS_VERSION;
    *(uint8_t*)_COMM_PAGE_USER_PAGE_SHIFT_32 = PAGE_SHIFT;
    *(uint8_t*)_COMM_PAGE_USER_PAGE_SHIFT_64 = PAGE_SHIFT;
    *(uint8_t*)_COMM_PAGE_KERNEL_PAGE_SHIFT = PAGE_SHIFT;    /* libsyscall vm_page_size */
    *(uint16_t*)_COMM_PAGE_CACHE_LINESIZE = 64;              /* Krait */
    *(uint8_t*)_COMM_PAGE_PHYSICAL_CPUS = 1;
    *(uint8_t*)_COMM_PAGE_LOGICAL_CPUS = 1;
    *(uint64_t*)_COMM_PAGE_MEMORY_SIZE = max_mem;
    *(uint32_t*)_COMM_PAGE_CPUFAMILY = CPUFAMILY_ARM_13;     /* Cortex-A8 class */

    /* Update CPU count */
    simple_lock_init(&commpage_active_cpus_lock, 0);
    commpage_update_active_cpus();

    if(*(uint32_t*)_COMM_PAGE_NCPUS == 0) {
    	panic("commpage number_of_cpus == 0");
    }

    return;
}

void commpage_set_timestamp(__unused uint64_t tbr, __unused uint64_t secs, __unused uint32_t ticks_per_sec)
{
    /*
     * The commpage gettimeofday() data stays all zero: iOS 9 libSystem then
     * makes the gettimeofday() syscall, which needs no layout agreement.
     */
    if (common_page_ptr)
        bzero((void *)_COMM_PAGE_TIMEOFDAY_DATA, 0x40);
}
