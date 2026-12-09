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
 * ARM event timer: the machine-dependent half of the XNU-3248 timer_call
 * interface (kern/timer_queue.h), modelled on osfmk/i386/i386_timer.c.
 *
 * This port is single-CPU: every CPU-directed call runs on the boot CPU.
 */

#include <mach/mach_types.h>

#include <kern/clock.h>
#include <kern/thread.h>
#include <kern/timer.h>
#include <kern/timer_queue.h>
#include <kern/processor.h>
#include <kern/macro_help.h>
#include <kern/spl.h>
#include <kern/pms.h>
#include <kern/queue.h>
#include <kern/sched_prim.h>
#include <kern/timer_call.h>
#include <sys/kdebug.h>

#include <machine/commpage.h>
#include <machine/machine_routines.h>

#ifndef __LP64__
/*
 * 32-bit timers are three words; see struct timer in kern/timer.h.
 * Writers update high_bits_check, then low_bits, then high_bits.  A reader
 * that sees high_bits == high_bits_check got a low_bits that belongs to it.
 */
#define TIMER_BARRIER()	__asm__ volatile("dmb ish" ::: "memory")

uint64_t timer_grab(timer_t timer)
{
    volatile timer_t t = timer;
    uint32_t high, low;

    do {
        high = t->high_bits;
        TIMER_BARRIER();
        low = t->low_bits;
        TIMER_BARRIER();
    } while (high != t->high_bits_check);

    return ((uint64_t) high << 32) | low;
}

void timer_update(timer_t timer, uint32_t new_high, uint32_t new_low)
{
    volatile timer_t t = timer;

    t->high_bits_check = new_high;
    TIMER_BARRIER();
    t->low_bits = new_low;
    TIMER_BARRIER();
    t->high_bits = new_high;
}
#endif /* !__LP64__ */

/*
 * Program the hardware for the earliest pending deadline.  Only an earlier
 * deadline reprograms the timer; a later one just costs one early interrupt,
 * after which timer_intr() resets rtcPop and re-evaluates.
 */
void timer_resync_deadlines(void)
{
    uint64_t deadline = EndOfAllTime;
    rtclock_timer_t *mytimer;
    spl_t s = splclock();
    cpu_data_t *pp = current_cpu_datap();
    uint64_t now;
    int decr;

    if (!pp->cpu_running) {
        /* Nothing to program on a processor that is down. */
        splx(s);
        return;
    }

    mytimer = &pp->rt_timer;
    if (!mytimer->has_expired && 0 < mytimer->deadline
        && mytimer->deadline < EndOfAllTime)
        deadline = mytimer->deadline;

    if (deadline > 0 && deadline <= pp->rtcPop) {
        now = mach_absolute_time();
        decr = setPop(deadline);

        if (deadline < now)
            pp->rtcPop = now + decr;
        else
            pp->rtcPop = deadline;

        KERNEL_DEBUG_CONSTANT_IST(KDEBUG_TRACE,
            DECR_SET_DEADLINE | DBG_FUNC_NONE,
            decr, 2, deadline, mytimer->queue.count, 0);
    }

    splx(s);
}

void timer_set_deadline(uint64_t deadline)
{
    rtclock_timer_t *mytimer;
    spl_t s;
    cpu_data_t *pp;

    s = splclock();
    pp = current_cpu_datap();

    mytimer = &pp->rt_timer;
    mytimer->deadline = deadline;
    mytimer->when_set = mach_absolute_time();

    timer_resync_deadlines();

    splx(s);
}

/*
 * Timer interrupt, called from rtclock_intr() at splclock.  Expires due
 * timers, including coalesced ones whose soft deadline has passed.
 */
void timer_intr(int user_mode, uint64_t pc)
{
    uint64_t abstime;
    rtclock_timer_t *mytimer;
    cpu_data_t *pp;
    int64_t latency;

    pp = current_cpu_datap();

    SCHED_STATS_TIMER_POP(current_processor());

    abstime = mach_absolute_time();

    mytimer = &pp->rt_timer;
    if (mytimer->deadline <= abstime
        || abstime >= mytimer->queue.earliest_soft_deadline) {
        /* The deadline may predate when it was set; avoid bogus latencies. */
        latency = (int64_t) (abstime - MAX(mytimer->deadline, mytimer->when_set));
        if (latency < 0)
            latency = 0;

        KERNEL_DEBUG_CONSTANT_IST(KDEBUG_TRACE,
            DECR_TRAP_LATENCY | DBG_FUNC_NONE,
            -latency, (user_mode != 0) ? pc : VM_KERNEL_UNSLIDE(pc),
            user_mode, 0, 0);

        mytimer->has_expired = TRUE;
        mytimer->deadline = timer_queue_expire(&mytimer->queue, abstime);
        mytimer->has_expired = FALSE;
        mytimer->when_set = mach_absolute_time();
    }

    pp->rtcPop = EndOfAllTime;  /* any real deadline will be earlier */
    timer_resync_deadlines();
}

/* Expire everything now, including coalesced timers (ml_timer_evaluate). */
void timer_queue_expire_rescan(__unused void *arg)
{
    rtclock_timer_t *mytimer;
    uint64_t abstime;
    cpu_data_t *pp;

    assert(ml_get_interrupts_enabled() == FALSE);
    pp = current_cpu_datap();

    mytimer = &pp->rt_timer;
    abstime = mach_absolute_time();

    mytimer->has_expired = TRUE;
    mytimer->deadline = timer_queue_expire_with_options(&mytimer->queue, abstime, TRUE);
    mytimer->has_expired = FALSE;
    mytimer->when_set = mach_absolute_time();

    timer_resync_deadlines();
}

#define TIMER_RESORT_THRESHOLD_ABSTIME (50 * NSEC_PER_MSEC)

boolean_t timer_resort_threshold(uint64_t skew)
{
    return (skew >= TIMER_RESORT_THRESHOLD_ABSTIME);
}

mpqueue_head_t *timer_queue_assign(uint64_t deadline)
{
    cpu_data_t *cdp = current_cpu_datap();
    mpqueue_head_t *queue;

    if (cdp->cpu_running) {
        queue = &cdp->rt_timer.queue;
        if (deadline < cdp->rt_timer.deadline)
            timer_set_deadline(deadline);
    } else {
        queue = &cpu_datap(master_cpu)->rt_timer.queue;
    }

    return queue;
}

void timer_queue_cancel(mpqueue_head_t *queue, uint64_t deadline, uint64_t new_deadline)
{
    if (queue == &current_cpu_datap()->rt_timer.queue) {
        if (deadline < new_deadline)
            timer_set_deadline(new_deadline);
    }
}

uint32_t timer_queue_migrate_cpu(int target_cpu)
{
    cpu_data_t *target_cdp = cpu_datap(target_cpu);
    cpu_data_t *cdp = current_cpu_datap();
    int ntimers_moved;

    assert(!ml_get_interrupts_enabled());
    assert(target_cpu != cdp->cpu_number);
    assert(target_cpu == master_cpu);

    ntimers_moved = timer_queue_migrate(&cdp->rt_timer.queue,
                                        &target_cdp->rt_timer.queue);
    if (ntimers_moved > 0) {
        cdp->rt_timer.deadline = EndOfAllTime;
        setPop(EndOfAllTime);
    }

    return ntimers_moved;
}

mpqueue_head_t *timer_queue_cpu(int cpu)
{
    return &cpu_datap(cpu)->rt_timer.queue;
}

/*
 * Run fn on a CPU with interrupts disabled, as an IPI handler would.  Only
 * the boot CPU exists, so that is always the current one.
 */
static void timer_call_on_cpu(int cpu, void (*fn)(void *), void *arg)
{
    boolean_t istate;

    if (cpu != cpu_number())
        panic("timer_call_cpu: cpu %d is not running (only cpu %d is)",
              cpu, cpu_number());

    istate = ml_set_interrupts_enabled(FALSE);
    fn(arg);
    ml_set_interrupts_enabled(istate);
}

void timer_call_cpu(int cpu, void (*fn)(void *), void *arg)
{
    timer_call_on_cpu(cpu, fn, arg);
}

void timer_call_nosync_cpu(int cpu, void (*fn)(void *), void *arg)
{
    timer_call_on_cpu(cpu, fn, arg);
}

/* Coalescing parameters: the iOS-like defaults from i386_timer.c. */
static timer_coalescing_priority_params_ns_t tcoal_prio_params_init = {
    .idle_entry_timer_processing_hdeadline_threshold_ns = 5000ULL * NSEC_PER_USEC,
    .interrupt_timer_coalescing_ilat_threshold_ns = 30ULL * NSEC_PER_USEC,
    .timer_resort_threshold_ns = 50 * NSEC_PER_MSEC,
    .timer_coalesce_rt_shift = 0,
    .timer_coalesce_bg_shift = -5,
    .timer_coalesce_kt_shift = 3,
    .timer_coalesce_fp_shift = 3,
    .timer_coalesce_ts_shift = 3,
    .timer_coalesce_rt_ns_max = 0ULL,
    .timer_coalesce_bg_ns_max = 100 * NSEC_PER_MSEC,
    .timer_coalesce_kt_ns_max = 1 * NSEC_PER_MSEC,
    .timer_coalesce_fp_ns_max = 1 * NSEC_PER_MSEC,
    .timer_coalesce_ts_ns_max = 1 * NSEC_PER_MSEC,
    .latency_qos_scale = {3, 2, 1, -2, -15, -15},
    .latency_qos_ns_max = {1 * NSEC_PER_MSEC, 5 * NSEC_PER_MSEC, 20 * NSEC_PER_MSEC,
                           75 * NSEC_PER_MSEC, 10000 * NSEC_PER_MSEC, 10000 * NSEC_PER_MSEC},
    .latency_tier_rate_limited = {FALSE, FALSE, FALSE, FALSE, TRUE, TRUE},
};

timer_coalescing_priority_params_ns_t *timer_call_get_priority_params(void)
{
    return &tcoal_prio_params_init;
}
