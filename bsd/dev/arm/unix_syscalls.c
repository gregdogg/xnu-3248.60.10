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
 * BSD system calls for ARM.
 */

#include <mach/mach_types.h>
#include <mach/exception.h>

#include <kern/task.h>
#include <kern/thread.h>
#include <kern/assert.h>
#include <kern/clock.h>
#include <kern/locks.h>
#include <kern/sched_prim.h>
#include <kern/debug.h>

#include <sys/systm.h>
#include <sys/param.h>
#include <sys/proc_internal.h>
#include <sys/user.h>
#include <sys/sysproto.h>
#include <sys/sysent.h>
#include <sys/ucontext.h>
#include <sys/wait.h>
#include <mach/thread_act.h>    /* for thread_abort_safely */
#include <mach/thread_status.h>

#include <arm/machine_routines.h>

#include <sys/kdebug.h>
#include <sys/sdt.h>

#include <security/audit/audit.h>

#include <mach/branch_predicates.h>
#include <sys/syscall.h>

/* dynamically generated at build time based on syscalls.master */
extern const char *syscallnames[];

extern void *find_user_regs(thread_t);

/* CPSR bits (osfmk/arm/proc_reg.h is not exported to bsd). */
#ifndef PSR_C_bit
#define PSR_C_bit       (1 << 29)       /* carry: set on syscall error */
#endif
#ifndef PSR_T_bit
#define PSR_T_bit       (1 << 5)        /* Thumb state */
#endif

/*
 * 32-bit ARM syscall ABI (as used by the iOS armv7 Libsyscall stubs):
 *   r12        syscall number (0 = indirect: number in r0, args from r1)
 *   r0-r3      argument words 0-3
 *   r4-r6, r8  argument words 4-7 (r7 is the frame pointer and skipped)
 *   [sp+32...] words 8 and up: the stub pushes {r4, r5, r6, r8} (16 bytes)
 *              after ldm-ing words 4-7 from the caller's sp+0..12, so the
 *              caller's word 8 sits at its sp+16 = the trapping sp+32
 * arm_get_syscall_words() in osfmk/arm/trap.c implements this for both
 * BSD syscalls and Mach traps.
 * Arguments are a flat sequence of 32-bit words; a 64-bit argument takes
 * two consecutive words.  syscall_arg_t is 32 bits on this port, so the
 * sysproto.h argument structures have exactly that layout and the words
 * are copied as-is, with no munging.
 * On return the carry flag is set on error (r0 = errno) and clear on success.
 */
extern int arm_get_syscall_words(arm_saved_state_t *state, unsigned int first,
                                 unsigned int nwords, uint32_t *out);

#define code_is_kdebug_trace(code) (((code) == SYS_kdebug_trace) ||   \
                                    ((code) == SYS_kdebug_trace64) || \
                                    ((code) == SYS_kdebug_trace_string))

static inline unsigned int
arm_syscall_code(arm_saved_state_t *state, int *flavor)
{
    if (state->r[12] != 0) {
        *flavor = 0;
        return state->r[12];
    }
    *flavor = 1;
    return state->r[0];
}

static inline struct sysent *
arm_syscall_entry(unsigned int code)
{
    /* sysent[63] is nosys(); out-of-range numbers land there. */
    return (code >= (unsigned int)NUM_SYSENT) ? &sysent[63] : &sysent[code];
}

static int
arm_get_syscall_args(struct uthread *uthread, arm_saved_state_t *state,
                     const struct sysent *callp, int flavor)
{
    size_t nbytes = callp->sy_arg_bytes;

    if (nbytes == 0)
        return 0;
    if (__improbable(nbytes > sizeof(uthread->uu_arg) || (nbytes & 3) != 0))
        return EINVAL;

    return arm_get_syscall_words(state, (unsigned int)flavor,
                                 (unsigned int)(nbytes / sizeof(uint32_t)),
                                 (uint32_t *)uthread->uu_arg);
}

static void
arm_prepare_syscall_return(const struct sysent *callp, arm_saved_state_t *state,
                           struct uthread *uthread, int error)
{
    if (error == ERESTART) {
        /*
         * Back the pc up over the svc so the call is re-issued once the
         * signal has been handled. r0-r12 are untouched, so the syscall
         * number and arguments are still in place.
         */
        state->pc -= (state->cpsr & PSR_T_bit) ? 2 : 4;
    } else if (error != EJUSTRETURN) {
        if (error) {
            state->r[0] = error;
            state->r[1] = 0;
            state->cpsr |= PSR_C_bit;       /* libc branches to cerror */
        } else {
            switch (callp->sy_return_type) {
            case _SYSCALL_RET_INT_T:
            case _SYSCALL_RET_UINT_T:
            case _SYSCALL_RET_OFF_T:
            case _SYSCALL_RET_UINT64_T:
            case _SYSCALL_RET_ADDR_T:
            case _SYSCALL_RET_SIZE_T:
            case _SYSCALL_RET_SSIZE_T:
                /* 64-bit results come back in r0 (low) and r1 (high). */
                state->r[0] = uthread->uu_rval[0];
                state->r[1] = uthread->uu_rval[1];
                break;
            case _SYSCALL_RET_NONE:
                state->r[0] = 0;
                break;
            default:
                panic("unix_syscall: unknown return type %d", callp->sy_return_type);
                break;
            }
            state->cpsr &= ~PSR_C_bit;
        }
    }
    /* EJUSTRETURN: the call (e.g. sigreturn) has set up the user state itself. */
}

static void
arm_syscall_finish(unsigned int code, struct uthread *uthread, struct proc *p, int error)
{
    uthread->uu_flag &= ~UT_NOTCANCELPT;

    if (__improbable(uthread->uu_lowpri_window)) {
        /*
         * task is marked as a low priority I/O type
         * and the I/O we issued while in this system call
         * collided with normal I/O operations... we'll
         * delay in order to mitigate the impact of this
         * task on the normal operation of the system
         */
        throttle_lowpri_io(1);
    }

    if (__probable(!code_is_kdebug_trace(code)))
        KERNEL_DEBUG_CONSTANT_IST(KDEBUG_TRACE,
            BSDDBG_CODE(DBG_BSD_EXCP_SC, code) | DBG_FUNC_END,
            error, uthread->uu_rval[0], uthread->uu_rval[1], p->p_pid, 0);
}

/*
 * Function:	unix_syscall
 *
 * Inputs:	state	- pointer to arm save area
 *
 * Outputs:	none
 */
void unix_syscall(arm_saved_state_t * state)
{
    thread_t thread;
    unsigned int code;
    struct sysent *callp;
    int error;
    int flavor;
    struct proc *p;
    struct uthread *uthread;

    assert(state != NULL);
    thread = current_thread();
    uthread = get_bsdthread_info(thread);

    /*
     * Get the approriate proc; may be different from task's for vfork()
     */
    if (__improbable(uthread->uu_flag & UT_VFORK))
        p = current_proc();
    else
        p = (struct proc *) get_bsdtask_info(current_task());

    /*
     * Verify that we are not being called from a task without a proc
     */
    if (__improbable(p == NULL)) {
        state->r[0] = EPERM;
        state->cpsr |= PSR_C_bit;
        task_terminate_internal(current_task());
        thread_exception_return();
        /* NOTREACHED */
    }

    code = arm_syscall_code(state, &flavor);
    callp = arm_syscall_entry(code);
    uthread->syscall_code = code;

    error = arm_get_syscall_args(uthread, state, callp, flavor);

    if (__probable(!code_is_kdebug_trace(code))) {
        uint32_t *a = (uint32_t *)uthread->uu_arg;
        KERNEL_DEBUG_CONSTANT_IST(KDEBUG_TRACE,
            BSDDBG_CODE(DBG_BSD_EXCP_SC, code) | DBG_FUNC_START,
            a[0], a[1], a[2], a[3], 0);
    }

    /*
     * Delayed binding of thread credential to process credential, if we
     * are not running with an explicitly set thread credential.
     */
    kauth_cred_uthread_update(uthread, p);

    uthread->uu_flag |= UT_NOTCANCELPT;
    uthread->uu_rval[0] = 0;
    uthread->uu_rval[1] = 0;

    if (__probable(error == 0)) {
        AUDIT_SYSCALL_ENTER(code, p, uthread);
        error = (*(callp->sy_call)) (p, (void *) uthread->uu_arg, &(uthread->uu_rval[0]));
        AUDIT_SYSCALL_EXIT(code, p, uthread, error);
    }

#if 0
    kprintf("SYSCALL: %s (%d, routine %p), args %p, return %x (%x, %x) pc 0x%08x\n", syscallnames[code >= NUM_SYSENT ? 63 : code], code, callp->sy_call, (void *) uthread->uu_arg, error, uthread->uu_rval[0], uthread->uu_rval[1], state->pc);
#endif

    arm_prepare_syscall_return(callp, state, uthread, error);
    arm_syscall_finish(code, uthread, p, error);

    thread_exception_return();
    /* NOTREACHED */
}

/*
 * Return path for system calls that blocked with a continuation: the
 * syscall number and arguments are still in the saved user registers.
 */
void unix_syscall_return(int error)
{
    thread_t thread;
    struct uthread *uthread;
    struct proc *p;
    arm_saved_state_t *state;
    unsigned int code;
    struct sysent *callp;
    int flavor;

    thread = current_thread();
    p = current_proc();
    uthread = get_bsdthread_info(thread);
    state = (arm_saved_state_t *) find_user_regs(thread);

    code = arm_syscall_code(state, &flavor);
    callp = arm_syscall_entry(code);

    AUDIT_SYSCALL_EXIT(code, p, uthread, error);

    arm_prepare_syscall_return(callp, state, uthread, error);
    arm_syscall_finish(code, uthread, p, error);

    thread_exception_return();
    /* NOTREACHED */
}
