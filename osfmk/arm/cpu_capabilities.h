/*
 * ARM CPU Capabilities
 */

#ifndef _ARM_CPU_CAPABILITIES_H_
#define _ARM_CPU_CAPABILITIES_H_

#ifndef	__ASSEMBLER__
#include <stdint.h>
#endif /* __ASSEMBLER__ */

#define _COMM_PAGE32_AREA_LENGTH    ( 1 * 4096 )    /* reserved length of entire comm area */
/*
 * iOS 7+ armv7 libSystem reads the commpage at 0xFFFF4000 (iOS 9.3.5
 * mach_absolute_time loads 0xFFFF4088). It sits in the kernel's top 1 MB,
 * next to the high vectors, mapped user read-only (osfmk/arm/pmap.c).
 */
#define _COMM_PAGE32_BASE_ADDRESS    ( 0xFFFF4000 ) /* base address of allocated memory */
#define _COMM_PAGE32_START_ADDRESS    ( _COMM_PAGE32_BASE_ADDRESS ) /* address traditional commpage code starts on */
#define _COMM_PAGE32_AREA_USED        ( 1 * 4096 )  /* this is the amt actually allocated */
#define _COMM_PAGE32_SIGS_OFFSET        0x8000  /* offset to routine signatures */

#define _COMM_PAGE64_AREA_LENGTH    ( 1 * 4096 )
#ifdef __ASSEMBLER__
#define _COMM_PAGE64_BASE_ADDRESS    ( _COMM_PAGE32_BASE_ADDRESS )  /* base address of allocated memory */
#else                           /* __ASSEMBLER__ */
#define _COMM_PAGE64_BASE_ADDRESS    ( _COMM_PAGE32_BASE_ADDRESS )  /* base address of allocated memory */
#endif                          /* __ASSEMBLER__ */
#define _COMM_PAGE64_START_ADDRESS    ( _COMM_PAGE32_BASE_ADDRESS ) /* address traditional commpage code starts on */
#define _COMM_PAGE64_AREA_USED        ( 1 * 4096 )  /* this is the amt actually populated */

#define _COMM_PAGE32_OBJC_SIZE        0ULL
#define _COMM_PAGE32_OBJC_BASE        0ULL
#define _COMM_PAGE64_OBJC_SIZE        0ULL
#define _COMM_PAGE64_OBJC_BASE        0ULL

#define _COMM_PAGE_TEXT_START       (_COMM_PAGE_START_ADDRESS+0x1000)
#define _COMM_PAGE32_TEXT_START     (_COMM_PAGE32_BASE_ADDRESS+0x1000)  /* start of text section */
#define _COMM_PAGE64_TEXT_START     (_COMM_PAGE64_BASE_ADDRESS+0x1000)
#define _COMM_PAGE_TEXT_AREA_USED   ( 1 * 4096 )
#define _COMM_PAGE_TEXT_AREA_LENGTH ( 1 * 4096 )

#define _COMM_PAGE_AREA_LENGTH      _COMM_PAGE32_AREA_LENGTH
#define _COMM_PAGE_BASE_ADDRESS     _COMM_PAGE32_BASE_ADDRESS
#define _COMM_PAGE_START_ADDRESS    _COMM_PAGE32_START_ADDRESS
#define _COMM_PAGE_AREA_USED        _COMM_PAGE32_AREA_USED
#define _COMM_PAGE_SIGS_OFFSET      _COMM_PAGE32_SIGS_OFFSET

/*
 * COMMPAGE Definitions: the 32-bit ARM layout iOS 9 libSystem reads.
 */
#define _COMM_PAGE_SIGNATURE            (_COMM_PAGE_START_ADDRESS+0x000)  /* 16 bytes */
#define _COMM_PAGE_VERSION              (_COMM_PAGE_START_ADDRESS+0x01E)  /* uint16_t */
#define _COMM_PAGE_THIS_VERSION         3
#define _COMM_PAGE_MYSTERY_VALUE        _COMM_PAGE_VERSION                /* old name */
#define _COMM_PAGE_CPU_CAPABILITIES     (_COMM_PAGE_START_ADDRESS+0x020)  /* uint32_t, byte 2 = ncpus */
#define _COMM_PAGE_NCPUS                (_COMM_PAGE_START_ADDRESS+0x022)  /* uint8_t */
#define _COMM_PAGE_USER_PAGE_SHIFT_32   (_COMM_PAGE_START_ADDRESS+0x024)  /* uint8_t */
#define _COMM_PAGE_USER_PAGE_SHIFT_64   (_COMM_PAGE_START_ADDRESS+0x025)  /* uint8_t */
#define _COMM_PAGE_CACHE_LINESIZE       (_COMM_PAGE_START_ADDRESS+0x026)  /* uint16_t */
#define _COMM_PAGE_SCHED_GEN            (_COMM_PAGE_START_ADDRESS+0x028)  /* uint32_t */
#define _COMM_PAGE_SPIN_COUNT           (_COMM_PAGE_START_ADDRESS+0x02C)  /* uint32_t */
#define _COMM_PAGE_MEMORY_PRESSURE      (_COMM_PAGE_START_ADDRESS+0x030)  /* uint32_t */
#define _COMM_PAGE_ACTIVE_CPUS          (_COMM_PAGE_START_ADDRESS+0x034)  /* uint8_t */
#define _COMM_PAGE_PHYSICAL_CPUS        (_COMM_PAGE_START_ADDRESS+0x035)  /* uint8_t */
#define _COMM_PAGE_LOGICAL_CPUS         (_COMM_PAGE_START_ADDRESS+0x036)  /* uint8_t */
#define _COMM_PAGE_KERNEL_PAGE_SHIFT    (_COMM_PAGE_START_ADDRESS+0x037)  /* uint8_t: libsyscall vm_page_shift */
#define _COMM_PAGE_MEMORY_SIZE          (_COMM_PAGE_START_ADDRESS+0x038)  /* uint64_t */
#define _COMM_PAGE_TIMEOFDAY_DATA       (_COMM_PAGE_START_ADDRESS+0x040)  /* 0x40 bytes; all zero: gettimeofday() syscall */
#define _COMM_PAGE_CPUFAMILY            (_COMM_PAGE_START_ADDRESS+0x080)  /* uint32_t */
#define _COMM_PAGE_DEV_FIRM             (_COMM_PAGE_START_ADDRESS+0x084)  /* uint32_t */
#define _COMM_PAGE_TIMEBASE_OFFSET      (_COMM_PAGE_START_ADDRESS+0x088)  /* uint64_t */
#define _COMM_PAGE_USER_TIMEBASE        (_COMM_PAGE_START_ADDRESS+0x090)  /* uint8_t: 0 = mach_absolute_time() traps (r12 = -3) */
#define _COMM_PAGE_CONT_HWCLOCK         (_COMM_PAGE_START_ADDRESS+0x091)  /* uint8_t */
#define _COMM_PAGE_END                  (_COMM_PAGE_START_ADDRESS+0xFFF)

/*
 * CPU definitions.
 */
#define kUP 		0x8000
#define kHasEvent	0x1000
#define kNumCPUs	0x00FF0000
#define kNumCPUsShift	16

#ifndef	__ASSEMBLER__
/*
 * Guessed from http://opensource.apple.com/source/Libc/Libc-825.24/arm/sys/arm_commpage_gettimeofday.c.
 *
 * Thanks Apple! <3
 */
typedef struct __commpage_timeofday_data_t {
    uint64_t TimeBase;
    uint32_t TimeStamp_usec;
    uint32_t TimeStamp_sec;
    uint32_t TimeBaseTicks_per_sec;
    uint64_t TimeBase_magic;
    uint32_t TimeBase_add;
    uint32_t TimeBase_shift; 
} commpage_timeofday_data_t;
#endif

#endif
