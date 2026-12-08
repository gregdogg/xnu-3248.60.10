#ifdef  KERNEL_PRIVATE

#ifndef _MACHINE_SIMPLE_LOCK_H_
#define _MACHINE_SIMPLE_LOCK_H_

#if defined (__i386__) || defined (__x86_64__)
#include "i386/simple_lock.h"
#elif defined (__arm__)
#include <arm/lock.h>
#else
#error architecture not supported
#endif

#endif /* _MACHINE_SIMPLE_LOCK_H_ */

#endif
