#ifndef _ARM_PAL_ROUTINES_H_
#define _ARM_PAL_ROUTINES_H_

/*
 * ARM has no platform abstraction layer; these are the no-op forms of the
 * PAL hooks that machine-independent code calls.
 *
 * Keep in sync with osfmk/arm/pal_routines.h: both files use the same include
 * guard, so whichever "arm/pal_routines.h" the include path finds first
 * must provide the full set.
 */

static inline void
pal_get_resource_property(const char **property_name, int *property_value)
{
    if (property_name) *property_name = (const char *)0;
    if (property_value) *property_value = 0;
}

/* Called from bsd_init(); x86 uses it to announce the kernel version. */
static inline void
pal_kernel_announce(void)
{
}

/* Defined in osfmk/arm/pal.c; no-ops on ARM. */
struct thread;
struct pmap;
extern void pal_thread_terminate_self(struct thread *thread);
extern void pal_switch_pmap(struct thread *thread, struct pmap *pmap, int is_64bit);

/* Defined in osfmk/arm/machine_routines.c; panic reports call it. */
extern void panic_display_pal_info(void);

#endif /* _ARM_PAL_ROUTINES_H_ */
