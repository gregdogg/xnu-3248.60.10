#ifndef _ARM_PAL_ROUTINES_H_
#define _ARM_PAL_ROUTINES_H_

static inline void
pal_get_resource_property(const char **property_name, int *property_value)
{
    if (property_name) *property_name = (const char *)0;
    if (property_value) *property_value = 0;
}

#endif /* _ARM_PAL_ROUTINES_H_ */
