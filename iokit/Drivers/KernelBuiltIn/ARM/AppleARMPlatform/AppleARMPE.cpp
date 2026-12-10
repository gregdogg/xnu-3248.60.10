//
//  AppleARMPE.cpp
//  AppleARMPlatform
//
//  Created by rms on 5/21/13.
//  Copyright (c) 2013 rms. All rights reserved.
//

#include "AppleARMPE.h"
#include <kern/debug.h>
#include <pexpert/device_tree.h>
#include <kern/clock.h>

#define HIGH_SCORE  100000
#define super IOPlatformExpert

OSDefineMetaClassAndStructors(AppleARMPE, IODTPlatformExpert);

bool AppleARMPE::init(OSDictionary * propTable)
{
    if (!super::init(propTable)) {
        panic("IOPlatformExpert failed to initialize");
    }
    return true;
}

extern const IORegistryPlane *gIODTPlane;

void AppleARMPE::registerNVRAMController(IONVRAMController * caller)
{
    publishResource("IONVRAM");
}

bool AppleARMPE::start(IOService * provider)
{
    IOLog("AppleARMPE::start: Welcome to the NeXT generation.\n");

    if (!super::start(provider)) {
        panic("IOPlatformExpert failed to start");
    }

    removeProperty(kIOPlatformMapperPresentKey);
    assert(IOService::getPlatform() == this);

    registerService();

    /*
     * There is no RTC driver: getGMTTimeOfDay() keeps time from the loader's
     * /chosen/rtc-epoch. Publish IORTC now, or IOKitInitializeTime() waits
     * 30 seconds for it in bsd_init().
     */
    publishResource("IORTC");

    OSData *        prop;
    bool        ok = false;

    prop = (OSData *) getProvider()->getProperty( gIODTModelKey );
    ok = (0 != prop);

    if( ok )
        populate_model_name((char *) prop->getBytesNoCopy());
    else
        populate_model_name((char *) "Power Macintosh");

    return true;
}

/*
 * Calendar time without an RTC driver: seconds since 1970 at boot come from
 * the loader's /chosen/rtc-epoch (a 32-bit cell; 0 if absent), and the clock
 * runs from mach_absolute_time() (nanoseconds on ARM). setGMTTimeOfDay()
 * moves the base, so the time set by settimeofday() holds until reboot.
 */
static long gRTCBootEpoch = -1;

static long AppleARMPE_uptimeSeconds(void)
{
    return (long)(mach_absolute_time() / NSEC_PER_SEC);
}

long AppleARMPE::getGMTTimeOfDay(void)
{
    if (gRTCBootEpoch < 0) {
        DTEntry entry;
        void *prop;
        unsigned int size;

        gRTCBootEpoch = 0;
        if (DTLookupEntry(NULL, "/chosen", &entry) == kSuccess &&
            DTGetProperty(entry, "rtc-epoch", &prop, &size) == kSuccess &&
            size >= sizeof(uint32_t))
            gRTCBootEpoch = (long)*(uint32_t *)prop;
    }
    return gRTCBootEpoch + AppleARMPE_uptimeSeconds();
}

void AppleARMPE::setGMTTimeOfDay(long secs)
{
    gRTCBootEpoch = secs - AppleARMPE_uptimeSeconds();
}

const char *AppleARMPE::deleteList(void)
{
    return "";
}

const char *AppleARMPE::excludeList(void)
{
    return ("'chosen', 'memory', 'options', 'aliases'");
}

IOService *AppleARMPE::probe(IOService * provider, SInt32 * score)
{
    return this;
}

bool AppleARMPE::getMachineName(char *name, int maxLength)
{
    OSData *        prop;
    bool        ok = false;

    maxLength--;
    prop = (OSData *) getProvider()->getProperty( gIODTModelKey );
    ok = (0 != prop);

    if( ok )
        strlcpy( name, (const char *) prop->getBytesNoCopy(), maxLength );
    else 
        strlcpy( name, "Power Macintosh", maxLength );
    
    return(true);
}
