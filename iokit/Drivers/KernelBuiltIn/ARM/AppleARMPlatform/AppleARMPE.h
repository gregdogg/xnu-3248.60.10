//
//  AppleARMPE.h
//  AppleARMPlatform
//
//  Created by rms on 5/21/13.
//  Copyright (c) 2013 rms. All rights reserved.
//

#ifndef __AppleARMPlatform__AppleARMPE__
#define __AppleARMPlatform__AppleARMPE__

#include <mach/mach_types.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOCPU.h>	/* XNU-3248's IOCPU; the XNU-2050 private copy is not used */

class AppleARMPE:public IODTPlatformExpert {
    OSDeclareDefaultStructors(AppleARMPE);
 public:
    virtual bool init(OSDictionary * propTable) APPLE_KEXT_OVERRIDE;
    virtual IOService *probe(IOService * provider, SInt32 * score) APPLE_KEXT_OVERRIDE;
    virtual bool start(IOService * provider) APPLE_KEXT_OVERRIDE;
    virtual bool getMachineName(char *name, int maxLength) APPLE_KEXT_OVERRIDE;
    virtual const char *deleteList(void) APPLE_KEXT_OVERRIDE;
    virtual const char *excludeList(void) APPLE_KEXT_OVERRIDE;
    virtual void registerNVRAMController(IONVRAMController * caller) APPLE_KEXT_OVERRIDE;
    virtual long getGMTTimeOfDay(void) APPLE_KEXT_OVERRIDE;
    virtual void setGMTTimeOfDay(long secs) APPLE_KEXT_OVERRIDE;

};

#define PE_LOG \
    IOLog("[%s]: ", __PRETTY_FUNCTION__), IOLog

#endif                          /* defined(__AppleARMPlatform__AppleARMPE__) */
