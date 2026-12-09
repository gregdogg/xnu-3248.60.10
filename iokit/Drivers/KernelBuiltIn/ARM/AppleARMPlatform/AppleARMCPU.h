//
//  AppleARMCPU.h
//  AppleARMPlatform
//
//  Created by rms on 5/22/13.
//  Copyright (c) 2013 rms. All rights reserved.
//

#ifndef __AppleARMPlatform__AppleARMCPU__
#define __AppleARMPlatform__AppleARMCPU__

#include <mach/mach_types.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOCPU.h>	/* XNU-3248's IOCPU; the XNU-2050 private copy is not used */

#define PE_LOG \
    IOLog("[%s]: ", __PRETTY_FUNCTION__), IOLog

class AppleARMCPU:public IOCPU {
    OSDeclareDefaultStructors(AppleARMCPU);
 private:
    IOCPUInterruptController * gIC;
 public:
    virtual bool start(IOService * provider) APPLE_KEXT_OVERRIDE;
    virtual void initCPU(bool boot) APPLE_KEXT_OVERRIDE;
    virtual void quiesceCPU(void) APPLE_KEXT_OVERRIDE;
    virtual kern_return_t startCPU(vm_offset_t start_paddr, vm_offset_t parg_addr) APPLE_KEXT_OVERRIDE;
    virtual void haltCPU(void) APPLE_KEXT_OVERRIDE;
    virtual const OSSymbol *getCPUName(void) APPLE_KEXT_OVERRIDE;
    virtual bool init(OSDictionary * propTable) APPLE_KEXT_OVERRIDE;
    void ipiHandler(void *refCon, IOService * nub, int source);
};

/*
 * AppleARMGrandCentral: the per-CPU interrupt controller.  It uses
 * IOCPUInterruptController's dispatch unchanged.
 */

class AppleARMGrandCentral:public IOCPUInterruptController {
    OSDeclareDefaultStructors(AppleARMGrandCentral);
};

#endif                          /* defined(__AppleARMPlatform__AppleARMCPU__) */
