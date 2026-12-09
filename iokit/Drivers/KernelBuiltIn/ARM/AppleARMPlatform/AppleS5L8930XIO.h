//
//  AppleS5L8930XIO.h
//  AppleS5L8930XDevice
//
//  Created by rms on 5/23/13.
//  Copyright (c) 2013 rms. All rights reserved.
//

#ifndef __AppleS5L8930XDevice__AppleS5L8930XIO__
#define __AppleS5L8930XDevice__AppleS5L8930XIO__

#include <mach/mach_types.h>
#include <IOKit/IOService.h>
#include <IOKit/IOLib.h>
#include "AppleARMIO.h"

class AppleARMIO:public ARMIO {
    OSDeclareDefaultStructors(AppleARMIO);
 public:
    virtual bool init(OSDictionary * propTable) APPLE_KEXT_OVERRIDE;
    virtual IOService *probe(IOService * provider, SInt32 * score) APPLE_KEXT_OVERRIDE;
    virtual bool start(IOService * provider) APPLE_KEXT_OVERRIDE;
};

#endif                          /* defined(__AppleS5L8930XDevice__AppleS5L8930XIO__) */
