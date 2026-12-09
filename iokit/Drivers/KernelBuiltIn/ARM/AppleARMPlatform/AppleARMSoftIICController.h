//
// AppleARMSoftIICController
//
// rms
//

#ifndef _AppleARMSoftIICController_H_
#define _AppleARMSoftIICController_H_

#include <IOKit/IOLib.h>
#include <IOKit/IOService.h>

/* Public base: IOKit's metaclass allocator must convert this to OSObject *. */
class AppleARMSoftIICController:public IOService {
    OSDeclareDefaultStructors(AppleARMSoftIICController);

 public:
    virtual bool start(IOService * provider) APPLE_KEXT_OVERRIDE;
    virtual IOService *probe(IOService * provider, SInt32 * score) APPLE_KEXT_OVERRIDE;
};

#endif
