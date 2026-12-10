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
#include <IOKit/IOKitKeys.h>
#include <libkern/crypto/sha1.h>
#include <uuid/uuid.h>

extern "C" void read_random(void *buffer, u_int numBytes);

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

/*
 * IOPlatformUUID. IOPlatformExpert publishes it from registerNVRAMController(),
 * which needs an NVRAM controller driver this platform does not have: without
 * it gethostuuid() in user space (configd, lockdownd, ...) waits forever.
 * Sources, first found wins: the NVRAM/DT /options "platform-uuid" (16 bytes),
 * a name-based UUID of /chosen "unique-chip-id", then a random one.
 */
static bool AppleARMPE_uuidFromEntry(const char *path, const char *key, size_t minLen, OSData **out)
{
    IORegistryEntry *entry = IORegistryEntry::fromPath(path, gIODTPlane);
    OSData *data = 0;

    if (entry) {
        data = OSDynamicCast(OSData, entry->getProperty(key));
        if (data && data->getLength() >= minLen)
            data->retain();
        else
            data = 0;
        entry->release();
    }
    *out = data;
    return data != 0;
}

static void AppleARMPE_publishPlatformUUID(IOService *platform)
{
    uuid_t uuid;
    uuid_string_t text;
    OSData *data;
    const char *source;

    if (platform->getProvider()->getProperty(kIOPlatformUUIDKey))
        return;

    if (AppleARMPE_uuidFromEntry("/options", "platform-uuid", sizeof(uuid_t), &data) &&
        data->getLength() == sizeof(uuid_t)) {
        bcopy(data->getBytesNoCopy(), uuid, sizeof(uuid_t));
        source = "/options platform-uuid";
    } else {
        if (data) {
            data->release();
            data = 0;
        }
        if (AppleARMPE_uuidFromEntry("/chosen", "unique-chip-id", 8, &data)) {
            /* RFC 4122 version 5 style, as IOPlatformExpert does for EFI system-id. */
            static const uuid_t space = { 0x2A, 0x06, 0x19, 0x90, 0xD3, 0x8D, 0x44, 0x40,
                                          0xA1, 0x39, 0xC4, 0x97, 0x70, 0x37, 0x65, 0xAC };
            SHA1_CTX context;
            uint8_t digest[SHA_DIGEST_LENGTH];

            SHA1Init(&context);
            SHA1Update(&context, space, sizeof(space));
            SHA1Update(&context, data->getBytesNoCopy(), data->getLength());
            SHA1Final(digest, &context);
            bcopy(digest, uuid, sizeof(uuid_t));
            source = "/chosen unique-chip-id";
        } else {
            read_random(uuid, sizeof(uuid));
            source = "random";
        }
        uuid[6] = (uuid[6] & 0x0F) | (data ? 0x50 : 0x40);
        uuid[8] = (uuid[8] & 0x3F) | 0x80;
    }
    if (data)
        data->release();

    uuid_unparse(uuid, text);
    OSString *string = OSString::withCString(text);
    if (string) {
        platform->getProvider()->setProperty(kIOPlatformUUIDKey, string);
        platform->publishResource(kIOPlatformUUIDKey, string);
        string->release();
        IOLog("AppleARMPE: IOPlatformUUID %s (%s)\n", text, source);
    }
}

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

    AppleARMPE_publishPlatformUUID(this);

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
