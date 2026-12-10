//
//  AppleARMCPU.cpp
//  AppleARMPlatform
//
//  Created by rms on 5/22/13.
//  Copyright (c) 2013 rms. All rights reserved.
//

/* Same headers as iokit/Kernel/IOCPU.cpp, which also calls processor_start(). */
#include <IOKit/IOLib.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/pwr_mgt/RootDomain.h>
#include <IOKit/IOCPU.h>

#include "AppleARMCPU.h"

#define super IOCPU
OSDefineMetaClassAndStructors(AppleARMCPU, IOCPU);

bool AppleARMCPU::init(OSDictionary * propTable)
{
    if (!super::init(propTable)) {
        panic("IOCPU failed to initialize");
    }
    return true;
}

void AppleARMCPU::ipiHandler(void *refCon, IOService * nub, int source)
{
    if (ipi_handler)
        ipi_handler();
    return;
}

bool AppleARMCPU::start(IOService * provider)
{
    kern_return_t result;

    IOLog("AppleARMCPU::start: Starting ARM CPU IOKit provider...\n");

    /*
     * Uniprocessor port: only the first cpu node becomes the boot CPU. A
     * second instance would replace gIC, the interrupt controller the boot
     * CPU's interrupts are registered with.
     */
    if (gIC) {
        IOLog("AppleARMCPU::start: %s ignored, only the boot CPU is supported\n",
              provider->getName());
        return false;
    }

    if (!super::start(provider)) {
        panic("Failed to start super IOCPU provider");
    }

    gIC = new AppleARMGrandCentral;
    if (!gIC) {
        panic("Failed to alloc class for dumb interrupt controller, we suck hard");
    }

    gIC->initCPUInterruptController(1);
    gIC->attach(this);
    gIC->registerCPUInterruptController();

    setCPUState(kIOCPUStateUninitalized);

    initCPU(true);

    registerService();

    /*
     * Hand this IOCPU to Mach as the boot processor's cpu_id, so that
     * cpu_machine_init() -> PE_cpu_machine_init() reaches initCPU().
     * The ARM ml_processor_register() takes the cpu_id itself (not an
     * ml_processor_info_t) and accepts only the boot CPU.
     */
    result = ml_processor_register((cpu_id_t) this, &machProcessor, &ipi_handler);
    if (result != KERN_SUCCESS) {
        IOLog("AppleARMCPU::start: %s not registered with Mach (0x%x); "
              "only the boot CPU is supported\n", getName(), result);
        return true;
    }
    IOLog("AppleARMCPU::start: registered processor with Mach subsystem.\n");
    processor_start(machProcessor);

    return true;
}

void AppleARMCPU::initCPU(bool boot)
{
    /*
     * Called from start() and again from cpu_machine_init() once Mach
     * starts the processor; install the interrupt handler only once.
     */
    if (getCPUState() == kIOCPUStateRunning)
        return;

    IOLog("AppleARMCPU::initCPU(%p): we are here to serve!\n", this);
    if (gIC) {
        gIC->enableCPUInterrupt(this);
    }
    setCPUState(kIOCPUStateRunning);
}

void AppleARMCPU::quiesceCPU(void)
{
    return;
}

kern_return_t AppleARMCPU::startCPU(vm_offset_t start_paddr, vm_offset_t parg_addr)
{
    return KERN_FAILURE;
}

void AppleARMCPU::haltCPU(void)
{
    return;
}

const OSSymbol *AppleARMCPU::getCPUName(void)
{
    return OSSymbol::withCStringNoCopy("Primary0");
}

/*
 * I AM THOR. THOR HUNGRY, THOR WANT EAT
 *
 * The XNU-2050 version overrode handleInterrupt() only to IOLog() every
 * interrupt, timer ticks included, from interrupt context.  That flooded
 * the log, so the base class handles dispatch directly.
 */
#undef super
#define super IOCPUInterruptController
OSDefineMetaClassAndStructors(AppleARMGrandCentral, IOCPUInterruptController);
