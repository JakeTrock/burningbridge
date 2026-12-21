#include <DriverKit/IOLib.h>
#include <DriverKit/IOMemoryMap.h>
#include <DriverKit/OSData.h>

#include "BurningBridgeUSBDriver.h"
#include "BurningBridgeUserClient.h"
#include "BurningBridgeUserClient.iig.cpp"

struct BurningBridgeUserClient_IVars {
    BurningBridgeUSBDriver * driver;
};

bool BurningBridgeUserClient::init()
{
    if (!super::init()) return false;
    ivars = IONewZero(BurningBridgeUserClient_IVars, 1);
    return ivars != nullptr;
}

void BurningBridgeUserClient::free()
{
    if (ivars) {
        OSSafeReleaseNULL(ivars->driver);
        IOSafeDeleteNULL(ivars, BurningBridgeUserClient_IVars, 1);
    }
    super::free();
}

kern_return_t IMPL(BurningBridgeUserClient, Start)
{
    kern_return_t ret = Start(provider, SUPERDISPATCH);
    if (ret != kIOReturnSuccess) return ret;

    ivars->driver = OSDynamicCast(BurningBridgeUSBDriver, provider);
    if (!ivars->driver) return kIOReturnBadArgument;
    ivars->driver->retain();
    return kIOReturnSuccess;
}

kern_return_t IMPL(BurningBridgeUserClient, Stop)
{
    OSSafeReleaseNULL(ivars->driver);
    return Stop(provider, SUPERDISPATCH);
}

kern_return_t BurningBridgeUserClient::ExternalMethod(
    uint64_t                            selector,
    IOUserClientMethodArguments       * arguments,
    const IOUserClientMethodDispatch  * dispatch,
    OSObject                          * target,
    void                              * reference)
{
    (void)dispatch;
    (void)target;
    (void)reference;

    if (!ivars || !ivars->driver || !arguments) return kIOReturnNotReady;

    switch (selector) {
        case kBBMethodSendCommand: {
            if (arguments->structureInput) {
                const void * ptr = arguments->structureInput->getBytesNoCopy();
                size_t len = arguments->structureInput->getLength();
                if (!ptr || len == 0 || len > kBBMaxCommandSize) return kIOReturnBadArgument;
                return ivars->driver->SendBulkCommand(ptr, static_cast<uint32_t>(len));
            }
            if (arguments->structureInputDescriptor) {
                IOMemoryMap * map = nullptr;
                kern_return_t kr = arguments->structureInputDescriptor->CreateMapping(0, 0, 0, 0, 0, &map);
                if (kr != kIOReturnSuccess || !map) return kIOReturnVMError;
                uint64_t len = map->GetLength();
                if (len == 0 || len > kBBMaxCommandSize) {
                    map->release();
                    return kIOReturnBadArgument;
                }
                kr = ivars->driver->SendBulkCommand(
                    reinterpret_cast<const void *>(map->GetAddress()),
                    static_cast<uint32_t>(len));
                map->release();
                return kr;
            }
            return kIOReturnBadArgument;
        }

        case kBBMethodSetStreamRunning: {
            if (!arguments->scalarInput || arguments->scalarInputCount < 1) return kIOReturnBadArgument;
            return ivars->driver->SetBulkStreamRunning(arguments->scalarInput[0] != 0);
        }

        case kBBMethodResetRing: {
            return ivars->driver->ResetSharedRing();
        }

        case kBBMethodGetStatus: {
            if (arguments->structureOutputMaximumSize < sizeof(BBDriverStatus)) {
                return kIOReturnBadArgument;
            }
            BBDriverStatus st{};
            ivars->driver->GetDriverStatus(&st);
            OSData * data = OSData::withBytes(&st, sizeof(st));
            if (!data) return kIOReturnNoMemory;
            arguments->structureOutput = data;
            return kIOReturnSuccess;
        }

        default:
            return kIOReturnUnsupported;
    }
}

kern_return_t IMPL(BurningBridgeUserClient, CopyClientMemoryForType)
{
    if (!ivars || !ivars->driver || !options || !memory) return kIOReturnBadArgument;
    if (type != kBBMemoryTypeRxRing) return kIOReturnUnsupported;

    IOMemoryDescriptor * mem = ivars->driver->CopySharedRingMemory();
    if (!mem) return kIOReturnNoMemory;

    // Userspace writes read_pos cursor atomically, so map read-write (options = 0).
    *options = 0;
    *memory  = mem;
    return kIOReturnSuccess;
}
