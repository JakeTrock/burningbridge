#include <DriverKit/IOLib.h>
#include <DriverKit/IOMemoryMap.h>
#include <DriverKit/OSData.h>
#include <USBDriverKit/USBDriverKit.h>

#include "BurningBridgeUSBDriver.h"
#include "BurningBridgeUSBDriver.iig.cpp"

namespace {
constexpr uint32_t kBulkInSlotCount   = 4;
constexpr uint32_t kBulkInBufferBytes = 16384; // 32 x 512B HS bulk max-packets per transfer
constexpr uint32_t kBulkOutTimeoutMs  = 500;

struct BulkInSlotRef {
    uint32_t slotIndex;
};
} // namespace

struct BurningBridgeUSBDriver_IVars {
    IOUSBHostInterface       * interface;
    IOUSBHostPipe            * pipeIn;
    IOUSBHostPipe            * pipeOut;

    IOBufferMemoryDescriptor * sharedRingMem;
    IOMemoryMap              * sharedRingMap;
    BBSharedRing             * sharedRing;

    IOBufferMemoryDescriptor * txBuf;
    IOMemoryMap              * txMap;
    IOLock                   * txLock;

    IOBufferMemoryDescriptor * rxBuf[kBulkInSlotCount];
    IOMemoryMap              * rxMap[kBulkInSlotCount];
    OSAction                 * rxAction[kBulkInSlotCount];
    bool                       rxInFlight[kBulkInSlotCount];

    volatile uint32_t          stopping;
    volatile uint32_t          streamRunning;
    volatile uint64_t          rxBytes;
    volatile uint64_t          txPackets;
};

bool BurningBridgeUSBDriver::init()
{
    if (!super::init()) return false;
    ivars = IONewZero(BurningBridgeUSBDriver_IVars, 1);
    if (!ivars) return false;
    ivars->txLock = IOLockAlloc();
    if (!ivars->txLock) {
        IOSafeDeleteNULL(ivars, BurningBridgeUSBDriver_IVars, 1);
        return false;
    }
    return true;
}

void BurningBridgeUSBDriver::free()
{
    if (ivars) {
        for (uint32_t i = 0; i < kBulkInSlotCount; ++i) {
            OSSafeReleaseNULL(ivars->rxAction[i]);
            OSSafeReleaseNULL(ivars->rxMap[i]);
            OSSafeReleaseNULL(ivars->rxBuf[i]);
        }
        OSSafeReleaseNULL(ivars->txMap);
        OSSafeReleaseNULL(ivars->txBuf);
        OSSafeReleaseNULL(ivars->sharedRingMap);
        OSSafeReleaseNULL(ivars->sharedRingMem);
        OSSafeReleaseNULL(ivars->pipeIn);
        OSSafeReleaseNULL(ivars->pipeOut);
        OSSafeReleaseNULL(ivars->interface);
        if (ivars->txLock) {
            IOLockFree(ivars->txLock);
            ivars->txLock = nullptr;
        }
        IOSafeDeleteNULL(ivars, BurningBridgeUSBDriver_IVars, 1);
    }
    super::free();
}

static kern_return_t enqueueBulkInSlot(BurningBridgeUSBDriver_IVars * ivars, uint32_t slot)
{
    if (!ivars || !ivars->pipeIn || !ivars->rxBuf[slot] || !ivars->rxAction[slot]) {
        return kIOReturnNotReady;
    }
    if (__atomic_load_n(&ivars->stopping, __ATOMIC_ACQUIRE) ||
        !__atomic_load_n(&ivars->streamRunning, __ATOMIC_ACQUIRE)) {
        return kIOReturnAborted;
    }
    if (ivars->rxInFlight[slot]) return kIOReturnSuccess;

    ivars->rxInFlight[slot] = true;
    // completionTimeoutMs = 0 keeps bulk IN queued continuously without spurious idle timeouts.
    kern_return_t kr = ivars->pipeIn->AsyncIO(ivars->rxBuf[slot], kBulkInBufferBytes, ivars->rxAction[slot], 0);
    if (kr != kIOReturnSuccess) {
        ivars->rxInFlight[slot] = false;
    }
    return kr;
}

kern_return_t IMPL(BurningBridgeUSBDriver, Start)
{
    kern_return_t ret = Start(provider, SUPERDISPATCH);
    if (ret != kIOReturnSuccess) return ret;

    ivars->interface = OSDynamicCast(IOUSBHostInterface, provider);
    if (!ivars->interface) return kIOReturnBadArgument;
    ivars->interface->retain();

    ret = ivars->interface->Open(this, 0, nullptr);
    if (ret != kIOReturnSuccess) return ret;

    ret = ivars->interface->CopyPipe(kBBUSBEpBulkIn, &ivars->pipeIn);
    if (ret != kIOReturnSuccess || !ivars->pipeIn) return kIOReturnNoDevice;

    ret = ivars->interface->CopyPipe(kBBUSBEpBulkOut, &ivars->pipeOut);
    if (ret != kIOReturnSuccess || !ivars->pipeOut) return kIOReturnNoDevice;

    // Allocate 1 MiB + 64B lock-free shared ring mapped into userspace via CopyClientMemoryForType.
    ret = IOBufferMemoryDescriptor::Create(
        kIOMemoryDirectionInOut,
        sizeof(BBSharedRing),
        64,
        &ivars->sharedRingMem);
    if (ret != kIOReturnSuccess || !ivars->sharedRingMem) return kIOReturnNoMemory;

    ret = ivars->sharedRingMem->SetLength(sizeof(BBSharedRing));
    if (ret != kIOReturnSuccess) return ret;

    ret = ivars->sharedRingMem->CreateMapping(0, 0, 0, 0, 0, &ivars->sharedRingMap);
    if (ret != kIOReturnSuccess || !ivars->sharedRingMap) return kIOReturnNoMemory;

    ivars->sharedRing = reinterpret_cast<BBSharedRing *>(ivars->sharedRingMap->GetAddress());
    bb_ring_init(ivars->sharedRing);
    __atomic_store_n(&ivars->sharedRing->usb_online, 1U, __ATOMIC_RELEASE);

    // Allocate command TX DMA buffer on the USB controller.
    ret = ivars->interface->CreateIOBuffer(kIOMemoryDirectionOut, kBBMaxCommandSize, &ivars->txBuf);
    if (ret != kIOReturnSuccess || !ivars->txBuf) return kIOReturnNoMemory;
    ret = ivars->txBuf->CreateMapping(0, 0, 0, 0, 0, &ivars->txMap);
    if (ret != kIOReturnSuccess || !ivars->txMap) return kIOReturnNoMemory;

    // Allocate pipelined 4 x 16 KiB bulk IN DMA buffers & completion OSActions.
    for (uint32_t i = 0; i < kBulkInSlotCount; ++i) {
        ret = ivars->interface->CreateIOBuffer(kIOMemoryDirectionIn, kBulkInBufferBytes, &ivars->rxBuf[i]);
        if (ret != kIOReturnSuccess || !ivars->rxBuf[i]) return kIOReturnNoMemory;

        ret = ivars->rxBuf[i]->SetLength(kBulkInBufferBytes);
        if (ret != kIOReturnSuccess) return ret;

        ret = ivars->rxBuf[i]->CreateMapping(0, 0, 0, 0, 0, &ivars->rxMap[i]);
        if (ret != kIOReturnSuccess || !ivars->rxMap[i]) return kIOReturnNoMemory;

        ret = CreateActionCompleteBulkIn(sizeof(BulkInSlotRef), &ivars->rxAction[i]);
        if (ret != kIOReturnSuccess || !ivars->rxAction[i]) return kIOReturnNoMemory;

        auto * slotRef = reinterpret_cast<BulkInSlotRef *>(ivars->rxAction[i]->GetReference());
        slotRef->slotIndex = i;
    }

    // Start bulk IN pump immediately so control replies (0xBBAA) and isoch packets (0xBB55) arrive with zero setup lag.
    SetBulkStreamRunning(true);
    RegisterService();
    return kIOReturnSuccess;
}

kern_return_t IMPL(BurningBridgeUSBDriver, Stop)
{
    __atomic_store_n(&ivars->stopping, 1U, __ATOMIC_RELEASE);
    __atomic_store_n(&ivars->streamRunning, 0U, __ATOMIC_RELEASE);
    if (ivars->sharedRing) {
        __atomic_store_n(&ivars->sharedRing->usb_online, 0U, __ATOMIC_RELEASE);
    }
    if (ivars->pipeIn)  ivars->pipeIn->Abort(kIOUSBAbortSynchronous, kIOReturnAborted, nullptr);
    if (ivars->pipeOut) ivars->pipeOut->Abort(kIOUSBAbortSynchronous, kIOReturnAborted, nullptr);
    for (uint32_t i = 0; i < kBulkInSlotCount; ++i) {
        if (ivars->rxAction[i]) ivars->rxAction[i]->Cancel(^{});
    }
    if (ivars->interface) {
        ivars->interface->Close(this, 0);
    }
    return Stop(provider, SUPERDISPATCH);
}

kern_return_t IMPL(BurningBridgeUSBDriver, NewUserClient)
{
    (void)type;
    if (!userClient) return kIOReturnBadArgument;
    IOService * clientObj = nullptr;
    kern_return_t ret = Create(this, "UserClientProperties", &clientObj);
    if (ret != kIOReturnSuccess || !clientObj) return ret;

    *userClient = OSDynamicCast(IOUserClient, clientObj);
    if (!*userClient) {
        clientObj->release();
        return kIOReturnUnsupported;
    }
    return kIOReturnSuccess;
}

void IMPL(BurningBridgeUSBDriver, CompleteBulkIn)
{
    (void)completionTimestamp;
    if (!action || !ivars) return;
    auto * slotRef = reinterpret_cast<BulkInSlotRef *>(action->GetReference());
    uint32_t slot = slotRef ? slotRef->slotIndex : 0;
    if (slot < kBulkInSlotCount) {
        ivars->rxInFlight[slot] = false;
    }

    if (ivars->sharedRing) {
        __atomic_store_n(&ivars->sharedRing->last_usb_status, static_cast<int32_t>(status), __ATOMIC_RELEASE);
    }

    if (status == kIOReturnSuccess && actualByteCount > 0 && slot < kBulkInSlotCount && ivars->rxMap[slot]) {
        uint32_t clamped = (actualByteCount <= kBulkInBufferBytes) ? actualByteCount : kBulkInBufferBytes;
        const auto * bytes = reinterpret_cast<const uint8_t *>(ivars->rxMap[slot]->GetAddress());
        if (bytes && ivars->sharedRing) {
            bb_ring_write(ivars->sharedRing, bytes, clamped);
            __atomic_fetch_add(&ivars->sharedRing->usb_rx_packets, 1ULL, __ATOMIC_RELAXED);
            __atomic_fetch_add(&ivars->rxBytes, static_cast<uint64_t>(clamped), __ATOMIC_RELAXED);
        }
    } else if (status != kIOReturnSuccess && status != kIOReturnAborted && status != kIOReturnTimeout) {
        if (ivars->pipeIn && !__atomic_load_n(&ivars->stopping, __ATOMIC_ACQUIRE)) {
            ivars->pipeIn->ClearStall(true);
        }
    }

    if (slot < kBulkInSlotCount &&
        !__atomic_load_n(&ivars->stopping, __ATOMIC_ACQUIRE) &&
        __atomic_load_n(&ivars->streamRunning, __ATOMIC_ACQUIRE) &&
        status != kIOReturnAborted &&
        status != kIOReturnNotResponding) {
        enqueueBulkInSlot(ivars, slot);
    }
}

IOMemoryDescriptor * BurningBridgeUSBDriver::CopySharedRingMemory()
{
    if (!ivars || !ivars->sharedRingMem) return nullptr;
    ivars->sharedRingMem->retain();
    return ivars->sharedRingMem;
}

kern_return_t BurningBridgeUSBDriver::SendBulkCommand(const void * data, uint32_t length)
{
    if (!ivars || !data || length == 0 || length > kBBMaxCommandSize) return kIOReturnBadArgument;
    if (__atomic_load_n(&ivars->stopping, __ATOMIC_ACQUIRE) || !ivars->pipeOut) return kIOReturnNotAttached;

    IOLockLock(ivars->txLock);
    kern_return_t kr = ivars->txBuf->SetLength(length);
    if (kr == kIOReturnSuccess) {
        memcpy(reinterpret_cast<void *>(ivars->txMap->GetAddress()), data, length);
        uint32_t transferred = 0;
        kr = ivars->pipeOut->IO(ivars->txBuf, length, &transferred, kBulkOutTimeoutMs);
        if (kr != kIOReturnSuccess && kr != kIOReturnAborted) {
            ivars->pipeOut->ClearStall(true);
        } else if (kr == kIOReturnSuccess) {
            __atomic_fetch_add(&ivars->txPackets, 1ULL, __ATOMIC_RELAXED);
        }
    }
    IOLockUnlock(ivars->txLock);
    return kr;
}

kern_return_t BurningBridgeUSBDriver::SetBulkStreamRunning(bool running)
{
    if (!ivars) return kIOReturnNotReady;
    if (running) {
        __atomic_store_n(&ivars->streamRunning, 1U, __ATOMIC_RELEASE);
        for (uint32_t i = 0; i < kBulkInSlotCount; ++i) {
            enqueueBulkInSlot(ivars, i);
        }
    } else {
        __atomic_store_n(&ivars->streamRunning, 0U, __ATOMIC_RELEASE);
        if (ivars->pipeIn) {
            ivars->pipeIn->Abort(0, kIOReturnAborted, nullptr);
        }
    }
    return kIOReturnSuccess;
}

kern_return_t BurningBridgeUSBDriver::ResetSharedRing()
{
    if (!ivars || !ivars->sharedRing) return kIOReturnNotReady;
    bb_ring_reset(ivars->sharedRing);
    return kIOReturnSuccess;
}

void BurningBridgeUSBDriver::GetDriverStatus(BBDriverStatus * outStatus)
{
    if (!outStatus) return;
    memset(outStatus, 0, sizeof(*outStatus));
    if (!ivars || !ivars->sharedRing) return;
    outStatus->usb_online         = __atomic_load_n(&ivars->sharedRing->usb_online, __ATOMIC_ACQUIRE);
    outStatus->stream_running     = __atomic_load_n(&ivars->streamRunning, __ATOMIC_ACQUIRE);
    outStatus->last_usb_status    = __atomic_load_n(&ivars->sharedRing->last_usb_status, __ATOMIC_ACQUIRE);
    outStatus->usb_rx_packets     = __atomic_load_n(&ivars->sharedRing->usb_rx_packets, __ATOMIC_RELAXED);
    outStatus->usb_rx_bytes       = __atomic_load_n(&ivars->rxBytes, __ATOMIC_RELAXED);
    outStatus->usb_tx_packets     = __atomic_load_n(&ivars->txPackets, __ATOMIC_RELAXED);
    outStatus->ring_dropped_bytes = __atomic_load_n(&ivars->sharedRing->dropped_bytes, __ATOMIC_RELAXED);
}
