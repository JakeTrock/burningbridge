#ifndef BB_SHARED_RING_H
#define BB_SHARED_RING_H

#include <stdint.h>
#include <stddef.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

enum {
    kBBUSBVendorID             = 0x1A86,
    kBBUSBProductID            = 0xFE0C,
    kBBUSBConfigurationValue   = 1,
    kBBUSBDataInterfaceNumber  = 1,
    kBBUSBEpBulkOut            = 0x02,
    kBBUSBEpBulkIn             = 0x82,

    kBBSharedRingMagic         = 0x42425247U, // 'BBRG'
    kBBSharedRingCapacity      = (1U << 20),  // 1 MiB power-of-2 ring
    kBBSharedRingMask          = (kBBSharedRingCapacity - 1U),

    kBBMemoryTypeRxRing        = 0,
    kBBMaxCommandSize          = 512,
};

enum BBUserClientSelector {
    kBBMethodSendCommand       = 0, // structIn: raw 0xA5 command bytes (<= 512B)
    kBBMethodSetStreamRunning  = 1, // scalarIn[0]: 0 = stop bulk IN pump, 1 = start
    kBBMethodResetRing         = 2, // resets read/write cursors & dropped counter
    kBBMethodGetStatus         = 3, // structOut: BBDriverStatus
};

typedef struct __attribute__((packed)) BBDriverStatus {
    uint32_t usb_online;
    uint32_t stream_running;
    int32_t  last_usb_status;
    uint32_t reserved;
    uint64_t usb_rx_packets;
    uint64_t usb_rx_bytes;
    uint64_t usb_tx_packets;
    uint64_t ring_dropped_bytes;
} BBDriverStatus;

typedef struct BBSharedRing {
    uint32_t          magic;
    uint32_t          capacity;
    volatile uint64_t write_pos;
    volatile uint64_t read_pos;
    volatile uint64_t dropped_bytes;
    volatile uint64_t usb_rx_packets;
    volatile uint32_t usb_online;
    volatile int32_t  last_usb_status;
    uint8_t           _pad[16];
    uint8_t           data[kBBSharedRingCapacity];
} BBSharedRing;

static inline void bb_ring_init(BBSharedRing *ring) {
    memset(ring, 0, 64);
    ring->magic    = kBBSharedRingMagic;
    ring->capacity = kBBSharedRingCapacity;
    __atomic_store_n(&ring->write_pos, 0ULL, __ATOMIC_RELEASE);
    __atomic_store_n(&ring->read_pos, 0ULL, __ATOMIC_RELEASE);
}

static inline void bb_ring_reset(BBSharedRing *ring) {
    uint64_t w = __atomic_load_n(&ring->write_pos, __ATOMIC_ACQUIRE);
    __atomic_store_n(&ring->read_pos, w, __ATOMIC_RELEASE);
    __atomic_store_n(&ring->dropped_bytes, 0ULL, __ATOMIC_RELEASE);
}

static inline uint32_t bb_ring_available_read(const BBSharedRing *ring) {
    uint64_t w = __atomic_load_n(&ring->write_pos, __ATOMIC_ACQUIRE);
    uint64_t r = __atomic_load_n(&ring->read_pos, __ATOMIC_RELAXED);
    uint64_t used = w - r;
    return (used > kBBSharedRingCapacity) ? kBBSharedRingCapacity : (uint32_t)used;
}

static inline uint32_t bb_ring_available_write(const BBSharedRing *ring) {
    uint64_t w = __atomic_load_n(&ring->write_pos, __ATOMIC_RELAXED);
    uint64_t r = __atomic_load_n(&ring->read_pos, __ATOMIC_ACQUIRE);
    uint64_t used = w - r;
    return (used >= kBBSharedRingCapacity) ? 0U : (uint32_t)(kBBSharedRingCapacity - used);
}

// Single-producer write (called on DriverKit USB completion queue).
static inline uint32_t bb_ring_write(BBSharedRing *ring, const uint8_t *src, uint32_t len) {
    uint64_t w = __atomic_load_n(&ring->write_pos, __ATOMIC_RELAXED);
    uint64_t r = __atomic_load_n(&ring->read_pos, __ATOMIC_ACQUIRE);
    uint64_t used = w - r;
    uint32_t free_space = (used >= kBBSharedRingCapacity) ? 0U : (uint32_t)(kBBSharedRingCapacity - used);
    uint32_t to_write = (len <= free_space) ? len : free_space;
    if (to_write < len) {
        __atomic_fetch_add(&ring->dropped_bytes, (uint64_t)(len - to_write), __ATOMIC_RELAXED);
    }
    if (to_write == 0) return 0;

    uint32_t idx   = (uint32_t)(w & kBBSharedRingMask);
    uint32_t first = kBBSharedRingCapacity - idx;
    if (first > to_write) first = to_write;
    memcpy(&ring->data[idx], src, first);
    if (to_write > first) {
        memcpy(&ring->data[0], src + first, to_write - first);
    }
    __atomic_store_n(&ring->write_pos, w + to_write, __ATOMIC_RELEASE);
    return to_write;
}

// Single-consumer read (called in userspace CoreMediaIO / app client).
static inline uint32_t bb_ring_read(BBSharedRing *ring, uint8_t *dst, uint32_t max_len) {
    uint64_t w = __atomic_load_n(&ring->write_pos, __ATOMIC_ACQUIRE);
    uint64_t r = __atomic_load_n(&ring->read_pos, __ATOMIC_RELAXED);
    uint64_t avail64 = w - r;
    if (avail64 == 0 || max_len == 0) return 0;
    if (avail64 > kBBSharedRingCapacity) {
        // Producer should never overrun capacity, but clamp defensively if shared memory was corrupted.
        r = w - kBBSharedRingCapacity;
        avail64 = kBBSharedRingCapacity;
    }
    uint32_t to_read = (avail64 < (uint64_t)max_len) ? (uint32_t)avail64 : max_len;
    uint32_t idx     = (uint32_t)(r & kBBSharedRingMask);
    uint32_t first   = kBBSharedRingCapacity - idx;
    if (first > to_read) first = to_read;
    memcpy(dst, &ring->data[idx], first);
    if (to_read > first) {
        memcpy(dst + first, &ring->data[0], to_read - first);
    }
    __atomic_store_n(&ring->read_pos, r + to_read, __ATOMIC_RELEASE);
    return to_read;
}

#ifdef __cplusplus
}
#endif

#endif // BB_SHARED_RING_H
