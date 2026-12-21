#ifndef BB_WINDOWS_CORE_HPP
#define BB_WINDOWS_CORE_HPP

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <functional>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace bb {

constexpr uint16_t kUSBVendorID            = 0x1A86;
constexpr uint16_t kUSBProductID           = 0xFE0C;
constexpr int      kUSBDataInterfaceNumber = 1;
constexpr uint8_t  kUSBEpBulkOut           = 0x02;
constexpr uint8_t  kUSBEpBulkIn            = 0x82;

/// Fills a packed `NV12` (`Y` plane followed by interleaved `UV` plane) standby frame (`width` & `height` even).
inline void fillStandbyNV12(std::vector<uint8_t> &dst, int width, int height, int phase) {
    size_t ySize  = static_cast<size_t>(width) * static_cast<size_t>(height);
    size_t uvSize = ySize / 2U;
    if (dst.size() != ySize + uvSize) dst.resize(ySize + uvSize);

    uint8_t *yPlane  = dst.data();
    uint8_t *uvPlane = dst.data() + ySize;
    std::memset(yPlane, 28, ySize);
    std::memset(uvPlane, 128, uvSize);

    int barH   = std::max(8, (height / 36) & ~1);
    int yStart = std::max(0, (height - barH * 2) & ~1);
    int yEnd   = std::min(height, yStart + barH);
    int emberX = (phase * 16) % std::max(width, 1);
    int emberW = std::max(48, width / 10);

    for (int y = yStart; y < yEnd; ++y) {
        uint8_t *yRow  = yPlane + static_cast<size_t>(y) * static_cast<size_t>(width);
        uint8_t *uvRow = uvPlane + static_cast<size_t>(y / 2) * static_cast<size_t>(width);
        for (int x = 0; x + 1 < width; x += 2) {
            if (std::abs(x - emberX) < emberW) {
                yRow[x]      = 148;
                yRow[x + 1]  = 148;
                uvRow[x]     = 64;  // Cb (U)
                uvRow[x + 1] = 212; // Cr (V)
            }
        }
    }
}

/// Lock-free Single-Producer Single-Consumer power-of-2 byte ring buffer.
class BBSpscRing {
public:
    explicit BBSpscRing(size_t capacityPow2 = (1U << 20))
        : cap_(capacityPow2), mask_(capacityPow2 - 1), buf_(capacityPow2, 0) {
        if ((capacityPow2 & mask_) != 0 || capacityPow2 == 0) {
            throw std::invalid_argument("BBSpscRing capacity must be a power of 2");
        }
    }

    void reset() noexcept {
        uint64_t w = writePos_.load(std::memory_order_acquire);
        readPos_.store(w, std::memory_order_release);
        dropped_.store(0, std::memory_order_release);
    }

    size_t availableRead() const noexcept {
        uint64_t w = writePos_.load(std::memory_order_acquire);
        uint64_t r = readPos_.load(std::memory_order_relaxed);
        uint64_t used = w - r;
        return (used > cap_) ? cap_ : static_cast<size_t>(used);
    }

    size_t availableWrite() const noexcept {
        uint64_t w = writePos_.load(std::memory_order_relaxed);
        uint64_t r = readPos_.load(std::memory_order_acquire);
        uint64_t used = w - r;
        return (used >= cap_) ? 0 : static_cast<size_t>(cap_ - used);
    }

    size_t write(const uint8_t *src, size_t len) noexcept {
        uint64_t w = writePos_.load(std::memory_order_relaxed);
        uint64_t r = readPos_.load(std::memory_order_acquire);
        uint64_t used = w - r;
        size_t freeSpace = (used >= cap_) ? 0 : static_cast<size_t>(cap_ - used);
        size_t toWrite = std::min(len, freeSpace);
        if (toWrite < len) {
            dropped_.fetch_add(len - toWrite, std::memory_order_relaxed);
        }
        if (toWrite == 0) return 0;

        size_t idx = static_cast<size_t>(w & mask_);
        size_t first = std::min(toWrite, cap_ - idx);
        std::memcpy(&buf_[idx], src, first);
        if (toWrite > first) {
            std::memcpy(&buf_[0], src + first, toWrite - first);
        }
        writePos_.store(w + toWrite, std::memory_order_release);
        return toWrite;
    }

    size_t read(uint8_t *dst, size_t maxLen) noexcept {
        uint64_t w = writePos_.load(std::memory_order_acquire);
        uint64_t r = readPos_.load(std::memory_order_relaxed);
        uint64_t avail = w - r;
        if (avail == 0 || maxLen == 0) return 0;
        if (avail > cap_) {
            r = w - cap_;
            avail = cap_;
        }
        size_t toRead = std::min(static_cast<size_t>(avail), maxLen);
        size_t idx = static_cast<size_t>(r & mask_);
        size_t first = std::min(toRead, cap_ - idx);
        std::memcpy(dst, &buf_[idx], first);
        if (toRead > first) {
            std::memcpy(dst + first, &buf_[0], toRead - first);
        }
        readPos_.store(r + toRead, std::memory_order_release);
        return toRead;
    }

    uint64_t droppedBytes() const noexcept { return dropped_.load(std::memory_order_relaxed); }

private:
    size_t cap_;
    size_t mask_;
    std::vector<uint8_t> buf_;
    alignas(64) std::atomic<uint64_t> writePos_{0};
    alignas(64) std::atomic<uint64_t> readPos_{0};
    std::atomic<uint64_t> dropped_{0};
};

class CRC32 {
public:
    static constexpr uint32_t kValidResidue = 0xC704DD7BU;

    static uint32_t compute(const uint8_t *data, size_t len) noexcept {
        static const std::array<uint32_t, 256> tab = makeTable();
        uint32_t crc = 0xFFFFFFFFU;
        for (size_t i = 0; i < len; ++i) {
            crc = (crc << 8) ^ tab[((crc >> 24) ^ data[i]) & 0xFFU];
        }
        return crc;
    }

    static void appendWireCRC(std::vector<uint8_t> &pkt, size_t startOffset, size_t len) {
        uint32_t inv = ~compute(pkt.data() + startOffset, len);
        pkt.push_back(static_cast<uint8_t>((inv >> 24) & 0xFFU));
        pkt.push_back(static_cast<uint8_t>((inv >> 16) & 0xFFU));
        pkt.push_back(static_cast<uint8_t>((inv >> 8) & 0xFFU));
        pkt.push_back(static_cast<uint8_t>(inv & 0xFFU));
    }

private:
    static std::array<uint32_t, 256> makeTable() noexcept {
        std::array<uint32_t, 256> t{};
        for (uint32_t b = 0; b < 256; ++b) {
            uint32_t c = b << 24;
            for (int k = 0; k < 8; ++k) {
                c = (c & 0x80000000U) ? ((c << 1) ^ 0x04C11DB7U) : (c << 1);
            }
            t[b] = c;
        }
        return t;
    }
};

struct WireFrame {
    bool isIsoch = false;
    uint8_t opcode = 0;
    uint8_t seq = 0;
    std::vector<uint8_t> payload;
};

class FrameParser {
public:
    void reset() { buf_.clear(); }

    std::vector<WireFrame> feed(const uint8_t *data, size_t len) {
        std::vector<WireFrame> out;
        if (len == 0) return out;
        buf_.insert(buf_.end(), data, data + len);

        size_t pos = 0;
        while (pos + 4 <= buf_.size()) {
            uint8_t b0 = buf_[pos];
            uint8_t b1 = buf_[pos + 1];
            if (b0 != 0xBBU || (b1 != 0x55U && b1 != 0xAAU)) {
                size_t sync = findNextSync(pos + 1);
                if (sync != std::string::npos) {
                    pos = sync;
                    continue;
                }
                bool keepLast = (buf_.back() == 0xBBU);
                buf_.clear();
                if (keepLast) buf_.push_back(0xBBU);
                return out;
            }

            uint16_t plen = static_cast<uint16_t>(buf_[pos + 2]) |
                            static_cast<uint16_t>(static_cast<uint16_t>(buf_[pos + 3]) << 8);
            if (plen > 2048U) {
                pos += 2;
                continue;
            }
            size_t wireLen = (b1 == 0x55U) ? ((static_cast<size_t>(plen) + 1U) & ~size_t(1U)) : plen;
            if (pos + 4 + wireLen > buf_.size()) {
                break;
            }

            const uint8_t *p = buf_.data() + pos + 4;
            if (b1 == 0x55U) {
                WireFrame f;
                f.isIsoch = true;
                f.payload.assign(p, p + plen);
                out.push_back(std::move(f));
            } else if (plen >= 2) {
                WireFrame f;
                f.isIsoch = false;
                f.opcode = p[0];
                f.seq = p[1];
                f.payload.assign(p + 2, p + plen);
                out.push_back(std::move(f));
            }
            pos += 4 + wireLen;
        }
        if (pos > 0) {
            buf_.erase(buf_.begin(), buf_.begin() + static_cast<std::ptrdiff_t>(pos));
        }
        return out;
    }

private:
    std::vector<uint8_t> buf_;

    size_t findNextSync(size_t start) const noexcept {
        for (size_t i = start; i + 1 < buf_.size(); ++i) {
            if (buf_[i] == 0xBBU && (buf_[i + 1] == 0x55U || buf_[i + 1] == 0xAAU)) {
                return i;
            }
        }
        return std::string::npos;
    }
};

struct DeviceStatus {
    uint8_t  magic = 0;
    uint8_t  status = 0;
    uint8_t  ctrl = 0;
    uint16_t localNodeID = 0;
    bool     isRoot = false;
    bool     cmEnabled = false;
    bool     hdvFilterEnabled = false;
    bool     autoAckEnabled = false;
    bool     peerActive = false;
    const char *lastSpeed = "S100";
    uint16_t fifoCount = 0;
    uint16_t cmSent = 0;
    uint32_t cycleTime = 0;
    uint32_t hwBytes = 0;
    uint32_t hwPackets = 0;
    uint32_t hwCrcOk = 0;
    uint32_t irmBandwidth = 0;
    uint32_t asyncServed = 0;
    uint32_t streamedBytes = 0;

    static uint32_t be32(const uint8_t *p) noexcept {
        return (static_cast<uint32_t>(p[0]) << 24) |
               (static_cast<uint32_t>(p[1]) << 16) |
               (static_cast<uint32_t>(p[2]) << 8) |
               static_cast<uint32_t>(p[3]);
    }

    static DeviceStatus parse(const std::vector<uint8_t> &b) {
        if (b.size() < 54) throw std::runtime_error("CMD_GET_STATUS payload < 54 bytes");
        static const char *speeds[4] = {"S100", "S200", "S400", "S400"};
        DeviceStatus st;
        st.magic            = b[0];
        st.status           = b[1];
        st.ctrl             = b[2];
        st.localNodeID      = static_cast<uint16_t>(b[3]) | static_cast<uint16_t>(static_cast<uint16_t>(b[4]) << 8);
        st.isRoot           = b[5] != 0;
        st.cmEnabled        = (b[2] & 0x80U) != 0;
        st.hdvFilterEnabled = (b[2] & 0x40U) != 0;
        st.autoAckEnabled   = (b[2] & 0x20U) != 0;
        st.peerActive       = (b[1] & 0x04U) == 0;
        st.lastSpeed        = speeds[b[1] & 0x03U];
        st.fifoCount        = static_cast<uint16_t>(b[6]) | static_cast<uint16_t>(static_cast<uint16_t>(b[7]) << 8);
        st.cmSent           = static_cast<uint16_t>(b[8]) | static_cast<uint16_t>(static_cast<uint16_t>(b[9]) << 8);
        st.cycleTime        = be32(&b[10]);
        st.hwBytes          = be32(&b[14]);
        st.hwPackets        = be32(&b[18]);
        st.hwCrcOk          = be32(&b[22]);
        st.irmBandwidth     = be32(&b[26]);
        st.asyncServed      = be32(&b[38]);
        st.streamedBytes    = be32(&b[42]);
        return st;
    }
};

struct PeerInfo {
    uint16_t nodeID = 0;
    uint64_t guid = 0;
    uint32_t oPCR0 = 0;
};

enum class AVCVTRCommand { Play, Pause, Stop, Rewind, FastForward };

inline std::vector<uint8_t> avcVtrFcpBytes(AVCVTRCommand cmd) {
    switch (cmd) {
        case AVCVTRCommand::Play:        return {0x00, 0x20, 0xC3, 0x75};
        case AVCVTRCommand::Pause:       return {0x00, 0x20, 0xC3, 0x7D};
        case AVCVTRCommand::Stop:        return {0x00, 0x20, 0xC4, 0x60};
        case AVCVTRCommand::Rewind:      return {0x00, 0x20, 0xC4, 0x65};
        case AVCVTRCommand::FastForward: return {0x00, 0x20, 0xC4, 0x75};
    }
    return {0x00, 0x20, 0xC4, 0x60};
}

namespace pkt1394 {

inline std::vector<uint8_t> readQuadlet(uint16_t srcNode, uint16_t dstNode, uint8_t tlabel, uint64_t offset) {
    uint16_t offHi = static_cast<uint16_t>((offset >> 32) & 0xFFFFU);
    uint32_t offLo = static_cast<uint32_t>(offset & 0xFFFFFFFFULL);
    std::vector<uint8_t> pkt = {
        static_cast<uint8_t>(dstNode >> 8), static_cast<uint8_t>(dstNode & 0xFFU),
        static_cast<uint8_t>(((tlabel & 0x3FU) << 2) | 0x01U),
        0x40U,
        static_cast<uint8_t>(srcNode >> 8), static_cast<uint8_t>(srcNode & 0xFFU),
        static_cast<uint8_t>(offHi >> 8), static_cast<uint8_t>(offHi & 0xFFU),
        static_cast<uint8_t>((offLo >> 24) & 0xFFU), static_cast<uint8_t>((offLo >> 16) & 0xFFU),
        static_cast<uint8_t>((offLo >> 8) & 0xFFU), static_cast<uint8_t>(offLo & 0xFFU),
    };
    CRC32::appendWireCRC(pkt, 0, 12);
    return pkt;
}

inline std::vector<uint8_t> lockCompareSwap(
    uint16_t srcNode, uint16_t dstNode, uint8_t tlabel, uint64_t offset, uint32_t argVal, uint32_t dataVal) {
    uint16_t offHi = static_cast<uint16_t>((offset >> 32) & 0xFFFFU);
    uint32_t offLo = static_cast<uint32_t>(offset & 0xFFFFFFFFULL);
    std::vector<uint8_t> pkt = {
        static_cast<uint8_t>(dstNode >> 8), static_cast<uint8_t>(dstNode & 0xFFU),
        static_cast<uint8_t>(((tlabel & 0x3FU) << 2) | 0x01U),
        0x90U,
        static_cast<uint8_t>(srcNode >> 8), static_cast<uint8_t>(srcNode & 0xFFU),
        static_cast<uint8_t>(offHi >> 8), static_cast<uint8_t>(offHi & 0xFFU),
        static_cast<uint8_t>((offLo >> 24) & 0xFFU), static_cast<uint8_t>((offLo >> 16) & 0xFFU),
        static_cast<uint8_t>((offLo >> 8) & 0xFFU), static_cast<uint8_t>(offLo & 0xFFU),
        0x00U, 0x08U,
        0x00U, 0x02U,
    };
    CRC32::appendWireCRC(pkt, 0, 16);
    size_t payOff = pkt.size();
    for (uint32_t v : {argVal, dataVal}) {
        pkt.push_back(static_cast<uint8_t>((v >> 24) & 0xFFU));
        pkt.push_back(static_cast<uint8_t>((v >> 16) & 0xFFU));
        pkt.push_back(static_cast<uint8_t>((v >> 8) & 0xFFU));
        pkt.push_back(static_cast<uint8_t>(v & 0xFFU));
    }
    CRC32::appendWireCRC(pkt, payOff, 8);
    return pkt;
}

inline std::vector<uint8_t> fcpWriteBlock(
    uint16_t srcNode, uint16_t dstNode, uint8_t tlabel, std::vector<uint8_t> fcp) {
    while (fcp.size() % 4 != 0) fcp.push_back(0x00U);
    constexpr uint64_t offset = 0xFFFFF0000B00ULL;
    uint16_t offHi = static_cast<uint16_t>((offset >> 32) & 0xFFFFU);
    uint32_t offLo = static_cast<uint32_t>(offset & 0xFFFFFFFFULL);
    uint16_t dlen  = static_cast<uint16_t>(fcp.size());
    std::vector<uint8_t> pkt = {
        static_cast<uint8_t>(dstNode >> 8), static_cast<uint8_t>(dstNode & 0xFFU),
        static_cast<uint8_t>(((tlabel & 0x3FU) << 2) | 0x01U),
        0x10U,
        static_cast<uint8_t>(srcNode >> 8), static_cast<uint8_t>(srcNode & 0xFFU),
        static_cast<uint8_t>(offHi >> 8), static_cast<uint8_t>(offHi & 0xFFU),
        static_cast<uint8_t>((offLo >> 24) & 0xFFU), static_cast<uint8_t>((offLo >> 16) & 0xFFU),
        static_cast<uint8_t>((offLo >> 8) & 0xFFU), static_cast<uint8_t>(offLo & 0xFFU),
        static_cast<uint8_t>(dlen >> 8), static_cast<uint8_t>(dlen & 0xFFU),
        0x00U, 0x00U,
    };
    CRC32::appendWireCRC(pkt, 0, 16);
    size_t payOff = pkt.size();
    pkt.insert(pkt.end(), fcp.begin(), fcp.end());
    CRC32::appendWireCRC(pkt, payOff, fcp.size());
    return pkt;
}

} // namespace pkt1394

class BBTransport {
public:
    virtual ~BBTransport() = default;
    virtual std::string name() const = 0;
    virtual void write(const uint8_t *data, size_t len) = 0;
    virtual size_t readAvailable(uint8_t *dst, size_t maxLen) = 0;
    virtual void resetRx() = 0;
    virtual void close() = 0;
};

class BBSession {
public:
    std::function<void(const std::vector<uint8_t> &)> onIsochPacket;

    explicit BBSession(BBTransport &transport) : transport_(transport) {
        enterBinaryMode();
    }

    BBTransport &transport() noexcept { return transport_; }

    size_t pumpIncoming(size_t maxBytes = 65536) {
        std::vector<std::vector<uint8_t>> isochBatch;
        std::vector<uint8_t> scratch(std::min<size_t>(maxBytes, 65536));
        size_t n = 0;
        std::function<void(const std::vector<uint8_t> &)> cb;
        {
            std::lock_guard<std::mutex> lk(mtx_);
            n = transport_.readAvailable(scratch.data(), scratch.size());
            if (n > 0) {
                for (auto &f : parser_.feed(scratch.data(), n)) {
                    if (f.isIsoch) {
                        isochBatch.push_back(std::move(f.payload));
                    } else {
                        if (pendingReplies_.size() > 32) pendingReplies_.erase(pendingReplies_.begin());
                        pendingReplies_.push_back(std::move(f));
                    }
                }
            }
            cb = onIsochPacket;
        }
        if (cb) {
            for (const auto &p : isochBatch) cb(p);
        }
        return n;
    }

    std::vector<uint8_t> command(uint8_t opcode, const std::vector<uint8_t> &args = {}, int timeoutMs = 500) {
        std::vector<std::vector<uint8_t>> isochOutside;
        std::function<void(const std::vector<uint8_t> &)> cb;
        std::optional<std::vector<uint8_t>> matched;

        std::unique_lock<std::mutex> lk(mtx_);
        uint8_t s = nextSeq();
        std::vector<uint8_t> pkt = {0xA5U, opcode, s};
        if (opcode == 0xB1U) {
            pkt.push_back(static_cast<uint8_t>(args.size() & 0xFFU));
            pkt.push_back(static_cast<uint8_t>((args.size() >> 8) & 0xFFU));
        } else {
            pkt.push_back(static_cast<uint8_t>(std::min<size_t>(args.size(), 255)));
        }
        pkt.insert(pkt.end(), args.begin(), args.end());
        transport_.write(pkt.data(), pkt.size());

        auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeoutMs);
        std::array<uint8_t, 16384> scratch{};
        while (std::chrono::steady_clock::now() < deadline) {
            for (auto it = pendingReplies_.begin(); it != pendingReplies_.end(); ++it) {
                if (it->opcode == opcode && it->seq == s) {
                    matched = std::move(it->payload);
                    pendingReplies_.erase(it);
                    break;
                }
            }
            if (matched.has_value()) break;

            size_t n = transport_.readAvailable(scratch.data(), scratch.size());
            if (n == 0) {
                lk.unlock();
                std::this_thread::sleep_for(std::chrono::microseconds(1500));
                lk.lock();
                continue;
            }
            for (auto &f : parser_.feed(scratch.data(), n)) {
                if (f.isIsoch) {
                    isochOutside.push_back(std::move(f.payload));
                } else if (!matched.has_value() && f.opcode == opcode && f.seq == s) {
                    matched = std::move(f.payload);
                } else {
                    if (pendingReplies_.size() > 32) pendingReplies_.erase(pendingReplies_.begin());
                    pendingReplies_.push_back(std::move(f));
                }
            }
            if (matched.has_value()) break;
        }
        cb = onIsochPacket;
        lk.unlock();

        if (cb) {
            for (const auto &p : isochOutside) cb(p);
        }
        if (!matched.has_value()) {
            throw std::runtime_error("Timeout waiting for BurningBridge opcode reply");
        }
        return *matched;
    }

    DeviceStatus getStatus() { return DeviceStatus::parse(command(0x01U)); }

    void setMode(bool stream, bool nonEmptyFilter = true, bool clear = false, bool busReset = false) {
        uint8_t flags = 0;
        if (stream) flags |= 0x01U;
        flags |= nonEmptyFilter ? 0x02U : 0x08U;
        if (clear) flags |= 0x04U;
        if (busReset) flags |= 0x10U;
        command(0x02U, {flags}, 1000);
    }

    static uint16_t peerNodeID(const DeviceStatus &st) noexcept {
        return ((st.localNodeID & 0x3FU) != 0) ? 0xFFC0U : 0xFFC1U;
    }

    uint32_t readQuadlet(uint16_t dstNode, uint64_t offset, uint8_t speed = 0, int retries = 3) {
        uint16_t srcNode = getStatus().localNodeID;
        for (int attempt = 0; attempt < retries; ++attempt) {
            auto prePoll = command(0x04U);
            uint8_t preSeq = prePoll.empty() ? 0 : prePoll[0];
            uint8_t tl = nextTLabelLocked();
            auto wire = pkt1394::readQuadlet(srcNode, dstNode, tl, offset);
            std::vector<uint8_t> args = {speed, 0x01U};
            args.insert(args.end(), wire.begin(), wire.end());
            command(0x03U, args);
            try {
                auto resp = waitAsyncResponse(preSeq, 200);
                uint8_t rcode = (resp[6] >> 4) & 0x0FU;
                if (rcode != 0) throw std::runtime_error("ReadQuadlet non-zero rcode");
                return DeviceStatus::be32(&resp[12]);
            } catch (...) {
                if (attempt + 1 == retries) throw;
                std::this_thread::sleep_for(std::chrono::milliseconds(8));
            }
        }
        throw std::runtime_error("ReadQuadlet failed");
    }

    uint32_t lockCompareSwap(
        uint16_t dstNode, uint64_t offset, uint32_t argVal, uint32_t dataVal, uint8_t speed = 0, int retries = 3) {
        uint16_t srcNode = getStatus().localNodeID;
        for (int attempt = 0; attempt < retries; ++attempt) {
            auto prePoll = command(0x04U);
            uint8_t preSeq = prePoll.empty() ? 0 : prePoll[0];
            uint8_t tl = nextTLabelLocked();
            auto wire = pkt1394::lockCompareSwap(srcNode, dstNode, tl, offset, argVal, dataVal);
            std::vector<uint8_t> args = {speed, 0x01U};
            args.insert(args.end(), wire.begin(), wire.end());
            command(0x03U, args);
            try {
                auto resp = waitAsyncResponse(preSeq, 200);
                uint8_t rcode = (resp[6] >> 4) & 0x0FU;
                if (rcode != 0 || resp.size() < 24) throw std::runtime_error("LockCompareSwap non-zero rcode");
                return DeviceStatus::be32(&resp[20]);
            } catch (...) {
                if (attempt + 1 == retries) throw;
                std::this_thread::sleep_for(std::chrono::milliseconds(8));
            }
        }
        throw std::runtime_error("LockCompareSwap failed");
    }

    std::optional<PeerInfo> probePeer() {
        auto st = getStatus();
        if (!st.peerActive) return std::nullopt;
        uint16_t peer = peerNodeID(st);
        uint32_t ghi   = readQuadlet(peer, 0xFFFFF000040CULL);
        uint32_t glo   = readQuadlet(peer, 0xFFFFF0000410ULL);
        uint32_t opcr0 = readQuadlet(peer, 0xFFFFF0000904ULL);
        return PeerInfo{peer, (static_cast<uint64_t>(ghi) << 32) | glo, opcr0};
    }

    void startCMPStream(uint8_t channel = 63) {
        auto st = getStatus();
        if (st.peerActive) {
            uint16_t peer = peerNodeID(st);
            try {
                uint32_t cur = readQuadlet(peer, 0xFFFFF0000904ULL);
                uint32_t mask = (1U << 30) | (0x3FU << 24) | (0x3FU << 16);
                uint32_t nxt = (cur & ~mask) | (1U << 24) | (static_cast<uint32_t>(channel & 0x3FU) << 16);
                lockCompareSwap(peer, 0xFFFFF0000904ULL, cur, nxt);
            } catch (...) {}
        }
        setMode(true, true, true, false);
    }

    void stopCMPStream() {
        try { setMode(false, true, false, false); } catch (...) {}
        try {
            auto st = getStatus();
            if (st.peerActive) {
                uint16_t peer = peerNodeID(st);
                uint32_t cur = readQuadlet(peer, 0xFFFFF0000904ULL);
                uint32_t nxt = cur & ~((1U << 30) | (0x3FU << 24));
                lockCompareSwap(peer, 0xFFFFF0000904ULL, cur, nxt);
            }
        } catch (...) {}
    }

    std::vector<uint8_t> sendAVCVTR(AVCVTRCommand vtrCmd, uint8_t speed = 0) {
        auto st = getStatus();
        if (!st.peerActive) throw std::runtime_error("No active 1394 peer on bus");
        uint16_t peer = peerNodeID(st);
        auto poll0 = command(0x04U);
        size_t al0 = (poll0.size() >= 2) ? poll0[1] : 0;
        uint8_t preFcpSeq = (poll0.size() > 2 + al0) ? poll0[2 + al0] : 0;

        uint8_t tl = nextTLabelLocked();
        auto wire = pkt1394::fcpWriteBlock(st.localNodeID, peer, tl, avcVtrFcpBytes(vtrCmd));
        std::vector<uint8_t> args = {speed, 0x03U};
        args.insert(args.end(), wire.begin(), wire.end());
        command(0x03U, args);

        auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(250);
        while (std::chrono::steady_clock::now() < deadline) {
            auto r = command(0x04U);
            size_t al = (r.size() >= 2) ? r[1] : 0;
            if (r.size() >= 4 + al) {
                uint8_t fseq = r[2 + al];
                size_t flen  = r[3 + al];
                if (fseq != preFcpSeq && flen > 0 && r.size() >= 4 + al + flen) {
                    return std::vector<uint8_t>(r.begin() + static_cast<std::ptrdiff_t>(4 + al),
                                                r.begin() + static_cast<std::ptrdiff_t>(4 + al + flen));
                }
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(6));
        }
        throw std::runtime_error("AV/C FCP_RESPONSE timeout");
    }

private:
    BBTransport &transport_;
    std::mutex mtx_;
    FrameParser parser_;
    uint8_t seq_ = 1;
    uint8_t tlabel_ = 1;
    std::vector<WireFrame> pendingReplies_;

    uint8_t nextSeq() noexcept {
        uint8_t s = seq_;
        seq_ = static_cast<uint8_t>(seq_ + 1U);
        if (seq_ == 0) seq_ = 1;
        return s;
    }

    uint8_t nextTLabelLocked() {
        std::lock_guard<std::mutex> lk(mtx_);
        uint8_t tl = tlabel_;
        tlabel_ = static_cast<uint8_t>((tlabel_ + 1U) & 0x3FU);
        return tl;
    }

    void enterBinaryMode() {
        std::lock_guard<std::mutex> lk(mtx_);
        transport_.resetRx();
        parser_.reset();
        uint8_t s = nextSeq();
        const uint8_t enterCmd[5] = {0xA5U, 0x02U, s, 0x01U, 0x02U};
        transport_.write(enterCmd, sizeof(enterCmd));

        auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(250);
        std::array<uint8_t, 16384> scratch{};
        while (std::chrono::steady_clock::now() < deadline) {
            size_t n = transport_.readAvailable(scratch.data(), scratch.size());
            if (n == 0) {
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
                continue;
            }
            for (const auto &f : parser_.feed(scratch.data(), n)) {
                if (!f.isIsoch && f.opcode == 0x02U && f.seq == s) {
                    pendingReplies_.clear();
                    return;
                }
            }
        }
        pendingReplies_.clear();
    }

    std::vector<uint8_t> waitAsyncResponse(uint8_t prevSeq, int timeoutMs) {
        auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeoutMs);
        while (std::chrono::steady_clock::now() < deadline) {
            auto r = command(0x04U);
            if (r.size() >= 2) {
                uint8_t aseq = r[0];
                size_t alen  = r[1];
                if (aseq != prevSeq && alen >= 16 && r.size() >= 2 + alen) {
                    return std::vector<uint8_t>(r.begin() + 2, r.begin() + static_cast<std::ptrdiff_t>(2 + alen));
                }
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(4));
        }
        throw std::runtime_error("1394 Async response timeout");
    }
};

struct DemuxedFrame {
    enum class Codec { MPEG2Video, DV25 } codec = Codec::MPEG2Video;
    std::vector<uint8_t> data;
    int width = 1440;
    int height = 1080;
    bool isPAL = false;
    int64_t pts90k = -1;
};

class IEC61883Demuxer {
public:
    uint64_t validIsochPackets = 0;
    uint64_t crcRejectedPackets = 0;
    std::function<void(const uint8_t *, size_t)> onRawMPEG2TS;
    std::function<void(const uint8_t *, size_t)> onRawDVFrame;

    IEC61883Demuxer() : dvBuffer_(144000, 0) {}

    void reset() {
        pmtPID_.reset();
        videoPID_ = 0x0810U;
        pesBuf_.clear();
        esWork_.clear();
        cachedSeqAndExt_.clear();
        currentPts90k_ = -1;
        dvBlocksPlaced_ = 0;
        dvInProgress_ = false;
    }

    std::vector<DemuxedFrame> feed1394IsochPacket(const uint8_t *pkt, size_t len) {
        std::vector<DemuxedFrame> out;
        if (len < 20) return out;
        size_t dataLen = (static_cast<size_t>(pkt[0]) << 8) | pkt[1];
        uint8_t tcode = (pkt[3] >> 4) & 0x0FU;
        if (tcode != 0x0AU || dataLen <= 8 || len < 8 + dataLen + 4) return out;

        if (CRC32::compute(pkt, 8) != CRC32::kValidResidue ||
            CRC32::compute(pkt + 8, dataLen + 4) != CRC32::kValidResidue) {
            ++crcRejectedPackets;
            return out;
        }
        ++validIsochPackets;

        bool sph    = ((pkt[10] >> 2) & 0x01U) != 0;
        uint8_t fmt = pkt[12] & 0x3FU;
        uint8_t fdf = pkt[13];
        const uint8_t *cipPay = pkt + 16;
        size_t cipLen = dataLen - 8;

        if (fmt == 0x20U) {
            feedCIPMPEG2TS(cipPay, cipLen, sph, out);
        } else if (fmt == 0x00U) {
            feedCIPDV25(cipPay, cipLen, fdf, out);
        }
        return out;
    }

    std::vector<DemuxedFrame> flushPendingMPEG2() {
        std::vector<DemuxedFrame> out;
        if (!pesBuf_.empty()) {
            consumeVideoPES(pesBuf_, out);
            pesBuf_.clear();
        }
        if (!esWork_.empty() && containsPictureStart(esWork_.data(), esWork_.size())) {
            if (auto f = finalizeMPEG2AU(esWork_, currentPts90k_)) {
                out.push_back(std::move(*f));
            }
            esWork_.clear();
        }
        return out;
    }

private:
    std::optional<uint16_t> pmtPID_;
    uint16_t videoPID_ = 0x0810U;
    std::vector<uint8_t> pesBuf_;
    std::vector<uint8_t> esWork_;
    std::vector<uint8_t> cachedSeqAndExt_;
    int seqWidth_ = 1440;
    int seqHeight_ = 1080;
    int64_t currentPts90k_ = -1;

    bool dvIsPAL_ = false;
    std::vector<uint8_t> dvBuffer_;
    int dvBlocksPlaced_ = 0;
    bool dvInProgress_ = false;

    void feedCIPMPEG2TS(const uint8_t *pay, size_t len, bool sph, std::vector<DemuxedFrame> &out) {
        if (sph && (len % 192 == 0)) {
            for (size_t off = 0; off + 192 <= len; off += 192) {
                if (pay[off + 4] == 0x47U) {
                    if (onRawMPEG2TS) onRawMPEG2TS(pay + off + 4, 188);
                    processTSPacket(pay + off + 4, out);
                }
            }
        } else if (len % 188 == 0) {
            for (size_t off = 0; off + 188 <= len; off += 188) {
                if (pay[off] == 0x47U) {
                    if (onRawMPEG2TS) onRawMPEG2TS(pay + off, 188);
                    processTSPacket(pay + off, out);
                }
            }
        }
    }

    void processTSPacket(const uint8_t *ts, std::vector<DemuxedFrame> &out) {
        if ((ts[1] & 0x80U) != 0) return;
        bool pusi = (ts[1] & 0x40U) != 0;
        uint16_t pid = static_cast<uint16_t>((static_cast<uint16_t>(ts[1] & 0x1FU) << 8) | ts[2]);
        uint8_t afc = (ts[3] >> 4) & 0x03U;
        if ((afc & 0x01U) == 0) return;

        size_t payIdx = 4;
        if ((afc & 0x02U) != 0) {
            payIdx += 1 + ts[4];
            if (payIdx >= 188) return;
        }
        const uint8_t *payload = ts + payIdx;
        size_t payLen = 188 - payIdx;

        if (pid == 0x0000U) {
            parsePAT(payload, payLen, pusi);
            return;
        }
        if (pmtPID_.has_value() && pid == *pmtPID_) {
            parsePMT(payload, payLen, pusi);
            return;
        }
        if (pid != videoPID_) return;

        if (pusi && !pesBuf_.empty()) {
            consumeVideoPES(pesBuf_, out);
            pesBuf_.clear();
        }
        pesBuf_.insert(pesBuf_.end(), payload, payload + payLen);
        if (pesBuf_.size() > 2000000) pesBuf_.clear();
    }

    void parsePAT(const uint8_t *pay, size_t len, bool pusi) {
        size_t idx = 0;
        if (pusi) {
            if (len < 1) return;
            idx += 1 + pay[0];
        }
        if (idx + 12 > len || pay[idx] != 0x00U) return;
        size_t secLen = (static_cast<size_t>(pay[idx + 1] & 0x0FU) << 8) | pay[idx + 2];
        size_t end = std::min(len, idx + 3 + (secLen >= 4 ? secLen - 4 : 0));
        for (size_t p = idx + 8; p + 4 <= end; p += 4) {
            uint16_t prog = static_cast<uint16_t>((static_cast<uint16_t>(pay[p]) << 8) | pay[p + 1]);
            uint16_t pid  = static_cast<uint16_t>((static_cast<uint16_t>(pay[p + 2] & 0x1FU) << 8) | pay[p + 3]);
            if (prog != 0) {
                pmtPID_ = pid;
                return;
            }
        }
    }

    void parsePMT(const uint8_t *pay, size_t len, bool pusi) {
        size_t idx = 0;
        if (pusi) {
            if (len < 1) return;
            idx += 1 + pay[0];
        }
        if (idx + 12 > len || pay[idx] != 0x02U) return;
        size_t secLen  = (static_cast<size_t>(pay[idx + 1] & 0x0FU) << 8) | pay[idx + 2];
        size_t infoLen = (static_cast<size_t>(pay[idx + 10] & 0x0FU) << 8) | pay[idx + 11];
        size_t end = std::min(len, idx + 3 + (secLen >= 4 ? secLen - 4 : 0));
        size_t p = idx + 12 + infoLen;
        while (p + 5 <= end) {
            uint8_t stype = pay[p];
            uint16_t ep   = static_cast<uint16_t>((static_cast<uint16_t>(pay[p + 1] & 0x1FU) << 8) | pay[p + 2]);
            size_t esInfo = (static_cast<size_t>(pay[p + 3] & 0x0FU) << 8) | pay[p + 4];
            if (stype == 0x02U || stype == 0x01U) {
                videoPID_ = ep;
                return;
            }
            p += 5 + esInfo;
        }
    }

    static bool containsPictureStart(const uint8_t *b, size_t n) noexcept {
        for (size_t i = 0; i + 4 <= n; ++i) {
            if (b[i] == 0 && b[i + 1] == 0 && b[i + 2] == 1 && b[i + 3] == 0x00U) return true;
        }
        return false;
    }

    static bool startsNewAU(const uint8_t *b, size_t n) noexcept {
        size_t lim = std::min<size_t>(n, 64);
        for (size_t i = 0; i + 4 <= lim; ++i) {
            if (b[i] == 0 && b[i + 1] == 0 && b[i + 2] == 1) {
                uint8_t c = b[i + 3];
                return c == 0xB3U || c == 0xB8U || c == 0x00U;
            }
        }
        return false;
    }

    void consumeVideoPES(const std::vector<uint8_t> &pes, std::vector<DemuxedFrame> &out) {
        const uint8_t *es = pes.data();
        size_t esLen = pes.size();
        int64_t pts = -1;
        if (pes.size() >= 9 && pes[0] == 0 && pes[1] == 0 && pes[2] == 1 && (pes[3] & 0xF0U) == 0xE0U) {
            uint8_t flags2 = pes[7];
            size_t hdrLen = pes[8];
            if ((flags2 & 0x80U) != 0 && pes.size() >= 14) {
                pts = (static_cast<int64_t>((pes[9] >> 1) & 0x07U) << 30) |
                      (static_cast<int64_t>(pes[10]) << 22) |
                      (static_cast<int64_t>((pes[11] >> 1) & 0x7FU) << 15) |
                      (static_cast<int64_t>(pes[12]) << 7) |
                      static_cast<int64_t>((pes[13] >> 1) & 0x7FU);
            }
            if (9 + hdrLen >= pes.size()) return;
            es = pes.data() + 9 + hdrLen;
            esLen = pes.size() - (9 + hdrLen);
        }

        if (!esWork_.empty() && containsPictureStart(esWork_.data(), esWork_.size()) && startsNewAU(es, esLen)) {
            if (auto f = finalizeMPEG2AU(esWork_, currentPts90k_)) out.push_back(std::move(*f));
            esWork_.clear();
        }
        if (pts >= 0) currentPts90k_ = pts;
        esWork_.insert(esWork_.end(), es, es + esLen);
        splitExtraPictures(out);
    }

    void splitExtraPictures(std::vector<DemuxedFrame> &out) {
        std::vector<size_t> pics, seqs;
        for (size_t i = 0; i + 4 <= esWork_.size(); ++i) {
            if (esWork_[i] == 0 && esWork_[i + 1] == 0 && esWork_[i + 2] == 1) {
                if (esWork_[i + 3] == 0x00U) pics.push_back(i);
                else if (esWork_[i + 3] == 0xB3U) seqs.push_back(i);
                i += 2;
            }
        }
        if (pics.size() < 2) return;
        size_t splitAt = pics[1];
        for (size_t s : seqs) {
            if (s > pics[0] && s < pics[1]) {
                splitAt = s;
                break;
            }
        }
        std::vector<uint8_t> firstAU(esWork_.begin(), esWork_.begin() + static_cast<std::ptrdiff_t>(splitAt));
        esWork_.erase(esWork_.begin(), esWork_.begin() + static_cast<std::ptrdiff_t>(splitAt));
        if (auto f = finalizeMPEG2AU(firstAU, currentPts90k_)) {
            out.push_back(std::move(*f));
            currentPts90k_ = -1;
        }
    }

    std::optional<DemuxedFrame> finalizeMPEG2AU(const std::vector<uint8_t> &au, int64_t pts90k) {
        bool hasSeq = false;
        for (size_t i = 0; i + 12 <= au.size(); ++i) {
            if (au[i] == 0 && au[i + 1] == 0 && au[i + 2] == 1 && au[i + 3] == 0xB3U) {
                hasSeq = true;
                int w = (static_cast<int>(au[i + 4]) << 4) | static_cast<int>(au[i + 5] >> 4);
                int h = (static_cast<int>(au[i + 5] & 0x0FU) << 8) | static_cast<int>(au[i + 6]);
                if (w >= 160 && w <= 1920 && h >= 120 && h <= 1088) {
                    seqWidth_ = w;
                    seqHeight_ = h;
                }
                size_t end = i + 12;
                while (end + 4 <= au.size()) {
                    if (au[end] == 0 && au[end + 1] == 0 && au[end + 2] == 1 &&
                        (au[end + 3] == 0xB8U || au[end + 3] == 0x00U)) {
                        break;
                    }
                    ++end;
                }
                cachedSeqAndExt_.assign(au.begin() + static_cast<std::ptrdiff_t>(i),
                                        au.begin() + static_cast<std::ptrdiff_t>(end));
                break;
            }
        }
        if (!hasSeq && cachedSeqAndExt_.empty()) return std::nullopt;
        DemuxedFrame f;
        f.codec = DemuxedFrame::Codec::MPEG2Video;
        if (hasSeq) {
            f.data = au;
        } else {
            f.data = cachedSeqAndExt_;
            f.data.insert(f.data.end(), au.begin(), au.end());
        }
        f.width = seqWidth_;
        f.height = seqHeight_;
        f.pts90k = pts90k;
        return f;
    }

    static int difOffsetInSequence(uint8_t sct, int dbn) noexcept {
        switch (sct) {
            case 0: return (dbn == 0) ? 0 : -1;
            case 1: return (dbn >= 0 && dbn < 2) ? (1 + dbn) : -1;
            case 2: return (dbn >= 0 && dbn < 3) ? (3 + dbn) : -1;
            case 3: return (dbn >= 0 && dbn < 9) ? (6 + dbn * 16) : -1;
            case 4:
                if (dbn < 0 || dbn >= 135) return -1;
                return 7 + (dbn / 15) * 16 + (dbn % 15);
            default:
                return -1;
        }
    }

    void feedCIPDV25(const uint8_t *pay, size_t len, uint8_t fdf, std::vector<DemuxedFrame> &out) {
        if (len < 80 || (len % 80 != 0)) return;
        for (size_t off = 0; off + 80 <= len; off += 80) {
            uint8_t sct = (pay[off] >> 5) & 0x07U;
            int dseq    = (pay[off + 1] >> 4) & 0x0FU;
            int dbn     = pay[off + 2];

            if (sct == 0 && dseq == 0) {
                if (dvInProgress_ && dvBlocksPlaced_ >= 120) {
                    size_t flen = dvIsPAL_ ? 144000 : 120000;
                    if (onRawDVFrame) onRawDVFrame(dvBuffer_.data(), flen);
                    out.push_back(DemuxedFrame{
                        DemuxedFrame::Codec::DV25,
                        std::vector<uint8_t>(dvBuffer_.begin(), dvBuffer_.begin() + static_cast<std::ptrdiff_t>(flen)),
                        720, dvIsPAL_ ? 576 : 480, dvIsPAL_, -1});
                }
                dvIsPAL_ = ((pay[off + 3] & 0x80U) != 0) || ((fdf & 0x80U) != 0);
                std::fill(dvBuffer_.begin(), dvBuffer_.begin() + (dvIsPAL_ ? 144000 : 120000), 0);
                dvBlocksPlaced_ = 0;
                dvInProgress_ = true;
            }

            int maxSeq = dvIsPAL_ ? 12 : 10;
            int slot = difOffsetInSequence(sct, dbn);
            if (dvInProgress_ && dseq < maxSeq && slot >= 0) {
                size_t dstOff = static_cast<size_t>(dseq * 150 + slot) * 80U;
                std::memcpy(&dvBuffer_[dstOff], pay + off, 80);
                ++dvBlocksPlaced_;

                if (dseq == (maxSeq - 1) && slot == 149 && dvBlocksPlaced_ >= (maxSeq * 150)) {
                    size_t flen = dvIsPAL_ ? 144000 : 120000;
                    if (onRawDVFrame) onRawDVFrame(dvBuffer_.data(), flen);
                    out.push_back(DemuxedFrame{
                        DemuxedFrame::Codec::DV25,
                        std::vector<uint8_t>(dvBuffer_.begin(), dvBuffer_.begin() + static_cast<std::ptrdiff_t>(flen)),
                        720, dvIsPAL_ ? 576 : 480, dvIsPAL_, -1});
                    dvInProgress_ = false;
                    dvBlocksPlaced_ = 0;
                }
            }
        }
    }
};

} // namespace bb

#endif // BB_WINDOWS_CORE_HPP
