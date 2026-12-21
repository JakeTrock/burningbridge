#include "bb_transport_linux.hpp"

#include <libusb-1.0/libusb.h>

#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

#include <array>
#include <atomic>
#include <stdexcept>
#include <thread>
#include <vector>

namespace bb {

namespace {

constexpr int    kBulkSlotCount   = 4;
constexpr size_t kBulkBufferBytes = 16384; // 32 x 512B USB 2.0 HS bulk max-packets

class LibUsbTransport final : public BBTransport {
public:
    LibUsbTransport() : ring_(1U << 20) {
        if (libusb_init(&ctx_) != 0 || !ctx_) {
            throw std::runtime_error("libusb_init failed");
        }
        handle_ = libusb_open_device_with_vid_pid(ctx_, kUSBVendorID, kUSBProductID);
        if (!handle_) {
            libusb_exit(ctx_);
            ctx_ = nullptr;
            throw std::runtime_error("BurningBridge USB device 1a86:fe0c not found");
        }
        libusb_set_auto_detach_kernel_driver(handle_, 1);
        int rc = libusb_claim_interface(handle_, kUSBDataInterfaceNumber);
        if (rc != 0) {
            libusb_close(handle_);
            libusb_exit(ctx_);
            handle_ = nullptr;
            ctx_ = nullptr;
            throw std::runtime_error(std::string("libusb_claim_interface(1) failed: ") + libusb_error_name(rc));
        }

        running_.store(true, std::memory_order_release);
        for (int i = 0; i < kBulkSlotCount; ++i) {
            slots_[i].owner = this;
            slots_[i].buf.resize(kBulkBufferBytes);
            slots_[i].xfer = libusb_alloc_transfer(0);
            if (!slots_[i].xfer) {
                close();
                throw std::runtime_error("libusb_alloc_transfer failed");
            }
            libusb_fill_bulk_transfer(
                slots_[i].xfer,
                handle_,
                kUSBEpBulkIn,
                slots_[i].buf.data(),
                static_cast<int>(slots_[i].buf.size()),
                &LibUsbTransport::onBulkInComplete,
                &slots_[i],
                0);
            if (libusb_submit_transfer(slots_[i].xfer) == 0) {
                activeTransfers_.fetch_add(1, std::memory_order_relaxed);
            }
        }

        eventThread_ = std::thread([this]() {
            while (running_.load(std::memory_order_acquire) ||
                   activeTransfers_.load(std::memory_order_acquire) > 0) {
                timeval tv{0, 20000};
                libusb_handle_events_timeout_completed(ctx_, &tv, nullptr);
            }
        });
    }

    ~LibUsbTransport() override { close(); }

    std::string name() const override { return "libusb-1.0 (async 4x16KiB EP2 bulk)"; }

    void write(const uint8_t *data, size_t len) override {
        if (!handle_) throw std::runtime_error("libusb device closed");
        int transferred = 0;
        int rc = libusb_bulk_transfer(
            handle_,
            kUSBEpBulkOut,
            const_cast<unsigned char *>(data),
            static_cast<int>(len),
            &transferred,
            500);
        if (rc != 0 || static_cast<size_t>(transferred) != len) {
            throw std::runtime_error(std::string("libusb_bulk_transfer OUT failed: ") + libusb_error_name(rc));
        }
    }

    size_t readAvailable(uint8_t *dst, size_t maxLen) override {
        return ring_.read(dst, maxLen);
    }

    void resetRx() override { ring_.reset(); }

    void close() override {
        bool wasRunning = running_.exchange(false, std::memory_order_acq_rel);
        if (wasRunning && handle_) {
            for (auto &s : slots_) {
                if (s.xfer) libusb_cancel_transfer(s.xfer);
            }
        }
        if (eventThread_.joinable()) {
            eventThread_.join();
        }
        for (auto &s : slots_) {
            if (s.xfer) {
                libusb_free_transfer(s.xfer);
                s.xfer = nullptr;
            }
        }
        if (handle_) {
            libusb_release_interface(handle_, kUSBDataInterfaceNumber);
            libusb_close(handle_);
            handle_ = nullptr;
        }
        if (ctx_) {
            libusb_exit(ctx_);
            ctx_ = nullptr;
        }
    }

private:
    struct BulkSlot {
        LibUsbTransport *owner = nullptr;
        libusb_transfer *xfer = nullptr;
        std::vector<uint8_t> buf;
    };

    libusb_context *ctx_ = nullptr;
    libusb_device_handle *handle_ = nullptr;
    BBSpscRing ring_;
    std::array<BulkSlot, kBulkSlotCount> slots_{};
    std::atomic<bool> running_{false};
    std::atomic<int> activeTransfers_{0};
    std::thread eventThread_;

    static void LIBUSB_CALL onBulkInComplete(libusb_transfer *xfer) {
        auto *slot = static_cast<BulkSlot *>(xfer->user_data);
        auto *self = slot ? slot->owner : nullptr;
        if (!self) return;

        if (xfer->status == LIBUSB_TRANSFER_COMPLETED && xfer->actual_length > 0) {
            self->ring_.write(xfer->buffer, static_cast<size_t>(xfer->actual_length));
        }
        if (self->running_.load(std::memory_order_acquire) &&
            xfer->status != LIBUSB_TRANSFER_NO_DEVICE &&
            xfer->status != LIBUSB_TRANSFER_CANCELLED) {
            if (libusb_submit_transfer(xfer) == 0) {
                return;
            }
        }
        self->activeTransfers_.fetch_sub(1, std::memory_order_acq_rel);
    }
};

class TtyAcmTransport final : public BBTransport {
public:
    explicit TtyAcmTransport(const std::string &path = "") {
        path_ = path.empty() ? findDefaultTty() : path;
        fd_ = ::open(path_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
        if (fd_ < 0) {
            throw std::runtime_error("open(" + path_ + ") failed: " + std::strerror(errno));
        }
        termios tio{};
        if (tcgetattr(fd_, &tio) == 0) {
            cfmakeraw(&tio);
            cfsetspeed(&tio, B115200);
            tio.c_cflag |= (CLOCAL | CREAD);
            tcsetattr(fd_, TCSANOW, &tio);
        }
        (void)ioctl(fd_, TIOCEXCL);
    }

    ~TtyAcmTransport() override { close(); }

    std::string name() const override { return "CDC TTY (" + path_ + ")"; }

    void write(const uint8_t *data, size_t len) override {
        if (fd_ < 0) throw std::runtime_error("TTY fd closed");
        size_t sent = 0;
        while (sent < len) {
            ssize_t n = ::write(fd_, data + sent, len - sent);
            if (n > 0) {
                sent += static_cast<size_t>(n);
            } else if (errno == EAGAIN || errno == EINTR) {
                pollfd pfd{fd_, POLLOUT, 0};
                ::poll(&pfd, 1, 50);
            } else {
                throw std::runtime_error("write(" + path_ + ") failed: " + std::strerror(errno));
            }
        }
    }

    size_t readAvailable(uint8_t *dst, size_t maxLen) override {
        if (fd_ < 0 || maxLen == 0) return 0;
        ssize_t n = ::read(fd_, dst, maxLen);
        if (n > 0) return static_cast<size_t>(n);
        if (n < 0 && errno != EAGAIN && errno != EINTR) {
            throw std::runtime_error("read(" + path_ + ") failed: " + std::strerror(errno));
        }
        return 0;
    }

    void resetRx() override {
        if (fd_ >= 0) tcflush(fd_, TCIFLUSH);
    }

    void close() override {
        if (fd_ >= 0) {
            (void)ioctl(fd_, TIOCNXCL);
            ::close(fd_);
            fd_ = -1;
        }
    }

private:
    std::string path_;
    int fd_ = -1;

    static std::string findDefaultTty() {
        for (const char *dirPath : {"/dev/serial/by-id", "/dev"}) {
            DIR *d = ::opendir(dirPath);
            if (!d) continue;
            std::vector<std::string> matches;
            while (const dirent *ent = ::readdir(d)) {
                std::string n(ent->d_name);
                if (std::string(dirPath) == "/dev/serial/by-id") {
                    if (n.find("BurningBridge") != std::string::npos) {
                        matches.push_back(std::string(dirPath) + "/" + n);
                    }
                } else if (n.rfind("ttyACM", 0) == 0 || n.rfind("cu.usbmodem", 0) == 0) {
                    matches.push_back(std::string(dirPath) + "/" + n);
                }
            }
            ::closedir(d);
            if (!matches.empty()) {
                std::sort(matches.begin(), matches.end());
                return matches.front();
            }
        }
        throw std::runtime_error("No BurningBridge /dev/ttyACM* device found");
    }
};

} // namespace

std::unique_ptr<BBTransport> openLinuxTransport(const std::string &ttyOverride) {
    if (!ttyOverride.empty()) {
        return std::make_unique<TtyAcmTransport>(ttyOverride);
    }
    try {
        return std::make_unique<LibUsbTransport>();
    } catch (...) {
        return std::make_unique<TtyAcmTransport>();
    }
}

} // namespace bb
