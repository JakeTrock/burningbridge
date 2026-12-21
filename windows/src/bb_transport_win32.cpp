#include "bb_transport_win32.hpp"

#ifdef _WIN32

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif

#include <windows.h>
#include <initguid.h>
#include <ntddser.h>
#include <setupapi.h>
#include <winusb.h>

#include <array>
#include <atomic>
#include <cwctype>
#include <stdexcept>
#include <thread>
#include <vector>

#pragma comment(lib, "winusb.lib")
#pragma comment(lib, "setupapi.lib")

namespace bb {

// {B8139400-4657-4430-8000-4255524E4252}
DEFINE_GUID(GUID_DEVINTERFACE_BURNINGBRIDGE_WINUSB,
            0xb8139400, 0x4657, 0x4430, 0x80, 0x00, 0x42, 0x55, 0x52, 0x4e, 0x42, 0x52);

namespace {

constexpr size_t kBulkSlotCount   = 4;
constexpr ULONG  kBulkBufferBytes = 16384;

std::wstring toLowerW(std::wstring s) {
    for (wchar_t &c : s) c = static_cast<wchar_t>(std::towlower(c));
    return s;
}

std::string wideToUtf8(const std::wstring &w) {
    if (w.empty()) return {};
    int len = WideCharToMultiByte(CP_UTF8, 0, w.data(), static_cast<int>(w.size()), nullptr, 0, nullptr, nullptr);
    std::string out(static_cast<size_t>(len), '\0');
    WideCharToMultiByte(CP_UTF8, 0, w.data(), static_cast<int>(w.size()), out.data(), len, nullptr, nullptr);
    return out;
}

class WinUsbTransport final : public BBTransport {
public:
    WinUsbTransport() : ring_(1U << 20) {
        std::wstring devPath = findWinUsbDevicePath();
        fileHandle_ = CreateFileW(
            devPath.c_str(),
            GENERIC_READ | GENERIC_WRITE,
            FILE_SHARE_READ | FILE_SHARE_WRITE,
            nullptr,
            OPEN_EXISTING,
            FILE_ATTRIBUTE_NORMAL | FILE_FLAG_OVERLAPPED,
            nullptr);
        if (fileHandle_ == INVALID_HANDLE_VALUE) {
            throw std::runtime_error("CreateFileW(WinUSB) failed: " + std::to_string(GetLastError()));
        }
        if (!WinUsb_Initialize(fileHandle_, &usbHandle_)) {
            DWORD err = GetLastError();
            CloseHandle(fileHandle_);
            fileHandle_ = INVALID_HANDLE_VALUE;
            throw std::runtime_error("WinUsb_Initialize failed: " + std::to_string(err));
        }

        UCHAR rawIo = TRUE;
        WinUsb_SetPipePolicy(usbHandle_, kUSBEpBulkIn, RAW_IO, sizeof(rawIo), &rawIo);
        ULONG txTimeoutMs = 500;
        WinUsb_SetPipePolicy(usbHandle_, kUSBEpBulkOut, PIPE_TRANSFER_TIMEOUT, sizeof(txTimeoutMs), &txTimeoutMs);

        stopEvent_ = CreateEventW(nullptr, TRUE, FALSE, nullptr);
        running_.store(true, std::memory_order_release);
        rxThread_ = std::thread([this]() { runBulkInLoop(); });
    }

    ~WinUsbTransport() override { close(); }

    std::string name() const override { return "WinUSB (overlapped 4x16KiB RAW_IO EP2 bulk)"; }

    void write(const uint8_t *data, size_t len) override {
        if (!usbHandle_) throw std::runtime_error("WinUSB handle closed");
        OVERLAPPED ov{};
        ov.hEvent = CreateEventW(nullptr, TRUE, FALSE, nullptr);
        ULONG written = 0;
        BOOL ok = WinUsb_WritePipe(usbHandle_, kUSBEpBulkOut, const_cast<PUCHAR>(data), static_cast<ULONG>(len), &written, &ov);
        if (!ok && GetLastError() == ERROR_IO_PENDING) {
            ok = WinUsb_GetOverlappedResult(usbHandle_, &ov, &written, TRUE);
        }
        DWORD err = GetLastError();
        CloseHandle(ov.hEvent);
        if (!ok || written != len) {
            WinUsb_ResetPipe(usbHandle_, kUSBEpBulkOut);
            throw std::runtime_error("WinUsb_WritePipe failed: " + std::to_string(err));
        }
    }

    size_t readAvailable(uint8_t *dst, size_t maxLen) override {
        return ring_.read(dst, maxLen);
    }

    void resetRx() override { ring_.reset(); }

    void close() override {
        if (running_.exchange(false, std::memory_order_acq_rel)) {
            if (stopEvent_) SetEvent(stopEvent_);
            if (usbHandle_) WinUsb_AbortPipe(usbHandle_, kUSBEpBulkIn);
        }
        if (rxThread_.joinable()) rxThread_.join();
        if (stopEvent_) {
            CloseHandle(stopEvent_);
            stopEvent_ = nullptr;
        }
        if (usbHandle_) {
            WinUsb_Free(usbHandle_);
            usbHandle_ = nullptr;
        }
        if (fileHandle_ != INVALID_HANDLE_VALUE) {
            CloseHandle(fileHandle_);
            fileHandle_ = INVALID_HANDLE_VALUE;
        }
    }

private:
    HANDLE fileHandle_ = INVALID_HANDLE_VALUE;
    WINUSB_INTERFACE_HANDLE usbHandle_ = nullptr;
    HANDLE stopEvent_ = nullptr;
    BBSpscRing ring_;
    std::atomic<bool> running_{false};
    std::thread rxThread_;

    static std::wstring findWinUsbDevicePath() {
        HDEVINFO info = SetupDiGetClassDevsW(
            &GUID_DEVINTERFACE_BURNINGBRIDGE_WINUSB, nullptr, nullptr, DIGCF_PRESENT | DIGCF_DEVICEINTERFACE);
        if (info == INVALID_HANDLE_VALUE) {
            throw std::runtime_error("SetupDiGetClassDevsW failed");
        }
        SP_DEVICE_INTERFACE_DATA ifData{};
        ifData.cbSize = sizeof(ifData);
        if (!SetupDiEnumDeviceInterfaces(info, nullptr, &GUID_DEVINTERFACE_BURNINGBRIDGE_WINUSB, 0, &ifData)) {
            SetupDiDestroyDeviceInfoList(info);
            throw std::runtime_error("BurningBridge WinUSB interface not found");
        }
        DWORD reqBytes = 0;
        SetupDiGetDeviceInterfaceDetailW(info, &ifData, nullptr, 0, &reqBytes, nullptr);
        std::vector<uint8_t> detailBuf(reqBytes);
        auto *detail = reinterpret_cast<PSP_DEVICE_INTERFACE_DETAIL_DATA_W>(detailBuf.data());
        detail->cbSize = sizeof(SP_DEVICE_INTERFACE_DETAIL_DATA_W);
        if (!SetupDiGetDeviceInterfaceDetailW(info, &ifData, detail, reqBytes, nullptr, nullptr)) {
            SetupDiDestroyDeviceInfoList(info);
            throw std::runtime_error("SetupDiGetDeviceInterfaceDetailW failed");
        }
        std::wstring path(detail->DevicePath);
        SetupDiDestroyDeviceInfoList(info);
        return path;
    }

    void runBulkInLoop() {
        struct Slot {
            std::vector<uint8_t> buf = std::vector<uint8_t>(kBulkBufferBytes);
            OVERLAPPED ov{};
            bool pending = false;
        };
        std::array<Slot, kBulkSlotCount> slots;
        HANDLE waitHandles[kBulkSlotCount + 1];
        waitHandles[0] = stopEvent_;

        auto submitSlot = [&](Slot &s) {
            ResetEvent(s.ov.hEvent);
            ULONG got = 0;
            BOOL ok = WinUsb_ReadPipe(usbHandle_, kUSBEpBulkIn, s.buf.data(), kBulkBufferBytes, &got, &s.ov);
            if (ok) {
                if (got > 0) ring_.write(s.buf.data(), got);
                SetEvent(s.ov.hEvent);
                s.pending = true;
            } else if (GetLastError() == ERROR_IO_PENDING) {
                s.pending = true;
            } else {
                s.pending = false;
            }
        };

        for (size_t i = 0; i < kBulkSlotCount; ++i) {
            slots[i].ov.hEvent = CreateEventW(nullptr, TRUE, FALSE, nullptr);
            waitHandles[i + 1] = slots[i].ov.hEvent;
            submitSlot(slots[i]);
        }

        while (running_.load(std::memory_order_acquire)) {
            DWORD w = WaitForMultipleObjects(static_cast<DWORD>(kBulkSlotCount + 1), waitHandles, FALSE, 50);
            if (w == WAIT_OBJECT_0) break;
            if (w >= WAIT_OBJECT_0 + 1 && w < WAIT_OBJECT_0 + 1 + kBulkSlotCount) {
                size_t idx = static_cast<size_t>(w - (WAIT_OBJECT_0 + 1));
                ULONG got = 0;
                if (WinUsb_GetOverlappedResult(usbHandle_, &slots[idx].ov, &got, FALSE)) {
                    if (got > 0) ring_.write(slots[idx].buf.data(), got);
                } else if (running_.load(std::memory_order_acquire)) {
                    WinUsb_ResetPipe(usbHandle_, kUSBEpBulkIn);
                }
                slots[idx].pending = false;
                if (running_.load(std::memory_order_acquire)) {
                    submitSlot(slots[idx]);
                }
            }
        }

        WinUsb_AbortPipe(usbHandle_, kUSBEpBulkIn);
        for (size_t i = 0; i < kBulkSlotCount; ++i) {
            if (slots[i].pending) {
                ULONG dummy = 0;
                WinUsb_GetOverlappedResult(usbHandle_, &slots[i].ov, &dummy, TRUE);
            }
            CloseHandle(slots[i].ov.hEvent);
        }
    }
};

class Win32ComTransport final : public BBTransport {
public:
    explicit Win32ComTransport(const std::string &portOverride = "") {
        std::wstring devPath = portOverride.empty() ? findBurningBridgeComPath() : normalizeComPath(portOverride);
        label_ = wideToUtf8(devPath);
        handle_ = CreateFileW(devPath.c_str(), GENERIC_READ | GENERIC_WRITE, 0, nullptr, OPEN_EXISTING, 0, nullptr);
        if (handle_ == INVALID_HANDLE_VALUE) {
            throw std::runtime_error("CreateFileW(" + label_ + ") failed: " + std::to_string(GetLastError()));
        }

        SetupComm(handle_, 1 << 18, 1 << 15);
        DCB dcb{};
        dcb.DCBlength = sizeof(dcb);
        if (GetCommState(handle_, &dcb)) {
            dcb.BaudRate     = CBR_115200;
            dcb.ByteSize     = 8;
            dcb.Parity       = NOPARITY;
            dcb.StopBits     = ONESTOPBIT;
            dcb.fBinary      = TRUE;
            dcb.fParity      = FALSE;
            dcb.fOutxCtsFlow = FALSE;
            dcb.fOutxDsrFlow = FALSE;
            dcb.fDtrControl  = DTR_CONTROL_ENABLE;
            dcb.fRtsControl  = RTS_CONTROL_ENABLE;
            dcb.fOutX        = FALSE;
            dcb.fInX         = FALSE;
            SetCommState(handle_, &dcb);
        }

        COMMTIMEOUTS to{};
        to.ReadIntervalTimeout         = MAXDWORD;
        to.ReadTotalTimeoutMultiplier  = 0;
        to.ReadTotalTimeoutConstant    = 0;
        to.WriteTotalTimeoutMultiplier = 0;
        to.WriteTotalTimeoutConstant   = 500;
        SetCommTimeouts(handle_, &to);
    }

    ~Win32ComTransport() override { close(); }

    std::string name() const override { return "Win32 CDC COM (" + label_ + ")"; }

    void write(const uint8_t *data, size_t len) override {
        if (handle_ == INVALID_HANDLE_VALUE) throw std::runtime_error("COM handle closed");
        DWORD written = 0;
        if (!WriteFile(handle_, data, static_cast<DWORD>(len), &written, nullptr) || written != len) {
            throw std::runtime_error("WriteFile(" + label_ + ") failed: " + std::to_string(GetLastError()));
        }
    }

    size_t readAvailable(uint8_t *dst, size_t maxLen) override {
        if (handle_ == INVALID_HANDLE_VALUE || maxLen == 0) return 0;
        DWORD got = 0;
        if (!ReadFile(handle_, dst, static_cast<DWORD>(std::min<size_t>(maxLen, 65536)), &got, nullptr)) {
            throw std::runtime_error("ReadFile(" + label_ + ") failed: " + std::to_string(GetLastError()));
        }
        return static_cast<size_t>(got);
    }

    void resetRx() override {
        if (handle_ != INVALID_HANDLE_VALUE) {
            PurgeComm(handle_, PURGE_RXCLEAR | PURGE_RXABORT);
        }
    }

    void close() override {
        if (handle_ != INVALID_HANDLE_VALUE) {
            CloseHandle(handle_);
            handle_ = INVALID_HANDLE_VALUE;
        }
    }

private:
    HANDLE handle_ = INVALID_HANDLE_VALUE;
    std::string label_;

    static std::wstring normalizeComPath(const std::string &port) {
        std::wstring w(port.begin(), port.end());
        if (w.rfind(L"\\\\.\\", 0) == 0) return w;
        return L"\\\\.\\" + w;
    }

    static std::wstring findBurningBridgeComPath() {
        HDEVINFO info = SetupDiGetClassDevsW(
            &GUID_DEVINTERFACE_COMPORT, nullptr, nullptr, DIGCF_PRESENT | DIGCF_DEVICEINTERFACE);
        if (info == INVALID_HANDLE_VALUE) {
            throw std::runtime_error("No BurningBridge COM port found");
        }

        SP_DEVINFO_DATA devData{};
        devData.cbSize = sizeof(devData);
        for (DWORD idx = 0; SetupDiEnumDeviceInfo(info, idx, &devData); ++idx) {
            wchar_t hwId[512]{};
            if (!SetupDiGetDeviceRegistryPropertyW(
                    info, &devData, SPDRP_HARDWAREID, nullptr,
                    reinterpret_cast<PBYTE>(hwId), sizeof(hwId) - sizeof(wchar_t), nullptr)) {
                continue;
            }
            std::wstring hwLower = toLowerW(hwId);
            if (hwLower.find(L"vid_1a86&pid_fe0c") == std::wstring::npos) continue;

            HKEY hKey = SetupDiOpenDevRegKey(info, &devData, DICS_FLAG_GLOBAL, 0, DIREG_DEV, KEY_READ);
            if (hKey != INVALID_HANDLE_VALUE) {
                wchar_t portName[64]{};
                DWORD cb = sizeof(portName);
                DWORD type = 0;
                LSTATUS st = RegQueryValueExW(hKey, L"PortName", nullptr, &type, reinterpret_cast<LPBYTE>(portName), &cb);
                RegCloseKey(hKey);
                if (st == ERROR_SUCCESS && portName[0] != L'\0') {
                    SetupDiDestroyDeviceInfoList(info);
                    return L"\\\\.\\" + std::wstring(portName);
                }
            }
        }
        SetupDiDestroyDeviceInfoList(info);
        throw std::runtime_error("BurningBridge USB device 1A86:FE0C not found (WinUSB or COM port)");
    }
};

} // namespace

std::unique_ptr<BBTransport> openWindowsTransport(const std::string &comPortOverride) {
    if (!comPortOverride.empty()) {
        return std::make_unique<Win32ComTransport>(comPortOverride);
    }
    try {
        return std::make_unique<WinUsbTransport>();
    } catch (...) {
        return std::make_unique<Win32ComTransport>();
    }
}

} // namespace bb

#endif // _WIN32
