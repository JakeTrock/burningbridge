#include "bb_vcam_source.hpp"

#ifdef _WIN32

#include "bb_mf_decoder.hpp"
#include "bb_transport_win32.hpp"

#include <ks.h>
#include <ksmedia.h>
#include <ksproxy.h>
#include <mfapi.h>
#include <mferror.h>
#include <mfidl.h>
#include <mfobjects.h>
#include <shlwapi.h>
#include <wrl/client.h>

#include <atomic>
#include <chrono>
#include <deque>
#include <mutex>
#include <thread>
#include <vector>

#pragma comment(lib, "mfplat.lib")
#pragma comment(lib, "mf.lib")
#pragma comment(lib, "mfuuid.lib")
#pragma comment(lib, "ole32.lib")
#pragma comment(lib, "advapi32.lib")

using Microsoft::WRL::ComPtr;

namespace {

HMODULE g_hModule = nullptr;
std::atomic<long> g_dllRefCount{0};

constexpr UINT32   kCamWidth       = 1920;
constexpr UINT32   kCamHeight      = 1080;
constexpr LONGLONG kFrameDurHns    = 333667; // 1001 / 30000 s in 100-ns Media Foundation units

ComPtr<IMFMediaType> createNV12MediaType() {
    ComPtr<IMFMediaType> mt;
    if (FAILED(MFCreateMediaType(&mt))) return nullptr;
    mt->SetGUID(MF_MT_MAJOR_TYPE, MFMediaType_Video);
    mt->SetGUID(MF_MT_SUBTYPE, MFVideoFormat_NV12);
    mt->SetUINT32(MF_MT_INTERLACE_MODE, MFVideoInterlace_Progressive);
    mt->SetUINT32(MF_MT_ALL_SAMPLES_INDEPENDENT, TRUE);
    MFSetAttributeSize(mt.Get(), MF_MT_FRAME_SIZE, kCamWidth, kCamHeight);
    MFSetAttributeRatio(mt.Get(), MF_MT_FRAME_RATE, 30000, 1001);
    MFSetAttributeRatio(mt.Get(), MF_MT_PIXEL_ASPECT_RATIO, 1, 1);
    mt->SetUINT32(MF_MT_DEFAULT_STRIDE, kCamWidth);
    mt->SetUINT32(MF_MT_SAMPLE_SIZE, kCamWidth * kCamHeight * 3 / 2);
    return mt;
}

class BBVCamMediaSource;

class BBVCamMediaStream final : public IMFMediaStream2 {
public:
    BBVCamMediaStream(BBVCamMediaSource *parent, IMFStreamDescriptor *sd)
        : parent_(parent), sd_(sd) {
        ++g_dllRefCount;
        MFCreateEventQueue(&events_);
    }

    ~BBVCamMediaStream() { --g_dllRefCount; }

    // IUnknown
    STDMETHODIMP QueryInterface(REFIID riid, void **ppv) override {
        if (!ppv) return E_POINTER;
        if (riid == __uuidof(IUnknown) || riid == __uuidof(IMFMediaEventGenerator) ||
            riid == __uuidof(IMFMediaStream) || riid == __uuidof(IMFMediaStream2)) {
            *ppv = static_cast<IMFMediaStream2 *>(this);
            AddRef();
            return S_OK;
        }
        *ppv = nullptr;
        return E_NOINTERFACE;
    }
    STDMETHODIMP_(ULONG) AddRef() override { return static_cast<ULONG>(++refCount_); }
    STDMETHODIMP_(ULONG) Release() override {
        ULONG r = static_cast<ULONG>(--refCount_);
        if (r == 0) delete this;
        return r;
    }

    // IMFMediaEventGenerator
    STDMETHODIMP GetEvent(DWORD dwFlags, IMFMediaEvent **ppEvent) override { return events_->GetEvent(dwFlags, ppEvent); }
    STDMETHODIMP BeginGetEvent(IMFAsyncCallback *pCallback, IUnknown *punkState) override { return events_->BeginGetEvent(pCallback, punkState); }
    STDMETHODIMP EndGetEvent(IMFAsyncResult *pResult, IMFMediaEvent **ppEvent) override { return events_->EndGetEvent(pResult, ppEvent); }
    STDMETHODIMP QueueEvent(MediaEventType met, REFGUID guidExtendedType, HRESULT hrStatus, const PROPVARIANT *pvValue) override {
        return events_->QueueEventParamVar(met, guidExtendedType, hrStatus, pvValue);
    }

    // IMFMediaStream
    STDMETHODIMP GetMediaSource(IMFMediaSource **ppMediaSource) override;
    STDMETHODIMP GetStreamDescriptor(IMFStreamDescriptor **ppStreamDescriptor) override {
        if (!ppStreamDescriptor) return E_POINTER;
        *ppStreamDescriptor = sd_.Get();
        (*ppStreamDescriptor)->AddRef();
        return S_OK;
    }

    STDMETHODIMP RequestSample(IUnknown *pToken) override {
        std::lock_guard<std::mutex> lk(mtx_);
        if (shutdown_) return MF_E_SHUTDOWN;
        ComPtr<IUnknown> tok(pToken);
        if (!readySamples_.empty()) {
            auto sample = readySamples_.front();
            readySamples_.pop_front();
            deliverSampleLocked(sample.Get(), tok.Get());
        } else {
            tokenQueue_.push_back(tok);
        }
        return S_OK;
    }

    // IMFMediaStream2
    STDMETHODIMP SetStreamState(MF_STREAM_STATE value) override {
        state_ = value;
        return S_OK;
    }
    STDMETHODIMP GetStreamState(MF_STREAM_STATE *value) override {
        if (!value) return E_POINTER;
        *value = state_;
        return S_OK;
    }

    void startStream() {
        state_ = MF_STREAM_STATE_RUNNING;
        PROPVARIANT empty{};
        PropVariantInit(&empty);
        events_->QueueEventParamVar(MEStreamStarted, GUID_NULL, S_OK, &empty);
    }

    void stopStream() {
        {
            std::lock_guard<std::mutex> lk(mtx_);
            tokenQueue_.clear();
            readySamples_.clear();
        }
        state_ = MF_STREAM_STATE_STOPPED;
        PROPVARIANT empty{};
        PropVariantInit(&empty);
        events_->QueueEventParamVar(MEStreamStopped, GUID_NULL, S_OK, &empty);
    }

    void pushDecodedSample(IMFSample *sample) {
        if (!sample) return;
        std::lock_guard<std::mutex> lk(mtx_);
        if (shutdown_ || state_ != MF_STREAM_STATE_RUNNING) return;
        if (!tokenQueue_.empty()) {
            auto tok = tokenQueue_.front();
            tokenQueue_.pop_front();
            deliverSampleLocked(sample, tok.Get());
        } else {
            if (readySamples_.size() >= 4) readySamples_.pop_front();
            readySamples_.emplace_back(sample);
        }
    }

    void shutdown() {
        std::lock_guard<std::mutex> lk(mtx_);
        shutdown_ = true;
        tokenQueue_.clear();
        readySamples_.clear();
        if (events_) events_->Shutdown();
    }

private:
    std::atomic<long> refCount_{1};
    BBVCamMediaSource *parent_;
    ComPtr<IMFStreamDescriptor> sd_;
    ComPtr<IMFMediaEventQueue> events_;
    std::mutex mtx_;
    std::deque<ComPtr<IUnknown>> tokenQueue_;
    std::deque<ComPtr<IMFSample>> readySamples_;
    MF_STREAM_STATE state_ = MF_STREAM_STATE_STOPPED;
    bool shutdown_ = false;

    void deliverSampleLocked(IMFSample *sample, IUnknown *token) {
        if (token) sample->SetUnknown(MFSampleExtension_Token, token);
        events_->QueueEventParamUnk(MEMediaSample, GUID_NULL, S_OK, sample);
    }
};

class BBVCamMediaSource final : public IMFMediaSourceEx, public IMFGetService, public IKsControl {
public:
    static HRESULT CreateInstance(REFIID riid, void **ppv) {
        auto *src = new (std::nothrow) BBVCamMediaSource();
        if (!src) return E_OUTOFMEMORY;
        HRESULT hr = src->initialize();
        if (SUCCEEDED(hr)) hr = src->QueryInterface(riid, ppv);
        src->Release();
        return hr;
    }

    BBVCamMediaSource() { ++g_dllRefCount; }
    ~BBVCamMediaSource() {
        Shutdown();
        --g_dllRefCount;
    }

    HRESULT initialize() {
        HRESULT hr = MFCreateEventQueue(&events_);
        if (FAILED(hr)) return hr;
        hr = MFCreateAttributes(&attrs_, 4);
        if (FAILED(hr)) return hr;

        auto mt = createNV12MediaType();
        if (!mt) return E_OUTOFMEMORY;
        IMFMediaType *types[1] = {mt.Get()};
        ComPtr<IMFStreamDescriptor> sd;
        hr = MFCreateStreamDescriptor(0, 1, types, &sd);
        if (FAILED(hr)) return hr;

        ComPtr<IMFMediaTypeHandler> handler;
        if (SUCCEEDED(sd->GetMediaTypeHandler(&handler))) {
            handler->SetCurrentMediaType(mt.Get());
        }

        IMFStreamDescriptor *sds[1] = {sd.Get()};
        hr = MFCreatePresentationDescriptor(1, sds, &pd_);
        if (FAILED(hr)) return hr;
        pd_->SelectStream(0);

        stream_ = new (std::nothrow) BBVCamMediaStream(this, sd.Get());
        return stream_ ? S_OK : E_OUTOFMEMORY;
    }

    // IUnknown
    STDMETHODIMP QueryInterface(REFIID riid, void **ppv) override {
        if (!ppv) return E_POINTER;
        if (riid == __uuidof(IUnknown) || riid == __uuidof(IMFMediaEventGenerator) ||
            riid == __uuidof(IMFMediaSource) || riid == __uuidof(IMFMediaSourceEx)) {
            *ppv = static_cast<IMFMediaSourceEx *>(this);
        } else if (riid == __uuidof(IMFGetService)) {
            *ppv = static_cast<IMFGetService *>(this);
        } else if (riid == __uuidof(IKsControl)) {
            *ppv = static_cast<IKsControl *>(this);
        } else {
            *ppv = nullptr;
            return E_NOINTERFACE;
        }
        AddRef();
        return S_OK;
    }
    STDMETHODIMP_(ULONG) AddRef() override { return static_cast<ULONG>(++refCount_); }
    STDMETHODIMP_(ULONG) Release() override {
        ULONG r = static_cast<ULONG>(--refCount_);
        if (r == 0) delete this;
        return r;
    }

    // IMFMediaEventGenerator
    STDMETHODIMP GetEvent(DWORD dwFlags, IMFMediaEvent **ppEvent) override { return events_->GetEvent(dwFlags, ppEvent); }
    STDMETHODIMP BeginGetEvent(IMFAsyncCallback *pCallback, IUnknown *punkState) override { return events_->BeginGetEvent(pCallback, punkState); }
    STDMETHODIMP EndGetEvent(IMFAsyncResult *pResult, IMFMediaEvent **ppEvent) override { return events_->EndGetEvent(pResult, ppEvent); }
    STDMETHODIMP QueueEvent(MediaEventType met, REFGUID guidExtendedType, HRESULT hrStatus, const PROPVARIANT *pvValue) override {
        return events_->QueueEventParamVar(met, guidExtendedType, hrStatus, pvValue);
    }

    // IMFMediaSource
    STDMETHODIMP GetCharacteristics(DWORD *pdwCharacteristics) override {
        if (!pdwCharacteristics) return E_POINTER;
        *pdwCharacteristics = MFMEDIASOURCE_IS_LIVE;
        return S_OK;
    }

    STDMETHODIMP CreatePresentationDescriptor(IMFPresentationDescriptor **ppPD) override {
        if (!ppPD) return E_POINTER;
        return pd_->Clone(ppPD);
    }

    STDMETHODIMP Start(IMFPresentationDescriptor *pPD, const GUID *, const PROPVARIANT *pvarStartPosition) override {
        (void)pPD;
        if (shutdown_.load(std::memory_order_acquire)) return MF_E_SHUTDOWN;

        events_->QueueEventParamUnk(MENewStream, GUID_NULL, S_OK, static_cast<IMFMediaStream2 *>(stream_.Get()));
        PROPVARIANT pos{};
        PropVariantInit(&pos);
        if (pvarStartPosition) PropVariantCopy(&pos, pvarStartPosition);
        events_->QueueEventParamVar(MESourceStarted, GUID_NULL, S_OK, &pos);
        PropVariantClear(&pos);

        stream_->startStream();
        startPumpThread();
        return S_OK;
    }

    STDMETHODIMP Stop() override {
        stopPumpThread();
        if (stream_) stream_->stopStream();
        PROPVARIANT empty{};
        PropVariantInit(&empty);
        events_->QueueEventParamVar(MESourceStopped, GUID_NULL, S_OK, &empty);
        return S_OK;
    }

    STDMETHODIMP Pause() override { return MF_E_INVALID_STATE_TRANSITION; }

    STDMETHODIMP Shutdown() override {
        if (shutdown_.exchange(true, std::memory_order_acq_rel)) return S_OK;
        stopPumpThread();
        if (stream_) stream_->shutdown();
        if (events_) events_->Shutdown();
        return S_OK;
    }

    // IMFMediaSourceEx
    STDMETHODIMP GetSourceAttributes(IMFAttributes **ppAttributes) override {
        if (!ppAttributes) return E_POINTER;
        *ppAttributes = attrs_.Get();
        (*ppAttributes)->AddRef();
        return S_OK;
    }
    STDMETHODIMP GetStreamAttributes(DWORD dwStreamIdentifier, IMFAttributes **ppAttributes) override {
        if (dwStreamIdentifier != 0 || !ppAttributes) return E_INVALIDARG;
        return MFCreateAttributes(ppAttributes, 2);
    }
    STDMETHODIMP SetD3DManager(IUnknown *) override { return S_OK; }

    // IMFGetService / IKsControl (required by Windows 11 Camera FrameServer contract)
    STDMETHODIMP GetService(REFGUID, REFIID riid, LPVOID *ppvObject) override {
        return QueryInterface(riid, ppvObject);
    }
    STDMETHODIMP KsProperty(PKSPROPERTY, ULONG, LPVOID, ULONG, ULONG *BytesReturned) override {
        if (BytesReturned) *BytesReturned = 0;
        return HRESULT_FROM_WIN32(ERROR_SET_NOT_FOUND);
    }
    STDMETHODIMP KsMethod(PKSMETHOD, ULONG, LPVOID, ULONG, ULONG *BytesReturned) override {
        if (BytesReturned) *BytesReturned = 0;
        return HRESULT_FROM_WIN32(ERROR_SET_NOT_FOUND);
    }
    STDMETHODIMP KsEvent(PKSEVENT, ULONG, LPVOID, ULONG, ULONG *BytesReturned) override {
        if (BytesReturned) *BytesReturned = 0;
        return HRESULT_FROM_WIN32(ERROR_SET_NOT_FOUND);
    }

private:
    std::atomic<long> refCount_{1};
    std::atomic<bool> shutdown_{false};
    std::atomic<bool> pumping_{false};
    ComPtr<IMFMediaEventQueue> events_;
    ComPtr<IMFAttributes> attrs_;
    ComPtr<IMFPresentationDescriptor> pd_;
    ComPtr<BBVCamMediaStream> stream_;
    std::thread pumpThread_;

    static LONGLONG nowHns() {
        return static_cast<LONGLONG>(MFGetSystemTime());
    }

    void startPumpThread() {
        if (pumping_.exchange(true, std::memory_order_acq_rel)) return;
        pumpThread_ = std::thread([this]() { runCaptureLoop(); });
    }

    void stopPumpThread() {
        if (pumping_.exchange(false, std::memory_order_acq_rel)) {
            if (pumpThread_.joinable()) pumpThread_.join();
        }
    }

    void runCaptureLoop() {
        CoInitializeEx(nullptr, COINIT_MULTITHREADED);
        bb::IEC61883Demuxer demux;
        bb::MFVideoDecoder decoder(kCamWidth, kCamHeight);
        std::unique_ptr<bb::BBTransport> transport;
        std::unique_ptr<bb::BBSession> session;

        auto lastLive = std::chrono::steady_clock::now() - std::chrono::seconds(1);
        auto lastReconnect = std::chrono::steady_clock::now() - std::chrono::seconds(2);
        std::vector<uint8_t> standbyNV12;
        int standbyPhase = 0;

        while (pumping_.load(std::memory_order_acquire)) {
            auto now = std::chrono::steady_clock::now();
            if (!session && std::chrono::duration<double>(now - lastReconnect).count() >= 1.0) {
                lastReconnect = now;
                try {
                    transport = bb::openWindowsTransport();
                    session = std::make_unique<bb::BBSession>(*transport);
                    demux.reset();
                    session->onIsochPacket = [&](const std::vector<uint8_t> &pkt) {
                        for (const auto &f : demux.feed1394IsochPacket(pkt.data(), pkt.size())) {
                            decoder.decode(f, nowHns(), kFrameDurHns, [&](IMFSample *sample) {
                                stream_->pushDecodedSample(sample);
                                lastLive = std::chrono::steady_clock::now();
                            });
                        }
                    };
                    session->startCMPStream(63);
                } catch (...) {
                    session.reset();
                    transport.reset();
                }
            }

            if (session) {
                try {
                    if (session->pumpIncoming(65536) == 0) {
                        std::this_thread::sleep_for(std::chrono::microseconds(1500));
                    }
                } catch (...) {
                    session.reset();
                    transport.reset();
                }
            } else {
                std::this_thread::sleep_for(std::chrono::milliseconds(15));
            }

            if (std::chrono::duration<double>(std::chrono::steady_clock::now() - lastLive).count() >= 0.25) {
                bb::fillStandbyNV12(standbyNV12, kCamWidth, kCamHeight, standbyPhase++);
                if (auto sb = bb::MFVideoDecoder::makeNV12Sample(standbyNV12.data(), standbyNV12.size(), nowHns(), 666667)) {
                    stream_->pushDecodedSample(sb.Get());
                    lastLive = std::chrono::steady_clock::now() - std::chrono::milliseconds(184);
                }
            }
        }

        if (session) {
            session->stopCMPStream();
            session.reset();
        }
        transport.reset();
        CoUninitialize();
    }
};

STDMETHODIMP BBVCamMediaStream::GetMediaSource(IMFMediaSource **ppMediaSource) {
    if (!ppMediaSource) return E_POINTER;
    *ppMediaSource = parent_;
    (*ppMediaSource)->AddRef();
    return S_OK;
}

class BBVCamClassFactory final : public IClassFactory {
public:
    BBVCamClassFactory() { ++g_dllRefCount; }
    ~BBVCamClassFactory() { --g_dllRefCount; }

    STDMETHODIMP QueryInterface(REFIID riid, void **ppv) override {
        if (!ppv) return E_POINTER;
        if (riid == __uuidof(IUnknown) || riid == __uuidof(IClassFactory)) {
            *ppv = static_cast<IClassFactory *>(this);
            AddRef();
            return S_OK;
        }
        *ppv = nullptr;
        return E_NOINTERFACE;
    }
    STDMETHODIMP_(ULONG) AddRef() override { return static_cast<ULONG>(++refCount_); }
    STDMETHODIMP_(ULONG) Release() override {
        ULONG r = static_cast<ULONG>(--refCount_);
        if (r == 0) delete this;
        return r;
    }

    STDMETHODIMP CreateInstance(IUnknown *pUnkOuter, REFIID riid, void **ppvObject) override {
        if (pUnkOuter) return CLASS_E_NOAGGREGATION;
        return BBVCamMediaSource::CreateInstance(riid, ppvObject);
    }
    STDMETHODIMP LockServer(BOOL fLock) override {
        if (fLock) ++g_dllRefCount;
        else       --g_dllRefCount;
        return S_OK;
    }

private:
    std::atomic<long> refCount_{1};
};

} // namespace

BOOL APIENTRY DllMain(HMODULE hModule, DWORD reason, LPVOID) {
    if (reason == DLL_PROCESS_ATTACH) {
        g_hModule = hModule;
        DisableThreadLibraryCalls(hModule);
    }
    return TRUE;
}

STDAPI DllCanUnloadNow() {
    return (g_dllRefCount.load() == 0) ? S_OK : S_FALSE;
}

STDAPI DllGetClassObject(REFCLSID rclsid, REFIID riid, LPVOID *ppv) {
    if (!ppv) return E_POINTER;
    if (rclsid != CLSID_BurningBridgeVCamSource) return CLASS_E_CLASSNOTAVAILABLE;
    auto *factory = new (std::nothrow) BBVCamClassFactory();
    if (!factory) return E_OUTOFMEMORY;
    HRESULT hr = factory->QueryInterface(riid, ppv);
    factory->Release();
    return hr;
}

STDAPI DllRegisterServer() {
    wchar_t modulePath[MAX_PATH]{};
    if (!GetModuleFileNameW(g_hModule, modulePath, MAX_PATH)) {
        return HRESULT_FROM_WIN32(GetLastError());
    }
    std::wstring keyPath = std::wstring(L"Software\\Classes\\CLSID\\") + kBurningBridgeVCamClsidStr + L"\\InprocServer32";
    HKEY hKey = nullptr;
    LSTATUS st = RegCreateKeyExW(HKEY_CURRENT_USER, keyPath.c_str(), 0, nullptr, 0, KEY_WRITE, nullptr, &hKey, nullptr);
    if (st != ERROR_SUCCESS) return HRESULT_FROM_WIN32(st);

    RegSetValueExW(
        hKey, nullptr, 0, REG_SZ,
        reinterpret_cast<const BYTE *>(modulePath),
        static_cast<DWORD>((wcslen(modulePath) + 1) * sizeof(wchar_t)));
    const wchar_t model[] = L"Both";
    RegSetValueExW(hKey, L"ThreadingModel", 0, REG_SZ, reinterpret_cast<const BYTE *>(model), sizeof(model));
    RegCloseKey(hKey);
    return S_OK;
}

STDAPI DllUnregisterServer() {
    std::wstring keyPath = std::wstring(L"Software\\Classes\\CLSID\\") + kBurningBridgeVCamClsidStr;
    RegDeleteTreeW(HKEY_CURRENT_USER, keyPath.c_str());
    return S_OK;
}

#endif // _WIN32
