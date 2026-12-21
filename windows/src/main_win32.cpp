#include "bb_transport_win32.hpp"
#include "bb_vcam_source.hpp"

#ifdef _WIN32

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#include <mfapi.h>
#include <mfidl.h>
#include <mfvirtualcamera.h>
#include <wrl/client.h>

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <string>

#pragma comment(lib, "mfplat.lib")
#pragma comment(lib, "mf.lib")
#pragma comment(lib, "mfuuid.lib")
#pragma comment(lib, "ole32.lib")

namespace {
std::atomic<bool> g_stop{false};
void onSignal(int) { g_stop.store(true, std::memory_order_release); }

HRESULT registerLocalVCamDll() {
    HMODULE dll = LoadLibraryW(L"BurningBridgeVCam.dll");
    if (!dll) return HRESULT_FROM_WIN32(GetLastError());
    using RegFn = HRESULT(STDAPICALLTYPE *)();
    auto fn = reinterpret_cast<RegFn>(GetProcAddress(dll, "DllRegisterServer"));
    HRESULT hr = fn ? fn() : E_FAIL;
    FreeLibrary(dll);
    return hr;
}

int runVirtualCameraHost() {
    HRESULT hr = CoInitializeEx(nullptr, COINIT_MULTITHREADED);
    if (FAILED(hr)) return 1;
    hr = MFStartup(MF_VERSION);
    if (FAILED(hr)) {
        CoUninitialize();
        return 1;
    }

    hr = registerLocalVCamDll();
    if (FAILED(hr)) {
        std::fprintf(stderr, "Failed to self-register BurningBridgeVCam.dll (0x%08lX)\n", static_cast<unsigned long>(hr));
        MFShutdown();
        CoUninitialize();
        return 1;
    }

    Microsoft::WRL::ComPtr<IMFVirtualCamera> vcam;
    hr = MFCreateVirtualCamera(
        MFVirtualCameraType_SoftwareCameraSource,
        MFVirtualCameraLifetime_Session,
        MFVirtualCameraAccess_CurrentUser,
        L"BurningBridge FireWire Camera",
        kBurningBridgeVCamClsidStr,
        nullptr,
        0,
        &vcam);
    if (FAILED(hr) || !vcam) {
        std::fprintf(stderr, "MFCreateVirtualCamera failed (0x%08lX) — requires Windows 11 22H2+\n",
                     static_cast<unsigned long>(hr));
        MFShutdown();
        CoUninitialize();
        return 1;
    }

    hr = vcam->Start(nullptr);
    if (FAILED(hr)) {
        std::fprintf(stderr, "IMFVirtualCamera::Start failed (0x%08lX)\n", static_cast<unsigned long>(hr));
        MFShutdown();
        CoUninitialize();
        return 1;
    }

    std::fprintf(stderr, "[VCAM] 'BurningBridge FireWire Camera' active (1920x1080 NV12). Press Ctrl+C to stop.\n");
    while (!g_stop.load(std::memory_order_acquire)) {
        Sleep(100);
    }

    vcam->Stop();
    vcam->Remove();
    vcam.Reset();
    MFShutdown();
    CoUninitialize();
    return 0;
}

void printUsage(const char *argv0) {
    std::fprintf(
        stderr,
        "Usage: %s [options]\n"
        "  --probe                 Probe BurningBridge 1394a status, peer GUID, and oPCR0\n"
        "  --avc <cmd>             Send AV/C VTR command: play | pause | stop | rew | ff\n"
        "  --virtual-camera        Start Windows 11 Media Foundation system virtual camera\n"
        "  --capture <path>        Capture raw IEC 61883-4 MPEG-2 TS (.ts) or DV25 (.dv)\n"
        "  --seconds <sec>         Optional capture duration in seconds\n"
        "  --channel <0..63>       IEC 61883-1 CMP oPCR0 channel (default: 63)\n"
        "  --com <COMx>            Force CDC COM port fallback instead of WinUSB\n",
        argv0);
}
} // namespace

int main(int argc, char **argv) {
    bool doProbe = false;
    bool doVCam = false;
    std::string avcArg;
    std::string capturePath;
    std::string comOverride;
    double maxSeconds = 0.0;
    uint8_t channel = 63;

    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--probe") doProbe = true;
        else if (a == "--virtual-camera") doVCam = true;
        else if (a == "--avc" && i + 1 < argc) avcArg = argv[++i];
        else if (a == "--capture" && i + 1 < argc) capturePath = argv[++i];
        else if (a == "--seconds" && i + 1 < argc) maxSeconds = std::atof(argv[++i]);
        else if (a == "--channel" && i + 1 < argc) channel = static_cast<uint8_t>(std::atoi(argv[++i]) & 0x3F);
        else if (a == "--com" && i + 1 < argc) comOverride = argv[++i];
        else {
            printUsage(argv[0]);
            return (a == "--help" || a == "-h") ? 0 : 1;
        }
    }

    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);

    if (doVCam) {
        return runVirtualCameraHost();
    }
    if (!doProbe && avcArg.empty() && capturePath.empty()) {
        doProbe = true;
    }

    try {
        auto transport = bb::openWindowsTransport(comOverride);
        bb::BBSession session(*transport);
        std::fprintf(stderr, "[BB] Transport: %s\n", transport->name().c_str());

        if (doProbe) {
            auto st = session.getStatus();
            std::fprintf(
                stderr,
                "[BB] LocalNode=0x%04X Root=%d CM=%d AutoAck=%d Speed=%s PeerActive=%d HW_CRC=%u/%u (%u B)\n",
                st.localNodeID, st.isRoot ? 1 : 0, st.cmEnabled ? 1 : 0,
                st.autoAckEnabled ? 1 : 0, st.lastSpeed, st.peerActive ? 1 : 0,
                st.hwCrcOk, st.hwPackets, st.hwBytes);
            if (auto peer = session.probePeer()) {
                std::fprintf(
                    stderr,
                    "[PEER 0x%04X] GUID=0x%016llX oPCR0=0x%08X\n",
                    peer->nodeID,
                    static_cast<unsigned long long>(peer->guid),
                    peer->oPCR0);
            }
        }

        if (!avcArg.empty()) {
            bb::AVCVTRCommand cmd = bb::AVCVTRCommand::Play;
            if (avcArg == "play") cmd = bb::AVCVTRCommand::Play;
            else if (avcArg == "pause") cmd = bb::AVCVTRCommand::Pause;
            else if (avcArg == "stop") cmd = bb::AVCVTRCommand::Stop;
            else if (avcArg == "rew" || avcArg == "rewind") cmd = bb::AVCVTRCommand::Rewind;
            else if (avcArg == "ff") cmd = bb::AVCVTRCommand::FastForward;
            else throw std::runtime_error("Unknown --avc command: " + avcArg);

            auto resp = session.sendAVCVTR(cmd);
            std::fprintf(stderr, "[AV/C] %s ->", avcArg.c_str());
            for (uint8_t b : resp) std::fprintf(stderr, " %02X", b);
            std::fprintf(stderr, "\n");
        }

        if (!capturePath.empty()) {
            std::ofstream out(capturePath, std::ios::binary | std::ios::trunc);
            if (!out) throw std::runtime_error("Failed to open output file: " + capturePath);

            bb::IEC61883Demuxer demux;
            uint64_t written = 0;
            auto writeRaw = [&](const uint8_t *ptr, size_t len) {
                out.write(reinterpret_cast<const char *>(ptr), static_cast<std::streamsize>(len));
                written += len;
            };
            demux.onRawMPEG2TS = writeRaw;
            demux.onRawDVFrame = writeRaw;

            session.onIsochPacket = [&](const std::vector<uint8_t> &pkt) {
                (void)demux.feed1394IsochPacket(pkt.data(), pkt.size());
            };

            session.startCMPStream(channel);
            auto t0 = std::chrono::steady_clock::now();
            while (!g_stop.load(std::memory_order_acquire)) {
                if (maxSeconds > 0.0 &&
                    std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() >= maxSeconds) {
                    break;
                }
                if (session.pumpIncoming(65536) == 0) {
                    Sleep(1);
                }
            }
            session.stopCMPStream();
            std::fprintf(
                stderr,
                "[CAPTURE] Wrote %llu bytes | 1394_CRC_OK=%llu (rejected=%llu)\n",
                static_cast<unsigned long long>(written),
                static_cast<unsigned long long>(demux.validIsochPackets),
                static_cast<unsigned long long>(demux.crcRejectedPackets));
        }
    } catch (const std::exception &e) {
        std::fprintf(stderr, "Error: %s\n", e.what());
        return 1;
    }
    return 0;
}

#endif // _WIN32
