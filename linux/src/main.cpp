#include "bb_ffmpeg_v4l2.hpp"
#include "bb_transport_linux.hpp"

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>
#include <memory>
#include <string>

namespace {
std::atomic<bool> g_stop{false};
void onSignal(int) { g_stop.store(true, std::memory_order_release); }

void printUsage(const char *argv0) {
    std::fprintf(
        stderr,
        "Usage: %s [options]\n"
        "  --probe                 Probe BurningBridge 1394a status, peer GUID, and oPCR0\n"
        "  --avc <cmd>             Send AV/C VTR command: play | pause | stop | rew | ff\n"
        "  --v4l2 <dev>            Decode HDV/DV25 into V4L2 YUYV loopback (e.g. /dev/video10)\n"
        "  --capture <path|->      Capture raw IEC 61883-4 MPEG-2 TS (.ts) or DV25 (.dv) to file or stdout (-)\n"
        "  --seconds <sec>         Optional duration limit for --capture / --v4l2 (default: continuous)\n"
        "  --channel <0..63>       IEC 61883-1 CMP oPCR0 isochronous channel (default: 63)\n"
        "  --width <px>            V4L2 output width (default: 1920)\n"
        "  --height <px>           V4L2 output height (default: 1080)\n"
        "  --tty <path>            Force CDC TTY fallback (e.g. /dev/ttyACM0) instead of libusb-1.0\n",
        argv0);
}
} // namespace

int main(int argc, char **argv) {
    bool doProbe = false;
    std::string avcArg;
    std::string v4l2Dev;
    std::string capturePath;
    std::string ttyPath;
    double maxSeconds = 0.0;
    uint8_t channel = 63;
    int outWidth = 1920;
    int outHeight = 1080;

    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--probe") {
            doProbe = true;
        } else if (a == "--avc" && i + 1 < argc) {
            avcArg = argv[++i];
        } else if (a == "--v4l2" && i + 1 < argc) {
            v4l2Dev = argv[++i];
        } else if (a == "--capture" && i + 1 < argc) {
            capturePath = argv[++i];
        } else if (a == "--seconds" && i + 1 < argc) {
            maxSeconds = std::atof(argv[++i]);
        } else if (a == "--channel" && i + 1 < argc) {
            channel = static_cast<uint8_t>(std::atoi(argv[++i]) & 0x3F);
        } else if (a == "--width" && i + 1 < argc) {
            outWidth = std::atoi(argv[++i]);
        } else if (a == "--height" && i + 1 < argc) {
            outHeight = std::atoi(argv[++i]);
        } else if (a == "--tty" && i + 1 < argc) {
            ttyPath = argv[++i];
        } else {
            printUsage(argv[0]);
            return (a == "--help" || a == "-h") ? 0 : 1;
        }
    }

    if (!doProbe && avcArg.empty() && v4l2Dev.empty() && capturePath.empty()) {
        doProbe = true;
    }

    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);

    try {
        auto transport = bb::openLinuxTransport(ttyPath);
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

        if (!v4l2Dev.empty() || !capturePath.empty()) {
            bb::IEC61883Demuxer demux;
            std::unique_ptr<bb::FFmpegYuyvDecoder> decoder;
            std::unique_ptr<bb::V4L2LoopbackSink> v4l2;
            std::ofstream capFile;
            bool capStdout = (capturePath == "-");

            if (!v4l2Dev.empty()) {
                decoder = std::make_unique<bb::FFmpegYuyvDecoder>(outWidth, outHeight);
                v4l2    = std::make_unique<bb::V4L2LoopbackSink>(v4l2Dev, outWidth, outHeight);
                std::fprintf(stderr, "[V4L2] Streaming %dx%d YUYV422 to %s\n", outWidth, outHeight, v4l2Dev.c_str());
            }
            if (!capturePath.empty() && !capStdout) {
                capFile.open(capturePath, std::ios::binary | std::ios::trunc);
                if (!capFile) throw std::runtime_error("Failed to open output file: " + capturePath);
            }

            uint64_t rawBytesWritten = 0;
            uint64_t decodedFrames   = 0;
            auto lastLiveTime        = std::chrono::steady_clock::now() - std::chrono::seconds(1);

            if (!capturePath.empty()) {
                auto writeRaw = [&](const uint8_t *ptr, size_t len) {
                    if (capStdout) {
                        std::fwrite(ptr, 1, len, stdout);
                    } else {
                        capFile.write(reinterpret_cast<const char *>(ptr), static_cast<std::streamsize>(len));
                    }
                    rawBytesWritten += len;
                };
                demux.onRawMPEG2TS = writeRaw;
                demux.onRawDVFrame = writeRaw;
            }

            session.onIsochPacket = [&](const std::vector<uint8_t> &pkt) {
                auto frames = demux.feed1394IsochPacket(pkt.data(), pkt.size());
                if (decoder && v4l2) {
                    for (const auto &f : frames) {
                        decoder->decode(f, [&](const uint8_t *yuyv, size_t len) {
                            v4l2->writeFrame(yuyv, len);
                            ++decodedFrames;
                            lastLiveTime = std::chrono::steady_clock::now();
                        });
                    }
                }
            };

            session.startCMPStream(channel);
            auto t0 = std::chrono::steady_clock::now();
            std::vector<uint8_t> standbyBuf;
            int standbyPhase = 0;

            while (!g_stop.load(std::memory_order_acquire)) {
                auto now = std::chrono::steady_clock::now();
                if (maxSeconds > 0.0 &&
                    std::chrono::duration<double>(now - t0).count() >= maxSeconds) {
                    break;
                }
                size_t got = session.pumpIncoming(65536);
                if (got == 0) {
                    std::this_thread::sleep_for(std::chrono::microseconds(1500));
                }
                if (v4l2 && std::chrono::duration<double>(now - lastLiveTime).count() >= 0.25) {
                    bb::FFmpegYuyvDecoder::fillStandbyYuyv(standbyBuf, outWidth, outHeight, standbyPhase++);
                    v4l2->writeFrame(standbyBuf.data(), standbyBuf.size());
                    lastLiveTime = now - std::chrono::milliseconds(184);
                }
            }

            session.stopCMPStream();
            if (capStdout) std::fflush(stdout);
            double dt = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
            std::fprintf(
                stderr,
                "[DONE] %.2fs | 1394_CRC_OK=%llu (rejected=%llu) | V4L2_frames=%llu | RawBytes=%llu\n",
                dt,
                static_cast<unsigned long long>(demux.validIsochPackets),
                static_cast<unsigned long long>(demux.crcRejectedPackets),
                static_cast<unsigned long long>(decodedFrames),
                static_cast<unsigned long long>(rawBytesWritten));
        }
    } catch (const std::exception &e) {
        std::fprintf(stderr, "Error: %s\n", e.what());
        return 1;
    }
    return 0;
}
