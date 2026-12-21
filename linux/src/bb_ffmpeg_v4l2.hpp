#ifndef BB_FFMPEG_V4L2_HPP
#define BB_FFMPEG_V4L2_HPP

#include "../include/bb_core.hpp"
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

struct AVCodecContext;
struct AVFrame;
struct AVPacket;
struct SwsContext;

namespace bb {

/// Decodes IEC 61883-4 HDV MPEG-2 Video and IEC 61883-2 SD DV25 frames via `libavcodec` + `libswscale`
/// into packed `YUYV422` (`V4L2_PIX_FMT_YUYV`, 2 bytes/pixel) frames conformed to `outWidth x outHeight`.
class FFmpegYuyvDecoder {
public:
    FFmpegYuyvDecoder(int outWidth = 1920, int outHeight = 1080);
    ~FFmpegYuyvDecoder();

    FFmpegYuyvDecoder(const FFmpegYuyvDecoder &) = delete;
    FFmpegYuyvDecoder &operator=(const FFmpegYuyvDecoder &) = delete;

    int outWidth() const noexcept { return outWidth_; }
    int outHeight() const noexcept { return outHeight_; }
    size_t frameByteSize() const noexcept { return static_cast<size_t>(outWidth_) * static_cast<size_t>(outHeight_) * 2U; }

    /// Decodes `frame` and invokes `onYuyvFrame(yuyvBytes, byteLen)` for each decoded video picture.
    int decode(const DemuxedFrame &frame, const std::function<void(const uint8_t *, size_t)> &onYuyvFrame);

    /// Writes a neutral dark charcoal `YUYV422` standby frame with an animated BurningBridge amber bar.
    static void fillStandbyYuyv(std::vector<uint8_t> &dst, int width, int height, int phase);

private:
    int outWidth_;
    int outHeight_;
    int activeCodecTag_ = 0; // 1 = MPEG2, 2 = DV25
    AVCodecContext *codecCtx_ = nullptr;
    AVFrame *avFrame_ = nullptr;
    AVPacket *avPkt_ = nullptr;
    SwsContext *swsCtx_ = nullptr;
    int swsSrcW_ = 0;
    int swsSrcH_ = 0;
    int swsSrcFmt_ = -1;
    std::vector<uint8_t> yuyvBuf_;

    bool ensureCodec(DemuxedFrame::Codec codec);
    void closeCodec();
};

/// Writes packed `V4L2_PIX_FMT_YUYV` (`YUYV422`) frames to a Linux V4L2 output/loopback node (e.g. `/dev/video10`).
class V4L2LoopbackSink {
public:
    V4L2LoopbackSink(const std::string &devicePath, int width, int height, int fpsNum = 30000, int fpsDen = 1001);
    ~V4L2LoopbackSink();

    V4L2LoopbackSink(const V4L2LoopbackSink &) = delete;
    V4L2LoopbackSink &operator=(const V4L2LoopbackSink &) = delete;

    void writeFrame(const uint8_t *yuyv, size_t len);
    void close();

private:
    std::string path_;
    int fd_ = -1;
    size_t frameBytes_ = 0;
};

} // namespace bb

#endif // BB_FFMPEG_V4L2_HPP
