#include "bb_ffmpeg_v4l2.hpp"

extern "C" {
#include <libavcodec/avcodec.h>
#include <libavutil/imgutils.h>
#include <libswscale/swscale.h>
}

#include <cmath>
#include <cstring>
#include <errno.h>
#include <fcntl.h>
#include <stdexcept>
#include <sys/ioctl.h>
#include <unistd.h>

#ifdef __linux__
#include <linux/videodev2.h>
#endif

namespace bb {

FFmpegYuyvDecoder::FFmpegYuyvDecoder(int outWidth, int outHeight)
    : outWidth_(outWidth), outHeight_(outHeight), yuyvBuf_(static_cast<size_t>(outWidth) * static_cast<size_t>(outHeight) * 2U, 0) {
    avFrame_ = av_frame_alloc();
    avPkt_   = av_packet_alloc();
    if (!avFrame_ || !avPkt_) {
        closeCodec();
        throw std::runtime_error("Failed to allocate AVFrame/AVPacket");
    }
}

FFmpegYuyvDecoder::~FFmpegYuyvDecoder() {
    closeCodec();
    if (avPkt_) av_packet_free(&avPkt_);
    if (avFrame_) av_frame_free(&avFrame_);
}

void FFmpegYuyvDecoder::closeCodec() {
    if (swsCtx_) {
        sws_freeContext(swsCtx_);
        swsCtx_ = nullptr;
        swsSrcW_ = 0;
        swsSrcH_ = 0;
        swsSrcFmt_ = -1;
    }
    if (codecCtx_) {
        avcodec_free_context(&codecCtx_);
        codecCtx_ = nullptr;
    }
    activeCodecTag_ = 0;
}

bool FFmpegYuyvDecoder::ensureCodec(DemuxedFrame::Codec codec) {
    int wantTag = (codec == DemuxedFrame::Codec::MPEG2Video) ? 1 : 2;
    if (codecCtx_ && activeCodecTag_ == wantTag) return true;

    closeCodec();
    AVCodecID id = (codec == DemuxedFrame::Codec::MPEG2Video) ? AV_CODEC_ID_MPEG2VIDEO : AV_CODEC_ID_DVVIDEO;
    const AVCodec *dec = avcodec_find_decoder(id);
    if (!dec) return false;

    codecCtx_ = avcodec_alloc_context3(dec);
    if (!codecCtx_) return false;
    codecCtx_->thread_count = 2;
    codecCtx_->thread_type  = FF_THREAD_SLICE; // zero-frame-delay slice threading for live V4L2 capture
    if (avcodec_open2(codecCtx_, dec, nullptr) < 0) {
        avcodec_free_context(&codecCtx_);
        return false;
    }
    activeCodecTag_ = wantTag;
    return true;
}

int FFmpegYuyvDecoder::decode(
    const DemuxedFrame &frame,
    const std::function<void(const uint8_t *, size_t)> &onYuyvFrame) {
    if (frame.data.empty() || !ensureCodec(frame.codec)) return 0;

    // libavcodec requires AV_INPUT_BUFFER_PADDING_SIZE zeroed tail bytes.
    std::vector<uint8_t> padded(frame.data.size() + AV_INPUT_BUFFER_PADDING_SIZE, 0);
    std::memcpy(padded.data(), frame.data.data(), frame.data.size());

    av_packet_unref(avPkt_);
    avPkt_->data = padded.data();
    avPkt_->size = static_cast<int>(frame.data.size());

    auto drainFrames = [&]() -> int {
        int count = 0;
        while (avcodec_receive_frame(codecCtx_, avFrame_) == 0) {
            if (avFrame_->width <= 0 || avFrame_->height <= 0) continue;
            if (!swsCtx_ || swsSrcW_ != avFrame_->width || swsSrcH_ != avFrame_->height || swsSrcFmt_ != avFrame_->format) {
                if (swsCtx_) sws_freeContext(swsCtx_);
                swsCtx_ = sws_getContext(
                    avFrame_->width,
                    avFrame_->height,
                    static_cast<AVPixelFormat>(avFrame_->format),
                    outWidth_,
                    outHeight_,
                    AV_PIX_FMT_YUYV422,
                    SWS_BILINEAR,
                    nullptr,
                    nullptr,
                    nullptr);
                swsSrcW_   = avFrame_->width;
                swsSrcH_   = avFrame_->height;
                swsSrcFmt_ = avFrame_->format;
            }
            if (swsCtx_) {
                uint8_t *dstSlices[4] = {yuyvBuf_.data(), nullptr, nullptr, nullptr};
                int dstStrides[4]     = {outWidth_ * 2, 0, 0, 0};
                sws_scale(swsCtx_, avFrame_->data, avFrame_->linesize, 0, avFrame_->height, dstSlices, dstStrides);
                if (onYuyvFrame) onYuyvFrame(yuyvBuf_.data(), yuyvBuf_.size());
                ++count;
            }
            av_frame_unref(avFrame_);
        }
        return count;
    };

    if (avcodec_send_packet(codecCtx_, avPkt_) < 0) return 0;
    int got = drainFrames();
    // Flush B/reorder delay for single-AU or end-of-sequence bursts when needed:
    if (got == 0 && frame.codec == DemuxedFrame::Codec::MPEG2Video) {
        avcodec_send_packet(codecCtx_, nullptr);
        got += drainFrames();
        avcodec_flush_buffers(codecCtx_);
    }
    return got;
}

void FFmpegYuyvDecoder::fillStandbyYuyv(std::vector<uint8_t> &dst, int width, int height, int phase) {
    size_t total = static_cast<size_t>(width) * static_cast<size_t>(height) * 2U;
    if (dst.size() != total) dst.resize(total);

    int barH   = std::max(8, height / 36);
    int emberX = (phase * 16) % std::max(width, 1);
    int emberW = std::max(48, width / 10);

    for (int y = 0; y < height; ++y) {
        uint8_t *row = dst.data() + static_cast<size_t>(y) * static_cast<size_t>(width) * 2U;
        bool isBar = (y >= height - barH * 2) && (y < height - barH);
        for (int x = 0; x + 1 < width; x += 2) {
            size_t off = static_cast<size_t>(x) * 2U;
            if (isBar && std::abs(x - emberX) < emberW) {
                // YUYV: Y0, U(Cb), Y1, V(Cr) -> BurningBridge amber
                row[off + 0] = 148;
                row[off + 1] = 64;
                row[off + 2] = 148;
                row[off + 3] = 212;
            } else {
                row[off + 0] = 28;
                row[off + 1] = 128;
                row[off + 2] = 28;
                row[off + 3] = 128;
            }
        }
    }
}

V4L2LoopbackSink::V4L2LoopbackSink(const std::string &devicePath, int width, int height, int fpsNum, int fpsDen)
    : path_(devicePath), frameBytes_(static_cast<size_t>(width) * static_cast<size_t>(height) * 2U) {
#ifdef __linux__
    fd_ = ::open(devicePath.c_str(), O_RDWR);
    if (fd_ < 0) {
        throw std::runtime_error("open(" + devicePath + ") failed: " + std::strerror(errno));
    }

    v4l2_capability cap{};
    if (::ioctl(fd_, VIDIOC_QUERYCAP, &cap) < 0) {
        int err = errno;
        close();
        throw std::runtime_error("VIDIOC_QUERYCAP(" + devicePath + ") failed: " + std::strerror(err));
    }

    v4l2_format fmt{};
    fmt.type                = V4L2_BUF_TYPE_VIDEO_OUTPUT;
    fmt.fmt.pix.width       = static_cast<uint32_t>(width);
    fmt.fmt.pix.height      = static_cast<uint32_t>(height);
    fmt.fmt.pix.pixelformat = V4L2_PIX_FMT_YUYV;
    fmt.fmt.pix.field       = V4L2_FIELD_NONE;
    fmt.fmt.pix.bytesperline = static_cast<uint32_t>(width * 2);
    fmt.fmt.pix.sizeimage   = static_cast<uint32_t>(frameBytes_);
    fmt.fmt.pix.colorspace  = V4L2_COLORSPACE_REC709;
    if (::ioctl(fd_, VIDIOC_S_FMT, &fmt) < 0) {
        int err = errno;
        close();
        throw std::runtime_error("VIDIOC_S_FMT(" + devicePath + ") failed: " + std::strerror(err) +
                                 " (is v4l2loopback loaded?)");
    }

    v4l2_streamparm parm{};
    parm.type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
    parm.parm.output.timeperframe.numerator   = static_cast<uint32_t>(fpsDen);
    parm.parm.output.timeperframe.denominator = static_cast<uint32_t>(fpsNum);
    (void)::ioctl(fd_, VIDIOC_S_PARM, &parm);
#else
    (void)fpsNum;
    (void)fpsDen;
    throw std::runtime_error("V4L2LoopbackSink requires Linux (<linux/videodev2.h>) for " + devicePath);
#endif
}

V4L2LoopbackSink::~V4L2LoopbackSink() { close(); }

void V4L2LoopbackSink::writeFrame(const uint8_t *yuyv, size_t len) {
    if (fd_ < 0 || len < frameBytes_) return;
    ssize_t n = ::write(fd_, yuyv, frameBytes_);
    if (n < 0 && errno != EAGAIN && errno != EINTR) {
        throw std::runtime_error("V4L2 write(" + path_ + ") failed: " + std::strerror(errno));
    }
}

void V4L2LoopbackSink::close() {
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
}

} // namespace bb
