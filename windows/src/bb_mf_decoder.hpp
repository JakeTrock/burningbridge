#ifndef BB_MF_DECODER_HPP
#define BB_MF_DECODER_HPP

#include "../include/bb_core.hpp"

#ifdef _WIN32

#include <mfapi.h>
#include <mfidl.h>
#include <mfobjects.h>
#include <mftransform.h>
#include <wrl/client.h>

#include <functional>

namespace bb {

/// Decodes IEC 61883-4 HDV (`MFVideoFormat_MPG2`) and IEC 61883-2 DV25 (`MFVideoFormat_DVSD`) frames
/// using Windows Media Foundation MFTs + `CLSID_VideoProcessorMFT` into conformed `1920x1080` `NV12` `IMFSample`s.
class MFVideoDecoder {
public:
    MFVideoDecoder(UINT32 outWidth = 1920, UINT32 outHeight = 1080);
    ~MFVideoDecoder();

    UINT32 outWidth() const noexcept { return outWidth_; }
    UINT32 outHeight() const noexcept { return outHeight_; }

    int decode(
        const DemuxedFrame &frame,
        LONGLONG hnsTimestamp,
        LONGLONG hnsDuration,
        const std::function<void(IMFSample *)> &onSample);

    static Microsoft::WRL::ComPtr<IMFSample> makeNV12Sample(
        const uint8_t *nv12Bytes,
        size_t byteLen,
        LONGLONG hnsTimestamp,
        LONGLONG hnsDuration);

private:
    UINT32 outWidth_;
    UINT32 outHeight_;
    int activeCodecTag_ = 0; // 1 = MPEG2, 2 = DV25
    UINT32 srcWidth_ = 0;
    UINT32 srcHeight_ = 0;

    Microsoft::WRL::ComPtr<IMFTransform> decoderMft_;
    Microsoft::WRL::ComPtr<IMFTransform> videoProcMft_;
    bool decoderProvidesSamples_ = false;
    bool videoProcProvidesSamples_ = false;
    DWORD decoderOutSize_ = 0;
    DWORD videoProcOutSize_ = 0;

    bool ensurePipeline(DemuxedFrame::Codec codec, UINT32 srcW, UINT32 srcH);
    void resetPipeline();
    static Microsoft::WRL::ComPtr<IMFSample> allocSample(DWORD cbSize);
    bool drainTransform(
        IMFTransform *mft,
        bool mftAllocates,
        DWORD fallbackSize,
        const std::function<void(IMFSample *)> &onOut);
};

} // namespace bb

#endif // _WIN32
#endif // BB_MF_DECODER_HPP
