#include "bb_mf_decoder.hpp"

#ifdef _WIN32

#include <codecapi.h>
#include <mferror.h>
#include <wmcodecdsp.h>

#pragma comment(lib, "mfplat.lib")
#pragma comment(lib, "mf.lib")
#pragma comment(lib, "mfuuid.lib")
#pragma comment(lib, "ole32.lib")

using Microsoft::WRL::ComPtr;

namespace bb {

MFVideoDecoder::MFVideoDecoder(UINT32 outWidth, UINT32 outHeight)
    : outWidth_(outWidth), outHeight_(outHeight) {}

MFVideoDecoder::~MFVideoDecoder() {
    resetPipeline();
}

void MFVideoDecoder::resetPipeline() {
    if (decoderMft_) {
        decoderMft_->ProcessMessage(MFT_MESSAGE_NOTIFY_END_OF_STREAM, 0);
        decoderMft_->ProcessMessage(MFT_MESSAGE_COMMAND_FLUSH, 0);
        decoderMft_.Reset();
    }
    if (videoProcMft_) {
        videoProcMft_->ProcessMessage(MFT_MESSAGE_COMMAND_FLUSH, 0);
        videoProcMft_.Reset();
    }
    activeCodecTag_ = 0;
    srcWidth_ = 0;
    srcHeight_ = 0;
}

ComPtr<IMFSample> MFVideoDecoder::allocSample(DWORD cbSize) {
    ComPtr<IMFMediaBuffer> buf;
    if (FAILED(MFCreateMemoryBuffer(cbSize, &buf))) return nullptr;
    ComPtr<IMFSample> sample;
    if (FAILED(MFCreateSample(&sample))) return nullptr;
    if (FAILED(sample->AddBuffer(buf.Get()))) return nullptr;
    return sample;
}

ComPtr<IMFSample> MFVideoDecoder::makeNV12Sample(
    const uint8_t *nv12Bytes, size_t byteLen, LONGLONG hnsTimestamp, LONGLONG hnsDuration) {
    auto sample = allocSample(static_cast<DWORD>(byteLen));
    if (!sample) return nullptr;

    ComPtr<IMFMediaBuffer> buf;
    if (FAILED(sample->GetBufferByIndex(0, &buf))) return nullptr;
    BYTE *dst = nullptr;
    if (FAILED(buf->Lock(&dst, nullptr, nullptr))) return nullptr;
    std::memcpy(dst, nv12Bytes, byteLen);
    buf->Unlock();
    buf->SetCurrentLength(static_cast<DWORD>(byteLen));

    sample->SetSampleTime(hnsTimestamp);
    sample->SetSampleDuration(hnsDuration);
    return sample;
}

bool MFVideoDecoder::ensurePipeline(DemuxedFrame::Codec codec, UINT32 srcW, UINT32 srcH) {
    int wantTag = (codec == DemuxedFrame::Codec::MPEG2Video) ? 1 : 2;
    if (decoderMft_ && videoProcMft_ && activeCodecTag_ == wantTag && srcWidth_ == srcW && srcHeight_ == srcH) {
        return true;
    }
    resetPipeline();

    GUID inSubtype = (codec == DemuxedFrame::Codec::MPEG2Video) ? MFVideoFormat_MPG2 : MFVideoFormat_DVSD;
    MFT_REGISTER_TYPE_INFO inReg{MFMediaType_Video, inSubtype};

    IMFActivate **activates = nullptr;
    UINT32 activateCount = 0;
    HRESULT hr = MFTEnumEx(
        MFT_CATEGORY_VIDEO_DECODER,
        MFT_ENUM_FLAG_SYNCMFT | MFT_ENUM_FLAG_LOCALMFT | MFT_ENUM_FLAG_SORTANDFILTER,
        &inReg,
        nullptr,
        &activates,
        &activateCount);
    if (FAILED(hr) || activateCount == 0) return false;

    hr = activates[0]->ActivateObject(IID_PPV_ARGS(&decoderMft_));
    for (UINT32 i = 0; i < activateCount; ++i) activates[i]->Release();
    CoTaskMemFree(activates);
    if (FAILED(hr) || !decoderMft_) return false;

    ComPtr<IMFAttributes> decAttrs;
    if (SUCCEEDED(decoderMft_->GetAttributes(&decAttrs)) && decAttrs) {
        decAttrs->SetUINT32(CODECAPI_AVLowLatencyMode, TRUE);
    }

    ComPtr<IMFMediaType> decInType;
    if (FAILED(MFCreateMediaType(&decInType))) return false;
    decInType->SetGUID(MF_MT_MAJOR_TYPE, MFMediaType_Video);
    decInType->SetGUID(MF_MT_SUBTYPE, inSubtype);
    MFSetAttributeSize(decInType.Get(), MF_MT_FRAME_SIZE, srcW, srcH);
    MFSetAttributeRatio(decInType.Get(), MF_MT_FRAME_RATE, (srcH == 576) ? 25 : 30000, (srcH == 576) ? 1 : 1001);
    if (codec == DemuxedFrame::Codec::MPEG2Video && srcW == 1440 && srcH == 1080) {
        MFSetAttributeRatio(decInType.Get(), MF_MT_PIXEL_ASPECT_RATIO, 4, 3);
    } else {
        MFSetAttributeRatio(decInType.Get(), MF_MT_PIXEL_ASPECT_RATIO, 1, 1);
    }
    if (FAILED(decoderMft_->SetInputType(0, decInType.Get(), 0))) return false;

    // Pick first uncompressed output subtype advertised by the decoder MFT (typically NV12 or YUY2).
    ComPtr<IMFMediaType> decOutType;
    for (DWORD idx = 0; SUCCEEDED(decoderMft_->GetOutputAvailableType(0, idx, &decOutType)); ++idx) {
        if (SUCCEEDED(decoderMft_->SetOutputType(0, decOutType.Get(), 0))) {
            break;
        }
        decOutType.Reset();
    }
    if (!decOutType) return false;

    MFT_OUTPUT_STREAM_INFO decInfo{};
    decoderMft_->GetOutputStreamInfo(0, &decInfo);
    decoderProvidesSamples_ = (decInfo.dwFlags & (MFT_OUTPUT_STREAM_PROVIDES_SAMPLES | MFT_OUTPUT_STREAM_CAN_PROVIDE_SAMPLES)) != 0;
    decoderOutSize_ = (decInfo.cbSize > 0) ? decInfo.cbSize : (srcW * srcH * 2);

    // Instantiate VideoProcessorMFT to conform/unsqueeze any decoder YUV subtype & resolution to outWidth_ x outHeight_ NV12.
    if (FAILED(CoCreateInstance(CLSID_VideoProcessorMFT, nullptr, CLSCTX_INPROC_SERVER, IID_PPV_ARGS(&videoProcMft_)))) {
        return false;
    }
    if (FAILED(videoProcMft_->SetInputType(0, decOutType.Get(), 0))) return false;

    ComPtr<IMFMediaType> vpOutType;
    if (FAILED(MFCreateMediaType(&vpOutType))) return false;
    vpOutType->SetGUID(MF_MT_MAJOR_TYPE, MFMediaType_Video);
    vpOutType->SetGUID(MF_MT_SUBTYPE, MFVideoFormat_NV12);
    MFSetAttributeSize(vpOutType.Get(), MF_MT_FRAME_SIZE, outWidth_, outHeight_);
    MFSetAttributeRatio(vpOutType.Get(), MF_MT_FRAME_RATE, 30000, 1001);
    MFSetAttributeRatio(vpOutType.Get(), MF_MT_PIXEL_ASPECT_RATIO, 1, 1);
    vpOutType->SetUINT32(MF_MT_INTERLACE_MODE, MFVideoInterlace_Progressive);
    if (FAILED(videoProcMft_->SetOutputType(0, vpOutType.Get(), 0))) return false;

    MFT_OUTPUT_STREAM_INFO vpInfo{};
    videoProcMft_->GetOutputStreamInfo(0, &vpInfo);
    videoProcProvidesSamples_ = (vpInfo.dwFlags & (MFT_OUTPUT_STREAM_PROVIDES_SAMPLES | MFT_OUTPUT_STREAM_CAN_PROVIDE_SAMPLES)) != 0;
    videoProcOutSize_ = (vpInfo.cbSize > 0) ? vpInfo.cbSize : (outWidth_ * outHeight_ * 3 / 2);

    decoderMft_->ProcessMessage(MFT_MESSAGE_NOTIFY_BEGIN_STREAMING, 0);
    decoderMft_->ProcessMessage(MFT_MESSAGE_NOTIFY_START_OF_STREAM, 0);
    videoProcMft_->ProcessMessage(MFT_MESSAGE_NOTIFY_BEGIN_STREAMING, 0);
    videoProcMft_->ProcessMessage(MFT_MESSAGE_NOTIFY_START_OF_STREAM, 0);

    activeCodecTag_ = wantTag;
    srcWidth_       = srcW;
    srcHeight_      = srcH;
    return true;
}

bool MFVideoDecoder::drainTransform(
    IMFTransform *mft,
    bool mftAllocates,
    DWORD fallbackSize,
    const std::function<void(IMFSample *)> &onOut) {
    bool any = false;
    for (;;) {
        MFT_OUTPUT_DATA_BUFFER outBuf{};
        ComPtr<IMFSample> localSample;
        if (!mftAllocates) {
            localSample = allocSample(fallbackSize);
            if (!localSample) break;
            outBuf.pSample = localSample.Get();
        }
        DWORD status = 0;
        HRESULT hr = mft->ProcessOutput(0, 1, &outBuf, &status);
        if (outBuf.pEvents) outBuf.pEvents->Release();

        if (hr == MF_E_TRANSFORM_NEED_MORE_INPUT) {
            break;
        }
        if (hr == MF_E_TRANSFORM_STREAM_CHANGE) {
            ComPtr<IMFMediaType> newType;
            if (SUCCEEDED(mft->GetOutputAvailableType(0, 0, &newType))) {
                mft->SetOutputType(0, newType.Get(), 0);
                if (mft == decoderMft_.Get() && videoProcMft_) {
                    videoProcMft_->SetInputType(0, newType.Get(), 0);
                }
            }
            continue;
        }
        if (FAILED(hr)) break;

        if (outBuf.pSample) {
            any = true;
            onOut(outBuf.pSample);
            if (mftAllocates) outBuf.pSample->Release();
        }
    }
    return any;
}

int MFVideoDecoder::decode(
    const DemuxedFrame &frame,
    LONGLONG hnsTimestamp,
    LONGLONG hnsDuration,
    const std::function<void(IMFSample *)> &onSample) {
    if (frame.data.empty()) return 0;
    UINT32 srcW = static_cast<UINT32>(frame.width > 0 ? frame.width : 1440);
    UINT32 srcH = static_cast<UINT32>(frame.height > 0 ? frame.height : 1080);
    if (!ensurePipeline(frame.codec, srcW, srcH)) return 0;

    auto inSample = allocSample(static_cast<DWORD>(frame.data.size()));
    if (!inSample) return 0;
    ComPtr<IMFMediaBuffer> buf;
    inSample->GetBufferByIndex(0, &buf);
    BYTE *dst = nullptr;
    if (FAILED(buf->Lock(&dst, nullptr, nullptr))) return 0;
    std::memcpy(dst, frame.data.data(), frame.data.size());
    buf->Unlock();
    buf->SetCurrentLength(static_cast<DWORD>(frame.data.size()));
    inSample->SetSampleTime(hnsTimestamp);
    inSample->SetSampleDuration(hnsDuration);

    if (FAILED(decoderMft_->ProcessInput(0, inSample.Get(), 0))) return 0;

    int emitted = 0;
    drainTransform(decoderMft_.Get(), decoderProvidesSamples_, decoderOutSize_, [&](IMFSample *rawDecoded) {
        rawDecoded->SetSampleTime(hnsTimestamp);
        rawDecoded->SetSampleDuration(hnsDuration);
        if (SUCCEEDED(videoProcMft_->ProcessInput(0, rawDecoded, 0))) {
            drainTransform(videoProcMft_.Get(), videoProcProvidesSamples_, videoProcOutSize_, [&](IMFSample *nv12Sample) {
                nv12Sample->SetSampleTime(hnsTimestamp);
                nv12Sample->SetSampleDuration(hnsDuration);
                if (onSample) onSample(nv12Sample);
                ++emitted;
            });
        }
    });
    return emitted;
}

} // namespace bb

#endif // _WIN32
