import Foundation
import CoreMedia
import CoreVideo
import VideoToolbox

/// Decodes IEC 61883-4 HDV (`kCMVideoCodecType_MPEG2Video`) and IEC 61883-2 DV25 (`kCMVideoCodecType_DVCNTSC`/`PAL`)
/// frames into uncompressed `422YpCbCr8` `CVPixelBuffer`s and wraps them in `CMSampleBuffer`s for `CoreMediaIO`.
public final class BBVideoDecoder {
    private var session: VTDecompressionSession?
    private var transferSession: VTPixelTransferSession?
    private var outputPool: CVPixelBufferPool?
    private var poolWidth: Int32 = 0
    private var poolHeight: Int32 = 0
    private var formatDesc: CMVideoFormatDescription?
    private var activeCodec: CMVideoCodecType = 0
    private var activeWidth: Int32 = 0
    private var activeHeight: Int32 = 0

    public init() {}

    deinit {
        invalidate()
    }

    public func invalidate() {
        if let s = session {
            VTDecompressionSessionInvalidate(s)
            session = nil
        }
        if let ts = transferSession {
            VTPixelTransferSessionInvalidate(ts)
            transferSession = nil
        }
        outputPool = nil
        poolWidth = 0
        poolHeight = 0
        formatDesc = nil
        activeCodec = 0
        activeWidth = 0
        activeHeight = 0
    }

    /// Scales/unsqueezes `pixelBuffer` (e.g. anamorphic 1440x1080 HDV -> 1920x1080 16:9) in hardware when dimensions differ.
    public func conformPixelBuffer(_ pixelBuffer: CVPixelBuffer, targetWidth: Int32, targetHeight: Int32) -> CVPixelBuffer {
        let srcW = Int32(CVPixelBufferGetWidth(pixelBuffer))
        let srcH = Int32(CVPixelBufferGetHeight(pixelBuffer))
        if srcW == targetWidth && srcH == targetHeight {
            return pixelBuffer
        }
        if transferSession == nil {
            var ts: VTPixelTransferSession?
            if VTPixelTransferSessionCreate(allocator: kCFAllocatorDefault, pixelTransferSessionOut: &ts) == noErr {
                transferSession = ts
            }
        }
        if outputPool == nil || poolWidth != targetWidth || poolHeight != targetHeight {
            let pbAttrs: [CFString: Any] = [
                kCVPixelBufferPixelFormatTypeKey: kCVPixelFormatType_422YpCbCr8,
                kCVPixelBufferWidthKey: Int(targetWidth),
                kCVPixelBufferHeightKey: Int(targetHeight),
                kCVPixelBufferIOSurfacePropertiesKey: [:] as [String: Any],
            ]
            var pool: CVPixelBufferPool?
            if CVPixelBufferPoolCreate(kCFAllocatorDefault, nil, pbAttrs as CFDictionary, &pool) == kCVReturnSuccess {
                outputPool = pool
                poolWidth = targetWidth
                poolHeight = targetHeight
            }
        }
        guard let ts = transferSession, let pool = outputPool else { return pixelBuffer }
        var dst: CVPixelBuffer?
        guard CVPixelBufferPoolCreatePixelBuffer(kCFAllocatorDefault, pool, &dst) == kCVReturnSuccess,
              let dst,
              VTPixelTransferSessionTransferImage(ts, from: pixelBuffer, to: dst) == noErr else {
            return pixelBuffer
        }
        return dst
    }

    private func ensureSession(codec: CMVideoCodecType, width: Int32, height: Int32) -> Bool {
        if session != nil && activeCodec == codec && activeWidth == width && activeHeight == height {
            return true
        }
        invalidate()

        var fmt: CMVideoFormatDescription?
        let fst = CMVideoFormatDescriptionCreate(
            allocator: kCFAllocatorDefault,
            codecType: codec,
            width: width,
            height: height,
            extensions: nil,
            formatDescriptionOut: &fmt
        )
        guard fst == noErr, let fmt else { return false }

        let imgAttrs: [CFString: Any] = [
            kCVPixelBufferPixelFormatTypeKey: kCVPixelFormatType_422YpCbCr8,
            kCVPixelBufferWidthKey: Int(width),
            kCVPixelBufferHeightKey: Int(height),
            kCVPixelBufferIOSurfacePropertiesKey: [:] as [String: Any],
        ]
        var vt: VTDecompressionSession?
        let vst = VTDecompressionSessionCreate(
            allocator: kCFAllocatorDefault,
            formatDescription: fmt,
            decoderSpecification: nil,
            imageBufferAttributes: imgAttrs as CFDictionary,
            outputCallback: nil,
            decompressionSessionOut: &vt
        )
        guard vst == noErr, let vt else { return false }

        self.formatDesc = fmt
        self.session = vt
        self.activeCodec = codec
        self.activeWidth = width
        self.activeHeight = height
        return true
    }

    public func decode(_ frame: BBDemuxedVideoFrame) -> (pixelBuffer: CVPixelBuffer, duration: CMTime)? {
        let codec: CMVideoCodecType
        let width: Int32
        let height: Int32
        let payload: Data
        let duration: CMTime

        switch frame {
        case .mpeg2Video(let data, let w, let h, let durNum, let durDen, _):
            codec = kCMVideoCodecType_MPEG2Video
            width = w
            height = h
            payload = data
            duration = CMTime(value: durNum, timescale: durDen)
        case .dv25(let data, let isPAL):
            codec = isPAL ? kCMVideoCodecType_DVCPAL : kCMVideoCodecType_DVCNTSC
            width = 720
            height = isPAL ? 576 : 480
            payload = data
            duration = isPAL ? CMTime(value: 1, timescale: 25) : CMTime(value: 1001, timescale: 30000)
        }

        guard ensureSession(codec: codec, width: width, height: height),
              let session,
              let formatDesc else { return nil }

        var blockBuf: CMBlockBuffer?
        let bst = payload.withUnsafeBytes { rawPtr -> OSStatus in
            guard let base = rawPtr.baseAddress else { return kCMBlockBufferBadPointerParameterErr }
            let st1 = CMBlockBufferCreateWithMemoryBlock(
                allocator: kCFAllocatorDefault,
                memoryBlock: nil,
                blockLength: payload.count,
                blockAllocator: kCFAllocatorDefault,
                customBlockSource: nil,
                offsetToData: 0,
                dataLength: payload.count,
                flags: 0,
                blockBufferOut: &blockBuf
            )
            guard st1 == kCMBlockBufferNoErr, let bb = blockBuf else { return st1 }
            return CMBlockBufferReplaceDataBytes(
                with: base,
                blockBuffer: bb,
                offsetIntoDestination: 0,
                dataLength: payload.count
            )
        }
        guard bst == kCMBlockBufferNoErr, let blockBuf else { return nil }

        var timing = CMSampleTimingInfo(
            duration: duration,
            presentationTimeStamp: CMClockGetTime(CMClockGetHostTimeClock()),
            decodeTimeStamp: .invalid
        )
        var sampleSize = payload.count
        var compressedSB: CMSampleBuffer?
        let sst = CMSampleBufferCreateReady(
            allocator: kCFAllocatorDefault,
            dataBuffer: blockBuf,
            formatDescription: formatDesc,
            sampleCount: 1,
            sampleTimingEntryCount: 1,
            sampleTimingArray: &timing,
            sampleSizeEntryCount: 1,
            sampleSizeArray: &sampleSize,
            sampleBufferOut: &compressedSB
        )
        guard sst == noErr, let compressedSB else { return nil }

        var decodedImage: CVPixelBuffer?
        var infoFlags = VTDecodeInfoFlags()
        let dst = VTDecompressionSessionDecodeFrame(
            session,
            sampleBuffer: compressedSB,
            flags: [],
            infoFlagsOut: &infoFlags
        ) { status, _, imageBuffer, _, _ in
            if status == noErr, let imageBuffer {
                decodedImage = imageBuffer
            }
        }
        guard dst == noErr else { return nil }
        VTDecompressionSessionWaitForAsynchronousFrames(session)
        guard let decodedImage else { return nil }
        return (decodedImage, duration)
    }

    public static func makeCMSampleBuffer(
        pixelBuffer: CVPixelBuffer,
        presentationTime: CMTime,
        duration: CMTime
    ) -> CMSampleBuffer? {
        var videoFormat: CMVideoFormatDescription?
        guard CMVideoFormatDescriptionCreateForImageBuffer(
            allocator: kCFAllocatorDefault,
            imageBuffer: pixelBuffer,
            formatDescriptionOut: &videoFormat
        ) == noErr, let videoFormat else { return nil }

        var timing = CMSampleTimingInfo(
            duration: duration,
            presentationTimeStamp: presentationTime,
            decodeTimeStamp: .invalid
        )
        var sampleBuffer: CMSampleBuffer?
        guard CMSampleBufferCreateReadyWithImageBuffer(
            allocator: kCFAllocatorDefault,
            imageBuffer: pixelBuffer,
            formatDescription: videoFormat,
            sampleTiming: &timing,
            sampleBufferOut: &sampleBuffer
        ) == noErr else { return nil }
        return sampleBuffer
    }

    /// Generates an IOSurface-backed `422YpCbCr8` SMPTE-style standby bar frame when waiting for 1394 isoch video.
    public static func makeStandbyPixelBuffer(width: Int, height: Int, pulsePhase: Int) -> CVPixelBuffer? {
        let attrs: [CFString: Any] = [
            kCVPixelBufferPixelFormatTypeKey: kCVPixelFormatType_422YpCbCr8,
            kCVPixelBufferIOSurfacePropertiesKey: [:] as [String: Any],
        ]
        var pb: CVPixelBuffer?
        guard CVPixelBufferCreate(
            kCFAllocatorDefault, width, height, kCVPixelFormatType_422YpCbCr8, attrs as CFDictionary, &pb
        ) == kCVReturnSuccess, let pb else { return nil }

        CVPixelBufferLockBaseAddress(pb, [])
        defer { CVPixelBufferUnlockBaseAddress(pb, []) }
        guard let base = CVPixelBufferGetBaseAddress(pb)?.assumingMemoryBound(to: UInt8.self) else { return pb }
        let stride = CVPixelBufferGetBytesPerRow(pb)

        // Subtle dark slate background with a moving ember status bar at the bottom (UYVY 4:2:2).
        let barHeight = max(8, height / 36)
        let emberX = (pulsePhase * 16) % max(width, 1)
        let emberW = max(48, width / 10)

        for y in 0..<height {
            let row = base.advanced(by: y * stride)
            let isEmberRow = y >= (height - barHeight * 2) && y < (height - barHeight)
            var x = 0
            while x + 1 < width {
                let off = x * 2
                if isEmberRow && abs(x - emberX) < emberW {
                    // Warm BurningBridge orange in UYVY: Y=148, Cb(U)=64, Cr(V)=212
                    row[off + 0] = 64
                    row[off + 1] = 148
                    row[off + 2] = 212
                    row[off + 3] = 148
                } else {
                    // Neutral dark charcoal in UYVY: Y=28, Cb(U)=128, Cr(V)=128
                    row[off + 0] = 128
                    row[off + 1] = 28
                    row[off + 2] = 128
                    row[off + 3] = 28
                }
                x += 2
            }
        }
        return pb
    }
}
