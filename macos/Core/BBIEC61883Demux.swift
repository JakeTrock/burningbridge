import Foundation

public enum BBDemuxedVideoFrame: Equatable {
    case mpeg2Video(data: Data, width: Int32, height: Int32, frameDurationNum: Int64, frameDurationDen: Int32, pts90k: Int64?)
    case dv25(data: Data, isPAL: Bool)
}

/// Demultiplexes raw IEEE 1394a Isochronous packets (`tcode == 0xA`) carrying IEC 61883-1 CIP headers into:
/// - **IEC 61883-4 HDV (`FMT == 0x20`)**: 188B/192B MPEG-2 TS -> PAT/PMT -> Video PES -> MPEG-2 Video Access Units
/// - **IEC 61883-2 SD DV25 (`FMT == 0x00`)**: 80B DIF blocks -> complete 120,000B NTSC / 144,000B PAL DV frames
public final class BBIEC61883Demuxer {
    public private(set) var validIsochPackets: UInt64 = 0
    public private(set) var crcRejectedPackets: UInt64 = 0

    // --- IEC 61883-4 HDV (MPEG-2 TS -> ES) state ---
    private var pmtPID: UInt16?
    private var videoPID: UInt16 = 0x0810 // Standard Sony/Canon/JVC HDV video PID before PAT/PMT arrives
    private var pesBuffer = [UInt8]()
    private var currentPTS90k: Int64?
    private var esWork = [UInt8]()
    private var cachedSeqAndExt = [UInt8]()
    private var seqWidth: Int32 = 1440
    private var seqHeight: Int32 = 1080
    private var frameDurNum: Int64 = 1001
    private var frameDurDen: Int32 = 30000

    // --- IEC 61883-2 SD DV25 (80B DIF reassembly) state ---
    private var dvIsPAL = false
    private var dvBuffer = [UInt8](repeating: 0, count: 144_000)
    private var dvBlocksPlaced = 0
    private var dvHasFrameInProgress = false

    public init() {}

    public func reset() {
        pmtPID = nil
        videoPID = 0x0810
        pesBuffer.removeAll(keepingCapacity: true)
        currentPTS90k = nil
        esWork.removeAll(keepingCapacity: true)
        cachedSeqAndExt.removeAll(keepingCapacity: true)
        dvBlocksPlaced = 0
        dvHasFrameInProgress = false
    }

    public func feed1394IsochPacket(_ pktData: Data) -> [BBDemuxedVideoFrame] {
        let pkt = [UInt8](pktData)
        guard pkt.count >= 20 else { return [] }
        let dataLen = (Int(pkt[0]) << 8) | Int(pkt[1])
        let tcode = (pkt[3] >> 4) & 0x0F
        guard tcode == 0x0A, dataLen > 8, pkt.count >= 8 + dataLen + 4 else { return [] }

        guard BBCRC32.compute(pkt[0..<8]) == BBCRC32.validResidue,
              BBCRC32.compute(pkt[8..<(8 + dataLen + 4)]) == BBCRC32.validResidue else {
            crcRejectedPackets &+= 1
            return []
        }
        validIsochPackets &+= 1

        // IEC 61883-1 8-byte CIP header at pkt[8..<16]
        let sph = (pkt[10] >> 2) & 0x01
        let fmt = pkt[12] & 0x3F
        let fdf = pkt[13]
        let cipPayload = pkt[16..<(8 + dataLen)]

        switch fmt {
        case 0x20: // IEC 61883-4 MPEG-2 Transport Stream (HDV 1080i / 720p)
            return feedCIPMPEG2TS(cipPayload, sph: sph != 0)
        case 0x00: // IEC 61883-2 DV25 (480B = 6 x 80B DIF blocks per packet)
            return feedCIPDV25(cipPayload, fdf: fdf)
        default:
            return []
        }
    }

    // MARK: - IEC 61883-4 HDV MPEG-2 TS -> MPEG-2 Video Elementary Stream

    public func feedMPEG2TSBytes(_ tsBytes: ArraySlice<UInt8>) -> [BBDemuxedVideoFrame] {
        var frames: [BBDemuxedVideoFrame] = []
        var pos = tsBytes.startIndex
        while pos + 188 <= tsBytes.endIndex {
            if tsBytes[pos] != 0x47 {
                pos += 1
                continue
            }
            frames.append(contentsOf: processTSPacket(tsBytes[pos..<(pos + 188)]))
            pos += 188
        }
        return frames
    }

    private func feedCIPMPEG2TS(_ payload: ArraySlice<UInt8>, sph: Bool) -> [BBDemuxedVideoFrame] {
        var frames: [BBDemuxedVideoFrame] = []
        if sph && (payload.count % 192 == 0) {
            var off = payload.startIndex
            while off + 192 <= payload.endIndex {
                if payload[off + 4] == 0x47 {
                    frames.append(contentsOf: processTSPacket(payload[(off + 4)..<(off + 192)]))
                }
                off += 192
            }
        } else if payload.count % 188 == 0 {
            var off = payload.startIndex
            while off + 188 <= payload.endIndex {
                if payload[off] == 0x47 {
                    frames.append(contentsOf: processTSPacket(payload[off..<(off + 188)]))
                }
                off += 188
            }
        }
        return frames
    }

    private func processTSPacket(_ ts: ArraySlice<UInt8>) -> [BBDemuxedVideoFrame] {
        let s = ts.startIndex
        if (ts[s + 1] & 0x80) != 0 { return [] } // transport_error_indicator
        let pusi = (ts[s + 1] & 0x40) != 0
        let pid = (UInt16(ts[s + 1] & 0x1F) << 8) | UInt16(ts[s + 2])
        let afc = (ts[s + 3] >> 4) & 0x03
        if (afc & 0x01) == 0 { return [] } // no payload

        var payIdx = s + 4
        if (afc & 0x02) != 0 {
            let afLen = Int(ts[payIdx])
            payIdx += 1 + afLen
            if payIdx >= ts.endIndex { return [] }
        }
        let payload = ts[payIdx..<ts.endIndex]

        if pid == 0x0000 {
            parsePAT(payload, pusi: pusi)
            return []
        }
        if let pmt = pmtPID, pid == pmt {
            parsePMT(payload, pusi: pusi)
            return []
        }
        guard pid == videoPID else { return [] }

        var emitted: [BBDemuxedVideoFrame] = []
        if pusi {
            if !pesBuffer.isEmpty {
                emitted.append(contentsOf: consumeVideoPES(pesBuffer))
                pesBuffer.removeAll(keepingCapacity: true)
            }
        }
        pesBuffer.append(contentsOf: payload)
        if pesBuffer.count > 2_000_000 {
            pesBuffer.removeAll(keepingCapacity: true)
        }
        return emitted
    }

    private func parsePAT(_ pay: ArraySlice<UInt8>, pusi: Bool) {
        var idx = pay.startIndex
        if pusi {
            let ptr = Int(pay[idx])
            idx += 1 + ptr
        }
        guard idx + 12 <= pay.endIndex, pay[idx] == 0x00 else { return }
        let secLen = (Int(pay[idx + 1] & 0x0F) << 8) | Int(pay[idx + 2])
        let end = min(pay.endIndex, idx + 3 + secLen - 4)
        var p = idx + 8
        while p + 4 <= end {
            let progNum = (UInt16(pay[p]) << 8) | UInt16(pay[p + 1])
            let pid = (UInt16(pay[p + 2] & 0x1F) << 8) | UInt16(pay[p + 3])
            if progNum != 0 {
                pmtPID = pid
                return
            }
            p += 4
        }
    }

    private func parsePMT(_ pay: ArraySlice<UInt8>, pusi: Bool) {
        var idx = pay.startIndex
        if pusi {
            let ptr = Int(pay[idx])
            idx += 1 + ptr
        }
        guard idx + 12 <= pay.endIndex, pay[idx] == 0x02 else { return }
        let secLen = (Int(pay[idx + 1] & 0x0F) << 8) | Int(pay[idx + 2])
        let progInfoLen = (Int(pay[idx + 10] & 0x0F) << 8) | Int(pay[idx + 11])
        let end = min(pay.endIndex, idx + 3 + secLen - 4)
        var p = idx + 12 + progInfoLen
        while p + 5 <= end {
            let stype = pay[p]
            let epPID = (UInt16(pay[p + 1] & 0x1F) << 8) | UInt16(pay[p + 2])
            let esInfoLen = (Int(pay[p + 3] & 0x0F) << 8) | Int(pay[p + 4])
            if stype == 0x02 || stype == 0x01 { // ISO/IEC 13818-2 / 11172-2 MPEG Video
                videoPID = epPID
                return
            }
            p += 5 + esInfoLen
        }
    }

    private func consumeVideoPES(_ pes: [UInt8]) -> [BBDemuxedVideoFrame] {
        var esSlice = pes[...]
        var pts: Int64?
        if pes.count >= 9 && pes[0] == 0x00 && pes[1] == 0x00 && pes[2] == 0x01 && (pes[3] & 0xF0) == 0xE0 {
            let flags2 = pes[7]
            let hdrDataLen = Int(pes[8])
            if (flags2 & 0x80) != 0 && pes.count >= 14 {
                let p0 = Int64((pes[9] >> 1) & 0x07) << 30
                let p1 = Int64(pes[10]) << 22
                let p2 = Int64((pes[11] >> 1) & 0x7F) << 15
                let p3 = Int64(pes[12]) << 7
                let p4 = Int64((pes[13] >> 1) & 0x7F)
                pts = p0 | p1 | p2 | p3 | p4
            }
            let esStart = 9 + hdrDataLen
            guard esStart < pes.count else { return [] }
            esSlice = pes[esStart..<pes.count]
        }

        // In HDV / broadcast MPEG-2 TS, each PUSI video PES typically encapsulates one video picture access unit.
        // We also split across multiple pictures if more than one 00 00 01 00 start code lives inside `esWork`.
        var frames: [BBDemuxedVideoFrame] = []
        if !esWork.isEmpty && containsPictureStart(esWork) && startsNewAccessUnit(esSlice) {
            if let f = finalizeMPEG2AccessUnit(esWork, pts90k: currentPTS90k) {
                frames.append(f)
            }
            esWork.removeAll(keepingCapacity: true)
        }
        if pts != nil { currentPTS90k = pts }
        esWork.append(contentsOf: esSlice)
        frames.append(contentsOf: splitExtraPicturesInWorkBuffer())
        return frames
    }

    /// Flushes any buffered complete MPEG-2 picture waiting for the next PES boundary.
    public func flushPendingMPEG2() -> [BBDemuxedVideoFrame] {
        var out: [BBDemuxedVideoFrame] = []
        if !pesBuffer.isEmpty {
            out.append(contentsOf: consumeVideoPES(pesBuffer))
            pesBuffer.removeAll(keepingCapacity: true)
        }
        if !esWork.isEmpty && containsPictureStart(esWork) {
            if let f = finalizeMPEG2AccessUnit(esWork, pts90k: currentPTS90k) {
                out.append(f)
            }
            esWork.removeAll(keepingCapacity: true)
        }
        return out
    }

    private func startsNewAccessUnit(_ slice: ArraySlice<UInt8>) -> Bool {
        var i = slice.startIndex
        let limit = min(slice.endIndex - 3, slice.startIndex + 64)
        while i < limit {
            if slice[i] == 0x00 && slice[i + 1] == 0x00 && slice[i + 2] == 0x01 {
                let code = slice[i + 3]
                return code == 0xB3 || code == 0xB8 || code == 0x00
            }
            i += 1
        }
        return false
    }

    private func containsPictureStart(_ bytes: [UInt8]) -> Bool {
        guard bytes.count >= 4 else { return false }
        for i in 0..<(bytes.count - 3) {
            if bytes[i] == 0x00 && bytes[i + 1] == 0x00 && bytes[i + 2] == 0x01 && bytes[i + 3] == 0x00 {
                return true
            }
        }
        return false
    }

    private func splitExtraPicturesInWorkBuffer() -> [BBDemuxedVideoFrame] {
        guard esWork.count >= 8 else { return [] }
        var picOffsets: [Int] = []
        var seqOffsets: [Int] = []
        var i = 0
        while i + 4 <= esWork.count {
            if esWork[i] == 0x00 && esWork[i + 1] == 0x00 && esWork[i + 2] == 0x01 {
                let code = esWork[i + 3]
                if code == 0x00 { picOffsets.append(i) }
                else if code == 0xB3 { seqOffsets.append(i) }
                i += 3
            } else {
                i += 1
            }
        }
        guard picOffsets.count >= 2 else { return [] }

        // Split right before the second picture (or at a sequence header between pic[0] and pic[1]).
        var splitAt = picOffsets[1]
        for sOff in seqOffsets where sOff > picOffsets[0] && sOff < picOffsets[1] {
            splitAt = sOff
            break
        }
        let firstAU = Array(esWork[0..<splitAt])
        esWork.removeSubrange(0..<splitAt)
        var out: [BBDemuxedVideoFrame] = []
        if let f = finalizeMPEG2AccessUnit(firstAU, pts90k: currentPTS90k) {
            out.append(f)
            currentPTS90k = nil
        }
        return out
    }

    private func finalizeMPEG2AccessUnit(_ au: [UInt8], pts90k: Int64?) -> BBDemuxedVideoFrame? {
        // Scan for Sequence Header (0x000001B3) to update dimensions, frame rate, and cached header bytes.
        var hasSeqHdr = false
        var i = 0
        while i + 12 <= au.count {
            if au[i] == 0x00 && au[i + 1] == 0x00 && au[i + 2] == 0x01 && au[i + 3] == 0xB3 {
                hasSeqHdr = true
                let w = (Int32(au[i + 4]) << 4) | Int32(au[i + 5] >> 4)
                let h = (Int32(au[i + 5] & 0x0F) << 8) | Int32(au[i + 6])
                if w >= 160 && w <= 1920 && h >= 120 && h <= 1088 {
                    seqWidth = w
                    seqHeight = h
                }
                let frCode = au[i + 7] & 0x0F
                switch frCode {
                case 1: (frameDurNum, frameDurDen) = (1001, 24000)
                case 2: (frameDurNum, frameDurDen) = (1, 24)
                case 3: (frameDurNum, frameDurDen) = (1, 25)
                case 4: (frameDurNum, frameDurDen) = (1001, 30000)
                case 5: (frameDurNum, frameDurDen) = (1, 30)
                case 6: (frameDurNum, frameDurDen) = (1, 50)
                case 7: (frameDurNum, frameDurDen) = (1001, 60000)
                case 8: (frameDurNum, frameDurDen) = (1, 60)
                default: break
                }

                // Cache from 0xB3 up to the first GOP (0xB8) or Picture (0x00) start code.
                var end = i + 12
                while end + 4 <= au.count {
                    if au[end] == 0x00 && au[end + 1] == 0x00 && au[end + 2] == 0x01 {
                        let c = au[end + 3]
                        if c == 0xB8 || c == 0x00 { break }
                    }
                    end += 1
                }
                cachedSeqAndExt = Array(au[i..<end])
                break
            }
            i += 1
        }

        if !hasSeqHdr && cachedSeqAndExt.isEmpty {
            return nil
        }
        let finalBytes = hasSeqHdr ? au : (cachedSeqAndExt + au)
        return .mpeg2Video(
            data: Data(finalBytes),
            width: seqWidth,
            height: seqHeight,
            frameDurationNum: frameDurNum,
            frameDurationDen: frameDurDen,
            pts90k: pts90k
        )
    }

    // MARK: - IEC 61883-2 SD DV25 (80B DIF Blocks -> 120 KB NTSC / 144 KB PAL)

    private func feedCIPDV25(_ payload: ArraySlice<UInt8>, fdf: UInt8) -> [BBDemuxedVideoFrame] {
        guard payload.count >= 80 && (payload.count % 80 == 0) else { return [] }
        var emitted: [BBDemuxedVideoFrame] = []

        var off = payload.startIndex
        while off + 80 <= payload.endIndex {
            let id0 = payload[off]
            let id1 = payload[off + 1]
            let id2 = payload[off + 2]
            let sct = (id0 >> 5) & 0x07
            let dseq = Int((id1 >> 4) & 0x0F)
            let dbn = Int(id2)

            // Start of a new DV frame: Header block (SCT == 0) of DIF sequence 0.
            if sct == 0 && dseq == 0 {
                if dvHasFrameInProgress && dvBlocksPlaced >= 120 {
                    let frameLen = dvIsPAL ? 144_000 : 120_000
                    emitted.append(.dv25(data: Data(dvBuffer[0..<frameLen]), isPAL: dvIsPAL))
                }
                dvIsPAL = ((payload[off + 3] & 0x80) != 0) || ((fdf & 0x80) != 0)
                let frameLen = dvIsPAL ? 144_000 : 120_000
                for idx in 0..<frameLen { dvBuffer[idx] = 0 }
                dvBlocksPlaced = 0
                dvHasFrameInProgress = true
            }

            let maxSeq = dvIsPAL ? 12 : 10
            if dvHasFrameInProgress, dseq < maxSeq, let blockInSeq = Self.difBlockOffsetInSequence(sct: sct, dbn: dbn) {
                let dstOff = (dseq * 150 + blockInSeq) * 80
                for k in 0..<80 {
                    dvBuffer[dstOff + k] = payload[off + k]
                }
                dvBlocksPlaced += 1

                // Final block of final DIF sequence completes the frame immediately without waiting for next frame!
                if dseq == (maxSeq - 1) && blockInSeq == 149 && dvBlocksPlaced >= (maxSeq * 150) {
                    let frameLen = dvIsPAL ? 144_000 : 120_000
                    emitted.append(.dv25(data: Data(dvBuffer[0..<frameLen]), isPAL: dvIsPAL))
                    dvHasFrameInProgress = false
                    dvBlocksPlaced = 0
                }
            }
            off += 80
        }
        return emitted
    }

    private static func difBlockOffsetInSequence(sct: UInt8, dbn: Int) -> Int? {
        switch sct {
        case 0: return dbn == 0 ? 0 : nil                       // Header: block 0
        case 1: return (0..<2).contains(dbn) ? (1 + dbn) : nil  // Subcode: blocks 1..2
        case 2: return (0..<3).contains(dbn) ? (3 + dbn) : nil  // VAUX: blocks 3..5
        case 3: return (0..<9).contains(dbn) ? (6 + dbn * 16) : nil // Audio: 6, 22, 38, ..., 134
        case 4:                                                 // Video: 135 blocks interleaved around Audio
            guard (0..<135).contains(dbn) else { return nil }
            let group = dbn / 15
            let inGroup = dbn % 15
            return 7 + group * 16 + inGroup
        default:
            return nil
        }
    }
}
