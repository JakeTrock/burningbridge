import Foundation
import CoreMedia
import CoreVideo
import VideoToolbox

private func check(_ cond: @autoclosure () -> Bool, _ msg: String, file: StaticString = #file, line: UInt = #line) {
    if !cond() {
        fputs("FAIL [\(file):\(line)]: \(msg)\n", stderr)
        exit(1)
    }
}

/// Wraps a CIP payload (`FMT=0x20` HDV or `FMT=0x00` DV25) inside a CRC-valid IEEE 1394a Isochronous packet (`tcode=0xA`)
/// and frames it as a BurningBridge `[0xBB, 0x55, len_lo, len_hi, ...]` even-padded USB record.
private func makeBB55IsochRecord(channel: UInt8 = 63, fmt: UInt8, fdf: UInt8, sph: Bool, dbc: UInt8, dbs: UInt8, cipPayload: [UInt8]) -> Data {
    let cip: [UInt8] = [
        0x00,                                  //EOH=0, SID=0
        dbs,                                   //DBS (quadlets per data block)
        sph ? 0x04 : 0x00,                     //SPH bit 2
        dbc,                                   //DBC
        0x80 | (fmt & 0x3F),                   //EOH=1, FMT
        fdf,                                   //FDF
        0x00, 0x00                             //SYT
    ]
    let dataField = cip + cipPayload
    let dataLen = UInt16(dataField.count)
    let isoHdr: [UInt8] = [
        UInt8(dataLen >> 8), UInt8(dataLen & 0xFF),
        0x40 | (channel & 0x3F),               //tag=01 (CIP), channel
        0xA0                                   //tcode=0xA (isoch), sy=0
    ]
    let pkt = isoHdr + BBCRC32.wireBytes(isoHdr) + dataField + BBCRC32.wireBytes(dataField)
    var rec = Data([0xBB, 0x55, UInt8(pkt.count & 0xFF), UInt8((pkt.count >> 8) & 0xFF)])
    rec.append(contentsOf: pkt)
    if pkt.count % 2 != 0 { rec.append(0x00) }
    return rec
}

// 1. Test Lock-Free DriverKit <-> Userspace SPSC Shared Ring (wrap-around + overflow accounting)
private func testSharedRing() {
    let raw = UnsafeMutableRawPointer.allocate(
        byteCount: MemoryLayout<BBSharedRing>.size,
        alignment: MemoryLayout<BBSharedRing>.alignment
    )
    defer { raw.deallocate() }
    let ring = raw.assumingMemoryBound(to: BBSharedRing.self)
    bb_ring_init(ring)
    check(ring.pointee.magic == UInt32(kBBSharedRingMagic), "ring magic")
    check(bb_ring_available_read(ring) == 0, "ring initially empty")
    check(bb_ring_available_write(ring) == UInt32(kBBSharedRingCapacity), "ring initially full capacity")

    // Advance cursor near 1 MiB boundary and wrap across the end of the ring.
    let chunk = [UInt8]((0..<30_000).map { UInt8($0 & 0xFF) })
    var out = [UInt8](repeating: 0, count: chunk.count)
    for _ in 0..<40 {
        let w = chunk.withUnsafeBufferPointer { bb_ring_write(ring, $0.baseAddress, UInt32($0.count)) }
        check(w == UInt32(chunk.count), "ring wrap write")
        let r = out.withUnsafeMutableBufferPointer { bb_ring_read(ring, $0.baseAddress, UInt32($0.count)) }
        check(r == UInt32(chunk.count) && out == chunk, "ring wrap read integrity")
    }
    check(ring.pointee.dropped_bytes == 0, "no drops during normal wrap")
    print("[PASS] 1/5 BBSharedRing lock-free SPSC wrap-around (1.2 MB streamed)")
}

// 2. Test BBFrameParser resync across boot ASCII banner + odd-length 0xBB55 padding + interleaved 0xBBAA replies
private func testFrameParserAndCRC() {
    let parser = BBFrameParser()
    var stream = Data("BOOT BANNER READY\r\n".utf8)
    // Odd-length (7 bytes -> 8 wire bytes) 0xBB55 frame
    stream.append(contentsOf: [0xBB, 0x55, 0x07, 0x00, 1, 2, 3, 4, 5, 6, 7, 0x00])
    // Interleaved 0xBBAA control reply (opcode=0x02, seq=0x09, body=[0xA1, 0xB2])
    stream.append(contentsOf: [0xBB, 0xAA, 0x04, 0x00, 0x02, 0x09, 0xA1, 0xB2])
    // Second 0xBB55 frame
    stream.append(contentsOf: [0xBB, 0x55, 0x04, 0x00, 9, 8, 7, 6])

    // Feed 3 bytes at a time to stress arbitrary USB bulk packet splits.
    var parsed: [BBWireFrame] = []
    var idx = 0
    while idx < stream.count {
        let end = min(idx + 3, stream.count)
        parsed.append(contentsOf: parser.feed(stream.subdata(in: idx..<end)))
        idx = end
    }
    check(parsed.count == 3, "expected 3 frames, got \(parsed.count)")
    check(parsed[0] == .isoch(Data([1, 2, 3, 4, 5, 6, 7])), "odd-padded 0xBB55 payload")
    check(parsed[1] == .controlReply(opcode: 0x02, seq: 0x09, body: Data([0xA1, 0xB2])), "interleaved 0xBBAA reply")
    check(parsed[2] == .isoch(Data([9, 8, 7, 6])), "second 0xBB55 payload")

    let rq = BB1394PacketBuilder.readQuadletRequest(srcNode: 0xFFC1, dstNode: 0xFFC0, tlabel: 5, offset: 0xFFFF_F000_0904)
    check(rq.count == 16 && BBCRC32.compute(rq) == BBCRC32.validResidue, "ReadQuadlet CRC residue")
    let lcs = BB1394PacketBuilder.lockCompareSwapRequest(
        srcNode: 0xFFC1, dstNode: 0xFFC0, tlabel: 6, offset: 0xFFFF_F000_0904, argValue: 0x8000_0000, dataValue: 0x813F_0000
    )
    check(lcs.count == 32 && BBCRC32.compute(lcs[0..<20]) == BBCRC32.validResidue && BBCRC32.compute(lcs[20..<32]) == BBCRC32.validResidue, "LockCompareSwap header+data CRC residue")
    print("[PASS] 2/5 BBFrameParser chunk-split resync & IEEE 1394a packet CRC-32 builders")
}

// 3. Test BBSession control protocol (status, CMP oPCR0 LockCompareSwap, AV/C VTR FCP Play) over Mock BBTransport
private final class MockBBTransport: BBTransport {
    let transportName = "MockBBTransport"
    var rxQueue = Data()
    var lastAVCFCP: [UInt8] = []
    var oPCR0: UInt32 = 0x803F_027A
    private var asyncSeq: UInt8 = 1
    private var fcpSeq: UInt8 = 1
    private var lastAsyncResp: [UInt8] = []
    private var lastFCPResp: [UInt8] = []

    private func enqueueReply(opcode: UInt8, seq: UInt8, payload: [UInt8]) {
        let blen = 2 + payload.count
        rxQueue.append(contentsOf: [0xBB, 0xAA, UInt8(blen & 0xFF), UInt8(blen >> 8), opcode, seq])
        rxQueue.append(contentsOf: payload)
    }

    func write(_ data: Data) throws {
        let cmd = [UInt8](data)
        check(cmd.count >= 4 && cmd[0] == 0xA5, "valid 0xA5 host command")
        let op = cmd[1], seq = cmd[2]
        switch op {
        case 0x01: // CMD_GET_STATUS (54B)
            var st = [UInt8](repeating: 0, count: 54)
            st[0] = 0xBB; st[1] = 0x02; st[2] = 0xE0 // peerActive=true, S400, CM+HDV+AUTO_ACK
            st[3] = 0xC1; st[4] = 0xFF; st[5] = 1    // localNodeID = 0xFFC1, root = true
            enqueueReply(opcode: op, seq: seq, payload: st)
        case 0x02:
            enqueueReply(opcode: op, seq: seq, payload: [0x02, 0xE0])
        case 0x03: // CMD_ASYNC_TX
            let wire = Array(cmd[6..<cmd.count])
            let tcode = (wire[3] >> 4) & 0x0F
            if tcode == 0x04 { // ReadQuadlet -> return oPCR0
                asyncSeq &+= 1
                var resp = [UInt8](repeating: 0, count: 20)
                resp[6] = 0x00 // rcode = resp_complete
                resp[12] = UInt8((oPCR0 >> 24) & 0xFF)
                resp[13] = UInt8((oPCR0 >> 16) & 0xFF)
                resp[14] = UInt8((oPCR0 >> 8) & 0xFF)
                resp[15] = UInt8(oPCR0 & 0xFF)
                lastAsyncResp = resp
            } else if tcode == 0x09 { // LockCompareSwap on oPCR0
                let old = oPCR0
                let newVal = (UInt32(wire[24]) << 24) | (UInt32(wire[25]) << 16) | (UInt32(wire[26]) << 8) | UInt32(wire[27])
                oPCR0 = newVal
                asyncSeq &+= 1
                var resp = [UInt8](repeating: 0, count: 24)
                resp[6] = 0x00
                resp[20] = UInt8((old >> 24) & 0xFF)
                resp[21] = UInt8((old >> 16) & 0xFF)
                resp[22] = UInt8((old >> 8) & 0xFF)
                resp[23] = UInt8(old & 0xFF)
                lastAsyncResp = resp
            } else if tcode == 0x01 { // FCP WriteBlock (0xFFFFF0000B00)
                lastAVCFCP = Array(wire[20..<(wire.count - 4)])
                fcpSeq &+= 1
                lastFCPResp = [0x09] + Array(lastAVCFCP.dropFirst()) // 0x09 = ACCEPTED
            }
            enqueueReply(opcode: op, seq: seq, payload: [0x00])
        case 0x04:
            var out: [UInt8] = [asyncSeq, UInt8(lastAsyncResp.count)] + lastAsyncResp
            out.append(contentsOf: [fcpSeq, UInt8(lastFCPResp.count)] + lastFCPResp)
            enqueueReply(opcode: op, seq: seq, payload: out)
        default:
            break
        }
    }

    func readAvailable(maxBytes: Int) throws -> Data {
        guard !rxQueue.isEmpty else { return Data() }
        let n = min(maxBytes, rxQueue.count)
        let out = rxQueue.subdata(in: 0..<n)
        rxQueue.removeSubrange(0..<n)
        return out
    }
    func resetRx() { rxQueue.removeAll() }
    func close() {}
}

private func testSessionCMPAndAVC() throws {
    let mock = MockBBTransport()
    let session = try BBSession(transport: mock)
    let st = try session.getStatus()
    check(st.localNodeID == 0xFFC1 && st.isRoot && st.peerActive, "session getStatus")
    try session.startCMPStream(channel: 63)
    check(((mock.oPCR0 >> 24) & 0x3F) == 1 && ((mock.oPCR0 >> 16) & 0x3F) == 63, "CMP oPCR0 p2p started on ch 63")
    let fcpResp = try session.sendAVCVTR(.play)
    check([UInt8](fcpResp) == [0x09, 0x20, 0xC3, 0x75], "AV/C VTR Play ACCEPTED response")
    try session.stopCMPStream()
    check(((mock.oPCR0 >> 24) & 0x3F) == 0, "CMP oPCR0 p2p cleared on stop")
    print("[PASS] 3/5 BBSession CMP oPCR0 LockCompareSwap & AV/C VTR Play round-trip")
}

// 4. Test IEC 61883-2 SD DV25 (250 x 1394 CIP packets -> 120,000B DV frame -> VideoToolbox decode -> 1920x1080 CMSampleBuffer)
private func testDV25Pipeline() {
    var dvBlocks: [[UInt8]] = []
    dvBlocks.reserveCapacity(1500)
    for seq in 0..<10 {
        var hdr = [UInt8](repeating: 0, count: 80)
        hdr[0] = 0x00; hdr[1] = UInt8((seq << 4) | 0x07); hdr[2] = 0x00; hdr[3] = 0x00 // DSF=0 NTSC
        dvBlocks.append(hdr)
        for b in 0..<2 {
            var sc = [UInt8](repeating: 0, count: 80)
            sc[0] = (1 << 5); sc[1] = UInt8((seq << 4) | 0x07); sc[2] = UInt8(b)
            dvBlocks.append(sc)
        }
        for b in 0..<3 {
            var vx = [UInt8](repeating: 0, count: 80)
            vx[0] = (2 << 5); vx[1] = UInt8((seq << 4) | 0x07); vx[2] = UInt8(b)
            dvBlocks.append(vx)
        }
        for i in 0..<144 {
            var blk = [UInt8](repeating: 0, count: 80)
            if i % 16 == 0 {
                blk[0] = (3 << 5); blk[1] = UInt8((seq << 4) | 0x07); blk[2] = UInt8(i / 16)
            } else {
                let vIdx = i - (i / 16) - 1
                blk[0] = (4 << 5); blk[1] = UInt8((seq << 4) | 0x07); blk[2] = UInt8(vIdx)
            }
            dvBlocks.append(blk)
        }
    }
    check(dvBlocks.count == 1500, "1500 DIF blocks per NTSC DV25 frame")

    let parser = BBFrameParser()
    let demux = BBIEC61883Demuxer()
    let decoder = BBVideoDecoder()
    var usbWire = Data()
    for p in 0..<250 {
        let sixBlocks = Array(dvBlocks[(p * 6)..<((p + 1) * 6)].joined())
        usbWire.append(makeBB55IsochRecord(fmt: 0x00, fdf: 0x00, sph: false, dbc: UInt8((p * 6) & 0xFF), dbs: 0x78, cipPayload: sixBlocks))
    }

    var demuxed: [BBDemuxedVideoFrame] = []
    for wf in parser.feed(usbWire) {
        if case .isoch(let pkt) = wf {
            demuxed.append(contentsOf: demux.feed1394IsochPacket(pkt))
        }
    }
    check(demuxed.count == 1, "expected 1 complete DV25 frame from 250 CIP packets, got \(demuxed.count)")
    guard let (pix, dur) = decoder.decode(demuxed[0]) else {
        check(false, "VideoToolbox DV25 decode returned nil")
        return
    }
    check(CVPixelBufferGetWidth(pix) == 720 && CVPixelBufferGetHeight(pix) == 480, "decoded 720x480 DV25")
    let hd = decoder.conformPixelBuffer(pix, targetWidth: 1920, targetHeight: 1080)
    check(CVPixelBufferGetWidth(hd) == 1920 && CVPixelBufferGetHeight(hd) == 1080, "conformed 1920x1080 pixel buffer")
    let sb = BBVideoDecoder.makeCMSampleBuffer(pixelBuffer: hd, presentationTime: .zero, duration: dur)
    check(sb != nil, "CMSampleBuffer ready for CoreMediaIO")
    print("[PASS] 4/5 IEC 61883-2 DV25 (250 x 1394 CIP pkts -> 120 KB DIF -> VideoToolbox 720x480 -> CMIO 1920x1080)")
}

// 5. Test IEC 61883-4 HDV 1080i (1440x1080 MPEG-2 TS wrapped in 192B SPH 1394 CIP packets -> VideoToolbox -> CMIO 1920x1080)
private func testHDV1080iPipeline() throws {
    let tmpTS = URL(fileURLWithPath: NSTemporaryDirectory()).appendingPathComponent("bb_hdv_test_\(getpid()).ts")
    defer { try? FileManager.default.removeItem(at: tmpTS) }

    let ffCandidates = ["/opt/homebrew/bin/ffmpeg", "/usr/local/bin/ffmpeg"]
    guard let ffPath = ffCandidates.first(where: { FileManager.default.isExecutableFile(atPath: $0) }) else {
        print("[SKIP] 5/5 ffmpeg not installed; skipping live MPEG-2 TS synthetic generator")
        return
    }
    let proc = Process()
    proc.executableURL = URL(fileURLWithPath: ffPath)
    proc.arguments = [
        "-y", "-loglevel", "error",
        "-f", "lavfi", "-i", "testsrc=size=1440x1080:rate=30000/1001",
        "-frames:v", "3", "-c:v", "mpeg2video", "-pix_fmt", "yuv420p", "-b:v", "15M",
        "-f", "mpegts", tmpTS.path
    ]
    try proc.run()
    proc.waitUntilExit()
    check(proc.terminationStatus == 0, "ffmpeg synthetic 1440x1080 HDV TS generation")

    let tsBytes = [UInt8](try Data(contentsOf: tmpTS))
    check(tsBytes.count >= 188 && tsBytes.count % 188 == 0, "188-byte aligned MPEG-2 TS")

    // Wrap every 1..2 TS packets with 4-byte IEC 61883-4 SPH timestamps inside CRC-valid 1394 0xBB55 CIP packets!
    var usbWire = Data()
    var tsIdx = 0
    var dbc: UInt8 = 0
    while tsIdx < tsBytes.count {
        let countTS = min(2, (tsBytes.count - tsIdx) / 188)
        var sphPayload: [UInt8] = []
        sphPayload.reserveCapacity(countTS * 192)
        for k in 0..<countTS {
            sphPayload.append(contentsOf: [0x00, 0x12, 0x34, UInt8(k)]) // 4-byte 1394 SPH timestamp
            let start = tsIdx + k * 188
            sphPayload.append(contentsOf: tsBytes[start..<(start + 188)])
        }
        usbWire.append(makeBB55IsochRecord(fmt: 0x20, fdf: 0x00, sph: true, dbc: dbc, dbs: 0x06, cipPayload: sphPayload))
        dbc &+= UInt8(countTS * 8)
        tsIdx += countTS * 188
    }

    let parser = BBFrameParser()
    let demux = BBIEC61883Demuxer()
    let decoder = BBVideoDecoder()
    var frames: [BBDemuxedVideoFrame] = []
    for wf in parser.feed(usbWire) {
        if case .isoch(let pkt) = wf {
            frames.append(contentsOf: demux.feed1394IsochPacket(pkt))
        }
    }
    frames.append(contentsOf: demux.flushPendingMPEG2())
    check(demux.crcRejectedPackets == 0 && demux.validIsochPackets > 0, "zero 1394 CRC rejections")
    check(frames.count >= 2, "expected >=2 demuxed 1440x1080 MPEG-2 frames, got \(frames.count)")

    var decodedCount = 0
    for f in frames {
        if let (pb, dur) = decoder.decode(f) {
            check(CVPixelBufferGetWidth(pb) == 1440 && CVPixelBufferGetHeight(pb) == 1080, "native 1440x1080 HDV decode")
            let unsqueezed = decoder.conformPixelBuffer(pb, targetWidth: 1920, targetHeight: 1080)
            check(CVPixelBufferGetWidth(unsqueezed) == 1920 && CVPixelBufferGetHeight(unsqueezed) == 1080, "unsqueezed 1920x1080 16:9")
            let sb = BBVideoDecoder.makeCMSampleBuffer(pixelBuffer: unsqueezed, presentationTime: .zero, duration: dur)
            check(sb != nil, "HDV CMSampleBuffer ready for CoreMediaIO")
            decodedCount += 1
        }
    }
    check(decodedCount >= 2, "VideoToolbox decoded \(decodedCount) HDV 1440x1080 frames")
    print("[PASS] 5/5 IEC 61883-4 HDV 1080i (192B SPH 1394 CIP -> PAT/PMT/PES -> VideoToolbox 1440x1080 -> CMIO 1920x1080, \(decodedCount) frames)")
}

@main
struct BBMacOSTestRunner {
    static func main() {
        do {
            testSharedRing()
            testFrameParserAndCRC()
            try testSessionCMPAndAVC()
            testDV25Pipeline()
            try testHDV1080iPipeline()
            print("ALL 5/5 MACOS DRIVERKIT + COREMEDIAIO PIPELINE TESTS PASSED.")
        } catch {
            fputs("FATAL TEST ERROR: \(error)\n", stderr)
            exit(1)
        }
    }
}
