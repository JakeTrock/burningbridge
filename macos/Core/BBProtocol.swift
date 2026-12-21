import Foundation

public enum BBError: LocalizedError {
    case noDeviceFound
    case ioFailure(String)
    case timeout(String)
    case protocolError(String)

    public var errorDescription: String? {
        switch self {
        case .noDeviceFound: return "No BurningBridge USB device found (DriverKit or /dev/cu.usbmodem*)."
        case .ioFailure(let msg): return "BurningBridge I/O error: \(msg)"
        case .timeout(let msg): return "BurningBridge timeout: \(msg)"
        case .protocolError(let msg): return "BurningBridge protocol error: \(msg)"
        }
    }
}

public enum BBCRC32 {
    public static let validResidue: UInt32 = 0xC704_DD7B

    private static let table: [UInt32] = (0..<256).map { b in
        var c = UInt32(b) << 24
        for _ in 0..<8 {
            c = (c & 0x8000_0000) != 0 ? ((c << 1) ^ 0x04C1_1DB7) : (c << 1)
        }
        return c
    }

    public static func compute<S: Sequence>(_ bytes: S) -> UInt32 where S.Element == UInt8 {
        var crc: UInt32 = 0xFFFF_FFFF
        for b in bytes {
            let idx = Int(((crc >> 24) ^ UInt32(b)) & 0xFF)
            crc = (crc << 8) ^ table[idx]
        }
        return crc
    }

    public static func wireBytes<S: Sequence>(_ bytes: S) -> [UInt8] where S.Element == UInt8 {
        let inv = ~compute(bytes)
        return [
            UInt8((inv >> 24) & 0xFF),
            UInt8((inv >> 16) & 0xFF),
            UInt8((inv >> 8) & 0xFF),
            UInt8(inv & 0xFF),
        ]
    }
}

public enum BBWireFrame: Equatable {
    case isoch(Data)
    case controlReply(opcode: UInt8, seq: UInt8, body: Data)
}

/// Streaming parser for BurningBridge binary USB frames:
/// - `[0xBB, 0x55, len_lo, len_hi, payload...]` (even-padded wire length)
/// - `[0xBB, 0xAA, len_lo, len_hi, opcode, seq, body...]` (exact wire length)
public final class BBFrameParser {
    private var buf = Data()

    public init() {}

    public func reset() {
        buf.removeAll(keepingCapacity: true)
    }

    public func feed(_ chunk: Data) -> [BBWireFrame] {
        guard !chunk.isEmpty else { return [] }
        buf.append(chunk)
        var out: [BBWireFrame] = []

        while buf.count >= 4 {
            let s = buf.startIndex
            let b0 = buf[s]
            let b1 = buf[s + 1]
            if b0 != 0xBB || (b1 != 0x55 && b1 != 0xAA) {
                if let nextPos = findNextSync(fromOffset: 1) {
                    buf.removeSubrange(s..<(s + nextPos))
                    continue
                } else {
                    let keepLast = buf[buf.endIndex - 1] == 0xBB
                    buf.removeAll(keepingCapacity: true)
                    if keepLast { buf.append(0xBB) }
                    break
                }
            }

            let plen = Int(buf[s + 2]) | (Int(buf[s + 3]) << 8)
            if plen > 2048 {
                buf.removeSubrange(s..<(s + 2))
                continue
            }
            let wireLen = (b1 == 0x55) ? ((plen + 1) & ~1) : plen
            if buf.count < 4 + wireLen {
                break
            }

            let payloadStart = s + 4
            let payload = Data(buf[payloadStart..<(payloadStart + plen)])
            buf.removeSubrange(s..<(s + 4 + wireLen))

            if b1 == 0x55 {
                out.append(.isoch(payload))
            } else if payload.count >= 2 {
                let ps = payload.startIndex
                let op = payload[ps]
                let seq = payload[ps + 1]
                let body = Data(payload[(ps + 2)..<payload.endIndex])
                out.append(.controlReply(opcode: op, seq: seq, body: body))
            }
        }
        return out
    }

    private func findNextSync(fromOffset: Int) -> Int? {
        guard buf.count >= fromOffset + 2 else { return nil }
        let base = buf.startIndex
        for off in fromOffset..<(buf.count - 1) {
            if buf[base + off] == 0xBB {
                let k = buf[base + off + 1]
                if k == 0x55 || k == 0xAA { return off }
            }
        }
        return nil
    }
}

public struct BBDeviceStatus: Sendable {
    public let magic: UInt8
    public let status: UInt8
    public let ctrl: UInt8
    public let localNodeID: UInt16
    public let isRoot: Bool
    public let cmEnabled: Bool
    public let hdvFilterEnabled: Bool
    public let autoAckEnabled: Bool
    public let peerActive: Bool
    public let lastSpeed: String
    public let fifoCount: UInt16
    public let cmSent: UInt16
    public let cycleTime: UInt32
    public let hwBytes: UInt32
    public let hwPackets: UInt32
    public let hwCrcOk: UInt32
    public let irmBandwidth: UInt32
    public let asyncServed: UInt32
    public let streamedBytes: UInt32

    public static func parse(_ b: Data) throws -> BBDeviceStatus {
        guard b.count >= 54 else {
            throw BBError.protocolError("CMD_GET_STATUS payload too short (\(b.count)B)")
        }
        let p = [UInt8](b)
        func be32(_ o: Int) -> UInt32 {
            (UInt32(p[o]) << 24) | (UInt32(p[o + 1]) << 16) | (UInt32(p[o + 2]) << 8) | UInt32(p[o + 3])
        }
        let speeds = ["S100", "S200", "S400", "S400"]
        return BBDeviceStatus(
            magic: p[0],
            status: p[1],
            ctrl: p[2],
            localNodeID: (UInt16(p[4]) << 8) | UInt16(p[3]),
            isRoot: p[5] != 0,
            cmEnabled: (p[2] & 0x80) != 0,
            hdvFilterEnabled: (p[2] & 0x40) != 0,
            autoAckEnabled: (p[2] & 0x20) != 0,
            peerActive: (p[1] & 0x04) == 0,
            lastSpeed: speeds[Int(p[1] & 0x03)],
            fifoCount: UInt16(p[6]) | (UInt16(p[7]) << 8),
            cmSent: UInt16(p[8]) | (UInt16(p[9]) << 8),
            cycleTime: be32(10),
            hwBytes: be32(14),
            hwPackets: be32(18),
            hwCrcOk: be32(22),
            irmBandwidth: be32(26),
            asyncServed: be32(38),
            streamedBytes: be32(42)
        )
    }
}

public struct BBPeerInfo: Sendable {
    public let nodeID: UInt16
    public let guid: UInt64
    public let oPCR0: UInt32
}

public enum BBAVCVTRCommand: String, CaseIterable, Sendable {
    case play        = "Play"
    case pause       = "Pause"
    case stop        = "Stop"
    case rewind      = "Rewind"
    case fastForward = "Fast Forward"

    /// IEC 61883 / TA 2001012 AV/C Tape Recorder/Player Subunit (0x20) FCP command frame.
    public var fcpFrame: [UInt8] {
        switch self {
        case .play:        return [0x00, 0x20, 0xC3, 0x75] // CONTROL, VTR0, PLAY, FORWARD
        case .pause:       return [0x00, 0x20, 0xC3, 0x7D] // CONTROL, VTR0, PLAY, FORWARD PAUSE
        case .stop:        return [0x00, 0x20, 0xC4, 0x60] // CONTROL, VTR0, WIND, STOP
        case .rewind:      return [0x00, 0x20, 0xC4, 0x65] // CONTROL, VTR0, WIND, REWIND
        case .fastForward: return [0x00, 0x20, 0xC4, 0x75] // CONTROL, VTR0, WIND, FAST FORWARD
        }
    }
}

public enum BB1394PacketBuilder {
    public static func readQuadletRequest(srcNode: UInt16, dstNode: UInt16, tlabel: UInt8, offset: UInt64) -> [UInt8] {
        let offHi = UInt16((offset >> 32) & 0xFFFF)
        let offLo = UInt32(offset & 0xFFFF_FFFF)
        let hdr: [UInt8] = [
            UInt8(dstNode >> 8), UInt8(dstNode & 0xFF),
            ((tlabel & 0x3F) << 2) | 0x01,
            0x40, // tcode = 0x4 (Read Quadlet Request)
            UInt8(srcNode >> 8), UInt8(srcNode & 0xFF),
            UInt8(offHi >> 8), UInt8(offHi & 0xFF),
            UInt8((offLo >> 24) & 0xFF), UInt8((offLo >> 16) & 0xFF),
            UInt8((offLo >> 8) & 0xFF), UInt8(offLo & 0xFF),
        ]
        return hdr + BBCRC32.wireBytes(hdr)
    }

    public static func lockCompareSwapRequest(
        srcNode: UInt16,
        dstNode: UInt16,
        tlabel: UInt8,
        offset: UInt64,
        argValue: UInt32,
        dataValue: UInt32
    ) -> [UInt8] {
        let offHi = UInt16((offset >> 32) & 0xFFFF)
        let offLo = UInt32(offset & 0xFFFF_FFFF)
        let hdr: [UInt8] = [
            UInt8(dstNode >> 8), UInt8(dstNode & 0xFF),
            ((tlabel & 0x3F) << 2) | 0x01,
            0x90, // tcode = 0x9 (Lock Request)
            UInt8(srcNode >> 8), UInt8(srcNode & 0xFF),
            UInt8(offHi >> 8), UInt8(offHi & 0xFF),
            UInt8((offLo >> 24) & 0xFF), UInt8((offLo >> 16) & 0xFF),
            UInt8((offLo >> 8) & 0xFF), UInt8(offLo & 0xFF),
            0x00, 0x08, // data_length = 8
            0x00, 0x02, // extended_tcode = COMPARE_SWAP
        ]
        let pay: [UInt8] = [
            UInt8((argValue >> 24) & 0xFF), UInt8((argValue >> 16) & 0xFF),
            UInt8((argValue >> 8) & 0xFF), UInt8(argValue & 0xFF),
            UInt8((dataValue >> 24) & 0xFF), UInt8((dataValue >> 16) & 0xFF),
            UInt8((dataValue >> 8) & 0xFF), UInt8(dataValue & 0xFF),
        ]
        return hdr + BBCRC32.wireBytes(hdr) + pay + BBCRC32.wireBytes(pay)
    }

    public static func fcpWriteBlockRequest(srcNode: UInt16, dstNode: UInt16, tlabel: UInt8, fcpCommand: [UInt8]) -> [UInt8] {
        var padded = fcpCommand
        if padded.count % 4 != 0 {
            padded.append(contentsOf: repeatElement(0, count: 4 - (padded.count % 4)))
        }
        let offset: UInt64 = 0xFFFF_F000_0B00
        let offHi = UInt16((offset >> 32) & 0xFFFF)
        let offLo = UInt32(offset & 0xFFFF_FFFF)
        let dlen = UInt16(padded.count)
        let hdr: [UInt8] = [
            UInt8(dstNode >> 8), UInt8(dstNode & 0xFF),
            ((tlabel & 0x3F) << 2) | 0x01,
            0x10, // tcode = 0x1 (Write Data Block Request)
            UInt8(srcNode >> 8), UInt8(srcNode & 0xFF),
            UInt8(offHi >> 8), UInt8(offHi & 0xFF),
            UInt8((offLo >> 24) & 0xFF), UInt8((offLo >> 16) & 0xFF),
            UInt8((offLo >> 8) & 0xFF), UInt8(offLo & 0xFF),
            UInt8(dlen >> 8), UInt8(dlen & 0xFF),
            0x00, 0x00,
        ]
        return hdr + BBCRC32.wireBytes(hdr) + padded + BBCRC32.wireBytes(padded)
    }
}

/// Thread-safe BurningBridge host session multiplexing high-rate 0xBB55 isoch packets and 0xBBAA control replies.
public final class BBSession {
    public let transport: BBTransport
    public var onIsochPacket: ((Data) -> Void)?

    private let ioLock = NSLock()
    private let parser = BBFrameParser()
    private var seq: UInt8 = 1
    private var tlabel: UInt8 = 1
    private var pendingReplies: [(opcode: UInt8, seq: UInt8, body: Data)] = []

    public init(transport: BBTransport) throws {
        self.transport = transport
        try enterBinaryMode()
    }

    public func close() {
        ioLock.lock()
        defer { ioLock.unlock() }
        transport.close()
    }

    private func nextSeq() -> UInt8 {
        let s = seq
        seq = (seq &+ 1) == 0 ? 1 : (seq &+ 1)
        return s
    }

    private func nextTLabel() -> UInt8 {
        let tl = tlabel
        tlabel = (tlabel &+ 1) & 0x3F
        return tl
    }

    private func enterBinaryMode() throws {
        ioLock.lock()
        defer { ioLock.unlock() }
        transport.resetRx()
        parser.reset()
        let s = nextSeq()
        try transport.write(Data([0xA5, 0x02, s, 0x01, 0x02]))
        let deadline = Date().addingTimeInterval(0.25)
        while Date() < deadline {
            let chunk = try transport.readAvailable(maxBytes: 16384)
            if chunk.isEmpty {
                usleep(2000)
                continue
            }
            for f in parser.feed(chunk) {
                if case .controlReply(let op, let rseq, _) = f, op == 0x02, rseq == s {
                    pendingReplies.removeAll()
                    return
                }
            }
        }
        pendingReplies.removeAll()
    }

    /// Call periodically from a high-priority pump thread while streaming isochronous video.
    @discardableResult
    public func pumpIncoming(maxBytes: Int = 65536) throws -> Int {
        var isochBatch: [Data] = []
        var bytesRead = 0

        ioLock.lock()
        let chunk = try transport.readAvailable(maxBytes: maxBytes)
        bytesRead = chunk.count
        if !chunk.isEmpty {
            for frame in parser.feed(chunk) {
                switch frame {
                case .isoch(let pkt):
                    isochBatch.append(pkt)
                case .controlReply(let op, let rseq, let body):
                    if pendingReplies.count > 32 { pendingReplies.removeFirst() }
                    pendingReplies.append((op, rseq, body))
                }
            }
        }
        let cb = onIsochPacket
        ioLock.unlock()

        if let cb {
            for pkt in isochBatch { cb(pkt) }
        }
        return bytesRead
    }

    @discardableResult
    public func command(_ opcode: UInt8, args: [UInt8] = [], timeout: TimeInterval = 0.5) throws -> Data {
        var isochOutside: [Data] = []
        var cbOutside: ((Data) -> Void)?

        ioLock.lock()
        let s = nextSeq()
        var pkt: [UInt8] = [0xA5, opcode, s]
        if opcode == 0xB1 {
            pkt.append(UInt8(args.count & 0xFF))
            pkt.append(UInt8((args.count >> 8) & 0xFF))
        } else {
            pkt.append(UInt8(min(args.count, 255)))
        }
        pkt.append(contentsOf: args)
        try transport.write(Data(pkt))

        let deadline = Date().addingTimeInterval(timeout)
        var matched: Data?
        while Date() < deadline {
            if let idx = pendingReplies.firstIndex(where: { $0.opcode == opcode && $0.seq == s }) {
                matched = pendingReplies.remove(at: idx).body
                break
            }
            let chunk = try transport.readAvailable(maxBytes: 16384)
            if chunk.isEmpty {
                ioLock.unlock()
                usleep(1500)
                ioLock.lock()
                continue
            }
            for frame in parser.feed(chunk) {
                switch frame {
                case .isoch(let p):
                    isochOutside.append(p)
                case .controlReply(let op, let rseq, let body):
                    if op == opcode && rseq == s && matched == nil {
                        matched = body
                    } else {
                        if pendingReplies.count > 32 { pendingReplies.removeFirst() }
                        pendingReplies.append((op, rseq, body))
                    }
                }
            }
            if matched != nil { break }
        }
        cbOutside = onIsochPacket
        ioLock.unlock()

        if let cbOutside {
            for p in isochOutside { cbOutside(p) }
        }
        guard let matched else {
            throw BBError.timeout(String(format: "opcode 0x%02X seq=%d", opcode, s))
        }
        return matched
    }

    public func getStatus() throws -> BBDeviceStatus {
        try BBDeviceStatus.parse(command(0x01))
    }

    public func setMode(stream: Bool, nonEmptyFilter: Bool = true, clear: Bool = false, busReset: Bool = false) throws {
        var flags: UInt8 = 0
        if stream { flags |= 0x01 }
        flags |= nonEmptyFilter ? 0x02 : 0x08
        if clear { flags |= 0x04 }
        if busReset { flags |= 0x10 }
        _ = try command(0x02, args: [flags], timeout: 1.0)
    }

    public func peerNodeID(for status: BBDeviceStatus) -> UInt16 {
        (status.localNodeID & 0x3F) != 0 ? 0xFFC0 : 0xFFC1
    }

    private func waitAsyncResponse(previousSeq: UInt8, timeout: TimeInterval = 0.2) throws -> [UInt8] {
        let deadline = Date().addingTimeInterval(timeout)
        while Date() < deadline {
            let r = [UInt8](try command(0x04))
            if r.count >= 2 {
                let aseq = r[0], alen = Int(r[1])
                if aseq != previousSeq && alen >= 16 && r.count >= 2 + alen {
                    return Array(r[2..<(2 + alen)])
                }
            }
            usleep(4000)
        }
        throw BBError.timeout("1394 Async response")
    }

    public func readQuadlet(dstNode: UInt16, offset: UInt64, speed: UInt8 = 0, retries: Int = 3) throws -> UInt32 {
        let srcNode = try getStatus().localNodeID
        var lastErr: Error = BBError.timeout("ReadQuadlet")
        for _ in 0..<retries {
            let pre = [UInt8](try command(0x04)).first ?? 0
            ioLock.lock()
            let tl = nextTLabel()
            ioLock.unlock()
            let wire = BB1394PacketBuilder.readQuadletRequest(srcNode: srcNode, dstNode: dstNode, tlabel: tl, offset: offset)
            _ = try command(0x03, args: [speed, 0x01] + wire)
            do {
                let resp = try waitAsyncResponse(previousSeq: pre)
                let rcode = (resp[6] >> 4) & 0x0F
                guard rcode == 0 else {
                    throw BBError.protocolError("ReadQuadlet rcode=\(rcode)")
                }
                return (UInt32(resp[12]) << 24) | (UInt32(resp[13]) << 16) | (UInt32(resp[14]) << 8) | UInt32(resp[15])
            } catch {
                lastErr = error
                usleep(8000)
            }
        }
        throw lastErr
    }

    @discardableResult
    public func lockCompareSwap(
        dstNode: UInt16,
        offset: UInt64,
        argValue: UInt32,
        dataValue: UInt32,
        speed: UInt8 = 0,
        retries: Int = 3
    ) throws -> UInt32 {
        let srcNode = try getStatus().localNodeID
        var lastErr: Error = BBError.timeout("LockCompareSwap")
        for _ in 0..<retries {
            let pre = [UInt8](try command(0x04)).first ?? 0
            ioLock.lock()
            let tl = nextTLabel()
            ioLock.unlock()
            let wire = BB1394PacketBuilder.lockCompareSwapRequest(
                srcNode: srcNode, dstNode: dstNode, tlabel: tl,
                offset: offset, argValue: argValue, dataValue: dataValue
            )
            _ = try command(0x03, args: [speed, 0x01] + wire)
            do {
                let resp = try waitAsyncResponse(previousSeq: pre)
                let rcode = (resp[6] >> 4) & 0x0F
                guard rcode == 0, resp.count >= 24 else {
                    throw BBError.protocolError("LockCompareSwap rcode=\(rcode)")
                }
                return (UInt32(resp[20]) << 24) | (UInt32(resp[21]) << 16) | (UInt32(resp[22]) << 8) | UInt32(resp[23])
            } catch {
                lastErr = error
                usleep(8000)
            }
        }
        throw lastErr
    }

    public func probePeer() throws -> BBPeerInfo? {
        let st = try getStatus()
        guard st.peerActive else { return nil }
        let peer = peerNodeID(for: st)
        let ghi = try readQuadlet(dstNode: peer, offset: 0xFFFF_F000_040C)
        let glo = try readQuadlet(dstNode: peer, offset: 0xFFFF_F000_0410)
        let opcr0 = try readQuadlet(dstNode: peer, offset: 0xFFFF_F000_0904)
        return BBPeerInfo(nodeID: peer, guid: (UInt64(ghi) << 32) | UInt64(glo), oPCR0: opcr0)
    }

    public func startCMPStream(channel: UInt8 = 63) throws {
        let st = try getStatus()
        if st.peerActive {
            let peer = peerNodeID(for: st)
            if let cur = try? readQuadlet(dstNode: peer, offset: 0xFFFF_F000_0904) {
                let ch = UInt32(channel & 0x3F)
                let mask: UInt32 = (1 << 30) | (0x3F << 24) | (0x3F << 16)
                let nxt = (cur & ~mask) | (1 << 24) | (ch << 16)
                _ = try? lockCompareSwap(dstNode: peer, offset: 0xFFFF_F000_0904, argValue: cur, dataValue: nxt)
            }
        }
        try setMode(stream: true, nonEmptyFilter: true, clear: true)
    }

    public func stopCMPStream() throws {
        try? setMode(stream: false, nonEmptyFilter: true, clear: false)
        let st = try getStatus()
        if st.peerActive {
            let peer = peerNodeID(for: st)
            if let cur = try? readQuadlet(dstNode: peer, offset: 0xFFFF_F000_0904) {
                let nxt = cur & ~((1 << 30) | (0x3F << 24))
                _ = try? lockCompareSwap(dstNode: peer, offset: 0xFFFF_F000_0904, argValue: cur, dataValue: nxt)
            }
        }
    }

    @discardableResult
    public func sendAVCVTR(_ vtrCmd: BBAVCVTRCommand, speed: UInt8 = 0) throws -> Data {
        let st = try getStatus()
        guard st.peerActive else { throw BBError.protocolError("No active 1394 peer on bus") }
        let peer = peerNodeID(for: st)
        let poll0 = [UInt8](try command(0x04))
        let al0 = poll0.count >= 2 ? Int(poll0[1]) : 0
        let preFcpSeq = poll0.count > (2 + al0) ? poll0[2 + al0] : 0

        ioLock.lock()
        let tl = nextTLabel()
        ioLock.unlock()
        let wire = BB1394PacketBuilder.fcpWriteBlockRequest(
            srcNode: st.localNodeID, dstNode: peer, tlabel: tl, fcpCommand: vtrCmd.fcpFrame
        )
        _ = try command(0x03, args: [speed, 0x03] + wire)

        let deadline = Date().addingTimeInterval(0.25)
        while Date() < deadline {
            let r = [UInt8](try command(0x04))
            let al = r.count >= 2 ? Int(r[1]) : 0
            if r.count >= 4 + al {
                let fseq = r[2 + al], flen = Int(r[3 + al])
                if fseq != preFcpSeq && flen > 0 && r.count >= 4 + al + flen {
                    return Data(r[(4 + al)..<(4 + al + flen)])
                }
            }
            usleep(6000)
        }
        throw BBError.timeout("AV/C FCP_RESPONSE")
    }
}
