#include "../include/bb_core.hpp"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#define BB_CHECK(cond, msg)                                                           \
    do {                                                                              \
        if (!(cond)) {                                                                \
            std::fprintf(stderr, "FAIL [%s:%d]: %s\n", __FILE__, __LINE__, (msg));    \
            std::exit(1);                                                             \
        }                                                                             \
    } while (0)

namespace {

std::vector<uint8_t> makeBB55IsochRecord(
    uint8_t fmt, uint8_t fdf, bool sph, uint8_t dbc, uint8_t dbs, const std::vector<uint8_t> &cipPay) {
    std::vector<uint8_t> dataField = {
        0x00U,
        dbs,
        static_cast<uint8_t>(sph ? 0x04U : 0x00U),
        dbc,
        static_cast<uint8_t>(0x80U | (fmt & 0x3FU)),
        fdf,
        0x00U,
        0x00U,
    };
    dataField.insert(dataField.end(), cipPay.begin(), cipPay.end());
    uint16_t dataLen = static_cast<uint16_t>(dataField.size());

    std::vector<uint8_t> pkt = {
        static_cast<uint8_t>(dataLen >> 8),
        static_cast<uint8_t>(dataLen & 0xFFU),
        0x40U | 63U,
        0xA0U,
    };
    bb::CRC32::appendWireCRC(pkt, 0, 4);
    size_t dfOff = pkt.size();
    pkt.insert(pkt.end(), dataField.begin(), dataField.end());
    bb::CRC32::appendWireCRC(pkt, dfOff, dataField.size());

    std::vector<uint8_t> rec = {
        0xBBU, 0x55U,
        static_cast<uint8_t>(pkt.size() & 0xFFU),
        static_cast<uint8_t>((pkt.size() >> 8) & 0xFFU),
    };
    rec.insert(rec.end(), pkt.begin(), pkt.end());
    if (pkt.size() % 2 != 0) rec.push_back(0x00U);
    return rec;
}

void testSpscRingAndNV12() {
    bb::BBSpscRing ring(1U << 20);
    std::vector<uint8_t> chunk(30000), out(30000);
    for (size_t i = 0; i < chunk.size(); ++i) chunk[i] = static_cast<uint8_t>(i & 0xFFU);
    for (int iter = 0; iter < 40; ++iter) {
        BB_CHECK(ring.write(chunk.data(), chunk.size()) == chunk.size(), "ring write");
        BB_CHECK(ring.read(out.data(), out.size()) == out.size(), "ring read");
        BB_CHECK(out == chunk, "ring wrap data integrity");
    }
    BB_CHECK(ring.droppedBytes() == 0, "zero dropped bytes");

    std::vector<uint8_t> nv12;
    bb::fillStandbyNV12(nv12, 1920, 1080, 3);
    BB_CHECK(nv12.size() == 1920U * 1080U * 3U / 2U, "1920x1080 NV12 standby byte layout");
    std::printf("[PASS] 1/5 BBSpscRing 1.2 MB wrap-around & 1920x1080 NV12 standby frame layout\n");
}

void testParserAndCRC() {
    bb::FrameParser parser;
    std::string banner = "BB boot\r\n";
    std::vector<uint8_t> wire(banner.begin(), banner.end());
    std::vector<uint8_t> f1 = {0xBB, 0x55, 0x05, 0x00, 1, 2, 3, 4, 5, 0x00};
    std::vector<uint8_t> r1 = {0xBB, 0xAA, 0x04, 0x00, 0x02, 0x09, 0xAA, 0x55};
    wire.insert(wire.end(), f1.begin(), f1.end());
    wire.insert(wire.end(), r1.begin(), r1.end());

    std::vector<bb::WireFrame> parsed;
    for (size_t i = 0; i < wire.size(); i += 3) {
        size_t n = std::min<size_t>(3, wire.size() - i);
        auto sub = parser.feed(wire.data() + i, n);
        parsed.insert(parsed.end(), sub.begin(), sub.end());
    }
    BB_CHECK(parsed.size() == 2, "parsed 2 frames across 3B chunks");
    BB_CHECK(parsed[0].isIsoch && parsed[0].payload == std::vector<uint8_t>({1, 2, 3, 4, 5}), "odd 0xBB55");
    BB_CHECK(!parsed[1].isIsoch && parsed[1].opcode == 0x02 && parsed[1].seq == 0x09, "0xBBAA reply");

    auto rq = bb::pkt1394::readQuadlet(0xFFC1, 0xFFC0, 1, 0xFFFFF0000904ULL);
    BB_CHECK(rq.size() == 16 && bb::CRC32::compute(rq.data(), rq.size()) == bb::CRC32::kValidResidue, "ReadQuadlet CRC");
    std::printf("[PASS] 2/5 FrameParser chunk-split resync & IEEE 1394a packet CRC-32 builders\n");
}

class MockWinTransport final : public bb::BBTransport {
public:
    uint32_t oPCR0 = 0x803F027AU;
    std::vector<uint8_t> rx;
    uint8_t asyncSeq = 1, fcpSeq = 1;
    std::vector<uint8_t> asyncResp, fcpResp;

    std::string name() const override { return "MockWinUSBTransport"; }

    void pushReply(uint8_t op, uint8_t seq, const std::vector<uint8_t> &body) {
        uint16_t blen = static_cast<uint16_t>(2 + body.size());
        rx.push_back(0xBBU);
        rx.push_back(0xAAU);
        rx.push_back(static_cast<uint8_t>(blen & 0xFFU));
        rx.push_back(static_cast<uint8_t>(blen >> 8));
        rx.push_back(op);
        rx.push_back(seq);
        rx.insert(rx.end(), body.begin(), body.end());
    }

    void write(const uint8_t *data, size_t len) override {
        BB_CHECK(len >= 4 && data[0] == 0xA5U, "0xA5 host command");
        uint8_t op = data[1], seq = data[2];
        if (op == 0x01U) {
            std::vector<uint8_t> st(54, 0);
            st[0] = 0xBBU; st[1] = 0x02U; st[2] = 0xE0U;
            st[3] = 0xC1U; st[4] = 0xFFU; st[5] = 1U;
            pushReply(op, seq, st);
        } else if (op == 0x02U) {
            pushReply(op, seq, {0x02U, 0xE0U});
        } else if (op == 0x03U) {
            const uint8_t *w = data + 6;
            size_t wlen = len - 6;
            uint8_t tcode = (w[3] >> 4) & 0x0FU;
            if (tcode == 0x04U) {
                ++asyncSeq;
                asyncResp.assign(20, 0);
                asyncResp[12] = static_cast<uint8_t>((oPCR0 >> 24) & 0xFFU);
                asyncResp[13] = static_cast<uint8_t>((oPCR0 >> 16) & 0xFFU);
                asyncResp[14] = static_cast<uint8_t>((oPCR0 >> 8) & 0xFFU);
                asyncResp[15] = static_cast<uint8_t>(oPCR0 & 0xFFU);
            } else if (tcode == 0x09U) {
                uint32_t old = oPCR0;
                oPCR0 = bb::DeviceStatus::be32(&w[24]);
                ++asyncSeq;
                asyncResp.assign(24, 0);
                asyncResp[20] = static_cast<uint8_t>((old >> 24) & 0xFFU);
                asyncResp[21] = static_cast<uint8_t>((old >> 16) & 0xFFU);
                asyncResp[22] = static_cast<uint8_t>((old >> 8) & 0xFFU);
                asyncResp[23] = static_cast<uint8_t>(old & 0xFFU);
            } else if (tcode == 0x01U && wlen >= 28) {
                ++fcpSeq;
                fcpResp = {0x09U, w[21], w[22], w[23]};
            }
            pushReply(op, seq, {0x00U});
        } else if (op == 0x04U) {
            std::vector<uint8_t> out = {asyncSeq, static_cast<uint8_t>(asyncResp.size())};
            out.insert(out.end(), asyncResp.begin(), asyncResp.end());
            out.push_back(fcpSeq);
            out.push_back(static_cast<uint8_t>(fcpResp.size()));
            out.insert(out.end(), fcpResp.begin(), fcpResp.end());
            pushReply(op, seq, out);
        }
    }

    size_t readAvailable(uint8_t *dst, size_t maxLen) override {
        size_t n = std::min(maxLen, rx.size());
        if (n > 0) {
            std::memcpy(dst, rx.data(), n);
            rx.erase(rx.begin(), rx.begin() + static_cast<std::ptrdiff_t>(n));
        }
        return n;
    }
    void resetRx() override { rx.clear(); }
    void close() override {}
};

void testSessionCMPAndAVC() {
    MockWinTransport mock;
    bb::BBSession session(mock);
    auto st = session.getStatus();
    BB_CHECK(st.localNodeID == 0xFFC1U && st.isRoot && st.peerActive, "getStatus");
    session.startCMPStream(63);
    BB_CHECK(((mock.oPCR0 >> 24) & 0x3FU) == 1U && ((mock.oPCR0 >> 16) & 0x3FU) == 63U, "CMP oPCR0 start");
    auto fcp = session.sendAVCVTR(bb::AVCVTRCommand::Play);
    BB_CHECK(fcp == std::vector<uint8_t>({0x09U, 0x20U, 0xC3U, 0x75U}), "AV/C Play response");
    session.stopCMPStream();
    BB_CHECK(((mock.oPCR0 >> 24) & 0x3FU) == 0U, "CMP oPCR0 stop");
    std::printf("[PASS] 3/5 BBSession CMP oPCR0 LockCompareSwap & AV/C VTR Play round-trip\n");
}

void testDV25Assembly() {
    std::vector<std::vector<uint8_t>> blocks;
    blocks.reserve(1500);
    for (int seq = 0; seq < 10; ++seq) {
        std::vector<uint8_t> hdr(80, 0);
        hdr[0] = 0x00U; hdr[1] = static_cast<uint8_t>((seq << 4) | 0x07); hdr[2] = 0; hdr[3] = 0;
        blocks.push_back(hdr);
        for (int b = 0; b < 2; ++b) {
            std::vector<uint8_t> sc(80, 0);
            sc[0] = (1U << 5); sc[1] = static_cast<uint8_t>((seq << 4) | 0x07); sc[2] = static_cast<uint8_t>(b);
            blocks.push_back(sc);
        }
        for (int b = 0; b < 3; ++b) {
            std::vector<uint8_t> vx(80, 0);
            vx[0] = (2U << 5); vx[1] = static_cast<uint8_t>((seq << 4) | 0x07); vx[2] = static_cast<uint8_t>(b);
            blocks.push_back(vx);
        }
        for (int i = 0; i < 144; ++i) {
            std::vector<uint8_t> blk(80, 0);
            if (i % 16 == 0) {
                blk[0] = (3U << 5); blk[1] = static_cast<uint8_t>((seq << 4) | 0x07); blk[2] = static_cast<uint8_t>(i / 16);
            } else {
                int vIdx = i - (i / 16) - 1;
                blk[0] = (4U << 5); blk[1] = static_cast<uint8_t>((seq << 4) | 0x07); blk[2] = static_cast<uint8_t>(vIdx);
                blk[4] = 0x5AU;
            }
            blocks.push_back(blk);
        }
    }

    std::vector<uint8_t> usbWire;
    for (int p = 0; p < 250; ++p) {
        std::vector<uint8_t> six;
        for (int k = 0; k < 6; ++k) {
            const auto &b = blocks[static_cast<size_t>(p * 6 + k)];
            six.insert(six.end(), b.begin(), b.end());
        }
        auto rec = makeBB55IsochRecord(0x00U, 0x00U, false, static_cast<uint8_t>((p * 6) & 0xFF), 0x78U, six);
        usbWire.insert(usbWire.end(), rec.begin(), rec.end());
    }

    bb::FrameParser parser;
    bb::IEC61883Demuxer demux;
    std::vector<bb::DemuxedFrame> frames;
    for (const auto &wf : parser.feed(usbWire.data(), usbWire.size())) {
        if (wf.isIsoch) {
            auto sub = demux.feed1394IsochPacket(wf.payload.data(), wf.payload.size());
            frames.insert(frames.end(), sub.begin(), sub.end());
        }
    }
    BB_CHECK(frames.size() == 1 && frames[0].codec == bb::DemuxedFrame::Codec::DV25, "assembled 1 DV25 frame");
    BB_CHECK(frames[0].data.size() == 120000 && frames[0].width == 720 && frames[0].height == 480, "120 KB NTSC DV25");
    BB_CHECK(frames[0].data[7 * 80 + 4] == 0x5AU, "DIF video block slot alignment");
    std::printf("[PASS] 4/5 IEC 61883-2 DV25 (250 x 1394 CIP pkts -> 120,000 B DIF frame for MFVideoFormat_DVSD)\n");
}

std::vector<uint8_t> makeTSPacket(uint16_t pid, bool pusi, uint8_t cc, const std::vector<uint8_t> &payload) {
    std::vector<uint8_t> ts(188, 0xFFU);
    ts[0] = 0x47U;
    ts[1] = static_cast<uint8_t>((pusi ? 0x40U : 0x00U) | ((pid >> 8) & 0x1FU));
    ts[2] = static_cast<uint8_t>(pid & 0xFFU);
    if (payload.size() < 184) {
        size_t afTotal = 184 - payload.size();
        ts[3] = static_cast<uint8_t>(0x30U | (cc & 0x0FU));
        ts[4] = static_cast<uint8_t>(afTotal - 1);
        if (afTotal >= 2) ts[5] = 0x00U;
        std::memcpy(&ts[4 + afTotal], payload.data(), payload.size());
    } else {
        ts[3] = static_cast<uint8_t>(0x10U | (cc & 0x0FU));
        std::memcpy(&ts[4], payload.data(), 184);
    }
    return ts;
}

void testHDV1080iSPHToMPEG2ES() {
    // Build PAT (PID 0x0000 -> PMT PID 0x0100), PMT (PID 0x0100 -> Video PID 0x0810, stream_type 0x02),
    // and two 1440x1080 MPEG-2 Video PES frames wrapped in 192-byte SPH IEC 61883-4 CIP packets.
    std::vector<uint8_t> pat = {
        0x00,                   // pointer_field
        0x00, 0xB0, 0x0D,       // table_id=0x00, section_length=13
        0x00, 0x01, 0xC1, 0x00, 0x00,
        0x00, 0x01, 0xE1, 0x00, // program 1 -> PMT PID 0x0100
        0x00, 0x00, 0x00, 0x00  // CRC placeholder
    };
    std::vector<uint8_t> pmt = {
        0x00,                   // pointer_field
        0x02, 0xB0, 0x12,       // table_id=0x02, section_length=18
        0x00, 0x01, 0xC1, 0x00, 0x00,
        0xE8, 0x10, 0xF0, 0x00, // PCR PID 0x0810, prog_info_len=0
        0x02, 0xE8, 0x10, 0xF0, 0x00, // stream_type=0x02 (MPEG-2 Video), PID=0x0810
        0x00, 0x00, 0x00, 0x00
    };

    // MPEG-2 Sequence Header for 1440x1080 (0x5A0 x 0x438) @ 29.97 fps (code 4) + Picture Start + Slice
    std::vector<uint8_t> pesFrame1 = {
        0x00, 0x00, 0x01, 0xE0, 0x00, 0x00, 0x80, 0x80, 0x05,
        0x21, 0x00, 0x01, 0x00, 0x01, // PTS = 0
        0x00, 0x00, 0x01, 0xB3, 0x5A, 0x04, 0x38, 0x24, 0xFF, 0xFF, 0xE0, 0x18,
        0x00, 0x00, 0x01, 0x00, 0x00, 0x0F, 0xFF, 0xF8,
        0x00, 0x00, 0x01, 0x01, 0xAA, 0xBB, 0xCC, 0xDD
    };
    std::vector<uint8_t> pesFrame2 = {
        0x00, 0x00, 0x01, 0xE0, 0x00, 0x00, 0x80, 0x80, 0x05,
        0x21, 0x00, 0x03, 0x17, 0x77, // PTS = 3003
        0x00, 0x00, 0x01, 0x00, 0x00, 0x17, 0xFF, 0xF8,
        0x00, 0x00, 0x01, 0x01, 0x11, 0x22, 0x33, 0x44
    };

    std::vector<std::vector<uint8_t>> tsPkts = {
        makeTSPacket(0x0000, true, 0, pat),
        makeTSPacket(0x0100, true, 0, pmt),
        makeTSPacket(0x0810, true, 0, pesFrame1),
        makeTSPacket(0x0810, true, 1, pesFrame2),
    };

    std::vector<uint8_t> usbWire;
    uint8_t dbc = 0;
    for (const auto &ts : tsPkts) {
        std::vector<uint8_t> sph = {0x00, 0x11, 0x22, 0x33};
        sph.insert(sph.end(), ts.begin(), ts.end());
        auto rec = makeBB55IsochRecord(0x20U, 0x00U, true, dbc, 0x06U, sph);
        usbWire.insert(usbWire.end(), rec.begin(), rec.end());
        dbc = static_cast<uint8_t>(dbc + 8);
    }

    bb::FrameParser parser;
    bb::IEC61883Demuxer demux;
    std::vector<bb::DemuxedFrame> frames;
    for (const auto &wf : parser.feed(usbWire.data(), usbWire.size())) {
        if (wf.isIsoch) {
            auto sub = demux.feed1394IsochPacket(wf.payload.data(), wf.payload.size());
            frames.insert(frames.end(), sub.begin(), sub.end());
        }
    }
    auto tail = demux.flushPendingMPEG2();
    frames.insert(frames.end(), tail.begin(), tail.end());

    BB_CHECK(demux.crcRejectedPackets == 0 && frames.size() == 2, "demuxed 2 MPEG-2 Video access units");
    BB_CHECK(frames[0].width == 1440 && frames[0].height == 1080, "parsed 1440x1080 sequence header");
    // Second frame lacked an inline 0xB3 sequence header and must have had the cached sequence header prepended!
    BB_CHECK(frames[1].data.size() >= 12 &&
             frames[1].data[0] == 0x00 && frames[1].data[1] == 0x00 &&
             frames[1].data[2] == 0x01 && frames[1].data[3] == 0xB3,
             "cached sequence header prepended to frame 2 for MFVideoFormat_MPG2");
    std::printf("[PASS] 5/5 IEC 61883-4 HDV 1080i (192B SPH -> PAT/PMT/PES -> 1440x1080 MFVideoFormat_MPG2 AUs)\n");
}

} // namespace

int main() {
    testSpscRingAndNV12();
    testParserAndCRC();
    testSessionCMPAndAVC();
    testDV25Assembly();
    testHDV1080iSPHToMPEG2ES();
    std::printf("ALL 5/5 WINDOWS WINUSB + MEDIA FOUNDATION CORE TESTS PASSED.\n");
    return 0;
}
