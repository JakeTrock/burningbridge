// Cycle-accurate CXXRTL end-to-end verification of top_burningbridge:
//   1. FSMC CSR & PHY LREQ RdReg/WrReg
//   2. Hardware 8.000 kHz Cycle Master TX (PriReq + 20-byte S100 Cycle-Start + IEEE 1394 CRC-32)
//   3. Sub-us ImmReq Auto-Ack (0x2D ack_pending / 0x1E ack_complete) + 64B Async RX Mailbox
//   4. 64B Async TX Mailbox (FairReq S400 packet TX)
//   5. 64 KiB SPRAM Packet FIFO + hdv_filter_en (rejects empty CIP & bad CRC, frames valid HDV TS packets)

#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

#include "../build/top_burningbridge_cxxrtl.cc"

static uint32_t crc32_ieee1394(const uint8_t *data, size_t len) {
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t k = 0; k < len; ++k) {
        uint8_t b = data[k];
        for (int i = 7; i >= 0; --i) {
            uint32_t fb = ((crc >> 31) & 1u) ^ ((b >> i) & 1u);
            crc = (crc << 1) ^ (fb ? 0x04C11DB7u : 0u);
        }
    }
    return crc;
}

static void append_crc32(std::vector<uint8_t> &v, size_t start, size_t len) {
    uint32_t wire = ~crc32_ieee1394(v.data() + start, len);
    v.push_back((wire >> 24) & 0xFF);
    v.push_back((wire >> 16) & 0xFF);
    v.push_back((wire >> 8) & 0xFF);
    v.push_back(wire & 0xFF);
}

struct SimHarness {
    cxxrtl_design::p_sim__top dut;
    std::vector<uint32_t> lreq_frames; // captured LREQ bit sequences (MSB first, incl. start bit)
    int lreq_collect_bits = 0;
    uint32_t lreq_acc = 0;

    SimHarness() {
        dut.p_phy__ctl__drv.set<uint8_t>(0);
        dut.p_phy__ctl__en.set<bool>(true);
        dut.p_phy__d__drv.set<uint8_t>(0);
        dut.p_phy__d__en.set<bool>(true);
        dut.p_lps.set<bool>(true);
        dut.p_linkon.set<bool>(true);
        dut.p_cna.set<bool>(false);
        dut.p_fsmc__ne1.set<bool>(true);
        dut.p_fsmc__noe.set<bool>(true);
        dut.p_fsmc__nwe.set<bool>(true);
        dut.p_fsmc__a16.set<bool>(false);
        dut.p_fsmc__drv.set<uint8_t>(0);
        dut.step();
    }

    void tick() {
        dut.p_pmod__sclk.set<bool>(false);
        dut.step();
        dut.p_pmod__sclk.set<bool>(true);
        dut.step();

        // Sample LREQ output after rising edge
        uint8_t lr = dut.p_lreq.get<bool>() ? 1 : 0;
        if (lreq_collect_bits == 0) {
            if (lr == 1) {
                lreq_acc = 1;
                lreq_collect_bits = 1;
            }
        } else {
            lreq_acc = (lreq_acc << 1) | lr;
            lreq_collect_bits++;
            // Determine frame length from type bits [2:0] after start bit:
            //   1_0xx_sss_0 = 8 bits (ImmReq=000, IsoReq=001, PriReq=010, FairReq=011)
            //   1_100_rrrr_0 = 9 bits (RdReg)
            //   1_101_rrrr_dddddddd_0 = 17 bits (WrReg)
            if (lreq_collect_bits >= 4) {
                uint32_t top4 = (lreq_acc >> (lreq_collect_bits - 4)) & 0xFu;
                int target = 8;
                if ((top4 & 0x7u) == 0x4u) target = 9;
                else if ((top4 & 0x7u) == 0x5u) target = 17;
                if (lreq_collect_bits == target) {
                    lreq_frames.push_back((target << 24) | lreq_acc);
                    lreq_collect_bits = 0;
                    lreq_acc = 0;
                }
            }
        }
    }

    void ticks(int n) {
        for (int i = 0; i < n; ++i) tick();
    }

    void fsmc_write_csr(uint8_t val) {
        dut.p_fsmc__a16.set<bool>(false);
        dut.p_fsmc__drv.set<uint8_t>(val);
        dut.p_fsmc__ne1.set<bool>(false);
        dut.p_fsmc__nwe.set<bool>(false);
        ticks(4);
        dut.p_fsmc__nwe.set<bool>(true);
        dut.p_fsmc__ne1.set<bool>(true);
        ticks(5);
    }

    uint8_t fsmc_read_csr(uint8_t idx) {
        fsmc_write_csr(idx);
        ticks(4);
        dut.p_fsmc__a16.set<bool>(false);
        dut.p_fsmc__ne1.set<bool>(false);
        dut.p_fsmc__noe.set<bool>(false);
        ticks(3);
        uint8_t v = dut.p_fsmc__bus__out.get<uint8_t>();
        dut.p_fsmc__noe.set<bool>(true);
        dut.p_fsmc__ne1.set<bool>(true);
        ticks(3);
        return v;
    }

    uint8_t fsmc_read_fifo_byte() {
        dut.p_fsmc__a16.set<bool>(true);
        dut.p_fsmc__ne1.set<bool>(false);
        dut.p_fsmc__noe.set<bool>(false);
        ticks(3);
        uint8_t v = dut.p_fsmc__bus__out.get<uint8_t>();
        dut.p_fsmc__noe.set<bool>(true);
        dut.p_fsmc__ne1.set<bool>(true);
        ticks(4); // Let rd_end_pulse pop & SPRAM prefetch next word when needed
        return v;
    }

    // Stream an S400 packet from PHY -> Link (1 data-on symbol 0x88? Note S400 data-on has D0=0, D[0:3]=0101 -> 0x50!)
    // Per TSB41AB2 SLLS424G Table 19: Receive speed code on first CTL=10b cycle:
    //   S100 = 00xxxxxx (0x00), S200 = 0100xxxx (0x40), S400 = 0101xxxx (0x50), Data-on = 11111111 (0xFF)
    void phy_rx_s400(const std::vector<uint8_t> &pkt, bool grant_for_ack, std::vector<uint8_t> *ack_out = nullptr) {
        dut.p_phy__ctl__en.set<bool>(true);
        dut.p_phy__d__en.set<bool>(true);
        // 1 clock of 0xFF data-on, 1 clock of 0x50 (S400 speed code)
        dut.p_phy__ctl__drv.set<uint8_t>(0b10);
        dut.p_phy__d__drv.set<uint8_t>(0xFF);
        tick();
        dut.p_phy__d__drv.set<uint8_t>(0x50);
        tick();
        for (uint8_t b : pkt) {
            dut.p_phy__d__drv.set<uint8_t>(b);
            tick();
        }
        // End of packet: 1 clock of CTL_IDLE (00b)
        dut.p_phy__ctl__drv.set<uint8_t>(0b00);
        dut.p_phy__d__drv.set<uint8_t>(0x00);
        tick();

        if (grant_for_ack) {
            // Drive CTL_GRANT (11b) for 1 clock, then 1 clock CTL_IDLE (00b), then release bus (High-Z)
            dut.p_phy__ctl__drv.set<uint8_t>(0b11);
            tick();
            dut.p_phy__ctl__drv.set<uint8_t>(0b00);
            tick();
            dut.p_phy__ctl__en.set<bool>(false);
            dut.p_phy__d__en.set<bool>(false);
            for (int c = 0; c < 10; ++c) {
                if (dut.p_link__ctl__oe.get<bool>() && dut.p_link__ctl__out.get<uint8_t>() == 0b10) {
                    if (ack_out) ack_out->push_back(dut.p_link__d__out.get<uint8_t>());
                }
                tick();
            }
            dut.p_phy__ctl__en.set<bool>(true);
            dut.p_phy__d__en.set<bool>(true);
            dut.p_phy__ctl__drv.set<uint8_t>(0b00);
            dut.p_phy__d__drv.set<uint8_t>(0x00);
            ticks(4);
        } else {
            ticks(8);
        }
    }

    // Grant pending TX bus request from Link and capture transmitted bytes (S100 or S400)
    std::vector<uint8_t> phy_grant_and_capture_tx(int spd) {
        dut.p_phy__ctl__en.set<bool>(true);
        dut.p_phy__d__en.set<bool>(true);
        dut.p_phy__ctl__drv.set<uint8_t>(0b11); // CTL_GRANT
        tick();
        dut.p_phy__ctl__drv.set<uint8_t>(0b00); // Turnaround IDLE
        tick();
        dut.p_phy__ctl__en.set<bool>(false);
        dut.p_phy__d__en.set<bool>(false);

        std::vector<uint8_t> raw_syms;
        for (int c = 0; c < 120; ++c) {
            if (dut.p_link__ctl__oe.get<bool>() && dut.p_link__ctl__out.get<uint8_t>() == 0b10) {
                raw_syms.push_back(dut.p_link__d__out.get<uint8_t>());
            } else if (!raw_syms.empty()) {
                break;
            }
            tick();
        }
        ticks(3);
        dut.p_phy__ctl__en.set<bool>(true);
        dut.p_phy__d__en.set<bool>(true);
        dut.p_phy__ctl__drv.set<uint8_t>(0b00);
        dut.p_phy__d__drv.set<uint8_t>(0x00);
        ticks(2);

        std::vector<uint8_t> out;
        if (spd == 0) { // S100: 4 symbols of 2 bits on [7:6] per byte
            assert(raw_syms.size() % 4 == 0);
            for (size_t i = 0; i < raw_syms.size(); i += 4) {
                uint8_t b = ((raw_syms[i + 0] >> 6) << 6) |
                            ((raw_syms[i + 1] >> 6) << 4) |
                            ((raw_syms[i + 2] >> 6) << 2) |
                            ((raw_syms[i + 3] >> 6) << 0);
                out.push_back(b);
            }
        } else { // S400: 1 byte per symbol
            out = raw_syms;
        }
        return out;
    }
};

int main() {
    SimHarness sim;
    sim.ticks(24); // Finish 16-clock POR

    // 1. Verify FSMC CSR Magic, Node ID set (0xFFC1), Auto-Ack Enable, and PHY LREQ RdReg / WrReg
    uint8_t magic = sim.fsmc_read_csr(0x00);
    assert(magic == 0x42);

    sim.fsmc_write_csr(0xE6); // Set local_node_id
    sim.fsmc_write_csr(0x01); // -> 0xFFC1
    assert(sim.fsmc_read_csr(0x0A) == 0xC1);
    assert(sim.fsmc_read_csr(0x0B) == 0xFF);

    sim.fsmc_write_csr(0x33); // Enable auto_ack_en
    assert((sim.fsmc_read_csr(0x3C) & 0x20) != 0);

    sim.lreq_frames.clear();
    sim.fsmc_write_csr(0x14); // 9-bit RdReg reg 4 -> {1, 100, 0100, 0} = 0x188
    sim.ticks(16);
    assert(sim.lreq_frames.size() == 1);
    assert((sim.lreq_frames[0] >> 24) == 9);
    assert((sim.lreq_frames[0] & 0x1FF) == 0x188);

    sim.lreq_frames.clear();
    sim.fsmc_write_csr(0x21); // 17-bit WrReg reg 1, data 0xC0 -> {1, 101, 0001, 11000000, 0} = 0x1A380
    sim.fsmc_write_csr(0xC0);
    sim.ticks(24);
    assert(sim.lreq_frames.size() == 1);
    assert((sim.lreq_frames[0] >> 24) == 17);
    assert((sim.lreq_frames[0] & 0x1FFFF) == 0x1A380);
    printf("[PASS 1/5] FSMC CSRs (magic=0x%02X, node=0xFFC1) & LREQ RdReg/WrReg bit-exact.\n", magic);

    // 2. Verify Hardware 8.000 kHz Cycle Master TX (PriReq + 20-byte S100 Cycle-Start + valid CRC-32)
    sim.lreq_frames.clear();
    sim.fsmc_write_csr(0xE1); // Enable 8 kHz Cycle Master
    // Advance until PriReq LREQ (8 bits: {1, 010, 000, 0} = 0xA0) fires
    int waited = 0;
    while (sim.lreq_frames.empty() && waited < 7000) {
        sim.tick();
        waited++;
    }
    assert(!sim.lreq_frames.empty());
    assert((sim.lreq_frames[0] >> 24) == 8);
    assert((sim.lreq_frames[0] & 0xFF) == 0xA0); // PriReq @ S100!

    auto cm_pkt = sim.phy_grant_and_capture_tx(0);
    assert(cm_pkt.size() == 20);
    const uint8_t exp_cm_prefix[12] = {0xFF, 0xFF, 0x00, 0x8F, 0xFF, 0xC1, 0xFF, 0xFF, 0xF0, 0x00, 0x02, 0x00};
    assert(memcmp(cm_pkt.data(), exp_cm_prefix, 12) == 0);
    uint32_t cm_res = crc32_ieee1394(cm_pkt.data(), 20);
    assert(cm_res == 0xC704DD7Bu);
    sim.fsmc_write_csr(0xE0); // Disable Cycle Master during next deterministic tests
    printf("[PASS 2/5] Hardware 8.000 kHz Cycle Master S100 PriReq (0xA0) + 20B Cycle-Start CRC-32 (residual=0x%08X).\n", cm_res);

    // 3. Verify Sub-us ImmReq Auto-Ack (0x2D ack_pending, 0x1E ack_complete, 0x4B ack_busy_X) + 64B Async RX Mailbox
    sim.lreq_frames.clear();
    std::vector<uint8_t> req_q = {
        0xFF, 0xC1, 0x04, 0x40, // dest=0xFFC1, tl=1, tcode=0x4 (Read Quadlet Req)
        0xFF, 0xC0, 0xFF, 0xFF, // src=0xFFC0, offset_hi=0xFFFF
        0xF0, 0x00, 0x04, 0x00  // offset_lo=0xF0000400 (Config ROM bus_info_block)
    };
    append_crc32(req_q, 0, 12);

    std::vector<uint8_t> ack_bytes;
    sim.phy_rx_s400(req_q, true, &ack_bytes);
    // ImmReq @ S400 = {1, 000, 100, 0} = 0x88
    assert(!sim.lreq_frames.empty());
    assert((sim.lreq_frames[0] & 0xFF) == 0x88);
    assert(ack_bytes.size() == 1 && ack_bytes[0] == 0x2D); // ack_pending!
    assert(sim.dut.p_fpga__irq.get<bool>() == true);
    assert((sim.fsmc_read_csr(0x3C) & 0x08) != 0); // async_rx_rdy == 1
    assert(sim.fsmc_read_csr(0x3D) == 16);
    for (size_t i = 0; i < 16; ++i) {
        uint8_t mb = sim.fsmc_read_csr(0x40 + i);
        assert(mb == req_q[i]);
    }
    // While mailbox still busy, a second unicast packet must receive ack_busy_X (0x4B)!
    ack_bytes.clear();
    sim.phy_rx_s400(req_q, true, &ack_bytes);
    assert(ack_bytes.size() == 1 && ack_bytes[0] == 0x4B);

    // Release mailbox (0xE4), verify real Sony HVR-S270U 32B LOCK COMPARE_SWAP (tcode=0x9) with Header+Data CRC!
    sim.fsmc_write_csr(0xE4);
    assert((sim.fsmc_read_csr(0x3C) & 0x08) == 0);
    std::vector<uint8_t> sony_lock = {
        0xFF, 0xC1, 0x01, 0x90, 0xFF, 0xC0, 0xFF, 0xFF,
        0xF0, 0x00, 0x02, 0x28, 0x00, 0x08, 0x00, 0x02,
        0xC8, 0x50, 0xE3, 0x29, // Header CRC
        0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFE,
        0x3C, 0x3A, 0x3F, 0x33  // Data Block CRC
    };
    // Corrupted Data CRC must reply ack_data_error (0xD2) and NOT latch mailbox!
    auto sony_lock_bad = sony_lock;
    sony_lock_bad[27] ^= 0x01;
    ack_bytes.clear();
    sim.phy_rx_s400(sony_lock_bad, true, &ack_bytes);
    assert(ack_bytes.size() == 1 && ack_bytes[0] == 0xD2);
    assert((sim.fsmc_read_csr(0x3C) & 0x08) == 0);

    // Valid Sony LOCK COMPARE_SWAP must reply ack_pending (0x2D) and latch all 32 bytes!
    ack_bytes.clear();
    sim.phy_rx_s400(sony_lock, true, &ack_bytes);
    assert(ack_bytes.size() == 1 && ack_bytes[0] == 0x2D);
    assert(sim.fsmc_read_csr(0x3D) == 32);
    for (size_t i = 0; i < 32; ++i) {
        assert(sim.fsmc_read_csr(0x40 + i) == sony_lock[i]);
    }

    // Release mailbox (0xE4), then send an Async Read Quadlet Response (tcode=0x6) -> must get ack_complete (0x1E)!
    sim.fsmc_write_csr(0xE4);
    assert((sim.fsmc_read_csr(0x3C) & 0x08) == 0);
    std::vector<uint8_t> resp_q = {
        0xFF, 0xC1, 0x04, 0x60, // dest=0xFFC1, tcode=0x6 (Read Quadlet Resp)
        0xFF, 0xC0, 0x00, 0x00, // rcode=0
        0x00, 0x00, 0x00, 0x00,
        0x31, 0x33, 0x39, 0x34  // "1394"
    };
    append_crc32(resp_q, 0, 16);
    ack_bytes.clear();
    sim.phy_rx_s400(resp_q, true, &ack_bytes);
    assert(ack_bytes.size() == 1 && ack_bytes[0] == 0x1E);
    assert(sim.fsmc_read_csr(0x3D) == 20);
    sim.fsmc_write_csr(0xE4);
    printf("[PASS 3/5] Sub-us ImmReq (0x88) Auto-Ack (0x2D pending, 0x4B busy_X, 0x1E complete) & 64B Async RX Mailbox verified.\n");

    // 4. Verify General Async TX Mailbox (0xE8 clear, 0xE9 push, 0xEC S400 FairReq)
    sim.lreq_frames.clear();
    sim.fsmc_write_csr(0xE8);
    for (uint8_t b : resp_q) {
        sim.fsmc_write_csr(0xE9);
        sim.fsmc_write_csr(b);
    }
    sim.fsmc_write_csr(0xEC); // Kick S400 FairReq ({1, 011, 100, 0} = 0xB8)
    sim.ticks(16);
    assert(!sim.lreq_frames.empty());
    assert((sim.lreq_frames[0] & 0xFF) == 0xB8);
    auto tx_out = sim.phy_grant_and_capture_tx(2);
    assert(tx_out == resp_q);
    printf("[PASS 4/5] 64B Async TX Mailbox S400 FairReq (0xB8) transmitted all %zu bytes bit-exact.\n", tx_out.size());

    // 5. Verify 64 KiB SPRAM HDV Streamer + hdv_filter_en (0xE3)
    sim.fsmc_write_csr(0xE3); // Enable hdv_filter_en + clear FIFO
    sim.ticks(4);

    // 5a. Empty CIP packet (iso_data_len = 8, tcode = 0xA, valid CRC) -> MUST be filtered out!
    std::vector<uint8_t> empty_cip = {0x00, 0x08, 0x3F, 0xA0}; // len=8, ch=63, tcode=0xA
    append_crc32(empty_cip, 0, 4);
    uint8_t cip_hdr[8] = {0x00, 0xBC, 0x00, 0x00, 0x80, 0x80, 0xFF, 0xFF};
    empty_cip.insert(empty_cip.end(), cip_hdr, cip_hdr + 8);
    append_crc32(empty_cip, 8, 8);
    sim.phy_rx_s400(empty_cip, false);
    assert((sim.fsmc_read_csr(0x01) & 0x20) == 0); // rx_empty == 1!

    // 5b. Bad-CRC HDV packet (iso_data_len = 196, corrupted payload byte) -> MUST be rolled back!
    auto make_hdv_pkt = [](uint8_t seq, bool corrupt) {
        std::vector<uint8_t> p = {0x00, 0xC4, 0x3F, 0xA0}; // len=196 (8B CIP + 188B MPEG-2 TS), ch=63, tcode=0xA
        append_crc32(p, 0, 4);
        size_t pay_start = p.size();
        uint8_t cip[8] = {0x00, 0xBC, 0x00, seq, 0xA0, 0x00, 0x00, 0x00};
        p.insert(p.end(), cip, cip + 8);
        p.push_back(0x47); // MPEG-2 TS sync byte!
        p.push_back(0x08);
        p.push_back(0x10); // PID 0x0810 (Sony HDV 1080i video)
        for (int k = 3; k < 188; ++k) p.push_back(uint8_t((seq * 37 + k) & 0xFF));
        append_crc32(p, pay_start, 196);
        if (corrupt) p[pay_start + 42] ^= 0x5A;
        return p;
    };

    sim.phy_rx_s400(make_hdv_pkt(1, true), false);
    assert((sim.fsmc_read_csr(0x01) & 0x20) == 0); // Still empty!

    // 5c. Two valid back-to-back S400 HDV MPEG-2 TS packets -> MUST commit [0xBB, 0x55, len_lo, len_hi, pkt...]!
    auto hdv1 = make_hdv_pkt(2, false);
    auto hdv2 = make_hdv_pkt(3, false);
    sim.phy_rx_s400(hdv1, false);
    sim.phy_rx_s400(hdv2, false);
    sim.ticks(10);
    assert((sim.fsmc_read_csr(0x01) & 0x20) != 0); // Non-empty!

    std::vector<uint8_t> expected_stream;
    for (const auto *hp : {&hdv1, &hdv2}) {
        expected_stream.push_back(0xBB);
        expected_stream.push_back(0x55);
        expected_stream.push_back(uint8_t(hp->size() & 0xFF));
        expected_stream.push_back(uint8_t((hp->size() >> 8) & 0xFF));
        expected_stream.insert(expected_stream.end(), hp->begin(), hp->end());
    }

    std::vector<uint8_t> actual_stream;
    actual_stream.reserve(expected_stream.size());
    for (size_t i = 0; i < expected_stream.size(); ++i) {
        actual_stream.push_back(sim.fsmc_read_fifo_byte());
    }
    assert(actual_stream == expected_stream);
    sim.ticks(6);
    assert((sim.fsmc_read_csr(0x01) & 0x20) == 0); // Cleanly back to empty!
    printf("[PASS 5/5] 64 KiB SPRAM HDV Streamer rejected empty CIP & bad CRC, streamed %zu framed HDV bytes bit-exact.\n",
           actual_stream.size());
    printf("=== ALL 5 CXXRTL SILICON SUBSYSTEM TESTS PASSED ===\n");
    return 0;
}
