#!/usr/bin/env python3
"""
BurningBridge Standalone macOS Host Driver, 1080i HDV MPEG-2 TS Recorder & CMP/AV/C Controller.
Talks directly to BurningBridge Rev 1 over USB 2.0 High-Speed (/dev/cu.usbmodemBB_REV1A1) with
NO PCIe FireWire host card or Linux VM required.
"""
from collections import deque
import argparse
import glob
import os
import select
import struct
import sys
import time
import serial


_CRC32_1394_TAB = []
for _b in range(256):
    _c = _b << 24
    for _ in range(8):
        _c = (((_c << 1) & 0xFFFFFFFF) ^ 0x04C11DB7) if (_c & 0x80000000) else ((_c << 1) & 0xFFFFFFFF)
    _CRC32_1394_TAB.append(_c)


def crc32_ieee1394(data: bytes) -> int:
    crc = 0xFFFFFFFF
    tab = _CRC32_1394_TAB
    for b in data:
        crc = ((crc << 8) & 0xFFFFFFFF) ^ tab[((crc >> 24) ^ b) & 0xFF]
    return crc


def wire_crc32(data: bytes) -> bytes:
    return struct.pack(">I", (~crc32_ieee1394(data)) & 0xFFFFFFFF)


def find_bb_port() -> str:
    ports = sorted(glob.glob("/dev/cu.usbmodemBB*")) or sorted(glob.glob("/dev/cu.usbmodem*"))
    if not ports:
        raise RuntimeError("No /dev/cu.usbmodem* device found")
    return ports[0]


class BurningBridge:
    def __init__(self, port: str = None):
        self.port_name = port or find_bb_port()
        self.ser = serial.Serial(self.port_name, 115200, timeout=0.05)
        self.rx_buf = bytearray()
        self.seq = 1
        self.tlabel = 1
        self.isoch_frames = deque()

        # Enter binary mode cleanly & drain any residual boot banner text
        self._send_cmd(0x02, bytes([0x02]))
        t_end = time.monotonic() + 0.25
        while time.monotonic() < t_end:
            chunk = self.ser.read(4096)
            if chunk:
                self.rx_buf.extend(chunk)
        idx = self.rx_buf.rfind(b"\xBB\xAA")
        self.rx_buf = self.rx_buf[idx:] if idx >= 0 else bytearray()
        self._drain_frames(0.05)
        self.isoch_frames.clear()

    def close(self):
        self.ser.close()

    def _next_seq(self) -> int:
        s = self.seq
        self.seq = (self.seq + 1) & 0xFF or 1
        return s

    def _next_tl(self) -> int:
        tl = self.tlabel
        self.tlabel = (self.tlabel + 1) & 0x3F
        return tl

    def _send_cmd(self, opcode: int, args: bytes = b"") -> int:
        seq = self._next_seq()
        if opcode == 0xB1:
            pkt = struct.pack("<BBBH", 0xA5, opcode, seq, len(args)) + args
        else:
            pkt = struct.pack("<BBBB", 0xA5, opcode, seq, len(args)) + args
        self.ser.write(pkt)
        self.ser.flush()
        return seq

    def _drain_frames(self, timeout: float = 0.3, want_op: int = None, want_seq: int = None):
        deadline = time.monotonic() + timeout
        while True:
            avail = self.ser.in_waiting
            chunk = self.ser.read(avail if avail > 0 else 512)
            if chunk:
                self.rx_buf.extend(chunk)

            while len(self.rx_buf) >= 4:
                if self.rx_buf[0] != 0xBB or self.rx_buf[1] not in (0x55, 0xAA):
                    pos55 = self.rx_buf.find(b"\xBB\x55", 1)
                    posaa = self.rx_buf.find(b"\xBB\xAA", 1)
                    cands = [p for p in (pos55, posaa) if p >= 0]
                    if cands:
                        del self.rx_buf[:min(cands)]
                        continue
                    del self.rx_buf[:-1]
                    break

                kind = self.rx_buf[1]
                plen = self.rx_buf[2] | (self.rx_buf[3] << 8)
                if plen > 2048:
                    del self.rx_buf[:2]
                    continue
                wire_len = ((plen + 1) & ~1) if kind == 0x55 else plen
                if len(self.rx_buf) < 4 + wire_len:
                    break

                payload = bytes(self.rx_buf[4:4 + plen])
                del self.rx_buf[:4 + wire_len]

                if kind == 0x55:
                    self.isoch_frames.append(payload)
                elif kind == 0xAA and len(payload) >= 2:
                    op, rseq = payload[0], payload[1]
                    body = payload[2:]
                    if want_op == op and (want_seq is None or want_seq == rseq):
                        return body

            if want_op is None or time.monotonic() >= deadline:
                return None

    def cmd(self, opcode: int, args: bytes = b"", timeout: float = 0.5) -> bytes:
        seq = self._send_cmd(opcode, args)
        res = self._drain_frames(timeout=timeout, want_op=opcode, want_seq=seq)
        if res is None:
            raise TimeoutError(f"Timeout waiting for opcode 0x{opcode:02X} seq={seq}")
        return res

    def get_status(self) -> dict:
        b = self.cmd(0x01)
        magic, st, ctrl, n_lo, n_hi, is_root = struct.unpack("<BBBBBB", b[:6])
        fifo_cnt, cm_cnt = struct.unpack("<HH", b[6:10])
        ct, hwb, hwp, hwcrc, irm_bw, ch_hi, ch_lo, async_cnt, streamed = struct.unpack(">9I", b[10:46])
        phy_regs = list(b[46:53])
        phy_mask = b[53]
        return {
            "magic": magic,
            "status": st,
            "ctrl": ctrl,
            "local_node_id": (n_hi << 8) | n_lo,
            "is_root": bool(is_root),
            "cm_en": bool(ctrl & 0x80),
            "hdv_filter_en": bool(ctrl & 0x40),
            "auto_ack_en": bool(ctrl & 0x20),
            "cna_peer_active": not bool(st & 0x04),
            "last_speed": ["S100", "S200", "S400", "S400"][st & 3],
            "fifo_cnt": fifo_cnt,
            "cm_sent": cm_cnt,
            "cycle_time": ct,
            "hw_bytes": hwb,
            "hw_pkts": hwp,
            "hw_crc_ok": hwcrc,
            "irm_bw": irm_bw,
            "irm_ch_hi": ch_hi,
            "irm_ch_lo": ch_lo,
            "async_served": async_cnt,
            "streamed_bytes": streamed,
            "phy_regs": phy_regs,
            "phy_ok_mask": phy_mask,
        }

    def set_mode(self, stream_en=False, hdv_filter=True, clear=False, bus_reset=False, exit_binary=False):
        flags = 0
        if stream_en:
            flags |= 0x01
        if hdv_filter:
            flags |= 0x02
        else:
            flags |= 0x08
        if clear:
            flags |= 0x04
        if bus_reset:
            flags |= 0x10
        if exit_binary:
            flags |= 0x20
        return self.cmd(0x02, bytes([flags]), timeout=1.0)

    def reload_fpga(self, bitstream_bytes: bytes):
        self.cmd(0xB0, timeout=0.5)
        for off in range(0, len(bitstream_bytes), 480):
            self.cmd(0xB1, bitstream_bytes[off:off + 480], timeout=0.5)
        rep = self.cmd(0xB2, timeout=1.0)
        return bool(rep[0]), rep[1]

    def _wait_async_resp(self, prev_seq: int, timeout: float = 0.25) -> bytes:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            r = self.cmd(0x04)
            aseq, alen = r[0], r[1]
            if aseq != prev_seq and alen >= 16:
                return r[2:2 + alen]
            time.sleep(0.005)
        raise TimeoutError("1394 Async response timeout")

    def read_quadlet(self, dst_node: int, offset: int, speed: int = 0, retries: int = 4) -> int:
        st = self.get_status()
        src_node = st["local_node_id"]
        last_err = None
        for _ in range(retries):
            pre = self.cmd(0x04)[0]
            tl = self._next_tl()
            hdr = struct.pack(
                ">HBBHH",
                dst_node,
                (tl << 2) | 0x01,
                0x40,
                src_node,
                (offset >> 32) & 0xFFFF,
            ) + struct.pack(">I", offset & 0xFFFFFFFF)
            pkt = hdr + wire_crc32(hdr)
            self.cmd(0x03, bytes([speed, 0x01]) + pkt)
            try:
                resp = self._wait_async_resp(pre, timeout=0.15)
                rcode = (resp[6] >> 4) & 0x0F
                if rcode != 0:
                    raise RuntimeError(f"ReadQuadlet 0x{offset:012X} failed rcode={rcode}")
                return struct.unpack(">I", resp[12:16])[0]
            except TimeoutError as e:
                last_err = e
                time.sleep(0.01)
        raise last_err

    def lock_compare_swap(self, dst_node: int, offset: int, arg_val: int, data_val: int, speed: int = 0, retries: int = 4) -> int:
        st = self.get_status()
        src_node = st["local_node_id"]
        last_err = None
        for _ in range(retries):
            pre = self.cmd(0x04)[0]
            tl = self._next_tl()
            hdr = (
                struct.pack(">HBBHH", dst_node, (tl << 2) | 0x01, 0x90, src_node, (offset >> 32) & 0xFFFF)
                + struct.pack(">IHH", offset & 0xFFFFFFFF, 8, 0x0002)
            )
            pay = struct.pack(">II", arg_val, data_val)
            pkt = hdr + wire_crc32(hdr) + pay + wire_crc32(pay)
            self.cmd(0x03, bytes([speed, 0x01]) + pkt)
            try:
                resp = self._wait_async_resp(pre, timeout=0.15)
                rcode = (resp[6] >> 4) & 0x0F
                if rcode != 0:
                    raise RuntimeError(f"LockCompareSwap 0x{offset:012X} failed rcode={rcode}")
                return struct.unpack(">I", resp[20:24])[0]
            except TimeoutError as e:
                last_err = e
                time.sleep(0.01)
        raise last_err

    def avc_command(self, dst_node: int, fcp_cmd: bytes, speed: int = 0, timeout: float = 0.25, retries: int = 3) -> bytes:
        if len(fcp_cmd) % 4 != 0:
            fcp_cmd = fcp_cmd + b"\x00" * (4 - (len(fcp_cmd) % 4))
        st = self.get_status()
        src_node = st["local_node_id"]
        last_err = None
        for _ in range(retries):
            poll0 = self.cmd(0x04)
            al0 = poll0[1]
            pre_fcp_seq = poll0[2 + al0]
            tl = self._next_tl()
            offset = 0xFFFFF0000B00
            hdr = (
                struct.pack(">HBBHH", dst_node, (tl << 2) | 0x01, 0x10, src_node, (offset >> 32) & 0xFFFF)
                + struct.pack(">IHH", offset & 0xFFFFFFFF, len(fcp_cmd), 0)
            )
            pkt = hdr + wire_crc32(hdr) + fcp_cmd + wire_crc32(fcp_cmd)
            self.cmd(0x03, bytes([speed, 0x03]) + pkt)

            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                r = self.cmd(0x04)
                al = r[1]
                fseq, flen = r[2 + al], r[3 + al]
                if fseq != pre_fcp_seq and flen > 0:
                    return r[4 + al:4 + al + flen]
                time.sleep(0.006)
            last_err = TimeoutError("AV/C FCP_RESPONSE timeout")
            time.sleep(0.015)
        raise last_err


def extract_mpeg2_ts_from_1394_isoch(pkt: bytes) -> bytes:
    """
    Validate IEEE 1394 Isochronous packet (tcode=0xA) Header CRC + Data CRC, strip 8-byte IEC 61883-1/4
    CIP header (FMT=0x20 MPEG-2 TS, SPH in CIP[2] bit 2), and extract pure 188-byte MPEG-2 TS packets (0x47 sync).
    """
    if len(pkt) < 20:
        return b""
    data_len = (pkt[0] << 8) | pkt[1]
    tcode = (pkt[3] >> 4) & 0x0F
    if tcode != 0x0A or len(pkt) < 8 + data_len + 4:
        return b""
    if crc32_ieee1394(pkt[:8]) != 0xC704DD7B:
        return b""
    if crc32_ieee1394(pkt[8:8 + data_len + 4]) != 0xC704DD7B:
        return b""
    if data_len <= 8:
        return b""

    sph = (pkt[10] >> 2) & 1
    fmt = pkt[12] & 0x3F
    if fmt != 0x20:
        return b""
    payload = pkt[16:8 + data_len]
    out = bytearray()
    if sph and (len(payload) % 192 == 0):
        for off in range(0, len(payload), 192):
            if payload[off + 4] == 0x47:
                out.extend(payload[off + 4:off + 192])
    elif len(payload) % 188 == 0:
        for off in range(0, len(payload), 188):
            if payload[off] == 0x47:
                out.extend(payload[off:off + 188])
    return bytes(out)


def main():
    ap = argparse.ArgumentParser(description="BurningBridge Standalone IEEE 1394a HDV Capture & Camera Control")
    ap.add_argument("--port", default=None, help="Serial device (/dev/cu.usbmodemBB_REV1A1)")
    ap.add_argument("--reload-fpga", default=None, help="Hot-reload iCE40UP5K .bin over USB -> SPI2")
    ap.add_argument("--probe", action="store_true", help="Probe BurningBridge status, Sony GUID, oPCR0, and AV/C")
    ap.add_argument("--start-stream", "--start-bcast", dest="start_stream", type=int, default=None, metavar="CH",
                    help="Start camcorder IEC 61883-1 CMP oPCR0 p2p stream on channel CH")
    ap.add_argument("--stop-stream", "--stop-bcast", dest="stop_stream", action="store_true",
                    help="Clear camcorder oPCR0 p2p/bcast stream")
    ap.add_argument("--capture", default=None, metavar="OUT.TS", help="Capture standalone 1080i HDV MPEG-2 TS to file")
    ap.add_argument("--seconds", type=float, default=5.0, help="Capture duration in seconds")
    args = ap.parse_args()

    bb = BurningBridge(args.port)
    try:
        if args.reload_fpga:
            bs = open(args.reload_fpga, "rb").read()
            cdone, magic = bb.reload_fpga(bs)
            print(f"[FPGA RELOAD] {len(bs)} B -> CDONE={int(cdone)} FSMC_MAGIC=0x{magic:02X}")

        st = bb.get_status()
        peer_node = 0xFFC0 if (st["local_node_id"] & 0x3F) != 0 else 0xFFC1
        print(
            f"[BB] Port={bb.port_name} LocalNode=0x{st['local_node_id']:04X} Root={int(st['is_root'])} "
            f"CM_EN={int(st['cm_en'])} AUTO_ACK={int(st['auto_ack_en'])} HDV_FLT={int(st['hdv_filter_en'])} "
            f"PeerActive={int(st['cna_peer_active'])} CM_Sent={st['cm_sent']}"
        )
        print(
            f"[IRM] BW_Avail={st['irm_bw']} CH_HI=0x{st['irm_ch_hi']:08X} CH_LO=0x{st['irm_ch_lo']:08X} "
            f"AsyncServed={st['async_served']} HW_CRC_OK={st['hw_crc_ok']}/{st['hw_pkts']} ({st['hw_bytes']} B)"
        )

        if args.probe and st["cna_peer_active"]:
            sig = bb.read_quadlet(peer_node, 0xFFFFF0000404)
            ghi = bb.read_quadlet(peer_node, 0xFFFFF000040C)
            glo = bb.read_quadlet(peer_node, 0xFFFFF0000410)
            opcr0 = bb.read_quadlet(peer_node, 0xFFFFF0000904)
            unit_info = bb.avc_command(peer_node, bytes([0x01, 0xFF, 0x30, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF]))
            vtr_stat  = bb.avc_command(peer_node, bytes([0x01, 0x20, 0xD0, 0x7F, 0xFF, 0xFF, 0xFF, 0xFF]))
            print(
                f"[PEER 0x{peer_node:04X}] Magic='{sig.to_bytes(4, 'big').decode('ascii', 'replace')}' "
                f"GUID=0x{(ghi << 32) | glo:016X} oPCR0=0x{opcr0:08X}"
            )
            print(f"[AV/C] UNIT_INFO={unit_info.hex(' ')} | VTR_TRANSPORT={vtr_stat.hex(' ')}")

        if args.stop_stream:
            cur = bb.read_quadlet(peer_node, 0xFFFFF0000904)
            nxt = cur & ~((1 << 30) | (0x3F << 24))
            old = bb.lock_compare_swap(peer_node, 0xFFFFF0000904, cur, nxt)
            print(f"[CMP oPCR0] Stopped stream: 0x{old:08X} -> 0x{bb.read_quadlet(peer_node, 0xFFFFF0000904):08X}")

        if args.start_stream is not None:
            ch = args.start_stream & 0x3F
            cur = bb.read_quadlet(peer_node, 0xFFFFF0000904)
            nxt = (cur & ~((1 << 30) | (0x3F << 24) | (0x3F << 16))) | (1 << 24) | (ch << 16)
            old = bb.lock_compare_swap(peer_node, 0xFFFFF0000904, cur, nxt)
            print(f"[CMP oPCR0] Started p2p ch {ch}: 0x{old:08X} -> 0x{bb.read_quadlet(peer_node, 0xFFFFF0000904):08X}")

        if args.capture:
            bb.isoch_frames.clear()
            bb.rx_buf.clear()
            bb.set_mode(stream_en=True, hdv_filter=True, clear=True)
            fd = bb.ser.fd
            kq = select.kqueue()
            kq.control([select.kevent(fd, filter=select.KQ_FILTER_READ, flags=select.KQ_EV_ADD)], 0)
            raw_chunks = []
            t0 = time.monotonic()
            dt = args.seconds
            sent_stop = False
            stop_marker = None
            stop_time = 0.0
            tail_buf = b""
            try:
                while True:
                    now = time.monotonic()
                    if not sent_stop and (now - t0) >= args.seconds:
                        dt = now - t0
                        stop_seq = bb._next_seq()
                        stop_marker = struct.pack("<BBBBBB", 0xBB, 0xAA, 4, 0, 0x02, stop_seq)
                        bb.ser.write(struct.pack("<BBBBB", 0xA5, 0x02, stop_seq, 1, 0x02))
                        bb.ser.flush()
                        sent_stop = True
                        stop_time = now
                    if sent_stop and (now - stop_time) >= 0.5:
                        break
                    kq.control(None, 1, 0.005)
                    done_stop = False
                    while True:
                        try:
                            chunk = os.read(fd, 65536)
                            if not chunk:
                                break
                            raw_chunks.append(chunk)
                            if sent_stop:
                                scan = tail_buf + chunk
                                if stop_marker in scan:
                                    done_stop = True
                                tail_buf = scan[-16:]
                        except BlockingIOError:
                            break
                    if done_stop:
                        break
            finally:
                kq.close()
            time.sleep(0.03)
            while bb.ser.in_waiting:
                raw_chunks.append(bb.ser.read(bb.ser.in_waiting))
            bb.rx_buf.clear()
            st2 = bb.get_status()

            raw = bytes(bb.rx_buf) + b"".join(raw_chunks)
            bb.rx_buf.clear()
            pos = 0
            ts_bytes = 0
            isoch_pkts = 0
            crc_valid_isoch = 0
            dbc_gaps = 0
            exp_dbc = None
            cc_map = {}
            cc_errs = 0
            with open(args.capture, "wb") as f:
                while pos + 4 <= len(raw):
                    if raw[pos] != 0xBB or raw[pos + 1] not in (0x55, 0xAA):
                        pos += 1
                        continue
                    kind = raw[pos + 1]
                    plen = raw[pos + 2] | (raw[pos + 3] << 8)
                    if plen > 2048:
                        pos += 2
                        continue
                    wlen = ((plen + 1) & ~1) if kind == 0x55 else plen
                    if pos + 4 + wlen > len(raw):
                        break
                    pkt = raw[pos + 4:pos + 4 + plen]
                    pos += 4 + wlen
                    if kind != 0x55:
                        continue
                    isoch_pkts += 1
                    ts = extract_mpeg2_ts_from_1394_isoch(pkt)
                    if ts:
                        crc_valid_isoch += 1
                        dbc = pkt[11]
                        if exp_dbc is not None and dbc != exp_dbc:
                            dbc_gaps += 1
                        exp_dbc = (dbc + (len(ts) // 188) * 8) & 0xFF
                        for off in range(0, len(ts), 188):
                            pid = ((ts[off + 1] & 0x1F) << 8) | ts[off + 2]
                            afc = (ts[off + 3] >> 4) & 0x3
                            cc = ts[off + 3] & 0xF
                            if pid != 0x1FFF and (afc & 1):
                                if pid in cc_map and ((cc_map[pid] + 1) & 0xF) != cc:
                                    cc_errs += 1
                                cc_map[pid] = cc
                        f.write(ts)
                        ts_bytes += len(ts)
            print(
                f"[CAPTURE] Wrote {ts_bytes:,} MPEG-2 TS bytes ({ts_bytes // 188:,} TS pkts, "
                f"{(ts_bytes * 8) / (dt * 1e6):.2f} Mbps) from {crc_valid_isoch:,}/{isoch_pkts:,} "
                f"1394 isoch pkts in {dt:.2f}s | CIP_DBC_gaps={dbc_gaps} | TS_CC_errs={cc_errs} | "
                f"HW_CRC={st2['hw_crc_ok']:,}/{st2['hw_pkts']:,}"
            )
    finally:
        bb.close()


if __name__ == "__main__":
    main()
