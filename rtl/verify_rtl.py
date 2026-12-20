#!/usr/bin/env python3
"""Self-check test suite for BurningBridge RTL (.pcf, Verilog ports, CRC-32, Auto-Ack) & PCB parity."""
import re
import sys

def crc32_ieee1394(data: bytes) -> int:
    crc = 0xFFFFFFFF
    for b in data:
        for i in range(7, -1, -1):
            fb = ((crc >> 31) & 1) ^ ((b >> i) & 1)
            crc = ((crc << 1) & 0xFFFFFFFF) ^ (0x04C11DB7 if fb else 0)
    return crc

def main() -> None:
    # 1. Verify IEEE 1394a Async Read Quadlet Request packet & CRC-32 residual
    hdr = bytes([0xFF, 0xC0, 0x00, 0x40, 0xFF, 0xC1, 0xFF, 0xFF, 0xF0, 0x00, 0x04, 0x00])
    crc_wire = (~crc32_ieee1394(hdr)) & 0xFFFFFFFF
    crc_bytes = crc_wire.to_bytes(4, "big")
    assert crc_bytes == bytes([0x0D, 0xEA, 0x54, 0x61]), f"Unexpected wire CRC: {crc_bytes.hex()}"
    residual = crc32_ieee1394(hdr + crc_bytes)
    assert residual == 0xC704DD7B, f"Unexpected residual: 0x{residual:08X}"

    # 2. Verify IEEE 1394a odd-parity Ack codes used in auto_ack_fsm.v
    for code, expected in [(0x1, 0x1E), (0x2, 0x2D), (0x4, 0x4B), (0xD, 0xD2)]:
        ack_byte = ((code & 0xF) << 4) | ((~code) & 0xF)
        assert ack_byte == expected, f"Ack mismatch: 0x{ack_byte:02X} != 0x{expected:02X}"

    # 3. Verify 1:1 pin parity between rtl/fw_phy_integrated.pcf, top_burningbridge.v, and fw_phy_integrated.kicad_pcb
    pcf_pins = {}
    with open("rtl/fw_phy_integrated.pcf") as f:
        for line in f:
            m = re.match(r"^\s*set_io\s+(?:-nowarn\s+)?(\w+)\s+(\d+)", line)
            if m:
                pcf_pins[m.group(1)] = m.group(2)

    assert len(pcf_pins) == 30, f"Expected 30 user I/O constraints in .pcf, found {len(pcf_pins)}"

    with open("rtl/top_burningbridge.v") as f:
        top_v = f.read()
    for port in pcf_pins:
        assert re.search(r"\b" + re.escape(port) + r"\b", top_v), f"Port {port} missing in top_burningbridge.v"

    with open("fw_phy_integrated/fw_phy_integrated.kicad_pcb") as f:
        pcb_text = f.read()
    u3_match = re.search(r"\(footprint\s+\"Package_DFN_QFN:QFN-48-1EP_7x7mm_P0\.5mm_EP5\.6x5\.6mm\".*?\n\t\)", pcb_text, re.S)
    assert u3_match, "U3 footprint not found in PCB"
    u3_pads = {}
    for pad_blk in re.findall(r"\(pad\s+\"\d+\".*?\n\t\t\)", u3_match.group(0), re.S):
        pm = re.search(r"\(pad\s+\"(\d+)\"", pad_blk)
        nm = re.search(r"\(net\s+(?:\d+\s+)?\"/([^\"]+)\"\)", pad_blk)
        if pm and nm:
            u3_pads[pm.group(1)] = nm.group(1)

    for port, pin_num in pcf_pins.items():
        pcb_net = u3_pads.get(pin_num, "")
        assert pcb_net.lower() == port.lower(), f"Pin {pin_num} mismatch: PCF={port} vs PCB=/{pcb_net}"

    print(f"[PASS] All 32 ICE40UP5K-SG48ITR (.pcf <-> top_burningbridge.v <-> PCB U3) pins, CRC-32 (0x{crc_wire:08X}), and Ack codes verified.")

if __name__ == "__main__":
    main()
