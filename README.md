# BurningBridge

BurningBridge is a firewire-USB2 bridge built as open-sourced as possible. I have a writeup below, and more devices and modalities will be tested as I acquire more means to test (this is only tested with a television camera so far but there are plans for HDDs, i-link powered DAWs and more, as well as a proper userspace driver for the big 3 operating systems. 

**Writeup & Hardware Bring-Up Log:** [jake.trock.com/blog.html#firewire-usb-bridge](https://jake.trock.com/blog.html#firewire-usb-bridge)

![BurningBridge Rev 1 3D Isometric Render](assets/board_3d_iso.png)

| Top | Bottom |
| :---: | :---: |
| ![BurningBridge Rev 1 Top 3D Render](assets/board_3d_front.png) | ![BurningBridge Rev 1 Bottom 3D Render](assets/board_3d_back.png) |

BB was built using:
- **`TSB41AB2`** — Dual-port 400 Mbps IEEE 1394a PHY (`49.152 MHz` w/ synchronous 8-bit PHY-Link bus)
- **`iCE40UP5K-SG48I`** — IEEE 1394a Link Layer in open-source Verilog: 8.000 kHz hardware Cycle Master, dual header/data CRC-32 engine, sub-`0.4 µs` hardware Auto-Ack FSM (`ack_pending`, `ack_complete`, `ack_busy_X`, `ack_data_error`), 64-byte Async RX/TX mailboxes, empty-CIP hardware filter, and 64 KiB SPRAM packet FIFO
- **`CH32V307VCT6`** — 96 MHz RISC-V MCU that boots the iCE40 bitstream from internal flash over Slave-SPI (`$0` external flash), talks to the FPGA over an 8-bit asynchronous FSMC bus, and streams packets to the host over double-buffered 480 Mbps USB 2.0 High-Speed Bulk DMA

## What can it do so far?

I was able to capture interlaced 1080i bctv signal from a real sony HVR-S270U, the result can be seen below:

![1080i HDV Test Capture Frame via BurningBridge Rev 1](assets/hdv_test_capture.jpg)

I also tested this with another TI 1394 PHY connected over pci-e to a test computer and was able to have it communicate at full speed firewire 400.

## BBv2 (in progress)

A second revision is in progress pending any issues encountered with the prototype, this should fix some power delivery, ease-of-use, and stylistic issues present with the last version. V2 will do away with debug headers, give more clear information to the user about undervolts, handle firewire power delivery chains properly (in some passthrough scenarios, you may not need supplemental power if you are doing a pc-bb-peripheral chain). Status lights and silkscreens are also more information-rich so end-users may debug for their use-case without having to understand quirks of this system

<img src="assets/rev2_3d_front.png" alt="BurningBridge BBv2 Top 3D Render" width="500">

## Repository Layout

| Path | Description |
|---|---|
| `fw_phy_rev2/` | **BBv2 (in progress) — the newest iteration, not yet validated, but released early for anyone brave enough |
| `fw_phy_integrated/` | **BBv1** - a full-fat prototype to better validate the hardware-software interaction and find edge cases. Functional according to cursory testing |
| `fw_phy_breakout/` | Texas instruments 1394 PHY test board |
| `rtl/` | Verilog RTL for our `iCE40UP5K` FPGA and their testbench |
| `fw/` | Firmware for our `CH32V307VCT6` MCU and standalone IEEE 1394a IRM / AV/C / 1080i HDV capture CLI (`bb_standalone.py`) for macOS |

## Building & Running

Requires `yosys`, `nextpnr-ice40`, `icestorm` (`icepack`), LLVM `clang` / `ld.lld` / `llvm-objcopy` with `riscv32` target support, and `wchisp` for USB bootloader flashing.

```sh
# Run cycle-accurate CXXRTL link-layer simulation
make sim

# Synthesize iCE40UP5K bitstream + compile CH32V307 firmware image
make

# Flash over J9 USB-C (hold SW3 BOOT0 closed on cold plug-in)
make flash
```

### Standalone 1080i HDV Capture & AV/C Control on macOS

```sh
# Probe IEEE 1394a bus topology, camcorder GUID, oPCR0, and AV/C unit/VTR state
python3 fw/bb_standalone.py --probe

# Capture 10 seconds of lossless 1440x1080i MPEG-2 TS over point-to-point CMP
python3 fw/bb_standalone.py --capture capture.ts --seconds 10
```
