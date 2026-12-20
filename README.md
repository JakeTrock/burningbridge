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

`fw_phy_rev2/` shrinks BurningBridge into an **ISO/IEC 7810 ID-1 (`85.60 × 53.98 mm`, credit-card size)** 4-layer revision (`0` ERC / `0` DRC violations, pending fab & hardware bring-up):

- **Real IEEE 1394a Jacks & `VP` Passthrough:** Replaces the PCB edge tongues with dual horizontal 6-pin FireWire 400 receptacles (**`1394 1`**, **`1394 2`** — Molex `53462-0629`) sharing a `30 V / 1.5 A` `VP_BUS` rail, fed from **`POWER IN`** (`12 V` USB-PD via `CH224A` + `1.5 A` `30 V` polyfuse `F1` + `SS34` Schottky OR-ing).
- **Single-Button Flashing & No Prototyping Cruft:** Drops all Rev 1 debug/PMOD headers, jumper pads, and the spare oscillator slot; **`SW1` (`FLASH`)** jumps live into the WCH USB ISP bootloader (`PB2`) while running or asserts `BOOT0` (`D13`) on cold plug-in over **`DATA IN`**.
- **4 By-Port Status LEDs:** **`PWR ON`** (`+3V3`), **`PWR IN`** (solid when `POWER IN` is `≥ 8.8 V` with USB-PD `PG#`; blinks when additional power is needed), **`DATA I/O`** (USB 2.0 High-Speed activity), and **`1394 I/O`** (FireWire 1394 1/2 activity).
- **Silkscreen & Loop Warning:** Framed **`POWER IN`**, **`DATA IN`**, **`1394 1`**, and **`1394 2`** port badges, vector BurningBridge suspension-bridge-in-flames backplate art, and top/bottom IEEE 1394 loop warning notices.

![BurningBridge BBv2 ID-1 3D Isometric Render](assets/rev2_3d_iso.png)

| BBv2 Top | BBv2 Bottom |
| :---: | :---: |
| ![BurningBridge BBv2 Top 3D Render](assets/rev2_3d_front.png) | ![BurningBridge BBv2 Bottom 3D Render](assets/rev2_3d_back.png) |

## Repository Layout

| Path | Description |
|---|---|
| `fw_phy_rev2/` | **BBv2 (in progress) — ISO/IEC 7810 ID-1 (`85.60 × 53.98 mm`) 4-Layer KiCad 10 PCB** with dual Molex `53462-0629` 1394a jacks, `30 V / 1.5 A` `VP` passthrough, single-button `SW1` flash, 4 by-port LEDs, and BurningBridge + loop-warning silkscreen |
| `fw_phy_integrated/` | **Rev 1 Integrated 4-Layer KiCad 10 PCB** (`TSB41AB2` + `iCE40UP5K` + `CH32V307` + `CH224A` optional 12 V/9 V USB-PD bus power + dual sculpted 1394a edge tongues), custom footprints, and BOM/CPL tables |
| `fw_phy_breakout/` | Phase 1 dual-port `TSB41AB2` Molex-receptacle PMOD breakout KiCad project |
| `fw_phy_breakout_edge/` | Phase 1 dual-port `TSB41AB2` sculpted PCB-edge tongue PMOD breakout KiCad project |
| `rtl/` | Synthesizable `iCE40UP5K` Verilog RTL (`top_burningbridge.v`, `phy_link_if.v`, `auto_ack_fsm.v`, `crc32_ieee1394.v`, `spram_packet_fifo.v`, `fsmc_slave_if.v`), pin constraints (`.pcf`), and `CXXRTL` cycle-accurate testbench (`sim_cxxrtl.cpp`) |
| `fw/` | Bare-metal `CH32V307VCT6` firmware (`bringup_app.c`, `fsmc_fpga.c`, `ice40_spi_loader.c`) and macOS standalone IEEE 1394a IRM / AV/C / 1080i HDV capture CLI (`bb_standalone.py`) |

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
