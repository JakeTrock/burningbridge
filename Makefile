BUILD_DIR := build
RTL_SRCS  := rtl/top_burningbridge.v rtl/phy_link_if.v rtl/crc32_ieee1394.v \
             rtl/auto_ack_fsm.v rtl/spram_packet_fifo.v rtl/fsmc_slave_if.v
PCF       := rtl/fw_phy_integrated.pcf

WCH_SDK   ?= $(BUILD_DIR)/ch32v307_sdk
SPL_DIR   := $(WCH_SDK)/EVT/EXAM/SRC/Peripheral
CORE_DIR  := $(WCH_SDK)/EVT/EXAM/SRC/Core

LLVM_BIN  := $(shell if [ -x /opt/homebrew/opt/llvm/bin/clang ]; then echo /opt/homebrew/opt/llvm/bin/; fi)
CC        := $(LLVM_BIN)clang
LD        := $(shell if [ -x /opt/homebrew/bin/ld.lld ]; then echo /opt/homebrew/bin/ld.lld; else echo $(LLVM_BIN)ld.lld; fi)
OBJCOPY   := $(LLVM_BIN)llvm-objcopy
CFLAGS    := --target=riscv32-unknown-none-elf -march=rv32imac_zicsr -mabi=ilp32 \
             -Os -ffunction-sections -fdata-sections -fno-builtin -nostdlib \
             -Ifw -I$(BUILD_DIR) -I$(SPL_DIR)/inc -I$(CORE_DIR)

.PHONY: all rtl fw sim flash linux linux-test clean

all: rtl fw

$(BUILD_DIR):
	mkdir -p $(BUILD_DIR)

rtl: $(BUILD_DIR)/fpga_bitstream.h

$(BUILD_DIR)/top_burningbridge.json: $(RTL_SRCS) | $(BUILD_DIR)
	yosys -q -p "read_verilog $(RTL_SRCS); synth_ice40 -top top_burningbridge -json $@"

$(BUILD_DIR)/top_burningbridge.asc: $(BUILD_DIR)/top_burningbridge.json $(PCF)
	nextpnr-ice40 --up5k --package sg48 --freq 49.152 --seed 5 --tmg-ripup --pcf $(PCF) --json $< --asc $@

$(BUILD_DIR)/top_burningbridge.bin: $(BUILD_DIR)/top_burningbridge.asc
	icepack $< $@

$(BUILD_DIR)/fpga_bitstream.h: $(BUILD_DIR)/top_burningbridge.bin
	python3 -c 'import pathlib; b=pathlib.Path("$<").read_bytes(); body=",\n    ".join(", ".join(f"0x{x:02X}" for x in b[i:i+16]) for i in range(0,len(b),16)); pathlib.Path("$@").write_text(f"#pragma once\n#include <stdint.h>\nstatic const uint8_t fpga_bitstream[] = {{\n    {body}\n}};\n")'

$(WCH_SDK)/EVT/EXAM/SRC/Peripheral/inc/ch32v30x.h: | $(BUILD_DIR)
	git clone --depth 1 https://github.com/openwch/ch32v307.git $(WCH_SDK)

fw: $(BUILD_DIR)/burningbridge_bringup.bin

FW_OBJS := $(BUILD_DIR)/startup_bb.o $(BUILD_DIR)/minilibc.o \
           $(BUILD_DIR)/bringup_app.o $(BUILD_DIR)/fsmc_fpga.o $(BUILD_DIR)/ice40_spi_loader.o \
           $(BUILD_DIR)/gpio.o $(BUILD_DIR)/rcc.o $(BUILD_DIR)/spi.o $(BUILD_DIR)/usart.o

$(BUILD_DIR)/startup_bb.o: fw/startup_bb.S | $(BUILD_DIR)
	$(CC) $(CFLAGS) -c $< -o $@

$(BUILD_DIR)/%.o: fw/%.c $(BUILD_DIR)/fpga_bitstream.h $(WCH_SDK)/EVT/EXAM/SRC/Peripheral/inc/ch32v30x.h
	$(CC) $(CFLAGS) -c $< -o $@

$(BUILD_DIR)/gpio.o: $(SPL_DIR)/src/ch32v30x_gpio.c $(WCH_SDK)/EVT/EXAM/SRC/Peripheral/inc/ch32v30x.h
	$(CC) $(CFLAGS) -c $< -o $@

$(BUILD_DIR)/rcc.o: $(SPL_DIR)/src/ch32v30x_rcc.c $(WCH_SDK)/EVT/EXAM/SRC/Peripheral/inc/ch32v30x.h
	$(CC) $(CFLAGS) -c $< -o $@

$(BUILD_DIR)/spi.o: $(SPL_DIR)/src/ch32v30x_spi.c $(WCH_SDK)/EVT/EXAM/SRC/Peripheral/inc/ch32v30x.h
	$(CC) $(CFLAGS) -c $< -o $@

$(BUILD_DIR)/usart.o: $(SPL_DIR)/src/ch32v30x_usart.c $(WCH_SDK)/EVT/EXAM/SRC/Peripheral/inc/ch32v30x.h
	$(CC) $(CFLAGS) -c $< -o $@

$(BUILD_DIR)/burningbridge_bringup.elf: $(FW_OBJS) fw/link_bb.ld
	$(LD) -T fw/link_bb.ld --gc-sections $(FW_OBJS) -o $@

$(BUILD_DIR)/burningbridge_bringup.bin: $(BUILD_DIR)/burningbridge_bringup.elf
	$(OBJCOPY) -O binary $< $@

sim: | $(BUILD_DIR)
	yosys -q -p "read_verilog rtl/sim_top.v rtl/phy_link_if.v rtl/crc32_ieee1394.v rtl/auto_ack_fsm.v rtl/spram_packet_fifo.v rtl/fsmc_slave_if.v; prep -top sim_top; write_cxxrtl $(BUILD_DIR)/top_burningbridge_cxxrtl.cc"
	clang++ -O2 -std=c++17 -I$$(yosys-config --datdir)/include/backends/cxxrtl/runtime -I$(BUILD_DIR) rtl/sim_cxxrtl.cpp -o $(BUILD_DIR)/sim_cxxrtl
	./$(BUILD_DIR)/sim_cxxrtl

flash: $(BUILD_DIR)/burningbridge_bringup.bin
	wchisp flash $<

linux:
	$(MAKE) -C linux all

linux-test:
	$(MAKE) -C linux test

clean:
	rm -rf $(BUILD_DIR)
