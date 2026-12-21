# BurningBridge Linux Userspace USB 2.0 (libusb-1.0 / ttyACM) + FFmpeg -> V4L2 Driver
# Dependencies (Debian/Ubuntu):
#   sudo apt install build-essential pkg-config libusb-1.0-0-dev libavcodec-dev libavutil-dev libswscale-dev v4l2loopback-dkms
# Usage:
#   make -C linux          # Builds ../build/linux/burningbridge-linux
#   make -C linux test     # Runs 5-stage SPSC ring, 1394 CRC/CMP/AV/C, DV25 & HDV 1080i -> YUYV tests

CXX        ?= c++
CXXFLAGS   ?= -std=c++17 -O2 -Wall -Wextra -Werror -pthread

PKG_CFLAGS := $(shell pkg-config --cflags libusb-1.0 libavcodec libavutil libswscale 2>/dev/null)
PKG_LIBS   := $(shell pkg-config --libs libusb-1.0 libavcodec libavutil libswscale 2>/dev/null)

ifeq ($(strip $(PKG_LIBS)),)
  ifneq ($(wildcard /opt/homebrew/include/libusb-1.0),)
    PKG_CFLAGS := -I/opt/homebrew/include
    PKG_LIBS   := -L/opt/homebrew/lib -lusb-1.0 -lavcodec -lavutil -lswscale
  else
    PKG_LIBS   := -lusb-1.0 -lavcodec -lavutil -lswscale
  endif
endif

BUILD_DIR  := ../build/linux
BIN        := $(BUILD_DIR)/burningbridge-linux
TEST_BIN   := $(BUILD_DIR)/test_linux_driver

.PHONY: all test install-udev clean

all: $(BIN)

$(BIN): include/bb_core.hpp src/bb_transport_linux.hpp src/bb_transport_linux.cpp src/bb_ffmpeg_v4l2.hpp src/bb_ffmpeg_v4l2.cpp src/main.cpp
	@mkdir -p "$(BUILD_DIR)"
	$(CXX) $(CXXFLAGS) -Iinclude -Isrc $(PKG_CFLAGS) \
		src/bb_transport_linux.cpp \
		src/bb_ffmpeg_v4l2.cpp \
		src/main.cpp \
		$(PKG_LIBS) -o "$(BIN)"

test: $(TEST_BIN)
	"$(TEST_BIN)"

$(TEST_BIN): include/bb_core.hpp src/bb_ffmpeg_v4l2.hpp src/bb_ffmpeg_v4l2.cpp tests/test_linux_driver.cpp
	@mkdir -p "$(BUILD_DIR)"
	$(CXX) $(CXXFLAGS) -Iinclude -Isrc $(PKG_CFLAGS) \
		src/bb_ffmpeg_v4l2.cpp \
		tests/test_linux_driver.cpp \
		$(PKG_LIBS) -o "$(TEST_BIN)"

install-udev:
	install -Dm644 udev/99-burningbridge.rules /etc/udev/rules.d/99-burningbridge.rules
	udevadm control --reload-rules && udevadm trigger

clean:
	rm -rf "$(BUILD_DIR)"
