# BurningBridge Native macOS USBDriverKit (.dext) + CoreMediaIO System Extension Build
# Usage:
#   make -C macos          # Builds ../build/macos/BurningBridge.app (.dext + .systemextension + host app)
#   make -C macos test     # Compiles & runs the 5-stage DriverKit/IEC61883/VideoToolbox/CMIO self-test suite

ARCH            ?= arm64
MACOS_MIN       ?= 13.0
DRIVERKIT_MIN   ?= 23.0
TEAM_ID         ?=
CODESIGN_ID     ?= -

XCODE_APP       ?= /Applications/Xcode.app
IIG             ?= $(XCODE_APP)/Contents/Developer/Toolchains/XcodeDefault.xctoolchain/usr/bin/iig
DRIVERKIT_SDK   ?= $(XCODE_APP)/Contents/Developer/Platforms/DriverKit.platform/Developer/SDKs/DriverKit.sdk
MACOS_SDK       ?= $(shell xcrun --sdk macosx --show-sdk-path)
CLANGXX         ?= clang++
SWIFTC          ?= swiftc

BUILD_DIR       := ../build/macos
IIG_GEN_DIR     := $(BUILD_DIR)/iig
APP_BUNDLE      := $(BUILD_DIR)/BurningBridge.app
SYSEXT_DIR      := $(APP_BUNDLE)/Contents/Library/SystemExtensions
DEXT_BUNDLE     := $(SYSEXT_DIR)/com.burningbridge.driver.dext
CMIO_BUNDLE     := $(SYSEXT_DIR)/com.burningbridge.camera.systemextension
TEST_BIN        := $(BUILD_DIR)/bb_macos_tests

CORE_SWIFT := \
	Core/BBProtocol.swift \
	Core/BBTransport.swift \
	Core/BBIEC61883Demux.swift \
	Core/BBVideoDecoder.swift

.PHONY: all dext cmio app test clean

all: app

$(IIG_GEN_DIR)/BurningBridgeUSBDriver.h: Driver/BurningBridgeUSBDriver.iig Shared/BBSharedRing.h
	@mkdir -p $(IIG_GEN_DIR)
	$(IIG) --def Driver/BurningBridgeUSBDriver.iig \
		--header $(IIG_GEN_DIR)/BurningBridgeUSBDriver.h \
		--impl $(IIG_GEN_DIR)/BurningBridgeUSBDriver.iig.cpp \
		-- -x c++ -std=gnu++17 -D__IIG=1 \
		-isysroot "$(DRIVERKIT_SDK)" \
		-IDriver -IShared \
		-F"$(DRIVERKIT_SDK)/System/DriverKit/System/Library/Frameworks" \
		-I"$(DRIVERKIT_SDK)/System/DriverKit/usr/include"

$(IIG_GEN_DIR)/BurningBridgeUserClient.h: Driver/BurningBridgeUserClient.iig $(IIG_GEN_DIR)/BurningBridgeUSBDriver.h
	@mkdir -p $(IIG_GEN_DIR)
	$(IIG) --def Driver/BurningBridgeUserClient.iig \
		--header $(IIG_GEN_DIR)/BurningBridgeUserClient.h \
		--impl $(IIG_GEN_DIR)/BurningBridgeUserClient.iig.cpp \
		-- -x c++ -std=gnu++17 -D__IIG=1 \
		-isysroot "$(DRIVERKIT_SDK)" \
		-I$(IIG_GEN_DIR) -IDriver -IShared \
		-F"$(DRIVERKIT_SDK)/System/DriverKit/System/Library/Frameworks" \
		-I"$(DRIVERKIT_SDK)/System/DriverKit/usr/include"

dext: $(DEXT_BUNDLE)/com.burningbridge.driver

$(DEXT_BUNDLE)/com.burningbridge.driver: $(IIG_GEN_DIR)/BurningBridgeUSBDriver.h $(IIG_GEN_DIR)/BurningBridgeUserClient.h Driver/BurningBridgeUSBDriver.cpp Driver/BurningBridgeUserClient.cpp Driver/Info.plist
	@mkdir -p "$(DEXT_BUNDLE)"
	cp Driver/Info.plist "$(DEXT_BUNDLE)/Info.plist"
	$(CLANGXX) -std=gnu++17 -O2 -Wall -Wextra -Werror \
		-target $(ARCH)-apple-driverkit$(DRIVERKIT_MIN) \
		-isysroot "$(DRIVERKIT_SDK)" \
		-I$(IIG_GEN_DIR) -IDriver -IShared \
		-F"$(DRIVERKIT_SDK)/System/DriverKit/System/Library/Frameworks" \
		-I"$(DRIVERKIT_SDK)/System/DriverKit/usr/include" \
		-L"$(DRIVERKIT_SDK)/System/DriverKit/usr/lib" \
		-framework DriverKit -framework USBDriverKit \
		Driver/BurningBridgeUSBDriver.cpp \
		Driver/BurningBridgeUserClient.cpp \
		-o "$(DEXT_BUNDLE)/com.burningbridge.driver"

cmio: $(CMIO_BUNDLE)/Contents/MacOS/com.burningbridge.camera

$(CMIO_BUNDLE)/Contents/MacOS/com.burningbridge.camera: $(CORE_SWIFT) Core/BBBridgeC.h Shared/BBSharedRing.h CameraExtension/main.swift CameraExtension/BBCameraProvider.swift CameraExtension/Info.plist
	@mkdir -p "$(CMIO_BUNDLE)/Contents/MacOS"
	sed 's/\$$(TeamIdentifierPrefix)/$(if $(TEAM_ID),$(TEAM_ID).,)/g' CameraExtension/Info.plist > "$(CMIO_BUNDLE)/Contents/Info.plist"
	$(SWIFTC) -O \
		-sdk "$(MACOS_SDK)" \
		-target $(ARCH)-apple-macosx$(MACOS_MIN) \
		-import-objc-header Core/BBBridgeC.h \
		$(CORE_SWIFT) \
		CameraExtension/BBCameraProvider.swift \
		CameraExtension/main.swift \
		-framework Foundation -framework IOKit -framework CoreMedia -framework CoreMediaIO -framework CoreVideo -framework VideoToolbox \
		-o "$(CMIO_BUNDLE)/Contents/MacOS/com.burningbridge.camera"

app: dext cmio $(APP_BUNDLE)/Contents/MacOS/BurningBridge
	codesign --force --sign "$(CODESIGN_ID)" --entitlements Driver/BurningBridgeDriver.entitlements "$(DEXT_BUNDLE)"
	codesign --force --sign "$(CODESIGN_ID)" --entitlements CameraExtension/BurningBridgeCamera.entitlements "$(CMIO_BUNDLE)"
	codesign --force --sign "$(CODESIGN_ID)" --entitlements App/BurningBridgeApp.entitlements "$(APP_BUNDLE)"

$(APP_BUNDLE)/Contents/MacOS/BurningBridge: $(CORE_SWIFT) Core/BBBridgeC.h Shared/BBSharedRing.h App/BurningBridgeApp.swift App/Info.plist
	@mkdir -p "$(APP_BUNDLE)/Contents/MacOS"
	cp App/Info.plist "$(APP_BUNDLE)/Contents/Info.plist"
	$(SWIFTC) -O -parse-as-library \
		-sdk "$(MACOS_SDK)" \
		-target $(ARCH)-apple-macosx$(MACOS_MIN) \
		-import-objc-header Core/BBBridgeC.h \
		$(CORE_SWIFT) \
		App/BurningBridgeApp.swift \
		-framework Foundation -framework SwiftUI -framework AppKit -framework SystemExtensions -framework IOKit -framework CoreMedia -framework CoreVideo -framework VideoToolbox \
		-o "$(APP_BUNDLE)/Contents/MacOS/BurningBridge"

test: $(TEST_BIN)
	"$(TEST_BIN)"

$(TEST_BIN): $(CORE_SWIFT) Core/BBBridgeC.h Shared/BBSharedRing.h Tests/run_tests.swift
	@mkdir -p "$(BUILD_DIR)"
	$(SWIFTC) -O \
		-sdk "$(MACOS_SDK)" \
		-target $(ARCH)-apple-macosx$(MACOS_MIN) \
		-import-objc-header Core/BBBridgeC.h \
		$(CORE_SWIFT) \
		Tests/run_tests.swift \
		-framework Foundation -framework IOKit -framework CoreMedia -framework CoreVideo -framework VideoToolbox \
		-o "$(TEST_BIN)"

clean:
	rm -rf "$(BUILD_DIR)"
