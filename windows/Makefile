# Portable C++17 verification target for the Windows WinUSB + Media Foundation core
# Full Windows 10/11 build (MSVC / Clang-CL):
#   cmake -S windows -B build/windows && cmake --build build/windows --config Release

CXX       ?= c++
CXXFLAGS  ?= -std=c++17 -O2 -Wall -Wextra -Werror -pthread
BUILD_DIR := ../build/windows
TEST_BIN  := $(BUILD_DIR)/test_windows_core

.PHONY: test clean

test: $(TEST_BIN)
	"$(TEST_BIN)"

$(TEST_BIN): include/bb_core.hpp tests/test_windows_core.cpp
	@mkdir -p "$(BUILD_DIR)"
	$(CXX) $(CXXFLAGS) -Iinclude tests/test_windows_core.cpp -o "$(TEST_BIN)"

clean:
	rm -rf "$(BUILD_DIR)"
