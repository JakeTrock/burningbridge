cmake_minimum_required(VERSION 3.20)
project(BurningBridgeWindows LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

include_directories(${CMAKE_CURRENT_SOURCE_DIR}/include ${CMAKE_CURRENT_SOURCE_DIR}/src)

if(WIN32)
    add_compile_definitions(UNICODE _UNICODE WIN32_LEAN_AND_MEAN NOMINMAX _WIN32_WINNT=0x0A00)

    add_library(BurningBridgeVCam SHARED
        src/bb_transport_win32.cpp
        src/bb_mf_decoder.cpp
        src/bb_vcam_source.cpp
        src/bb_vcam_dll.def
    )
    target_link_libraries(BurningBridgeVCam PRIVATE
        winusb setupapi mfplat mf mfuuid ole32 advapi32
    )

    add_executable(burningbridge
        src/bb_transport_win32.cpp
        src/main_win32.cpp
    )
    target_link_libraries(burningbridge PRIVATE
        winusb setupapi mfplat mf mfuuid ole32
    )
endif()

enable_testing()
add_executable(test_windows_core tests/test_windows_core.cpp)
add_test(NAME test_windows_core COMMAND test_windows_core)
