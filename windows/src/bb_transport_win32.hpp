#ifndef BB_TRANSPORT_WIN32_HPP
#define BB_TRANSPORT_WIN32_HPP

#include "../include/bb_core.hpp"
#include <memory>
#include <string>

namespace bb {

// {B8139400-4657-4430-8000-4255524E4252} — matches DeviceInterfaceGUIDs in burningbridge_winusb.inf
// and BurningBridgeVCam.dll CLSID {B8139410-4657-4430-8000-4255524E4252}.

/// Opens `WinUSB` overlapped bulk transport (`4 x 16 KiB` RAW_IO URBs on `EP2 IN 0x82` / `EP2 OUT 0x02`),
/// automatically falling back to Win32 `\\.\COM*` (`usbser.sys` matching `VID_1A86&PID_FE0C`) when WinUSB is not bound.
std::unique_ptr<BBTransport> openWindowsTransport(const std::string &comPortOverride = "");

} // namespace bb

#endif // BB_TRANSPORT_WIN32_HPP
