#ifndef BB_TRANSPORT_LINUX_HPP
#define BB_TRANSPORT_LINUX_HPP

#include "../include/bb_core.hpp"
#include <memory>
#include <string>

namespace bb {

/// Opens `libusb-1.0` async bulk transport on `0x1A86:0xFE0C` Interface 1 (detaching `cdc_acm` automatically),
/// falling back to POSIX raw `/dev/ttyACM*` when `ttyOverride` is supplied or `libusb` cannot claim the device.
std::unique_ptr<BBTransport> openLinuxTransport(const std::string &ttyOverride = "");

} // namespace bb

#endif // BB_TRANSPORT_LINUX_HPP
