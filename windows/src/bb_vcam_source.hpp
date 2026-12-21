#ifndef BB_VCAM_SOURCE_HPP
#define BB_VCAM_SOURCE_HPP

#ifdef _WIN32

#include <windows.h>
#include <guiddef.h>

// {B8139410-4657-4430-8000-4255524E4252}
// Registered under HKCU\Software\Classes\CLSID\{B8139410-4657-4430-8000-4255524E4252}\InprocServer32
// for non-elevated Windows 11 MFCreateVirtualCamera (MFVirtualCameraAccess_CurrentUser).
inline constexpr wchar_t kBurningBridgeVCamClsidStr[] = L"{B8139410-4657-4430-8000-4255524E4252}";
inline constexpr GUID CLSID_BurningBridgeVCamSource = {
    0xb8139410, 0x4657, 0x4430, {0x80, 0x00, 0x42, 0x55, 0x52, 0x4e, 0x42, 0x52}};

#endif // _WIN32
#endif // BB_VCAM_SOURCE_HPP
