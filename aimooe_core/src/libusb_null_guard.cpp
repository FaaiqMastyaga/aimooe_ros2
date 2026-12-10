// Keeps the Aimooe SDK from crashing the process when the camera is not plugged in over USB.
//
// The SDK (libAimPosition.so, closed source) opens the camera in AimPosFunc::usb_connect():
//
//     handle = libusb_open_device_with_vid_pid(ctx, 0x0d7d, 0x0100);
//     if (handle == NULL) cout << "...";        // prints an error but carries on
//     libusb_kernel_driver_active(handle, 0);   // NULL handle: segfault at address 0x40
//     if (libusb_claim_interface(handle, 0) < 0) {
//         libusb_exit(*ctx_ptr);                 // ctx_ptr is NULL here: segfault at address 0
//         return 1;
//     }
//     ... USBRead() / USBReadConfigureData()     // these check for a NULL handle and fail
//
// It runs on Aim_ConnectDevice(I_USB), and also inside Aim_GetMarkerAndStatusFromHardware when a
// USB read fails (the SDK then reopens the device by itself), so pulling the cable while
// tracking crashed the node as well.
//
// This library is loaded before libusb, so the SDK's calls to these two functions land here.
// With a NULL handle they answer so that usb_connect() reaches its own NULL-checked reads and
// returns an error instead of crashing: "no kernel driver" and "interface claimed". (Reporting
// the claim as failed would take the SDK into its libusb_exit(*NULL) branch, which also crashes.)
// Any other call goes straight to the real libusb.
//
// Verified against libAimPosition.so BuildID 17f1f6928f299e4ef3c533d2345430f3c34570f9 by
// test/test_usb_unplugged.cpp. Recheck it when the SDK is updated.

#include <dlfcn.h>

#include <cstdio>

namespace
{

using HandleIntFn = int (*)(void*, int);

HandleIntFn real_function(const char* name)
{
    // The next definition after this library in the lookup order: libusb's own
    auto fn = reinterpret_cast<HandleIntFn>(dlsym(RTLD_NEXT, name));
    if (fn == nullptr) {
        std::fprintf(stderr, "[aimooe_core] cannot find libusb's %s: %s\n", name, dlerror());
    }
    return fn;
}

constexpr int kLibusbErrorNoDevice = -4;   // LIBUSB_ERROR_NO_DEVICE

}  // namespace

extern "C" {

__attribute__((visibility("default")))
int libusb_kernel_driver_active(void* dev_handle, int interface_number)
{
    if (dev_handle == nullptr) {
        return 0;   // "No kernel driver": the SDK then skips libusb_detach_kernel_driver
    }
    static const HandleIntFn real = real_function("libusb_kernel_driver_active");
    return real != nullptr ? real(dev_handle, interface_number) : kLibusbErrorNoDevice;
}

__attribute__((visibility("default")))
int libusb_claim_interface(void* dev_handle, int interface_number)
{
    if (dev_handle == nullptr) {
        return 0;   // See above: an error here sends the SDK into a second NULL dereference
    }
    static const HandleIntFn real = real_function("libusb_claim_interface");
    return real != nullptr ? real(dev_handle, interface_number) : kLibusbErrorNoDevice;
}

}  // extern "C"
