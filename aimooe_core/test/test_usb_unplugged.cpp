// The Aimooe SDK crashed the node (segfault in libusb_kernel_driver_active) whenever it tried
// to open the camera over USB while the camera was not plugged in: on connect, and inside a
// frame read, where the SDK reconnects by itself after a failed USB read.
//
// This test pretends the camera is unplugged without touching any hardware: it defines the one
// libusb call the SDK uses to find the camera (this executable is linked with ENABLE_EXPORTS,
// so its definition is the one the SDK calls), and that call reports "no such device".

#include <gtest/gtest.h>

#include <cstdint>
#include <filesystem>
#include <fstream>
#include <string>

#include "aimooe_core/aimooe_tracker.hpp"
#include "aimooe_core/AimPositionAPI.h"

extern "C" void* libusb_open_device_with_vid_pid(void* /*ctx*/, uint16_t /*vid*/, uint16_t /*pid*/)
{
    return nullptr;   // Camera not plugged in
}

// Scenario A: start (or reconnect) with the USB camera absent
TEST(UsbUnplugged, ConnectFailsWithoutCrashing)
{
    aimooe_core::AimooeTracker tracker;
    const auto code = tracker.connect(aimooe_core::ConnectionInterface::USB);
    EXPECT_NE(code, aimooe_core::ReturnCode::OK);
}

// Scenario B: a USB frame read fails (cable pulled while tracking); the SDK then reopens the
// device by itself inside Aim_GetMarkerAndStatusFromHardware, which must fail without crashing
TEST(UsbUnplugged, FrameReadFailsWithoutCrashing)
{
    AimHandle handle = nullptr;
    ASSERT_EQ(Aim_API_Initial(handle), AIMOOE_OK);
    T_AIMPOS_DATAPARA para{};
    EXPECT_NE(Aim_ConnectDevice(handle, I_USB, para), AIMOOE_OK);

    T_MarkerInfo markers{};
    T_AimPosStatusInfo status{};
    EXPECT_NE(Aim_GetMarkerAndStatusFromHardware(handle, I_USB, markers, status), AIMOOE_OK);
    Aim_API_Close(handle);
}

// The presence check the node runs before connecting over USB
class UsbPresence : public ::testing::Test
{
protected:
    void SetUp() override
    {
        root_ = std::filesystem::temp_directory_path() /
            ("aimooe_usb_test_" + std::to_string(::testing::UnitTest::GetInstance()->random_seed()) + "_" +
             ::testing::UnitTest::GetInstance()->current_test_info()->name());
        std::filesystem::remove_all(root_);
        std::filesystem::create_directories(root_);
        add_device("usb1", "1d6b", "0002");   // A root hub (no camera)
    }
    void TearDown() override { std::filesystem::remove_all(root_); }

    void add_device(const std::string& name, const std::string& vid, const std::string& pid)
    {
        const auto dir = root_ / name;
        std::filesystem::create_directories(dir);
        std::ofstream(dir / "idVendor") << vid << "\n";   // sysfs files end with a newline
        std::ofstream(dir / "idProduct") << pid << "\n";
    }

    std::filesystem::path root_;
};

TEST_F(UsbPresence, CameraAbsent)
{
    EXPECT_FALSE(aimooe_core::usb_camera_present(root_.string()));
}

TEST_F(UsbPresence, CameraPresent)
{
    add_device("7-1", "0d7d", "0100");
    EXPECT_TRUE(aimooe_core::usb_camera_present(root_.string()));
}

TEST_F(UsbPresence, OtherDeviceSameVendor)
{
    add_device("7-2", "0d7d", "0200");
    EXPECT_FALSE(aimooe_core::usb_camera_present(root_.string()));
}

TEST_F(UsbPresence, MissingSysfsRoot)
{
    EXPECT_FALSE(aimooe_core::usb_camera_present((root_ / "does_not_exist").string()));
}
