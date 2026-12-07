#pragma once

#include "avscan/core/Types.hpp"
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace avscan {
namespace core {

// Platform scoping for device menus:
// Each native app shows ONLY its own platform's host devices PLUS UNIVERSAL_SCANAR_RIG
// (ScanAR, ScanAR M, ScanAR Stereo, ScanAR Dual RTK uINS-3, ScanAR Stereo Dual RTK IMX-5).
enum class DeviceTargetPlatform : uint8_t {
    UNIVERSAL_SCANAR_RIG = 0,  // Shown on ALL platforms (iOS, Android, visionOS, Windows, Linux)
    IOS                  = 1,  // Shown ONLY on iOS / iPadOS app
    ANDROID              = 2,  // Shown ONLY on Android / Android XR app
    VISION_OS            = 3,  // Shown ONLY on visionOS app
    DESKTOP_GENERIC      = 4   // Shown ONLY on Windows / Linux Desktop app (no PC model clutter)
};

enum class DeviceFormFactor {
    IPAD_10TH_GEN,              // iPad 10th Gen (A2696 / 10.9" USB-C)
    IPAD_11TH_GEN,              // iPad (A16 / 11th Gen)
    IPAD_AIR_4TH_GEN,           // iPad Air 4th Gen (10.9" USB-C)
    IPAD_AIR_5TH_GEN,           // iPad Air 5th Gen (M1 / 10.9" USB-C)
    IPAD_AIR_11_M2,             // iPad Air 11" (M2/M3 / USB-C)
    IPAD_AIR_13_M2,             // iPad Air 13" (M2/M3 / USB-C)
    IPAD_PRO_11_M4,             // iPad Pro 11" (M2/M4 / USB-C LiDAR)
    IPAD_PRO_13_M4,             // iPad Pro 12.9"/13" (M2/M4 / USB-C LiDAR)
    IPAD_MINI_6TH_GEN,          // iPad mini 6th Gen / A17 Pro (8.3" USB-C)
    IPHONE_13_MINI,             // iPhone 13 mini
    IPHONE_14_BASE,             // iPhone 14 / 14 Plus
    IPHONE_14_PRO,              // iPhone 14 Pro (LiDAR)
    IPHONE_14_PRO_MAX,          // iPhone 14 Pro Max (LiDAR)
    IPHONE_15_BASE,             // iPhone 15 / 15 Plus (USB-C)
    IPHONE_15_PRO,              // iPhone 15 Pro (USB-C LiDAR)
    IPHONE_15_PRO_MAX,          // iPhone 15 Pro Max (USB-C LiDAR)
    IPHONE_16_BASE,             // iPhone 16 / 16 Plus (USB-C)
    IPHONE_16_PRO,              // iPhone 16 Pro (USB-C LiDAR)
    IPHONE_16_PRO_MAX,          // iPhone 16 Pro Max (USB-C LiDAR)
    IPHONE_16E_SE,              // iPhone 16e / SE
    IPHONE_17_BASE,             // iPhone 17 (USB-C)
    IPHONE_17_AIR,              // iPhone 17 Air (USB-C)
    IPHONE_17_PRO,              // iPhone 17 Pro (USB-C LiDAR)
    IPHONE_17_PRO_MAX,          // iPhone 17 Pro Max (USB-C LiDAR)
    // Universal AV ScanAR External Hardware Rigs (available on EVERY platform)
    SCANAR_MONO_EXTERNAL,       // AV ScanAR (Airy 45° + Global Shutter Monocular USB)
    SCANAR_M_MOBILE,            // AV ScanAR M (Universal Mobile USB-C / Clamp Mount + Airy)
    SCANAR_V4_EXTERNAL,         // AV ScanAR Stereo (Airy 45° + Orbbec Gemini 336L Stereo RGB-D)
    SCANAR_DUAL_RTK_UINS3,      // AV ScanAR Dual RTK (Airy 45° + Monocular + Inertial Sense uINS-3 Dual RTK)
    SCANAR_STEREO_DUAL_RTK_IMX5,// AV ScanAR Stereo Dual RTK (Airy 45° + Gemini 336L + Inertial Sense IMX-5 / IG-2 Dual RTK)
    // Android Host Devices (shown ONLY on Android app)
    ANDROID_GALAXY_S,
    ANDROID_GALAXY_S_PLUS,
    ANDROID_GALAXY_S_ULTRA,
    ANDROID_GALAXY_Z_FOLD,
    ANDROID_GALAXY_TAB_S,
    ANDROID_GALAXY_TAB_ULTRA,
    ANDROID_PIXEL_BASE,
    ANDROID_PIXEL_PRO,
    ANDROID_PIXEL_FOLD,
    ANDROID_PIXEL_TABLET,
    ANDROID_ONEPLUS_FLAGSHIP,
    ANDROID_GENERIC_PHONE,
    ANDROID_GENERIC_TABLET,
    // visionOS Host Device (shown ONLY on visionOS app)
    APPLE_VISION_PRO,
    // Generic Windows / Linux PC Host (shown ONLY on Desktop app)
    DESKTOP_GENERIC_PC,
    CUSTOM_MOUNT
};

struct DeviceMountProfile {
    std::string profile_id{"ipad_10th_gen_airy_rigid"};
    std::string display_name{"iPad 10th Gen + RoboSense Airy"};
    std::string short_label{"iPad 10th Gen (A2696)"};
    std::string device_model{"iPad13,18"};
    DeviceTargetPlatform target_platform{DeviceTargetPlatform::IOS};
    std::string family_group{"iPad"};           // Level 1: "AV ScanAR Rigs", "iPhone", "iPad", "Samsung Galaxy", "Google Pixel", etc.
    std::string series_group{"iPad (Regular)"}; // Level 2: "Regular / Plus", "Pro", "Pro Max", "Air / Mini / SE", "iPad Air", "iPad Pro", etc.
    DeviceFormFactor form_factor{DeviceFormFactor::IPAD_10TH_GEN};
    bool is_phone{false};
    bool has_native_lidar{false};
    bool uses_external_usb_camera{false};  // True when RGB comes from external USB-C UVC camera (never built-in cam)
    std::string preferred_usb_camera_name{}; // Substring hint for external UVC discovery (e.g. "Orbbec", "Global Shutter")

    // Multi-sensor / Dual-RTK rig metadata & audited CAD/FAST-Calib/Kalibr extrinsics
    bool is_scanar_rig{false};
    bool has_stereo_depth{false};
    double stereo_baseline_m{0.0};
    bool has_dual_rtk{false};
    std::string rtk_imu_model{};            // e.g. "uINS-3" or "IMX-5"
    uint16_t default_rtk_udp_port{0};       // 7790 (uINS-3) / 7791 (IMX-5)
    math::SE3d T_rtk_imu_lidar{math::SE3d::Identity()}; // p_rtk_imu = T_rtk_imu_lidar * p_lidar (FAST-Calib audited)
    math::SE3d T_cam_rtk_imu{math::SE3d::Identity()};   // p_cam0    = T_cam_rtk_imu   * p_rtk_imu (Kalibr measured)
    bool rtk_extrinsics_verified{false};

    // Physical dimensions & offsets
    double screen_diagonal_inches{10.9};
    double chassis_width_m{0.2486};
    double chassis_height_m{0.1795};
    double chassis_thickness_m{0.0070};

    // Camera placement relative to USB-C port center [x: right, y: up, z: out from screen]
    math::Vec3d camera_offset_from_usbc_m{-0.098, 0.082, 0.005};

    // Mechanical CAD / Audited Rigid Extrinsic: Camera Optical Frame <- RoboSense Airy LiDAR Base
    // T_cam_lidar transforms points from Airy LiDAR frame into Camera optical frame
    math::SE3d T_cam_lidar{math::SE3d::Identity()};

    // Fine temporal offset (sec): t_lidar = t_camera + camera_time_offset_sec
    double camera_time_offset_sec{0.008};

    // Default camera intrinsics for this device model
    CameraIntrinsics default_intrinsics{};

    // Factory / calibration status
    bool is_factory_calibrated{true};
    double calibration_confidence{0.92};
};

class DeviceProfileRegistry {
public:
    static DeviceProfileRegistry& instance();

    const std::vector<DeviceMountProfile>& allProfiles() const { return profiles_; }

    // Platform-scoped queries: returns ONLY UNIVERSAL_SCANAR_RIG + profiles matching host_platform!
    std::vector<DeviceMountProfile> profilesForPlatform(DeviceTargetPlatform host_platform) const;
    std::vector<DeviceMountProfile> scanarRigProfiles() const;
    std::vector<std::string> familiesForPlatform(DeviceTargetPlatform host_platform,
                                                 bool include_scanar_rigs = true) const;
    std::vector<std::string> seriesForFamily(DeviceTargetPlatform host_platform,
                                             const std::string& family) const;
    std::vector<DeviceMountProfile> profilesForSeries(DeviceTargetPlatform host_platform,
                                                      const std::string& family,
                                                      const std::string& series) const;

    std::optional<DeviceMountProfile> getProfile(const std::string& profile_id) const;
    std::optional<DeviceMountProfile> getProfileForModel(const std::string& model_identifier) const;

    const DeviceMountProfile& activeProfile() const { return active_profile_; }
    bool setActiveProfile(const std::string& profile_id);

    // Creates an ExtrinsicCalibrationProfile from active device profile
    ExtrinsicCalibrationProfile activeExtrinsics() const;

private:
    DeviceProfileRegistry();
    std::vector<DeviceMountProfile> profiles_;
    DeviceMountProfile active_profile_;
};

}  // namespace core
}  // namespace avscan
