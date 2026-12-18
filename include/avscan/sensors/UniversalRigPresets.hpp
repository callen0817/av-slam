#pragma once

#include "avscan/sensors/SensorRigProfile.hpp"
#include "avscan/slam/SensorAgnosticSlamEngine.hpp"
#include <string>
#include <vector>

namespace avscan {
namespace sensors {

struct UniversalHardwareProfile {
    std::string profile_id;
    std::string display_name;
    std::string description;
    uint32_t expected_channels{slam::SENSOR_NONE};
    GenericSensorRigConfig rig_config{};
    bool supports_rtk_gps{true};
};

// Unified hardware preset catalog consolidating AV Scan (Jetson), AV Scanar, and AV iOS rigs
class UniversalRigCatalog {
public:
    static std::vector<UniversalHardwareProfile> allProfiles() {
        std::vector<UniversalHardwareProfile> list;

        // 1. AV ScanAR Stereo (Airy + Orbbec Gemini 336L Stereo RGB-D)
        {
            UniversalHardwareProfile p;
            p.profile_id = "scanar_v4_airy_336l";
            p.display_name = "AV ScanAR Stereo (Airy + Orbbec Gemini 336L)";
            p.description = "Hardhat / backpack / drone rig: 96-beam Airy LiDAR + 200Hz IMU + Gemini 336L Stereo RGB-D";
            p.expected_channels = slam::SENSOR_LIDAR | slam::SENSOR_DEPTH_CAMERA | slam::SENSOR_RGB_CAMERA | slam::SENSOR_IMU;
            p.rig_config = GenericSensorRigConfig::presetRoboSenseAiry();
            list.push_back(p);
        }
        // 2. AV ScanAR Stereo Dual RTK (Airy + 336L + Inertial Sense IMX-5 Dual RTK)
        {
            UniversalHardwareProfile p;
            p.profile_id = "scanar_stereo_dual_rtk";
            p.display_name = "AV ScanAR Stereo Dual RTK (Airy + 336L + IMX-5 Dual RTK)";
            p.description = "Geodetic hardhat/drone rig: Airy + 336L Stereo + Inertial Sense IMX-5 Dual RTK (Prio-1 IMU + cm RTK)";
            p.expected_channels = slam::SENSOR_LIDAR | slam::SENSOR_DEPTH_CAMERA | slam::SENSOR_RGB_CAMERA | slam::SENSOR_IMU | slam::SENSOR_GNSS_RTK;
            p.rig_config = GenericSensorRigConfig::presetRoboSenseAiry();
            list.push_back(p);
        }
        // 3. AV ScanAR (Airy + Monocular Camera)
        {
            UniversalHardwareProfile p;
            p.profile_id = "airy_monocular_cam";
            p.display_name = "AV ScanAR (Airy + Monocular Camera)";
            p.description = "Hardhat / backpack / drone rig: Airy LiDAR + IMU + Monocular RGB camera";
            p.expected_channels = slam::SENSOR_LIDAR | slam::SENSOR_RGB_CAMERA | slam::SENSOR_IMU;
            p.rig_config = GenericSensorRigConfig::presetRoboSenseAiry();
            list.push_back(p);
        }
        // 4. AV ScanAR Dual RTK (Airy + Monocular + Inertial Sense uINS-3 Dual RTK)
        {
            UniversalHardwareProfile p;
            p.profile_id = "scanar_dual_rtk";
            p.display_name = "AV ScanAR Dual RTK (Airy + Monocular + uINS-3 Dual RTK)";
            p.description = "Geodetic rig: Airy + Monocular RGB + Inertial Sense uINS-3 RUG-3 Dual RTK (Prio-1 IMU + cm RTK)";
            p.expected_channels = slam::SENSOR_LIDAR | slam::SENSOR_RGB_CAMERA | slam::SENSOR_IMU | slam::SENSOR_GNSS_RTK;
            p.rig_config = GenericSensorRigConfig::presetRoboSenseAiry();
            list.push_back(p);
        }
        // 5. AV ScanAR-RTK3 (Airy + 3x 185-deg ELP Fisheye @ +45 deg Upward Pitch, 120 deg Yaw + Dual RTK)
        {
            UniversalHardwareProfile p;
            p.profile_id = "scanar_rtk3_360";
            p.display_name = "AV ScanAR-RTK3 (Airy + 3x 185° ELP @ +45° + Dual RTK)";
            p.description = "360° hemispherical rig: Airy LiDAR + 3x 185° fisheye cameras pitched +45° up at 0°/+120°/-120° (r=72mm) + Dual RTK";
            p.expected_channels = slam::SENSOR_LIDAR | slam::SENSOR_RGB_CAMERA | slam::SENSOR_IMU | slam::SENSOR_GNSS_RTK;
            p.rig_config = GenericSensorRigConfig::presetRoboSenseAiry();
            list.push_back(p);
        }
        // 6. AV ScanAR M (Universal Mobile USB-C Mount: iOS / Android Phone & Tablet + Airy)
        {
            UniversalHardwareProfile p;
            p.profile_id = "ios_mounted_airy";
            p.display_name = "AV ScanAR M (iOS / Android Mobile USB-C Mount + Airy)";
            p.description = "Universal mobile mount: RoboSense Airy + Dual Front/Rear mobile cameras + onboard IMU";
            p.expected_channels = slam::SENSOR_LIDAR | slam::SENSOR_RGB_CAMERA | slam::SENSOR_IMU;
            p.rig_config = GenericSensorRigConfig::presetRoboSenseAiry();
            list.push_back(p);
        }
        // 4. RoboSense Airy Standalone (LiDAR + IMU)
        {
            UniversalHardwareProfile p;
            p.profile_id = "airy_standalone";
            p.display_name = "RoboSense Airy Standalone (LiDAR + IMU)";
            p.description = "LiDAR-inertial SLAM without camera";
            p.expected_channels = slam::SENSOR_LIDAR | slam::SENSOR_IMU;
            p.rig_config = GenericSensorRigConfig::presetRoboSenseAiry();
            list.push_back(p);
        }
        // 4. Livox Mid-360 (from AV Scan)
        {
            UniversalHardwareProfile p;
            p.profile_id = "livox_mid360_avscan";
            p.display_name = "Livox Mid-360 (LiDAR + IMU + Optional Camera)";
            p.description = "Non-repetitive hemispherical LiDAR supported in AV Scan";
            p.expected_channels = slam::SENSOR_LIDAR | slam::SENSOR_IMU;
            p.rig_config = GenericSensorRigConfig::presetLivoxMid360();
            list.push_back(p);
        }
        // 5. Ouster OS0 / OS1 (from AV Scan)
        {
            UniversalHardwareProfile p;
            p.profile_id = "ouster_os0_os1_avscan";
            p.display_name = "Ouster OS0 / OS1 (Multi-Beam LiDAR + IMU)";
            p.description = "High-channel spinning LiDAR supported in AV Scan";
            p.expected_channels = slam::SENSOR_LIDAR | slam::SENSOR_IMU;
            p.rig_config = GenericSensorRigConfig::presetOusterOs0();
            list.push_back(p);
        }
        // 6. Orbbec Gemini 336L Standalone (Stereo Depth + RGB + IMU)
        {
            UniversalHardwareProfile p;
            p.profile_id = "orbbec_gemini_336l_standalone";
            p.display_name = "Orbbec Gemini 336L Standalone (RGB-D + IMU)";
            p.description = "Camera-only stereo depth SLAM with no external LiDAR required";
            p.expected_channels = slam::SENSOR_DEPTH_CAMERA | slam::SENSOR_RGB_CAMERA | slam::SENSOR_IMU;
            p.rig_config = GenericSensorRigConfig::presetAppleArkitDepth();
            p.rig_config.rig_id = "orbbec_gemini_336l";
            p.rig_config.display_name = "Orbbec Gemini 336L Stereo RGB-D";
            list.push_back(p);
        }
        // 7. VITURE Luma Ultra XR Glasses (Audited Factory EEPROM: 1080p RGB + 0.133m Stereo + 775Hz IMU)
        {
            UniversalHardwareProfile p;
            p.profile_id = "viture_luma_ultra_xr";
            p.display_name = "VITURE Luma Ultra XR Glasses (RGB + Stereo Depth + 775Hz IMU)";
            p.description = "Hands-free XR glasses SLAM (VID 35CA:1104, 133mm stereo baseline, 775Hz IMU, OpenGL->FLU)";
            p.expected_channels = slam::SENSOR_DEPTH_CAMERA | slam::SENSOR_RGB_CAMERA | slam::SENSOR_IMU;
            p.rig_config = GenericSensorRigConfig::presetAppleArkitDepth();
            p.rig_config.rig_id = "viture_luma_ultra";
            p.rig_config.display_name = "VITURE Luma Ultra XR Glasses";
            p.rig_config.has_integrated_imu = true;
            p.rig_config.T_imu_lidar = math::SE3d::Identity();
            list.push_back(p);
        }
        // 8. Monocular Camera Standalone (replaces LingBot in AV Scan)
        {
            UniversalHardwareProfile p;
            p.profile_id = "monocular_camera_standalone";
            p.display_name = "Monocular Camera Standalone (UVC / iOS + CoreML/ONNX Depth)";
            p.description = "Single RGB camera SLAM (replaces standalone monocular pipelines)";
            p.expected_channels = slam::SENSOR_RGB_CAMERA;
            p.rig_config = GenericSensorRigConfig::presetAppleArkitDepth();
            p.rig_config.rig_id = "monocular_rgb";
            p.rig_config.has_integrated_imu = false;
            list.push_back(p);
        }
        // 9. RTK-GNSS + Multi-Sensor Outdoor Rig
        {
            UniversalHardwareProfile p;
            p.profile_id = "outdoor_rtk_multisensor";
            p.display_name = "Outdoor Geodetic Rig (LiDAR/Camera + IMU + RTK-GPS)";
            p.description = "Cm-grade georeferenced outdoor SLAM with NMEA-0183 / UBX RTK fusion";
            p.expected_channels = slam::SENSOR_LIDAR | slam::SENSOR_RGB_CAMERA | slam::SENSOR_IMU | slam::SENSOR_GNSS_RTK;
            p.rig_config = GenericSensorRigConfig::presetRoboSenseAiry();
            list.push_back(p);
        }
        // 10. Intel RealSense D435i / D455 (Global-Shutter Stereo + BMI055 IMU)
        {
            UniversalHardwareProfile p;
            p.profile_id = "intel_realsense_d455";
            p.display_name = "Intel RealSense D435i / D455 (Stereo Depth + IMU)";
            p.description = "50-95mm global-shutter IR stereo + 1/z^2 depth-weighted PnP + BMI055 IMU";
            p.expected_channels = slam::SENSOR_DEPTH_CAMERA | slam::SENSOR_RGB_CAMERA | slam::SENSOR_IMU;
            p.rig_config = GenericSensorRigConfig::presetAppleArkitDepth();
            p.rig_config.rig_id = "intel_realsense_d455";
            p.rig_config.noise.max_valid_range_m = 6.0;
            list.push_back(p);
        }
        // 11. Luxonis OAK-D / OAK-D Pro (75mm Global-Shutter Stereo + BNO086 IMU)
        {
            UniversalHardwareProfile p;
            p.profile_id = "luxonis_oak_d_stereo";
            p.display_name = "Luxonis OAK-D / OAK-D Pro (Stereo Depth + IMU)";
            p.description = "75mm global-shutter stereo + low-blur VIO shutter + 1/z^2 weighted PnP";
            p.expected_channels = slam::SENSOR_DEPTH_CAMERA | slam::SENSOR_RGB_CAMERA | slam::SENSOR_IMU;
            p.rig_config = GenericSensorRigConfig::presetAppleArkitDepth();
            p.rig_config.rig_id = "luxonis_oak_d_stereo";
            p.rig_config.noise.max_valid_range_m = 8.0;
            list.push_back(p);
        }
        // 12. Teledyne FLIR Bumblebee X / XB3 (Industrial Stereo)
        {
            UniversalHardwareProfile p;
            p.profile_id = "flir_bumblebee_stereo";
            p.display_name = "FLIR Bumblebee X / XB3 (120-240mm Industrial Stereo)";
            p.description = "Long-baseline global-shutter stereo with 1/z^2 variance-weighted PnP";
            p.expected_channels = slam::SENSOR_DEPTH_CAMERA | slam::SENSOR_RGB_CAMERA;
            p.rig_config = GenericSensorRigConfig::presetAppleArkitDepth();
            p.rig_config.rig_id = "flir_bumblebee_stereo";
            p.rig_config.has_integrated_imu = false;
            p.rig_config.noise.max_valid_range_m = 15.0;
            list.push_back(p);
        }
        // 13. Teledyne FLIR Ladybug5+ / Ladybug6 (6-Cam 360 Spherical + Optional LiDAR)
        {
            UniversalHardwareProfile p;
            p.profile_id = "flir_ladybug_360";
            p.display_name = "FLIR Ladybug5+ / Ladybug6 (6-Cam 360° + Optional LiDAR)";
            p.description = "Finite-radius parallax-free 6-cam 360° stitching, Z-buffered LiDAR color & 360° PnP";
            p.expected_channels = slam::SENSOR_RGB_CAMERA | slam::SENSOR_LIDAR | slam::SENSOR_IMU;
            p.rig_config = GenericSensorRigConfig::presetRoboSenseAiry();
            p.rig_config.rig_id = "flir_ladybug_360";
            list.push_back(p);
        }
        // 14. DreamVu PAL / Alia 360 / Alia 360 3D (Omnidirectional Stereo)
        {
            UniversalHardwareProfile p;
            p.profile_id = "dreamvu_alia_360";
            p.display_name = "DreamVu PAL / Alia 360 / 360 3D (Omni Stereo + IMU)";
            p.description = "360°x110° omnidirectional global-shutter stereo depth + unified 360° bearing-ray PnP";
            p.expected_channels = slam::SENSOR_DEPTH_CAMERA | slam::SENSOR_RGB_CAMERA | slam::SENSOR_IMU;
            p.rig_config = GenericSensorRigConfig::presetAppleArkitDepth();
            p.rig_config.rig_id = "dreamvu_alia_360";
            p.rig_config.noise.max_valid_range_m = 12.0;
            list.push_back(p);
        }
        // 15. NCTech iSTAR (4-Lens 360 HDR + LiDAR Colorizer)
        {
            UniversalHardwareProfile p;
            p.profile_id = "nctech_istar_360";
            p.display_name = "NCTech iSTAR (4-Lens 360° HDR + LiDAR Colorizer)";
            p.description = "Gain-equalized 4-lens 360° HDR panos + occlusion-culled best-angle LiDAR colorization";
            p.expected_channels = slam::SENSOR_RGB_CAMERA | slam::SENSOR_LIDAR;
            p.rig_config = GenericSensorRigConfig::presetRoboSenseAiry();
            p.rig_config.rig_id = "nctech_istar_360";
            list.push_back(p);
        }
        // 16. Humaneyes Vuze+ (8-Lens 360 Stereoscopic Rig)
        {
            UniversalHardwareProfile p;
            p.profile_id = "vuze_plus_360";
            p.display_name = "Vuze+ (8-Lens 360° 3D Stereoscopic Rig)";
            p.description = "4 stereo pairs around 360° with unified opposite-hemisphere bearing-ray PnP";
            p.expected_channels = slam::SENSOR_RGB_CAMERA | slam::SENSOR_DEPTH_CAMERA;
            p.rig_config = GenericSensorRigConfig::presetAppleArkitDepth();
            p.rig_config.rig_id = "vuze_plus_360";
            p.rig_config.has_integrated_imu = false;
            p.rig_config.noise.max_valid_range_m = 10.0;
            list.push_back(p);
        }
        return list;
    }
};

}  // namespace sensors
}  // namespace avscan
