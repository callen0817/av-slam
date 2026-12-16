#pragma once

#include "avscan/core/Types.hpp"
#include <string>
#include <vector>

namespace avscan {
namespace calibration {

struct LensAutoDetectResult {
    bool circular_lens_detected{false};
    core::LensModel detected_model{core::LensModel::PINHOLE_RADTAN};
    double circle_cx{0.0};
    double circle_cy{0.0};
    double circle_radius_px{0.0};
    double estimated_fx{0.0};
    double estimated_fy{0.0};
    double center_luma{0.0};
    double corner_luma{0.0};
};

struct MultiCamExtrinsicEstimate {
    size_t cam_index{0};
    double roll_deg{0.0};
    double pitch_deg{0.0};   // FLU pitch: -45.0 = pitched +45 deg upward (ScanAR-RTK3!)
    double yaw_deg{0.0};     // FLU yaw: 0 = Front, +120 = Rear-Left, -120 = Rear-Right
    double tx_m{0.0};
    double ty_m{0.0};
    double tz_m{0.0};
    double overlap_zncc{0.0};
    bool valid{false};
};

// Clean-room universal camera lens auto-detector & calibration store.
// Automatically detects circular vignetted lens borders (fisheye / wide-angle barrels) on ANY camera
// without assuming 180 deg, auto-calibrates overlapping multi-camera rig angles from live streams,
// and persists per-camera calibrated intrinsics & distortion by key + resolution.
class CameraLensCalibrator {
public:
    // Inspect a grayscale frame to detect circular lens-barrel vignetting and auto-configure
    // valid_circle_radius_px + lens_model + focal length if circular lens border is present.
    static LensAutoDetectResult detectCircularMaskAndLens(const std::vector<uint8_t>& gray,
                                                          int width,
                                                          int height,
                                                          core::CameraIntrinsics& io_intrinsics);

    // Automatically determines relative (Roll, Pitch, Yaw) and physical slot ordering (Front / Left / Right)
    // across 2..6 overlapping cameras directly from live frames via spherical ZNCC correlation!
    // Works for both ScanAR-RTK3 (+45 deg pitched 3x 185-deg fisheye) and general 360 horizontal rigs.
    static bool autoCalibrateMultiCamAngles(const std::vector<core::RgbFrame>& cam_frames,
                                            std::vector<MultiCamExtrinsicEstimate>& out_estimates,
                                            bool prefer_scanar_rtk3_45deg = true);

    // Save & load calibrated intrinsics/distortion per camera identifier (e.g. "32E4_4802_1280x720")
    static bool saveCalibration(const std::string& calib_dir,
                                const std::string& camera_key,
                                const core::CameraIntrinsics& intrinsics);

    static bool loadCalibration(const std::string& calib_dir,
                                const std::string& camera_key,
                                int expected_width,
                                int expected_height,
                                core::CameraIntrinsics& out_intrinsics);
};

}  // namespace calibration
}  // namespace avscan
