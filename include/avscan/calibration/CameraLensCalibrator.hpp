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

// Clean-room universal camera lens auto-detector & calibration store.
// Automatically detects circular vignetted lens borders (fisheye / wide-angle barrels) on ANY camera
// without assuming 180 deg, and persists per-camera calibrated intrinsics & distortion by key + resolution.
class CameraLensCalibrator {
public:
    // Inspect a grayscale frame to detect circular lens-barrel vignetting and auto-configure
    // valid_circle_radius_px + lens_model + focal length if circular lens border is present.
    static LensAutoDetectResult detectCircularMaskAndLens(const std::vector<uint8_t>& gray,
                                                          int width,
                                                          int height,
                                                          core::CameraIntrinsics& io_intrinsics);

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
