#pragma once

#include "avscan/core/Types.hpp"
#include <cstddef>
#include <vector>

namespace avscan {
namespace slam {

// Reference view passed into proprietary AV-SLAM Multi-View Plane-Sweep Stereo (AvDenseMonoMvs)
struct MvsKeyframeView {
    const core::RgbFrame* rgb{nullptr};
    math::SE3d T_world_body{math::SE3d::Identity()};  // Camera/body pose in AV-SLAM FLU (+X fwd, +Y left, +Z up)
};

struct DenseMonoMvsConfig {
    int target_width{160};                // Cache-hot working width (~160x120 = 19.2k px, ~6-12 ms on M1/x64)
    int num_depth_planes{28};             // Uniform inverse-depth plane sweep bins
    double min_depth_m{0.30};             // Near plane (m)
    double max_depth_m{6.50};             // Far plane (m)
    double min_baseline_m{0.05};          // Minimum translation baseline to neighbor keyframe
    double max_baseline_m{2.20};          // Maximum translation baseline to neighbor keyframe
    double max_rel_rot_deg{42.0};         // Maximum relative camera rotation to neighbor keyframe
    int max_source_views{3};              // Multi-view ZNCC aggregation across top-K parallax views
    float min_patch_std{4.0f};            // Minimum 3x3 patch intensity std-dev (rejects flat zero-texture pixels)
    float min_zncc_score{0.70f};          // Minimum multi-view ZNCC correlation score [-1..1]
    float min_uniqueness_margin{0.035f};  // Best ZNCC must beat non-adjacent runner-up by this margin
    float min_epipolar_disp_px{1.25f};    // Minimum disparity (working-res px) for triangulation stability
    bool enable_bilateral_fill{true};     // Edge-preserving color-guided depth smoothing & local surface fill
    size_t max_output_points{14000};      // Output point cap per keyframe for balanced mobile/desktop budgets
};

struct DenseMonoMvsStats {
    int work_width{0};
    int work_height{0};
    int source_views_used{0};
    size_t textured_pixels{0};
    size_t raw_matched_pixels{0};
    size_t filtered_pixels{0};
    size_t output_points{0};
    double elapsed_ms{0.0};
};

// ============================================================================
// AvDenseMonoMvs — 100% First-Party Proprietary Clean-Room Multi-View Stereo
// ============================================================================
// Artificial Vision Inc. — Zero GPL, Zero OpenCV, Zero COLMAP, Zero Pretrained Weights.
// Reconstructs dense, full-color metric 3D point clouds from monocular RGB keyframes
// using multi-view inverse-depth plane-sweep ZNCC (exposure-invariant), parabolic
// sub-bin refinement, speckle rejection, and edge-preserving color-guided filtering.
class AvDenseMonoMvs {
public:
    static bool reconstructDenseFrame(
        const MvsKeyframeView& ref_view,
        const std::vector<MvsKeyframeView>& candidate_neighbors,
        std::vector<core::LidarPointXYZIRT>& out_body_points,
        const DenseMonoMvsConfig& config = DenseMonoMvsConfig{},
        DenseMonoMvsStats* out_stats = nullptr);
};

}  // namespace slam
}  // namespace avscan
