#pragma once

#include "avscan/backend/PoseGraphOptimizer.hpp"
#include "avscan/core/Types.hpp"
#include <array>
#include <cstdint>
#include <functional>
#include <vector>

namespace avscan {
namespace backend {

// ============================================================================
// VisualPlaceRecognizer — 100% Proprietary Clean-Room Visual Loop Closure
// & Post-Scan On-Device Dense Multi-View Monocular Refiner
// ============================================================================
// Artificial Vision Inc. — Zero GPL, Zero External BoW/ORB/SLAM Dependencies.
// Works seamlessly on Pinhole (Brown-Conrady) and Fisheye (Kannala-Brandt) cameras.

struct VisualKeyframeDescriptor {
    static constexpr int kGridW = 16;
    static constexpr int kGridH = 12;
    static constexpr int kPatchDim = kGridW * kGridH;  // 192 floats
    static constexpr int kHogCellsX = 4;
    static constexpr int kHogCellsY = 3;
    static constexpr int kHogBins = 8;
    static constexpr int kHogDim = kHogCellsX * kHogCellsY * kHogBins;  // 96 floats

    uint64_t keyframe_id{0};
    double timestamp_sec{0.0};
    std::array<float, kPatchDim> norm_patch{};  // Illumination-normalized intensity grid
    std::array<float, kHogDim> hog_hist{};      // Architectural gradient-orientation histogram
    bool valid{false};
};

struct VisualLoopMatch {
    uint64_t target_kf_id{0};
    uint64_t query_kf_id{0};
    math::SE3d T_target_query{math::SE3d::Identity()};
    double descriptor_similarity{0.0};
    size_t inlier_count{0};
    double inlier_ratio{0.0};
    double mean_reproj_px{1e9};
    bool verified{false};
};

struct SavedMonoKeyframeRef {
    uint64_t keyframe_id{0};
    double timestamp_sec{0.0};
    math::SE3d T_world_kf{math::SE3d::Identity()};
    core::RgbFrame rgb;  // Downsampled <= 640px RGB + Gray + Intrinsics
};

struct MonoPostScanRefineConfig {
    bool enable_visual_loop_closure{true};
    bool enable_dense_mvs_rebuild{true};
    size_t min_loop_kf_gap{8};
    double min_loop_traveled_dist_m{2.0};
    double min_descriptor_similarity{0.72};
    size_t min_pnp_inliers{16};
    double max_pnp_reproj_px{2.6};
    int pgo_iterations{40};

    // High-Res On-Device MVS settings (clean, sharp, memory-bounded)
    int mvs_target_width{240};
    int mvs_num_depth_planes{36};
    double mvs_min_depth_m{0.25};
    double mvs_max_depth_m{7.5};
    size_t mvs_max_source_views{4};
    size_t mvs_max_output_points_per_kf{16000};
};

struct MonoPostScanRefineReport {
    size_t keyframes_processed{0};
    size_t loop_candidates_tested{0};
    size_t visual_loops_verified{0};
    double max_pose_correction_m{0.0};
    size_t mvs_keyframes_rebuilt{0};
    size_t mvs_total_points_generated{0};
    double elapsed_ms{0.0};
};

class VisualPlaceRecognizer {
public:
    VisualPlaceRecognizer() = default;

    // Downsamples an RgbFrame to <= max_width (scaling intrinsics proportionally) for compact RAM-safe
    // keyframe storage (~250 KB/keyframe) during monocular scanning and post-scan dense MVS refinement.
    static core::RgbFrame downsampleRgbKeyframe(const core::RgbFrame& src, int max_width = 320);

    // Computes a compact (~1.15 KB), illumination-invariant visual descriptor for a keyframe.
    static VisualKeyframeDescriptor computeDescriptor(uint64_t keyframe_id,
                                                      const core::RgbFrame& rgb);

    // Computes yaw-tolerant similarity in [-1, 1] between two visual keyframe descriptors.
    static double computeSimilarity(const VisualKeyframeDescriptor& a,
                                    const VisualKeyframeDescriptor& b);

    // Geometrically verifies a visual loop closure candidate (target -> query) using
    // 4-level forward-backward pyramidal LK tracking + 6-DOF Huber-IRLS Bearing-Ray PnP.
    static VisualLoopMatch verifyVisualLoop(
        uint64_t target_kf_id,
        const core::RgbFrame& target_rgb,
        const std::vector<core::LidarPointXYZIRT>& target_local_points,
        uint64_t query_kf_id,
        const core::RgbFrame& query_rgb,
        const math::SE3d& T_target_query_prior,
        size_t min_inliers = 16,
        double max_reproj_px = 2.6);

    // Full on-device post-scan monocular refinement pipeline:
    //  1) All-pairs visual place recognition + 6-DOF PnP loop closure -> PoseGraphOptimizer
    //  2) High-res AvDenseMonoMvs rebuild across saved keyframes using globally refined poses
    using SubmapPointsLoaderFn = std::function<bool(uint64_t keyframe_id,
                                                    std::vector<core::LidarPointXYZIRT>& out_local_pts)>;
    using SubmapPointsUpdaterFn = std::function<void(uint64_t keyframe_id,
                                                     const math::SE3d& refined_T_world_kf,
                                                     const std::vector<core::LidarPointXYZIRT>& new_local_pts)>;

    static MonoPostScanRefineReport refineMonocularSession(
        PoseGraphOptimizer& pose_graph,
        std::vector<SavedMonoKeyframeRef>& keyframes,
        const SubmapPointsLoaderFn& load_local_points,
        const SubmapPointsUpdaterFn& update_submap_points,
        const MonoPostScanRefineConfig& config = MonoPostScanRefineConfig{});

    // Incremental online database for live visual loop closure queries
    void clear();
    void addKeyframe(const VisualKeyframeDescriptor& desc);
    std::vector<std::pair<uint64_t, double>> queryTopCandidates(
        const VisualKeyframeDescriptor& query,
        size_t min_index_gap = 12,
        size_t max_candidates = 3,
        double min_similarity = 0.74) const;
    size_t size() const { return database_.size(); }

private:
    std::vector<VisualKeyframeDescriptor> database_;
};

}  // namespace backend
}  // namespace avscan
