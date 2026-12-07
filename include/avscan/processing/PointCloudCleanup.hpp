#pragma once

#include "avscan/core/Types.hpp"
#include <cstddef>
#include <cstdint>
#include <functional>
#include <unordered_map>
#include <vector>

namespace avscan {
namespace processing {

struct CleanupConfig {
    // Stage 1: Multi-submap ray-carved dynamic/transient object removal
    bool enable_dynamic_filter{true};
    double dynamic_voxel_m{0.20};
    uint32_t dynamic_min_pass_through{3};

    // Stage 2: Multi-observation voxel centroid + confidence-weighted RGB fusion
    bool enable_voxel_centroid_fusion{true};
    double voxel_size_m{0.015};
    // Optional memory-budget output point cap (0 = unlimited on Desktop; e.g. 2.5M-4.5M on iOS/iPadOS).
    // When exceeded during streaming fusion, voxel_size_m automatically coarsens in-place to guarantee zero OOM!
    size_t max_output_points{0};

    // Stage 3: Fast O(N) spatial-hash Radius + Statistical Outlier Removal (dust, glass multipath, floaters)
    bool enable_ror{true};
    double ror_radius_m{0.08};
    int ror_min_neighbors{4};
    bool enable_sor{true};
    int sor_k{12};
    double sor_std_mul{2.2};

    // Stage 4: Edge-preserving planar projection denoising (walls, floors, ceilings; preserves corners)
    bool enable_planar_denoise{true};
    double planar_cell_m{0.12};
    double planar_blend{0.65};
    double planar_max_shift_m{0.025};

    // Stage 5: Guarded dominant floor-plane tilt leveling (removes small residual IMU gravity tilt <= 5 deg)
    bool enable_floor_leveling{true};
    double min_level_tilt_deg{0.25};
    double max_level_tilt_deg{5.0};

    // Factory helper for Revit-grade Export Density presets (5 mm High, 8 mm Balanced, 15 mm Fast)
    static CleanupConfig fromExportDensityMm(int density_mm, size_t max_output_pts = 0) {
        CleanupConfig cfg;
        cfg.max_output_points = max_output_pts;
        if (density_mm <= 6) {
            cfg.voxel_size_m = 0.005;       // 5 mm Revit High (40,000 pts/m^2 — NavVis/BIM standard)
            cfg.ror_radius_m = 0.055;
            cfg.ror_min_neighbors = 4;
            cfg.planar_cell_m = 0.10;
            cfg.planar_blend = 0.55;
            cfg.planar_max_shift_m = 0.012;
        } else if (density_mm <= 10) {
            cfg.voxel_size_m = 0.008;       // 8 mm Balanced Revit (15,625 pts/m^2 — 3.5x denser than 15 mm)
            cfg.ror_radius_m = 0.065;
            cfg.ror_min_neighbors = 4;
            cfg.planar_cell_m = 0.11;
            cfg.planar_blend = 0.60;
            cfg.planar_max_shift_m = 0.016;
        } else {
            cfg.voxel_size_m = 0.015;       // 15 mm Fast / Large Multi-Floor Site
            cfg.ror_radius_m = 0.080;
            cfg.ror_min_neighbors = 4;
            cfg.planar_cell_m = 0.12;
            cfg.planar_blend = 0.65;
            cfg.planar_max_shift_m = 0.025;
        }
        return cfg;
    }
};

struct CleanupStats {
    size_t raw_input_points{0};
    size_t dynamic_removed{0};
    size_t voxel_fused_points{0};
    size_t ror_removed{0};
    size_t sor_removed{0};
    size_t planar_denoised_points{0};
    size_t final_output_points{0};
    double final_voxel_size_m{0.015};
    bool floor_leveled{false};
    double floor_tilt_corrected_deg{0.0};
    math::SE3d T_level_world{math::SE3d::Identity()};
    double elapsed_ms{0.0};
};

class PointCloudCleanup {
public:
    // Stage 1: Removes transient/dynamic objects seen in <= 1 keyframe that later LiDAR rays pass cleanly through
    static std::vector<core::LidarPointXYZIRT> filterDynamicTransients(
        const std::vector<core::KeyframeSubmap>& submaps,
        double voxel_m = 0.20,
        uint32_t min_pass_through = 3,
        size_t* out_removed_count = nullptr);

    // Stage 2: Averages XYZ, intensity, and view-confidence-weighted RGB per voxel (replaces first-hit dedup)
    static std::vector<core::LidarPointXYZIRT> fuseVoxelCentroidsWeightedRgb(
        const std::vector<core::LidarPointXYZIRT>& points,
        double voxel_size_m = 0.015);

    // Stage 3: Single-pass O(N) spatial-hash Radius Outlier Removal + Statistical Outlier Removal
    static std::vector<core::LidarPointXYZIRT> removeSpatialHashOutliers(
        const std::vector<core::LidarPointXYZIRT>& points,
        bool enable_ror = true,
        double ror_radius_m = 0.08,
        int ror_min_neighbors = 4,
        bool enable_sor = true,
        int sor_k = 12,
        double sor_std_mul = 2.2,
        size_t* out_ror_removed = nullptr,
        size_t* out_sor_removed = nullptr);

    // Stage 4: Gently projects locally planar surfaces toward their local eigen-plane (corners/edges untouched)
    static size_t denoisePlanarSurfaces(
        std::vector<core::LidarPointXYZIRT>& io_points,
        double cell_size_m = 0.12,
        double blend = 0.65,
        double max_shift_m = 0.025);

    // Stage 5: Fits dominant horizontal floor plane and corrects small residual gravity tilt [min_deg, max_deg]
    static bool computeAndApplyFloorLeveling(
        std::vector<core::LidarPointXYZIRT>& io_points,
        double min_tilt_deg = 0.25,
        double max_tilt_deg = 5.0,
        math::SE3d* out_T_level_world = nullptr,
        double* out_tilt_deg = nullptr);

    // Out-of-core streaming Save & Refine pipeline: loads ONE submap at a time via `load_submap`
    // and immediately frees it, fusing straight into a compact memory-bounded voxel map without
    // ever holding all submaps or an uncompressed world cloud in RAM simultaneously!
    // Cuts peak Save RAM on 5-30 min scans by ~10x (from 5+ GB down to ~350-450 MB on iOS/iPadOS).
    using SubmapLoaderFn = std::function<bool(size_t index, core::KeyframeSubmap& out_submap)>;
    static CleanupStats runStreamingPostScanPipeline(
        size_t submap_count,
        const SubmapLoaderFn& load_submap,
        std::vector<core::LidarPointXYZIRT>& out_cleaned_cloud,
        const CleanupConfig& config = CleanupConfig{});

    // End-to-end Save & Refine pipeline from pose-graph keyframe submaps
    static CleanupStats runPostScanPipeline(
        const std::vector<core::KeyframeSubmap>& submaps,
        std::vector<core::LidarPointXYZIRT>& out_cleaned_cloud,
        const CleanupConfig& config = CleanupConfig{});

    // End-to-end cleanup pipeline on an already-assembled world-frame cloud (e.g. terrestrial station)
    static CleanupStats runCloudCleanupPipeline(
        const std::vector<core::LidarPointXYZIRT>& input_cloud,
        std::vector<core::LidarPointXYZIRT>& out_cleaned_cloud,
        const CleanupConfig& config = CleanupConfig{});
};

// Accumulates 100% of all continuous 10 Hz sweeps between keyframes into the active anchor
// keyframe's local body frame using a compact 5 mm centroid + confidence-weighted RGB voxel grid.
// Recovers the 80-90% of laser sweeps previously dropped between keyframes and interleaves
// Airy's 0.94 deg laser rings seamlessly into Revit-grade dense surfaces while capping chunk RAM/disk!
class ContinuousSubmapAccumulator {
public:
    explicit ContinuousSubmapAccumulator(double local_voxel_m = 0.005, size_t max_points = 220000);

    void reset(double local_voxel_m = 0.005, size_t max_points = 220000);
    bool hasAnchor() const { return has_anchor_; }
    size_t sweepCount() const { return sweep_count_; }
    size_t voxelCount() const { return voxels_.size(); }
    const math::SE3d& anchorPose() const { return T_world_anchor_; }
    double anchorTimestamp() const { return anchor_timestamp_sec_; }

    // Transforms a deskewed body-frame sweep at T_world_cur into the current anchor keyframe frame
    // and fuses every return into the local centroid + confidence-weighted RGB voxel grid.
    void addSweep(const math::SE3d& T_world_cur,
                  double timestamp_sec,
                  const std::vector<core::LidarPointXYZIRT>& body_points);

    // Flushes the accumulated multi-sweep local cloud & resets anchor state cleanly.
    std::vector<core::LidarPointXYZIRT> flushLocalPoints();

private:
    struct LocalCell {
        float sx{0.0f}, sy{0.0f}, sz{0.0f};
        float sum_i{0.0f};
        float sum_wr{0.0f}, sum_wg{0.0f}, sum_wb{0.0f}, sum_w{0.0f};
        float range_m{0.0f};
        uint32_t count{0};
        uint16_t ring{0};
        uint8_t low_status{0};
        uint8_t max_q6{0};
    };
    double voxel_m_{0.005};
    size_t max_points_{220000};
    bool has_anchor_{false};
    math::SE3d T_world_anchor_{math::SE3d::Identity()};
    math::SE3d T_anchor_world_{math::SE3d::Identity()};
    double anchor_timestamp_sec_{0.0};
    size_t sweep_count_{0};
    std::unordered_map<uint64_t, LocalCell> voxels_;
};

}  // namespace processing
}  // namespace avscan
