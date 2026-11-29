#pragma once

#include "avscan/core/Types.hpp"
#include <string>
#include <vector>

namespace avscan {
namespace backend {

struct SurveyControlPoint {
    std::string unique_id;                  // e.g. "CP-01", "BM-102", "TIE-01"
    math::Vec3d measured_scan_pos_m{0, 0, 0};
    bool has_civil_coords{false};
    math::Vec3d civil_target_pos_m{0, 0, 0};  // (Easting/X, Northing/Y, Elevation/Z)
    bool verified_by_user{false};
    double detection_confidence{1.0};
    double residual_error_m{0.0};
    std::string source{"MANUAL_PICK"};      // "AUTO_TARGET" | "MANUAL_PICK" | "POST_STAKE"
};

struct ControlPointAlignmentResult {
    bool success{false};
    size_t matched_points{0};
    math::SE3d T_target_source{math::SE3d::Identity()};
    double rmse_3d_m{0.0};
    double max_error_m{0.0};
    std::string message;
};

// NavVis-grade Survey Control Point (GCP) & Multi-Scan Tie-Point Engine:
// 1. Automatic detection of B&W checkerboard & retro-reflective survey targets in 3D clouds
// 2. Post-scan virtual staking via 3D ray-pick + local planar center refinement
// 3. Exact 6-DOF Umeyama rigid registration into Civil Coordinates (E, N, Z) with mm QC residuals
// 4. Multi-scan alignment using Unique IDs alone (no civil coordinates required!)
class ControlPointManager {
public:
    // Automatically scan a point cloud for retro-reflective or high-contrast B&W survey targets
    static std::vector<SurveyControlPoint> autoDetectSurveyTargets(
        const std::vector<core::LidarPointXYZIRT>& cloud,
        size_t max_candidates = 12);

    // Virtual post-scan staking: pick closest 3D point to a viewport ray and refine target center
    static bool pickAndRefineTargetCenter(
        const std::vector<core::LidarPointXYZIRT>& cloud,
        const math::Vec3d& ray_origin,
        const math::Vec3d& ray_dir_unit,
        math::Vec3d& out_center_m,
        double max_ray_dist_m = 0.25);

    // Exact 6-DOF rigid Umeyama SVD solver: finds T_dst_src minimizing sum ||T * src_i - dst_i||^2
    static ControlPointAlignmentResult solveRigidUmeyama(
        const std::vector<math::Vec3d>& src_pts,
        const std::vector<math::Vec3d>& dst_pts);

    // Mode A: Align scan into Civil Coordinates using verified GCPs that have (E, N, Z)
    static ControlPointAlignmentResult solveCivilAlignment(
        std::vector<SurveyControlPoint>& io_points);

    // Mode B: Align Scan B onto Scan A using matching Unique IDs (no civil coords needed!)
    static ControlPointAlignmentResult solveMultiScanTiePointAlignment(
        const std::vector<SurveyControlPoint>& reference_scan_points,
        const std::vector<SurveyControlPoint>& moving_scan_points);

    // Persist & load control_points.csv (and import external surveyor CSV: id,x,y,z)
    static bool saveControlPointsCsv(const std::string& csv_path,
                                     const std::vector<SurveyControlPoint>& points);
    static bool loadControlPointsCsv(const std::string& csv_path,
                                     std::vector<SurveyControlPoint>& out_points);
    static size_t importCivilCoordinatesCsv(const std::string& csv_path,
                                            std::vector<SurveyControlPoint>& io_points);
};

}  // namespace backend
}  // namespace avscan
