#pragma once

#include "avscan/backend/GicpVerifier.hpp"
#include "avscan/backend/PoseGraphOptimizer.hpp"
#include "avscan/backend/ScanContext.hpp"
#include "avscan/core/Types.hpp"
#include <cstddef>
#include <functional>
#include <vector>

namespace avscan {
namespace backend {

struct GlobalRefinementConfig {
    bool enable_odometry_audit_repair{true};     // Stage A: sequential (k -> k+1) GICP IMU-glitch audit & repair
    bool enable_global_loop_search{true};        // Stage B: all-pairs ScanContext + proximity multi-yaw GICP search
    bool enable_outlier_loop_pruning{true};      // Stage C: post-opt IRLS outlier loop rejection + re-solve
    size_t min_loop_keyframe_gap{12};            // Minimum keyframe index separation for loop closures
    double min_loop_traveled_dist_m{4.0};        // Minimum cumulative path distance between loop endpoints
    double proximity_search_radius_m{12.0};      // Spatial proximity fallback radius (ScanContext has NO radius cap!)
    size_t submap_eval_point_cap{3500};          // Per-submap strided point cap in LRU cache (~220 KB/submap)
    size_t lru_cache_capacity{24};               // Max submaps in RAM (~5 MB total -> 100% iOS Jetsam safe!)
    int pgo_iterations{40};
};

struct GlobalRefinementReport {
    size_t num_keyframes{0};
    size_t odometry_edges_audited{0};
    size_t odometry_edges_repaired{0};
    size_t odometry_edges_softened{0};
    size_t loop_candidates_tested{0};
    size_t new_loops_added{0};
    size_t total_active_loops{0};
    size_t outlier_loops_pruned{0};
    double max_pose_correction_m{0.0};
    double elapsed_ms{0.0};
};

// ============================================================================
// GlobalScanRefiner — 100% Proprietary Clean-Room Out-of-Core Save & Refine
// ============================================================================
// Artificial Vision Inc. — Zero GPL, Zero External SLAM Dependencies.
// Streams submaps from disk via a tiny LRU cache (< 6 MB RAM) to:
//  A) Detect & repair localized IMU glitches on sequential odometry edges via GICP
//     and re-propagate the downstream trajectory before loop search.
//  B) Run global all-pairs ScanContext + multi-yaw coarse-to-fine GICP loop closure
//     (heals multi-meter & 20-180 deg IMU drift with strict geometry-only verification).
//  C) Solve 2-pass robust IRLS 6-DOF Pose Graph Optimization with outlier loop pruning.
class GlobalScanRefiner {
public:
    using SubmapLoaderFn = std::function<bool(size_t index, core::KeyframeSubmap& out_submap)>;

    static GlobalRefinementReport refinePoseGraph(
        PoseGraphOptimizer& pose_graph,
        const SubmapLoaderFn& load_submap,
        const GlobalRefinementConfig& config = GlobalRefinementConfig{});
};

}  // namespace backend
}  // namespace avscan
