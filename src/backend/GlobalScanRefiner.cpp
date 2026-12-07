#include "avscan/backend/GlobalScanRefiner.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <list>
#include <unordered_map>

namespace avscan {
namespace backend {

namespace {

// Compact bounded LRU cache of uniformly strided submap point clouds (< 6 MB total RAM on iOS!)
class SubmapPointLruCache {
public:
    SubmapPointLruCache(size_t capacity, size_t max_pts_per_sm, const GlobalScanRefiner::SubmapLoaderFn& loader)
        : capacity_(std::max<size_t>(4, capacity)),
          max_pts_(std::max<size_t>(500, max_pts_per_sm)),
          loader_(loader) {}

    const std::vector<core::LidarPointXYZIRT>* get(size_t idx) {
        auto it = map_.find(idx);
        if (it != map_.end()) {
            order_.splice(order_.begin(), order_, it->second);
            return &it->second->pts;
        }
        core::KeyframeSubmap sm;
        if (!loader_ || !loader_(idx, sm) || sm.local_points.empty()) {
            return nullptr;
        }
        Entry e;
        e.idx = idx;
        if (sm.local_points.size() <= max_pts_) {
            e.pts = std::move(sm.local_points);
        } else {
            const size_t stride = (sm.local_points.size() + max_pts_ - 1) / max_pts_;
            e.pts.reserve(sm.local_points.size() / stride + 1);
            for (size_t k = 0; k < sm.local_points.size(); k += stride) {
                e.pts.push_back(sm.local_points[k]);
            }
        }
        if (order_.size() >= capacity_) {
            map_.erase(order_.back().idx);
            order_.pop_back();
        }
        order_.push_front(std::move(e));
        map_[idx] = order_.begin();
        return &order_.front().pts;
    }

private:
    struct Entry {
        size_t idx{0};
        std::vector<core::LidarPointXYZIRT> pts;
    };
    size_t capacity_;
    size_t max_pts_;
    GlobalScanRefiner::SubmapLoaderFn loader_;
    std::list<Entry> order_;
    std::unordered_map<size_t, std::list<Entry>::iterator> map_;
};

// Coarse-to-fine planar GICP alignment from an initial relative guess T_target_source
GicpVerificationResult runCoarseToFineGicp(
    const std::vector<core::LidarPointXYZIRT>& src_pts,
    const std::vector<core::LidarPointXYZIRT>& tgt_pts,
    const math::SE3d& initial_guess,
    const GicpVerifier& coarse_gicp,
    const GicpVerifier& fine_gicp) {
    auto coarse = coarse_gicp.verifyLoopConstraint(src_pts, tgt_pts, initial_guess);
    if (coarse.inlier_overlap_ratio < 0.30 || coarse.inlier_count < 25) {
        return coarse;
    }
    auto fine = fine_gicp.verifyLoopConstraint(src_pts, tgt_pts, coarse.T_target_source);
    return (fine.inlier_overlap_ratio >= 0.30) ? fine : coarse;
}

double scoreGicpFit(const GicpVerificationResult& r) {
    if (!r.verified || r.inlier_overlap_ratio < 0.30) return -1.0;
    return r.inlier_overlap_ratio / (0.02 + r.fitness_rmse_m);
}

}  // namespace

GlobalRefinementReport GlobalScanRefiner::refinePoseGraph(
    PoseGraphOptimizer& pose_graph,
    const SubmapLoaderFn& load_submap,
    const GlobalRefinementConfig& config) {
    const auto t0 = std::chrono::steady_clock::now();
    GlobalRefinementReport report{};

    const size_t N = pose_graph.getSubmaps().size();
    report.num_keyframes = N;
    if (N < 2) {
        return report;
    }

    // Coarse & fine GICP verifiers configured for wide pull-in + tight final verification
    GicpVerificationConfig coarse_cfg;
    coarse_cfg.voxel_resolution_m = 0.35;
    coarse_cfg.max_correspondence_dist_m = 0.90;
    coarse_cfg.max_iterations = 14;
    coarse_cfg.min_inlier_overlap_ratio = 0.32;
    coarse_cfg.max_fitness_rmse_m = 0.16;
    coarse_cfg.max_source_points = 1800;
    coarse_cfg.allow_centroid_fallback = true;
    GicpVerifier coarse_gicp(coarse_cfg);

    GicpVerificationConfig fine_cfg;
    fine_cfg.voxel_resolution_m = 0.16;
    fine_cfg.max_correspondence_dist_m = 0.30;
    fine_cfg.max_iterations = 18;
    fine_cfg.min_inlier_overlap_ratio = 0.45;
    fine_cfg.max_fitness_rmse_m = 0.08;
    fine_cfg.max_source_points = 2800;
    fine_cfg.allow_centroid_fallback = true;
    GicpVerifier fine_gicp(fine_cfg);

    SubmapPointLruCache cache(config.lru_cache_capacity, config.submap_eval_point_cap, load_submap);

    // =========================================================================
    // STAGE A: Sequential Odometry Audit & Localized IMU-Glitch Repair
    // =========================================================================
    if (config.enable_odometry_audit_repair) {
        // Snapshot submap IDs & initial poses
        std::vector<uint64_t> kf_ids(N);
        std::vector<math::SE3d> init_poses(N);
        {
            const auto& sms = pose_graph.getSubmaps();
            for (size_t i = 0; i < N; ++i) {
                kf_ids[i] = sms[i].keyframe_id;
                init_poses[i] = sms[i].T_world_keyframe;
            }
        }

        for (size_t i = 0; i + 1 < N; ++i) {
            const auto* pts_prev = cache.get(i);
            const auto* pts_curr = cache.get(i + 1);
            if (!pts_prev || !pts_curr || pts_prev->size() < 250 || pts_curr->size() < 250) {
                continue;
            }
            report.odometry_edges_audited++;

            const math::SE3d T_odom = init_poses[i].inverse() * init_poses[i + 1];
            const double odom_rot_deg = T_odom.so3.log().norm() * math::kRadToDeg;
            const double odom_trans_m = T_odom.t.norm();

            // Check live odometry relative transform first
            GicpVerificationResult best = runCoarseToFineGicp(*pts_curr, *pts_prev, T_odom, coarse_gicp, fine_gicp);
            double best_sc = scoreGicpFit(best);

            // Detect localized IMU spike / poor initial alignment and run multi-yaw recovery!
            const bool odom_looks_suspect =
                (!best.verified || best.inlier_overlap_ratio < 0.52 || best.fitness_rmse_m > 0.075 ||
                 odom_rot_deg > 35.0 || odom_trans_m > 1.80 || std::abs(T_odom.t.z) > 0.55);

            if (odom_looks_suspect) {
                std::vector<math::SE3d> recovery_guesses;
                recovery_guesses.push_back(math::SE3d::Identity());
                // Also test planar yaw sweeps around gravity-aligned up vector (+Z) to untwist IMU yaw glitches
                static constexpr double kRecoveryYawDegs[] = {-30.0, 30.0, -60.0, 60.0, -90.0, 90.0, 180.0};
                for (double ydeg : kRecoveryYawDegs) {
                    recovery_guesses.push_back(
                        math::SE3d(math::SO3d::exp(math::Vec3d(0.0, 0.0, ydeg * math::kDegToRad)),
                                   math::Vec3d(0.0, 0.0, 0.0)));
                }
                for (const auto& g : recovery_guesses) {
                    auto cand = runCoarseToFineGicp(*pts_curr, *pts_prev, g, coarse_gicp, fine_gicp);
                    const double sc = scoreGicpFit(cand);
                    if (sc > best_sc * 1.08 && cand.inlier_overlap_ratio >= 0.50 && cand.fitness_rmse_m <= 0.065) {
                        best = cand;
                        best_sc = sc;
                        if (cand.inlier_overlap_ratio >= 0.72 && cand.fitness_rmse_m <= 0.035) break;
                    }
                }
            }

            if (best.verified && best.inlier_overlap_ratio >= 0.52 && best.fitness_rmse_m <= 0.065) {
                const math::SE3d delta = T_odom.inverse() * best.T_target_source;
                const double d_rot = delta.so3.log().norm() * math::kRadToDeg;
                const double d_tr  = delta.t.norm();
                // Apply repair when GICP meaningfully corrected an IMU/odometry discrepancy
                if (d_rot >= 2.0 || d_tr >= 0.05) {
                    pose_graph.updateOdometryFactor(
                        kf_ids[i], kf_ids[i + 1], best.T_target_source, best.information_diagonal, 10.0);
                    report.odometry_edges_repaired++;
                }
            } else {
                // Weak / degenerate / unrecovered IMU glitch edge: soften stiffness & enable Huber loss
                // so global loop closures in Stage B/C bend cleanly at this weak edge instead of warping clean rooms!
                const std::array<double, 6> soft_info{30.0, 30.0, 30.0, 120.0, 120.0, 120.0};
                pose_graph.updateOdometryFactor(kf_ids[i], kf_ids[i + 1], T_odom, soft_info, 0.25);
                report.odometry_edges_softened++;
            }
        }

        if (report.odometry_edges_repaired > 0) {
            pose_graph.repropagatePosesFromOdometry();
        }
    }

    // =========================================================================
    // STAGE B: Global All-Pairs Multi-Yaw Loop Closure Discovery (No 4.5m / 15° Blindfold!)
    // =========================================================================
    if (config.enable_global_loop_search && N > config.min_loop_keyframe_gap) {
        // Compute cumulative traveled distance per keyframe after Stage A untwisting
        std::vector<double> cum_dist(N, 0.0);
        std::vector<math::SE3d> cur_poses(N);
        std::vector<uint64_t> kf_ids(N);
        {
            const auto& sms = pose_graph.getSubmaps();
            for (size_t i = 0; i < N; ++i) {
                kf_ids[i] = sms[i].keyframe_id;
                cur_poses[i] = sms[i].T_world_keyframe;
                if (i > 0) {
                    cum_dist[i] = cum_dist[i - 1] + (cur_poses[i].t - cur_poses[i - 1].t).norm();
                }
            }
        }

        // Build gravity-leveled ScanContext descriptors for ALL keyframes in a single streaming pass (~6 KB each)
        std::vector<ScanContextDescriptor> descriptors(N);
        std::vector<bool> desc_valid(N, false);
        for (size_t i = 0; i < N; ++i) {
            const auto* pts = cache.get(i);
            if (!pts || pts->size() < 250) continue;
            descriptors[i] = ScanContextDatabase::computeDescriptor(
                kf_ids[i], pose_graph.getSubmaps()[i].timestamp_sec, *pts, std::nullopt, cur_poses[i].so3);
            desc_valid[i] = true;
        }

        // Index existing active loop pairs so we never duplicate an already-added loop
        auto hasExistingLoopNear = [&](size_t idx_j, size_t idx_i) -> bool {
            const auto& factors = pose_graph.getFactors();
            for (const auto& f : factors) {
                if (!f.active || f.type != FactorType::LOOP_CLOSURE) continue;
                const uint64_t f_min = std::min(f.from_id, f.to_id);
                const uint64_t f_max = std::max(f.from_id, f.to_id);
                const uint64_t q_min = std::min(kf_ids[idx_j], kf_ids[idx_i]);
                const uint64_t q_max = std::max(kf_ids[idx_j], kf_ids[idx_i]);
                const uint64_t dj = (f_min > q_min) ? (f_min - q_min) : (q_min - f_min);
                const uint64_t di = (f_max > q_max) ? (f_max - q_max) : (q_max - f_max);
                if (dj <= 3 && di <= 3) return true;
            }
            return false;
        };

        // Stride query keyframes on huge scans so Save & Refine stays brisk (~2-6 s on mobile)
        const size_t query_stride = (N > 260) ? 3 : ((N > 140) ? 2 : 1);

        for (size_t i = config.min_loop_keyframe_gap; i < N; i += query_stride) {
            if (!desc_valid[i]) continue;

            // 1. Shortlist top-3 appearance matches via ScanContext (ZERO spatial distance gate!)
            struct CandMatch {
                size_t j{0};
                double sc_dist{1.0};
                double yaw_shift_rad{0.0};
                bool from_sc{false};
            };
            std::vector<std::pair<size_t, double>> ring_shortlist;
            ring_shortlist.reserve(i);
            for (size_t j = 0; j + config.min_loop_keyframe_gap <= i; ++j) {
                if (!desc_valid[j]) continue;
                if ((cum_dist[i] - cum_dist[j]) < config.min_loop_traveled_dist_m) continue;
                double l1 = 0.0;
                for (int r = 0; r < ScanContextDescriptor::kNumRings; ++r) {
                    l1 += std::abs(descriptors[i].ring_key[static_cast<size_t>(r)] -
                                   descriptors[j].ring_key[static_cast<size_t>(r)]);
                }
                ring_shortlist.push_back({j, l1});
            }
            if (ring_shortlist.empty()) continue;

            std::sort(ring_shortlist.begin(), ring_shortlist.end(),
                      [](const auto& a, const auto& b) { return a.second < b.second; });
            const size_t sc_eval_k = std::min<size_t>(12, ring_shortlist.size());
            std::vector<CandMatch> cands;
            for (size_t k = 0; k < sc_eval_k; ++k) {
                const size_t j = ring_shortlist[k].first;
                int shift = 0;
                const double dist = ScanContextDatabase::computeDistanceAndYawShift(descriptors[i], descriptors[j], shift);
                if (dist <= 0.34) {
                    const double yaw_rad = static_cast<double>(shift) * ((2.0 * math::kPi) / ScanContextDescriptor::kNumSectors);
                    cands.push_back({j, dist, yaw_rad, true});
                }
            }
            std::sort(cands.begin(), cands.end(), [](const CandMatch& a, const CandMatch& b) {
                return a.sc_dist < b.sc_dist;
            });
            if (cands.size() > 3) cands.resize(3);

            // 2. Also add closest spatial-proximity earlier keyframe within proximity_search_radius_m
            size_t best_prox_j = N;
            double best_prox_d = config.proximity_search_radius_m;
            for (size_t j = 0; j + config.min_loop_keyframe_gap <= i; ++j) {
                if (!desc_valid[j]) continue;
                if ((cum_dist[i] - cum_dist[j]) < config.min_loop_traveled_dist_m) continue;
                const double d = (cur_poses[i].t - cur_poses[j].t).norm();
                if (d < best_prox_d) {
                    best_prox_d = d;
                    best_prox_j = j;
                }
            }
            if (best_prox_j < N) {
                bool dup = false;
                for (const auto& c : cands) {
                    if (c.j == best_prox_j) { dup = true; break; }
                }
                if (!dup) {
                    int shift = 0;
                    const double dist = ScanContextDatabase::computeDistanceAndYawShift(descriptors[i], descriptors[best_prox_j], shift);
                    const double yaw_rad = static_cast<double>(shift) * ((2.0 * math::kPi) / ScanContextDescriptor::kNumSectors);
                    cands.push_back({best_prox_j, dist, yaw_rad, false});
                }
            }

            if (cands.empty()) continue;
            const auto* pts_i = cache.get(i);
            if (!pts_i || pts_i->size() < 250) continue;

            for (const auto& cm : cands) {
                if (hasExistingLoopNear(cm.j, i)) continue;
                const auto* pts_j = cache.get(cm.j);
                if (!pts_j || pts_j->size() < 250) continue;
                report.loop_candidates_tested++;

                // Build multi-hypothesis initial guesses:
                //  (1) Current relative pose (fast convergence for small/medium drift)
                //  (2) ScanContext yaw-aligned gravity-leveled guess (+yaw & -yaw, heals 20-180° & multi-meter IMU drift!)
                const math::SE3d T_rel_cur = cur_poses[cm.j].inverse() * cur_poses[i];
                std::vector<math::SE3d> guesses;
                guesses.push_back(T_rel_cur);

                // Gravity-leveled ScanContext yaw alignment in target body frame:
                // R_j_i = R_w_j^T * R_z(yaw) * R_w_i
                const math::SO3d& R_wj = cur_poses[cm.j].so3;
                const math::SO3d& R_wi = cur_poses[i].so3;
                for (double sign : {1.0, -1.0}) {
                    const math::SO3d R_yaw = math::SO3d::exp(math::Vec3d(0.0, 0.0, sign * cm.yaw_shift_rad));
                    const math::SO3d R_j_i = R_wj.inverse() * R_yaw * R_wi;
                    guesses.push_back(math::SE3d(R_j_i, math::Vec3d(0.0, 0.0, 0.0)));
                }

                GicpVerificationResult best_ver{};
                double best_sc = -1.0;
                for (const auto& g : guesses) {
                    auto ver = runCoarseToFineGicp(*pts_i, *pts_j, g, coarse_gicp, fine_gicp);
                    const double sc = scoreGicpFit(ver);
                    if (sc > best_sc) {
                        best_sc = sc;
                        best_ver = ver;
                        if (ver.verified && ver.fitness_rmse_m <= 0.038 && ver.inlier_overlap_ratio >= 0.68) break;
                    }
                }

                if (!best_ver.verified) continue;

                // Strict geometry-only acceptance gate (NO artificial 15 deg / 1.5 m blindfold!):
                // Larger drift corrections simply require even tighter geometric RMSE & overlap proof.
                const math::SE3d delta = T_rel_cur.inverse() * best_ver.T_target_source;
                const double d_rot_deg = delta.so3.log().norm() * math::kRadToDeg;
                const double d_trans_m = delta.t.norm();
                const bool is_large_rescue = (d_rot_deg > 15.0 || d_trans_m > 1.5);

                const bool pass_geo = is_large_rescue
                    ? (best_ver.fitness_rmse_m <= 0.048 && best_ver.inlier_overlap_ratio >= 0.60 && best_ver.inlier_count >= 100)
                    : (best_ver.fitness_rmse_m <= 0.060 && best_ver.inlier_overlap_ratio >= 0.52 && best_ver.inlier_count >= 75);

                if (pass_geo) {
                    if (pose_graph.addVerifiedLoopFactor(
                            kf_ids[cm.j], kf_ids[i], best_ver.T_target_source, best_ver.information_diagonal, true)) {
                        report.new_loops_added++;
                        break;  // One strong loop per query keyframe is sufficient
                    }
                }
            }
        }
    }

    // =========================================================================
    // STAGE C: 2-Pass Robust IRLS 6-DOF Pose Graph Optimization + Outlier Loop Pruning
    // =========================================================================
    auto opt1 = pose_graph.optimizeGlobalPoseGraph(config.pgo_iterations);
    report.max_pose_correction_m = opt1.max_pose_correction_m;

    if (config.enable_outlier_loop_pruning && pose_graph.numLoopClosures() >= 3) {
        // Compute post-optimization residual for every active loop factor
        const auto& sms = pose_graph.getSubmaps();
        std::unordered_map<uint64_t, size_t> id2idx;
        id2idx.reserve(sms.size());
        for (size_t i = 0; i < sms.size(); ++i) id2idx[sms[i].keyframe_id] = i;

        std::vector<double> loop_trans_errs;
        struct LoopEval {
            size_t factor_idx{0};
            double trans_err{0.0};
            double rot_err_deg{0.0};
        };
        std::vector<LoopEval> evals;
        auto& factors = pose_graph.getMutableFactors();
        for (size_t fi = 0; fi < factors.size(); ++fi) {
            const auto& f = factors[fi];
            if (!f.active || f.type != FactorType::LOOP_CLOSURE) continue;
            auto it_i = id2idx.find(f.from_id);
            auto it_j = id2idx.find(f.to_id);
            if (it_i == id2idx.end() || it_j == id2idx.end()) continue;
            const math::SE3d T_pred = sms[it_i->second].T_world_keyframe.inverse() * sms[it_j->second].T_world_keyframe;
            const math::SE3d T_err = f.T_from_to_measured.inverse() * T_pred;
            const double te = T_err.t.norm();
            const double re = T_err.so3.log().norm() * math::kRadToDeg;
            evals.push_back({fi, te, re});
            loop_trans_errs.push_back(te);
        }

        if (loop_trans_errs.size() >= 3) {
            size_t mid = loop_trans_errs.size() / 2;
            std::nth_element(loop_trans_errs.begin(), loop_trans_errs.begin() + mid, loop_trans_errs.end());
            const double med_err = loop_trans_errs[mid];
            if (med_err < 0.20) {
                const double rej_thresh = std::max(0.45, med_err * 4.0);
                for (const auto& ev : evals) {
                    if (ev.trans_err > rej_thresh || ev.rot_err_deg > 14.0) {
                        factors[ev.factor_idx].active = false;
                        report.outlier_loops_pruned++;
                    }
                }
                if (report.outlier_loops_pruned > 0) {
                    auto opt2 = pose_graph.optimizeGlobalPoseGraph(config.pgo_iterations);
                    report.max_pose_correction_m = std::max(report.max_pose_correction_m, opt2.max_pose_correction_m);
                }
            }
        }
    }

    report.total_active_loops = pose_graph.numLoopClosures();
    const auto t1 = std::chrono::steady_clock::now();
    report.elapsed_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
    return report;
}

}  // namespace backend
}  // namespace avscan
