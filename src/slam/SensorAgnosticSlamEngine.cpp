#include "avscan/slam/SensorAgnosticSlamEngine.hpp"
#include <algorithm>
#include <cmath>
#include <numeric>

namespace avscan {
namespace slam {

namespace {

inline double sampleGrayBilinear(const std::vector<uint8_t>& img, int w, int h, double x, double y) {
    int x0 = static_cast<int>(std::floor(x));
    int y0 = static_cast<int>(std::floor(y));
    if (x0 < 0 || y0 < 0 || x0 + 1 >= w || y0 + 1 >= h) return 0.0;
    double fx = x - x0;
    double fy = y - y0;
    const size_t i00 = static_cast<size_t>(y0 * w + x0);
    const size_t i10 = i00 + 1;
    const size_t i01 = i00 + static_cast<size_t>(w);
    const size_t i11 = i01 + 1;
    double v0 = img[i00] * (1.0 - fx) + img[i10] * fx;
    double v1 = img[i01] * (1.0 - fx) + img[i11] * fx;
    return v0 * (1.0 - fy) + v1 * fy;
}

struct TrackedFeature {
    double u0{0.0}, v0{0.0};
    double u1{0.0}, v1{0.0};
    double du{0.0}, dv{0.0};
};

struct GrayImageLevel {
    int w{0}, h{0};
    std::vector<uint8_t> data;
};

static std::vector<GrayImageLevel> build3LevelPyramid(const std::vector<uint8_t>& gray, int w, int h) {
    std::vector<GrayImageLevel> pyr;
    if (w < 16 || h < 16 || gray.size() < static_cast<size_t>(w * h)) return pyr;
    pyr.push_back({w, h, gray});
    for (int lvl = 1; lvl < 3; ++lvl) {
        const auto& prev = pyr.back();
        const int nw = prev.w / 2;
        const int nh = prev.h / 2;
        if (nw < 16 || nh < 16) break;
        GrayImageLevel cur;
        cur.w = nw; cur.h = nh;
        cur.data.resize(static_cast<size_t>(nw * nh));
        for (int y = 0; y < nh; ++y) {
            const size_t r0 = static_cast<size_t>((y * 2) * prev.w);
            const size_t r1 = static_cast<size_t>((y * 2 + 1) * prev.w);
            for (int x = 0; x < nw; ++x) {
                const size_t px = static_cast<size_t>(x * 2);
                const uint32_t s = prev.data[r0 + px] + prev.data[r0 + px + 1] +
                                   prev.data[r1 + px] + prev.data[r1 + px + 1];
                cur.data[static_cast<size_t>(y * nw + x)] = static_cast<uint8_t>((s + 2u) >> 2);
            }
        }
        pyr.push_back(std::move(cur));
    }
    return pyr;
}

static bool trackPointPyramidalLK(const std::vector<GrayImageLevel>& pyr0,
                                  const std::vector<GrayImageLevel>& pyr1,
                                  double u0, double v0,
                                  double& out_u1, double& out_v1) {
    const int n_lvls = static_cast<int>(std::min(pyr0.size(), pyr1.size()));
    if (n_lvls <= 0) return false;
    double scale_top = static_cast<double>(1 << (n_lvls - 1));
    double u = u0 / scale_top;
    double v = v0 / scale_top;

    for (int lvl = n_lvls - 1; lvl >= 0; --lvl) {
        const auto& im0 = pyr0[static_cast<size_t>(lvl)];
        const auto& im1 = pyr1[static_cast<size_t>(lvl)];
        const double sc = static_cast<double>(1 << lvl);
        const double sx = u0 / sc;
        const double sy = v0 / sc;
        if (sx < 3.0 || sy < 3.0 || sx > im0.w - 4.0 || sy > im0.h - 4.0) return false;

        for (int iter = 0; iter < 5; ++iter) {
            double hxx = 0.0, hxy = 0.0, hyy = 0.0, bx = 0.0, by = 0.0;
            bool in_bounds = true;
            for (int dy = -2; dy <= 2; ++dy) {
                for (int dx = -2; dx <= 2; ++dx) {
                    const double qx = u + dx;
                    const double qy = v + dy;
                    if (qx < 2.0 || qy < 2.0 || qx > im1.w - 3.0 || qy > im1.h - 3.0) {
                        in_bounds = false;
                        break;
                    }
                    const double i0 = sampleGrayBilinear(im0.data, im0.w, im0.h, sx + dx, sy + dy);
                    const double i1 = sampleGrayBilinear(im1.data, im1.w, im1.h, qx, qy);
                    const double gx = 0.5 * (sampleGrayBilinear(im1.data, im1.w, im1.h, qx + 1.0, qy) -
                                             sampleGrayBilinear(im1.data, im1.w, im1.h, qx - 1.0, qy));
                    const double gy = 0.5 * (sampleGrayBilinear(im1.data, im1.w, im1.h, qx, qy + 1.0) -
                                             sampleGrayBilinear(im1.data, im1.w, im1.h, qx, qy - 1.0));
                    const double err = i1 - i0;
                    hxx += gx * gx;
                    hxy += gx * gy;
                    hyy += gy * gy;
                    bx += gx * err;
                    by += gy * err;
                }
                if (!in_bounds) break;
            }
            if (!in_bounds) return false;
            const double det = hxx * hyy - hxy * hxy;
            if (det < 1e-2) return false;
            const double step_u = -(hyy * bx - hxy * by) / det;
            const double step_v = -(-hxy * bx + hxx * by) / det;
            if (!std::isfinite(step_u) || !std::isfinite(step_v) ||
                std::abs(step_u) > 8.0 || std::abs(step_v) > 8.0) {
                return false;
            }
            u += step_u;
            v += step_v;
            if (step_u * step_u + step_v * step_v < 0.005) break;
        }
        if (lvl > 0) {
            u *= 2.0;
            v *= 2.0;
        }
    }
    out_u1 = u;
    out_v1 = v;
    return true;
}

// Grid-spaced Shi-Tomasi corner extraction + 3-level Pyramidal Forward-Backward LK + MAD outlier rejection
std::vector<TrackedFeature> trackSparseFeaturesLK(const core::RgbFrame& prev_rgb,
                                                  const core::RgbFrame& curr_rgb) {
    std::vector<TrackedFeature> tracked;
    const int w = curr_rgb.intrinsics.width;
    const int h = curr_rgb.intrinsics.height;
    if (w < 32 || h < 32 || prev_rgb.intrinsics.width != w || prev_rgb.intrinsics.height != h) return tracked;
    if (prev_rgb.gray_bytes.size() < static_cast<size_t>(w * h) ||
        curr_rgb.gray_bytes.size() < static_cast<size_t>(w * h)) {
        return tracked;
    }

    auto pyr0 = build3LevelPyramid(prev_rgb.gray_bytes, w, h);
    auto pyr1 = build3LevelPyramid(curr_rgb.gray_bytes, w, h);
    if (pyr0.empty() || pyr1.empty()) return tracked;

    const int cols = 14;
    const int rows = 10;
    const int cell_w = std::max(10, (w - 20) / cols);
    const int cell_h = std::max(10, (h - 20) / rows);

    struct Seed { double u, v, score; };
    std::vector<Seed> seeds;
    seeds.reserve(static_cast<size_t>(cols * rows));

    for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < cols; ++c) {
            int x0 = 10 + c * cell_w;
            int y0 = 10 + r * cell_h;
            int x1 = std::min(w - 10, x0 + cell_w);
            int y1 = std::min(h - 10, y0 + cell_h);
            double best_score = 120.0;
            int bx = -1, by = -1;
            for (int y = y0; y < y1; y += 3) {
                for (int x = x0; x < x1; x += 3) {
                    // 3x3 Shi-Tomasi minimum eigenvalue corner score (rejects 1D aperture-ambiguous edges!)
                    double sxx = 0.0, sxy = 0.0, syy = 0.0;
                    for (int dy = -1; dy <= 1; ++dy) {
                        for (int dx = -1; dx <= 1; ++dx) {
                            size_t idx = static_cast<size_t>((y + dy) * w + (x + dx));
                            double gx = 0.5 * (static_cast<double>(prev_rgb.gray_bytes[idx + 1]) -
                                               static_cast<double>(prev_rgb.gray_bytes[idx - 1]));
                            double gy = 0.5 * (static_cast<double>(prev_rgb.gray_bytes[idx + w]) -
                                               static_cast<double>(prev_rgb.gray_bytes[idx - w]));
                            sxx += gx * gx;
                            sxy += gx * gy;
                            syy += gy * gy;
                        }
                    }
                    const double tr = sxx + syy;
                    const double disc = std::sqrt(std::max(0.0, (sxx - syy) * (sxx - syy) + 4.0 * sxy * sxy));
                    const double min_eig = 0.5 * (tr - disc);
                    if (min_eig > best_score) {
                        best_score = min_eig;
                        bx = x;
                        by = y;
                    }
                }
            }
            if (bx >= 0) seeds.push_back({static_cast<double>(bx), static_cast<double>(by), best_score});
        }
    }

    // Track forward & verify backward consistency (eliminates drifting aperture/occlusion tracks!)
    const double max_flow_px = std::max(40.0, static_cast<double>(w) * 0.16);
    tracked.reserve(seeds.size());
    for (const auto& s : seeds) {
        double u1 = 0.0, v1 = 0.0;
        if (!trackPointPyramidalLK(pyr0, pyr1, s.u, s.v, u1, v1)) continue;
        const double du = u1 - s.u;
        const double dv = v1 - s.v;
        if (std::hypot(du, dv) > max_flow_px) continue;

        double u_back = 0.0, v_back = 0.0;
        if (!trackPointPyramidalLK(pyr1, pyr0, u1, v1, u_back, v_back)) continue;
        if (std::hypot(u_back - s.u, v_back - s.v) > 1.75) continue;

        tracked.push_back({s.u, s.v, u1, v1, du, dv});
    }

    if (tracked.size() < 8) return tracked;

    // Median + MAD outlier rejection
    std::vector<double> dus, dvs;
    dus.reserve(tracked.size());
    dvs.reserve(tracked.size());
    for (const auto& f : tracked) {
        dus.push_back(f.du);
        dvs.push_back(f.dv);
    }
    auto nth_med = [](std::vector<double>& v) {
        size_t m = v.size() / 2;
        std::nth_element(v.begin(), v.begin() + m, v.end());
        return v[m];
    };
    double med_u = nth_med(dus);
    double med_v = nth_med(dvs);

    std::vector<double> errs;
    errs.reserve(tracked.size());
    for (const auto& f : tracked) {
        errs.push_back(std::hypot(f.du - med_u, f.dv - med_v));
    }
    double mad = std::max(1.5, nth_med(errs) * 2.8);

    std::vector<TrackedFeature> inliers;
    inliers.reserve(tracked.size());
    for (const auto& f : tracked) {
        if (std::hypot(f.du - med_u, f.dv - med_v) <= mad) {
            inliers.push_back(f);
        }
    }
    return inliers;
}

static math::SO3d rotationBetweenUnitVectors(const math::Vec3d& from_u, const math::Vec3d& to_u) {
    const double d = std::clamp(from_u.dot(to_u), -1.0, 1.0);
    if (d > 0.999999) return math::SO3d();
    if (d < -0.999999) {
        math::Vec3d ortho = (std::abs(from_u.x) < 0.85) ? math::Vec3d(1.0, 0.0, 0.0) : math::Vec3d(0.0, 1.0, 0.0);
        math::Vec3d axis = from_u.cross(ortho).normalized();
        return math::SO3d::exp(axis * 3.14159265358979323846);
    }
    const math::Vec3d axis = from_u.cross(to_u).normalized();
    return math::SO3d::exp(axis * std::acos(d));
}

static bool triangulateTwoViewDepth(const math::Vec3d& ray0_w, const math::Vec3d& ray1_w,
                                    const math::Vec3d& c0_w, const math::Vec3d& c1_w,
                                    double& out_depth1_m, double& out_parallax_deg) {
    const math::Vec3d r0 = ray0_w.normalized();
    const math::Vec3d r1 = ray1_w.normalized();
    const double cos_p = std::clamp(r0.dot(r1), -1.0, 1.0);
    out_parallax_deg = std::acos(cos_p) * math::kRadToDeg;
    if (out_parallax_deg < 0.8) return false;

    const math::Vec3d w0 = c0_w - c1_w;
    const double b = r0.dot(r1);
    const double denom = 1.0 - b * b;
    if (denom < 1e-6) return false;
    const double d0 = r0.dot(w0);
    const double d1 = r1.dot(w0);
    const double s0 = (b * d1 - d0) / denom;
    const double s1 = (d1 - b * d0) / denom;
    if (s0 <= 0.30 || s1 <= 0.30 || s0 > 12.0 || s1 > 12.0) return false;
    const math::Vec3d p0 = c0_w + r0 * s0;
    const math::Vec3d p1 = c1_w + r1 * s1;
    if ((p0 - p1).norm() > 0.25 * s1) return false;
    out_depth1_m = s1;
    return true;
}

}  // namespace

SensorAgnosticSlamEngine::SensorAgnosticSlamEngine(const AvSlamConfig& config)
    : core_engine_(config) {
    backend::GicpVerificationConfig gcfg;
    gcfg.voxel_resolution_m = 0.28;
    gcfg.max_correspondence_dist_m = 0.30;
    gcfg.max_iterations = 25;
    gcfg.min_inlier_overlap_ratio = 0.35;
    gcfg.max_fitness_rmse_m = 0.07;
    gcfg.max_source_points = 3000;
    gcfg.allow_centroid_fallback = false;
    multi_lidar_gicp_ = backend::GicpVerifier(gcfg);
    reset();
}

void SensorAgnosticSlamEngine::resetLidarExtrinsicCalibration(const std::string& sensor_id) {
    if (sensor_id.empty()) {
        lidar_extrinsic_calib_.clear();
    } else {
        lidar_extrinsic_calib_.erase(sensor_id);
    }
}

void SensorAgnosticSlamEngine::setSensorRigConfig(const sensors::GenericSensorRigConfig& rig) {
    core_engine_.setSensorRigConfig(rig);
    cam_extrinsics_ = rig.camera_extrinsics;
}

void SensorAgnosticSlamEngine::setExtrinsicCalibration(const core::ExtrinsicCalibrationProfile& profile) {
    cam_extrinsics_ = profile;
    core_engine_.setExtrinsicCalibration(profile);
}

void SensorAgnosticSlamEngine::setDepthProvider(std::shared_ptr<sensors::IDepthProvider> provider) {
    depth_provider_ = std::move(provider);
}

void SensorAgnosticSlamEngine::reset() {
    core_engine_.reset();
    agnostic_status_ = AgnosticSlamStatus{};
    has_prev_mono_frame_ = false;
    prev_mono_frame_ = core::RgbFrame{};
    has_mono_anchor_kf_ = false;
    mono_anchor_kf_rgb_ = core::RgbFrame{};
    mono_anchor_kf_pose_ = math::SE3d::Identity();
    mono_state_ = core::SlamState{};
    last_mono_kf_pose_ = math::SE3d::Identity();
    has_mono_kf_ = false;
    mono_trajectory_.clear();
    using_mono_fallback_ = false;
    has_prev_depth_rgb_ = false;
    prev_depth_rgb_ = core::RgbFrame{};
    last_depth_rgb_ts_ = 0.0;
    has_gnss_anchor_ = false;
    gnss_world_offset_m_ = {0.0, 0.0, 0.0};
    lidar_extrinsic_calib_.clear();
}

std::string SensorAgnosticSlamEngine::describeChannelMask(uint32_t mask) {
    if (mask == SENSOR_NONE) return "IDLE";
    std::string out;
    auto add = [&](const char* tok) {
        if (!out.empty()) out += " + ";
        out += tok;
    };
    if (mask & SENSOR_LIDAR)        add("LiDAR");
    if (mask & SENSOR_DEPTH_CAMERA) add("Depth");
    if (mask & SENSOR_RGB_CAMERA)   add("RGB");
    if (mask & SENSOR_IMU)          add("IMU");
    if (mask & SENSOR_GNSS_RTK)     add("GPS/RTK");
    return out;
}

void SensorAgnosticSlamEngine::fuseGnssRtkMeasurement(const sensors::GnssRtkMeasurement& fix) {
    if (!fix.valid) return;
    core::SlamState st = getCurrentState();

    if (!has_gnss_anchor_) {
        gnss_world_offset_m_ = st.T_world_body.t - fix.enu_position_m;
        has_gnss_anchor_ = true;
    }

    const math::Vec3d target_world = fix.enu_position_m + gnss_world_offset_m_;
    const math::Vec3d residual = target_world - st.T_world_body.t;
    agnostic_status_.last_gnss_residual_m = residual.norm();
    agnostic_status_.latest_gnss_quality = fix.fix_quality;
    agnostic_status_.gnss_rtk_locked = (fix.fix_quality == sensors::GnssFixQuality::RTK_FIXED ||
                                        fix.fix_quality == sensors::GnssFixQuality::RTK_FLOAT);

    // Covariance-weighted Kalman blend (RTK_FIXED ~2cm pulls strongly, single GPS ~2.5m pulls gently)
    const double h_var = std::max(1e-4, fix.horizontal_sigma_m * fix.horizontal_sigma_m);
    const double v_var = std::max(1e-4, fix.vertical_sigma_m * fix.vertical_sigma_m);
    const double prior_var = std::max(0.02, st.position_uncertainty_m * st.position_uncertainty_m);
    const double k_xy = std::clamp(prior_var / (prior_var + h_var), 0.02, 0.85);
    const double k_z  = std::clamp(prior_var / (prior_var + v_var), 0.01, 0.65);

    math::SE3d fused = st.T_world_body;
    fused.t.x += k_xy * residual.x;
    fused.t.y += k_xy * residual.y;
    fused.t.z += k_z  * residual.z;

    if (using_mono_fallback_) {
        mono_state_.T_world_body = fused;
    } else {
        core_engine_.resetPose(fused);
    }
    agnostic_status_.gnss_factors_applied++;
}

bool SensorAgnosticSlamEngine::runMonocularDirectStep(const core::RgbFrame& rgb,
                                                      const std::vector<core::ImuMeasurement>& imus,
                                                      core::LidarFrame& out_body_frame,
                                                      core::LidarFrame& out_world_frame,
                                                      EstimatorMetrics& out_metrics) {
    using_mono_fallback_ = true;
    out_body_frame = core::LidarFrame{};
    out_world_frame = core::LidarFrame{};
    out_metrics = EstimatorMetrics{};

    const int w = rgb.intrinsics.width;
    const int h = rgb.intrinsics.height;
    const double fx = std::max(150.0, rgb.intrinsics.fx);
    const double fy = std::max(150.0, rgb.intrinsics.fy);
    const double cx = (rgb.intrinsics.cx > 1.0) ? rgb.intrinsics.cx : (w * 0.5);
    const double cy = (rgb.intrinsics.cy > 1.0) ? rgb.intrinsics.cy : (h * 0.5);

    // 1. Integrate IMU angular velocity when an IMU (e.g. Surface/Host IMU or 336L IMU) is paired
    math::Vec3d d_rot_body{0.0, 0.0, 0.0};
    if (!imus.empty()) {
        double prev_t = (mono_state_.timestamp_sec > 0.0) ? mono_state_.timestamp_sec : imus.front().timestamp_sec;
        for (const auto& m : imus) {
            double dt = std::clamp(m.timestamp_sec - prev_t, 0.0, 0.05);
            prev_t = m.timestamp_sec;
            if (dt > 1e-6) {
                d_rot_body = d_rot_body + m.gyro_rads * dt;
            }
        }
        mono_state_.T_world_body.so3 = mono_state_.T_world_body.so3 * math::SO3d::exp(d_rot_body);
    }

    // 2. Sparse Lucas-Kanade feature tracking + MAD outlier rejection + parallax 3D triangulation
    if (has_prev_mono_frame_) {
        auto inliers = trackSparseFeaturesLK(prev_mono_frame_, rgb);
        if (inliers.size() >= 8) {
            double sum_du = 0.0, sum_dv = 0.0;
            for (const auto& f : inliers) {
                sum_du += f.du;
                sum_dv += f.dv;
            }
            const double mean_du = sum_du / static_cast<double>(inliers.size());
            const double mean_dv = sum_dv / static_cast<double>(inliers.size());

            // In FLU body frame: +X forward, +Y left, +Z up.
            // Camera optical: +z_cam = +X_body, +x_cam = -Y_body, +y_cam = -Z_body.
            // Yaw left (+Z_body) shifts pixels RIGHT (+du). Pitch down (+Y_body) shifts pixels UP (-dv).
            double dyaw = 0.0;
            double dpitch = 0.0;
            if (imus.empty()) {
                dyaw = std::clamp(mean_du / fx, -0.08, 0.08);
                dpitch = std::clamp(-mean_dv / fy, -0.08, 0.08);
                // Damp tiny noise when stationary (ZUPT for monocular)
                if (std::hypot(mean_du, mean_dv) < 0.35) {
                    dyaw = 0.0;
                    dpitch = 0.0;
                }
                mono_state_.T_world_body.so3 = mono_state_.T_world_body.so3 *
                    math::SO3d::exp(math::Vec3d(0.0, dpitch, dyaw));
            } else {
                dyaw = d_rot_body.z;
                dpitch = d_rot_body.y;
            }

            // Compute residual translational flow after compensating pure rotation
            double sum_res_u = 0.0, sum_res_v = 0.0, sum_div = 0.0;
            size_t div_cnt = 0;
            for (const auto& f : inliers) {
                const double rot_u = dyaw * fx;
                const double rot_v = -dpitch * fy;
                const double ru = f.du - rot_u;
                const double rv = f.dv - rot_v;
                sum_res_u += ru;
                sum_res_v += rv;
                const double rx = (f.u0 - cx) / fx;
                const double ry = (f.v0 - cy) / fy;
                const double r2 = rx * rx + ry * ry;
                if (r2 > 0.02) {
                    sum_div += (rx * (ru / fx) + ry * (rv / fy)) / r2;
                    div_cnt++;
                }
            }
            const double res_u = sum_res_u / static_cast<double>(inliers.size());
            const double res_v = sum_res_v / static_cast<double>(inliers.size());
            const double radial_div = (div_cnt > 0) ? (sum_div / static_cast<double>(div_cnt)) : 0.0;

            // Gentle bounded translation update (only when motion exceeds stationary deadband)
            math::Vec3d dt_body{0.0, 0.0, 0.0};
            if (std::abs(radial_div) > 0.002 || std::hypot(res_u, res_v) > 0.8) {
                constexpr double kNominalSceneScaleM = 2.0;
                dt_body.x = std::clamp(radial_div * kNominalSceneScaleM, -0.06, 0.06);
                dt_body.y = std::clamp((res_u / fx) * kNominalSceneScaleM, -0.05, 0.05);
                dt_body.z = std::clamp((res_v / fy) * kNominalSceneScaleM, -0.03, 0.03);
                mono_state_.T_world_body.t = mono_state_.T_world_body.t +
                    (mono_state_.T_world_body.so3 * dt_body);
            }

            const double baseline = dt_body.norm();

            // Keyframe-baseline two-view triangulation: track against anchor keyframe when baseline >= 0.06m
            // so we obtain true per-feature 3D depth variation instead of projecting onto a flat billboard plane!
            struct DepthAnchor { double u, v, inv_z; };
            std::vector<DepthAnchor> depth_anchors;
            double scene_depth_m = 2.2;

            if (!has_mono_anchor_kf_) {
                mono_anchor_kf_rgb_ = rgb;
                mono_anchor_kf_pose_ = mono_state_.T_world_body;
                has_mono_anchor_kf_ = true;
            } else {
                const double kf_base_m = (mono_state_.T_world_body.t - mono_anchor_kf_pose_.t).norm();
                const double kf_rot_d =
                    (mono_anchor_kf_pose_.so3.inverse() * mono_state_.T_world_body.so3).log().norm() * math::kRadToDeg;
                if (kf_base_m >= 0.06) {
                    auto kf_tracks = trackSparseFeaturesLK(mono_anchor_kf_rgb_, rgb);
                    const math::Vec3d c0_w = mono_anchor_kf_pose_.t;
                    const math::Vec3d c1_w = mono_state_.T_world_body.t;
                    std::vector<double> tri_depths;
                    for (const auto& f : kf_tracks) {
                        const math::Vec3d ray0_b(1.0, -(f.u0 - cx) / fx, -(f.v0 - cy) / fy);
                        const math::Vec3d ray1_b(1.0, -(f.u1 - cx) / fx, -(f.v1 - cy) / fy);
                        const math::Vec3d ray0_w = mono_anchor_kf_pose_.so3 * ray0_b;
                        const math::Vec3d ray1_w = mono_state_.T_world_body.so3 * ray1_b;
                        double d1 = 0.0, pdeg = 0.0;
                        if (triangulateTwoViewDepth(ray0_w, ray1_w, c0_w, c1_w, d1, pdeg)) {
                            const double z_cam = std::clamp(d1 / ray1_b.norm(), 0.45, 7.0);
                            depth_anchors.push_back({f.u1, f.v1, 1.0 / z_cam});
                            tri_depths.push_back(z_cam);
                        }
                    }
                    if (!tri_depths.empty()) {
                        size_t mid = tri_depths.size() / 2;
                        std::nth_element(tri_depths.begin(), tri_depths.begin() + mid, tri_depths.end());
                        scene_depth_m = tri_depths[mid];
                    }
                    if (kf_base_m >= 0.30 || kf_rot_d >= 18.0 || kf_tracks.size() < 12) {
                        mono_anchor_kf_rgb_ = rgb;
                        mono_anchor_kf_pose_ = mono_state_.T_world_body;
                    }
                } else if (kf_rot_d >= 20.0) {
                    mono_anchor_kf_rgb_ = rgb;
                    mono_anchor_kf_pose_ = mono_state_.T_world_body;
                }
            }

            // Fallback frame-to-frame parallax depth anchors when keyframe baseline is still building
            if (depth_anchors.size() < 4 && baseline > 0.004) {
                std::vector<double> depths;
                depths.reserve(inliers.size());
                for (const auto& f : inliers) {
                    const double rot_u = dyaw * fx;
                    const double rot_v = -dpitch * fy;
                    const double ppx = std::hypot(f.du - rot_u, f.dv - rot_v);
                    if (ppx > 0.5) {
                        const double z_est = std::clamp((fx * baseline) / ppx, 0.55, 6.0);
                        depths.push_back(z_est);
                        depth_anchors.push_back({f.u1, f.v1, 1.0 / z_est});
                    }
                }
                if (!depths.empty()) {
                    size_t mid = depths.size() / 2;
                    std::nth_element(depths.begin(), depths.begin() + mid, depths.end());
                    scene_depth_m = depths[mid];
                }
            }

            // Emit semi-dense colorized points using inverse-distance-weighted triangulated depth
            // (real 3D variation across foreground/background instead of a single flat plane)
            const double inv_default_z = 1.0 / scene_depth_m;
            const double sigma2 = std::max(100.0, static_cast<double>(w * w) * 0.025);
            const int stride_px = std::max(8, w / 48);
            for (int y = 8; y < h - 8; y += stride_px) {
                for (int x = 8; x < w - 8; x += stride_px) {
                    size_t pix = static_cast<size_t>(y * w + x);
                    double gx = std::abs(static_cast<double>(rgb.gray_bytes[pix + 1]) -
                                         static_cast<double>(rgb.gray_bytes[pix - 1]));
                    double gy = std::abs(static_cast<double>(rgb.gray_bytes[pix + w]) -
                                         static_cast<double>(rgb.gray_bytes[pix - w]));
                    if (gx + gy < 18.0) continue;

                    double z_cam = scene_depth_m;
                    if (!depth_anchors.empty()) {
                        double w_sum = 0.05;  // weak prior toward median scene depth far from anchors
                        double iz_sum = 0.05 * inv_default_z;
                        for (const auto& da : depth_anchors) {
                            const double dx = static_cast<double>(x) - da.u;
                            const double dy = static_cast<double>(y) - da.v;
                            const double d2 = dx * dx + dy * dy;
                            if (d2 < sigma2 * 4.0) {
                                const double wk = 1.0 / (1.0 + d2 / sigma2);
                                w_sum += wk;
                                iz_sum += wk * da.inv_z;
                            }
                        }
                        z_cam = std::clamp(w_sum / std::max(1e-4, iz_sum), 0.45, 7.0);
                    }

                    const double x_cam = (static_cast<double>(x) - cx) * z_cam / fx;
                    const double y_cam = (static_cast<double>(y) - cy) * z_cam / fy;

                    core::LidarPointXYZIRT p;
                    p.x = z_cam;
                    p.y = -x_cam;
                    p.z = -y_cam;
                    p.range_m = static_cast<float>(std::sqrt(p.x * p.x + p.y * p.y + p.z * p.z));
                    p.timestamp_sec = rgb.timestamp_sec;
                    p.intensity = static_cast<float>(std::min(255.0, gx + gy));
                    if (rgb.rgb_bytes.size() >= static_cast<size_t>(w * h * 3)) {
                        p.r = rgb.rgb_bytes[pix * 3 + 0];
                        p.g = rgb.rgb_bytes[pix * 3 + 1];
                        p.b = rgb.rgb_bytes[pix * 3 + 2];
                        p.colorized = true;
                    }
                    out_body_frame.points.push_back(p);
                    math::Vec3d pw = mono_state_.T_world_body.transform(math::Vec3d(p.x, p.y, p.z));
                    p.x = pw.x; p.y = pw.y; p.z = pw.z;
                    out_world_frame.points.push_back(p);
                }
            }
            out_metrics.visual_update_applied = true;
        }
    }

    // Emit proper keyframes so WAL, trajectory, and Tier-2 cleanup work for Monocular-only!
    const double kf_trans = (mono_state_.T_world_body.t - last_mono_kf_pose_.t).norm();
    const double kf_rot_deg =
        (last_mono_kf_pose_.so3.inverse() * mono_state_.T_world_body.so3).log().norm() * math::kRadToDeg;
    if (!out_body_frame.points.empty() && (!has_mono_kf_ || kf_trans >= 0.20 || kf_rot_deg >= 10.0)) {
        out_metrics.keyframe_emitted = true;
        last_mono_kf_pose_ = mono_state_.T_world_body;
        has_mono_kf_ = true;
    }

    prev_mono_frame_ = rgb;
    has_prev_mono_frame_ = true;
    mono_state_.timestamp_sec = rgb.timestamp_sec;
    mono_state_.status = core::TrackingStatus::TRACKING_LIVO;
    mono_trajectory_.push_back(mono_state_);
    agnostic_status_.monocular_frames_tracked++;
    agnostic_status_.frames_processed++;
    out_metrics.frames_processed = mono_trajectory_.size();
    return true;
}

bool SensorAgnosticSlamEngine::processUniversalBundle(const UniversalSensorBundle& bundle,
                                                      core::LidarFrame& out_body_frame,
                                                      core::LidarFrame& out_world_frame,
                                                      EstimatorMetrics& out_metrics) {
    const uint32_t mask = bundle.activeChannelMask();
    agnostic_status_.active_channels = mask;
    agnostic_status_.mode_summary = describeChannelMask(mask);

    if (mask == SENSOR_NONE) return false;

    // 1. If an asynchronous IDepthProvider (Core ML / ONNX-TRT) is attached and we have RGB, submit it
    std::optional<sensors::DepthFrame> active_depth = bundle.depth_frame;
    if (!active_depth.has_value() && depth_provider_ && depth_provider_->isAvailable() && bundle.rgb_frame.has_value()) {
        depth_provider_->submitRgbFrame(bundle.rgb_frame.value(), cam_extrinsics_.T_cam_lidar);
        sensors::DepthFrame inferred;
        if (depth_provider_->popLatestDepthFrame(inferred) && inferred.valid()) {
            if (bundle.lidar_frame.has_value() && !bundle.lidar_frame->points.empty()) {
                sensors::LidarAnchoredDepthAligner::anchorToLidarPoints(
                    inferred, bundle.lidar_frame->points, cam_extrinsics_.T_cam_lidar);
            }
            if (inferred.is_metric_anchored || inferred.units == sensors::DepthUnits::METERS) {
                active_depth = std::move(inferred);
            }
        }
    }

    // 2. Build unified SyncBundle for AvSlamEngine
    sync::SyncBundle sync_bundle;
    sync_bundle.imu_measurements = bundle.imu_measurements;
    sync_bundle.has_valid_imu_coverage = (bundle.imu_measurements.size() >= 2);
    sync_bundle.rgb_frame = bundle.rgb_frame;

    const bool has_primary_lidar = (bundle.lidar_frame.has_value() && !bundle.lidar_frame->points.empty());
    size_t lidar_count = has_primary_lidar ? 1 : 0;
    for (const auto& ex : bundle.extra_lidar_frames) {
        if (!ex.frame.points.empty()) lidar_count++;
    }
    size_t cam_count = (bundle.rgb_frame.has_value() && !bundle.rgb_frame->rgb_bytes.empty()) ? 1 : 0;
    for (const auto& ex : bundle.extra_rgb_frames) {
        if (!ex.frame.rgb_bytes.empty()) cam_count++;
    }
    size_t depth_count = (active_depth.has_value() && active_depth->valid()) ? 1 : 0;
    for (const auto& ex : bundle.extra_depth_frames) {
        if (ex.frame.valid()) depth_count++;
    }
    size_t gnss_count = (bundle.gnss_fix.has_value() && bundle.gnss_fix->valid) ? 1 : 0;
    for (const auto& g : bundle.extra_gnss_fixes) {
        if (g.valid) gnss_count++;
    }
    agnostic_status_.active_lidar_count = lidar_count;
    agnostic_status_.active_depth_count = depth_count;
    agnostic_status_.active_camera_count = cam_count;
    agnostic_status_.active_gnss_count = gnss_count;
    if (lidar_count > 1 || depth_count > 1 || cam_count > 1 || gnss_count > 1) {
        std::string multi = agnostic_status_.mode_summary;
        if (lidar_count > 1) multi += " [LiDAR x" + std::to_string(lidar_count) + "]";
        if (depth_count > 1) multi += " [Depth x" + std::to_string(depth_count) + "]";
        if (cam_count > 1)   multi += " [Cam x" + std::to_string(cam_count) + "]";
        if (gnss_count > 1)  multi += " [RTK x" + std::to_string(gnss_count) + "]";
        agnostic_status_.mode_summary = multi;
    }

    const bool has_lidar = (lidar_count > 0);
    bool has_geometry = false;
    size_t promoted_extra_idx = static_cast<size_t>(-1);

    if (has_lidar) {
        // CRITICAL: Keep primary LiDAR geometry 100% pure for AvSlamEngine LIO so:
        //  1) If Primary LiDAR is OFF/unplugged and only LiDAR #2..N is streaming, promote it directly
        //     into the primary LIO slot with its real frame_id and sweep timestamps!
        //  2) Any remaining secondary LiDARs are aligned & fused AFTER core_engine_.processBundle() in
        //     Primary's clean, motion-compensated BODY frame so cross-sensor clock offsets and
        //     un-deskewed turn skew NEVER poison Primary odometry or double-wall the surfel map!
        if (has_primary_lidar) {
            sync_bundle.lidar_frame = bundle.lidar_frame.value();
        } else {
            for (size_t i = 0; i < bundle.extra_lidar_frames.size(); ++i) {
                const auto& ex = bundle.extra_lidar_frames[i];
                if (!ex.frame.points.empty()) {
                    promoted_extra_idx = i;
                    sync_bundle.lidar_frame = ex.frame;
                    if (sync_bundle.lidar_frame.frame_id == 0) {
                        sync_bundle.lidar_frame.frame_id = bundle.sequence_id;
                    }
                    if (sync_bundle.lidar_frame.timestamp_end_sec <= 0.0) {
                        sync_bundle.lidar_frame.timestamp_start_sec = bundle.timestamp_sec;
                        sync_bundle.lidar_frame.timestamp_end_sec = bundle.timestamp_sec;
                    }
                    break;
                }
            }
        }
        has_geometry = !sync_bundle.lidar_frame.points.empty();
        if (active_depth.has_value() && active_depth->valid()) {
            agnostic_status_.depth_frames_fused++;
        }
    } else if (active_depth.has_value() && active_depth->valid()) {
        // Depth-only / RGB-D standalone mode (e.g. Orbbec Gemini 336L without LiDAR):
        // Range-gate stereo depth to 0.30..4.50 m (avoids quadratic far-field stereo noise)
        // and convert optical camera coordinates (+Z fwd, +X right, +Y down) to FLU body frame
        // (+X fwd, +Y left, +Z up) so AvSlamEngine gravity/floor leveling & ICP work natively.
        auto depth_pts_cam = sensors::LidarAnchoredDepthAligner::backProjectToPointCloud(
            active_depth.value(), bundle.rgb_frame, 4, 0.30f, 4.50f, 0.30f);
        if (!depth_pts_cam.empty()) {
            sync_bundle.lidar_frame.frame_id = bundle.sequence_id;
            sync_bundle.lidar_frame.timestamp_start_sec = active_depth->timestamp_sec;
            sync_bundle.lidar_frame.timestamp_end_sec = active_depth->timestamp_sec;
            sync_bundle.lidar_frame.points.reserve(depth_pts_cam.size());
            for (auto& pt : depth_pts_cam) {
                const double x_cam = pt.x;
                const double y_cam = pt.y;
                const double z_cam = pt.z;
                pt.x = z_cam;
                pt.y = -x_cam;
                pt.z = -y_cam;
                sync_bundle.lidar_frame.points.push_back(pt);
            }
            has_geometry = true;
            agnostic_status_.depth_frames_fused++;

            // Multi-Depth Fusion: merge any auxiliary depth cameras into the unified FLU point cloud
            for (const auto& ex_d : bundle.extra_depth_frames) {
                if (!ex_d.frame.valid()) continue;
                auto ex_pts = sensors::LidarAnchoredDepthAligner::backProjectToPointCloud(
                    ex_d.frame, ex_d.paired_rgb, 4, 0.30f, 4.50f, 0.30f);
                for (auto& pt : ex_pts) {
                    math::Vec3d flu(pt.z, -pt.x, -pt.y);
                    math::Vec3d pf = ex_d.T_primary_depth.transform(flu);
                    pt.x = pf.x; pt.y = pf.y; pt.z = pf.z;
                    sync_bundle.lidar_frame.points.push_back(pt);
                }
                agnostic_status_.depth_frames_fused++;
            }

            // If no hardware IMU is attached during Depth-only mode, synthesize a smooth
            // optical-flow gyro prior from consecutive RGB frames so rotations don't slip!
            if (sync_bundle.imu_measurements.size() < 2 && bundle.rgb_frame.has_value()) {
                if (has_prev_depth_rgb_) {
                    double dt = active_depth->timestamp_sec - last_depth_rgb_ts_;
                    if (dt > 0.005 && dt < 0.25) {
                        auto inliers = trackSparseFeaturesLK(prev_depth_rgb_, bundle.rgb_frame.value());
                        if (inliers.size() >= 8) {
                            double sdu = 0.0, sdv = 0.0;
                            for (const auto& f : inliers) { sdu += f.du; sdv += f.dv; }
                            double mdu = sdu / static_cast<double>(inliers.size());
                            double mdv = sdv / static_cast<double>(inliers.size());
                            double fx = std::max(150.0, bundle.rgb_frame->intrinsics.fx);
                            double fy = std::max(150.0, bundle.rgb_frame->intrinsics.fy);
                            double wz = (std::abs(mdu) > 0.35) ? std::clamp((mdu / fx) / dt, -2.5, 2.5) : 0.0;
                            double wy = (std::abs(mdv) > 0.35) ? std::clamp((-mdv / fy) / dt, -2.5, 2.5) : 0.0;
                            core::ImuMeasurement m0, m1;
                            m0.timestamp_sec = last_depth_rgb_ts_;
                            m1.timestamp_sec = active_depth->timestamp_sec;
                            m0.gyro_rads = m1.gyro_rads = math::Vec3d(0.0, wy, wz);
                            m0.accel_mps2 = m1.accel_mps2 = math::Vec3d(0.0, 0.0, 9.81);
                            sync_bundle.imu_measurements = {m0, m1};
                            sync_bundle.has_valid_imu_coverage = true;
                        }
                    }
                }
                prev_depth_rgb_ = bundle.rgb_frame.value();
                last_depth_rgb_ts_ = active_depth->timestamp_sec;
                has_prev_depth_rgb_ = true;
            }
        }
    }

    bool ok = false;
    if (has_geometry) {
        using_mono_fallback_ = false;
        const math::SE3d prev_pose = core_engine_.getCurrentState().T_world_body;
        const bool had_prev = (agnostic_status_.frames_processed > 0);
        ok = core_engine_.processBundle(sync_bundle, out_body_frame, out_world_frame, out_metrics);
        if (ok) {
            // Sanity guard for narrow-FOV Depth-only (336L) scans: prevent single-frame
            // velocity/gravity blowups (e.g. >0.35m or >25 deg jump in 33ms)
            if (!has_lidar && had_prev) {
                const math::SE3d cur_pose = core_engine_.getCurrentState().T_world_body;
                const double jump_m = (cur_pose.t - prev_pose.t).norm();
                const double jump_deg =
                    (prev_pose.so3.inverse() * cur_pose.so3).log().norm() * math::kRadToDeg;
                if (jump_m > 0.35 || jump_deg > 25.0 || !std::isfinite(jump_m)) {
                    core_engine_.resetPose(prev_pose);
                    out_world_frame.points.clear();
                    out_metrics.keyframe_emitted = false;
                    return false;
                }
            }
            // Post-LIO Zero-Ghosting Multi-LiDAR Fusion in Primary's clean motion-compensated BODY frame:
            // Secondary sweeps are aligned against deskewed Primary out_body_frame so cross-sensor clock
            // offsets NEVER shear Primary deskewing or corrupt Primary surfel odometry!
            if (has_lidar && !bundle.extra_lidar_frames.empty() && !out_body_frame.points.empty()) {
                const auto cur_state = core_engine_.getCurrentState();
                const auto& rig_cfg = core_engine_.sensorRigConfig();
                const double min_r = rig_cfg.noise.min_valid_range_m;
                const double max_r = rig_cfg.noise.max_valid_range_m;
                const math::SE3d T_body_primary_lidar = rig_cfg.T_imu_lidar;

                // Snapshot pure Primary body cloud before appending secondary points
                const std::vector<core::LidarPointXYZIRT> primary_body_ref = out_body_frame.points;

                for (size_t ex_idx = 0; ex_idx < bundle.extra_lidar_frames.size(); ++ex_idx) {
                    if (ex_idx == promoted_extra_idx) continue;  // Already drove Primary LIO!
                    const auto& ex = bundle.extra_lidar_frames[ex_idx];
                    if (ex.frame.points.empty()) continue;

                    // Host-clock staleness guard: drop secondary sweeps > 0.30s behind Primary
                    if (bundle.host_receive_time_sec > 0.0 && ex.host_receive_time_sec > 0.0 &&
                        std::abs(bundle.host_receive_time_sec - ex.host_receive_time_sec) > 0.30) {
                        continue;
                    }

                    // Range-filter secondary cloud & transform by secondary's own DIFOP T_imu_lidar if available
                    std::vector<core::LidarPointXYZIRT> sec_clean;
                    sec_clean.reserve(ex.frame.points.size());
                    for (const auto& pt : ex.frame.points) {
                        if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) continue;
                        const double r = std::sqrt(pt.x * pt.x + pt.y * pt.y + pt.z * pt.z);
                        if (r < min_r || r > max_r) continue;
                        core::LidarPointXYZIRT cp = pt;
                        if (ex.has_sec_factory_calib) {
                            const math::Vec3d pb = ex.T_sec_imu_lidar.transform(math::Vec3d(pt.x, pt.y, pt.z));
                            cp.x = pb.x; cp.y = pb.y; cp.z = pb.z;
                        }
                        cp.colorized = false;
                        sec_clean.push_back(cp);
                    }
                    if (sec_clean.size() < 150) continue;

                    // Nominal transform into Primary BODY frame (maps secondary -> primary lidar -> primary body)
                    const math::SE3d T_nom_body_sec = T_body_primary_lidar * ex.T_primary_sensor;
                    math::SE3d T_body_sec = T_nom_body_sec;
                    bool verified_for_fusion = !ex.auto_calibrate_extrinsic;

                    if (ex.auto_calibrate_extrinsic && !ex.sensor_id.empty()) {
                        auto& cal = lidar_extrinsic_calib_[ex.sensor_id];
                        if (!cal.locked) {
                            cal.attempts++;
                            if ((cal.attempts <= 2 || (cal.attempts % 3 == 0)) && primary_body_ref.size() >= 150) {
                                std::vector<math::SE3d> guesses;
                                if (cal.confirm_count > 0) {
                                    guesses.push_back(cal.pending_T_primary_sensor);
                                }
                                guesses.push_back(T_nom_body_sec);
                                guesses.push_back(math::SE3d::Identity());

                                if (ex.has_sec_gravity && ex.sec_gravity_body.norm() > 5.0) {
                                    // Analytical Roll+Pitch lock using Secondary's own IMU gravity vs Primary body up!
                                    const math::Vec3d g_sec_up = ex.sec_gravity_body.normalized();
                                    const math::Vec3d g_prim_up =
                                        (cur_state.T_world_body.so3.inverse() * math::Vec3d(0.0, 0.0, 1.0)).normalized();
                                    const math::SO3d R_tilt = rotationBetweenUnitVectors(g_sec_up, g_prim_up);
                                    for (int k = 0; k < 12; ++k) {
                                        const double yaw = static_cast<double>(k) * (2.0 * 3.14159265358979323846 / 12.0);
                                        const math::SO3d R_yaw = math::SO3d::exp(g_prim_up * yaw);
                                        guesses.push_back(math::SE3d(R_yaw * R_tilt, ex.T_primary_sensor.t));
                                    }
                                } else {
                                    // Full 3D Roll + Pitch + Yaw search (covers upright, 45° ScanAR, 90° side, 180° inverted!)
                                    const double roll_degs[]  = {0.0, 90.0, -90.0, 180.0};
                                    const double pitch_degs[] = {0.0, 45.0, -45.0, 90.0};
                                    for (double r_deg : roll_degs) {
                                        const math::SO3d R_roll = math::SO3d::exp(math::Vec3d(r_deg * math::kDegToRad, 0.0, 0.0));
                                        for (double p_deg : pitch_degs) {
                                            if (r_deg != 0.0 && (p_deg == 90.0 || p_deg == -45.0)) continue;
                                            const math::SO3d R_pitch = math::SO3d::exp(math::Vec3d(0.0, p_deg * math::kDegToRad, 0.0));
                                            const int n_yaw = (r_deg == 0.0 && p_deg == 0.0) ? 12 : 8;
                                            for (int k = 0; k < n_yaw; ++k) {
                                                const double yaw = static_cast<double>(k) * (2.0 * 3.14159265358979323846 / static_cast<double>(n_yaw));
                                                const math::SO3d R_yaw = math::SO3d::exp(math::Vec3d(0.0, 0.0, yaw));
                                                guesses.push_back(math::SE3d(R_yaw * R_pitch * R_roll, ex.T_primary_sensor.t));
                                            }
                                        }
                                    }
                                }

                                backend::GicpVerificationResult best_ver{};
                                double best_score = 1e9;
                                for (const auto& g : guesses) {
                                    auto ver = multi_lidar_gicp_.verifyLoopConstraint(sec_clean, primary_body_ref, g);
                                    if (ver.verified && ver.fitness_rmse_m <= 0.060 && ver.inlier_overlap_ratio >= 0.42) {
                                        const double sc = ver.fitness_rmse_m / std::max(0.1, ver.inlier_overlap_ratio);
                                        if (sc < best_score) {
                                            best_score = sc;
                                            best_ver = ver;
                                            if (ver.fitness_rmse_m <= 0.035 && ver.inlier_overlap_ratio >= 0.55) break;
                                        }
                                    }
                                }

                                if (best_ver.verified) {
                                    if (cal.confirm_count == 0) {
                                        cal.pending_T_primary_sensor = best_ver.T_target_source;
                                        cal.confirm_count = 1;
                                        cal.rmse_m = best_ver.fitness_rmse_m;
                                        cal.overlap_ratio = best_ver.inlier_overlap_ratio;
                                    } else {
                                        const math::SE3d d_conf = cal.pending_T_primary_sensor.inverse() * best_ver.T_target_source;
                                        const double d_rot = d_conf.so3.log().norm() * math::kRadToDeg;
                                        const double d_tr  = d_conf.t.norm();
                                        if (d_rot < 5.0 && d_tr < 0.10) {
                                            cal.T_primary_sensor = best_ver.T_target_source;
                                            cal.rmse_m = best_ver.fitness_rmse_m;
                                            cal.overlap_ratio = best_ver.inlier_overlap_ratio;
                                            cal.consecutive_failures = 0;
                                            cal.confirm_count++;
                                            cal.locked = true;
                                        } else {
                                            cal.pending_T_primary_sensor = best_ver.T_target_source;
                                            cal.confirm_count = 1;
                                        }
                                    }
                                }
                            }
                            if (!cal.locked) continue;
                            T_body_sec = cal.T_primary_sensor;
                            verified_for_fusion = true;
                        } else {
                            // Already locked: fast single-guess refinement + strict anti-jump gate + rigid-rig smoothing
                            auto ver = multi_lidar_gicp_.verifyLoopConstraint(sec_clean, primary_body_ref, cal.T_primary_sensor);
                            if (ver.verified && ver.fitness_rmse_m <= 0.065 && ver.inlier_overlap_ratio >= 0.36) {
                                const math::SE3d delta = cal.T_primary_sensor.inverse() * ver.T_target_source;
                                const double d_rot_deg = delta.so3.log().norm() * math::kRadToDeg;
                                const double d_trans_m = delta.t.norm();
                                if (d_rot_deg > 12.0 || d_trans_m > 0.25) {
                                    // Reject sudden false-wall slip instead of baking tilted ghosts into the map!
                                    cal.consecutive_failures++;
                                    if (cal.consecutive_failures >= 6) {
                                        cal.locked = false;
                                        cal.confirm_count = 0;
                                        cal.consecutive_failures = 0;
                                    }
                                    continue;
                                }
                                // Smooth small jitter on rigid mounts (alpha=0.25); follow handheld motion smoothly (alpha=0.70)
                                const double alpha = (d_rot_deg < 3.0 && d_trans_m < 0.06) ? 0.25 : 0.70;
                                cal.T_primary_sensor = math::SE3d::interpolate(cal.T_primary_sensor, ver.T_target_source, alpha);
                                cal.rmse_m = ver.fitness_rmse_m;
                                cal.overlap_ratio = ver.inlier_overlap_ratio;
                                cal.consecutive_failures = 0;
                                T_body_sec = cal.T_primary_sensor;
                                verified_for_fusion = true;
                            } else {
                                cal.consecutive_failures++;
                                if (cal.consecutive_failures >= 6) {
                                    cal.locked = false;
                                    cal.confirm_count = 0;
                                    cal.consecutive_failures = 0;
                                }
                                continue;
                            }
                        }
                    }

                    if (!verified_for_fusion) continue;

                    const math::SE3d T_world_sec = cur_state.T_world_body * T_body_sec;
                    const math::SE3d T_lidar_body = rig_cfg.T_imu_lidar.inverse();
                    const bool can_primary_color =
                        bundle.rgb_frame.has_value() && cam_extrinsics_.verified &&
                        bundle.rgb_frame->intrinsics.width > 16 && bundle.rgb_frame->intrinsics.height > 16 &&
                        bundle.rgb_frame->rgb_bytes.size() >=
                            static_cast<size_t>(bundle.rgb_frame->intrinsics.width * bundle.rgb_frame->intrinsics.height * 3);
                    const math::SE3d T_prim_cam_body = cam_extrinsics_.T_cam_lidar * T_lidar_body;

                    out_body_frame.points.reserve(out_body_frame.points.size() + sec_clean.size());
                    out_world_frame.points.reserve(out_world_frame.points.size() + sec_clean.size());
                    for (const auto& sp : sec_clean) {
                        core::LidarPointXYZIRT pb = sp;
                        const math::Vec3d vb = T_body_sec.transform(math::Vec3d(sp.x, sp.y, sp.z));
                        pb.x = vb.x; pb.y = vb.y; pb.z = vb.z;

                        core::LidarPointXYZIRT pw = pb;
                        const math::Vec3d vw = T_world_sec.transform(math::Vec3d(sp.x, sp.y, sp.z));
                        pw.x = vw.x; pw.y = vw.y; pw.z = vw.z;

                        if (can_primary_color) {
                            const math::Vec3d pc = T_prim_cam_body.transform(vb);
                            if (pc.z > 0.25 && pc.z < 25.0) {
                                const math::Vec2d uv = bundle.rgb_frame->intrinsics.project(pc, true);
                                const int u = static_cast<int>(std::round(uv.x));
                                const int v = static_cast<int>(std::round(uv.y));
                                const int cw = bundle.rgb_frame->intrinsics.width;
                                const int ch = bundle.rgb_frame->intrinsics.height;
                                if (u >= 2 && v >= 2 && u < cw - 2 && v < ch - 2) {
                                    const size_t ridx = static_cast<size_t>((v * cw + u) * 3);
                                    pb.r = pw.r = bundle.rgb_frame->rgb_bytes[ridx + 0];
                                    pb.g = pw.g = bundle.rgb_frame->rgb_bytes[ridx + 1];
                                    pb.b = pw.b = bundle.rgb_frame->rgb_bytes[ridx + 2];
                                    pb.colorized = pw.colorized = true;
                                }
                            }
                        }
                        if (!pb.colorized) {
                            const uint8_t shade = static_cast<uint8_t>(std::clamp(55.0f + pb.intensity * 0.55f, 45.0f, 195.0f));
                            pb.r = pw.r = shade;
                            pb.g = pw.g = shade;
                            pb.b = pw.b = shade;
                        }
                        out_body_frame.points.push_back(pb);
                        out_world_frame.points.push_back(pw);
                    }
                }
            }

            // Multi-Camera Colorization: colorize any points outside the primary camera's FOV
            // using auxiliary cameras in bundle.extra_rgb_frames (360-deg multi-cam coverage!)
            if (!bundle.extra_rgb_frames.empty() && out_body_frame.points.size() == out_world_frame.points.size()) {
                const math::SE3d T_lidar_body = core_engine_.sensorRigConfig().T_imu_lidar.inverse();
                for (const auto& ex_cam : bundle.extra_rgb_frames) {
                    const auto& rgb = ex_cam.frame;
                    const int cw = rgb.intrinsics.width;
                    const int ch = rgb.intrinsics.height;
                    if (cw <= 0 || ch <= 0 || rgb.rgb_bytes.size() < static_cast<size_t>(cw * ch * 3)) continue;
                    const math::SE3d T_cam_body = ex_cam.T_cam_lidar * T_lidar_body;
                    for (size_t i = 0; i < out_body_frame.points.size(); ++i) {
                        if (out_world_frame.points[i].colorized) continue;
                        const auto& pb = out_body_frame.points[i];
                        math::Vec3d pc = T_cam_body.transform(math::Vec3d(pb.x, pb.y, pb.z));
                        if (pc.z < 0.25 || pc.z > 25.0) continue;
                        math::Vec2d uv = rgb.intrinsics.project(pc, false);
                        int u = static_cast<int>(std::round(uv.x));
                        int v = static_cast<int>(std::round(uv.y));
                        if (u < 2 || v < 2 || u >= cw - 2 || v >= ch - 2) continue;
                        size_t ridx = static_cast<size_t>((v * cw + u) * 3);
                        out_body_frame.points[i].r = out_world_frame.points[i].r = rgb.rgb_bytes[ridx + 0];
                        out_body_frame.points[i].g = out_world_frame.points[i].g = rgb.rgb_bytes[ridx + 1];
                        out_body_frame.points[i].b = out_world_frame.points[i].b = rgb.rgb_bytes[ridx + 2];
                        out_body_frame.points[i].colorized = out_world_frame.points[i].colorized = true;
                    }
                }
            }
            agnostic_status_.frames_processed++;
        }
    } else if (bundle.rgb_frame.has_value()) {
        ok = runMonocularDirectStep(bundle.rgb_frame.value(), bundle.imu_measurements,
                                    out_body_frame, out_world_frame, out_metrics);
    }

    // 3. Apply geodetic GPS / RTK factor — when multiple GNSS/RTK receivers are active,
    // automatically pick the highest-accuracy fix (RTK_FIXED > RTK_FLOAT > DGPS > GPS_3D)
    if (ok) {
        const sensors::GnssRtkMeasurement* best_fix = nullptr;
        auto consider = [&](const sensors::GnssRtkMeasurement& g) {
            if (!g.valid) return;
            if (!best_fix || g.horizontal_sigma_m < best_fix->horizontal_sigma_m) {
                best_fix = &g;
            }
        };
        if (bundle.gnss_fix.has_value()) consider(bundle.gnss_fix.value());
        for (const auto& g : bundle.extra_gnss_fixes) consider(g);
        if (best_fix) {
            fuseGnssRtkMeasurement(*best_fix);
        }
    }
    return ok;
}

core::SlamState SensorAgnosticSlamEngine::getCurrentState() const {
    return using_mono_fallback_ ? mono_state_ : core_engine_.getCurrentState();
}

std::vector<core::SlamState> SensorAgnosticSlamEngine::getTrajectory() const {
    return using_mono_fallback_ ? mono_trajectory_ : core_engine_.getTrajectory();
}

}  // namespace slam
}  // namespace avscan
