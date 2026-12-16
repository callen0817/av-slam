#include "avscan/calibration/CameraLensCalibrator.hpp"
#include <algorithm>
#include <cctype>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <sstream>

namespace fs = std::filesystem;

namespace avscan {
namespace calibration {

namespace {

std::string sanitizeKey(const std::string& raw) {
    std::string out;
    out.reserve(raw.size());
    for (unsigned char c : raw) {
        if (std::isalnum(c)) out.push_back(static_cast<char>(std::toupper(c)));
        else if (c == '_' || c == '-') out.push_back('_');
    }
    return out.empty() ? "UNKNOWN_CAM" : out;
}

double regionMeanLuma(const std::vector<uint8_t>& gray, int w, int h, int x0, int y0, int x1, int y1) {
    x0 = std::clamp(x0, 0, w - 1);
    y0 = std::clamp(y0, 0, h - 1);
    x1 = std::clamp(x1, x0 + 1, w);
    y1 = std::clamp(y1, y0 + 1, h);
    double sum = 0.0;
    size_t cnt = 0;
    for (int y = y0; y < y1; y += 2) {
        const size_t row = static_cast<size_t>(y) * static_cast<size_t>(w);
        for (int x = x0; x < x1; x += 2) {
            sum += static_cast<double>(gray[row + static_cast<size_t>(x)]);
            cnt++;
        }
    }
    return (cnt > 0) ? (sum / static_cast<double>(cnt)) : 0.0;
}

}  // namespace

LensAutoDetectResult CameraLensCalibrator::detectCircularMaskAndLens(const std::vector<uint8_t>& gray,
                                                                     int width,
                                                                     int height,
                                                                     core::CameraIntrinsics& io_intrinsics) {
    LensAutoDetectResult res;
    if (width < 64 || height < 48 || gray.size() < static_cast<size_t>(width * height)) {
        return res;
    }

    const double cx0 = (io_intrinsics.cx > 1.0) ? io_intrinsics.cx : (width * 0.5);
    const double cy0 = (io_intrinsics.cy > 1.0) ? io_intrinsics.cy : (height * 0.5);

    const double center_mean = regionMeanLuma(gray, width, height, width / 4, height / 4, 3 * width / 4, 3 * height / 4);
    const int cw = std::max(8, width / 10);
    const int ch = std::max(8, height / 10);
    const double c_tl = regionMeanLuma(gray, width, height, 0, 0, cw, ch);
    const double c_tr = regionMeanLuma(gray, width, height, width - cw, 0, width, ch);
    const double c_bl = regionMeanLuma(gray, width, height, 0, height - ch, cw, height);
    const double c_br = regionMeanLuma(gray, width, height, width - cw, height - ch, width, height);
    const double corner_mean = 0.25 * (c_tl + c_tr + c_bl + c_br);

    res.center_luma = center_mean;
    res.corner_luma = corner_mean;

    // Require clear brightness contrast between center and corners (>= 3 of 4 corners dark/vignetted)
    int dark_corners = 0;
    const double corner_thresh = std::min(center_mean * 0.65, std::max(40.0, center_mean - 38.0));
    if (c_tl < corner_thresh) dark_corners++;
    if (c_tr < corner_thresh) dark_corners++;
    if (c_bl < corner_thresh) dark_corners++;
    if (c_br < corner_thresh) dark_corners++;

    if (center_mean < 20.0 || dark_corners < 3) {
        return res;
    }

    // Cast 72 radial rays (every 5 deg) outward from center so even 16:9 cropped circular fisheyes
    // (where R_circle > height/2, e.g. 185-deg ELP at 1280x720) get 30+ crisp boundary hits!
    const double max_ray_r = 0.52 * std::hypot(static_cast<double>(width), static_cast<double>(height));
    const double drop_thresh = std::max(corner_mean + 0.30 * (center_mean - corner_mean), 20.0);
    std::vector<double> hit_radii;
    std::vector<double> hit_x, hit_y;
    hit_radii.reserve(72);

    for (int k = 0; k < 72; ++k) {
        const double ang = static_cast<double>(k) * (2.0 * math::kPi / 72.0);
        const double ca = std::cos(ang);
        const double sa = std::sin(ang);
        // Walk inward from the image border to locate the outer edge of the bright image circle
        double max_r_in_bounds = max_ray_r;
        if (std::abs(ca) > 1e-6) {
            const double rx = (ca > 0.0) ? ((width - 2.0 - cx0) / ca) : ((1.0 - cx0) / ca);
            max_r_in_bounds = std::min(max_r_in_bounds, rx);
        }
        if (std::abs(sa) > 1e-6) {
            const double ry = (sa > 0.0) ? ((height - 2.0 - cy0) / sa) : ((1.0 - cy0) / sa);
            max_r_in_bounds = std::min(max_r_in_bounds, ry);
        }
        if (max_r_in_bounds < 0.25 * std::min(width, height)) continue;

        double found_r = -1.0;
        for (double r = max_r_in_bounds; r >= 0.20 * std::min(width, height); r -= 2.0) {
            const int px = static_cast<int>(std::round(cx0 + r * ca));
            const int py = static_cast<int>(std::round(cy0 + r * sa));
            if (px < 1 || py < 1 || px >= width - 1 || py >= height - 1) continue;
            const double v = static_cast<double>(gray[static_cast<size_t>(py * width + px)]);
            if (v >= drop_thresh) {
                found_r = r;
                break;
            }
        }
        // Only count rays that actually hit a dark border BEFORE the rectangular frame edge
        if (found_r > 0.0 && found_r < max_r_in_bounds - 6.0) {
            hit_radii.push_back(found_r);
            hit_x.push_back(cx0 + found_r * ca);
            hit_y.push_back(cy0 + found_r * sa);
        }
    }

    if (hit_radii.size() < 12) {
        return res;
    }

    std::vector<double> sorted_r = hit_radii;
    std::sort(sorted_r.begin(), sorted_r.end());
    const double med_r = sorted_r[sorted_r.size() / 2];

    // Verify circular consistency (low radial dispersion around med_r)
    std::vector<double> devs;
    devs.reserve(hit_radii.size());
    for (double r : hit_radii) devs.push_back(std::abs(r - med_r));
    std::sort(devs.begin(), devs.end());
    const double mad_r = devs[devs.size() / 2];

    if (mad_r > std::max(14.0, 0.09 * med_r) || med_r < 0.22 * std::min(width, height)) {
        return res;
    }

    // Refine center using symmetry of detected circle boundary points (mean of inlier points)
    double sum_x = 0.0, sum_y = 0.0;
    size_t inl = 0;
    for (size_t i = 0; i < hit_radii.size(); ++i) {
        if (std::abs(hit_radii[i] - med_r) <= std::max(12.0, 0.08 * med_r)) {
            sum_x += hit_x[i];
            sum_y += hit_y[i];
            inl++;
        }
    }
    const double est_cx = (inl >= 12) ? (0.5 * cx0 + 0.5 * (sum_x / static_cast<double>(inl))) : cx0;
    const double est_cy = (inl >= 12) ? (0.5 * cy0 + 0.5 * (sum_y / static_cast<double>(inl))) : cy0;

    // Conservative usable radius (inset 4% so blurred barrel ring is excluded while keeping overlap!)
    const double safe_r = med_r * 0.96;
    // Equidistant fisheye focal estimate: r = f * theta -> for 180..185 deg lens, theta_edge ~ 1.58 rad
    const double est_f = med_r / 1.58;

    res.circular_lens_detected = true;
    res.detected_model = core::LensModel::FISHEYE_EQUIDISTANT;
    res.circle_cx = est_cx;
    res.circle_cy = est_cy;
    res.circle_radius_px = safe_r;
    res.estimated_fx = est_f;
    res.estimated_fy = est_f;

    io_intrinsics.lens_model = core::LensModel::FISHEYE_EQUIDISTANT;
    io_intrinsics.cx = est_cx;
    io_intrinsics.cy = est_cy;
    io_intrinsics.fx = est_f;
    io_intrinsics.fy = est_f;
    io_intrinsics.valid_circle_cx = est_cx;
    io_intrinsics.valid_circle_cy = est_cy;
    io_intrinsics.valid_circle_radius_px = safe_r;
    return res;
}

bool CameraLensCalibrator::autoCalibrateMultiCamAngles(
    const std::vector<core::RgbFrame>& cam_frames,
    std::vector<MultiCamExtrinsicEstimate>& out_estimates,
    bool prefer_scanar_rtk3_45deg) {
    out_estimates.clear();
    const size_t N = cam_frames.size();
    if (N == 0) return false;

    // Ensure every frame has grayscale bytes and valid intrinsics
    std::vector<core::RgbFrame> frames = cam_frames;
    for (auto& f : frames) {
        const int w = f.intrinsics.width;
        const int h = f.intrinsics.height;
        if (w < 32 || h < 24) return false;
        if (f.gray_bytes.size() < static_cast<size_t>(w * h) && f.rgb_bytes.size() >= static_cast<size_t>(w * h * 3)) {
            f.gray_bytes.resize(static_cast<size_t>(w * h));
            for (size_t i = 0; i < static_cast<size_t>(w * h); ++i) {
                f.gray_bytes[i] = static_cast<uint8_t>(
                    (77u * f.rgb_bytes[i * 3 + 0] +
                     150u * f.rgb_bytes[i * 3 + 1] +
                     29u * f.rgb_bytes[i * 3 + 2]) >> 8);
            }
        }
        if (f.gray_bytes.size() < static_cast<size_t>(w * h)) return false;
        if (f.intrinsics.lens_model == core::LensModel::PINHOLE_RADTAN) {
            detectCircularMaskAndLens(f.gray_bytes, w, h, f.intrinsics);
        }
    }

    // Precompute local high-pass texture image (gray - local_mean) for each camera so overlap ZNCC
    // correlates actual horizontal wall/door/TV/frame features rather than the radially symmetric
    // white-ceiling-above-dark-walls brightness gradient (which previously caused a 50/50 flip between +120/-120 deg!).
    std::vector<std::vector<float>> hp_maps(N);
    for (size_t fi = 0; fi < N; ++fi) {
        const int w = frames[fi].intrinsics.width;
        const int h = frames[fi].intrinsics.height;
        const auto& g = frames[fi].gray_bytes;
        // Integral image for O(1) 17x17 box mean
        std::vector<double> integ(static_cast<size_t>(w + 1) * static_cast<size_t>(h + 1), 0.0);
        for (int y = 0; y < h; ++y) {
            double row_sum = 0.0;
            const size_t gr = static_cast<size_t>(y) * static_cast<size_t>(w);
            const size_t ir = static_cast<size_t>(y + 1) * static_cast<size_t>(w + 1);
            const size_t ip = static_cast<size_t>(y) * static_cast<size_t>(w + 1);
            for (int x = 0; x < w; ++x) {
                row_sum += static_cast<double>(g[gr + static_cast<size_t>(x)]);
                integ[ir + static_cast<size_t>(x + 1)] = integ[ip + static_cast<size_t>(x + 1)] + row_sum;
            }
        }
        auto& hp = hp_maps[fi];
        hp.resize(static_cast<size_t>(w) * static_cast<size_t>(h), 0.0f);
        constexpr int kRad = 10;
        for (int y = 0; y < h; ++y) {
            const int y0 = std::max(0, y - kRad);
            const int y1 = std::min(h, y + kRad + 1);
            const size_t r0 = static_cast<size_t>(y0) * static_cast<size_t>(w + 1);
            const size_t r1 = static_cast<size_t>(y1) * static_cast<size_t>(w + 1);
            const size_t out_r = static_cast<size_t>(y) * static_cast<size_t>(w);
            for (int x = 0; x < w; ++x) {
                const int x0 = std::max(0, x - kRad);
                const int x1 = std::min(w, x + kRad + 1);
                const double area = static_cast<double>((x1 - x0) * (y1 - y0));
                const double box = integ[r1 + static_cast<size_t>(x1)]
                                 - integ[r0 + static_cast<size_t>(x1)]
                                 - integ[r1 + static_cast<size_t>(x0)]
                                 + integ[r0 + static_cast<size_t>(x0)];
                hp[out_r + static_cast<size_t>(x)] =
                    static_cast<float>(static_cast<double>(g[out_r + static_cast<size_t>(x)]) - (box / area));
            }
        }
    }

    auto sampleHp = [&](size_t fi, double u, double v) -> double {
        const int w = frames[fi].intrinsics.width;
        const int h = frames[fi].intrinsics.height;
        const auto& hp = hp_maps[fi];
        const int x0 = std::clamp(static_cast<int>(std::floor(u)), 0, w - 2);
        const int y0 = std::clamp(static_cast<int>(std::floor(v)), 0, h - 2);
        const double fx = std::clamp(u - x0, 0.0, 1.0);
        const double fy = std::clamp(v - y0, 0.0, 1.0);
        const size_t r0 = static_cast<size_t>(y0 * w + x0);
        const size_t r1 = r0 + static_cast<size_t>(w);
        return (1.0 - fy) * ((1.0 - fx) * hp[r0] + fx * hp[r0 + 1]) +
               fy * ((1.0 - fx) * hp[r1] + fx * hp[r1 + 1]);
    };

    // Build a dense uniform Fibonacci sphere of 3600 unit world directions for sharp high-pass overlap ZNCC
    constexpr int kNumRays = 3600;
    std::vector<math::Vec3d> sphere_rays;
    sphere_rays.reserve(kNumRays);
    const double golden = math::kPi * (3.0 - std::sqrt(5.0));
    for (int i = 0; i < kNumRays; ++i) {
        const double z = 1.0 - (2.0 * (i + 0.5)) / static_cast<double>(kNumRays);
        const double r = std::sqrt(std::max(0.0, 1.0 - z * z));
        const double th = golden * i;
        sphere_rays.emplace_back(r * std::cos(th), r * std::sin(th), z);
    }

    auto makeCamRot = [](double roll_deg, double pitch_deg, double yaw_deg) -> math::SO3d {
        // R_rig_cam = Rz(yaw) * Ry(pitch) * Rx(roll) in FLU (+X fwd, +Y left, +Z up; pitch=-45 = +45 deg upward!)
        return math::SO3d::exp(math::Vec3d(0.0, 0.0, yaw_deg * math::kDegToRad)) *
               math::SO3d::exp(math::Vec3d(0.0, pitch_deg * math::kDegToRad, 0.0)) *
               math::SO3d::exp(math::Vec3d(roll_deg * math::kDegToRad, 0.0, 0.0));
    };

    auto scoreOverlapZncc = [&](size_t ia_idx, const math::SO3d& R_rig_a,
                                size_t ib_idx, const math::SO3d& R_rig_b) -> double {
        const auto& fa = frames[ia_idx];
        const auto& fb = frames[ib_idx];
        const math::SO3d R_a_rig = R_rig_a.inverse();
        const math::SO3d R_b_rig = R_rig_b.inverse();
        double sw = 0.0, sa = 0.0, sb = 0.0;
        std::vector<double> va, vb, vw;
        va.reserve(640);
        vb.reserve(640);
        vw.reserve(640);
        for (const auto& rw : sphere_rays) {
            const math::Vec3d ra = R_a_rig * rw;
            const math::Vec3d rb = R_b_rig * rw;
            double ua = 0.0, va_px = 0.0, ub = 0.0, vb_px = 0.0;
            if (!fa.intrinsics.projectFluPoint(ra, ua, va_px, true) ||
                !fa.intrinsics.isInsideValidMask(ua, va_px, 8.0)) continue;
            if (!fb.intrinsics.projectFluPoint(rb, ub, vb_px, true) ||
                !fb.intrinsics.isInsideValidMask(ub, vb_px, 8.0)) continue;
            // Weight wall/horizon band (|z| < 0.65) 3x higher than zenith ceiling so door/frame/TV edges dominate!
            const double w_ray = (std::abs(rw.z) < 0.65) ? 3.0 : 1.0;
            const double ha = sampleHp(ia_idx, ua, va_px);
            const double hb = sampleHp(ib_idx, ub, vb_px);
            va.push_back(ha);
            vb.push_back(hb);
            vw.push_back(w_ray);
            sw += w_ray;
            sa += w_ray * ha;
            sb += w_ray * hb;
        }
        if (va.size() < 40 || sw < 1e-3) return -1.0;
        const double ma = sa / sw;
        const double mb = sb / sw;
        double num = 0.0, da = 0.0, db = 0.0;
        for (size_t i = 0; i < va.size(); ++i) {
            const double x = va[i] - ma;
            const double y = vb[i] - mb;
            num += vw[i] * x * y;
            da += vw[i] * x * x;
            db += vw[i] * y * y;
        }
        if (da < 1e-3 || db < 1e-3) return -1.0;
        return num / std::sqrt(da * db);
    };

    // Determine optimal rig elevation pitch (-45 deg for ScanAR-RTK3 upward-tilted vs 0 deg horizontal)
    double best_pitch_deg = prefer_scanar_rtk3_45deg ? -45.0 : 0.0;
    if (N >= 2) {
        const double pitch_cands[3] = {-45.0, -30.0, 0.0};
        double best_pitch_score = -2.0;
        for (double pc : pitch_cands) {
            const math::SO3d R0 = makeCamRot(0.0, pc, 0.0);
            double s_pos = scoreOverlapZncc(0, R0, 1, makeCamRot(0.0, pc, 120.0));
            double s_neg = scoreOverlapZncc(0, R0, 1, makeCamRot(0.0, pc, -120.0));
            double s_best = std::max(s_pos, s_neg);
            if (prefer_scanar_rtk3_45deg && std::abs(pc + 45.0) < 1.0) s_best += 0.03;
            if (s_best > best_pitch_score) {
                best_pitch_score = s_best;
                best_pitch_deg = pc;
            }
        }
    }

    const math::SO3d R0 = makeCamRot(0.0, best_pitch_deg, 0.0);
    out_estimates.resize(N);

    // Cam 0 is the reference Front camera (yaw = 0 deg)
    out_estimates[0].cam_index = 0;
    out_estimates[0].roll_deg = 0.0;
    out_estimates[0].pitch_deg = best_pitch_deg;
    out_estimates[0].yaw_deg = 0.0;
    out_estimates[0].tx_m = 0.072;
    out_estimates[0].ty_m = 0.0;
    out_estimates[0].tz_m = -0.061;
    out_estimates[0].overlap_zncc = 1.0;
    out_estimates[0].valid = true;

    // For a 3-camera 360 rig (e.g. ScanAR-RTK3: 0 / +120 / -120 deg), evaluate the two physical
    // 120-deg assignments directly across ALL 3 pairwise overlaps (0-1, 0-2, and 1-2) using high-pass
    // wall-weighted ZNCC, then jointly fine-refine each yaw within +/-12 deg!
    if (N == 3) {
        const double score_pos_neg =
            scoreOverlapZncc(0, R0, 1, makeCamRot(0.0, best_pitch_deg,  120.0)) +
            scoreOverlapZncc(0, R0, 2, makeCamRot(0.0, best_pitch_deg, -120.0)) +
            scoreOverlapZncc(1, makeCamRot(0.0, best_pitch_deg,  120.0),
                             2, makeCamRot(0.0, best_pitch_deg, -120.0));
        const double score_neg_pos =
            scoreOverlapZncc(0, R0, 1, makeCamRot(0.0, best_pitch_deg, -120.0)) +
            scoreOverlapZncc(0, R0, 2, makeCamRot(0.0, best_pitch_deg,  120.0)) +
            scoreOverlapZncc(1, makeCamRot(0.0, best_pitch_deg, -120.0),
                             2, makeCamRot(0.0, best_pitch_deg,  120.0));

        double refined_yaw[3] = {
            0.0,
            (score_pos_neg >= score_neg_pos) ? 120.0 : -120.0,
            (score_pos_neg >= score_neg_pos) ? -120.0 : 120.0
        };
        double refined_sc[3] = {1.0, 0.0, 0.0};
        for (size_t j = 1; j < 3; ++j) {
            const size_t other = (j == 1) ? 2 : 1;
            const math::SO3d R_other = makeCamRot(0.0, best_pitch_deg, refined_yaw[other]);
            double best_yaw = refined_yaw[j];
            double best_sc = -4.0;
            for (int dy = -12; dy <= 12; dy += 2) {
                const double cand_y = refined_yaw[j] + static_cast<double>(dy);
                const math::SO3d R_cand = makeCamRot(0.0, best_pitch_deg, cand_y);
                const double sc = 0.5 * (scoreOverlapZncc(0, R0, j, R_cand) +
                                         scoreOverlapZncc(other, R_other, j, R_cand));
                if (sc > best_sc) {
                    best_sc = sc;
                    best_yaw = cand_y;
                }
            }
            refined_yaw[j] = best_yaw;
            refined_sc[j] = best_sc;
        }
        for (size_t j = 1; j < 3; ++j) {
            const double yrad = refined_yaw[j] * math::kDegToRad;
            out_estimates[j].cam_index = j;
            out_estimates[j].roll_deg = 0.0;
            out_estimates[j].pitch_deg = best_pitch_deg;
            out_estimates[j].yaw_deg = refined_yaw[j];
            out_estimates[j].tx_m = 0.072 * std::cos(yrad);
            out_estimates[j].ty_m = 0.072 * std::sin(yrad);
            out_estimates[j].tz_m = -0.061;
            out_estimates[j].overlap_zncc = refined_sc[j];
            out_estimates[j].valid = true;
        }
        return true;
    }

    // General N != 3 camera ring: require >= 60 deg separation from Cam 0 so cameras never pile up
    for (size_t j = 1; j < N; ++j) {
        double best_yaw = (N == 2) ? 180.0 : (360.0 * static_cast<double>(j) / static_cast<double>(N));
        double best_sc = -2.0;
        for (int yd = -180; yd < 180; yd += 15) {
            if (std::abs(yd) < 60) continue;
            const double sc = scoreOverlapZncc(0, R0, j, makeCamRot(0.0, best_pitch_deg, static_cast<double>(yd)));
            if (sc > best_sc) {
                best_sc = sc;
                best_yaw = static_cast<double>(yd);
            }
        }
        const double coarse_y = best_yaw;
        for (int dy = -12; dy <= 12; dy += 3) {
            const double cand_y = coarse_y + static_cast<double>(dy);
            const double sc = scoreOverlapZncc(0, R0, j, makeCamRot(0.0, best_pitch_deg, cand_y));
            if (sc > best_sc) {
                best_sc = sc;
                best_yaw = cand_y;
            }
        }
        while (best_yaw > 180.0) best_yaw -= 360.0;
        while (best_yaw < -180.0) best_yaw += 360.0;

        const double yrad = best_yaw * math::kDegToRad;
        out_estimates[j].cam_index = j;
        out_estimates[j].roll_deg = 0.0;
        out_estimates[j].pitch_deg = best_pitch_deg;
        out_estimates[j].yaw_deg = best_yaw;
        out_estimates[j].tx_m = 0.072 * std::cos(yrad);
        out_estimates[j].ty_m = 0.072 * std::sin(yrad);
        out_estimates[j].tz_m = -0.061;
        out_estimates[j].overlap_zncc = best_sc;
        out_estimates[j].valid = (best_sc > 0.15);
    }
    return true;
}

bool CameraLensCalibrator::saveCalibration(const std::string& calib_dir,
                                           const std::string& camera_key,
                                           const core::CameraIntrinsics& intr) {
    if (calib_dir.empty() || camera_key.empty()) return false;
    std::error_code ec;
    fs::create_directories(calib_dir, ec);
    fs::path p = fs::path(calib_dir) / (sanitizeKey(camera_key) + "_" +
                                        std::to_string(intr.width) + "x" + std::to_string(intr.height) + ".cal");
    std::ofstream out(p.string(), std::ios::trunc);
    if (!out.is_open()) return false;
    out << "width=" << intr.width << "\n"
        << "height=" << intr.height << "\n"
        << "lens_model=" << static_cast<int>(intr.lens_model) << "\n"
        << "fx=" << intr.fx << "\n"
        << "fy=" << intr.fy << "\n"
        << "cx=" << intr.cx << "\n"
        << "cy=" << intr.cy << "\n"
        << "d0=" << intr.dist_coeffs[0] << "\n"
        << "d1=" << intr.dist_coeffs[1] << "\n"
        << "d2=" << intr.dist_coeffs[2] << "\n"
        << "d3=" << intr.dist_coeffs[3] << "\n"
        << "d4=" << intr.dist_coeffs[4] << "\n"
        << "mask_cx=" << intr.valid_circle_cx << "\n"
        << "mask_cy=" << intr.valid_circle_cy << "\n"
        << "mask_r=" << intr.valid_circle_radius_px << "\n";
    return out.good();
}

bool CameraLensCalibrator::loadCalibration(const std::string& calib_dir,
                                           const std::string& camera_key,
                                           int expected_width,
                                           int expected_height,
                                           core::CameraIntrinsics& out_intr) {
    if (calib_dir.empty() || camera_key.empty()) return false;
    fs::path p = fs::path(calib_dir) / (sanitizeKey(camera_key) + "_" +
                                        std::to_string(expected_width) + "x" + std::to_string(expected_height) + ".cal");
    std::ifstream in(p.string());
    if (!in.is_open()) return false;
    core::CameraIntrinsics loaded = out_intr;
    std::string line;
    while (std::getline(in, line)) {
        auto eq = line.find('=');
        if (eq == std::string::npos) continue;
        const std::string k = line.substr(0, eq);
        const std::string v = line.substr(eq + 1);
        try {
            if (k == "width") loaded.width = std::stoi(v);
            else if (k == "height") loaded.height = std::stoi(v);
            else if (k == "lens_model") loaded.lens_model = static_cast<core::LensModel>(std::stoi(v));
            else if (k == "fx") loaded.fx = std::stod(v);
            else if (k == "fy") loaded.fy = std::stod(v);
            else if (k == "cx") loaded.cx = std::stod(v);
            else if (k == "cy") loaded.cy = std::stod(v);
            else if (k == "d0") loaded.dist_coeffs[0] = std::stod(v);
            else if (k == "d1") loaded.dist_coeffs[1] = std::stod(v);
            else if (k == "d2") loaded.dist_coeffs[2] = std::stod(v);
            else if (k == "d3") loaded.dist_coeffs[3] = std::stod(v);
            else if (k == "d4") loaded.dist_coeffs[4] = std::stod(v);
            else if (k == "mask_cx") loaded.valid_circle_cx = std::stod(v);
            else if (k == "mask_cy") loaded.valid_circle_cy = std::stod(v);
            else if (k == "mask_r") loaded.valid_circle_radius_px = std::stod(v);
        } catch (...) {}
    }
    if (loaded.width == expected_width && loaded.height == expected_height && loaded.fx > 10.0 && loaded.fy > 10.0) {
        out_intr = loaded;
        return true;
    }
    return false;
}

}  // namespace calibration
}  // namespace avscan
