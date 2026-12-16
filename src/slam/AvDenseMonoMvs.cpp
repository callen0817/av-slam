#include "avscan/slam/AvDenseMonoMvs.hpp"
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>

namespace avscan {
namespace slam {

namespace {

struct WorkView {
    int w{0};
    int h{0};
    float fx{100.0f}, fy{100.0f}, cx{80.0f}, cy{60.0f};
    core::CameraIntrinsics intr{};
    std::vector<float> gray;   // [w * h] in [0..255]
    std::vector<uint8_t> rgb;  // [w * h * 3]
};

bool buildWorkView(const core::RgbFrame& src, int target_w, WorkView& out) {
    const int sw = src.intrinsics.width;
    const int sh = src.intrinsics.height;
    if (sw < 32 || sh < 32) return false;
    const bool has_gray = (src.gray_bytes.size() >= static_cast<size_t>(sw * sh));
    const bool has_rgb = (src.rgb_bytes.size() >= static_cast<size_t>(sw * sh * 3));
    if (!has_gray && !has_rgb) return false;

    const int ds = std::max(1, sw / std::max(64, target_w));
    const int dw = sw / ds;
    const int dh = sh / ds;
    if (dw < 24 || dh < 24) return false;

    out.w = dw;
    out.h = dh;
    const float inv_ds = 1.0f / static_cast<float>(ds);
    out.fx = static_cast<float>(std::max(50.0, src.intrinsics.fx)) * inv_ds;
    out.fy = static_cast<float>(std::max(50.0, src.intrinsics.fy)) * inv_ds;
    // Account for box-filter pixel-center shift: pixel x averages [x*ds .. x*ds + ds - 1]
    const float center_shift = 0.5f * static_cast<float>(ds - 1);
    const float src_cx = static_cast<float>((src.intrinsics.cx > 1.0) ? src.intrinsics.cx : (sw * 0.5));
    const float src_cy = static_cast<float>((src.intrinsics.cy > 1.0) ? src.intrinsics.cy : (sh * 0.5));
    out.cx = (src_cx - center_shift) * inv_ds;
    out.cy = (src_cy - center_shift) * inv_ds;
    out.intr = src.intrinsics;
    out.intr.width = dw;
    out.intr.height = dh;
    out.intr.fx = out.fx;
    out.intr.fy = out.fy;
    out.intr.cx = out.cx;
    out.intr.cy = out.cy;
    if (src.intrinsics.valid_circle_radius_px > 10.0) {
        const double mcx = (src.intrinsics.valid_circle_cx > 1.0) ? src.intrinsics.valid_circle_cx : src_cx;
        const double mcy = (src.intrinsics.valid_circle_cy > 1.0) ? src.intrinsics.valid_circle_cy : src_cy;
        out.intr.valid_circle_cx = (mcx - center_shift) * inv_ds;
        out.intr.valid_circle_cy = (mcy - center_shift) * inv_ds;
        out.intr.valid_circle_radius_px = src.intrinsics.valid_circle_radius_px * inv_ds;
    }

    out.gray.resize(static_cast<size_t>(dw * dh));
    out.rgb.resize(static_cast<size_t>(dw * dh * 3));
    const float inv_area = 1.0f / static_cast<float>(ds * ds);

    for (int y = 0; y < dh; ++y) {
        const int sy0 = y * ds;
        for (int x = 0; x < dw; ++x) {
            const int sx0 = x * ds;
            float gsum = 0.0f;
            uint32_t rsum = 0, gcsum = 0, bsum = 0;
            for (int dy = 0; dy < ds; ++dy) {
                const size_t row_off = static_cast<size_t>((sy0 + dy) * sw + sx0);
                for (int dx = 0; dx < ds; ++dx) {
                    const size_t idx = row_off + static_cast<size_t>(dx);
                    if (has_rgb) {
                        const uint8_t r = src.rgb_bytes[idx * 3 + 0];
                        const uint8_t g = src.rgb_bytes[idx * 3 + 1];
                        const uint8_t b = src.rgb_bytes[idx * 3 + 2];
                        rsum += r; gcsum += g; bsum += b;
                        if (has_gray) {
                            gsum += static_cast<float>(src.gray_bytes[idx]);
                        } else {
                            gsum += 0.299f * r + 0.587f * g + 0.114f * b;
                        }
                    } else {
                        const uint8_t lum = src.gray_bytes[idx];
                        gsum += static_cast<float>(lum);
                        rsum += lum; gcsum += lum; bsum += lum;
                    }
                }
            }
            const size_t oidx = static_cast<size_t>(y * dw + x);
            out.gray[oidx] = gsum * inv_area;
            out.rgb[oidx * 3 + 0] = static_cast<uint8_t>(std::min<uint32_t>(255u, static_cast<uint32_t>(rsum * inv_area + 0.5f)));
            out.rgb[oidx * 3 + 1] = static_cast<uint8_t>(std::min<uint32_t>(255u, static_cast<uint32_t>(gcsum * inv_area + 0.5f)));
            out.rgb[oidx * 3 + 2] = static_cast<uint8_t>(std::min<uint32_t>(255u, static_cast<uint32_t>(bsum * inv_area + 0.5f)));
        }
    }
    return true;
}

WorkView downsampleHalfView(const WorkView& src) {
    WorkView dst;
    dst.w = src.w / 2;
    dst.h = src.h / 2;
    dst.fx = src.fx * 0.5f;
    dst.fy = src.fy * 0.5f;
    dst.cx = (src.cx - 0.5f) * 0.5f;
    dst.cy = (src.cy - 0.5f) * 0.5f;
    dst.intr = src.intr;
    dst.intr.width = dst.w;
    dst.intr.height = dst.h;
    dst.intr.fx = dst.fx;
    dst.intr.fy = dst.fy;
    dst.intr.cx = dst.cx;
    dst.intr.cy = dst.cy;
    if (src.intr.valid_circle_radius_px > 10.0) {
        dst.intr.valid_circle_cx = (src.intr.valid_circle_cx - 0.5) * 0.5;
        dst.intr.valid_circle_cy = (src.intr.valid_circle_cy - 0.5) * 0.5;
        dst.intr.valid_circle_radius_px = src.intr.valid_circle_radius_px * 0.5;
    }
    dst.gray.resize(static_cast<size_t>(dst.w * dst.h));
    for (int y = 0; y < dst.h; ++y) {
        const size_t r0 = static_cast<size_t>((y * 2) * src.w);
        const size_t r1 = static_cast<size_t>((y * 2 + 1) * src.w);
        for (int x = 0; x < dst.w; ++x) {
            const size_t px = static_cast<size_t>(x * 2);
            dst.gray[static_cast<size_t>(y * dst.w + x)] =
                0.25f * (src.gray[r0 + px] + src.gray[r0 + px + 1] +
                         src.gray[r1 + px] + src.gray[r1 + px + 1]);
        }
    }
    return dst;
}

inline float sampleBilinearF(const std::vector<float>& img, int w, int h, float u, float v) {
    const int x0 = static_cast<int>(u);
    const int y0 = static_cast<int>(v);
    if (x0 < 0 || y0 < 0 || x0 + 1 >= w || y0 + 1 >= h) return 0.0f;
    const float fx = u - static_cast<float>(x0);
    const float fy = v - static_cast<float>(y0);
    const size_t r0 = static_cast<size_t>(y0 * w + x0);
    const size_t r1 = r0 + static_cast<size_t>(w);
    const float top = img[r0] + fx * (img[r0 + 1] - img[r0]);
    const float bot = img[r1] + fx * (img[r1 + 1] - img[r1]);
    return top + fy * (bot - top);
}

struct PreparedSource {
    WorkView view;
    WorkView half_view;
    float R[9]{};   // Row-major R_{src, ref}
    float t[3]{};   // t_{src, ref} in src FLU frame
    float baseline_m{0.0f};
};

// Evaluate multi-view 3x3 ZNCC across up to 4 source views at a single inverse-depth hypothesis rho
inline float evalMultiViewZncc(const float ref_p[9],
                               const float ax[4], const float ay[4], const float az[4],
                               const float u_inf[4], const float v_inf[4], const bool inf_ok[4],
                               const std::vector<PreparedSource>& sources,
                               bool use_half,
                               float rho,
                               float& out_max_disp_px) {
    const int n_src = static_cast<int>(sources.size());
    float top1 = -2.0f;
    float top2 = -2.0f;
    float max_d_px = 0.0f;
    int valid_views = 0;

    for (int s = 0; s < n_src; ++s) {
        const auto& ps = sources[static_cast<size_t>(s)];
        const auto& sv = use_half ? ps.half_view : ps.view;
        const float px = ax[s] + rho * ps.t[0];
        const float py = ay[s] + rho * ps.t[1];
        const float pz = az[s] + rho * ps.t[2];
        float us = 0.0f, vs = 0.0f;
        if (sv.intr.lens_model == core::LensModel::FISHEYE_EQUIDISTANT) {
            double du = 0.0, dv = 0.0;
            if (!sv.intr.projectFluPoint(math::Vec3d(px, py, pz), du, dv, true)) continue;
            us = static_cast<float>(du);
            vs = static_cast<float>(dv);
        } else {
            if (px <= 0.15f) continue;
            const float inv_px = 1.0f / px;
            us = sv.cx - sv.fx * (py * inv_px);
            vs = sv.cy - sv.fy * (pz * inv_px);
        }
        if (!sv.intr.isInsideValidMask(us, vs, 2.5)) {
            continue;
        }

        float sp[9];
        float smean = 0.0f;
        int spi = 0;
        for (int dy = -1; dy <= 1; ++dy) {
            for (int dx = -1; dx <= 1; ++dx) {
                const float val = sampleBilinearF(sv.gray, sv.w, sv.h,
                                                  us + static_cast<float>(dx),
                                                  vs + static_cast<float>(dy));
                sp[spi++] = val;
                smean += val;
            }
        }
        smean *= (1.0f / 9.0f);
        float svar = 0.0f;
        float dot = 0.0f;
        for (int k = 0; k < 9; ++k) {
            const float d = sp[k] - smean;
            svar += d * d;
            dot += ref_p[k] * d;
        }
        if (svar < 12.0f) continue;
        const float zncc = dot / std::sqrt(svar);
        valid_views++;

        if (inf_ok[s]) {
            const float dpx = std::hypot(us - u_inf[s], vs - v_inf[s]);
            if (dpx > max_d_px) max_d_px = dpx;
        }
        if (zncc > top1) {
            top2 = top1;
            top1 = zncc;
        } else if (zncc > top2) {
            top2 = zncc;
        }
    }

    out_max_disp_px = max_d_px;
    if (valid_views >= 2) return 0.55f * top1 + 0.45f * top2;
    if (valid_views == 1) return top1 * 0.94f;
    return -2.0f;
}

}  // namespace

bool AvDenseMonoMvs::reconstructDenseFrame(
    const MvsKeyframeView& ref_view,
    const std::vector<MvsKeyframeView>& candidate_neighbors,
    std::vector<core::LidarPointXYZIRT>& out_body_points,
    const DenseMonoMvsConfig& config,
    DenseMonoMvsStats* out_stats) {
    const auto t0 = std::chrono::steady_clock::now();
    out_body_points.clear();
    DenseMonoMvsStats stats{};

    if (!ref_view.rgb || candidate_neighbors.empty()) {
        if (out_stats) *out_stats = stats;
        return false;
    }

    WorkView ref;
    if (!buildWorkView(*ref_view.rgb, config.target_width, ref)) {
        if (out_stats) *out_stats = stats;
        return false;
    }
    WorkView ref_half = downsampleHalfView(ref);
    stats.work_width = ref.w;
    stats.work_height = ref.h;

    // 1. Score & select up to max_source_views best-parallax neighboring keyframes
    struct ScoredNeighbor {
        size_t idx{0};
        double score{0.0};
        double baseline{0.0};
        math::SE3d T_src_ref{math::SE3d::Identity()};
    };
    std::vector<ScoredNeighbor> scored;
    scored.reserve(candidate_neighbors.size());
    for (size_t i = 0; i < candidate_neighbors.size(); ++i) {
        const auto& cand = candidate_neighbors[i];
        if (!cand.rgb || cand.rgb == ref_view.rgb) continue;
        const math::SE3d T_src_ref = cand.T_world_body.inverse() * ref_view.T_world_body;
        const double base = T_src_ref.t.norm();
        if (base < config.min_baseline_m || base > config.max_baseline_m) continue;
        const double rot_deg = T_src_ref.so3.log().norm() * math::kRadToDeg;
        if (rot_deg > config.max_rel_rot_deg) continue;
        const double perp_base = std::hypot(T_src_ref.t.y, T_src_ref.t.z);
        const double effective_base = 0.75 * perp_base + 0.25 * base;
        const double ideal_dist = std::abs(base - 0.35);
        const double sc = (effective_base + 0.05) / (1.0 + ideal_dist * 1.8 + rot_deg * 0.04);
        scored.push_back({i, sc, base, T_src_ref});
    }
    if (scored.empty()) {
        if (out_stats) *out_stats = stats;
        return false;
    }
    std::sort(scored.begin(), scored.end(), [](const ScoredNeighbor& a, const ScoredNeighbor& b) {
        return a.score > b.score;
    });

    const int max_src = std::clamp(config.max_source_views, 1, 4);
    std::vector<PreparedSource> sources;
    sources.reserve(static_cast<size_t>(max_src));
    float max_baseline_m = 0.0f;
    for (const auto& sn : scored) {
        if (static_cast<int>(sources.size()) >= max_src) break;
        PreparedSource ps;
        if (!buildWorkView(*candidate_neighbors[sn.idx].rgb, config.target_width, ps.view)) continue;
        ps.half_view = downsampleHalfView(ps.view);
        for (int r = 0; r < 3; ++r) {
            for (int c = 0; c < 3; ++c) {
                ps.R[r * 3 + c] = static_cast<float>(sn.T_src_ref.so3.R(r, c));
            }
        }
        ps.t[0] = static_cast<float>(sn.T_src_ref.t.x);
        ps.t[1] = static_cast<float>(sn.T_src_ref.t.y);
        ps.t[2] = static_cast<float>(sn.T_src_ref.t.z);
        ps.baseline_m = static_cast<float>(sn.baseline);
        if (ps.baseline_m > max_baseline_m) max_baseline_m = ps.baseline_m;
        sources.push_back(std::move(ps));
    }
    if (sources.empty()) {
        if (out_stats) *out_stats = stats;
        return false;
    }
    stats.source_views_used = static_cast<int>(sources.size());

    // 2. Stage 1 (Coarse Half-Res Nyquist-Safe Epipolar Plane Sweep):
    //    Adapt plane count so every inverse-depth step moves <= 0.85 px at half-res (NEVER skips peaks!).
    const float rho_min = 1.0f / static_cast<float>(std::max(0.5, config.max_depth_m));
    const float rho_max = 1.0f / static_cast<float>(std::max(0.15, config.min_depth_m));
    const float max_half_disp = ref_half.fx * std::max(0.10f, max_baseline_m) * (rho_max - rho_min);
    const int nyquist_planes = static_cast<int>(std::ceil(max_half_disp / 0.85f)) + 2;
    const int n_coarse = std::clamp(std::max(config.num_depth_planes, nyquist_planes), 28, 96);
    const float coarse_step = (rho_max - rho_min) / static_cast<float>(n_coarse - 1);

    std::vector<float> coarse_rhos(static_cast<size_t>(n_coarse));
    for (int m = 0; m < n_coarse; ++m) {
        coarse_rhos[static_cast<size_t>(m)] = rho_min + static_cast<float>(m) * coarse_step;
    }

    const int hw = ref_half.w;
    const int hh = ref_half.h;
    std::vector<float> coarse_rho_map(static_cast<size_t>(hw * hh), 0.0f);
    std::vector<float> coarse_score_map(static_cast<size_t>(hw * hh), -2.0f);
    const int n_src = static_cast<int>(sources.size());

    {
        const float inv_fx_h = 1.0f / ref_half.fx;
        const float inv_fy_h = 1.0f / ref_half.fy;
        std::vector<float> pscores(static_cast<size_t>(n_coarse), -2.0f);
        for (int y = 2; y < hh - 2; ++y) {
            const float ray_z_pin = (ref_half.cy - static_cast<float>(y)) * inv_fy_h;
            for (int x = 2; x < hw - 2; ++x) {
                if (!ref_half.intr.isInsideValidMask(x, y, 2.5)) continue;
                float ref_p[9];
                float ref_mean = 0.0f;
                int pi = 0;
                for (int dy = -1; dy <= 1; ++dy) {
                    const size_t row = static_cast<size_t>((y + dy) * hw + x);
                    ref_p[pi++] = ref_half.gray[row - 1];
                    ref_p[pi++] = ref_half.gray[row];
                    ref_p[pi++] = ref_half.gray[row + 1];
                    ref_mean += ref_half.gray[row - 1] + ref_half.gray[row] + ref_half.gray[row + 1];
                }
                ref_mean *= (1.0f / 9.0f);
                float ref_var = 0.0f;
                for (int k = 0; k < 9; ++k) {
                    ref_p[k] -= ref_mean;
                    ref_var += ref_p[k] * ref_p[k];
                }
                if (ref_var < (9.0f * (config.min_patch_std * 0.75f) * (config.min_patch_std * 0.75f))) continue;
                const float inv_rn = 1.0f / std::sqrt(ref_var);
                for (int k = 0; k < 9; ++k) ref_p[k] *= inv_rn;

                float rx = 1.0f, ry = (ref_half.cx - static_cast<float>(x)) * inv_fx_h, rz = ray_z_pin;
                if (ref_half.intr.lens_model == core::LensModel::FISHEYE_EQUIDISTANT) {
                    const math::Vec3d rflu = ref_half.intr.unprojectToFluRay(x, y);
                    rx = static_cast<float>(rflu.x);
                    ry = static_cast<float>(rflu.y);
                    rz = static_cast<float>(rflu.z);
                }
                float ax[4], ay[4], az[4], u_inf[4], v_inf[4];
                bool inf_ok[4];
                for (int s = 0; s < n_src; ++s) {
                    const float* R = sources[static_cast<size_t>(s)].R;
                    ax[s] = R[0] * rx + R[1] * ry + R[2] * rz;
                    ay[s] = R[3] * rx + R[4] * ry + R[5] * rz;
                    az[s] = R[6] * rx + R[7] * ry + R[8] * rz;
                    const auto& sv = sources[static_cast<size_t>(s)].half_view;
                    double du = 0.0, dv = 0.0;
                    if (sv.intr.lens_model == core::LensModel::FISHEYE_EQUIDISTANT) {
                        inf_ok[s] = sv.intr.projectFluPoint(math::Vec3d(ax[s], ay[s], az[s]), du, dv, true);
                        u_inf[s] = static_cast<float>(du);
                        v_inf[s] = static_cast<float>(dv);
                    } else if (ax[s] > 0.1f) {
                        u_inf[s] = sv.cx - sv.fx * (ay[s] / ax[s]);
                        v_inf[s] = sv.cy - sv.fy * (az[s] / ax[s]);
                        inf_ok[s] = true;
                    } else {
                        u_inf[s] = v_inf[s] = 0.0f;
                        inf_ok[s] = false;
                    }
                }

                float best_sc = -2.0f;
                int best_m = -1;
                float best_disp = 0.0f;
                for (int m = 0; m < n_coarse; ++m) {
                    float dpx = 0.0f;
                    const float sc = evalMultiViewZncc(ref_p, ax, ay, az, u_inf, v_inf, inf_ok,
                                                       sources, true, coarse_rhos[static_cast<size_t>(m)], dpx);
                    pscores[static_cast<size_t>(m)] = sc;
                    if (sc > best_sc) {
                        best_sc = sc;
                        best_m = m;
                        best_disp = dpx;
                    }
                }
                if (best_m < 0 || best_sc < (config.min_zncc_score - 0.08f) || best_disp < (config.min_epipolar_disp_px * 0.45f)) {
                    continue;
                }
                // Coarse uniqueness gate against non-adjacent depth peaks
                float runner = -2.0f;
                for (int m = 0; m < n_coarse; ++m) {
                    if (std::abs(m - best_m) <= 3) continue;
                    if (pscores[static_cast<size_t>(m)] > runner) runner = pscores[static_cast<size_t>(m)];
                }
                if (runner > -1.5f && (best_sc - runner) < (config.min_uniqueness_margin * 0.65f)) continue;

                const size_t cidx = static_cast<size_t>(y * hw + x);
                coarse_rho_map[cidx] = coarse_rhos[static_cast<size_t>(best_m)];
                coarse_score_map[cidx] = best_sc;
            }
        }
    }

    // 3. Stage 2 (Fine Full Working-Res Local Refinement — 11 fine steps @ 0.25*coarse_step = <= 0.45 px!):
    const int w = ref.w;
    const int h = ref.h;
    const size_t n_pix = static_cast<size_t>(w * h);
    std::vector<float> depth_map(n_pix, 0.0f);
    std::vector<float> conf_map(n_pix, 0.0f);

    const float inv_fx = 1.0f / ref.fx;
    const float inv_fy = 1.0f / ref.fy;
    const float fine_step = coarse_step * 0.25f;
    constexpr int kFineHalfSpan = 5;  // 11 fine planes covering +/- 1.25 coarse bins!

    for (int y = 2; y < h - 2; ++y) {
        const float ray_z_pin = (ref.cy - static_cast<float>(y)) * inv_fy;
        const int cy0 = std::clamp(y / 2, 1, hh - 2);
        for (int x = 2; x < w - 2; ++x) {
            if (!ref.intr.isInsideValidMask(x, y, 2.5)) continue;
            // Pull best coarse inverse-depth seed from local 3x3 half-res neighborhood (handles edges cleanly!)
            const int cx0 = std::clamp(x / 2, 1, hw - 2);
            float seed_rho = coarse_rho_map[static_cast<size_t>(cy0 * hw + cx0)];
            if (seed_rho <= 0.0f) {
                float best_nb_sc = -2.0f;
                for (int dy = -1; dy <= 1; ++dy) {
                    for (int dx = -1; dx <= 1; ++dx) {
                        const size_t nci = static_cast<size_t>((cy0 + dy) * hw + (cx0 + dx));
                        if (coarse_rho_map[nci] > 0.0f && coarse_score_map[nci] > best_nb_sc) {
                            best_nb_sc = coarse_score_map[nci];
                            seed_rho = coarse_rho_map[nci];
                        }
                    }
                }
            }
            if (seed_rho <= 0.0f) continue;

            float ref_p[9];
            float ref_mean = 0.0f;
            int pi = 0;
            for (int dy = -1; dy <= 1; ++dy) {
                const size_t row = static_cast<size_t>((y + dy) * w + x);
                ref_p[pi++] = ref.gray[row - 1];
                ref_p[pi++] = ref.gray[row];
                ref_p[pi++] = ref.gray[row + 1];
                ref_mean += ref.gray[row - 1] + ref.gray[row] + ref.gray[row + 1];
            }
            ref_mean *= (1.0f / 9.0f);
            float ref_var = 0.0f;
            for (int k = 0; k < 9; ++k) {
                ref_p[k] -= ref_mean;
                ref_var += ref_p[k] * ref_p[k];
            }
            if (ref_var < (9.0f * config.min_patch_std * config.min_patch_std)) continue;
            const float inv_rn = 1.0f / std::sqrt(ref_var);
            for (int k = 0; k < 9; ++k) ref_p[k] *= inv_rn;
            stats.textured_pixels++;

            float rx = 1.0f, ry = (ref.cx - static_cast<float>(x)) * inv_fx, rz = ray_z_pin;
            if (ref.intr.lens_model == core::LensModel::FISHEYE_EQUIDISTANT) {
                const math::Vec3d rflu = ref.intr.unprojectToFluRay(x, y);
                rx = static_cast<float>(rflu.x);
                ry = static_cast<float>(rflu.y);
                rz = static_cast<float>(rflu.z);
            }
            float ax[4], ay[4], az[4], u_inf[4], v_inf[4];
            bool inf_ok[4];
            for (int s = 0; s < n_src; ++s) {
                const float* R = sources[static_cast<size_t>(s)].R;
                ax[s] = R[0] * rx + R[1] * ry + R[2] * rz;
                ay[s] = R[3] * rx + R[4] * ry + R[5] * rz;
                az[s] = R[6] * rx + R[7] * ry + R[8] * rz;
                const auto& sv = sources[static_cast<size_t>(s)].view;
                double du = 0.0, dv = 0.0;
                if (sv.intr.lens_model == core::LensModel::FISHEYE_EQUIDISTANT) {
                    inf_ok[s] = sv.intr.projectFluPoint(math::Vec3d(ax[s], ay[s], az[s]), du, dv, true);
                    u_inf[s] = static_cast<float>(du);
                    v_inf[s] = static_cast<float>(dv);
                } else if (ax[s] > 0.1f) {
                    u_inf[s] = sv.cx - sv.fx * (ay[s] / ax[s]);
                    v_inf[s] = sv.cy - sv.fy * (az[s] / ax[s]);
                    inf_ok[s] = true;
                } else {
                    u_inf[s] = v_inf[s] = 0.0f;
                    inf_ok[s] = false;
                }
            }

            float fscores[2 * kFineHalfSpan + 1];
            float frhos[2 * kFineHalfSpan + 1];
            float best_sc = -2.0f;
            int best_k = -1;
            float best_disp = 0.0f;

            for (int k = -kFineHalfSpan; k <= kFineHalfSpan; ++k) {
                const int idx_k = k + kFineHalfSpan;
                const float r_cand = std::clamp(seed_rho + static_cast<float>(k) * fine_step, rho_min, rho_max);
                frhos[idx_k] = r_cand;
                float dpx = 0.0f;
                const float sc = evalMultiViewZncc(ref_p, ax, ay, az, u_inf, v_inf, inf_ok,
                                                   sources, false, r_cand, dpx);
                fscores[idx_k] = sc;
                if (sc > best_sc) {
                    best_sc = sc;
                    best_k = idx_k;
                    best_disp = dpx;
                }
            }
            if (best_k < 0 || best_sc < config.min_zncc_score || best_disp < config.min_epipolar_disp_px) {
                continue;
            }

            // Pillar 5 Photometric Uniqueness Gate:
            // Reject ambiguous/repetitive-texture matches where a distant depth hypothesis scores nearly as high
            // as the peak (eliminates sprayed/fuzzy depth edges on blank walls while preserving crisp planes!).
            float second_non_adj = -2.0f;
            for (int j = 0; j < 2 * kFineHalfSpan + 1; ++j) {
                if (std::abs(j - best_k) >= 2 && fscores[j] > second_non_adj) {
                    second_non_adj = fscores[j];
                }
            }
            if (second_non_adj > -1.5f && best_sc < 0.90f && (best_sc - second_non_adj) < 0.035f) {
                continue;
            }

            float refined_rho = frhos[best_k];
            if (best_k > 0 && best_k < 2 * kFineHalfSpan) {
                const float sl = fscores[best_k - 1];
                const float sc = fscores[best_k];
                const float sr = fscores[best_k + 1];
                if (sl > -1.5f && sr > -1.5f) {
                    const float denom = 2.0f * (sl - 2.0f * sc + sr);
                    if (std::abs(denom) > 1e-5f) {
                        const float delta = std::clamp((sl - sr) / denom, -0.5f, 0.5f);
                        refined_rho += delta * fine_step;
                    }
                }
            }
            const float depth_m = 1.0f / std::clamp(refined_rho, rho_min, rho_max);
            const size_t pidx = static_cast<size_t>(y * w + x);
            depth_map[pidx] = depth_m;
            conf_map[pidx] = best_sc;
            stats.raw_matched_pixels++;
        }
    }

    if (stats.raw_matched_pixels < 16) {
        if (out_stats) {
            const auto t1 = std::chrono::steady_clock::now();
            stats.elapsed_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
            *out_stats = stats;
        }
        return false;
    }

    // 4. Pass A: Spatial-Consistency Speckle Filter (removes isolated mismatched floaters)
    std::vector<float> clean_depth(n_pix, 0.0f);
    std::vector<float> clean_conf(n_pix, 0.0f);
    for (int y = 2; y < h - 2; ++y) {
        for (int x = 2; x < w - 2; ++x) {
            const size_t idx = static_cast<size_t>(y * w + x);
            const float d0 = depth_map[idx];
            if (d0 <= 0.0f) continue;

            int support = 0;
            float sum_w = 0.0f;
            float sum_d = 0.0f;
            const float tol = std::max(0.08f, d0 * 0.12f);
            for (int dy = -2; dy <= 2; ++dy) {
                for (int dx = -2; dx <= 2; ++dx) {
                    if (dx == 0 && dy == 0) continue;
                    const size_t nidx = static_cast<size_t>((y + dy) * w + (x + dx));
                    const float dn = depth_map[nidx];
                    if (dn > 0.0f && std::abs(dn - d0) <= tol) {
                        const float w_n = conf_map[nidx] / (1.0f + 0.35f * static_cast<float>(dx * dx + dy * dy));
                        sum_d += w_n * dn;
                        sum_w += w_n;
                        support++;
                    }
                }
            }
            if (support >= 3) {
                const float w0 = conf_map[idx] * 1.5f;
                clean_depth[idx] = (w0 * d0 + sum_d) / (w0 + sum_w);
                clean_conf[idx] = conf_map[idx];
                stats.filtered_pixels++;
            }
        }
    }

    // 5. Pass B: Edge-Preserving Color-Guided Joint-Bilateral Smoothing & Local Surface Fill
    std::vector<float> final_depth = clean_depth;
    std::vector<float> final_conf = clean_conf;
    if (config.enable_bilateral_fill) {
        constexpr float kInvTwoSigmaRgb2 = 1.0f / (2.0f * 24.0f * 24.0f);
        for (int y = 3; y < h - 3; ++y) {
            for (int x = 3; x < w - 3; ++x) {
                const size_t idx = static_cast<size_t>(y * w + x);
                const float d_self = clean_depth[idx];
                const int r0 = ref.rgb[idx * 3 + 0];
                const int g0 = ref.rgb[idx * 3 + 1];
                const int b0 = ref.rgb[idx * 3 + 2];

                float sum_w = 0.0f;
                float sum_d = 0.0f;
                float min_nb = 1e9f;
                float max_nb = 0.0f;
                int nb_cnt = 0;

                for (int dy = -2; dy <= 2; ++dy) {
                    for (int dx = -2; dx <= 2; ++dx) {
                        const size_t nidx = static_cast<size_t>((y + dy) * w + (x + dx));
                        const float dn = clean_depth[nidx];
                        if (dn <= 0.0f) continue;
                        if (d_self > 0.0f && std::abs(dn - d_self) > std::max(0.08f, d_self * 0.10f)) continue;
                        const int dr = static_cast<int>(ref.rgb[nidx * 3 + 0]) - r0;
                        const int dg = static_cast<int>(ref.rgb[nidx * 3 + 1]) - g0;
                        const int db = static_cast<int>(ref.rgb[nidx * 3 + 2]) - b0;
                        const float color_d2 = static_cast<float>(dr * dr + dg * dg + db * db);
                        if (color_d2 > 2200.0f) continue;
                        const float w_c = std::exp(-color_d2 * kInvTwoSigmaRgb2);
                        const float w_s = 1.0f / (1.0f + 0.25f * static_cast<float>(dx * dx + dy * dy));
                        const float wt = w_c * w_s * clean_conf[nidx];
                        sum_w += wt;
                        sum_d += wt * dn;
                        if (dn < min_nb) min_nb = dn;
                        if (dn > max_nb) max_nb = dn;
                        nb_cnt++;
                    }
                }
                if (d_self > 0.0f && sum_w > 1e-4f) {
                    final_depth[idx] = sum_d / sum_w;
                } else if (d_self <= 0.0f && nb_cnt >= 5 && sum_w > 0.8f) {
                    const float mean_d = sum_d / sum_w;
                    if ((max_nb - min_nb) <= std::max(0.10f, mean_d * 0.09f)) {
                        final_depth[idx] = mean_d;
                        final_conf[idx] = 0.65f;
                    }
                }
            }
        }
    }

    // 6. Back-project all confident pixels into crisp full-resolution RGB metric 3D points (FLU body frame)
    const auto& src_rgb = *ref_view.rgb;
    const int full_w = src_rgb.intrinsics.width;
    const int full_h = src_rgb.intrinsics.height;
    const bool has_full_rgb = (src_rgb.rgb_bytes.size() >= static_cast<size_t>(full_w * full_h * 3));
    const float sx_full = static_cast<float>(full_w) / static_cast<float>(w);
    const float sy_full = static_cast<float>(full_h) / static_cast<float>(h);

    size_t total_valid = 0;
    for (float d : final_depth) {
        if (d > 0.0f) total_valid++;
    }
    const size_t stride = (config.max_output_points > 0 && total_valid > config.max_output_points)
        ? ((total_valid + config.max_output_points - 1) / config.max_output_points)
        : 1;

    out_body_points.reserve(std::min(total_valid, config.max_output_points > 0 ? config.max_output_points : total_valid));
    size_t seen = 0;
    for (int y = 2; y < h - 2; ++y) {
        const double ray_z = static_cast<double>(ref.cy - static_cast<float>(y)) / static_cast<double>(ref.fy);
        for (int x = 2; x < w - 2; ++x) {
            const size_t idx = static_cast<size_t>(y * w + x);
            const float d = final_depth[idx];
            if (d <= 0.0f || !std::isfinite(d)) continue;
            if ((seen++ % stride) != 0) continue;

            core::LidarPointXYZIRT pt;
            if (ref.intr.lens_model == core::LensModel::FISHEYE_EQUIDISTANT) {
                const math::Vec3d rflu = ref.intr.unprojectToFluRay(x, y);
                pt.x = static_cast<double>(d) * rflu.x;
                pt.y = static_cast<double>(d) * rflu.y;
                pt.z = static_cast<double>(d) * rflu.z;
            } else {
                const double ray_y = static_cast<double>(ref.cx - static_cast<float>(x)) / static_cast<double>(ref.fx);
                pt.x = static_cast<double>(d);
                pt.y = static_cast<double>(d) * ray_y;
                pt.z = static_cast<double>(d) * ray_z;
            }
            pt.range_m = static_cast<float>(std::sqrt(pt.x * pt.x + pt.y * pt.y + pt.z * pt.z));
            pt.timestamp_sec = src_rgb.timestamp_sec;
            pt.intensity = 190.0f;

            if (has_full_rgb) {
                const int fx_px = std::clamp(static_cast<int>((static_cast<float>(x) + 0.5f) * sx_full), 0, full_w - 1);
                const int fy_px = std::clamp(static_cast<int>((static_cast<float>(y) + 0.5f) * sy_full), 0, full_h - 1);
                const size_t fidx = static_cast<size_t>((fy_px * full_w + fx_px) * 3);
                pt.r = src_rgb.rgb_bytes[fidx + 0];
                pt.g = src_rgb.rgb_bytes[fidx + 1];
                pt.b = src_rgb.rgb_bytes[fidx + 2];
            } else {
                pt.r = ref.rgb[idx * 3 + 0];
                pt.g = ref.rgb[idx * 3 + 1];
                pt.b = ref.rgb[idx * 3 + 2];
            }
            pt.colorized = true;
            const float c_score = std::clamp(final_conf[idx] * 55.0f, 10.0f, 60.0f);
            pt.status_flags = static_cast<uint8_t>(static_cast<uint8_t>(c_score) << 2);
            out_body_points.push_back(pt);
        }
    }

    stats.output_points = out_body_points.size();
    if (out_stats) {
        const auto t1 = std::chrono::steady_clock::now();
        stats.elapsed_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
        *out_stats = stats;
    }
    return !out_body_points.empty();
}

}  // namespace slam
}  // namespace avscan
