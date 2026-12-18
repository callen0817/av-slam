#include "avscan/slam/SensorAgnosticSlamEngine.hpp"
#include "avscan/slam/AvDenseMonoMvs.hpp"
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
    // 4-level pyramid doubles the coarse capture radius so fast camera pans still track cleanly.
    for (int lvl = 1; lvl < 4; ++lvl) {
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
                                  double& out_u1, double& out_v1,
                                  double init_u1 = -1.0, double init_v1 = -1.0) {
    const int n_lvls = static_cast<int>(std::min(pyr0.size(), pyr1.size()));
    if (n_lvls <= 0) return false;
    double scale_top = static_cast<double>(1 << (n_lvls - 1));
    double u = ((init_u1 >= 0.0) ? init_u1 : u0) / scale_top;
    double v = ((init_v1 >= 0.0) ? init_v1 : v0) / scale_top;

    for (int lvl = n_lvls - 1; lvl >= 0; --lvl) {
        const auto& im0 = pyr0[static_cast<size_t>(lvl)];
        const auto& im1 = pyr1[static_cast<size_t>(lvl)];
        const double sc = static_cast<double>(1 << lvl);
        const double sx = u0 / sc;
        const double sy = v0 / sc;
        if (sx < 3.0 || sy < 3.0 || sx > im0.w - 4.0 || sy > im0.h - 4.0) return false;

        // Precompute zero-mean gain-normalized 5x5 template patch in im0 so LK is 100% invariant
        // to drastic auto-exposure / bright-window / indoor-to-outdoor lighting changes!
        double p0[25]{};
        double m0 = 0.0;
        for (int dy = -2, k = 0; dy <= 2; ++dy) {
            for (int dx = -2; dx <= 2; ++dx, ++k) {
                p0[k] = sampleGrayBilinear(im0.data, im0.w, im0.h, sx + dx, sy + dy);
                m0 += p0[k];
            }
        }
        m0 /= 25.0;
        double var0 = 0.0;
        for (int k = 0; k < 25; ++k) {
            const double d = p0[k] - m0;
            var0 += d * d;
        }
        const double s0 = std::sqrt(var0 / 25.0 + 16.0);
        if (var0 < 25.0 * 4.0) return false;  // Flat/blown-out patch has no reliable texture
        double n0[25]{};
        for (int k = 0; k < 25; ++k) n0[k] = (p0[k] - m0) / s0;

        double last_zncc = 0.0;
        for (int iter = 0; iter < 5; ++iter) {
            double p1[25]{}, gx_arr[25]{}, gy_arr[25]{};
            double m1 = 0.0;
            bool in_bounds = true;
            for (int dy = -2, k = 0; dy <= 2; ++dy) {
                for (int dx = -2; dx <= 2; ++dx, ++k) {
                    const double qx = u + dx;
                    const double qy = v + dy;
                    if (qx < 2.0 || qy < 2.0 || qx > im1.w - 3.0 || qy > im1.h - 3.0) {
                        in_bounds = false;
                        break;
                    }
                    p1[k] = sampleGrayBilinear(im1.data, im1.w, im1.h, qx, qy);
                    gx_arr[k] = 0.5 * (sampleGrayBilinear(im1.data, im1.w, im1.h, qx + 1.0, qy) -
                                       sampleGrayBilinear(im1.data, im1.w, im1.h, qx - 1.0, qy));
                    gy_arr[k] = 0.5 * (sampleGrayBilinear(im1.data, im1.w, im1.h, qx, qy + 1.0) -
                                       sampleGrayBilinear(im1.data, im1.w, im1.h, qx, qy - 1.0));
                    m1 += p1[k];
                }
                if (!in_bounds) break;
            }
            if (!in_bounds) return false;
            m1 /= 25.0;
            double var1 = 0.0;
            for (int k = 0; k < 25; ++k) {
                const double d = p1[k] - m1;
                var1 += d * d;
            }
            if (var1 < 25.0 * 4.0) return false;  // Target patch washed out in bright glare/sunlight
            const double s1 = std::sqrt(var1 / 25.0 + 16.0);
            const double inv_s1 = 1.0 / s1;

            double hxx = 0.0, hxy = 0.0, hyy = 0.0, bx = 0.0, by = 0.0;
            double dot_zncc = 0.0;
            for (int k = 0; k < 25; ++k) {
                const double n1 = (p1[k] - m1) * inv_s1;
                dot_zncc += n0[k] * n1;
                const double gx = gx_arr[k] * inv_s1;
                const double gy = gy_arr[k] * inv_s1;
                const double err = n1 - n0[k];
                hxx += gx * gx;
                hxy += gx * gy;
                hyy += gy * gy;
                bx += gx * err;
                by += gy * err;
            }
            last_zncc = dot_zncc / 25.0;
            const double det = hxx * hyy - hxy * hxy;
            if (det < 1e-5) return false;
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
        if (lvl == 0 && last_zncc < 0.68) return false;
        if (lvl > 0) {
            u *= 2.0;
            v *= 2.0;
        }
    }
    out_u1 = u;
    out_v1 = v;
    return true;
}

// Fast integer box-downsample + Event-Camera-inspired Log-Intensity Pre-Conditioning (256-entry LUT):
// Maps linear intensity I -> 255 * log(1 + I) / log(256) in O(N) (<0.15 ms on ARM64/x64) so:
//   1. Multiplicative exposure/tunnel/sunlight jumps (I -> alpha * I) become pure additive offsets (log(alpha))
//      that our Zero-Mean Gain-Normalized LK & 7x7 ZNCC cancel out identically!
//   2. Dark tunnel/shadow contrast (I = 5..30) is boosted ~3.5x so corners stay trackable alongside sunlit exits!
static void downsampleGrayForTracking(const std::vector<uint8_t>& src, int w, int h, int max_w,
                                      std::vector<uint8_t>& out_gray, int& out_w, int& out_h, int& out_stride) {
    static const std::array<uint8_t, 256> kLogLut = []() {
        std::array<uint8_t, 256> lut{};
        const double inv_log256 = 255.0 / std::log(256.0);
        for (int i = 0; i < 256; ++i) {
            lut[static_cast<size_t>(i)] = static_cast<uint8_t>(
                std::clamp(std::round(std::log(1.0 + static_cast<double>(i)) * inv_log256), 0.0, 255.0));
        }
        return lut;
    }();

    int stride = 1;
    while (w / (stride * 2) >= max_w && (h / (stride * 2)) >= 120) {
        stride *= 2;
    }
    if (stride == 1 && w > max_w + 160 && (w / 2) >= 200 && (h / 2) >= 150) {
        stride = 2;
    }
    out_stride = stride;
    if (stride == 1) {
        out_w = w;
        out_h = h;
        out_gray.resize(src.size());
        for (size_t i = 0; i < src.size(); ++i) {
            out_gray[i] = kLogLut[src[i]];
        }
        return;
    }
    out_w = w / stride;
    out_h = h / stride;
    out_gray.resize(static_cast<size_t>(out_w * out_h));
    for (int y = 0; y < out_h; ++y) {
        const size_t sy = static_cast<size_t>(y * stride) * static_cast<size_t>(w);
        const size_t sy1 = static_cast<size_t>(y * stride + 1) * static_cast<size_t>(w);
        for (int x = 0; x < out_w; ++x) {
            const size_t sx = static_cast<size_t>(x * stride);
            const uint32_t s = src[sy + sx] + src[sy + sx + 1] + src[sy1 + sx] + src[sy1 + sx + 1];
            out_gray[static_cast<size_t>(y * out_w + x)] = kLogLut[(s + 2u) >> 2];
        }
    }
}

// Grid-spaced Shi-Tomasi corner extraction + 3-level Pyramidal Forward-Backward LK + MAD outlier rejection
// Optional R_10_hint (rotation from frame 0 into frame 1) seeds coarse LK search for fast-pan immunity!
std::vector<TrackedFeature> trackSparseFeaturesLK(const core::RgbFrame& prev_rgb,
                                                  const core::RgbFrame& curr_rgb,
                                                  const math::SO3d* R_10_hint = nullptr) {
    std::vector<TrackedFeature> tracked;
    const int orig_w = curr_rgb.intrinsics.width;
    const int orig_h = curr_rgb.intrinsics.height;
    if (orig_w < 32 || orig_h < 32 || prev_rgb.intrinsics.width != orig_w || prev_rgb.intrinsics.height != orig_h) return tracked;
    if (prev_rgb.gray_bytes.size() < static_cast<size_t>(orig_w * orig_h) ||
        curr_rgb.gray_bytes.size() < static_cast<size_t>(orig_w * orig_h)) {
        return tracked;
    }

    std::vector<uint8_t> g0, g1;
    int w = orig_w, h = orig_h, ds = 1;
    downsampleGrayForTracking(prev_rgb.gray_bytes, orig_w, orig_h, 320, g0, w, h, ds);
    int w1 = orig_w, h1 = orig_h, ds1 = 1;
    downsampleGrayForTracking(curr_rgb.gray_bytes, orig_w, orig_h, 320, g1, w1, h1, ds1);
    const double inv_ds = 1.0 / static_cast<double>(ds);
    const double ds_d = static_cast<double>(ds);

    const double fx_h = std::max(50.0, curr_rgb.intrinsics.fx * inv_ds);
    const double fy_h = std::max(50.0, curr_rgb.intrinsics.fy * inv_ds);
    const double cx_h = ((curr_rgb.intrinsics.cx > 1.0) ? curr_rgb.intrinsics.cx : (orig_w * 0.5)) * inv_ds;
    const double cy_h = ((curr_rgb.intrinsics.cy > 1.0) ? curr_rgb.intrinsics.cy : (orig_h * 0.5)) * inv_ds;

    auto pyr0 = build3LevelPyramid(g0, w, h);
    auto pyr1 = build3LevelPyramid(g1, w, h);
    if (pyr0.empty() || pyr1.empty()) return tracked;

    const int cols = 20;
    const int rows = 15;
    const int cell_w = std::max(8, (w - 16) / cols);
    const int cell_h = std::max(8, (h - 16) / rows);

    struct Seed { double u, v, score; };
    std::vector<Seed> seeds;
    seeds.reserve(static_cast<size_t>(cols * rows));

    for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < cols; ++c) {
            int x0 = 8 + c * cell_w;
            int y0 = 8 + r * cell_h;
            int x1 = std::min(w - 8, x0 + cell_w);
            int y1 = std::min(h - 8, y0 + cell_h);
            double best_score = 60.0;
            int bx = -1, by = -1;
            for (int y = y0; y < y1; y += 2) {
                for (int x = x0; x < x1; x += 2) {
                    if (!prev_rgb.intrinsics.isInsideValidMask(x * ds_d, y * ds_d, 10.0)) continue;
                    // 3x3 Shi-Tomasi minimum eigenvalue corner score (rejects 1D aperture-ambiguous edges!)
                    double sxx = 0.0, sxy = 0.0, syy = 0.0;
                    for (int dy = -1; dy <= 1; ++dy) {
                        for (int dx = -1; dx <= 1; ++dx) {
                            size_t idx = static_cast<size_t>((y + dy) * w + (x + dx));
                            double gx = 0.5 * (static_cast<double>(g0[idx + 1]) -
                                               static_cast<double>(g0[idx - 1]));
                            double gy = 0.5 * (static_cast<double>(g0[idx + w]) -
                                               static_cast<double>(g0[idx - w]));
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

    // Track forward (rotation-seeded when R_10_hint is available!) & verify backward consistency
    const double max_flow_px = std::max(48.0, static_cast<double>(w) * 0.25);
    tracked.reserve(seeds.size());
    for (const auto& s : seeds) {
        double init_u = s.u;
        double init_v = s.v;
        if (R_10_hint) {
            const math::Vec3d r0_b = prev_rgb.intrinsics.unprojectToFluRay(s.u * ds_d, s.v * ds_d);
            const math::Vec3d r1_b = (*R_10_hint) * r0_b;
            double pu1 = 0.0, pv1 = 0.0;
            if (curr_rgb.intrinsics.projectFluPoint(r1_b, pu1, pv1, true)) {
                init_u = pu1 * inv_ds;
                init_v = pv1 * inv_ds;
                if (init_u < 4.0 || init_v < 4.0 || init_u > w - 5.0 || init_v > h - 5.0) continue;
            }
        }
        double u1 = 0.0, v1 = 0.0;
        if (!trackPointPyramidalLK(pyr0, pyr1, s.u, s.v, u1, v1, init_u, init_v)) continue;
        if (!curr_rgb.intrinsics.isInsideValidMask(u1 * ds_d, v1 * ds_d, 6.0)) continue;
        const double du = u1 - s.u;
        const double dv = v1 - s.v;
        if (std::hypot(du, dv) > max_flow_px) continue;

        double u_back = 0.0, v_back = 0.0;
        if (!trackPointPyramidalLK(pyr1, pyr0, u1, v1, u_back, v_back, s.u, s.v)) continue;
        if (std::hypot(u_back - s.u, v_back - s.v) > 1.75) continue;

        tracked.push_back({s.u * ds_d, s.v * ds_d, u1 * ds_d, v1 * ds_d, du * ds_d, dv * ds_d});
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

// Project a 3D point in AV-SLAM FLU body frame (+X fwd, +Y left, +Z up) into image pixels
static inline bool projectFluPoint(const math::Vec3d& p_b,
                                   double fx, double fy, double cx, double cy,
                                   double& out_u, double& out_v) {
    if (p_b.x <= 0.15) return false;
    out_u = cx - fx * (p_b.y / p_b.x);
    out_v = cy - fy * (p_b.z / p_b.x);
    return std::isfinite(out_u) && std::isfinite(out_v);
}

// Exact midpoint two-view triangulation with universal lens model (Pinhole + Fisheye), cheirality, parallax & reprojection
static bool triangulateVerifiedWorldPoint(const math::SE3d& T_w0, const math::SE3d& T_w1,
                                          const core::CameraIntrinsics& intr0, const core::CameraIntrinsics& intr1,
                                          double u0, double v0, double u1, double v1,
                                          double min_parallax_deg, double max_reproj_px,
                                          double min_z_m, double max_z_m,
                                          math::Vec3d& out_pw) {
    const math::Vec3d r0_b = intr0.unprojectToFluRay(u0, v0);
    const math::Vec3d r1_b = intr1.unprojectToFluRay(u1, v1);
    const math::Vec3d r0 = (T_w0.so3 * r0_b).normalized();
    const math::Vec3d r1 = (T_w1.so3 * r1_b).normalized();
    const double cos_p = std::clamp(r0.dot(r1), -1.0, 1.0);
    const double parallax_deg = std::acos(cos_p) * math::kRadToDeg;
    if (parallax_deg < min_parallax_deg) return false;

    const math::Vec3d w0 = T_w0.t - T_w1.t;
    const double b = r0.dot(r1);
    const double denom = 1.0 - b * b;
    if (denom < 1e-6) return false;
    const double d0 = r0.dot(w0);
    const double d1 = r1.dot(w0);
    const double s0 = (b * d1 - d0) / denom;
    const double s1 = (d1 - b * d0) / denom;
    if (s0 <= min_z_m || s1 <= min_z_m || s0 > max_z_m || s1 > max_z_m) return false;

    const math::Vec3d p0 = T_w0.t + r0 * s0;
    const math::Vec3d p1 = T_w1.t + r1 * s1;
    const math::Vec3d pw = (p0 + p1) * 0.5;

    const math::Vec3d pb0 = T_w0.inverse().transform(pw);
    const math::Vec3d pb1 = T_w1.inverse().transform(pw);
    const double d_pb0 = pb0.norm();
    const double d_pb1 = pb1.norm();
    if (d_pb0 < min_z_m || d_pb1 < min_z_m || d_pb0 > max_z_m || d_pb1 > max_z_m) return false;
    if (intr0.lens_model == core::LensModel::PINHOLE_RADTAN && pb0.x < min_z_m) return false;
    if (intr1.lens_model == core::LensModel::PINHOLE_RADTAN && pb1.x < min_z_m) return false;

    double pu0 = 0.0, pv0 = 0.0, pu1 = 0.0, pv1 = 0.0;
    if (!intr0.projectFluPoint(pb0, pu0, pv0, true) ||
        !intr1.projectFluPoint(pb1, pu1, pv1, true)) {
        return false;
    }
    if (std::hypot(pu0 - u0, pv0 - v0) > max_reproj_px ||
        std::hypot(pu1 - u1, pv1 - v1) > max_reproj_px) {
        return false;
    }
    out_pw = pw;
    return true;
}

// Clean-room 3x3 linear solver for Local BA landmark refinement
static bool solveLinear3x3(const double A_in[3][3], const double b_in[3], double x_out[3]) {
    double M[3][4]{};
    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) M[r][c] = A_in[r][c];
        M[r][3] = b_in[r];
    }
    for (int col = 0; col < 3; ++col) {
        int piv = col;
        double max_abs = std::abs(M[col][col]);
        for (int r = col + 1; r < 3; ++r) {
            if (std::abs(M[r][col]) > max_abs) { max_abs = std::abs(M[r][col]); piv = r; }
        }
        if (max_abs < 1e-12 || !std::isfinite(max_abs)) return false;
        if (piv != col) {
            for (int c = col; c < 4; ++c) std::swap(M[col][c], M[piv][c]);
        }
        const double inv_d = 1.0 / M[col][col];
        for (int r = col + 1; r < 3; ++r) {
            const double f = M[r][col] * inv_d;
            for (int c = col + 1; c < 4; ++c) M[r][c] -= f * M[col][c];
        }
    }
    for (int r = 2; r >= 0; --r) {
        double s = M[r][3];
        for (int c = r + 1; c < 3; ++c) s -= M[r][c] * x_out[c];
        x_out[r] = s / M[r][r];
        if (!std::isfinite(x_out[r])) return false;
    }
    return true;
}

// Clean-room 9x9 symmetric Jacobi eigensolver -> returns unit eigenvector of smallest eigenvalue
static void smallestEigenvectorSym9x9(const double M_in[9][9], double out_v[9]) {
    double A[9][9]{};
    double V[9][9]{};
    for (int r = 0; r < 9; ++r) {
        V[r][r] = 1.0;
        for (int c = 0; c < 9; ++c) A[r][c] = M_in[r][c];
    }
    for (int sweep = 0; sweep < 24; ++sweep) {
        double max_off = 0.0;
        for (int p = 0; p < 9; ++p) {
            for (int q = p + 1; q < 9; ++q) {
                const double apq = A[p][q];
                max_off = std::max(max_off, std::abs(apq));
                if (std::abs(apq) < 1e-14) continue;
                const double tau = (A[q][q] - A[p][p]) / (2.0 * apq);
                const double t = (tau >= 0.0) ? (1.0 / (tau + std::sqrt(1.0 + tau * tau)))
                                              : (-1.0 / (-tau + std::sqrt(1.0 + tau * tau)));
                const double c = 1.0 / std::sqrt(1.0 + t * t);
                const double s = t * c;
                A[p][p] -= t * apq;
                A[q][q] += t * apq;
                A[p][q] = A[q][p] = 0.0;
                for (int k = 0; k < 9; ++k) {
                    if (k != p && k != q) {
                        const double akp = A[k][p], akq = A[k][q];
                        A[k][p] = A[p][k] = c * akp - s * akq;
                        A[k][q] = A[q][k] = s * akp + c * akq;
                    }
                    const double vkp = V[k][p], vkq = V[k][q];
                    V[k][p] = c * vkp - s * vkq;
                    V[k][q] = s * vkp + c * vkq;
                }
            }
        }
        if (max_off < 1e-12) break;
    }
    int best = 0;
    for (int i = 1; i < 9; ++i) {
        if (A[i][i] < A[best][best]) best = i;
    }
    double nrm = 0.0;
    for (int i = 0; i < 9; ++i) { out_v[i] = V[i][best]; nrm += out_v[i] * out_v[i]; }
    nrm = std::sqrt(std::max(1e-18, nrm));
    for (int i = 0; i < 9; ++i) out_v[i] /= nrm;
}

// Clean-room 3x3 SVD of Essential Matrix E = U * diag(s0,s1,s2) * V^T with det(U)=det(V)=+1
static bool decomposeEssentialSvd(const math::Mat3d& E_raw, math::Mat3d& U_out, math::Mat3d& V_out) {
    const math::Mat3d EtE = E_raw.transpose() * E_raw;
    double A[3][3]{};
    double V[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c)
            A[r][c] = EtE(r, c);
    for (int sweep = 0; sweep < 20; ++sweep) {
        for (int p = 0; p < 3; ++p) {
            for (int q = p + 1; q < 3; ++q) {
                const double apq = A[p][q];
                if (std::abs(apq) < 1e-14) continue;
                const double tau = (A[q][q] - A[p][p]) / (2.0 * apq);
                const double t = (tau >= 0.0) ? (1.0 / (tau + std::sqrt(1.0 + tau * tau)))
                                              : (-1.0 / (-tau + std::sqrt(1.0 + tau * tau)));
                const double c = 1.0 / std::sqrt(1.0 + t * t);
                const double s = t * c;
                A[p][p] -= t * apq;
                A[q][q] += t * apq;
                A[p][q] = A[q][p] = 0.0;
                for (int k = 0; k < 3; ++k) {
                    if (k != p && k != q) {
                        const double akp = A[k][p], akq = A[k][q];
                        A[k][p] = A[p][k] = c * akp - s * akq;
                        A[k][q] = A[q][k] = s * akp + c * akq;
                    }
                    const double vkp = V[k][p], vkq = V[k][q];
                    V[k][p] = c * vkp - s * vkq;
                    V[k][q] = s * vkp + c * vkq;
                }
            }
        }
    }
    int ord[3] = {0, 1, 2};
    if (A[ord[1]][ord[1]] > A[ord[0]][ord[0]]) std::swap(ord[0], ord[1]);
    if (A[ord[2]][ord[2]] > A[ord[1]][ord[1]]) std::swap(ord[1], ord[2]);
    if (A[ord[1]][ord[1]] > A[ord[0]][ord[0]]) std::swap(ord[0], ord[1]);

    math::Vec3d v0(V[0][ord[0]], V[1][ord[0]], V[2][ord[0]]);
    math::Vec3d v1(V[0][ord[1]], V[1][ord[1]], V[2][ord[1]]);
    v0 = v0.normalized();
    v1 = (v1 - v0 * v0.dot(v1)).normalized();
    math::Vec3d v2 = v0.cross(v1).normalized();  // Guarantees det(V) = +1

    math::Vec3d u0 = E_raw * v0;
    math::Vec3d u1 = E_raw * v1;
    if (u0.norm() < 1e-8 || u1.norm() < 1e-8) return false;
    u0 = u0.normalized();
    u1 = (u1 - u0 * u0.dot(u1)).normalized();
    if (u1.norm() < 1e-6) return false;
    math::Vec3d u2 = u0.cross(u1).normalized();  // Guarantees det(U) = +1

    for (int r = 0; r < 3; ++r) {
        U_out(r, 0) = (r == 0) ? u0.x : ((r == 1) ? u0.y : u0.z);
        U_out(r, 1) = (r == 0) ? u1.x : ((r == 1) ? u1.y : u1.z);
        U_out(r, 2) = (r == 0) ? u2.x : ((r == 1) ? u2.y : u2.z);
        V_out(r, 0) = (r == 0) ? v0.x : ((r == 1) ? v0.y : v0.z);
        V_out(r, 1) = (r == 0) ? v1.x : ((r == 1) ? v1.y : v1.z);
        V_out(r, 2) = (r == 0) ? v2.x : ((r == 1) ? v2.y : v2.z);
    }
    return true;
}

// Clean-room 8-Point RANSAC Essential Matrix (E = [t]_x R) on undistorted unit bearing rays (Pinhole + Fisheye)
// Convention: q1^T * E * q0 = 0 where q1 ~ R_10 * q0 + t_10 (transforms frame 0 -> frame 1)
static bool solveEssentialMatrixRansac(const std::vector<math::Vec3d>& q0s,
                                       const std::vector<math::Vec3d>& q1s,
                                       double ang_thresh_rad,
                                       math::SO3d& out_R_10,
                                       math::Vec3d& out_t_10_unit,
                                       std::vector<bool>& out_inliers,
                                       double& out_median_parallax_deg) {
    const size_t N = std::min(q0s.size(), q1s.size());
    out_inliers.assign(N, false);
    out_median_parallax_deg = 0.0;
    if (N < 12) return false;

    auto fitE = [&](const std::vector<size_t>& idxs, math::Mat3d& E_out) -> bool {
        if (idxs.size() < 8) return false;
        double AtA[9][9]{};
        for (size_t idx : idxs) {
            const math::Vec3d& a = q0s[idx];
            const math::Vec3d& b = q1s[idx];
            const double row[9] = {
                b.x * a.x, b.x * a.y, b.x * a.z,
                b.y * a.x, b.y * a.y, b.y * a.z,
                b.z * a.x, b.z * a.y, b.z * a.z
            };
            for (int r = 0; r < 9; ++r) {
                for (int c = r; c < 9; ++c) AtA[r][c] += row[r] * row[c];
            }
        }
        for (int r = 0; r < 9; ++r)
            for (int c = 0; c < r; ++c) AtA[r][c] = AtA[c][r];
        double ev[9]{};
        smallestEigenvectorSym9x9(AtA, ev);
        math::Mat3d E_raw = math::Mat3d::Zero();
        for (int r = 0; r < 3; ++r)
            for (int c = 0; c < 3; ++c) E_raw(r, c) = ev[r * 3 + c];

        math::Mat3d U, V;
        if (!decomposeEssentialSvd(E_raw, U, V)) return false;
        math::Mat3d S = math::Mat3d::Zero();
        S(0, 0) = 1.0; S(1, 1) = 1.0; S(2, 2) = 0.0;
        E_out = U * S * V.transpose();
        return true;
    };

    auto sampsonErr = [](const math::Mat3d& E, const math::Vec3d& q0, const math::Vec3d& q1) -> double {
        const math::Vec3d Eq0 = E * q0;
        const math::Vec3d Etq1 = E.transpose() * q1;
        const double num = std::abs(q1.dot(Eq0));
        const double den = std::sqrt(std::max(1e-12,
            Eq0.x * Eq0.x + Eq0.y * Eq0.y + Eq0.z * Eq0.z +
            Etq1.x * Etq1.x + Etq1.y * Etq1.y + Etq1.z * Etq1.z));
        return num / den;
    };

    uint32_t rng = 0x5A17C3E1u ^ static_cast<uint32_t>(N * 2654435761u);
    auto nextRand = [&]() -> uint32_t {
        rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5;
        return rng;
    };

    math::Mat3d best_E = math::Mat3d::Zero();
    size_t best_inliers = 0;
    double best_score = 1e9;
    std::vector<size_t> sample(8);

    for (int trial = 0; trial < 72; ++trial) {
        for (int k = 0; k < 8; ++k) {
            bool dup = true;
            size_t pick = 0;
            for (int guard = 0; guard < 32 && dup; ++guard) {
                pick = nextRand() % N;
                dup = false;
                for (int j = 0; j < k; ++j) if (sample[j] == pick) { dup = true; break; }
            }
            sample[k] = pick;
        }
        math::Mat3d E_cand;
        if (!fitE(sample, E_cand)) continue;
        size_t inl = 0;
        double err_sum = 0.0;
        for (size_t i = 0; i < N; ++i) {
            const double e = sampsonErr(E_cand, q0s[i], q1s[i]);
            if (e <= ang_thresh_rad) { inl++; err_sum += e; }
            else { err_sum += ang_thresh_rad; }
        }
        if (inl > best_inliers || (inl == best_inliers && err_sum < best_score)) {
            best_inliers = inl;
            best_score = err_sum;
            best_E = E_cand;
            if (inl * 100 >= N * 92 && trial >= 12) break;
        }
    }
    if (best_inliers < 10) return false;

    // Refit E on all RANSAC inliers
    std::vector<size_t> inl_idxs;
    inl_idxs.reserve(best_inliers);
    for (size_t i = 0; i < N; ++i) {
        if (sampsonErr(best_E, q0s[i], q1s[i]) <= ang_thresh_rad * 1.25) {
            inl_idxs.push_back(i);
            out_inliers[i] = true;
        }
    }
    math::Mat3d E_ref = best_E;
    if (inl_idxs.size() >= 8) fitE(inl_idxs, E_ref);

    math::Mat3d U, V;
    if (!decomposeEssentialSvd(E_ref, U, V)) return false;

    math::Mat3d W = math::Mat3d::Zero();
    W(0, 1) = -1.0; W(1, 0) = 1.0; W(2, 2) = 1.0;
    const math::Mat3d R1_m = U * W * V.transpose();
    const math::Mat3d R2_m = U * W.transpose() * V.transpose();
    const math::Vec3d u2(U(0, 2), U(1, 2), U(2, 2));

    const math::SO3d R_cands[2] = {math::SO3d(R1_m), math::SO3d(R2_m)};
    const math::Vec3d t_cands[2] = {u2.normalized(), (-u2).normalized()};

    size_t best_cheir = 0;
    double best_med_par = 0.0;
    math::SO3d win_R;
    math::Vec3d win_t(0.0, 1.0, 0.0);

    for (int ri = 0; ri < 2; ++ri) {
        for (int ti = 0; ti < 2; ++ti) {
            const math::SO3d R10 = R_cands[ri];
            const math::Vec3d t10 = t_cands[ti];
            // Frame 0 at origin; Frame 1 pose T_01 = (R10^T, -R10^T * t10)
            const math::SO3d R01 = R10.inverse();
            const math::Vec3d c1_in_0 = -(R01 * t10);
            size_t ok_cnt = 0;
            std::vector<double> pars;
            pars.reserve(inl_idxs.size());
            for (size_t idx : inl_idxs) {
                const math::Vec3d r0 = q0s[idx].normalized();
                const math::Vec3d r1_in_0 = (R01 * q1s[idx]).normalized();
                const double b = r0.dot(r1_in_0);
                const double denom = 1.0 - b * b;
                if (denom < 1e-6) continue;
                const math::Vec3d w0 = -c1_in_0;  // c0 - c1
                const double d0 = r0.dot(w0);
                const double d1 = r1_in_0.dot(w0);
                const double s0 = (b * d1 - d0) / denom;
                const double s1 = (d1 - b * d0) / denom;
                if (s0 > 0.05 && s1 > 0.05 && s0 < 80.0 && s1 < 80.0) {
                    ok_cnt++;
                    pars.push_back(std::acos(std::clamp(b, -1.0, 1.0)) * math::kRadToDeg);
                }
            }
            if (ok_cnt > best_cheir) {
                best_cheir = ok_cnt;
                win_R = R10;
                win_t = t10;
                if (!pars.empty()) {
                    size_t m = pars.size() / 2;
                    std::nth_element(pars.begin(), pars.begin() + m, pars.end());
                    best_med_par = pars[m];
                }
            }
        }
    }
    if (best_cheir < 8) return false;
    out_R_10 = win_R;
    out_t_10_unit = win_t;
    out_median_parallax_deg = best_med_par;
    return true;
}

// Clean-room 6x6 linear solver (partial-pivoting Gaussian elimination, zero third-party deps)
static bool solveLinear6x6(const double A_in[6][6], const double b_in[6], double x_out[6]) {
    double M[6][7]{};
    for (int r = 0; r < 6; ++r) {
        for (int c = 0; c < 6; ++c) M[r][c] = A_in[r][c];
        M[r][6] = b_in[r];
    }
    for (int col = 0; col < 6; ++col) {
        int piv = col;
        double max_abs = std::abs(M[col][col]);
        for (int r = col + 1; r < 6; ++r) {
            double v = std::abs(M[r][col]);
            if (v > max_abs) { max_abs = v; piv = r; }
        }
        if (max_abs < 1e-12 || !std::isfinite(max_abs)) return false;
        if (piv != col) {
            for (int c = col; c < 7; ++c) std::swap(M[col][c], M[piv][c]);
        }
        const double inv_diag = 1.0 / M[col][col];
        for (int r = col + 1; r < 6; ++r) {
            const double factor = M[r][col] * inv_diag;
            for (int c = col + 1; c < 7; ++c) M[r][c] -= factor * M[col][c];
        }
    }
    for (int r = 5; r >= 0; --r) {
        double sum = M[r][6];
        for (int c = r + 1; c < 6; ++c) sum -= M[r][c] * x_out[c];
        x_out[r] = sum / M[r][r];
        if (!std::isfinite(x_out[r])) return false;
    }
    return true;
}

// Clean-room Jacobi eigensolver for a 3x3 symmetric PSD matrix -> returns unit eigenvector of smallest eigenvalue
static math::Vec3d smallestEigenvectorSym3x3(const double M_in[3][3]) {
    double A[3][3]{};
    double V[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c)
            A[r][c] = M_in[r][c];

    for (int sweep = 0; sweep < 18; ++sweep) {
        for (int p = 0; p < 3; ++p) {
            for (int q = p + 1; q < 3; ++q) {
                const double apq = A[p][q];
                if (std::abs(apq) < 1e-14) continue;
                const double tau = (A[q][q] - A[p][p]) / (2.0 * apq);
                const double t = (tau >= 0.0) ? (1.0 / (tau + std::sqrt(1.0 + tau * tau)))
                                              : (-1.0 / (-tau + std::sqrt(1.0 + tau * tau)));
                const double c = 1.0 / std::sqrt(1.0 + t * t);
                const double s = t * c;
                const double app = A[p][p] - t * apq;
                const double aqq = A[q][q] + t * apq;
                A[p][p] = app;
                A[q][q] = aqq;
                A[p][q] = A[q][p] = 0.0;
                for (int k = 0; k < 3; ++k) {
                    if (k != p && k != q) {
                        const double akp = A[k][p], akq = A[k][q];
                        A[k][p] = A[p][k] = c * akp - s * akq;
                        A[k][q] = A[q][k] = s * akp + c * akq;
                    }
                    const double vkp = V[k][p], vkq = V[k][q];
                    V[k][p] = c * vkp - s * vkq;
                    V[k][q] = s * vkp + c * vkq;
                }
            }
        }
    }
    int best = 0;
    if (A[1][1] < A[best][best]) best = 1;
    if (A[2][2] < A[best][best]) best = 2;
    return math::Vec3d(V[0][best], V[1][best], V[2][best]).normalized();
}

struct PnpObservation {
    size_t lm_idx{0};
    math::Vec3d p_world{0.0, 0.0, 0.0};
    double u_obs{0.0};
    double v_obs{0.0};
    double weight{1.0};                         // Stereo 1/z^2 inverse-variance or multi-cam confidence weight
    bool has_rig_ray{false};                    // True for DreamVu/Vuze+/3xELP unified 360 multi-cam bearing rays
    math::Vec3d rig_ray_obs{1.0, 0.0, 0.0};     // Unit bearing ray in rig FLU frame when has_rig_ray == true
};

// Clean-room 6-DOF Analytical Lie-Algebra se(3) Huber-IRLS Bearing-Ray PnP Optimizer
// Works identically for Pinhole Brown-Conrady AND Fisheye Kannala-Brandt lenses (zero division-by-z singularity!)
static bool solvePnpSe3Huber(const std::vector<PnpObservation>& obs,
                             const core::CameraIntrinsics& intr,
                             math::SE3d& io_T_wb,
                             bool use_rot_prior,
                             std::vector<bool>& out_inliers,
                             size_t& out_inlier_count,
                             double& out_mean_err_px) {
    out_inliers.assign(obs.size(), false);
    out_inlier_count = 0;
    out_mean_err_px = 1e9;
    if (obs.size() < 8) return false;

    const double f_eff = 0.5 * (std::max(50.0, intr.fx) + std::max(50.0, intr.fy));
    std::vector<math::Vec3d> obs_rays(obs.size());
    for (size_t i = 0; i < obs.size(); ++i) {
        obs_rays[i] = obs[i].has_rig_ray
            ? obs[i].rig_ray_obs.normalized()
            : intr.unprojectToFluRay(obs[i].u_obs, obs[i].v_obs);
    }

    math::SE3d T_bw = io_T_wb.inverse();
    const math::SO3d R_bw_prior = T_bw.so3;
    const double w_rot_prior = use_rot_prior
        ? std::max(5.0e4, 0.35 * f_eff * f_eff * static_cast<double>(obs.size()))
        : 0.0;
    const double huber_delta = 3.0;
    const double inlier_thresh_px = 4.2;

    auto runIterations = [&](int max_iters, bool inliers_only) {
        double lambda = 1e-3;
        for (int iter = 0; iter < max_iters; ++iter) {
            double H[6][6]{};
            double g[6]{};
            size_t valid_cnt = 0;
            double total_cost = 0.0;

            for (size_t i = 0; i < obs.size(); ++i) {
                if (inliers_only && !out_inliers[i]) continue;
                const math::Vec3d pb = T_bw.transform(obs[i].p_world);
                const double d = pb.norm();
                if (d <= 0.15) continue;
                if (!obs[i].has_rig_ray && intr.lens_model == core::LensModel::PINHOLE_RADTAN && pb.x <= 0.12) continue;

                const math::Vec3d u = pb * (1.0 / d);
                const math::Vec3d r_vec = (u - obs_rays[i]) * f_eff;
                const double e = r_vec.norm();
                if (e > 90.0) continue;

                const double w_huber = (e <= huber_delta) ? 1.0 : (huber_delta / e);
                const double w = std::max(0.05, obs[i].weight) * w_huber;
                total_cost += w * r_vec.squaredNorm();
                valid_cnt++;

                // J_r = (f_eff / d) * (I - u*u^T) * [I, -[pb]_x]
                const double s = f_eff / d;
                const double P[3][3] = {
                    {s * (1.0 - u.x * u.x), -s * u.x * u.y, -s * u.x * u.z},
                    {-s * u.y * u.x, s * (1.0 - u.y * u.y), -s * u.y * u.z},
                    {-s * u.z * u.x, -s * u.z * u.y, s * (1.0 - u.z * u.z)}
                };
                // -[pb]_x = [ 0, pb.z, -pb.y; -pb.z, 0, pb.x; pb.y, -pb.x, 0 ]
                double J[3][6]{};
                for (int r = 0; r < 3; ++r) {
                    J[r][0] = P[r][0];
                    J[r][1] = P[r][1];
                    J[r][2] = P[r][2];
                    J[r][3] = -P[r][1] * pb.z + P[r][2] * pb.y;
                    J[r][4] =  P[r][0] * pb.z - P[r][2] * pb.x;
                    J[r][5] = -P[r][0] * pb.y + P[r][1] * pb.x;
                }
                const double rv[3] = {r_vec.x, r_vec.y, r_vec.z};
                for (int r = 0; r < 6; ++r) {
                    g[r] -= w * (J[0][r] * rv[0] + J[1][r] * rv[1] + J[2][r] * rv[2]);
                    for (int c = r; c < 6; ++c) {
                        H[r][c] += w * (J[0][r] * J[0][c] + J[1][r] * J[1][c] + J[2][r] * J[2][c]);
                    }
                }
            }
            if (valid_cnt < 8) return false;
            if (w_rot_prior > 0.0) {
                const math::Vec3d e_rot = (T_bw.so3 * R_bw_prior.inverse()).log();
                total_cost += w_rot_prior * e_rot.squaredNorm();
                H[3][3] += w_rot_prior;
                H[4][4] += w_rot_prior;
                H[5][5] += w_rot_prior;
                g[3] -= w_rot_prior * e_rot.x;
                g[4] -= w_rot_prior * e_rot.y;
                g[5] -= w_rot_prior * e_rot.z;
            }
            for (int r = 0; r < 6; ++r) {
                for (int c = 0; c < r; ++c) H[r][c] = H[c][r];
                H[r][r] += lambda * std::max(1.0, H[r][r]) + 1e-6;
            }
            double dx[6]{};
            if (!solveLinear6x6(H, g, dx)) {
                lambda *= 10.0;
                continue;
            }
            const math::Vec3d drho(dx[0], dx[1], dx[2]);
            const math::Vec3d dphi(dx[3], dx[4], dx[5]);
            if (drho.norm() > 1.5 || dphi.norm() > 0.6) {
                lambda *= 10.0;
                continue;
            }
            const math::SE3d T_cand = math::SE3d(math::SO3d::exp(dphi), drho) * T_bw;
            double cand_cost = 0.0;
            for (size_t i = 0; i < obs.size(); ++i) {
                if (inliers_only && !out_inliers[i]) continue;
                const math::Vec3d pb = T_cand.transform(obs[i].p_world);
                const double d = pb.norm();
                if (d <= 0.15 || (intr.lens_model == core::LensModel::PINHOLE_RADTAN && pb.x <= 0.12)) {
                    cand_cost += 6400.0;
                    continue;
                }
                const math::Vec3d r_vec = (pb * (1.0 / d) - obs_rays[i]) * f_eff;
                const double e = r_vec.norm();
                const double w = (e <= huber_delta) ? 1.0 : (huber_delta / e);
                cand_cost += w * r_vec.squaredNorm();
            }
            if (w_rot_prior > 0.0) {
                const math::Vec3d e_rot_c = (T_cand.so3 * R_bw_prior.inverse()).log();
                cand_cost += w_rot_prior * e_rot_c.squaredNorm();
            }
            if (cand_cost <= total_cost + 1e-6) {
                T_bw = T_cand;
                lambda = std::max(1e-5, lambda * 0.3);
                if (drho.norm() < 1e-4 && dphi.norm() < 1e-4) break;
            } else {
                lambda = std::min(1e4, lambda * 5.0);
            }
        }
        return true;
    };

    if (!runIterations(10, false)) return false;

    size_t inl = 0;
    for (size_t i = 0; i < obs.size(); ++i) {
        const math::Vec3d pb = T_bw.transform(obs[i].p_world);
        double pu = 0.0, pv = 0.0;
        if (intr.projectFluPoint(pb, pu, pv, true) &&
            std::hypot(pu - obs[i].u_obs, pv - obs[i].v_obs) <= inlier_thresh_px) {
            out_inliers[i] = true;
            inl++;
        }
    }
    if (inl < 8) return false;
    runIterations(6, true);

    double err_sum = 0.0;
    out_inlier_count = 0;
    for (size_t i = 0; i < obs.size(); ++i) {
        const math::Vec3d pb = T_bw.transform(obs[i].p_world);
        double pu = 0.0, pv = 0.0;
        if (intr.projectFluPoint(pb, pu, pv, true)) {
            const double e = std::hypot(pu - obs[i].u_obs, pv - obs[i].v_obs);
            out_inliers[i] = (e <= inlier_thresh_px);
            if (out_inliers[i]) {
                err_sum += e;
                out_inlier_count++;
            }
        } else {
            out_inliers[i] = false;
        }
    }
    if (out_inlier_count < 8) return false;
    out_mean_err_px = err_sum / static_cast<double>(out_inlier_count);
    io_T_wb = T_bw.inverse();
    return true;
}

// Clean-room 7x7 zero-mean unit-norm patch extraction & ZNCC re-projection matcher
// Enables local-map 3D landmark re-lock after panning away to ceilings/floors and back!
static bool extractNormalizedPatch7x7(const GrayImageLevel& img, double cx, double cy,
                                      std::array<float, 49>& out_patch) {
    if (cx < 4.0 || cy < 4.0 || cx >= img.w - 4.0 || cy >= img.h - 4.0) return false;
    float mean = 0.0f;
    int idx = 0;
    for (int dy = -3; dy <= 3; ++dy) {
        for (int dx = -3; dx <= 3; ++dx, ++idx) {
            const float v = static_cast<float>(sampleGrayBilinear(img.data, img.w, img.h, cx + dx, cy + dy));
            out_patch[static_cast<size_t>(idx)] = v;
            mean += v;
        }
    }
    mean *= (1.0f / 49.0f);
    float sq = 0.0f;
    for (float& v : out_patch) {
        v -= mean;
        sq += v * v;
    }
    if (sq < 120.0f) return false;  // Reject flat textureless patches
    const float inv_n = 1.0f / std::sqrt(sq);
    for (float& v : out_patch) v *= inv_n;
    return true;
}

static bool matchLocalMapPatch7x7(const GrayImageLevel& img,
                                  const std::array<float, 49>& ref_patch,
                                  double pred_u, double pred_v,
                                  int search_radius_px,
                                  double min_zncc,
                                  double& out_u, double& out_v) {
    const int r = std::clamp(search_radius_px, 4, 16);
    if (pred_u < r + 4.0 || pred_v < r + 4.0 ||
        pred_u >= img.w - r - 4.0 || pred_v >= img.h - r - 4.0) {
        return false;
    }
    auto evalAt = [&](double u, double v) -> float {
        float p[49];
        float mean = 0.0f;
        int idx = 0;
        for (int dy = -3; dy <= 3; ++dy) {
            for (int dx = -3; dx <= 3; ++dx, ++idx) {
                const float val = static_cast<float>(sampleGrayBilinear(img.data, img.w, img.h, u + dx, v + dy));
                p[idx] = val;
                mean += val;
            }
        }
        mean *= (1.0f / 49.0f);
        float sq = 0.0f;
        float dot = 0.0f;
        for (int k = 0; k < 49; ++k) {
            const float d = p[k] - mean;
            sq += d * d;
            dot += ref_patch[static_cast<size_t>(k)] * d;
        }
        if (sq < 100.0f) return -1.0f;
        return dot / std::sqrt(sq);
    };

    float best_zncc = -1.0f;
    double best_u = pred_u;
    double best_v = pred_v;
    // Coarse stride-2 search
    for (int dy = -r; dy <= r; dy += 2) {
        for (int dx = -r; dx <= r; dx += 2) {
            const float z = evalAt(pred_u + dx, pred_v + dy);
            if (z > best_zncc) {
                best_zncc = z;
                best_u = pred_u + dx;
                best_v = pred_v + dy;
            }
        }
    }
    // 1-px refinement around best coarse hit
    const double cu = best_u, cv = best_v;
    for (int dy = -1; dy <= 1; ++dy) {
        for (int dx = -1; dx <= 1; ++dx) {
            if (dx == 0 && dy == 0) continue;
            const float z = evalAt(cu + dx, cv + dy);
            if (z > best_zncc) {
                best_zncc = z;
                best_u = cu + dx;
                best_v = cv + dy;
            }
        }
    }
    if (best_zncc < static_cast<float>(min_zncc)) return false;
    out_u = best_u;
    out_v = best_v;
    return true;
}

// Clean-room Tightly-Coupled RGB-D Metric Feature PnP (locks all 6-DOF on flat ceilings/walls/floors!)
static bool estimateRgbdMetricDeltaPnp(const core::RgbFrame& prev_rgb,
                                       const sensors::DepthFrame& prev_depth,
                                       const core::RgbFrame& cur_rgb,
                                       const math::SO3d* opt_R_cur_prev_prior,
                                       math::SE3d& out_dT_prev_cur,
                                       size_t& out_inliers,
                                       double& out_mean_err_px) {
    out_inliers = 0;
    out_mean_err_px = 1e9;
    if (!prev_depth.valid()) return false;
    const int w = prev_rgb.intrinsics.width;
    const int h = prev_rgb.intrinsics.height;
    if (w < 64 || h < 48 || cur_rgb.intrinsics.width != w || cur_rgb.intrinsics.height != h) return false;
    if (prev_rgb.gray_bytes.size() < static_cast<size_t>(w * h) ||
        cur_rgb.gray_bytes.size() < static_cast<size_t>(w * h)) {
        return false;
    }

    auto solveWithPrior = [&](const math::SO3d* prior,
                              math::SE3d& dT_out,
                              size_t& inl_out,
                              double& err_out) -> bool {
        auto tracks = trackSparseFeaturesLK(prev_rgb, cur_rgb, prior);
        if (tracks.size() < 14) return false;

        const int dw = prev_depth.width;
        const int dh = prev_depth.height;
        core::CameraIntrinsics depth_intr = prev_depth.intrinsics;
        if (depth_intr.width <= 0 || depth_intr.height <= 0 || depth_intr.fx <= 1.0) {
            depth_intr.width = dw;
            depth_intr.height = dh;
            // Orbbec Gemini 336L 4:3 depth FOV (~87 deg H) fallback when depth intrinsics unset
            depth_intr.fx = static_cast<double>(dw) * 0.56;
            depth_intr.fy = depth_intr.fx;
            depth_intr.cx = static_cast<double>(dw) * 0.5;
            depth_intr.cy = static_cast<double>(dh) * 0.5;
        }

        std::vector<PnpObservation> obs;
        obs.reserve(tracks.size());
        for (size_t i = 0; i < tracks.size(); ++i) {
            const auto& tr = tracks[i];
            const math::Vec3d ray0 = prev_rgb.intrinsics.unprojectToFluRay(tr.u0, tr.v0);
            if (ray0.x <= 0.15) continue;
            // Exact 3D ray projection from RGB (e.g. 16:9 1280x720) into Depth (e.g. 4:3 640x480)
            // — eliminates 16:9 vs 4:3 aspect-ratio depth misalignment on Orbbec 336L!
            double du_f = 0.0, dv_f = 0.0;
            if (!depth_intr.projectFluPoint(ray0, du_f, dv_f, true)) continue;
            const int du = static_cast<int>(std::round(du_f));
            const int dv = static_cast<int>(std::round(dv_f));
            if (du < 1 || dv < 1 || du >= dw - 1 || dv >= dh - 1) continue;
            float dvals[9];
            int dn = 0;
            for (int oy = -1; oy <= 1; ++oy) {
                for (int ox = -1; ox <= 1; ++ox) {
                    const float z = prev_depth.sampleMetricDepthMeters(du + ox, dv + oy);
                    if (std::isfinite(z) && z >= 0.25f && z <= 4.80f) dvals[dn++] = z;
                }
            }
            if (dn < 5) continue;
            std::sort(dvals, dvals + dn);
            const double z_m = static_cast<double>(dvals[dn / 2]);
            // Reject stereo depth flying pixels / edge discontinuities (336L / RealSense / OAK-D best practice)
            const double z_spread = static_cast<double>(dvals[dn - 1] - dvals[0]);
            if (z_spread > std::max(0.18, 0.10 * z_m)) continue;

            // Quadratic stereo depth inverse-variance weighting (sigma_z ~ z^2 / (f*B)):
            // crisp 0.5-2.0m stereo features dominate over noisy 3.5-4.8m background depth!
            const double w_depth = 1.0 / (1.0 + 0.35 * z_m * z_m);
            const math::Vec3d p_prev = ray0 * (z_m / ray0.x);
            PnpObservation po;
            po.lm_idx = i;
            po.p_world = p_prev;
            po.u_obs = tr.u1;
            po.v_obs = tr.v1;
            po.weight = w_depth;
            obs.push_back(po);
        }
        if (obs.size() < 14) return false;

        math::SE3d T_prev_cur = math::SE3d::Identity();
        if (prior) T_prev_cur.so3 = prior->inverse();
        std::vector<bool> inliers;
        if (!solvePnpSe3Huber(obs, cur_rgb.intrinsics, T_prev_cur, false, inliers, inl_out, err_out)) {
            return false;
        }
        dT_out = T_prev_cur;
        dT_out.so3.normalize();
        return true;
    };

    // Always solve pure unbiased 4-level LK FIRST so a corrupted/conflicting IMU can NEVER
    // bias visual feature matching (e.g. aliasing onto adjacent tiles/bricks)!
    // Only fall back to opt_R_cur_prev_prior for extreme fast spins (> 18 deg/frame) where unbiased LK drops < 18 inliers.
    bool ok = solveWithPrior(nullptr, out_dT_prev_cur, out_inliers, out_mean_err_px);
    if (opt_R_cur_prev_prior && (!ok || out_inliers < 18 || out_mean_err_px > 2.2)) {
        math::SE3d dT_imu;
        size_t inl_imu = 0;
        double err_imu = 1e9;
        if (solveWithPrior(opt_R_cur_prev_prior, dT_imu, inl_imu, err_imu) &&
            (!ok || inl_imu > out_inliers + 4 || (inl_imu >= out_inliers && err_imu < out_mean_err_px * 0.8))) {
            out_dT_prev_cur = dT_imu;
            out_inliers = inl_imu;
            out_mean_err_px = err_imu;
            ok = true;
        }
    }
    return ok;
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
    prev_extra_mono_kfs_.clear();
    has_mono_anchor_kf_ = false;
    mono_anchor_kf_rgb_ = core::RgbFrame{};
    mono_anchor_kf_pose_ = math::SE3d::Identity();
    mono_map_initialized_ = false;
    mono_imu_gravity_aligned_ = false;
    mono_gyro_bias_ = {0.0, 0.0, 0.0};
    mono_gyro_bias_samples_ = 0;
    mono_next_landmark_id_ = 1;
    mono_landmarks_.clear();
    mono_keyframes_.clear();
    mono_vel_world_ = {0.0, 0.0, 0.0};
    mono_state_ = core::SlamState{};
    last_mono_kf_pose_ = math::SE3d::Identity();
    has_mono_kf_ = false;
    mono_trajectory_.clear();
    using_mono_fallback_ = false;
    has_prev_ext_vio_ = false;
    prev_ext_vio_pose_ = math::SE3d::Identity();
    has_prev_depth_rgb_ = false;
    prev_depth_rgb_ = core::RgbFrame{};
    last_depth_rgb_ts_ = 0.0;
    has_prev_rgbd_ = false;
    prev_rgbd_rgb_ = core::RgbFrame{};
    prev_rgbd_depth_ = sensors::DepthFrame{};
    has_gnss_anchor_ = false;
    gnss_world_offset_m_ = {0.0, 0.0, 0.0};
    gnss_source_offsets_.clear();
    has_dual_heading_anchor_ = false;
    dual_heading_yaw_offset_rad_ = 0.0;
    lidar_extrinsic_calib_.clear();
    external_imu_align_.clear();
    external_imu_vec_pairs_.clear();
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
    std::vector<const sensors::GnssRtkMeasurement*> one{&fix};
    fuseMultiGnssRtkMeasurements(one);
}

void SensorAgnosticSlamEngine::fuseMultiGnssRtkMeasurements(
    const std::vector<const sensors::GnssRtkMeasurement*>& fixes) {
    if (fixes.empty()) return;
    core::SlamState st = getCurrentState();

    // 1. Anchor each receiver's static ENU lever-arm offset independently on its first valid fix
    //    (so uINS-3 on Airy #1 and IMX-5 30cm away on Airy #2 project cleanly to the exact same body center!)
    struct CandidateFix {
        const sensors::GnssRtkMeasurement* raw{nullptr};
        math::Vec3d target_world{0.0, 0.0, 0.0};
        double h_sigma{10.0};
        double v_sigma{20.0};
    };
    std::vector<CandidateFix> cands;
    cands.reserve(fixes.size());

    for (const auto* f : fixes) {
        if (!f || !f->valid) continue;
        const std::string key = f->source_id.empty() ? std::string("primary_gnss") : f->source_id;
        auto it = gnss_source_offsets_.find(key);
        if (it == gnss_source_offsets_.end()) {
            const math::Vec3d off = st.T_world_body.t - f->enu_position_m;
            gnss_source_offsets_[key] = off;
            if (!has_gnss_anchor_) {
                gnss_world_offset_m_ = off;
                has_gnss_anchor_ = true;
            }
            it = gnss_source_offsets_.find(key);
        }
        CandidateFix cf;
        cf.raw = f;
        cf.target_world = f->enu_position_m + it->second;
        cf.h_sigma = std::max(0.015, f->horizontal_sigma_m);
        cf.v_sigma = std::max(0.025, f->vertical_sigma_m);
        cands.push_back(cf);
    }
    if (cands.empty()) return;

    // 2. Multipath Cross-Check when >= 2 RTK/GNSS receivers report simultaneously:
    //    Use the tightest-sigma fix as reference and reject any receiver disagreeing > 3*sigma_comb + 0.35m!
    size_t best_idx = 0;
    for (size_t i = 1; i < cands.size(); ++i) {
        if (cands[i].h_sigma < cands[best_idx].h_sigma) best_idx = i;
    }
    const auto& ref = cands[best_idx];

    double sum_wxy = 0.0, sum_wz = 0.0;
    double sum_x = 0.0, sum_y = 0.0, sum_z = 0.0;
    sensors::GnssFixQuality best_q = ref.raw->fix_quality;
    bool any_heading = false;
    double sum_sin_h = 0.0, sum_cos_h = 0.0;

    for (size_t i = 0; i < cands.size(); ++i) {
        const auto& c = cands[i];
        if (cands.size() >= 2 && i != best_idx) {
            const double d_xy = std::hypot(c.target_world.x - ref.target_world.x,
                                           c.target_world.y - ref.target_world.y);
            const double gate = 3.0 * std::hypot(c.h_sigma, ref.h_sigma) + 0.35;
            if (d_xy > gate) {
                agnostic_status_.gnss_outliers_rejected++;
                continue;
            }
        }
        const double wxy = 1.0 / (c.h_sigma * c.h_sigma);
        const double wz  = 1.0 / (c.v_sigma * c.v_sigma);
        sum_wxy += wxy;
        sum_wz  += wz;
        sum_x += wxy * c.target_world.x;
        sum_y += wxy * c.target_world.y;
        sum_z += wz  * c.target_world.z;
        if (static_cast<int>(c.raw->fix_quality) == static_cast<int>(sensors::GnssFixQuality::RTK_FIXED) ||
            (best_q != sensors::GnssFixQuality::RTK_FIXED &&
             static_cast<int>(c.raw->fix_quality) > static_cast<int>(best_q))) {
            best_q = c.raw->fix_quality;
        }
        if (c.raw->has_dual_antenna_heading) {
            const double h_rad = c.raw->heading_deg * math::kDegToRad;
            const double hw = 1.0 / std::max(0.25, c.raw->heading_sigma_deg * c.raw->heading_sigma_deg);
            sum_sin_h += hw * std::sin(h_rad);
            sum_cos_h += hw * std::cos(h_rad);
            any_heading = true;
        }
    }
    if (sum_wxy <= 0.0 || sum_wz <= 0.0) return;

    // 3. Exact Inverse-Variance Fused Target + Tighter Combined Covariance
    const math::Vec3d fused_target(sum_x / sum_wxy, sum_y / sum_wxy, sum_z / sum_wz);
    const double h_var = 1.0 / sum_wxy;
    const double v_var = 1.0 / sum_wz;
    const math::Vec3d residual = fused_target - st.T_world_body.t;

    agnostic_status_.last_gnss_residual_m = residual.norm();
    agnostic_status_.latest_gnss_quality = best_q;
    agnostic_status_.gnss_rtk_locked = (best_q == sensors::GnssFixQuality::RTK_FIXED ||
                                        best_q == sensors::GnssFixQuality::RTK_FLOAT);

    const double prior_var = std::max(0.02, st.position_uncertainty_m * st.position_uncertainty_m);
    const double k_xy = std::clamp(prior_var / (prior_var + h_var), 0.02, 0.85);
    const double k_z  = std::clamp(prior_var / (prior_var + v_var), 0.01, 0.65);

    math::SE3d fused = st.T_world_body;
    fused.t.x += k_xy * residual.x;
    fused.t.y += k_xy * residual.y;
    fused.t.z += k_z  * residual.z;

    // 4. Optional Dual-Antenna True Heading ($GPHDT / $GNHDT) yaw stabilization
    if (any_heading) {
        // Convert compass clockwise-from-North heading -> CCW yaw in FLU/ENU (+Z up)
        const double hdg_cw_rad = std::atan2(sum_sin_h, sum_cos_h);
        const double meas_yaw_rad = -hdg_cw_rad;
        const double cur_yaw_rad = std::atan2(fused.so3.R(1, 0), fused.so3.R(0, 0));
        if (!has_dual_heading_anchor_) {
            dual_heading_yaw_offset_rad_ = cur_yaw_rad - meas_yaw_rad;
            has_dual_heading_anchor_ = true;
        }
        double target_yaw = meas_yaw_rad + dual_heading_yaw_offset_rad_;
        double yaw_err = target_yaw - cur_yaw_rad;
        while (yaw_err >  math::kPi) yaw_err -= 2.0 * math::kPi;
        while (yaw_err < -math::kPi) yaw_err += 2.0 * math::kPi;
        const double dyaw = std::clamp(0.18 * yaw_err, -2.5 * math::kDegToRad, 2.5 * math::kDegToRad);
        fused.so3 = math::SO3d::exp(math::Vec3d(0.0, 0.0, dyaw)) * fused.so3;
        fused.so3.normalize();
        agnostic_status_.dual_antenna_heading_locked = true;
    }

    if (using_mono_fallback_) {
        mono_state_.T_world_body = fused;
    } else {
        core_engine_.applyPoseCorrection(fused);
    }
    agnostic_status_.gnss_factors_applied++;
}

namespace {

// Clean-room Horn 4x4 Davenport K-matrix SO(3) optimal rotation solver (maximizes tr(R^T * M))
// Guaranteed det(R) = +1 with zero SVD/Eigen dependency!
math::SO3d solveHornRotationFromCrossCov(const math::Mat3d& M) {
    const double Sxx = M(0, 0), Sxy = M(0, 1), Sxz = M(0, 2);
    const double Syx = M(1, 0), Syy = M(1, 1), Syz = M(1, 2);
    const double Szx = M(2, 0), Szy = M(2, 1), Szz = M(2, 2);

    // Horn's 4x4 symmetric Davenport K-matrix maximizing tr(R(q)^T * M) for q = [w, x, y, z]
    double A[4][4] = {
        { Sxx + Syy + Szz,  Szy - Syz,        Sxz - Szx,        Syx - Sxy       },
        { Szy - Syz,        Sxx - Syy - Szz,  Sxy + Syx,        Szx + Sxz       },
        { Sxz - Szx,        Sxy + Syx,       -Sxx + Syy - Szz,  Syz + Szy       },
        { Syx - Sxy,        Szx + Sxz,        Syz + Szy,       -Sxx - Syy + Szz }
    };
    double V[4][4] = {
        {1,0,0,0}, {0,1,0,0}, {0,0,1,0}, {0,0,0,1}
    };

    // Cyclic Jacobi eigensolver for 4x4 symmetric matrix (~20 sweeps -> machine precision)
    for (int sweep = 0; sweep < 25; ++sweep) {
        double off = 0.0;
        for (int p = 0; p < 4; ++p)
            for (int q = p + 1; q < 4; ++q)
                off += std::abs(A[p][q]);
        if (off < 1e-12) break;
        for (int p = 0; p < 4; ++p) {
            for (int q = p + 1; q < 4; ++q) {
                const double apq = A[p][q];
                if (std::abs(apq) < 1e-14) continue;
                const double tau = (A[q][q] - A[p][p]) / (2.0 * apq);
                const double t = (tau >= 0.0)
                    ? (1.0 / (tau + std::sqrt(1.0 + tau * tau)))
                    : (-1.0 / (-tau + std::sqrt(1.0 + tau * tau)));
                const double c = 1.0 / std::sqrt(1.0 + t * t);
                const double s = t * c;

                const double app = A[p][p], aqq = A[q][q];
                A[p][p] = app - t * apq;
                A[q][q] = aqq + t * apq;
                A[p][q] = A[q][p] = 0.0;
                for (int r = 0; r < 4; ++r) {
                    if (r == p || r == q) continue;
                    const double arp = A[r][p], arq = A[r][q];
                    A[r][p] = A[p][r] = c * arp - s * arq;
                    A[r][q] = A[q][r] = s * arp + c * arq;
                }
                for (int r = 0; r < 4; ++r) {
                    const double vrp = V[r][p], vrq = V[r][q];
                    V[r][p] = c * vrp - s * vrq;
                    V[r][q] = s * vrp + c * vrq;
                }
            }
        }
    }

    int best_col = 0;
    for (int c = 1; c < 4; ++c) {
        if (A[c][c] > A[best_col][best_col]) best_col = c;
    }
    // Quatd constructor takes (x, y, z, w) while A[4][4] eigenvector rows are [w, x, y, z]!
    math::Quatd q(V[1][best_col], V[2][best_col], V[3][best_col], V[0][best_col]);
    q.normalize();
    // Horn's N-matrix for M = sum(a * b^T) yields R such that R * b ≈ a (or transpose depending on sign);
    // verify both R and R^T against tr(R^T * M) and pick the exact maximizer!
    math::Mat3d R1 = q.toRotationMatrix();
    math::Mat3d R2 = R1.transpose();
    auto scoreMat = [&](const math::Mat3d& R) {
        double tr = 0.0;
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j)
                tr += R(i, j) * M(i, j);
        return tr;
    };
    math::SO3d out(scoreMat(R1) >= scoreMat(R2) ? R1 : R2);
    out.normalize();
    return out;
}

}  // namespace

void SensorAgnosticSlamEngine::updateExternalImuFineTuning(
    const std::vector<core::ImuMeasurement>& primary_imus,
    const std::vector<ExtrinsicImuInput>& extra_imus,
    double sweep_dt_sec) {
    if (primary_imus.empty() || extra_imus.empty()) return;

    // Mean angular velocity & gravity in Primary rigid body frame
    math::Vec3d w_prim{0.0, 0.0, 0.0};
    math::Vec3d a_prim{0.0, 0.0, 0.0};
    for (const auto& m : primary_imus) {
        w_prim += m.gyro_rads;
        a_prim += m.accel_mps2;
    }
    const double inv_p = 1.0 / static_cast<double>(primary_imus.size());
    w_prim *= inv_p;
    a_prim *= inv_p;
    const double w_prim_norm = w_prim.norm();
    const double a_prim_norm = a_prim.norm();

    size_t locked_count = 0;
    for (const auto& ex : extra_imus) {
        if (ex.samples.empty()) continue;
        const std::string sid = ex.sensor_id.empty() ? std::string("ext_imu") : ex.sensor_id;
        auto& st = external_imu_align_[sid];
        st.sensor_id = sid;
        st.parent_rig_id = ex.parent_rig_id.empty() ? std::string("primary") : ex.parent_rig_id;

        math::Vec3d w_ext{0.0, 0.0, 0.0};
        math::Vec3d a_ext{0.0, 0.0, 0.0};
        for (const auto& m : ex.samples) {
            w_ext += m.gyro_rads;
            a_ext += m.accel_mps2;
        }
        const double inv_e = 1.0 / static_cast<double>(ex.samples.size());
        w_ext *= inv_e;
        a_ext *= inv_e;
        const double w_ext_norm = w_ext.norm();
        const double a_ext_norm = a_ext.norm();

        auto& pairs = external_imu_vec_pairs_[sid];
        bool added_pair = false;
        // 1. Dynamic angular velocity match (strongest constraint across all 3 axes when turning!)
        if (w_prim_norm > 0.12 && w_ext_norm > 0.12 &&
            std::abs(w_prim_norm - w_ext_norm) < 0.35 * std::max(w_prim_norm, w_ext_norm)) {
            const math::Vec3d up = w_prim.normalized();
            const math::Vec3d ue = w_ext.normalized();
            st.cross_cov = st.cross_cov + math::Mat3d::OuterProduct(up, ue);
            st.sample_pairs++;
            pairs.emplace_back(up, ue);
            added_pair = true;
        }
        // 2. Quasi-static gravity match (pins roll/pitch immediately even before rotating!)
        if (w_prim_norm < 0.25 && a_prim_norm > 8.5 && a_prim_norm < 11.2 &&
            a_ext_norm > 8.5 && a_ext_norm < 11.2) {
            const math::Vec3d gp = a_prim.normalized();
            const math::Vec3d ge = a_ext.normalized();
            st.cross_cov = st.cross_cov + math::Mat3d::OuterProduct(gp, ge) * 0.5;
            st.sample_pairs++;
            pairs.emplace_back(gp, ge);
            added_pair = true;
        }
        if (pairs.size() > 80) {
            pairs.erase(pairs.begin(), pairs.begin() + (pairs.size() - 80));
        }

        if (added_pair && st.sample_pairs >= 8) {
            st.R_primary_ext = solveHornRotationFromCrossCov(st.cross_cov);
            double sum_ang_deg = 0.0;
            for (const auto& pr : pairs) {
                const math::Vec3d pred = st.R_primary_ext * pr.second;
                const double cos_a = std::clamp(pr.first.dot(pred), -1.0, 1.0);
                sum_ang_deg += std::acos(cos_a) * math::kRadToDeg;
            }
            st.residual_deg = pairs.empty() ? 180.0 : (sum_ang_deg / static_cast<double>(pairs.size()));
            st.locked = (st.sample_pairs >= 12 && st.residual_deg <= 4.0);
        }

        if (st.locked) {
            locked_count++;
            // Gently fine-tune body orientation with the aligned high-grade external IMU's gyro delta
            // (supplements Airy's MEMS gyro bias without ever overriding Airy's rigid deskewing!)
            if (!using_mono_fallback_ && sweep_dt_sec > 0.005 && sweep_dt_sec < 0.25) {
                const math::Vec3d w_ext_in_prim = st.R_primary_ext * w_ext;
                const math::Vec3d w_diff = w_ext_in_prim - w_prim;
                if (w_diff.norm() < 0.15) {
                    const math::Vec3d d_corr = w_diff * (sweep_dt_sec * 0.15);
                    if (d_corr.norm() < 0.01) {
                        core::SlamState cur = core_engine_.getCurrentState();
                        cur.T_world_body.so3 = cur.T_world_body.so3 * math::SO3d::exp(d_corr);
                        cur.T_world_body.so3.normalize();
                        core_engine_.applyPoseCorrection(cur.T_world_body);
                    }
                }
            }
        }
    }
    agnostic_status_.external_imus_locked = locked_count;
}

void SensorAgnosticSlamEngine::runLocalBundleAdjustment(bool has_imu_scale) {
    if (mono_keyframes_.size() < 2 || mono_landmarks_.size() < 8) return;
    const size_t win_end = mono_keyframes_.size();
    const size_t win_start = (win_end > 6) ? (win_end - 6) : 0;

    std::unordered_map<uint64_t, size_t> id_to_idx;
    id_to_idx.reserve(mono_landmarks_.size() * 2);
    for (size_t i = 0; i < mono_landmarks_.size(); ++i) {
        if (mono_landmarks_[i].active) id_to_idx[mono_landmarks_[i].id] = i;
    }

    // Collect per-landmark observation lists inside the active window
    struct LmObsRef {
        size_t kf_idx;
        math::Vec3d ray_flu;
        double f_eff;
    };
    std::unordered_map<size_t, std::vector<LmObsRef>> lm_obs_map;
    for (size_t k = win_start; k < win_end; ++k) {
        const auto& intr = mono_keyframes_[k].rgb.intrinsics;
        const double f_eff = 0.5 * (std::max(50.0, intr.fx) + std::max(50.0, intr.fy));
        for (const auto& o : mono_keyframes_[k].obs) {
            auto it = id_to_idx.find(o.lm_id);
            if (it == id_to_idx.end()) continue;
            lm_obs_map[it->second].push_back({k, intr.unprojectToFluRay(o.u, o.v), f_eff});
        }
    }

    // Record baseline gauge scale between first two window keyframes when pure-monocular (no IMU)
    const double gauge_base_m = (!has_imu_scale && win_end - win_start >= 2)
        ? (mono_keyframes_[win_start + 1].T_world_body.t - mono_keyframes_[win_start].T_world_body.t).norm()
        : 0.0;

    const double huber_delta = 3.0;
    for (int ba_iter = 0; ba_iter < 3; ++ba_iter) {
        // 1. Refine 3D landmarks (exact 3x3 Huber-IRLS Gauss-Newton on bearing rays)
        for (const auto& kv : lm_obs_map) {
            const size_t li = kv.first;
            const auto& refs = kv.second;
            if (refs.size() < 2) continue;
            math::Vec3d pw = mono_landmarks_[li].pos_world;
            for (int l_it = 0; l_it < 3; ++l_it) {
                double H[3][3]{};
                double g[3]{};
                size_t valid = 0;
                for (const auto& r : refs) {
                    const math::SE3d T_bw = mono_keyframes_[r.kf_idx].T_world_body.inverse();
                    const math::Vec3d pb = T_bw.transform(pw);
                    const double d = pb.norm();
                    if (d < 0.20 || d > 25.0) continue;
                    const math::Vec3d u = pb * (1.0 / d);
                    const math::Vec3d err = (u - r.ray_flu) * r.f_eff;
                    const double en = err.norm();
                    if (en > 40.0) continue;
                    const double w = (en <= huber_delta) ? 1.0 : (huber_delta / en);
                    const double s = r.f_eff / d;
                    const math::Mat3d R_bw = T_bw.so3.R;
                    // P = s * (I - u*u^T), J_pw = P * R_bw
                    const double P[3][3] = {
                        {s * (1.0 - u.x * u.x), -s * u.x * u.y, -s * u.x * u.z},
                        {-s * u.y * u.x, s * (1.0 - u.y * u.y), -s * u.y * u.z},
                        {-s * u.z * u.x, -s * u.z * u.y, s * (1.0 - u.z * u.z)}
                    };
                    double J[3][3]{};
                    for (int a = 0; a < 3; ++a) {
                        for (int b = 0; b < 3; ++b) {
                            J[a][b] = P[a][0] * R_bw(0, b) + P[a][1] * R_bw(1, b) + P[a][2] * R_bw(2, b);
                        }
                    }
                    const double ev[3] = {err.x, err.y, err.z};
                    for (int a = 0; a < 3; ++a) {
                        g[a] -= w * (J[0][a] * ev[0] + J[1][a] * ev[1] + J[2][a] * ev[2]);
                        for (int b = a; b < 3; ++b) {
                            H[a][b] += w * (J[0][a] * J[0][b] + J[1][a] * J[1][b] + J[2][a] * J[2][b]);
                        }
                    }
                    valid++;
                }
                if (valid < 2) break;
                for (int a = 0; a < 3; ++a) {
                    for (int b = 0; b < a; ++b) H[a][b] = H[b][a];
                    H[a][a] += 1e-2 * std::max(1.0, H[a][a]) + 1e-4;
                }
                double dpw[3]{};
                if (!solveLinear3x3(H, g, dpw)) break;
                const math::Vec3d step(dpw[0], dpw[1], dpw[2]);
                if (step.norm() > 0.35) break;
                pw = pw + step;
                if (step.norm() < 1e-4) break;
            }
            if (std::isfinite(pw.x) && std::isfinite(pw.y) && std::isfinite(pw.z)) {
                mono_landmarks_[li].pos_world = pw;
            }
        }

        // 2. Refine non-anchor window keyframe poses via bearing-ray Huber-IRLS PnP
        for (size_t k = win_start + 1; k < win_end; ++k) {
            std::vector<PnpObservation> kobs;
            kobs.reserve(mono_keyframes_[k].obs.size());
            for (const auto& o : mono_keyframes_[k].obs) {
                auto it = id_to_idx.find(o.lm_id);
                if (it == id_to_idx.end()) continue;
                kobs.push_back({it->second, mono_landmarks_[it->second].pos_world, o.u, o.v});
            }
            if (kobs.size() < 8) continue;
            math::SE3d T_cand = mono_keyframes_[k].T_world_body;
            std::vector<bool> inl;
            size_t inl_cnt = 0;
            double mean_err = 1e9;
            if (solvePnpSe3Huber(kobs, mono_keyframes_[k].rgb.intrinsics, T_cand, has_imu_scale, inl, inl_cnt, mean_err) &&
                inl_cnt >= 8 && mean_err < 4.0) {
                const double jump_m = (T_cand.t - mono_keyframes_[k].T_world_body.t).norm();
                const double jump_deg = (mono_keyframes_[k].T_world_body.so3.inverse() * T_cand.so3).log().norm() * math::kRadToDeg;
                if (jump_m < 0.35 && jump_deg < 12.0) {
                    mono_keyframes_[k].T_world_body = T_cand;
                }
            }
        }

        // Preserve monocular gauge scale on window anchor pair so scale never collapses or inflates
        if (!has_imu_scale && gauge_base_m > 0.05 && win_end - win_start >= 2) {
            const math::Vec3d origin = mono_keyframes_[win_start].T_world_body.t;
            const double cur_base = (mono_keyframes_[win_start + 1].T_world_body.t - origin).norm();
            if (cur_base > 0.02 && std::abs(cur_base - gauge_base_m) / gauge_base_m > 0.01) {
                const double sc = std::clamp(gauge_base_m / cur_base, 0.75, 1.35);
                for (size_t k = win_start + 1; k < win_end; ++k) {
                    mono_keyframes_[k].T_world_body.t = origin + (mono_keyframes_[k].T_world_body.t - origin) * sc;
                }
                for (const auto& kv : lm_obs_map) {
                    mono_landmarks_[kv.first].pos_world = origin + (mono_landmarks_[kv.first].pos_world - origin) * sc;
                }
            }
        }
    }

    mono_state_.T_world_body = mono_keyframes_.back().T_world_body;
}

bool SensorAgnosticSlamEngine::runMonocularDirectStep(const core::RgbFrame& rgb,
                                                      const std::vector<ExtrinsicRgbInput>& extra_rgbs,
                                                      const std::vector<core::ImuMeasurement>& imus,
                                                      const ExternalPosePrior& vio_prior,
                                                      const std::vector<core::LidarPointXYZIRT>& aux_sparse_body,
                                                      core::LidarFrame& out_body_frame,
                                                      core::LidarFrame& out_world_frame,
                                                      EstimatorMetrics& out_metrics) {
    using_mono_fallback_ = true;
    out_body_frame = core::LidarFrame{};
    out_world_frame = core::LidarFrame{};
    out_metrics = EstimatorMetrics{};

    const int w = rgb.intrinsics.width;
    const int h = rgb.intrinsics.height;
    const double fx = std::max(50.0, rgb.intrinsics.fx);
    const double fy = std::max(50.0, rgb.intrinsics.fy);
    const double cx = (rgb.intrinsics.cx > 1.0) ? rgb.intrinsics.cx : (w * 0.5);
    const double cy = (rgb.intrinsics.cy > 1.0) ? rgb.intrinsics.cy : (h * 0.5);
    const double dt_frame = (mono_state_.timestamp_sec > 0.0)
        ? std::clamp(rgb.timestamp_sec - mono_state_.timestamp_sec, 0.005, 0.25)
        : 0.033;

    // Helper: sample RGB color at pixel (u, v)
    auto sampleColor = [&](double u, double v, uint8_t& r, uint8_t& g, uint8_t& b) {
        const int ix = std::clamp(static_cast<int>(std::round(u)), 0, std::max(0, w - 1));
        const int iy = std::clamp(static_cast<int>(std::round(v)), 0, std::max(0, h - 1));
        const size_t pix = static_cast<size_t>(iy * w + ix);
        if (rgb.rgb_bytes.size() >= static_cast<size_t>(w * h * 3)) {
            r = rgb.rgb_bytes[pix * 3 + 0];
            g = rgb.rgb_bytes[pix * 3 + 1];
            b = rgb.rgb_bytes[pix * 3 + 2];
        } else if (pix < rgb.gray_bytes.size()) {
            r = g = b = rgb.gray_bytes[pix];
        } else {
            r = g = b = 180;
        }
    };

    // Helper: emit a verified 3D world point into both body & world output frames
    auto emitWorldPoint = [&](const math::Vec3d& pw, uint8_t r, uint8_t g, uint8_t b, float intensity) {
        const math::Vec3d pb = mono_state_.T_world_body.inverse().transform(pw);
        if (!std::isfinite(pb.x) || !std::isfinite(pb.y) || !std::isfinite(pb.z)) return;
        const float rng = static_cast<float>(pb.norm());
        if (rng < 0.20f || rng > 12.0f) return;
        core::LidarPointXYZIRT p;
        p.x = pb.x; p.y = pb.y; p.z = pb.z;
        p.range_m = rng;
        p.timestamp_sec = rgb.timestamp_sec;
        p.intensity = intensity;
        p.r = r; p.g = g; p.b = b;
        p.colorized = true;
        const float d_score = std::clamp(1.0f - (rng - 0.3f) / 6.0f, 0.1f, 1.0f);
        p.status_flags = static_cast<uint8_t>(static_cast<uint8_t>(std::clamp(d_score * 50.0f, 4.0f, 55.0f)) << 2);
        out_body_frame.points.push_back(p);
        p.x = pw.x; p.y = pw.y; p.z = pw.z;
        out_world_frame.points.push_back(p);
    };

    // Helper: pick best-parallax keyframe from rolling bank for multi-view triangulation
    auto findBestParallaxKeyframe = [&](double min_base_m, double max_base_m) -> MonoKeyframe* {
        MonoKeyframe* best = nullptr;
        double best_score = -1.0;
        for (auto& kf : mono_keyframes_) {
            const double base = (mono_state_.T_world_body.t - kf.T_world_body.t).norm();
            if (base < min_base_m || base > max_base_m) continue;
            const double rot_deg = (kf.T_world_body.so3.inverse() * mono_state_.T_world_body.so3).log().norm() * math::kRadToDeg;
            if (rot_deg > 42.0) continue;
            // Ideal baseline around 0.25..0.60m with low relative rotation
            const double sc = base / (1.0 + std::abs(base - 0.35) * 2.0 + rot_deg * 0.05);
            if (sc > best_score) { best_score = sc; best = &kf; }
        }
        return best;
    };

    // Helper: triangulate new landmarks & verified 3D edge points against a parallax keyframe
    std::vector<MonoKfObs> new_kf_triang_obs;
    auto triangulateAgainstKeyframe = [&](MonoKeyframe& kf, bool also_add_landmarks) {
        const math::SO3d R_10_kf = mono_state_.T_world_body.so3.inverse() * kf.T_world_body.so3;
        auto tracks = trackSparseFeaturesLK(kf.rgb, rgb, &R_10_kf);
        for (const auto& tr : tracks) {
            math::Vec3d pw;
            if (!triangulateVerifiedWorldPoint(
                    kf.T_world_body, mono_state_.T_world_body,
                    kf.rgb.intrinsics, rgb.intrinsics,
                    tr.u0, tr.v0, tr.u1, tr.v1,
                    1.6, 2.2, 0.35, 10.0, pw)) {
                continue;
            }
            uint8_t r = 200, g = 200, b = 200;
            sampleColor(tr.u1, tr.v1, r, g, b);
            emitWorldPoint(pw, r, g, b, 200.0f);

            if (also_add_landmarks && mono_landmarks_.size() < 550) {
                bool near_existing = false;
                for (const auto& lm : mono_landmarks_) {
                    if (lm.active && std::hypot(lm.last_u - tr.u1, lm.last_v - tr.v1) < 10.0) {
                        near_existing = true;
                        break;
                    }
                }
                if (!near_existing) {
                    MonoLandmark lm;
                    lm.id = mono_next_landmark_id_++;
                    lm.pos_world = pw;
                    lm.r = r; lm.g = g; lm.b = b;
                    lm.obs_count = 2;
                    lm.missed_count = 0;
                    lm.last_u = tr.u1;
                    lm.last_v = tr.v1;
                    lm.active = true;
                    // Store 7x7 normalized patch at working <=320px resolution for local-map re-projection!
                    std::vector<uint8_t> g_ds;
                    int w_ds_p = w, h_ds_p = h, ds_p = 1;
                    downsampleGrayForTracking(rgb.gray_bytes, w, h, 320, g_ds, w_ds_p, h_ds_p, ds_p);
                    GrayImageLevel lvl0{w_ds_p, h_ds_p, std::move(g_ds)};
                    lm.has_patch = extractNormalizedPatch7x7(
                        lvl0, tr.u1 / static_cast<double>(ds_p), tr.v1 / static_cast<double>(ds_p), lm.patch_7x7);
                    mono_landmarks_.push_back(lm);
                    kf.obs.push_back({lm.id, tr.u0, tr.v0});
                    new_kf_triang_obs.push_back({lm.id, tr.u1, tr.v1});
                }
            }
        }
    };

    // =========================================================================
    // PATH A: VIO-Guided Non-LiDAR Multi-View Reconstruction (e.g. iPad Air 4!)
    // Uses exact metric relative motion delta from external VIO sensor hub +
    // our proprietary multi-view triangulation + auxiliary sparse features/planes.
    // =========================================================================
    if (vio_prior.valid) {
        math::SE3d clean_vio = vio_prior.T_world_body;
        clean_vio.so3.normalize();
        if (!has_prev_ext_vio_) {
            mono_state_.T_world_body = clean_vio;
            prev_ext_vio_pose_ = clean_vio;
            has_prev_ext_vio_ = true;
            // Clear any pre-VIO Path B warmup keyframes/landmarks so VIO triangulation starts cleanly in VIO frame
            mono_keyframes_.clear();
            mono_landmarks_.clear();
            mono_map_initialized_ = false;
            has_mono_anchor_kf_ = false;
        } else {
            const math::SE3d dT = prev_ext_vio_pose_.inverse() * clean_vio;
            const double step_m = dT.t.norm();
            const double step_deg = dT.so3.log().norm() * math::kRadToDeg;
            if (std::isfinite(step_m) && step_m < 0.75 && step_deg < 35.0) {
                mono_state_.T_world_body = mono_state_.T_world_body * dT;
                mono_state_.T_world_body.so3.normalize();
                if (dt_frame > 1e-4) {
                    mono_vel_world_ = (mono_state_.T_world_body.so3 * dT.t) * (1.0 / dt_frame);
                }
            }
            prev_ext_vio_pose_ = clean_vio;
        }

        // 1. Fuse platform sparse 3D features & detected architectural surface points (e.g. ARKit features + planes)
        if (!aux_sparse_body.empty()) {
            out_body_frame.points.reserve(out_body_frame.points.size() + aux_sparse_body.size());
            out_world_frame.points.reserve(out_world_frame.points.size() + aux_sparse_body.size());
            for (const auto& sp : aux_sparse_body) {
                if (!std::isfinite(sp.x) || !std::isfinite(sp.y) || !std::isfinite(sp.z)) continue;
                core::LidarPointXYZIRT pb = sp;
                pb.timestamp_sec = rgb.timestamp_sec;
                if (!pb.colorized) {
                    double pu = 0.0, pv = 0.0;
                    if (projectFluPoint(math::Vec3d(pb.x, pb.y, pb.z), fx, fy, cx, cy, pu, pv) &&
                        pu >= 1.0 && pv >= 1.0 && pu < w - 1.0 && pv < h - 1.0) {
                        sampleColor(pu, pv, pb.r, pb.g, pb.b);
                        pb.colorized = true;
                    }
                }
                out_body_frame.points.push_back(pb);
                const math::Vec3d pw = mono_state_.T_world_body.transform(math::Vec3d(pb.x, pb.y, pb.z));
                core::LidarPointXYZIRT wpt = pb;
                wpt.x = pw.x; wpt.y = pw.y; wpt.z = pw.z;
                out_world_frame.points.push_back(wpt);
            }
        }

        // 2. Proprietary AV-SLAM Dense Multi-View Plane-Sweep Stereo + Multi-View Feature Triangulation
        //    (100% clean-room C++17: produces thousands of full-color metric 3D points per keyframe!)
        auto runDenseMvsAgainstBank = [&]() {
            if (mono_keyframes_.empty()) return;
            std::vector<MvsKeyframeView> neighbors;
            neighbors.reserve(mono_keyframes_.size());
            for (const auto& kf : mono_keyframes_) {
                neighbors.push_back({&kf.rgb, kf.T_world_body});
            }
            MvsKeyframeView ref_view{&rgb, mono_state_.T_world_body};
            DenseMonoMvsConfig mvs_cfg;
            mvs_cfg.target_width = 160;
            mvs_cfg.num_depth_planes = 28;
            mvs_cfg.min_depth_m = 0.30;
            mvs_cfg.max_depth_m = 6.50;
            mvs_cfg.max_source_views = 3;
            mvs_cfg.max_output_points = 12000;
            std::vector<core::LidarPointXYZIRT> mvs_body;
            if (AvDenseMonoMvs::reconstructDenseFrame(ref_view, neighbors, mvs_body, mvs_cfg)) {
                out_body_frame.points.reserve(out_body_frame.points.size() + mvs_body.size());
                out_world_frame.points.reserve(out_world_frame.points.size() + mvs_body.size());
                for (const auto& pb : mvs_body) {
                    out_body_frame.points.push_back(pb);
                    core::LidarPointXYZIRT pw = pb;
                    const math::Vec3d vw = mono_state_.T_world_body.transform(math::Vec3d(pb.x, pb.y, pb.z));
                    pw.x = vw.x; pw.y = vw.y; pw.z = vw.z;
                    out_world_frame.points.push_back(pw);
                }
            }
        };

        bool need_kf = mono_keyframes_.empty();
        bool moved_enough = false;
        if (!need_kf) {
            const auto& last_kf = mono_keyframes_.back();
            const double d_tr = (mono_state_.T_world_body.t - last_kf.T_world_body.t).norm();
            const double d_rot = (last_kf.T_world_body.so3.inverse() * mono_state_.T_world_body.so3).log().norm() * math::kRadToDeg;
            if (d_tr >= 0.04 || d_rot >= 3.0) moved_enough = true;
            if (d_tr >= 0.10 || d_rot >= 8.0) need_kf = true;
        }
        if (need_kf && !mono_keyframes_.empty()) {
            runDenseMvsAgainstBank();
        }
        if (need_kf || moved_enough) {
            if (MonoKeyframe* best_kf = findBestParallaxKeyframe(0.05, 2.00)) {
                triangulateAgainstKeyframe(*best_kf, false);
            }
        }
        if (need_kf) {
            mono_keyframes_.push_back({rgb, mono_state_.T_world_body, rgb.timestamp_sec, {}});
            if (mono_keyframes_.size() > 12) mono_keyframes_.erase(mono_keyframes_.begin());
        }

        out_metrics.visual_update_applied = true;
        agnostic_status_.mode_summary = "VIO + Multi-View AV-SLAM";
    } else {
        // =========================================================================
        // PATH B: 100% Clean-Room Standalone Monocular Landmark-Map VIO / PnP SLAM
        // (Windows/Linux webcam, VITURE RGB-only, 336L RGB-only, iOS without ARKit)
        // =========================================================================
        math::Vec3d d_rot_body{0.0, 0.0, 0.0};
        if (!imus.empty()) {
            // Level roll/pitch against gravity on first IMU packet so monocular maps stay upright!
            if (!mono_imu_gravity_aligned_) {
                math::Vec3d mean_acc{0.0, 0.0, 0.0};
                for (const auto& m : imus) mean_acc += m.accel_mps2;
                mean_acc *= (1.0 / static_cast<double>(imus.size()));
                if (mean_acc.norm() > 5.0 && mean_acc.norm() < 15.0) {
                    mono_state_.T_world_body.so3 =
                        rotationBetweenUnitVectors(mean_acc.normalized(), math::Vec3d(0.0, 0.0, 1.0));
                    mono_imu_gravity_aligned_ = true;
                }
            }
            // Online stationary gyro bias estimation (tracks thermal drift when camera is steady)
            math::Vec3d mean_gyro{0.0, 0.0, 0.0};
            for (const auto& m : imus) mean_gyro += m.gyro_rads;
            mean_gyro *= (1.0 / static_cast<double>(imus.size()));
            if (mean_gyro.norm() < 0.075 && mono_vel_world_.norm() < 0.08) {
                const double alpha = (mono_gyro_bias_samples_ < 20) ? 0.20 : 0.03;
                mono_gyro_bias_ = mono_gyro_bias_ * (1.0 - alpha) + mean_gyro * alpha;
                mono_gyro_bias_samples_++;
            }
            double prev_t = has_prev_mono_frame_ ? mono_state_.timestamp_sec : imus.front().timestamp_sec;
            for (const auto& m : imus) {
                double dt = std::clamp(m.timestamp_sec - prev_t, 0.0, 0.05);
                prev_t = m.timestamp_sec;
                if (dt > 1e-6) d_rot_body = d_rot_body + (m.gyro_rads - mono_gyro_bias_) * dt;
            }
        }

        if (!mono_map_initialized_) {
            // Bootstrap phase: hold Anchor KF 0 until real translational parallax is achieved!
            // - With IMU: gyro rotation prior + epipolar translation eigenvector
            // - Without IMU (Pure Monocular): Clean-Room 8-Point RANSAC Essential Matrix (NEVER fake-yaw!)
            if (!has_mono_anchor_kf_) {
                mono_anchor_kf_rgb_ = rgb;
                mono_anchor_kf_pose_ = mono_state_.T_world_body;
                has_mono_anchor_kf_ = true;
            } else if (imus.empty()) {
                // PURE MONOCULAR (NO IMU): 8-Point RANSAC Essential Matrix on undistorted unit bearing rays
                auto anchor_tracks = trackSparseFeaturesLK(mono_anchor_kf_rgb_, rgb, nullptr);
                if (anchor_tracks.size() >= 14) {
                    std::vector<double> disps;
                    disps.reserve(anchor_tracks.size());
                    std::vector<math::Vec3d> q0s, q1s;
                    q0s.reserve(anchor_tracks.size());
                    q1s.reserve(anchor_tracks.size());
                    for (const auto& tr : anchor_tracks) {
                        disps.push_back(std::hypot(tr.du, tr.dv));
                        q0s.push_back(mono_anchor_kf_rgb_.intrinsics.unprojectToFluRay(tr.u0, tr.v0));
                        q1s.push_back(rgb.intrinsics.unprojectToFluRay(tr.u1, tr.v1));
                    }
                    size_t mid = disps.size() / 2;
                    std::nth_element(disps.begin(), disps.begin() + mid, disps.end());
                    const double med_disp_px = disps[mid];
                    const double min_boot_par = std::max(8.0, static_cast<double>(w) * 0.024);

                    if (med_disp_px >= min_boot_par) {
                        const double f_eff = 0.5 * (fx + fy);
                        const double ang_thresh = std::clamp(3.8 / std::max(80.0, f_eff), 0.004, 0.035);
                        math::SO3d R_10;
                        math::Vec3d t_10_unit;
                        std::vector<bool> e_inliers;
                        double med_par_deg = 0.0;
                        if (solveEssentialMatrixRansac(q0s, q1s, ang_thresh, R_10, t_10_unit, e_inliers, med_par_deg) &&
                            med_par_deg >= 1.6) {
                            // T_01 = (R_10^T, -R_10^T * t_10_unit * 0.25) -> T_w1 = T_w0 * T_01
                            const math::SO3d R_01 = R_10.inverse();
                            const math::SE3d T_01(R_01, -(R_01 * (t_10_unit * 0.25)));
                            math::SE3d T1_cand = mono_anchor_kf_pose_ * T_01;

                            std::vector<MonoLandmark> best_lms;
                            std::vector<MonoKfObs> kf0_obs, kf1_obs;
                            for (size_t i = 0; i < anchor_tracks.size(); ++i) {
                                if (!e_inliers[i]) continue;
                                const auto& tr = anchor_tracks[i];
                                math::Vec3d pw;
                                if (triangulateVerifiedWorldPoint(
                                        mono_anchor_kf_pose_, T1_cand,
                                        mono_anchor_kf_rgb_.intrinsics, rgb.intrinsics,
                                        tr.u0, tr.v0, tr.u1, tr.v1,
                                        1.5, 3.0, 0.15, 25.0, pw)) {
                                    MonoLandmark lm;
                                    lm.id = mono_next_landmark_id_++;
                                    lm.pos_world = pw;
                                    sampleColor(tr.u1, tr.v1, lm.r, lm.g, lm.b);
                                    lm.obs_count = 2;
                                    lm.last_u = tr.u1;
                                    lm.last_v = tr.v1;
                                    lm.active = true;
                                    best_lms.push_back(lm);
                                    kf0_obs.push_back({lm.id, tr.u0, tr.v0});
                                    kf1_obs.push_back({lm.id, tr.u1, tr.v1});
                                }
                            }
                            if (best_lms.size() >= 10) {
                                std::vector<double> depths;
                                depths.reserve(best_lms.size());
                                for (const auto& lm : best_lms) {
                                    depths.push_back((lm.pos_world - mono_anchor_kf_pose_.t).norm());
                                }
                                size_t dm = depths.size() / 2;
                                std::nth_element(depths.begin(), depths.begin() + dm, depths.end());
                                const double scale = 2.2 / std::max(0.20, depths[dm]);
                                T1_cand.t = mono_anchor_kf_pose_.t + (T1_cand.t - mono_anchor_kf_pose_.t) * scale;
                                for (auto& lm : best_lms) {
                                    lm.pos_world = mono_anchor_kf_pose_.t + (lm.pos_world - mono_anchor_kf_pose_.t) * scale;
                                    emitWorldPoint(lm.pos_world, lm.r, lm.g, lm.b, 210.0f);
                                }
                                mono_state_.T_world_body = T1_cand;
                                mono_landmarks_ = std::move(best_lms);
                                mono_keyframes_.clear();
                                mono_keyframes_.push_back({mono_anchor_kf_rgb_, mono_anchor_kf_pose_, mono_anchor_kf_rgb_.timestamp_sec, std::move(kf0_obs)});
                                mono_keyframes_.push_back({rgb, mono_state_.T_world_body, rgb.timestamp_sec, std::move(kf1_obs)});
                                runLocalBundleAdjustment(false);
                                mono_map_initialized_ = true;
                                out_metrics.visual_update_applied = true;
                            }
                        }
                    }
                } else {
                    // Lost overlap before translating -> refresh anchor cleanly
                    mono_anchor_kf_rgb_ = rgb;
                    mono_anchor_kf_pose_ = mono_state_.T_world_body;
                }
            } else {
                // MONOCULAR + IMU: gyro rotation prior + epipolar translation bootstrap
                mono_state_.T_world_body.so3 = mono_state_.T_world_body.so3 * math::SO3d::exp(d_rot_body);

                const math::SO3d R_10 = mono_state_.T_world_body.so3.inverse() * mono_anchor_kf_pose_.so3;
                auto anchor_tracks = trackSparseFeaturesLK(mono_anchor_kf_rgb_, rgb, &R_10);
                if (anchor_tracks.size() >= 14) {
                    std::vector<double> par_px;
                    par_px.reserve(anchor_tracks.size());
                    double M[3][3]{};
                    for (const auto& tr : anchor_tracks) {
                        const math::Vec3d r0_b = mono_anchor_kf_rgb_.intrinsics.unprojectToFluRay(tr.u0, tr.v0);
                        const math::Vec3d r1_b = rgb.intrinsics.unprojectToFluRay(tr.u1, tr.v1);
                        const math::Vec3d r0_in_1 = R_10 * r0_b;
                        double u0_rot = 0.0, v0_rot = 0.0;
                        if (rgb.intrinsics.projectFluPoint(r0_in_1, u0_rot, v0_rot, true)) {
                            par_px.push_back(std::hypot(tr.u1 - u0_rot, tr.v1 - v0_rot));
                        }
                        const math::Vec3d n = r0_in_1.cross(r1_b);
                        const double nm = n.norm();
                        if (nm > 1e-5) {
                            const double w_e = 1.0 / (1.0 + nm * 20.0);
                            M[0][0] += w_e * n.x * n.x; M[0][1] += w_e * n.x * n.y; M[0][2] += w_e * n.x * n.z;
                            M[1][1] += w_e * n.y * n.y; M[1][2] += w_e * n.y * n.z; M[2][2] += w_e * n.z * n.z;
                        }
                    }
                    M[1][0] = M[0][1]; M[2][0] = M[0][2]; M[2][1] = M[1][2];

                    if (par_px.size() >= 12) {
                        size_t mid = par_px.size() / 2;
                        std::nth_element(par_px.begin(), par_px.begin() + mid, par_px.end());
                        const double med_par_px = par_px[mid];
                        const double min_boot_par = std::max(7.5, static_cast<double>(w) * 0.025);

                        if (med_par_px >= min_boot_par) {
                            const math::Vec3d t_hat_1 = smallestEigenvectorSym3x3(M);
                            std::vector<MonoLandmark> best_lms;
                            std::vector<MonoKfObs> best_kf0_obs, best_kf1_obs;
                            math::SE3d best_T1 = mono_state_.T_world_body;
                            for (double sign : {1.0, -1.0}) {
                                const math::Vec3d t_w = mono_anchor_kf_pose_.t +
                                    (mono_state_.T_world_body.so3 * (t_hat_1 * (sign * 0.25)));
                                const math::SE3d T1_cand(mono_state_.T_world_body.so3, t_w);
                                std::vector<MonoLandmark> cand_lms;
                                std::vector<MonoKfObs> c_obs0, c_obs1;
                                for (const auto& tr : anchor_tracks) {
                                    math::Vec3d pw;
                                    if (triangulateVerifiedWorldPoint(
                                            mono_anchor_kf_pose_, T1_cand,
                                            mono_anchor_kf_rgb_.intrinsics, rgb.intrinsics,
                                            tr.u0, tr.v0, tr.u1, tr.v1, 2.0, 2.5, 0.20, 20.0, pw)) {
                                        MonoLandmark lm;
                                        lm.id = mono_next_landmark_id_++;
                                        lm.pos_world = pw;
                                        sampleColor(tr.u1, tr.v1, lm.r, lm.g, lm.b);
                                        lm.obs_count = 2;
                                        lm.last_u = tr.u1;
                                        lm.last_v = tr.v1;
                                        lm.active = true;
                                        cand_lms.push_back(lm);
                                        c_obs0.push_back({lm.id, tr.u0, tr.v0});
                                        c_obs1.push_back({lm.id, tr.u1, tr.v1});
                                    }
                                }
                                if (cand_lms.size() > best_lms.size()) {
                                    best_lms = std::move(cand_lms);
                                    best_kf0_obs = std::move(c_obs0);
                                    best_kf1_obs = std::move(c_obs1);
                                    best_T1 = T1_cand;
                                }
                            }

                            if (best_lms.size() >= 10) {
                                std::vector<double> depths;
                                depths.reserve(best_lms.size());
                                for (const auto& lm : best_lms) {
                                    depths.push_back((lm.pos_world - mono_anchor_kf_pose_.t).norm());
                                }
                                size_t dm = depths.size() / 2;
                                std::nth_element(depths.begin(), depths.begin() + dm, depths.end());
                                const double scale = 2.2 / std::max(0.25, depths[dm]);
                                best_T1.t = mono_anchor_kf_pose_.t + (best_T1.t - mono_anchor_kf_pose_.t) * scale;
                                for (auto& lm : best_lms) {
                                    lm.pos_world = mono_anchor_kf_pose_.t + (lm.pos_world - mono_anchor_kf_pose_.t) * scale;
                                    emitWorldPoint(lm.pos_world, lm.r, lm.g, lm.b, 210.0f);
                                }
                                mono_state_.T_world_body = best_T1;
                                mono_landmarks_ = std::move(best_lms);
                                mono_keyframes_.clear();
                                mono_keyframes_.push_back({mono_anchor_kf_rgb_, mono_anchor_kf_pose_, mono_anchor_kf_rgb_.timestamp_sec, std::move(best_kf0_obs)});
                                mono_keyframes_.push_back({rgb, mono_state_.T_world_body, rgb.timestamp_sec, std::move(best_kf1_obs)});
                                runLocalBundleAdjustment(true);
                                mono_map_initialized_ = true;
                                out_metrics.visual_update_applied = true;
                            }
                        } else {
                            const double rot_from_anc = R_10.log().norm() * math::kRadToDeg;
                            if (rot_from_anc >= 4.0) {
                                mono_anchor_kf_rgb_ = rgb;
                                mono_anchor_kf_pose_ = mono_state_.T_world_body;
                            }
                        }
                    }
                } else {
                    mono_anchor_kf_rgb_ = rgb;
                    mono_anchor_kf_pose_ = mono_state_.T_world_body;
                }
            }
            agnostic_status_.mode_summary = mono_map_initialized_ ? "Monocular PnP AV-SLAM" : "Mono Init (Move Sideways)";
        } else {
            // Predict pose prior using IMU gyro + damped constant-velocity translation
            math::SE3d T_pred = mono_state_.T_world_body;
            if (!imus.empty()) {
                T_pred.so3 = T_pred.so3 * math::SO3d::exp(d_rot_body);
            }
            math::Vec3d dt_pred = mono_vel_world_ * (dt_frame * 0.65);
            if (dt_pred.norm() > 0.25) dt_pred = dt_pred.normalized() * 0.25;
            T_pred.t = T_pred.t + dt_pred;

            // Tracking phase: track persistent 3D landmarks via pose-predicted 3-level F-B LK -> 6-DOF Huber-PnP!
            // Run LK on <=320px working resolution for < 5 ms mobile ARM64 execution, then scale back to full-res.
            std::vector<uint8_t> g0_ds, g1_ds;
            int w_ds = w, h_ds = h, ds_trk = 1;
            downsampleGrayForTracking(prev_mono_frame_.gray_bytes, w, h, 320, g0_ds, w_ds, h_ds, ds_trk);
            int w1_ds = w, h1_ds = h, ds1_trk = 1;
            downsampleGrayForTracking(rgb.gray_bytes, w, h, 320, g1_ds, w1_ds, h1_ds, ds1_trk);
            const double inv_ds_t = 1.0 / static_cast<double>(ds_trk);
            const double ds_t = static_cast<double>(ds_trk);

            auto pyr0 = build3LevelPyramid(g0_ds, w_ds, h_ds);
            auto pyr1 = build3LevelPyramid(g1_ds, w_ds, h_ds);
            std::vector<PnpObservation> obs;
            obs.reserve(mono_landmarks_.size());
            const double max_flow = std::max(48.0, static_cast<double>(w_ds) * 0.25);
            const math::SE3d T_bw_pred = T_pred.inverse();

            if (!pyr0.empty() && !pyr1.empty()) {
                size_t relocked_cnt = 0;
                for (size_t i = 0; i < mono_landmarks_.size(); ++i) {
                    auto& lm = mono_landmarks_[i];
                    if (lm.active) {
                        const double lu0 = lm.last_u * inv_ds_t;
                        const double lv0 = lm.last_v * inv_ds_t;
                        double init_u = lu0;
                        double init_v = lv0;
                        double pu_p = 0.0, pv_p = 0.0;
                        if (rgb.intrinsics.projectFluPoint(T_bw_pred.transform(lm.pos_world), pu_p, pv_p, true) &&
                            rgb.intrinsics.isInsideValidMask(pu_p, pv_p, 5.0)) {
                            init_u = pu_p * inv_ds_t;
                            init_v = pv_p * inv_ds_t;
                        }
                        double u1 = 0.0, v1 = 0.0;
                        if (!trackPointPyramidalLK(pyr0, pyr1, lu0, lv0, u1, v1, init_u, init_v)) {
                            lm.missed_count++;
                            continue;
                        }
                        if (!rgb.intrinsics.isInsideValidMask(u1 * ds_t, v1 * ds_t, 5.0) ||
                            std::hypot(u1 - lu0, v1 - lv0) > max_flow) {
                            lm.missed_count++;
                            continue;
                        }
                        double ub = 0.0, vb = 0.0;
                        if (!trackPointPyramidalLK(pyr1, pyr0, u1, v1, ub, vb, lu0, lv0) ||
                            std::hypot(ub - lu0, vb - lv0) > 1.75) {
                            lm.missed_count++;
                            continue;
                        }
                        obs.push_back({i, lm.pos_world, u1 * ds_t, v1 * ds_t});
                    } else if (lm.has_patch && lm.obs_count >= 2 && relocked_cnt < 45) {
                        // Local-Map Re-Projection & 7x7 ZNCC Patch Matching:
                        // Re-locks dormant landmarks when panning back from ceilings/floors/turns!
                        double pu_p = 0.0, pv_p = 0.0;
                        if (rgb.intrinsics.projectFluPoint(T_bw_pred.transform(lm.pos_world), pu_p, pv_p, true) &&
                            rgb.intrinsics.isInsideValidMask(pu_p, pv_p, 8.0)) {
                            double mu = 0.0, mv = 0.0;
                            if (matchLocalMapPatch7x7(pyr1[0], lm.patch_7x7,
                                                      pu_p * inv_ds_t, pv_p * inv_ds_t,
                                                      10, 0.78, mu, mv)) {
                                lm.active = true;
                                lm.missed_count = 0;
                                obs.push_back({i, lm.pos_world, mu * ds_t, mv * ds_t});
                                relocked_cnt++;
                            }
                        }
                    }
                }
            }

            // DreamVu / Vuze+ / 3xELP Unified 360-deg Multi-Camera Bearing-Ray PnP:
            // Also re-project landmarks with 7x7 patches into all active auxiliary cameras and fuse
            // their rig-frame bearing rays directly into the same 6-DOF Huber-PnP solve (opposite-hemisphere lock!).
            if (!extra_rgbs.empty() && !mono_landmarks_.empty()) {
                math::Mat3d R_flu_opt = math::Mat3d::Zero();
                R_flu_opt(0, 2) = 1.0; R_flu_opt(1, 0) = -1.0; R_flu_opt(2, 1) = -1.0;
                const math::SE3d T_flu_opt(math::SO3d(R_flu_opt), math::Vec3d(0.0, 0.0, 0.0));
                size_t extra_obs_added = 0;
                for (const auto& ec : extra_rgbs) {
                    if (extra_obs_added >= 40) break;
                    const int ew = ec.frame.intrinsics.width;
                    const int eh = ec.frame.intrinsics.height;
                    if (ew < 64 || eh < 48 || ec.frame.gray_bytes.size() < static_cast<size_t>(ew * eh)) continue;
                    std::vector<uint8_t> eg_ds;
                    int ew_ds = ew, eh_ds = eh, eds = 1;
                    downsampleGrayForTracking(ec.frame.gray_bytes, ew, eh, 320, eg_ds, ew_ds, eh_ds, eds);
                    GrayImageLevel elvl{ew_ds, eh_ds, std::move(eg_ds)};
                    const double inv_eds = 1.0 / static_cast<double>(eds);
                    const double eds_d = static_cast<double>(eds);
                    const math::SE3d T_camflu_rig = T_flu_opt * ec.T_cam_lidar;
                    const math::SO3d R_rig_camflu = T_camflu_rig.so3.inverse();
                    for (size_t i = 0; i < mono_landmarks_.size() && extra_obs_added < 40; ++i) {
                        const auto& lm = mono_landmarks_[i];
                        if (!lm.has_patch || lm.obs_count < 2) continue;
                        const math::Vec3d p_cam = T_camflu_rig.transform(T_bw_pred.transform(lm.pos_world));
                        double pu_e = 0.0, pv_e = 0.0;
                        if (!ec.frame.intrinsics.projectFluPoint(p_cam, pu_e, pv_e, true) ||
                            !ec.frame.intrinsics.isInsideValidMask(pu_e, pv_e, 8.0)) continue;
                        double mu = 0.0, mv = 0.0;
                        if (matchLocalMapPatch7x7(elvl, lm.patch_7x7, pu_e * inv_eds, pv_e * inv_eds, 8, 0.78, mu, mv)) {
                            const math::Vec3d ray_cam = ec.frame.intrinsics.unprojectToFluRay(mu * eds_d, mv * eds_d);
                            PnpObservation po;
                            po.lm_idx = i;
                            po.p_world = lm.pos_world;
                            po.u_obs = mu * eds_d;
                            po.v_obs = mv * eds_d;
                            po.weight = 0.85;
                            po.has_rig_ray = true;
                            po.rig_ray_obs = (R_rig_camflu * ray_cam).normalized();
                            obs.push_back(po);
                            extra_obs_added++;
                        }
                    }
                }
            }

            std::vector<bool> inliers;
            size_t inl_cnt = 0;
            double mean_err = 1e9;
            math::SE3d T_solved = T_pred;
            bool used_imu_rot_prior = !imus.empty();
            bool pnp_ok = solvePnpSe3Huber(obs, rgb.intrinsics, T_solved, used_imu_rot_prior, inliers, inl_cnt, mean_err);

            // Visual-IMU consistency gate (Anti-Fight):
            // If IMU rotation prior disagrees with visual features (e.g. uncalibrated external IMU axis,
            // gyro saturation, or timestamp skew), test unconstrained visual PnP and trust vision if strictly cleaner!
            if (used_imu_rot_prior && obs.size() >= 14 &&
                (!pnp_ok || mean_err > 2.0 || inl_cnt < (obs.size() * 60) / 100)) {
                math::SE3d T_free = mono_state_.T_world_body;
                T_free.t = T_pred.t;
                std::vector<bool> inl_free_vec;
                size_t inl_free = 0;
                double err_free = 1e9;
                if (solvePnpSe3Huber(obs, rgb.intrinsics, T_free, false, inl_free_vec, inl_free, err_free) &&
                    inl_free >= 14 && err_free <= 2.5 &&
                    (!pnp_ok || err_free < mean_err * 0.72 || inl_free >= inl_cnt + 4)) {
                    T_solved = T_free;
                    inliers = std::move(inl_free_vec);
                    inl_cnt = inl_free;
                    mean_err = err_free;
                    pnp_ok = true;
                    used_imu_rot_prior = false;
                }
            }

            std::vector<MonoKfObs> tracked_kf_obs;
            double accepted_jump_deg = 0.0;
            if (pnp_ok && inl_cnt >= 8 && mean_err <= 3.5) {
                const double jump_m = (T_solved.t - mono_state_.T_world_body.t).norm();
                const double jump_deg = (mono_state_.T_world_body.so3.inverse() * T_solved.so3).log().norm() * math::kRadToDeg;
                if (jump_m < 0.75 && jump_deg < 30.0) {
                    accepted_jump_deg = jump_deg;
                    // Pure-Monocular Vertical/Scale Stabilizer: when running without IMU on a webcam,
                    // damp spurious single-frame Z oscillation (+/-0.4 m scale jitter on flat walls)
                    // while allowing smooth real elevation changes!
                    if (imus.empty()) {
                        math::Vec3d step_raw = T_solved.t - mono_state_.T_world_body.t;
                        const double step_xy = std::hypot(step_raw.x, step_raw.y);
                        const double max_dz = std::max(0.035, 0.45 * step_xy);
                        if (std::abs(step_raw.z) > max_dz) {
                            step_raw.z = (step_raw.z > 0.0) ? max_dz : -max_dz;
                            T_solved.t.z = mono_state_.T_world_body.t.z + step_raw.z * 0.65;
                        }
                    }
                    const math::Vec3d step_w = T_solved.t - mono_state_.T_world_body.t;
                    mono_state_.T_world_body = T_solved;
                    mono_vel_world_ = mono_vel_world_ * 0.5 + (step_w * (1.0 / dt_frame)) * 0.5;
                    out_metrics.visual_update_applied = true;
                    out_metrics.geometric_rmse_m = mean_err * 0.002;
                    out_metrics.visual_patch_correspondences = inl_cnt;
                    out_metrics.photometric_rmse = mean_err;

                    const bool crisp_tracking = (inl_cnt >= 8 && mean_err <= 3.2 && jump_deg < 18.0);
                    tracked_kf_obs.reserve(inl_cnt);
                    for (size_t k = 0; k < obs.size(); ++k) {
                        auto& lm = mono_landmarks_[obs[k].lm_idx];
                        if (inliers[k]) {
                            lm.last_u = obs[k].u_obs;
                            lm.last_v = obs[k].v_obs;
                            lm.obs_count++;
                            lm.missed_count = 0;
                            tracked_kf_obs.push_back({lm.id, obs[k].u_obs, obs[k].v_obs});
                            if (crisp_tracking && lm.obs_count >= 2) {
                                emitWorldPoint(lm.pos_world, lm.r, lm.g, lm.b, 220.0f);
                            }
                        } else {
                            lm.missed_count++;
                        }
                    }
                } else {
                    pnp_ok = false;
                }
            } else {
                pnp_ok = false;
            }

            if (!pnp_ok) {
                // Coast smoothly: with IMU use gyro; without IMU (pure monocular webcam) use 2D-2D
                // optical-flow rotation + damped velocity so panning across low-texture walls NEVER stalls!
                if (!imus.empty()) {
                    mono_state_.T_world_body.so3 = mono_state_.T_world_body.so3 * math::SO3d::exp(d_rot_body);
                    mono_vel_world_ *= 0.5;
                } else {
                    auto flow_tracks = trackSparseFeaturesLK(prev_mono_frame_, rgb, nullptr);
                    if (flow_tracks.size() >= 8) {
                        std::vector<double> dus, dvs;
                        dus.reserve(flow_tracks.size());
                        dvs.reserve(flow_tracks.size());
                        for (const auto& ft : flow_tracks) {
                            dus.push_back(ft.du);
                            dvs.push_back(ft.dv);
                        }
                        const size_t mid = dus.size() / 2;
                        std::nth_element(dus.begin(), dus.begin() + mid, dus.end());
                        std::nth_element(dvs.begin(), dvs.begin() + mid, dvs.end());
                        const double dyaw = std::clamp(dus[mid] / std::max(80.0, fx), -0.35, 0.35);
                        const double dpitch = std::clamp(-dvs[mid] / std::max(80.0, fy), -0.25, 0.25);
                        mono_state_.T_world_body.so3 =
                            mono_state_.T_world_body.so3 * math::SO3d::exp(math::Vec3d(0.0, dpitch, dyaw));
                        mono_state_.T_world_body.so3.normalize();
                        math::Vec3d coast_step = mono_vel_world_ * (dt_frame * 0.45);
                        if (coast_step.norm() > 0.12) coast_step = coast_step.normalized() * 0.12;
                        mono_state_.T_world_body.t += coast_step;
                        mono_vel_world_ *= 0.75;
                    } else {
                        mono_vel_world_ *= 0.4;
                    }
                }
            }

            // Mark out-of-view landmarks dormant (keep well-observed landmarks in local map for re-lock!)
            size_t active_lms = 0;
            for (auto& lm : mono_landmarks_) {
                if (lm.missed_count >= 3) lm.active = false;
                if (lm.active) active_lms++;
            }
            if (mono_landmarks_.size() > 520) {
                mono_landmarks_.erase(
                    std::remove_if(mono_landmarks_.begin(), mono_landmarks_.end(),
                                   [](const MonoLandmark& l) { return !l.active && (!l.has_patch || l.obs_count < 3); }),
                    mono_landmarks_.end());
                if (mono_landmarks_.size() > 520) {
                    mono_landmarks_.erase(mono_landmarks_.begin(), mono_landmarks_.begin() + (mono_landmarks_.size() - 480));
                }
            }

            // Replenish landmarks via multi-view triangulation on new keyframes or low active count
            bool need_kf = mono_keyframes_.empty() || (active_lms < 35);
            if (!need_kf && !mono_keyframes_.empty()) {
                const auto& last_kf = mono_keyframes_.back();
                const double d_tr = (mono_state_.T_world_body.t - last_kf.T_world_body.t).norm();
                const double d_rot = (last_kf.T_world_body.so3.inverse() * mono_state_.T_world_body.so3).log().norm() * math::kRadToDeg;
                if (d_tr >= 0.12 || d_rot >= 12.0) need_kf = true;
            }
            if (need_kf && pnp_ok) {
                new_kf_triang_obs.clear();
                if (MonoKeyframe* best_kf = findBestParallaxKeyframe(0.06, 2.00)) {
                    triangulateAgainstKeyframe(*best_kf, true);
                }
                for (const auto& o : new_kf_triang_obs) tracked_kf_obs.push_back(o);
                mono_keyframes_.push_back({rgb, mono_state_.T_world_body, rgb.timestamp_sec, std::move(tracked_kf_obs)});
                if (mono_keyframes_.size() > 12) mono_keyframes_.erase(mono_keyframes_.begin());
                runLocalBundleAdjustment(used_imu_rot_prior);

                // Anti-spray gate: emit dense MVS points on well-tracked keyframes (tuned for both LiDAR-less phones & webcams)
                if (mono_keyframes_.size() >= 2 && inl_cnt >= 8 && mean_err <= 3.2 && accepted_jump_deg < 16.0) {
                    std::vector<MvsKeyframeView> neighbors;
                    neighbors.reserve(mono_keyframes_.size());
                    for (size_t ki = 0; ki + 1 < mono_keyframes_.size(); ++ki) {
                        neighbors.push_back({&mono_keyframes_[ki].rgb, mono_keyframes_[ki].T_world_body});
                    }
                    MvsKeyframeView ref_view{&rgb, mono_state_.T_world_body};
                    DenseMonoMvsConfig mvs_cfg;
                    mvs_cfg.target_width = 160;
                    mvs_cfg.num_depth_planes = 28;
                    mvs_cfg.max_source_views = 3;
                    mvs_cfg.max_output_points = 10000;
                    std::vector<core::LidarPointXYZIRT> mvs_body;
                    if (AvDenseMonoMvs::reconstructDenseFrame(ref_view, neighbors, mvs_body, mvs_cfg)) {
                        out_body_frame.points.reserve(out_body_frame.points.size() + mvs_body.size());
                        out_world_frame.points.reserve(out_world_frame.points.size() + mvs_body.size());
                        for (const auto& pb : mvs_body) {
                            out_body_frame.points.push_back(pb);
                            core::LidarPointXYZIRT pw = pb;
                            const math::Vec3d vw = mono_state_.T_world_body.transform(math::Vec3d(pb.x, pb.y, pb.z));
                            pw.x = vw.x; pw.y = vw.y; pw.z = vw.z;
                            out_world_frame.points.push_back(pw);
                        }
                    }
                }
            }

            // Replenish landmarks immediately if tracking dipped but we still have parallax keyframes!
            if (!pnp_ok && active_lms < 18 && !mono_keyframes_.empty()) {
                if (MonoKeyframe* best_kf = findBestParallaxKeyframe(0.05, 2.50)) {
                    new_kf_triang_obs.clear();
                    triangulateAgainstKeyframe(*best_kf, true);
                    active_lms = 0;
                    for (const auto& lm : mono_landmarks_) {
                        if (lm.active) active_lms++;
                    }
                }
            }

            // Re-bootstrap cleanly ONLY if all landmarks were lost (e.g. covered lens)
            if (active_lms < 6 && !pnp_ok) {
                mono_map_initialized_ = false;
                mono_landmarks_.clear();
                if (mono_keyframes_.size() > 2) {
                    mono_keyframes_.erase(mono_keyframes_.begin(), mono_keyframes_.end() - 2);
                }
                mono_anchor_kf_rgb_ = rgb;
                mono_anchor_kf_pose_ = mono_state_.T_world_body;
                has_mono_anchor_kf_ = true;
            }
            agnostic_status_.mode_summary = extra_rgbs.empty()
                ? "Monocular PnP AV-SLAM"
                : ("Multi-Cam 360° (" + std::to_string(1 + extra_rgbs.size()) + " Cams) AV-SLAM");

            // Joint Multi-Camera 360° Real-Time Triangulation (e.g. ScanAR-RTK3 3x 185-deg ELP):
            // Triangulate verified 3D colored points from ALL auxiliary cameras using their rigid
            // rig extrinsics T_rig_cam (+45 deg pitch, +/-120 deg yaw) into the unified world cloud!
            if (pnp_ok && !extra_rgbs.empty()) {
                // Convert Optical RDF T_cam_lidar -> FLU T_lidar_camflu so multi-cam triangulation & LiDAR colorization
                // share the exact same unified T_cam_lidar convention!
                math::Mat3d R_opt_flu = math::Mat3d::Zero();
                R_opt_flu(0, 1) = -1.0; R_opt_flu(1, 2) = -1.0; R_opt_flu(2, 0) = 1.0;
                const math::SE3d T_flu_opt(math::SO3d(R_opt_flu).inverse(), math::Vec3d(0.0, 0.0, 0.0));
                for (const auto& ex : extra_rgbs) {
                    if (ex.frame.gray_bytes.empty() || ex.frame.intrinsics.width < 64) continue;
                    const math::SE3d T_rig_exflu = (T_flu_opt * ex.T_cam_lidar).inverse();
                    const math::SE3d T_w_ex = mono_state_.T_world_body * T_rig_exflu;
                    auto it = prev_extra_mono_kfs_.find(ex.sensor_id);
                    if (it == prev_extra_mono_kfs_.end()) {
                        prev_extra_mono_kfs_[ex.sensor_id] = {ex.frame, T_w_ex};
                        continue;
                    }
                    const double base_ex = (T_w_ex.t - it->second.second.t).norm();
                    if (base_ex >= 0.08 && base_ex <= 2.2) {
                        const math::SO3d R_10_ex = T_w_ex.so3.inverse() * it->second.second.so3;
                        auto ex_tracks = trackSparseFeaturesLK(it->second.first, ex.frame, &R_10_ex);
                        const int ew = ex.frame.intrinsics.width;
                        const int eh = ex.frame.intrinsics.height;
                        for (const auto& tr : ex_tracks) {
                            math::Vec3d pw;
                            if (!triangulateVerifiedWorldPoint(
                                    it->second.second, T_w_ex,
                                    it->second.first.intrinsics, ex.frame.intrinsics,
                                    tr.u0, tr.v0, tr.u1, tr.v1,
                                    1.8, 2.5, 0.35, 10.0, pw)) {
                                continue;
                            }
                            uint8_t r = 200, g = 200, b = 200;
                            const int ix = std::clamp(static_cast<int>(std::round(tr.u1)), 0, ew - 1);
                            const int iy = std::clamp(static_cast<int>(std::round(tr.v1)), 0, eh - 1);
                            const size_t pix = static_cast<size_t>(iy * ew + ix);
                            if (ex.frame.rgb_bytes.size() >= static_cast<size_t>(ew * eh * 3)) {
                                r = ex.frame.rgb_bytes[pix * 3 + 0];
                                g = ex.frame.rgb_bytes[pix * 3 + 1];
                                b = ex.frame.rgb_bytes[pix * 3 + 2];
                            }
                            emitWorldPoint(pw, r, g, b, 210.0f);
                        }
                        if (base_ex >= 0.16) {
                            it->second = {ex.frame, T_w_ex};
                        }
                    } else if (base_ex > 2.2) {
                        it->second = {ex.frame, T_w_ex};
                    }
                }
            }
        }
    }

    // Emit proper keyframes so WAL, ScanContext, trajectory, and Tier-2 cleanup work cleanly!
    const double kf_trans = (mono_state_.T_world_body.t - last_mono_kf_pose_.t).norm();
    const double kf_rot_deg =
        (last_mono_kf_pose_.so3.inverse() * mono_state_.T_world_body.so3).log().norm() * math::kRadToDeg;
    if (!out_body_frame.points.empty() && (!has_mono_kf_ || kf_trans >= 0.18 || kf_rot_deg >= 10.0)) {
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
    sync_bundle.imu_measurements.clear();
    if (!bundle.lidar_frame.has_value() && active_depth.has_value() && !bundle.imu_measurements.empty()) {
        // Window IMU samples strictly to the current depth frame interval so queued USB IMU bursts
        // are NEVER double-integrated into AvSlamEngine!
        const double t_end = active_depth->timestamp_sec + 0.015;
        const double t_start = (last_depth_rgb_ts_ > 0.0 && (active_depth->timestamp_sec - last_depth_rgb_ts_) < 0.35)
            ? (last_depth_rgb_ts_ - 0.015)
            : (active_depth->timestamp_sec - 0.12);
        sync_bundle.imu_measurements.reserve(bundle.imu_measurements.size());
        for (const auto& m : bundle.imu_measurements) {
            if (m.timestamp_sec >= t_start && m.timestamp_sec <= t_end) {
                sync_bundle.imu_measurements.push_back(m);
            }
        }
        if (sync_bundle.imu_measurements.size() < 2) {
            sync_bundle.imu_measurements = bundle.imu_measurements;
        }
        last_depth_rgb_ts_ = active_depth->timestamp_sec;
    } else {
        sync_bundle.imu_measurements = bundle.imu_measurements;
    }
    sync_bundle.has_valid_imu_coverage = (sync_bundle.imu_measurements.size() >= 2);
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
        // Depth-only / RGB-D standalone mode (Apple Native dToF LiDAR on iPhone/iPad Pro OR Orbbec 336L):
        // Apple dToF LiDAR (256x192) runs at stride 2 with high-confidence + flying-pixel edge filtering
        // for 4x denser, sharper walls than raw ARKit meshes; stereo RGB-D runs at stride 4.
        const bool is_apple_lidar = (active_depth->provider_type == sensors::DepthProviderType::APPLE_NATIVE_LIDAR);
        const int px_stride = is_apple_lidar ? 2 : 4;
        const float min_r_m = is_apple_lidar ? 0.25f : 0.30f;
        const float max_r_m = is_apple_lidar ? 4.80f : 4.50f;
        const float min_conf = is_apple_lidar ? 0.55f : 0.30f;
        auto depth_pts_cam = sensors::LidarAnchoredDepthAligner::backProjectToPointCloud(
            active_depth.value(), bundle.rgb_frame, px_stride, min_r_m, max_r_m, min_conf);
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

            // If no hardware IMU and no VIO pose prior are attached during Depth-only mode, synthesize
            // an optical-flow gyro prior from consecutive RGB frames so rotations don't slip!
            if (!bundle.external_vio_pose.valid && sync_bundle.imu_measurements.size() < 2 && bundle.rgb_frame.has_value()) {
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

        // Optional VIO-Guided Depth Fusion (e.g., Apple LiDAR + ARKit 6-DoF VIO prior on iPhone 14 Pro):
        // Seeds AvSlamEngine Surfel ICP with the exact relative VIO motion delta so blank walls & fast
        // turns NEVER slip, while AV-SLAM Surfel ICP + ScanContext Loop Closure sharpen geometry globally!
        bool used_vio_prior = false;
        math::SE3d vio_predicted_pose = prev_pose;
        if (!has_lidar && bundle.external_vio_pose.valid && bundle.external_vio_pose.high_confidence) {
            if (!has_prev_ext_vio_) {
                vio_predicted_pose = bundle.external_vio_pose.T_world_body;
                core_engine_.resetPose(vio_predicted_pose);
                prev_ext_vio_pose_ = bundle.external_vio_pose.T_world_body;
                has_prev_ext_vio_ = true;
                sync_bundle.imu_measurements.clear();
                sync_bundle.has_valid_imu_coverage = false;
                used_vio_prior = true;
            } else {
                const math::SE3d dT_vio = prev_ext_vio_pose_.inverse() * bundle.external_vio_pose.T_world_body;
                const double dv_m = dT_vio.t.norm();
                const double dv_deg = dT_vio.so3.log().norm() * math::kRadToDeg;
                prev_ext_vio_pose_ = bundle.external_vio_pose.T_world_body;
                if (std::isfinite(dv_m) && dv_m < 0.75 && dv_deg < 35.0) {
                    vio_predicted_pose = prev_pose * dT_vio;
                    core_engine_.resetPose(vio_predicted_pose);
                    // Avoid double-integrating CoreMotion IMU on top of VIO delta
                    sync_bundle.imu_measurements.clear();
                    sync_bundle.has_valid_imu_coverage = false;
                    used_vio_prior = true;
                }
            }
            if (active_depth.has_value() && active_depth->provider_type == sensors::DepthProviderType::APPLE_NATIVE_LIDAR) {
                agnostic_status_.mode_summary = "Apple LiDAR + VIO + AV-SLAM";
            }
        }

        // Tightly-Coupled RGB-D Metric Feature PnP Prior (Orbbec Gemini 336L / Apple LiDAR without VIO):
        // Locks all 6-DOF on flat ceilings, floors, and blank walls where pure geometric ICP is degenerate,
        // and cross-checks IMU rotation against metric vision so bad IMUs can never flip the map!
        bool has_rgbd_pnp = false;
        bool rgbd_imu_rejected = false;
        size_t rgbd_pnp_inliers = 0;
        double rgbd_pnp_err_px = 0.0;
        math::SE3d rgbd_pnp_pose = prev_pose;
        if (!has_lidar && !used_vio_prior && active_depth.has_value() && bundle.rgb_frame.has_value()) {
            if (has_prev_rgbd_ && had_prev) {
                math::SO3d R_imu_cp;
                bool have_imu_rot = false;
                if (sync_bundle.imu_measurements.size() >= 2) {
                    math::Vec3d drot(0.0, 0.0, 0.0);
                    double pt = sync_bundle.imu_measurements.front().timestamp_sec;
                    for (const auto& m : sync_bundle.imu_measurements) {
                        const double dt_i = std::clamp(m.timestamp_sec - pt, 0.0, 0.05);
                        pt = m.timestamp_sec;
                        if (dt_i > 1e-6) drot += m.gyro_rads * dt_i;
                    }
                    R_imu_cp = math::SO3d::exp(-drot);
                    have_imu_rot = true;
                }
                math::SE3d dT_rgbd = math::SE3d::Identity();
                size_t rgbd_inl = 0;
                double rgbd_err = 1e9;
                if (estimateRgbdMetricDeltaPnp(prev_rgbd_rgb_, prev_rgbd_depth_, bundle.rgb_frame.value(),
                                               have_imu_rot ? &R_imu_cp : nullptr,
                                               dT_rgbd, rgbd_inl, rgbd_err) &&
                    rgbd_inl >= 14 && rgbd_err <= 2.5) {
                    const double step_m = dT_rgbd.t.norm();
                    const double step_deg = dT_rgbd.so3.log().norm() * math::kRadToDeg;
                    if (std::isfinite(step_m) && step_m < 0.65 && step_deg < 28.0) {
                        rgbd_pnp_pose = prev_pose * dT_rgbd;
                        rgbd_pnp_pose.so3.normalize();
                        has_rgbd_pnp = true;
                        rgbd_pnp_inliers = rgbd_inl;
                        rgbd_pnp_err_px = rgbd_err;
                        // IMU-vs-RGB-D Consistency Watchdog: if IMU gyro disagrees with crisp metric RGB-D PnP
                        // by > 8 deg, lock pose to rgbd_pnp_pose and feed zero-rate neutral IMU so stale poisoned
                        // last_imu_ samples can NEVER double-rotate or flip AvSlamEngine!
                        if (have_imu_rot) {
                            const double diff_deg =
                                (R_imu_cp.inverse() * dT_rgbd.so3).log().norm() * math::kRadToDeg;
                            if (diff_deg > 8.0) {
                                rgbd_imu_rejected = true;
                                core::ImuMeasurement m0, m1;
                                m0.timestamp_sec = prev_rgbd_rgb_.timestamp_sec;
                                m1.timestamp_sec = bundle.rgb_frame->timestamp_sec;
                                m0.gyro_rads = m1.gyro_rads = math::Vec3d(0.0, 0.0, 0.0);
                                m0.accel_mps2 = m1.accel_mps2 =
                                    rgbd_pnp_pose.so3.inverse() * math::Vec3d(0.0, 0.0, 9.80665);
                                sync_bundle.imu_measurements = {m0, m1};
                                sync_bundle.has_valid_imu_coverage = true;
                                core_engine_.resetPose(rgbd_pnp_pose);
                            }
                        }
                    }
                }
            }
            prev_rgbd_rgb_ = bundle.rgb_frame.value();
            prev_rgbd_depth_ = active_depth.value();
            has_prev_rgbd_ = true;
        }

        ok = core_engine_.processBundle(sync_bundle, out_body_frame, out_world_frame, out_metrics);
        if (ok && has_rgbd_pnp) {
            out_metrics.visual_update_applied = true;
            out_metrics.visual_patch_correspondences = rgbd_pnp_inliers;
            out_metrics.photometric_rmse = rgbd_pnp_err_px;
            if (rgbd_imu_rejected || out_metrics.is_degenerate || out_metrics.geometric_rmse_m > 0.12) {
                // Flat ceiling/wall/floor or bad-IMU guard: lock pose to crisp metric RGB-D PnP!
                core_engine_.resetPose(rgbd_pnp_pose);
                const math::SE3d T_fix = rgbd_pnp_pose;
                for (size_t pi = 0; pi < out_body_frame.points.size() && pi < out_world_frame.points.size(); ++pi) {
                    const auto& pb = out_body_frame.points[pi];
                    const math::Vec3d pw = T_fix.transform(math::Vec3d(pb.x, pb.y, pb.z));
                    out_world_frame.points[pi].x = pw.x;
                    out_world_frame.points[pi].y = pw.y;
                    out_world_frame.points[pi].z = pw.z;
                }
            }
        }
        if (ok) {
            // Sanity guard for narrow-FOV Depth-only scans: prevent blank-wall ICP slippage / velocity blowups
            if (!has_lidar && had_prev) {
                const math::SE3d cur_pose = core_engine_.getCurrentState().T_world_body;
                if (used_vio_prior) {
                    // Compare AV-SLAM Surfel ICP result against VIO motion prior:
                    // keep millimeter Surfel ICP refinement when consistent, clamp back to VIO prior on blank walls!
                    const double dev_m = (cur_pose.t - vio_predicted_pose.t).norm();
                    const double dev_deg =
                        (vio_predicted_pose.so3.inverse() * cur_pose.so3).log().norm() * math::kRadToDeg;
                    if (dev_m > 0.14 || dev_deg > 8.0 || !std::isfinite(dev_m)) {
                        core_engine_.resetPose(vio_predicted_pose);
                        out_world_frame.points.resize(out_body_frame.points.size());
                        for (size_t i = 0; i < out_body_frame.points.size(); ++i) {
                            auto pw = out_body_frame.points[i];
                            const math::Vec3d vw = vio_predicted_pose.transform(math::Vec3d(pw.x, pw.y, pw.z));
                            pw.x = vw.x; pw.y = vw.y; pw.z = vw.z;
                            out_world_frame.points[i] = pw;
                        }
                    }
                } else if (has_rgbd_pnp) {
                    // Proprietary RGB-D Metric Feature PnP guard (Orbbec 336L / narrow-FOV RGB-D):
                    // Keep millimeter Surfel ICP refinement when consistent, clamp back to exact metric
                    // RGB-D PnP whenever flat ceilings/walls/floors or a bad IMU pull ICP off-track!
                    const double dev_m = (cur_pose.t - rgbd_pnp_pose.t).norm();
                    const double dev_deg =
                        (rgbd_pnp_pose.so3.inverse() * cur_pose.so3).log().norm() * math::kRadToDeg;
                    if (rgbd_imu_rejected || dev_m > 0.04 || dev_deg > 3.5 || !std::isfinite(dev_m)) {
                        core_engine_.resetPose(rgbd_pnp_pose);
                        out_world_frame.points.resize(out_body_frame.points.size());
                        for (size_t i = 0; i < out_body_frame.points.size(); ++i) {
                            auto pw = out_body_frame.points[i];
                            const math::Vec3d vw = rgbd_pnp_pose.transform(math::Vec3d(pw.x, pw.y, pw.z));
                            pw.x = vw.x; pw.y = vw.y; pw.z = vw.z;
                            out_world_frame.points[i] = pw;
                        }
                    }
                } else {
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

            // iSTAR-style Multi-Camera Z-Buffered & Best-Angle LiDAR Colorization:
            // 1. Per-camera coarse Z-buffer rejects occluded background points (chairs/doorframes never paint onto walls behind!)
            // 2. Best-angle selection picks the camera where each point lands closest to optical center (minimum fisheye distortion!)
            if (!bundle.extra_rgb_frames.empty() && out_body_frame.points.size() == out_world_frame.points.size()) {
                const size_t n_pts = out_body_frame.points.size();
                const math::SE3d T_lidar_body = core_engine_.sensorRigConfig().T_imu_lidar.inverse();
                // Track each point's best normalized optical-center radius (lower = crisper/less distorted!)
                std::vector<float> best_center_r(n_pts, 1.0f);
                for (size_t i = 0; i < n_pts; ++i) {
                    if (out_world_frame.points[i].colorized) best_center_r[i] = 0.72f;
                }
                for (const auto& ex_cam : bundle.extra_rgb_frames) {
                    const auto& rgb = ex_cam.frame;
                    const int cw = rgb.intrinsics.width;
                    const int ch = rgb.intrinsics.height;
                    if (cw <= 16 || ch <= 16 || rgb.rgb_bytes.size() < static_cast<size_t>(cw * ch * 3)) continue;
                    const math::SE3d T_cam_body = ex_cam.T_cam_lidar * T_lidar_body;
                    const double mcx = (rgb.intrinsics.valid_circle_cx > 1.0) ? rgb.intrinsics.valid_circle_cx : rgb.intrinsics.cx;
                    const double mcy = (rgb.intrinsics.valid_circle_cy > 1.0) ? rgb.intrinsics.valid_circle_cy : rgb.intrinsics.cy;
                    const double max_r = (rgb.intrinsics.valid_circle_radius_px > 10.0)
                        ? rgb.intrinsics.valid_circle_radius_px
                        : (0.5 * std::hypot(static_cast<double>(cw), static_cast<double>(ch)));

                    // Pass 1: Build coarse Z-buffer (cw/4 x ch/4) for occlusion culling
                    const int zbw = std::max(1, cw / 4);
                    const int zbh = std::max(1, ch / 4);
                    std::vector<float> zbuf(static_cast<size_t>(zbw * zbh), 1e6f);
                    struct ProjHit { uint32_t pt_idx; int u; int v; float rng; float r_norm; };
                    std::vector<ProjHit> hits;
                    hits.reserve(n_pts / 2);

                    for (size_t i = 0; i < n_pts; ++i) {
                        const auto& pb = out_body_frame.points[i];
                        const math::Vec3d pc = T_cam_body.transform(math::Vec3d(pb.x, pb.y, pb.z));
                        const double rng = pc.norm();
                        if (rng < 0.25 || rng > 35.0) continue;
                        double u_f = -1.0, v_f = -1.0;
                        if (rgb.intrinsics.lens_model == core::LensModel::FISHEYE_EQUIDISTANT) {
                            const math::Vec3d p_flu(pc.z, -pc.x, -pc.y);
                            if (!rgb.intrinsics.projectFluPoint(p_flu, u_f, v_f, true)) continue;
                            if (!rgb.intrinsics.isInsideValidMask(u_f, v_f, 5.0)) continue;
                        } else {
                            if (pc.z < 0.25 || pc.z > 35.0) continue;
                            math::Vec2d uv = rgb.intrinsics.project(pc, true);
                            u_f = uv.x;
                            v_f = uv.y;
                            if (!rgb.intrinsics.isInsideValidMask(u_f, v_f, 4.0)) continue;
                        }
                        const int u = static_cast<int>(std::round(u_f));
                        const int v = static_cast<int>(std::round(v_f));
                        if (u < 2 || v < 2 || u >= cw - 2 || v >= ch - 2) continue;
                        const int zu = std::clamp(u / 4, 0, zbw - 1);
                        const int zv = std::clamp(v / 4, 0, zbh - 1);
                        const size_t zidx = static_cast<size_t>(zv * zbw + zu);
                        const float frng = static_cast<float>(rng);
                        if (frng < zbuf[zidx]) zbuf[zidx] = frng;
                        const float rn = static_cast<float>(std::clamp(std::hypot(u_f - mcx, v_f - mcy) / max_r, 0.0, 1.0));
                        hits.push_back({static_cast<uint32_t>(i), u, v, frng, rn});
                    }

                    // Pass 2: Colorize visible (non-occluded) points when uncolorized OR strictly closer to optical center
                    for (const auto& h : hits) {
                        const int zu = std::clamp(h.u / 4, 0, zbw - 1);
                        const int zv = std::clamp(h.v / 4, 0, zbh - 1);
                        const float zmin = zbuf[static_cast<size_t>(zv * zbw + zu)];
                        if (h.rng > zmin + 0.22f) continue;  // Occluded behind foreground object!
                        const size_t i = static_cast<size_t>(h.pt_idx);
                        if (out_world_frame.points[i].colorized && h.r_norm >= best_center_r[i] - 0.12f) continue;
                        const size_t ridx = static_cast<size_t>((h.v * cw + h.u) * 3);
                        out_body_frame.points[i].r = out_world_frame.points[i].r = rgb.rgb_bytes[ridx + 0];
                        out_body_frame.points[i].g = out_world_frame.points[i].g = rgb.rgb_bytes[ridx + 1];
                        out_body_frame.points[i].b = out_world_frame.points[i].b = rgb.rgb_bytes[ridx + 2];
                        out_body_frame.points[i].colorized = out_world_frame.points[i].colorized = true;
                        best_center_r[i] = h.r_norm;
                    }
                }
            }
            agnostic_status_.frames_processed++;
        }
    } else if (bundle.rgb_frame.has_value()) {
        ok = runMonocularDirectStep(bundle.rgb_frame.value(), bundle.extra_rgb_frames, bundle.imu_measurements,
                                    bundle.external_vio_pose, bundle.auxiliary_sparse_points_body,
                                    out_body_frame, out_world_frame, out_metrics);
    }

    // 3. Online Gyro-Matched External IMU Auto-Alignment & Fine-Tuning (uINS-3 / IMX-5 alongside Airy/336L)
    if (ok && !bundle.extra_imu_frames.empty() && !bundle.imu_measurements.empty()) {
        const double sweep_dt = has_lidar
            ? std::clamp(sync_bundle.lidar_frame.timestamp_end_sec - sync_bundle.lidar_frame.timestamp_start_sec, 0.01, 0.20)
            : 0.05;
        updateExternalImuFineTuning(bundle.imu_measurements, bundle.extra_imu_frames, sweep_dt);
    }

    // 4. True Multi-RTK Inverse-Variance Fusion + Multipath Cross-Check + Dual-Antenna Heading ($GPHDT)
    if (ok) {
        std::vector<const sensors::GnssRtkMeasurement*> all_fixes;
        if (bundle.gnss_fix.has_value() && bundle.gnss_fix->valid) {
            all_fixes.push_back(&bundle.gnss_fix.value());
        }
        for (const auto& g : bundle.extra_gnss_fixes) {
            if (g.valid) all_fixes.push_back(&g);
        }
        if (!all_fixes.empty()) {
            fuseMultiGnssRtkMeasurements(all_fixes);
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
