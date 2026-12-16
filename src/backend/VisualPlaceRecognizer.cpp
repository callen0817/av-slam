#include "avscan/backend/VisualPlaceRecognizer.hpp"
#include "avscan/slam/AvDenseMonoMvs.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <numeric>
#include <unordered_map>

namespace avscan {
namespace backend {

namespace {

static std::vector<uint8_t> ensureGrayBytes(const core::RgbFrame& rgb) {
    const int w = rgb.intrinsics.width;
    const int h = rgb.intrinsics.height;
    if (w <= 0 || h <= 0) return {};
    const size_t n = static_cast<size_t>(w * h);
    if (rgb.gray_bytes.size() >= n) return rgb.gray_bytes;
    if (rgb.rgb_bytes.size() < n * 3) return {};
    std::vector<uint8_t> gray(n);
    for (size_t i = 0; i < n; ++i) {
        gray[i] = static_cast<uint8_t>(
            (77u * rgb.rgb_bytes[i * 3 + 0] +
             150u * rgb.rgb_bytes[i * 3 + 1] +
             29u * rgb.rgb_bytes[i * 3 + 2]) >> 8);
    }
    return gray;
}

struct GrayLevel {
    int w{0};
    int h{0};
    std::vector<uint8_t> data;
};

static std::vector<GrayLevel> build4LevelPyramid(const std::vector<uint8_t>& gray, int w, int h) {
    std::vector<GrayLevel> pyr;
    if (w < 16 || h < 16 || gray.size() < static_cast<size_t>(w * h)) return pyr;
    pyr.push_back({w, h, gray});
    for (int lvl = 1; lvl < 4; ++lvl) {
        const auto& prev = pyr.back();
        const int nw = prev.w / 2;
        const int nh = prev.h / 2;
        if (nw < 16 || nh < 16) break;
        GrayLevel cur;
        cur.w = nw;
        cur.h = nh;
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

static inline double sampleBilinear(const GrayLevel& img, double x, double y) {
    const int x0 = static_cast<int>(std::floor(x));
    const int y0 = static_cast<int>(std::floor(y));
    const double fx = x - x0;
    const double fy = y - y0;
    const size_t row0 = static_cast<size_t>(y0 * img.w);
    const size_t row1 = static_cast<size_t>((y0 + 1) * img.w);
    const double v00 = img.data[row0 + x0];
    const double v10 = img.data[row0 + x0 + 1];
    const double v01 = img.data[row1 + x0];
    const double v11 = img.data[row1 + x0 + 1];
    return (1.0 - fy) * ((1.0 - fx) * v00 + fx * v10) +
           fy * ((1.0 - fx) * v01 + fx * v11);
}

static bool trackPointPyramidalLK(const std::vector<GrayLevel>& pyr0,
                                  const std::vector<GrayLevel>& pyr1,
                                  double u0, double v0,
                                  double& u1_out, double& v1_out,
                                  double init_u1, double init_v1) {
    if (pyr0.empty() || pyr0.size() != pyr1.size()) return false;
    const int num_lvls = static_cast<int>(pyr0.size());
    const double top_scale = 1.0 / static_cast<double>(1 << (num_lvls - 1));
    double ux = init_u1 * top_scale;
    double vy = init_v1 * top_scale;
    constexpr int half_w = 3;

    for (int lvl = num_lvls - 1; lvl >= 0; --lvl) {
        const auto& I0 = pyr0[lvl];
        const auto& I1 = pyr1[lvl];
        const double sc = 1.0 / static_cast<double>(1 << lvl);
        const double p0x = u0 * sc;
        const double p0y = v0 * sc;
        if (p0x < half_w + 2 || p0y < half_w + 2 ||
            p0x >= I0.w - half_w - 2 || p0y >= I0.h - half_w - 2) {
            return false;
        }
        if (lvl < num_lvls - 1) {
            ux *= 2.0;
            vy *= 2.0;
        }

        double patch0[49], gx[49], gy[49];
        double a00 = 0.0, a01 = 0.0, a11 = 0.0;
        int idx = 0;
        for (int dy = -half_w; dy <= half_w; ++dy) {
            for (int dx = -half_w; dx <= half_w; ++dx, ++idx) {
                const double x = p0x + dx;
                const double y = p0y + dy;
                patch0[idx] = sampleBilinear(I0, x, y);
                const double ix = 0.5 * (sampleBilinear(I0, x + 1.0, y) - sampleBilinear(I0, x - 1.0, y));
                const double iy = 0.5 * (sampleBilinear(I0, x, y + 1.0) - sampleBilinear(I0, x, y - 1.0));
                gx[idx] = ix;
                gy[idx] = iy;
                a00 += ix * ix;
                a01 += ix * iy;
                a11 += iy * iy;
            }
        }
        const double det = a00 * a11 - a01 * a01;
        if (det < 25.0) return false;
        const double inv_det = 1.0 / det;

        bool converged = false;
        for (int it = 0; it < 10; ++it) {
            if (ux < half_w + 2 || vy < half_w + 2 ||
                ux >= I1.w - half_w - 2 || vy >= I1.h - half_w - 2) {
                return false;
            }
            double b0 = 0.0, b1 = 0.0;
            idx = 0;
            for (int dy = -half_w; dy <= half_w; ++dy) {
                for (int dx = -half_w; dx <= half_w; ++dx, ++idx) {
                    const double diff = sampleBilinear(I1, ux + dx, vy + dy) - patch0[idx];
                    b0 += gx[idx] * diff;
                    b1 += gy[idx] * diff;
                }
            }
            const double du = -(a11 * b0 - a01 * b1) * inv_det;
            const double dv = -(-a01 * b0 + a00 * b1) * inv_det;
            if (!std::isfinite(du) || !std::isfinite(dv)) return false;
            ux += du;
            vy += dv;
            if (du * du + dv * dv < 1e-4) {
                converged = true;
                break;
            }
        }
        if (!converged && lvl == 0) {
            if (ux < half_w + 2 || vy < half_w + 2 ||
                ux >= I1.w - half_w - 2 || vy >= I1.h - half_w - 2) {
                return false;
            }
        }
    }
    u1_out = ux;
    v1_out = vy;
    return true;
}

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
            if (std::abs(M[r][col]) > max_abs) {
                max_abs = std::abs(M[r][col]);
                piv = r;
            }
        }
        if (max_abs < 1e-12 || !std::isfinite(max_abs)) return false;
        if (piv != col) {
            for (int c = col; c < 7; ++c) std::swap(M[col][c], M[piv][c]);
        }
        const double inv_piv = 1.0 / M[col][col];
        for (int r = col + 1; r < 6; ++r) {
            const double f = M[r][col] * inv_piv;
            for (int c = col + 1; c < 7; ++c) M[r][c] -= f * M[col][c];
        }
    }
    for (int r = 5; r >= 0; --r) {
        double s = M[r][6];
        for (int c = r + 1; c < 6; ++c) s -= M[r][c] * x_out[c];
        x_out[r] = s / M[r][r];
        if (!std::isfinite(x_out[r])) return false;
    }
    return true;
}

struct LoopPnpObs {
    math::Vec3d p_target;
    double u_query{0.0};
    double v_query{0.0};
};

// Clean-room 6-DOF Analytical Lie-Algebra se(3) Huber-IRLS Bearing-Ray PnP
// Solves T_query_target (and outputs T_target_query = T_query_target.inverse())
static bool solveLoopPnpSe3(const std::vector<LoopPnpObs>& obs,
                            const core::CameraIntrinsics& query_intr,
                            math::SE3d& io_T_target_query,
                            size_t& out_inliers,
                            double& out_mean_err_px) {
    out_inliers = 0;
    out_mean_err_px = 1e9;
    if (obs.size() < 12) return false;

    const double f_eff = 0.5 * (std::max(50.0, query_intr.fx) + std::max(50.0, query_intr.fy));
    std::vector<math::Vec3d> obs_rays(obs.size());
    for (size_t i = 0; i < obs.size(); ++i) {
        obs_rays[i] = query_intr.unprojectToFluRay(obs[i].u_query, obs[i].v_query);
    }

    math::SE3d T_qt = io_T_target_query.inverse();
    std::vector<bool> inliers(obs.size(), false);
    constexpr double huber_delta = 3.0;
    constexpr double inlier_thresh_px = 4.0;

    auto runIters = [&](int max_iters, bool inliers_only) -> bool {
        double lambda = 1e-3;
        for (int iter = 0; iter < max_iters; ++iter) {
            double H[6][6]{};
            double g[6]{};
            size_t valid_cnt = 0;
            double total_cost = 0.0;

            for (size_t i = 0; i < obs.size(); ++i) {
                if (inliers_only && !inliers[i]) continue;
                const math::Vec3d pq = T_qt.transform(obs[i].p_target);
                const double d = pq.norm();
                if (d <= 0.15) continue;
                if (query_intr.lens_model == core::LensModel::PINHOLE_RADTAN && pq.x <= 0.12) continue;

                const math::Vec3d u = pq * (1.0 / d);
                const math::Vec3d r_vec = (u - obs_rays[i]) * f_eff;
                const double e = r_vec.norm();
                if (e > 120.0) continue;

                const double w = (e <= huber_delta) ? 1.0 : (huber_delta / e);
                total_cost += w * r_vec.squaredNorm();
                valid_cnt++;

                const double s = f_eff / d;
                const double P[3][3] = {
                    {s * (1.0 - u.x * u.x), -s * u.x * u.y, -s * u.x * u.z},
                    {-s * u.y * u.x, s * (1.0 - u.y * u.y), -s * u.y * u.z},
                    {-s * u.z * u.x, -s * u.z * u.y, s * (1.0 - u.z * u.z)}
                };
                double J[3][6]{};
                for (int r = 0; r < 3; ++r) {
                    J[r][0] = P[r][0];
                    J[r][1] = P[r][1];
                    J[r][2] = P[r][2];
                    J[r][3] = -P[r][1] * pq.z + P[r][2] * pq.y;
                    J[r][4] =  P[r][0] * pq.z - P[r][2] * pq.x;
                    J[r][5] = -P[r][0] * pq.y + P[r][1] * pq.x;
                }
                const double rv[3] = {r_vec.x, r_vec.y, r_vec.z};
                for (int r = 0; r < 6; ++r) {
                    g[r] -= w * (J[0][r] * rv[0] + J[1][r] * rv[1] + J[2][r] * rv[2]);
                    for (int c = r; c < 6; ++c) {
                        H[r][c] += w * (J[0][r] * J[0][c] + J[1][r] * J[1][c] + J[2][r] * J[2][c]);
                    }
                }
            }
            if (valid_cnt < 10) return false;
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
            if (drho.norm() > 2.0 || dphi.norm() > 0.7) {
                lambda *= 10.0;
                continue;
            }
            const math::SE3d T_cand = math::SE3d(math::SO3d::exp(dphi), drho) * T_qt;
            double cand_cost = 0.0;
            for (size_t i = 0; i < obs.size(); ++i) {
                if (inliers_only && !inliers[i]) continue;
                const math::Vec3d pq = T_cand.transform(obs[i].p_target);
                const double d = pq.norm();
                if (d <= 0.15 || (query_intr.lens_model == core::LensModel::PINHOLE_RADTAN && pq.x <= 0.12)) {
                    cand_cost += 6400.0;
                    continue;
                }
                const math::Vec3d r_vec = (pq * (1.0 / d) - obs_rays[i]) * f_eff;
                const double e = r_vec.norm();
                const double w = (e <= huber_delta) ? 1.0 : (huber_delta / e);
                cand_cost += w * r_vec.squaredNorm();
            }
            if (cand_cost <= total_cost + 1e-6) {
                T_qt = T_cand;
                lambda = std::max(1e-5, lambda * 0.3);
                if (drho.norm() < 1e-4 && dphi.norm() < 1e-4) break;
            } else {
                lambda = std::min(1e4, lambda * 5.0);
            }
        }
        return true;
    };

    if (!runIters(14, false)) return false;

    size_t inl = 0;
    for (size_t i = 0; i < obs.size(); ++i) {
        const math::Vec3d pq = T_qt.transform(obs[i].p_target);
        double pu = 0.0, pv = 0.0;
        if (query_intr.projectFluPoint(pq, pu, pv, true) &&
            std::hypot(pu - obs[i].u_query, pv - obs[i].v_query) <= inlier_thresh_px) {
            inliers[i] = true;
            inl++;
        }
    }
    if (inl < 10) return false;
    runIters(10, true);

    double sum_err = 0.0;
    inl = 0;
    for (size_t i = 0; i < obs.size(); ++i) {
        const math::Vec3d pq = T_qt.transform(obs[i].p_target);
        double pu = 0.0, pv = 0.0;
        if (query_intr.projectFluPoint(pq, pu, pv, true)) {
            const double err = std::hypot(pu - obs[i].u_query, pv - obs[i].v_query);
            if (err <= inlier_thresh_px) {
                inliers[i] = true;
                sum_err += err;
                inl++;
            }
        }
    }
    if (inl < 10) return false;

    io_T_target_query = T_qt.inverse();
    io_T_target_query.so3.normalize();
    out_inliers = inl;
    out_mean_err_px = sum_err / static_cast<double>(inl);
    return true;
}

}  // namespace

core::RgbFrame VisualPlaceRecognizer::downsampleRgbKeyframe(const core::RgbFrame& src, int max_width) {
    core::RgbFrame dst;
    dst.timestamp_sec = src.timestamp_sec;
    dst.intrinsics = src.intrinsics;
    const int sw = src.intrinsics.width;
    const int sh = src.intrinsics.height;
    if (sw <= 0 || sh <= 0) return dst;

    const int target_w = std::max(64, max_width);
    if (sw <= target_w) {
        dst = src;
        if (dst.gray_bytes.empty()) dst.gray_bytes = ensureGrayBytes(dst);
        return dst;
    }

    const double scale = static_cast<double>(target_w) / static_cast<double>(sw);
    const int dw = target_w;
    const int dh = std::max(48, static_cast<int>(std::round(sh * scale)));
    dst.intrinsics.width = dw;
    dst.intrinsics.height = dh;
    dst.intrinsics.fx = src.intrinsics.fx * (static_cast<double>(dw) / static_cast<double>(sw));
    dst.intrinsics.fy = src.intrinsics.fy * (static_cast<double>(dh) / static_cast<double>(sh));
    dst.intrinsics.cx = src.intrinsics.cx * (static_cast<double>(dw) / static_cast<double>(sw));
    dst.intrinsics.cy = src.intrinsics.cy * (static_cast<double>(dh) / static_cast<double>(sh));

    const bool has_rgb = (src.rgb_bytes.size() >= static_cast<size_t>(sw * sh * 3));
    const auto src_gray = ensureGrayBytes(src);
    if (has_rgb) dst.rgb_bytes.resize(static_cast<size_t>(dw * dh * 3));
    if (src_gray.size() >= static_cast<size_t>(sw * sh)) dst.gray_bytes.resize(static_cast<size_t>(dw * dh));

    for (int y = 0; y < dh; ++y) {
        const int sy = std::min(sh - 1, (y * sh) / dh);
        for (int x = 0; x < dw; ++x) {
            const int sx = std::min(sw - 1, (x * sw) / dw);
            const size_t sidx = static_cast<size_t>(sy * sw + sx);
            const size_t didx = static_cast<size_t>(y * dw + x);
            if (has_rgb) {
                dst.rgb_bytes[didx * 3 + 0] = src.rgb_bytes[sidx * 3 + 0];
                dst.rgb_bytes[didx * 3 + 1] = src.rgb_bytes[sidx * 3 + 1];
                dst.rgb_bytes[didx * 3 + 2] = src.rgb_bytes[sidx * 3 + 2];
            }
            if (!dst.gray_bytes.empty()) {
                dst.gray_bytes[didx] = src_gray[sidx];
            }
        }
    }
    return dst;
}

VisualKeyframeDescriptor VisualPlaceRecognizer::computeDescriptor(uint64_t keyframe_id,
                                                                  const core::RgbFrame& rgb) {
    VisualKeyframeDescriptor desc;
    desc.keyframe_id = keyframe_id;
    desc.timestamp_sec = rgb.timestamp_sec;

    const int w = rgb.intrinsics.width;
    const int h = rgb.intrinsics.height;
    if (w < 32 || h < 24) return desc;

    const auto gray = ensureGrayBytes(rgb);
    if (gray.size() < static_cast<size_t>(w * h)) return desc;

    // 1) Illumination-invariant 16x12 pooled intensity grid (zero-mean, unit L2 norm)
    double mean = 0.0;
    for (int gy = 0; gy < VisualKeyframeDescriptor::kGridH; ++gy) {
        const int y0 = (gy * h) / VisualKeyframeDescriptor::kGridH;
        const int y1 = std::max(y0 + 1, ((gy + 1) * h) / VisualKeyframeDescriptor::kGridH);
        for (int gx = 0; gx < VisualKeyframeDescriptor::kGridW; ++gx) {
            const int x0 = (gx * w) / VisualKeyframeDescriptor::kGridW;
            const int x1 = std::max(x0 + 1, ((gx + 1) * w) / VisualKeyframeDescriptor::kGridW);
            double sum = 0.0;
            int cnt = 0;
            for (int y = y0; y < y1; y += 2) {
                const size_t row = static_cast<size_t>(y * w);
                for (int x = x0; x < x1; x += 2) {
                    sum += static_cast<double>(gray[row + x]);
                    cnt++;
                }
            }
            const float v = (cnt > 0) ? static_cast<float>(sum / static_cast<double>(cnt)) : 0.0f;
            desc.norm_patch[static_cast<size_t>(gy * VisualKeyframeDescriptor::kGridW + gx)] = v;
            mean += v;
        }
    }
    mean /= static_cast<double>(VisualKeyframeDescriptor::kPatchDim);
    double patch_sq = 0.0;
    for (float& v : desc.norm_patch) {
        v -= static_cast<float>(mean);
        patch_sq += static_cast<double>(v) * static_cast<double>(v);
    }
    if (patch_sq < 1e-3) return desc;
    const float inv_patch_norm = static_cast<float>(1.0 / std::sqrt(patch_sq));
    for (float& v : desc.norm_patch) v *= inv_patch_norm;

    // 2) Architectural 4x3 x 8-bin gradient orientation histogram (unsigned 0..pi)
    desc.hog_hist.fill(0.0f);
    const int step = std::max(1, w / 160);
    for (int y = step; y < h - step; y += step) {
        const int cy = std::min(VisualKeyframeDescriptor::kHogCellsY - 1,
                                (y * VisualKeyframeDescriptor::kHogCellsY) / h);
        for (int x = step; x < w - step; x += step) {
            const float dx = static_cast<float>(gray[static_cast<size_t>(y * w + x + step)]) -
                             static_cast<float>(gray[static_cast<size_t>(y * w + x - step)]);
            const float dy = static_cast<float>(gray[static_cast<size_t>((y + step) * w + x)]) -
                             static_cast<float>(gray[static_cast<size_t>((y - step) * w + x)]);
            const float mag = std::hypot(dx, dy);
            if (mag < 6.0f) continue;
            float ang = std::atan2(dy, dx);
            if (ang < 0.0f) ang += 3.1415926535f;
            int bin = static_cast<int>(ang * (static_cast<float>(VisualKeyframeDescriptor::kHogBins) / 3.1415926535f));
            bin = std::clamp(bin, 0, VisualKeyframeDescriptor::kHogBins - 1);
            const int cx = std::min(VisualKeyframeDescriptor::kHogCellsX - 1,
                                    (x * VisualKeyframeDescriptor::kHogCellsX) / w);
            const size_t hidx = static_cast<size_t>((cy * VisualKeyframeDescriptor::kHogCellsX + cx) *
                                                    VisualKeyframeDescriptor::kHogBins + bin);
            desc.hog_hist[hidx] += mag;
        }
    }
    double hog_sq = 0.0;
    for (float v : desc.hog_hist) hog_sq += static_cast<double>(v) * static_cast<double>(v);
    if (hog_sq > 1e-4) {
        const float inv_hog_norm = static_cast<float>(1.0 / std::sqrt(hog_sq));
        for (float& v : desc.hog_hist) v *= inv_hog_norm;
    }

    desc.valid = true;
    return desc;
}

double VisualPlaceRecognizer::computeSimilarity(const VisualKeyframeDescriptor& a,
                                                const VisualKeyframeDescriptor& b) {
    if (!a.valid || !b.valid) return -1.0;

    // Yaw-tolerant patch correlation: evaluate horizontal shifts {-1, 0, +1} columns
    double best_patch = -1.0;
    constexpr int W = VisualKeyframeDescriptor::kGridW;
    constexpr int H = VisualKeyframeDescriptor::kGridH;
    for (int shift = -1; shift <= 1; ++shift) {
        double dot = 0.0;
        double na = 0.0;
        double nb = 0.0;
        for (int y = 0; y < H; ++y) {
            for (int x = 0; x < W; ++x) {
                const int xb = x + shift;
                if (xb < 0 || xb >= W) continue;
                const double va = a.norm_patch[static_cast<size_t>(y * W + x)];
                const double vb = b.norm_patch[static_cast<size_t>(y * W + xb)];
                dot += va * vb;
                na += va * va;
                nb += vb * vb;
            }
        }
        if (na > 1e-6 && nb > 1e-6) {
            const double c = dot / std::sqrt(na * nb);
            if (c > best_patch) best_patch = c;
        }
    }

    double hog_dot = 0.0;
    for (size_t i = 0; i < VisualKeyframeDescriptor::kHogDim; ++i) {
        hog_dot += static_cast<double>(a.hog_hist[i]) * static_cast<double>(b.hog_hist[i]);
    }
    return 0.55 * best_patch + 0.45 * hog_dot;
}

VisualLoopMatch VisualPlaceRecognizer::verifyVisualLoop(
    uint64_t target_kf_id,
    const core::RgbFrame& target_rgb,
    const std::vector<core::LidarPointXYZIRT>& target_local_points,
    uint64_t query_kf_id,
    const core::RgbFrame& query_rgb,
    const math::SE3d& T_target_query_prior,
    size_t min_inliers,
    double max_reproj_px) {
    VisualLoopMatch result;
    result.target_kf_id = target_kf_id;
    result.query_kf_id = query_kf_id;
    result.T_target_query = T_target_query_prior;

    const int wt = target_rgb.intrinsics.width;
    const int ht = target_rgb.intrinsics.height;
    const int wq = query_rgb.intrinsics.width;
    const int hq = query_rgb.intrinsics.height;
    if (wt < 32 || ht < 24 || wq < 32 || hq < 24 || target_local_points.size() < min_inliers) {
        return result;
    }

    const auto gray_t = ensureGrayBytes(target_rgb);
    const auto gray_q = ensureGrayBytes(query_rgb);
    if (gray_t.size() < static_cast<size_t>(wt * ht) || gray_q.size() < static_cast<size_t>(wq * hq)) {
        return result;
    }

    // 1) Project target 3D local points into target image, keeping the sharpest-gradient point per 10px cell
    const int cell = std::max(8, wt / 36);
    const int gw = (wt + cell - 1) / cell;
    const int gh = (ht + cell - 1) / cell;
    struct GridCandidate {
        bool occupied{false};
        float grad_score{0.0f};
        double u{0.0};
        double v{0.0};
        math::Vec3d p_target{0.0, 0.0, 0.0};
    };
    std::vector<GridCandidate> grid(static_cast<size_t>(gw * gh));

    for (const auto& pt : target_local_points) {
        if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) continue;
        const math::Vec3d p(pt.x, pt.y, pt.z);
        const double rng = p.norm();
        if (rng < 0.25 || rng > 10.0) continue;
        double ut = 0.0, vt = 0.0;
        if (!target_rgb.intrinsics.projectFluPoint(p, ut, vt, true)) continue;
        if (!target_rgb.intrinsics.isInsideValidMask(ut, vt, 8.0)) continue;
        const int ix = static_cast<int>(ut);
        const int iy = static_cast<int>(vt);
        if (ix < 4 || iy < 4 || ix >= wt - 4 || iy >= ht - 4) continue;

        const float dx = static_cast<float>(gray_t[static_cast<size_t>(iy * wt + ix + 1)]) -
                         static_cast<float>(gray_t[static_cast<size_t>(iy * wt + ix - 1)]);
        const float dy = static_cast<float>(gray_t[static_cast<size_t>((iy + 1) * wt + ix)]) -
                         static_cast<float>(gray_t[static_cast<size_t>((iy - 1) * wt + ix)]);
        const float gmag = std::hypot(dx, dy);
        if (gmag < 10.0f) continue;

        const int gx = std::clamp(ix / cell, 0, gw - 1);
        const int gy = std::clamp(iy / cell, 0, gh - 1);
        auto& slot = grid[static_cast<size_t>(gy * gw + gx)];
        if (!slot.occupied || gmag > slot.grad_score) {
            slot.occupied = true;
            slot.grad_score = gmag;
            slot.u = ut;
            slot.v = vt;
            slot.p_target = p;
        }
    }

    std::vector<GridCandidate> seeds;
    seeds.reserve(240);
    for (const auto& c : grid) {
        if (c.occupied) seeds.push_back(c);
    }
    if (seeds.size() < min_inliers) return result;
    if (seeds.size() > 220) {
        std::nth_element(seeds.begin(), seeds.begin() + 220, seeds.end(),
                         [](const GridCandidate& a, const GridCandidate& b) {
                             return a.grad_score > b.grad_score;
                         });
        seeds.resize(220);
    }

    // 2) 4-level forward-backward pyramidal LK from target -> query
    auto pyr_t = build4LevelPyramid(gray_t, wt, ht);
    auto pyr_q = build4LevelPyramid(gray_q, wq, hq);
    if (pyr_t.empty() || pyr_q.empty() || pyr_t.size() != pyr_q.size()) return result;

    const math::SE3d T_qt_prior = T_target_query_prior.inverse();
    const double sx_tq = static_cast<double>(wq) / static_cast<double>(wt);
    const double sy_tq = static_cast<double>(hq) / static_cast<double>(ht);

    std::vector<LoopPnpObs> obs;
    obs.reserve(seeds.size());
    for (const auto& s : seeds) {
        // Use prior projection if it lands inside query image, else same-pixel initialization
        double init_uq = s.u * sx_tq;
        double init_vq = s.v * sy_tq;
        double pu = 0.0, pv = 0.0;
        if (query_rgb.intrinsics.projectFluPoint(T_qt_prior.transform(s.p_target), pu, pv, true) &&
            query_rgb.intrinsics.isInsideValidMask(pu, pv, 6.0)) {
            init_uq = pu;
            init_vq = pv;
        }

        double uq = 0.0, vq = 0.0;
        if (!trackPointPyramidalLK(pyr_t, pyr_q, s.u, s.v, uq, vq, init_uq, init_vq)) {
            // Retry from unshifted image coordinates in case prior had large drift!
            if (std::hypot(init_uq - s.u * sx_tq, init_vq - s.v * sy_tq) < 6.0 ||
                !trackPointPyramidalLK(pyr_t, pyr_q, s.u, s.v, uq, vq, s.u * sx_tq, s.v * sy_tq)) {
                continue;
            }
        }
        if (!query_rgb.intrinsics.isInsideValidMask(uq, vq, 6.0)) continue;

        double ub = 0.0, vb = 0.0;
        if (!trackPointPyramidalLK(pyr_q, pyr_t, uq, vq, ub, vb, s.u, s.v) ||
            std::hypot(ub - s.u, vb - s.v) > 2.2) {
            continue;
        }
        obs.push_back({s.p_target, uq, vq});
    }
    if (obs.size() < min_inliers) return result;

    // 3) Solve 6-DOF Huber-IRLS Bearing-Ray PnP from both prior and identity initializations
    math::SE3d T_best = T_target_query_prior;
    size_t best_inl = 0;
    double best_err = 1e9;
    bool ok = solveLoopPnpSe3(obs, query_rgb.intrinsics, T_best, best_inl, best_err);

    math::SE3d T_id = math::SE3d::Identity();
    size_t id_inl = 0;
    double id_err = 1e9;
    if (solveLoopPnpSe3(obs, query_rgb.intrinsics, T_id, id_inl, id_err)) {
        if (!ok || id_inl > best_inl || (id_inl == best_inl && id_err < best_err)) {
            T_best = T_id;
            best_inl = id_inl;
            best_err = id_err;
            ok = true;
        }
    }

    if (!ok) return result;
    const double inl_ratio = static_cast<double>(best_inl) / static_cast<double>(obs.size());
    const double rel_dist = T_best.t.norm();
    const double rel_deg = T_best.so3.log().norm() * math::kRadToDeg;

    result.T_target_query = T_best;
    result.inlier_count = best_inl;
    result.inlier_ratio = inl_ratio;
    result.mean_reproj_px = best_err;
    result.verified = (best_inl >= min_inliers &&
                       inl_ratio >= 0.42 &&
                       best_err <= max_reproj_px &&
                       rel_dist <= 3.5 &&
                       rel_deg <= 50.0);
    return result;
}

void VisualPlaceRecognizer::clear() {
    database_.clear();
}

void VisualPlaceRecognizer::addKeyframe(const VisualKeyframeDescriptor& desc) {
    if (desc.valid) database_.push_back(desc);
}

std::vector<std::pair<uint64_t, double>> VisualPlaceRecognizer::queryTopCandidates(
    const VisualKeyframeDescriptor& query,
    size_t min_index_gap,
    size_t max_candidates,
    double min_similarity) const {
    std::vector<std::pair<uint64_t, double>> hits;
    if (!query.valid || database_.size() <= min_index_gap) return hits;

    const size_t limit = database_.size() - min_index_gap;
    for (size_t i = 0; i < limit; ++i) {
        const double sim = computeSimilarity(database_[i], query);
        if (sim >= min_similarity) {
            hits.emplace_back(database_[i].keyframe_id, sim);
        }
    }
    std::sort(hits.begin(), hits.end(),
              [](const auto& a, const auto& b) { return a.second > b.second; });
    if (hits.size() > max_candidates) hits.resize(max_candidates);
    return hits;
}

MonoPostScanRefineReport VisualPlaceRecognizer::refineMonocularSession(
    PoseGraphOptimizer& pose_graph,
    std::vector<SavedMonoKeyframeRef>& keyframes,
    const SubmapPointsLoaderFn& load_local_points,
    const SubmapPointsUpdaterFn& update_submap_points,
    const MonoPostScanRefineConfig& config) {
    const auto t0 = std::chrono::steady_clock::now();
    MonoPostScanRefineReport report;
    report.keyframes_processed = keyframes.size();
    if (keyframes.size() < 2) return report;

    // Build lookup from keyframe_id -> index in keyframes vector & cumulative traveled distance
    std::vector<double> cum_dist(keyframes.size(), 0.0);
    for (size_t i = 1; i < keyframes.size(); ++i) {
        cum_dist[i] = cum_dist[i - 1] + (keyframes[i].T_world_kf.t - keyframes[i - 1].T_world_kf.t).norm();
    }

    // 1) All-Pairs Visual Place Recognition + 6-DOF PnP Geometric Verification
    if (config.enable_visual_loop_closure && keyframes.size() > config.min_loop_kf_gap) {
        std::vector<VisualKeyframeDescriptor> descs(keyframes.size());
        for (size_t i = 0; i < keyframes.size(); ++i) {
            descs[i] = computeDescriptor(keyframes[i].keyframe_id, keyframes[i].rgb);
        }

        for (size_t q = config.min_loop_kf_gap; q < keyframes.size(); ++q) {
            if (!descs[q].valid) continue;
            // Find best 2 candidate earlier keyframes for query q
            std::vector<std::pair<size_t, double>> cands;
            for (size_t t = 0; t + config.min_loop_kf_gap <= q; ++t) {
                if (!descs[t].valid) continue;
                if ((cum_dist[q] - cum_dist[t]) < config.min_loop_traveled_dist_m) continue;
                const double sim = computeSimilarity(descs[t], descs[q]);
                if (sim >= config.min_descriptor_similarity) {
                    cands.emplace_back(t, sim);
                }
            }
            std::sort(cands.begin(), cands.end(),
                      [](const auto& a, const auto& b) { return a.second > b.second; });
            if (cands.size() > 2) cands.resize(2);

            for (const auto& [t_idx, sim] : cands) {
                report.loop_candidates_tested++;
                std::vector<core::LidarPointXYZIRT> target_pts;
                if (!load_local_points || !load_local_points(keyframes[t_idx].keyframe_id, target_pts)) {
                    continue;
                }
                const math::SE3d T_tq_prior =
                    keyframes[t_idx].T_world_kf.inverse() * keyframes[q].T_world_kf;
                auto match = verifyVisualLoop(
                    keyframes[t_idx].keyframe_id, keyframes[t_idx].rgb, target_pts,
                    keyframes[q].keyframe_id, keyframes[q].rgb,
                    T_tq_prior, config.min_pnp_inliers, config.max_pnp_reproj_px);
                match.descriptor_similarity = sim;

                if (match.verified) {
                    const double err_scale = std::clamp(1.0 / std::max(0.5, match.mean_reproj_px), 0.25, 2.0);
                    const std::array<double, 6> info = {
                        300.0 * err_scale, 300.0 * err_scale, 300.0 * err_scale,
                        900.0 * err_scale, 900.0 * err_scale, 900.0 * err_scale
                    };
                    if (pose_graph.addVerifiedLoopFactor(
                            keyframes[t_idx].keyframe_id,
                            keyframes[q].keyframe_id,
                            match.T_target_query,
                            info,
                            true)) {
                        report.visual_loops_verified++;
                        break;  // One strong verified loop per query keyframe is plenty
                    }
                }
            }
        }

        if (report.visual_loops_verified > 0) {
            auto opt = pose_graph.optimizeGlobalPoseGraph(config.pgo_iterations);
            report.max_pose_correction_m = opt.max_pose_correction_m;

            // Sync globally refined poses back into our SavedMonoKeyframeRef array
            std::unordered_map<uint64_t, math::SE3d> refined_poses;
            for (const auto& sm : pose_graph.getSubmaps()) {
                refined_poses[sm.keyframe_id] = sm.T_world_keyframe;
            }
            for (auto& kf : keyframes) {
                auto it = refined_poses.find(kf.keyframe_id);
                if (it != refined_poses.end()) {
                    kf.T_world_kf = it->second;
                }
            }
        }
    }

    // 2) On-Device High-Res Dense Multi-View Stereo Rebuild using Globally Refined Poses
    if (config.enable_dense_mvs_rebuild && keyframes.size() >= 2 && update_submap_points) {
        slam::DenseMonoMvsConfig mvs_cfg;
        mvs_cfg.target_width = config.mvs_target_width;
        mvs_cfg.num_depth_planes = config.mvs_num_depth_planes;
        mvs_cfg.min_depth_m = config.mvs_min_depth_m;
        mvs_cfg.max_depth_m = config.mvs_max_depth_m;
        mvs_cfg.max_source_views = config.mvs_max_source_views;
        mvs_cfg.max_output_points = config.mvs_max_output_points_per_kf;

        for (size_t i = 0; i < keyframes.size(); ++i) {
            std::vector<slam::MvsKeyframeView> neighbors;
            neighbors.reserve(8);
            const size_t lo = (i > 4) ? (i - 4) : 0;
            const size_t hi = std::min(keyframes.size(), i + 5);
            for (size_t j = lo; j < hi; ++j) {
                if (j == i) continue;
                neighbors.push_back({&keyframes[j].rgb, keyframes[j].T_world_kf});
            }
            if (neighbors.empty()) continue;

            slam::MvsKeyframeView ref_view{&keyframes[i].rgb, keyframes[i].T_world_kf};
            std::vector<core::LidarPointXYZIRT> mvs_body;
            if (slam::AvDenseMonoMvs::reconstructDenseFrame(ref_view, neighbors, mvs_body, mvs_cfg) &&
                !mvs_body.empty()) {
                update_submap_points(keyframes[i].keyframe_id, keyframes[i].T_world_kf, mvs_body);
                report.mvs_keyframes_rebuilt++;
                report.mvs_total_points_generated += mvs_body.size();
            }
        }
    }

    const auto t1 = std::chrono::steady_clock::now();
    report.elapsed_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
    return report;
}

}  // namespace backend
}  // namespace avscan
