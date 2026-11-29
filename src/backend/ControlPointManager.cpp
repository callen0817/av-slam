#include "avscan/backend/ControlPointManager.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <unordered_map>

namespace avscan {
namespace backend {

namespace {

// Compact 3x3 symmetric Jacobi eigendecomposition for SVD / PCA (zero external deps)
void jacobiSymmetric3x3(const double A_in[3][3], double evals[3], double evecs[3][3]) {
    double A[3][3];
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            A[i][j] = A_in[i][j];
            evecs[i][j] = (i == j) ? 1.0 : 0.0;
        }
    }
    for (int iter = 0; iter < 30; ++iter) {
        int p = 0, q = 1;
        double max_off = std::abs(A[0][1]);
        if (std::abs(A[0][2]) > max_off) { p = 0; q = 2; max_off = std::abs(A[0][2]); }
        if (std::abs(A[1][2]) > max_off) { p = 1; q = 2; max_off = std::abs(A[1][2]); }
        if (max_off < 1e-12) break;

        double app = A[p][p], aqq = A[q][q], apq = A[p][q];
        double tau = (aqq - app) / (2.0 * apq);
        double t = (tau >= 0.0) ? (1.0 / (tau + std::sqrt(1.0 + tau * tau)))
                                : (-1.0 / (-tau + std::sqrt(1.0 + tau * tau)));
        double c = 1.0 / std::sqrt(1.0 + t * t);
        double s = t * c;

        A[p][p] = app - t * apq;
        A[q][q] = aqq + t * apq;
        A[p][q] = A[q][p] = 0.0;
        for (int r = 0; r < 3; ++r) {
            if (r != p && r != q) {
                double arp = A[r][p], arq = A[r][q];
                A[r][p] = A[p][r] = c * arp - s * arq;
                A[r][q] = A[q][r] = s * arp + c * arq;
            }
            double vrp = evecs[r][p], vrq = evecs[r][q];
            evecs[r][p] = c * vrp - s * vrq;
            evecs[r][q] = s * vrp + c * vrq;
        }
    }
    evals[0] = A[0][0];
    evals[1] = A[1][1];
    evals[2] = A[2][2];
}

// Compute exact nearest proper rotation SO3 (det=+1) to 3x3 matrix H using Horn's quaternion method
math::SO3d nearestRotationSO3(const double H[3][3]) {
    // Build 4x4 Davenport/Horn symmetric matrix K from cross-covariance H
    const double Sxx = H[0][0], Sxy = H[0][1], Sxz = H[0][2];
    const double Syx = H[1][0], Syy = H[1][1], Syz = H[1][2];
    const double Szx = H[2][0], Szy = H[2][1], Szz = H[2][2];

    double K[4][4] = {
        { Sxx + Syy + Szz,  Syz - Szy,        Szx - Sxz,        Sxy - Syx       },
        { Syz - Szy,        Sxx - Syy - Szz,  Sxy + Syx,        Szx + Sxz       },
        { Szx - Sxz,        Sxy + Syx,       -Sxx + Syy - Szz,  Syz + Szy       },
        { Sxy - Syx,        Szx + Sxz,        Syz + Szy,       -Sxx - Syy + Szz }
    };

    // 4x4 Jacobi eigendecomposition to find principal eigenvector (largest eigenvalue = optimal unit quaternion)
    double V[4][4];
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j)
            V[i][j] = (i == j) ? 1.0 : 0.0;

    for (int iter = 0; iter < 50; ++iter) {
        int p = 0, q = 1;
        double max_off = 0.0;
        for (int i = 0; i < 4; ++i) {
            for (int j = i + 1; j < 4; ++j) {
                if (std::abs(K[i][j]) > max_off) {
                    max_off = std::abs(K[i][j]);
                    p = i; q = j;
                }
            }
        }
        if (max_off < 1e-13) break;
        double tau = (K[q][q] - K[p][p]) / (2.0 * K[p][q]);
        double t = (tau >= 0.0) ? (1.0 / (tau + std::sqrt(1.0 + tau * tau)))
                                : (-1.0 / (-tau + std::sqrt(1.0 + tau * tau)));
        double c = 1.0 / std::sqrt(1.0 + t * t);
        double s = t * c;
        double kpp = K[p][p], kqq = K[q][q], kpq = K[p][q];
        K[p][p] = kpp - t * kpq;
        K[q][q] = kqq + t * kpq;
        K[p][q] = K[q][p] = 0.0;
        for (int r = 0; r < 4; ++r) {
            if (r != p && r != q) {
                double krp = K[r][p], krq = K[r][q];
                K[r][p] = K[p][r] = c * krp - s * krq;
                K[r][q] = K[q][r] = s * krp + c * krq;
            }
            double vrp = V[r][p], vrq = V[r][q];
            V[r][p] = c * vrp - s * vrq;
            V[r][q] = s * vrp + c * vrq;
        }
    }

    int best_col = 0;
    for (int j = 1; j < 4; ++j) {
        if (K[j][j] > K[best_col][best_col]) best_col = j;
    }
    math::Quatd q(V[1][best_col], V[2][best_col], V[3][best_col], V[0][best_col]);
    q.normalize();
    return math::SO3d(q);
}

}  // namespace

std::vector<SurveyControlPoint> ControlPointManager::autoDetectSurveyTargets(
    const std::vector<core::LidarPointXYZIRT>& cloud,
    size_t max_candidates) {
    std::vector<SurveyControlPoint> out;
    if (cloud.size() < 50) return out;

    // Collect high-reflectivity retro-target points (intensity >= 210)
    // and high-contrast B&W target points
    struct CandidateSeed {
        math::Vec3d pos;
        double weight;
    };
    std::vector<CandidateSeed> retro_seeds;
    const size_t stride = std::max<size_t>(1, cloud.size() / 150000);
    for (size_t i = 0; i < cloud.size(); i += stride) {
        const auto& p = cloud[i];
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
        if (p.intensity >= 210.0f) {
            retro_seeds.push_back({math::Vec3d(p.x, p.y, p.z), static_cast<double>(p.intensity)});
        }
    }

    // Simple radius clustering (0.18 m cluster radius, min 6 points, planar disc check)
    std::vector<bool> visited(retro_seeds.size(), false);
    int next_id = 1;
    for (size_t i = 0; i < retro_seeds.size() && out.size() < max_candidates; ++i) {
        if (visited[i]) continue;
        std::vector<size_t> cluster;
        cluster.push_back(i);
        visited[i] = true;
        for (size_t j = i + 1; j < retro_seeds.size(); ++j) {
            if (visited[j]) continue;
            if ((retro_seeds[j].pos - retro_seeds[i].pos).norm() <= 0.18) {
                visited[j] = true;
                cluster.push_back(j);
            }
        }
        if (cluster.size() < 6 || cluster.size() > 600) continue;

        math::Vec3d mean{0, 0, 0};
        double wsum = 0.0;
        for (size_t idx : cluster) {
            mean = mean + retro_seeds[idx].pos * retro_seeds[idx].weight;
            wsum += retro_seeds[idx].weight;
        }
        mean = mean * (1.0 / std::max(1e-6, wsum));

        // Check planarity via 3x3 covariance PCA
        double cov[3][3]{};
        for (size_t idx : cluster) {
            math::Vec3d d = retro_seeds[idx].pos - mean;
            cov[0][0] += d.x * d.x; cov[0][1] += d.x * d.y; cov[0][2] += d.x * d.z;
            cov[1][1] += d.y * d.y; cov[1][2] += d.y * d.z; cov[2][2] += d.z * d.z;
        }
        cov[1][0] = cov[0][1]; cov[2][0] = cov[0][2]; cov[2][1] = cov[1][2];
        double evals[3]{}, evecs[3][3]{};
        jacobiSymmetric3x3(cov, evals, evecs);
        std::sort(evals, evals + 3);
        if (evals[2] < 1e-5) continue;
        double planarity_ratio = evals[0] / evals[2];
        if (planarity_ratio > 0.12) continue;

        // Avoid duplicates within 0.35 m of already detected targets
        bool dup = false;
        for (const auto& existing : out) {
            if ((existing.measured_scan_pos_m - mean).norm() < 0.35) {
                dup = true;
                break;
            }
        }
        if (dup) continue;

        SurveyControlPoint cp;
        char id_buf[32]{};
        std::snprintf(id_buf, sizeof(id_buf), "CP-%02d", next_id++);
        cp.unique_id = id_buf;
        cp.measured_scan_pos_m = mean;
        cp.verified_by_user = false;
        cp.detection_confidence = std::clamp(1.0 - planarity_ratio * 4.0, 0.5, 0.99);
        cp.source = "AUTO_TARGET";
        out.push_back(cp);
    }
    return out;
}

bool ControlPointManager::pickAndRefineTargetCenter(
    const std::vector<core::LidarPointXYZIRT>& cloud,
    const math::Vec3d& ray_origin,
    const math::Vec3d& ray_dir_unit,
    math::Vec3d& out_center_m,
    double max_ray_dist_m) {
    if (cloud.empty()) return false;

    double best_score = 1e9;
    math::Vec3d best_pt{0, 0, 0};
    bool found = false;

    const size_t stride = std::max<size_t>(1, cloud.size() / 200000);
    for (size_t i = 0; i < cloud.size(); i += stride) {
        const auto& p = cloud[i];
        math::Vec3d v(p.x - ray_origin.x, p.y - ray_origin.y, p.z - ray_origin.z);
        double along = v.dot(ray_dir_unit);
        if (along < 0.05) continue;
        math::Vec3d closest = ray_origin + ray_dir_unit * along;
        double perp = (math::Vec3d(p.x, p.y, p.z) - closest).norm();
        if (perp <= max_ray_dist_m) {
            // Prefer closer perpendicular distance with mild preference for nearer surface
            double score = perp + 0.015 * along;
            if (score < best_score) {
                best_score = score;
                best_pt = math::Vec3d(p.x, p.y, p.z);
                found = true;
            }
        }
    }
    if (!found) return false;

    // Refine center using local 8 cm planar neighborhood (intensity-weighted if retro-target)
    math::Vec3d sum{0, 0, 0};
    double wsum = 0.0;
    for (size_t i = 0; i < cloud.size(); i += stride) {
        const auto& p = cloud[i];
        math::Vec3d q(p.x, p.y, p.z);
        double d = (q - best_pt).norm();
        if (d <= 0.08) {
            double w = (p.intensity > 200.0f) ? 3.0 : 1.0;
            sum = sum + q * w;
            wsum += w;
        }
    }
    out_center_m = (wsum > 0.0) ? (sum * (1.0 / wsum)) : best_pt;
    return true;
}

ControlPointAlignmentResult ControlPointManager::solveRigidUmeyama(
    const std::vector<math::Vec3d>& src_pts,
    const std::vector<math::Vec3d>& dst_pts) {
    ControlPointAlignmentResult res;
    if (src_pts.size() != dst_pts.size() || src_pts.size() < 3) {
        res.message = "Need at least 3 matched control points for 6-DOF rigid alignment.";
        return res;
    }

    const size_t n = src_pts.size();
    math::Vec3d mu_s{0, 0, 0}, mu_d{0, 0, 0};
    for (size_t i = 0; i < n; ++i) {
        mu_s = mu_s + src_pts[i];
        mu_d = mu_d + dst_pts[i];
    }
    mu_s = mu_s * (1.0 / static_cast<double>(n));
    mu_d = mu_d * (1.0 / static_cast<double>(n));

    double H[3][3]{};
    for (size_t i = 0; i < n; ++i) {
        math::Vec3d ps = src_pts[i] - mu_s;
        math::Vec3d pd = dst_pts[i] - mu_d;
        H[0][0] += ps.x * pd.x; H[0][1] += ps.x * pd.y; H[0][2] += ps.x * pd.z;
        H[1][0] += ps.y * pd.x; H[1][1] += ps.y * pd.y; H[1][2] += ps.y * pd.z;
        H[2][0] += ps.z * pd.x; H[2][1] += ps.z * pd.y; H[2][2] += ps.z * pd.z;
    }

    math::SO3d so3 = nearestRotationSO3(H);
    math::Vec3d t = mu_d - (so3 * mu_s);

    res.T_target_source = math::SE3d(so3, t);
    res.matched_points = n;

    double sq_sum = 0.0;
    double max_err = 0.0;
    for (size_t i = 0; i < n; ++i) {
        math::Vec3d pred = res.T_target_source.transform(src_pts[i]);
        double err = (pred - dst_pts[i]).norm();
        sq_sum += err * err;
        max_err = std::max(max_err, err);
    }
    res.rmse_3d_m = std::sqrt(sq_sum / static_cast<double>(n));
    res.max_error_m = max_err;
    res.success = true;

    char msg[160]{};
    std::snprintf(msg, sizeof(msg), "Aligned %zu control points | 3D RMSE = %.1f mm (max %.1f mm)",
                  n, res.rmse_3d_m * 1000.0, res.max_error_m * 1000.0);
    res.message = msg;
    return res;
}

ControlPointAlignmentResult ControlPointManager::solveCivilAlignment(
    std::vector<SurveyControlPoint>& io_points) {
    std::vector<math::Vec3d> src, dst;
    std::vector<size_t> idxs;
    for (size_t i = 0; i < io_points.size(); ++i) {
        if (io_points[i].has_civil_coords && io_points[i].verified_by_user) {
            src.push_back(io_points[i].measured_scan_pos_m);
            dst.push_back(io_points[i].civil_target_pos_m);
            idxs.push_back(i);
        }
    }
    auto res = solveRigidUmeyama(src, dst);
    if (res.success) {
        for (size_t k = 0; k < idxs.size(); ++k) {
            auto& cp = io_points[idxs[k]];
            math::Vec3d pred = res.T_target_source.transform(cp.measured_scan_pos_m);
            cp.residual_error_m = (pred - cp.civil_target_pos_m).norm();
        }
    }
    return res;
}

ControlPointAlignmentResult ControlPointManager::solveMultiScanTiePointAlignment(
    const std::vector<SurveyControlPoint>& reference_scan_points,
    const std::vector<SurveyControlPoint>& moving_scan_points) {
    std::unordered_map<std::string, math::Vec3d> ref_map;
    for (const auto& p : reference_scan_points) {
        if (!p.unique_id.empty()) {
            ref_map[p.unique_id] = p.measured_scan_pos_m;
        }
    }
    std::vector<math::Vec3d> src, dst;
    for (const auto& m : moving_scan_points) {
        auto it = ref_map.find(m.unique_id);
        if (it != ref_map.end()) {
            src.push_back(m.measured_scan_pos_m);
            dst.push_back(it->second);
        }
    }
    return solveRigidUmeyama(src, dst);
}

bool ControlPointManager::saveControlPointsCsv(const std::string& csv_path,
                                               const std::vector<SurveyControlPoint>& points) {
    std::ofstream out(csv_path, std::ios::trunc);
    if (!out.is_open()) return false;
    out << "unique_id,scan_x,scan_y,scan_z,has_civil,civil_e,civil_n,civil_z,verified,residual_m,source\n";
    for (const auto& p : points) {
        out << p.unique_id << ","
            << p.measured_scan_pos_m.x << "," << p.measured_scan_pos_m.y << "," << p.measured_scan_pos_m.z << ","
            << (p.has_civil_coords ? 1 : 0) << ","
            << p.civil_target_pos_m.x << "," << p.civil_target_pos_m.y << "," << p.civil_target_pos_m.z << ","
            << (p.verified_by_user ? 1 : 0) << ","
            << p.residual_error_m << "," << p.source << "\n";
    }
    return out.good();
}

bool ControlPointManager::loadControlPointsCsv(const std::string& csv_path,
                                               std::vector<SurveyControlPoint>& out_points) {
    std::ifstream in(csv_path);
    if (!in.is_open()) return false;
    out_points.clear();
    std::string line;
    bool first = true;
    while (std::getline(in, line)) {
        if (line.empty()) continue;
        if (first && line.find("unique_id") != std::string::npos) { first = false; continue; }
        first = false;
        std::stringstream ss(line);
        std::string tok;
        std::vector<std::string> cols;
        while (std::getline(ss, tok, ',')) cols.push_back(tok);
        if (cols.size() < 4) continue;
        try {
            SurveyControlPoint cp;
            cp.unique_id = cols[0];
            cp.measured_scan_pos_m = {std::stod(cols[1]), std::stod(cols[2]), std::stod(cols[3])};
            if (cols.size() >= 8) {
                cp.has_civil_coords = (std::stoi(cols[4]) != 0);
                cp.civil_target_pos_m = {std::stod(cols[5]), std::stod(cols[6]), std::stod(cols[7])};
            }
            if (cols.size() >= 9) cp.verified_by_user = (std::stoi(cols[8]) != 0);
            if (cols.size() >= 10) cp.residual_error_m = std::stod(cols[9]);
            if (cols.size() >= 11) cp.source = cols[10];
            out_points.push_back(cp);
        } catch (...) {}
    }
    return true;
}

size_t ControlPointManager::importCivilCoordinatesCsv(const std::string& csv_path,
                                                      std::vector<SurveyControlPoint>& io_points) {
    std::ifstream in(csv_path);
    if (!in.is_open()) return 0;
    size_t matched = 0;
    std::string line;
    while (std::getline(in, line)) {
        if (line.empty() || line[0] == '#') continue;
        std::stringstream ss(line);
        std::string id, sx, sy, sz;
        if (!std::getline(ss, id, ',') || !std::getline(ss, sx, ',') ||
            !std::getline(ss, sy, ',') || !std::getline(ss, sz, ',')) continue;
        try {
            math::Vec3d civ(std::stod(sx), std::stod(sy), std::stod(sz));
            for (auto& cp : io_points) {
                if (cp.unique_id == id) {
                    cp.civil_target_pos_m = civ;
                    cp.has_civil_coords = true;
                    cp.verified_by_user = true;
                    matched++;
                }
            }
        } catch (...) {}
    }
    return matched;
}

}  // namespace backend
}  // namespace avscan
