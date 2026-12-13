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

    if (center_mean < 35.0 || dark_corners < 3) {
        return res;
    }

    // Cast 36 radial rays outward from center to find the sharp circular lens-barrel dropoff
    const double max_ray_r = 0.52 * std::hypot(static_cast<double>(width), static_cast<double>(height));
    const double drop_thresh = std::max(corner_mean + 0.35 * (center_mean - corner_mean), 28.0);
    std::vector<double> hit_radii;
    std::vector<double> hit_x, hit_y;
    hit_radii.reserve(36);

    for (int k = 0; k < 36; ++k) {
        const double ang = static_cast<double>(k) * (2.0 * math::kPi / 36.0);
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

    // Conservative usable radius (inset 6% so blurred barrel ring is strictly excluded from tracking!)
    const double safe_r = med_r * 0.94;
    // Equidistant fisheye initial focal estimate: r = f * theta -> at circle edge theta ~ 1.48..1.55 rad
    const double est_f = med_r / 1.50;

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
