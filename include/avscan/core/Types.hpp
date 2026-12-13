#pragma once

#include "avscan/math/SophusLie.hpp"
#include <cstdint>
#include <string>
#include <vector>

namespace avscan {
namespace core {

struct LidarPointXYZIRT {
    double x{0.0};
    double y{0.0};
    double z{0.0};
    float intensity{0.0f};      // Calibrated reflectivity [0, 255]
    uint16_t ring{0};           // Laser channel index [0, 95] for 96-beam Airy
    double timestamp_sec{0.0};  // Exact per-point acquisition time (seconds)
    float range_m{0.0f};        // Raw spherical range (meters)
    float azimuth_deg{0.0f};    // Horizontal firing azimuth (degrees)
    float elevation_deg{0.0f};  // Vertical firing elevation (degrees)
    uint8_t status_flags{0};    // Upper 2-bit status/confidence flags from MSOP channel
    uint8_t r{200}, g{200}, b{200};
    bool colorized{false};
};

struct LidarFrame {
    uint64_t frame_id{0};
    double timestamp_start_sec{0.0};
    double timestamp_end_sec{0.0};
    std::vector<LidarPointXYZIRT> points;
};

struct ImuMeasurement {
    double timestamp_sec{0.0};
    math::Vec3d accel_mps2{0.0, 0.0, 0.0};  // Linear acceleration (m/s^2)
    math::Vec3d gyro_rads{0.0, 0.0, 0.0};   // Angular velocity (rad/s)
    float temperature_c{25.0f};
    uint32_t sequence_id{0};
    uint8_t status_flags{0};
};

enum class LensModel : uint8_t {
    PINHOLE_RADTAN = 0,       // Standard rectilinear / wide-angle (Brown-Conrady [k1,k2,p1,p2,k3])
    FISHEYE_EQUIDISTANT = 1   // General fisheye / ultra-wide (Kannala-Brandt [k1,k2,k3,k4,0])
};

struct CameraIntrinsics {
    int width{1920};
    int height{1440};
    double fx{1420.0};
    double fy{1420.0};
    double cx{960.0};
    double cy{720.0};
    // PINHOLE_RADTAN: [k1, k2, p1, p2, k3] | FISHEYE_EQUIDISTANT: [k1, k2, k3, k4, 0]
    std::array<double, 5> dist_coeffs{0.0, 0.0, 0.0, 0.0, 0.0};
    LensModel lens_model{LensModel::PINHOLE_RADTAN};
    double valid_circle_cx{0.0};         // 0 = use cx
    double valid_circle_cy{0.0};         // 0 = use cy
    double valid_circle_radius_px{0.0};  // > 0 = active circular lens-barrel mask radius

    bool isInsideValidMask(double u, double v, double margin_px = 4.0) const {
        if (!std::isfinite(u) || !std::isfinite(v)) return false;
        if (u < margin_px || u >= (width - margin_px) || v < margin_px || v >= (height - margin_px)) {
            return false;
        }
        if (valid_circle_radius_px > 10.0) {
            const double mcx = (valid_circle_cx > 1.0) ? valid_circle_cx : cx;
            const double mcy = (valid_circle_cy > 1.0) ? valid_circle_cy : cy;
            const double r_lim = std::max(8.0, valid_circle_radius_px - margin_px);
            const double du = u - mcx;
            const double dv = v - mcy;
            if (du * du + dv * dv > r_lim * r_lim) return false;
        }
        return true;
    }

    // Project 3D point in optical camera frame (+X right, +Y down, +Z forward) to pixel (u, v)
    math::Vec2d project(const math::Vec3d& p_cam, bool apply_distortion = true) const {
        if (lens_model == LensModel::FISHEYE_EQUIDISTANT) {
            const double r_xy = std::hypot(p_cam.x, p_cam.y);
            const double theta = std::atan2(r_xy, p_cam.z);
            if (theta > 1.72) return {-1.0, -1.0};
            double theta_d = theta;
            if (apply_distortion) {
                const double t2 = theta * theta;
                const double t4 = t2 * t2;
                const double t6 = t4 * t2;
                const double t8 = t4 * t4;
                theta_d = theta * (1.0 + dist_coeffs[0] * t2 + dist_coeffs[1] * t4 +
                                   dist_coeffs[2] * t6 + dist_coeffs[3] * t8);
            }
            const double scale = (r_xy > 1e-9) ? (theta_d / r_xy) : 1.0;
            return {fx * (p_cam.x * scale) + cx, fy * (p_cam.y * scale) + cy};
        }
        if (p_cam.z <= 1e-4) return {-1.0, -1.0};
        double xn = p_cam.x / p_cam.z;
        double yn = p_cam.y / p_cam.z;
        if (apply_distortion) {
            const double r2 = xn * xn + yn * yn;
            const double r4 = r2 * r2;
            const double r6 = r4 * r2;
            const double radial = 1.0 + dist_coeffs[0] * r2 + dist_coeffs[1] * r4 + dist_coeffs[4] * r6;
            const double dx = 2.0 * dist_coeffs[2] * xn * yn + dist_coeffs[3] * (r2 + 2.0 * xn * xn);
            const double dy = dist_coeffs[2] * (r2 + 2.0 * yn * yn) + 2.0 * dist_coeffs[3] * xn * yn;
            xn = xn * radial + dx;
            yn = yn * radial + dy;
        }
        return {fx * xn + cx, fy * yn + cy};
    }

    // Unproject pixel (u, v) into an undistorted unit bearing ray in optical camera frame (+X right, +Y down, +Z fwd)
    math::Vec3d unproject(double u, double v) const {
        const double safe_fx = std::max(1.0, fx);
        const double safe_fy = std::max(1.0, fy);
        const double xd = (u - cx) / safe_fx;
        const double yd = (v - cy) / safe_fy;

        if (lens_model == LensModel::FISHEYE_EQUIDISTANT) {
            const double theta_d = std::hypot(xd, yd);
            if (theta_d < 1e-9) return math::Vec3d(0.0, 0.0, 1.0);
            double theta = std::min(theta_d, 1.68);
            const double k1 = dist_coeffs[0], k2 = dist_coeffs[1], k3 = dist_coeffs[2], k4 = dist_coeffs[3];
            for (int iter = 0; iter < 8; ++iter) {
                const double t2 = theta * theta;
                const double t4 = t2 * t2;
                const double t6 = t4 * t2;
                const double t8 = t4 * t4;
                const double f_val = theta * (1.0 + k1 * t2 + k2 * t4 + k3 * t6 + k4 * t8) - theta_d;
                const double df = 1.0 + 3.0 * k1 * t2 + 5.0 * k2 * t4 + 7.0 * k3 * t6 + 9.0 * k4 * t8;
                if (std::abs(df) < 1e-6) break;
                const double step = f_val / df;
                theta = std::clamp(theta - step, 0.0, 1.68);
                if (std::abs(step) < 1e-8) break;
            }
            const double s = std::sin(theta) / theta_d;
            return math::Vec3d(xd * s, yd * s, std::cos(theta)).normalized();
        }

        double x = xd;
        double y = yd;
        const bool has_dist = (std::abs(dist_coeffs[0]) > 1e-9 || std::abs(dist_coeffs[1]) > 1e-9 ||
                               std::abs(dist_coeffs[2]) > 1e-9 || std::abs(dist_coeffs[3]) > 1e-9 ||
                               std::abs(dist_coeffs[4]) > 1e-9);
        if (has_dist) {
            for (int iter = 0; iter < 24; ++iter) {
                const double r2 = x * x + y * y;
                const double r4 = r2 * r2;
                const double r6 = r4 * r2;
                const double radial = 1.0 + dist_coeffs[0] * r2 + dist_coeffs[1] * r4 + dist_coeffs[4] * r6;
                const double dx = 2.0 * dist_coeffs[2] * x * y + dist_coeffs[3] * (r2 + 2.0 * x * x);
                const double dy = dist_coeffs[2] * (r2 + 2.0 * y * y) + 2.0 * dist_coeffs[3] * x * y;
                if (std::abs(radial) < 1e-4) break;
                const double nx = (xd - dx) / radial;
                const double ny = (yd - dy) / radial;
                const double err = std::hypot(nx - x, ny - y);
                x = nx;
                y = ny;
                if (err < 1e-8) break;
            }
        }
        return math::Vec3d(x, y, 1.0).normalized();
    }

    // Convenience: unproject pixel directly to AV-SLAM FLU body ray (+X fwd, +Y left, +Z up)
    math::Vec3d unprojectToFluRay(double u, double v) const {
        const math::Vec3d rc = unproject(u, v);
        return math::Vec3d(rc.z, -rc.x, -rc.y).normalized();
    }

    // Convenience: project FLU point (+X fwd, +Y left, +Z up) to pixel (u, v)
    bool projectFluPoint(const math::Vec3d& p_flu, double& out_u, double& out_v, bool apply_distortion = true) const {
        if (lens_model == LensModel::PINHOLE_RADTAN && p_flu.x <= 0.08) return false;
        const math::Vec3d p_cam(-p_flu.y, -p_flu.z, p_flu.x);
        const math::Vec2d uv = project(p_cam, apply_distortion);
        if (uv.x < 0.0 || uv.y < 0.0 || !std::isfinite(uv.x) || !std::isfinite(uv.y)) return false;
        out_u = uv.x;
        out_v = uv.y;
        return true;
    }

    bool isInFieldOfView(const math::Vec3d& p_cam, double margin_px = 4.0) const {
        if (lens_model == LensModel::PINHOLE_RADTAN && p_cam.z <= 0.1) return false;
        const math::Vec2d uv = project(p_cam, true);
        return isInsideValidMask(uv.x, uv.y, margin_px);
    }
};

struct RgbFrame {
    uint64_t frame_id{0};
    double timestamp_sec{0.0};
    double exposure_duration_sec{0.008};
    float iso{100.0f};
    CameraIntrinsics intrinsics{};
    std::vector<uint8_t> rgb_bytes;   // Row-major RGB24 (width * height * 3)
    std::vector<uint8_t> gray_bytes;  // Row-major Grayscale8 (width * height)
};

struct AiryFactoryCalibration {
    bool valid{false};
    // Default to official RoboSense Airy nominal T_imu_lidar (NEVER Identity!) so even before the first
    // DIFOP packet arrives, both LIO and RGB calibration use Airy's true 180-deg IMU-to-LiDAR orientation.
    math::SE3d T_imu_lidar{
        math::SE3d(math::Quatd(0.711454, -0.702718, 0.001879, 0.004094).normalized(),
                   math::Vec3d(0.00425, 0.00418, -0.00446)).inverse()
    };  // P_imu = R * P_lidar + t
    std::array<double, 96> vertical_angles_deg{};
    std::array<double, 96> horizontal_angles_deg{};
    std::string mainboard_firmware{};
    std::string baseboard_firmware{};
    std::string motor_firmware{};
    std::string sensor_ip{"192.168.1.200"};
    std::string dest_ip{"192.168.1.102"};
    std::string mac_address{"00:00:00:00:00:00"};
    uint16_t msop_port{6699};
    uint16_t difop_port{7788};
    uint16_t imu_port{6688};
    uint8_t return_mode{1};
};

struct ExtrinsicCalibrationProfile {
    std::string profile_id{"default_iphone_airy"};
    std::string device_model{"iPhone_USB_C"};
    std::string mount_id{"rigid_mount_v1"};
    math::SE3d T_cam_lidar{math::SE3d::Identity()};  // Transforms LiDAR points into Camera frame
    double camera_time_offset_sec{0.0};              // t_lidar = t_camera + camera_time_offset_sec
    double confidence_score{0.0};                    // [0.0, 1.0], requires >= 0.65 for visual fusion
    double nid_metric{1.0};
    double hand_eye_rot_residual_deg{0.0};
    bool verified{false};
};

enum class TrackingStatus : uint8_t {
    UNINITIALIZED = 0,
    INITIALIZING_IMU = 1,
    TRACKING_LIO = 2,
    TRACKING_LIVO = 3,
    DEGENERATE_GEOMETRY = 4,
    LOST_RELOCALIZING = 5
};

enum class OperatingMode : uint8_t {
    TRACKING_REALTIME = 0,
    MAPPING_DENSE = 1,
    FINAL_REFINEMENT = 2
};

struct SlamState {
    double timestamp_sec{0.0};
    math::SE3d T_world_body{math::SE3d::Identity()};
    math::Vec3d velocity_mps{0.0, 0.0, 0.0};
    math::Vec3d bias_gyro_rads{0.0, 0.0, 0.0};
    math::Vec3d bias_accel_mps2{0.0, 0.0, 0.0};
    math::Vec3d gravity_mps2{0.0, 0.0, -9.81};
    TrackingStatus status{TrackingStatus::UNINITIALIZED};
    double position_uncertainty_m{0.0};
    double orientation_uncertainty_deg{0.0};
    double condition_number{1.0};
};

struct KeyframeSubmap {
    uint64_t keyframe_id{0};
    double timestamp_sec{0.0};
    math::SE3d T_world_keyframe{math::SE3d::Identity()};
    std::vector<LidarPointXYZIRT> local_points;  // Stored in keyframe-local frame for global map correction
    bool archived_to_disk{false};
    std::string disk_chunk_path{};
};

}  // namespace core
}  // namespace avscan
