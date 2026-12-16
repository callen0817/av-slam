#pragma once

#include "avscan/backend/GicpVerifier.hpp"
#include "avscan/core/Types.hpp"
#include "avscan/sensors/GnssRtkReceiver.hpp"
#include "avscan/sensors/IDepthProvider.hpp"
#include "avscan/slam/AvSlamEngine.hpp"
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

namespace avscan {
namespace slam {

// Bitmask of active sensor channels automatically detected per frame
enum SensorChannelMask : uint32_t {
    SENSOR_NONE         = 0,
    SENSOR_LIDAR        = 1u << 0,
    SENSOR_DEPTH_CAMERA = 1u << 1,
    SENSOR_RGB_CAMERA   = 1u << 2,
    SENSOR_IMU          = 1u << 3,
    SENSOR_GNSS_RTK     = 1u << 4
};

// Additional LiDAR sensor input with extrinsic transform into the primary LiDAR/body frame
struct ExtrinsicLidarInput {
    std::string sensor_id;
    core::LidarFrame frame;
    math::SE3d T_primary_sensor{math::SE3d::Identity()};
    bool auto_calibrate_extrinsic{true};  // Automatically align to primary LiDAR via 3D GICP on overlap!
    double host_receive_time_sec{0.0};    // Host steady clock timestamp for staleness gating (avoids cross-sensor clock skew)
    math::SE3d T_sec_imu_lidar{math::SE3d::Identity()};
    bool has_sec_factory_calib{false};
    math::Vec3d sec_gravity_body{0.0, 0.0, 0.0};  // Optional mean accel vector from secondary LiDAR's own IMU
    bool has_sec_gravity{false};
};

struct LidarExtrinsicCalibStatus {
    bool locked{false};
    math::SE3d T_primary_sensor{math::SE3d::Identity()};
    double rmse_m{0.0};
    double overlap_ratio{0.0};
    size_t attempts{0};
    size_t consecutive_failures{0};
    size_t confirm_count{0};
    math::SE3d pending_T_primary_sensor{math::SE3d::Identity()};
};

// Additional RGB camera input with extrinsic transform relative to the primary LiDAR/body frame
struct ExtrinsicRgbInput {
    std::string sensor_id;
    core::RgbFrame frame;
    math::SE3d T_cam_lidar{math::SE3d::Identity()};
};

// Additional Depth camera input with extrinsic transform into the primary body frame (N-depth fusion)
struct ExtrinsicDepthInput {
    std::string sensor_id;
    sensors::DepthFrame frame;
    std::optional<core::RgbFrame> paired_rgb;
    math::SE3d T_primary_depth{math::SE3d::Identity()};
};

// Auxiliary standalone external IMU input (e.g. Inertial Sense uINS-3 / IMX-5) used to fine-tune
// orientation/gravity after online gyro-matched rotation alignment R_primary_ext (never assumes rigid mount!)
struct ExtrinsicImuInput {
    std::string sensor_id;
    std::string parent_rig_id{"primary"};
    std::vector<core::ImuMeasurement> samples;
};

struct ExternalImuAlignStatus {
    std::string sensor_id;
    std::string parent_rig_id{"primary"};
    math::SO3d R_primary_ext{};
    bool locked{false};
    double residual_deg{180.0};
    size_t sample_pairs{0};
    math::Mat3d cross_cov{math::Mat3d::Zero()};
};

// Optional platform-agnostic external 6-DoF VIO/odometry pose prior (e.g., hardware VIO module,
// VITURE Carina 6-DoF, or iOS ARKit sensor hub) already expressed in AV-SLAM FLU world/body frame.
// Strictly an optional sensor input: avslam_core remains 100% clean-room proprietary C++17.
struct ExternalPosePrior {
    math::SE3d T_world_body{math::SE3d::Identity()};
    double timestamp_sec{0.0};
    bool valid{false};
    bool high_confidence{false};
};

// Universal sensor-agnostic input bundle: populate ANY N sensors of ANY modality simultaneously
// (N LiDARs + N Depth Cameras + N RGB Cameras + Primary IMU + N External Fine-Tune IMUs + N GNSS/RTK receivers).
struct UniversalSensorBundle {
    uint64_t sequence_id{0};
    double timestamp_sec{0.0};
    double host_receive_time_sec{0.0};
    std::optional<core::LidarFrame> lidar_frame;
    std::vector<ExtrinsicLidarInput> extra_lidar_frames;
    std::optional<sensors::DepthFrame> depth_frame;
    std::vector<ExtrinsicDepthInput> extra_depth_frames;
    std::optional<core::RgbFrame> rgb_frame;
    std::vector<ExtrinsicRgbInput> extra_rgb_frames;
    std::vector<core::ImuMeasurement> imu_measurements;
    std::vector<ExtrinsicImuInput> extra_imu_frames;
    std::optional<sensors::GnssRtkMeasurement> gnss_fix;
    std::vector<sensors::GnssRtkMeasurement> extra_gnss_fixes;
    ExternalPosePrior external_vio_pose{};
    std::vector<core::LidarPointXYZIRT> auxiliary_sparse_points_body;

    uint32_t activeChannelMask() const {
        uint32_t m = SENSOR_NONE;
        bool has_extra_lidar = false;
        for (const auto& ex : extra_lidar_frames) {
            if (!ex.frame.points.empty()) { has_extra_lidar = true; break; }
        }
        bool has_extra_depth = false;
        for (const auto& ex : extra_depth_frames) {
            if (ex.frame.valid()) { has_extra_depth = true; break; }
        }
        bool has_extra_rgb = false;
        for (const auto& ex : extra_rgb_frames) {
            if (!ex.frame.gray_bytes.empty() || !ex.frame.rgb_bytes.empty()) { has_extra_rgb = true; break; }
        }
        bool has_extra_gnss = false;
        for (const auto& g : extra_gnss_fixes) {
            if (g.valid) { has_extra_gnss = true; break; }
        }
        if ((lidar_frame.has_value() && !lidar_frame->points.empty()) || has_extra_lidar) m |= SENSOR_LIDAR;
        if ((depth_frame.has_value() && depth_frame->valid()) || has_extra_depth)         m |= SENSOR_DEPTH_CAMERA;
        if ((rgb_frame.has_value() && !rgb_frame->gray_bytes.empty()) || has_extra_rgb)   m |= SENSOR_RGB_CAMERA;
        if (!imu_measurements.empty())                                                    m |= SENSOR_IMU;
        if ((gnss_fix.has_value() && gnss_fix->valid) || has_extra_gnss)                  m |= SENSOR_GNSS_RTK;
        return m;
    }
};

struct AgnosticSlamStatus {
    uint32_t active_channels{SENSOR_NONE};
    std::string mode_summary{"IDLE"};
    size_t active_lidar_count{0};
    size_t active_depth_count{0};
    size_t active_camera_count{0};
    size_t active_gnss_count{0};
    bool gnss_rtk_locked{false};
    sensors::GnssFixQuality latest_gnss_quality{sensors::GnssFixQuality::INVALID};
    size_t frames_processed{0};
    size_t depth_frames_fused{0};
    size_t monocular_frames_tracked{0};
    size_t gnss_factors_applied{0};
    size_t gnss_outliers_rejected{0};
    bool dual_antenna_heading_locked{false};
    double last_gnss_residual_m{0.0};
    size_t external_imus_locked{0};
};

// Single unified sensor-agnostic AV-SLAM engine:
// Replaces separate LIO, LIVO, Depth-SLAM, and Monocular SLAM pipelines with ONE
// proprietary estimator that adapts automatically to whatever sensors are connected.
class SensorAgnosticSlamEngine {
public:
    explicit SensorAgnosticSlamEngine(const AvSlamConfig& config = AvSlamConfig{});

    void setSensorRigConfig(const sensors::GenericSensorRigConfig& rig);
    void setExtrinsicCalibration(const core::ExtrinsicCalibrationProfile& profile);
    void setDepthProvider(std::shared_ptr<sensors::IDepthProvider> provider);
    void reset();

    // Process ANY combination of connected sensors through the unified AV-SLAM pipeline
    bool processUniversalBundle(const UniversalSensorBundle& bundle,
                                core::LidarFrame& out_body_frame,
                                core::LidarFrame& out_world_frame,
                                EstimatorMetrics& out_metrics);

    core::SlamState getCurrentState() const;
    std::vector<core::SlamState> getTrajectory() const;
    AgnosticSlamStatus getAgnosticStatus() const { return agnostic_status_; }
    std::unordered_map<std::string, LidarExtrinsicCalibStatus> getLidarExtrinsicStatuses() const {
        return lidar_extrinsic_calib_;
    }
    std::unordered_map<std::string, ExternalImuAlignStatus> getExternalImuStatuses() const {
        return external_imu_align_;
    }
    void resetLidarExtrinsicCalibration(const std::string& sensor_id = "");
    AvSlamEngine& coreEngine() { return core_engine_; }
    const AvSlamEngine& coreEngine() const { return core_engine_; }

    static std::string describeChannelMask(uint32_t mask);

private:
    struct MonoLandmark {
        uint64_t id{0};
        math::Vec3d pos_world{0.0, 0.0, 0.0};
        uint8_t r{200}, g{200}, b{200};
        int obs_count{1};
        int missed_count{0};
        double last_u{0.0};
        double last_v{0.0};
        bool active{true};
        std::array<float, 49> patch_7x7{};
        bool has_patch{false};
    };

    struct MonoKfObs {
        uint64_t lm_id{0};
        double u{0.0};
        double v{0.0};
    };

    struct MonoKeyframe {
        core::RgbFrame rgb;
        math::SE3d T_world_body{math::SE3d::Identity()};
        double timestamp_sec{0.0};
        std::vector<MonoKfObs> obs;
    };

    void runLocalBundleAdjustment(bool has_imu_scale);

    bool runMonocularDirectStep(const core::RgbFrame& rgb,
                                const std::vector<ExtrinsicRgbInput>& extra_rgbs,
                                const std::vector<core::ImuMeasurement>& imus,
                                const ExternalPosePrior& vio_prior,
                                const std::vector<core::LidarPointXYZIRT>& aux_sparse_body,
                                core::LidarFrame& out_body_frame,
                                core::LidarFrame& out_world_frame,
                                EstimatorMetrics& out_metrics);

    void fuseGnssRtkMeasurement(const sensors::GnssRtkMeasurement& fix);
    void fuseMultiGnssRtkMeasurements(const std::vector<const sensors::GnssRtkMeasurement*>& fixes);
    void updateExternalImuFineTuning(const std::vector<core::ImuMeasurement>& primary_imus,
                                     const std::vector<ExtrinsicImuInput>& extra_imus,
                                     double sweep_dt_sec);

    AvSlamEngine core_engine_;
    std::shared_ptr<sensors::IDepthProvider> depth_provider_;
    core::ExtrinsicCalibrationProfile cam_extrinsics_{};
    AgnosticSlamStatus agnostic_status_{};

    // Proprietary Clean-Room Monocular & Multi-Camera 360 Landmark-Map VIO / PnP SLAM state
    bool has_prev_mono_frame_{false};
    core::RgbFrame prev_mono_frame_{};
    std::unordered_map<std::string, std::pair<core::RgbFrame, math::SE3d>> prev_extra_mono_kfs_;
    bool has_mono_anchor_kf_{false};
    core::RgbFrame mono_anchor_kf_rgb_{};
    math::SE3d mono_anchor_kf_pose_{math::SE3d::Identity()};
    bool mono_map_initialized_{false};
    bool mono_imu_gravity_aligned_{false};
    math::Vec3d mono_gyro_bias_{0.0, 0.0, 0.0};
    size_t mono_gyro_bias_samples_{0};
    uint64_t mono_next_landmark_id_{1};
    std::vector<MonoLandmark> mono_landmarks_;
    std::vector<MonoKeyframe> mono_keyframes_;
    math::Vec3d mono_vel_world_{0.0, 0.0, 0.0};
    core::SlamState mono_state_{};
    math::SE3d last_mono_kf_pose_{math::SE3d::Identity()};
    bool has_mono_kf_{false};
    std::vector<core::SlamState> mono_trajectory_;
    bool using_mono_fallback_{false};

    // External VIO pose prior tracking (platform-agnostic relative delta fusion)
    bool has_prev_ext_vio_{false};
    math::SE3d prev_ext_vio_pose_{math::SE3d::Identity()};

    // Optical-flow rotation prior & RGB-D metric PnP state for narrow-FOV depth cameras (336L / Apple LiDAR)
    bool has_prev_depth_rgb_{false};
    core::RgbFrame prev_depth_rgb_{};
    double last_depth_rgb_ts_{0.0};
    bool has_prev_rgbd_{false};
    core::RgbFrame prev_rgbd_rgb_{};
    sensors::DepthFrame prev_rgbd_depth_{};

    // Geodetic ENU per-receiver anchor offsets (auto-compensates lever arms between uINS-3 & IMX-5!)
    bool has_gnss_anchor_{false};
    math::Vec3d gnss_world_offset_m_{0.0, 0.0, 0.0};
    std::unordered_map<std::string, math::Vec3d> gnss_source_offsets_;
    bool has_dual_heading_anchor_{false};
    double dual_heading_yaw_offset_rad_{0.0};

    // Real-time LiDAR-to-LiDAR automatic GICP extrinsic calibrator
    backend::GicpVerifier multi_lidar_gicp_;
    std::unordered_map<std::string, LidarExtrinsicCalibStatus> lidar_extrinsic_calib_;

    // Online gyro-matched 3-DOF rotation alignment for standalone external IMUs (uINS-3 / IMX-5)
    std::unordered_map<std::string, ExternalImuAlignStatus> external_imu_align_;
    std::unordered_map<std::string, std::vector<std::pair<math::Vec3d, math::Vec3d>>> external_imu_vec_pairs_;
};

}  // namespace slam
}  // namespace avscan
