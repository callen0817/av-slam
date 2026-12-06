#include "avscan/sensors/GnssRtkReceiver.hpp"
#include "avscan/sensors/UniversalRigPresets.hpp"
#include "avscan/slam/SensorAgnosticSlamEngine.hpp"
#include <cmath>
#include <cstdio>

#define CHECK(cond) do { if (!(cond)) { std::fprintf(stderr, "CHECK FAILED at line %d: %s\n", __LINE__, #cond); return 1; } } while (0)

using namespace avscan;

static core::LidarFrame makeRoomSweep(uint64_t fid, double t0) {
    core::LidarFrame f;
    f.frame_id = fid;
    f.timestamp_start_sec = t0;
    f.timestamp_end_sec = t0 + 0.10;
    for (int u = -8; u <= 8; ++u) {
        for (int v = -8; v <= 8; ++v) {
            core::LidarPointXYZIRT p1;
            p1.x = 2.0 + u * 0.1; p1.y = v * 0.1; p1.z = -1.0; p1.timestamp_sec = t0 + 0.02; p1.range_m = 2.5f;
            f.points.push_back(p1);
            core::LidarPointXYZIRT p2;
            p2.x = 4.0; p2.y = u * 0.1; p2.z = v * 0.1; p2.timestamp_sec = t0 + 0.05; p2.range_m = 4.0f;
            f.points.push_back(p2);
            core::LidarPointXYZIRT p3;
            p3.x = 2.0 + u * 0.1; p3.y = 3.0; p3.z = v * 0.1; p3.timestamp_sec = t0 + 0.08; p3.range_m = 3.5f;
            f.points.push_back(p3);
        }
    }
    return f;
}

int main() {
    auto catalog = sensors::UniversalRigCatalog::allProfiles();
    CHECK(catalog.size() >= 8);

    // 1. Test NMEA-0183 RTK-Fixed GGA parsing & WGS-84 -> Local ENU projection
    sensors::GnssRtkProcessor gnss;
    sensors::GnssRtkMeasurement fix0, fix1;
    CHECK(gnss.parseNmeaGga("$GNGGA,123519,4045.0000,N,07359.0000,W,4,18,0.7,12.5,M,0.0,M,1.0,0000*00", 1.0, fix0));
    CHECK(fix0.fix_quality == sensors::GnssFixQuality::RTK_FIXED);
    CHECK(fix0.horizontal_sigma_m < 0.05);
    CHECK(fix0.enu_position_m.norm() < 1e-6);

    CHECK(gnss.parseNmeaGga("$GNGGA,123520,4045.0010,N,07359.0000,W,4,18,0.7,12.7,M,0.0,M,1.0,0000*00", 2.0, fix1));
    CHECK(fix1.enu_position_m.y > 1.5 && fix1.enu_position_m.y < 2.2); // ~0.001 arcmin North ~= 1.85 m
    CHECK(std::abs(fix1.enu_position_m.z - 0.2) < 1e-3);

    // 2. Mode A: LiDAR + IMU + RTK-GPS in unified SensorAgnosticSlamEngine
    {
        slam::SensorAgnosticSlamEngine engine;
        for (int i = 0; i < 4; ++i) {
            slam::UniversalSensorBundle b;
            b.sequence_id = static_cast<uint64_t>(i + 1);
            b.timestamp_sec = i * 0.1;
            b.lidar_frame = makeRoomSweep(b.sequence_id, b.timestamp_sec);
            for (int k = 0; k < 20; ++k) {
                core::ImuMeasurement m;
                m.timestamp_sec = b.timestamp_sec + k * 0.005;
                m.accel_mps2 = {0.0, 0.0, 9.80665};
                b.imu_measurements.push_back(m);
            }
            if (i == 3) b.gnss_fix = fix0;
            core::LidarFrame body, world;
            slam::EstimatorMetrics met;
            CHECK(engine.processUniversalBundle(b, body, world, met));
        }
        CHECK(engine.getAgnosticStatus().gnss_factors_applied == 1);
        CHECK(engine.getAgnosticStatus().gnss_rtk_locked);
    }

    // 3. Mode B: Depth-Camera-Only (e.g., Orbbec Gemini 336L Standalone, no LiDAR)
    {
        slam::SensorAgnosticSlamEngine engine;
        sensors::DepthFrame df;
        df.width = 80; df.height = 60;
        df.timestamp_sec = 0.1;
        df.units = sensors::DepthUnits::METERS;
        df.is_metric_anchored = true;
        df.intrinsics = {80, 60, 60.0, 60.0, 40.0, 30.0, {0,0,0,0,0}};
        df.depth_data.assign(80 * 60, 2.5f);
        df.confidence_data.assign(80 * 60, 0.95f);

        slam::UniversalSensorBundle b;
        b.sequence_id = 1;
        b.timestamp_sec = 0.1;
        b.depth_frame = df;
        core::LidarFrame body, world;
        slam::EstimatorMetrics met;
        CHECK(engine.processUniversalBundle(b, body, world, met));
        CHECK(engine.getAgnosticStatus().depth_frames_fused == 1);
        CHECK(!world.points.empty());
    }

    // 4. Mode C: Monocular-Camera-Only (no LiDAR, no Depth)
    {
        slam::SensorAgnosticSlamEngine engine;
        for (int i = 0; i < 3; ++i) {
            core::RgbFrame rgb;
            rgb.frame_id = static_cast<uint64_t>(i + 1);
            rgb.timestamp_sec = i * 0.05;
            rgb.intrinsics = {64, 48, 50.0, 50.0, 32.0, 24.0, {0,0,0,0,0}};
            rgb.gray_bytes.resize(64 * 48, 0);
            rgb.rgb_bytes.resize(64 * 48 * 3, 0);
            for (int y = 0; y < 48; ++y) {
                for (int x = 0; x < 64; ++x) {
                    uint8_t val = (((x + i) / 8 + y / 8) % 2 == 0) ? 200 : 40;
                    rgb.gray_bytes[static_cast<size_t>(y * 64 + x)] = val;
                    rgb.rgb_bytes[static_cast<size_t>((y * 64 + x) * 3 + 0)] = val;
                    rgb.rgb_bytes[static_cast<size_t>((y * 64 + x) * 3 + 1)] = val;
                    rgb.rgb_bytes[static_cast<size_t>((y * 64 + x) * 3 + 2)] = val;
                }
            }
            slam::UniversalSensorBundle b;
            b.sequence_id = rgb.frame_id;
            b.timestamp_sec = rgb.timestamp_sec;
            b.rgb_frame = rgb;
            core::LidarFrame body, world;
            slam::EstimatorMetrics met;
            CHECK(engine.processUniversalBundle(b, body, world, met));
        }
        CHECK(engine.getAgnosticStatus().monocular_frames_tracked == 3);
    }

    // 5. Mode D: Standalone Secondary LiDAR (#2) WITHOUT Primary LiDAR (#1)
    {
        slam::SensorAgnosticSlamEngine engine;
        for (int i = 0; i < 4; ++i) {
            slam::UniversalSensorBundle b;
            b.sequence_id = static_cast<uint64_t>(i + 1);
            b.timestamp_sec = i * 0.1;
            b.host_receive_time_sec = 100.0 + i * 0.1;
            // Intentionally leave b.lidar_frame empty! Only lidar_2 is enabled.
            slam::ExtrinsicLidarInput sec;
            sec.sensor_id = "lidar_2";
            sec.frame = makeRoomSweep(b.sequence_id, b.timestamp_sec);
            sec.host_receive_time_sec = b.host_receive_time_sec;
            sec.auto_calibrate_extrinsic = true;
            b.extra_lidar_frames.push_back(sec);
            for (int k = 0; k < 20; ++k) {
                core::ImuMeasurement m;
                m.timestamp_sec = b.timestamp_sec + k * 0.005;
                m.accel_mps2 = {0.0, 0.0, 9.80665};
                b.imu_measurements.push_back(m);
            }
            core::LidarFrame body, world;
            slam::EstimatorMetrics met;
            CHECK(engine.processUniversalBundle(b, body, world, met));
            CHECK(!world.points.empty());
        }
        CHECK(engine.getAgnosticStatus().frames_processed == 4);
        CHECK(engine.getCurrentState().T_world_body.t.norm() < 0.05);
    }

    // 6. Mode E: Dual-LiDAR with 45-deg pitched + 90-deg rolled Secondary Airy & gravity-assisted 3D lock
    {
        slam::SensorAgnosticSlamEngine engine;
        const math::SO3d R_true_body_sec =
            math::SO3d::exp(math::Vec3d(0.0, 0.0, 60.0 * math::kDegToRad)) *
            math::SO3d::exp(math::Vec3d(0.0, 45.0 * math::kDegToRad, 0.0)) *
            math::SO3d::exp(math::Vec3d(90.0 * math::kDegToRad, 0.0, 0.0));
        const math::SE3d T_true_body_sec(R_true_body_sec, math::Vec3d(0.15, -0.10, 0.05));
        const math::SE3d T_sec_from_body = T_true_body_sec.inverse();

        for (int i = 0; i < 6; ++i) {
            slam::UniversalSensorBundle b;
            b.sequence_id = static_cast<uint64_t>(i + 1);
            b.timestamp_sec = i * 0.1;
            b.host_receive_time_sec = 200.0 + i * 0.1;
            b.lidar_frame = makeRoomSweep(b.sequence_id, b.timestamp_sec);
            for (int k = 0; k < 20; ++k) {
                core::ImuMeasurement m;
                m.timestamp_sec = b.timestamp_sec + k * 0.005;
                m.accel_mps2 = {0.0, 0.0, 9.80665};
                b.imu_measurements.push_back(m);
            }

            // Generate secondary sweep in secondary's rotated & offset sensor frame with a different internal clock!
            core::LidarFrame prim_raw = makeRoomSweep(b.sequence_id, b.timestamp_sec);
            const auto& rig = engine.coreEngine().sensorRigConfig();
            slam::ExtrinsicLidarInput sec;
            sec.sensor_id = "lidar_2";
            sec.frame.frame_id = b.sequence_id;
            sec.frame.timestamp_start_sec = 9999.0 + i * 0.1;  // Intentionally unsynchronized hardware clock!
            sec.frame.timestamp_end_sec = 9999.1 + i * 0.1;
            sec.host_receive_time_sec = b.host_receive_time_sec + 0.02;
            sec.auto_calibrate_extrinsic = true;
            sec.has_sec_gravity = true;
            sec.sec_gravity_body = T_sec_from_body.so3 * math::Vec3d(0.0, 0.0, 9.80665);
            for (const auto& pt : prim_raw.points) {
                const math::Vec3d p_body = rig.T_imu_lidar.transform(math::Vec3d(pt.x, pt.y, pt.z));
                const math::Vec3d p_sec = T_sec_from_body.transform(p_body);
                core::LidarPointXYZIRT sp = pt;
                sp.x = p_sec.x; sp.y = p_sec.y; sp.z = p_sec.z;
                sp.timestamp_sec = sec.frame.timestamp_start_sec + 0.05;
                sp.range_m = static_cast<float>(p_sec.norm());
                sec.frame.points.push_back(sp);
            }
            b.extra_lidar_frames.push_back(sec);

            core::LidarFrame body, world;
            slam::EstimatorMetrics met;
            CHECK(engine.processUniversalBundle(b, body, world, met));
        }
        auto cal_map = engine.getLidarExtrinsicStatuses();
        CHECK(cal_map.count("lidar_2") == 1);
        CHECK(cal_map["lidar_2"].locked);
        CHECK(cal_map["lidar_2"].rmse_m < 0.03);
        const math::SE3d err = T_true_body_sec.inverse() * cal_map["lidar_2"].T_primary_sensor;
        CHECK(err.so3.log().norm() * math::kRadToDeg < 3.0);
        CHECK(err.t.norm() < 0.06);
        CHECK(engine.getCurrentState().T_world_body.t.norm() < 0.05);
    }

    // 7. Regression: Late IMU arrival on Sweep 1 after IMU-empty Sweep 0 on a 35-deg tilted rig must level gravity!
    {
        slam::AvSlamEngine engine;
        const math::SO3d R_tilt = math::SO3d::exp(math::Vec3d(0.0, 35.0 * math::kDegToRad, 0.0));
        const math::Vec3d g_tilted_body = R_tilt.inverse() * math::Vec3d(0.0, 0.0, 9.80665);
        for (int i = 0; i < 4; ++i) {
            sync::SyncBundle b;
            b.lidar_frame = makeRoomSweep(static_cast<uint64_t>(i + 1), i * 0.1);
            if (i >= 1) {
                for (int k = 0; k < 25; ++k) {
                    core::ImuMeasurement m;
                    m.timestamp_sec = i * 0.1 + k * 0.004;
                    m.accel_mps2 = g_tilted_body;
                    b.imu_measurements.push_back(m);
                }
            }
            core::LidarFrame body, world;
            slam::EstimatorMetrics met;
            CHECK(engine.processBundle(b, body, world, met));
        }
        // World up mapped into body should now align with tilted gravity (~35 deg from body Z), NOT Identity 0 deg!
        const math::Vec3d world_z_in_body = engine.getCurrentState().T_world_body.so3.inverse() * math::Vec3d(0.0, 0.0, 1.0);
        const double align_err_deg = std::acos(std::clamp(world_z_in_body.dot(g_tilted_body.normalized()), -1.0, 1.0)) * math::kRadToDeg;
        CHECK(align_err_deg < 3.0);
    }

    // 8. Clean-Room Monocular Landmark-Map PnP SLAM: Pure-Rotation Guard + Epipolar Bootstrap + 6-DOF Huber-PnP
    {
        auto renderWallView = [](const math::SE3d& T_wb, uint64_t fid, double ts) {
            core::RgbFrame rgb;
            const int W = 240, H = 180;
            const double fx = 180.0, fy = 180.0, cx = 120.0, cy = 90.0;
            rgb.frame_id = fid;
            rgb.timestamp_sec = ts;
            rgb.intrinsics = {W, H, fx, fy, cx, cy, {0,0,0,0,0}};
            rgb.gray_bytes.assign(static_cast<size_t>(W * H), 30);
            rgb.rgb_bytes.assign(static_cast<size_t>(W * H * 3), 30);
            const math::SE3d T_bw = T_wb.inverse();
            // Project a rich 3D textured checkerboard wall at X = 2.4 m (Y in [-2.2, 2.2], Z in [-1.5, 1.5])
            for (int v = 0; v < H; ++v) {
                for (int u = 0; u < W; ++u) {
                    const math::Vec3d ray_b(1.0, -(u - cx) / fx, -(v - cy) / fy);
                    const math::Vec3d ray_w = T_wb.so3 * ray_b;
                    if (ray_w.x > 0.05) {
                        const double s = (2.4 - T_wb.t.x) / ray_w.x;
                        if (s > 0.2) {
                            const math::Vec3d pw = T_wb.t + ray_w * s;
                            const int cy_idx = static_cast<int>(std::floor((pw.y + 4.0) / 0.28));
                            const int cz_idx = static_cast<int>(std::floor((pw.z + 4.0) / 0.28));
                            // Non-repeating per-tile hash texture (realistic wall features, no periodic aliasing)
                            const uint32_t h_tile = static_cast<uint32_t>(cy_idx * 73856093 ^ cz_idx * 19349663);
                            const uint8_t base_lum = static_cast<uint8_t>(45 + (h_tile % 165));
                            const double fy_loc = std::fmod(pw.y + 4.0, 0.28) / 0.28;
                            const double fz_loc = std::fmod(pw.z + 4.0, 0.28) / 0.28;
                            const bool dot = (std::abs(fy_loc - 0.5) < 0.18 && std::abs(fz_loc - 0.5) < 0.18);
                            const uint8_t lum = dot ? static_cast<uint8_t>(255 - base_lum) : base_lum;
                            const size_t pix = static_cast<size_t>(v * W + u);
                            rgb.gray_bytes[pix] = lum;
                            rgb.rgb_bytes[pix * 3 + 0] = lum;
                            rgb.rgb_bytes[pix * 3 + 1] = static_cast<uint8_t>(std::min(255, lum + 10));
                            rgb.rgb_bytes[pix * 3 + 2] = static_cast<uint8_t>(std::max(0, static_cast<int>(lum) - 10));
                        }
                    }
                }
            }
            (void)T_bw;
            return rgb;
        };

        slam::SensorAgnosticSlamEngine engine;
        // Phase A: Pure in-place rotation (0 translation) -> must NOT hallucinate bogus 3D points!
        for (int i = 0; i < 4; ++i) {
            const double yaw = i * 0.03; // ~1.7 deg/step
            math::SE3d T_gt(math::SO3d::exp(math::Vec3d(0.0, 0.0, yaw)), math::Vec3d(0.0, 0.0, 0.0));
            slam::UniversalSensorBundle b;
            b.sequence_id = static_cast<uint64_t>(i + 1);
            b.timestamp_sec = i * 0.05;
            b.rgb_frame = renderWallView(T_gt, b.sequence_id, b.timestamp_sec);
            core::ImuMeasurement m;
            m.timestamp_sec = b.timestamp_sec;
            m.gyro_rads = {0.0, 0.0, (i == 0) ? 0.0 : 0.6};
            m.accel_mps2 = {0.0, 0.0, 9.80665};
            b.imu_measurements.push_back(m);
            core::LidarFrame body, world;
            slam::EstimatorMetrics met;
            CHECK(engine.processUniversalBundle(b, body, world, met));
            CHECK(world.points.empty()); // Pure-Rotation Guard active!
        }
        CHECK(engine.getCurrentState().T_world_body.t.norm() < 0.05);

        // Phase B: Translate sideways along +Y (0 -> 0.60m) to trigger Epipolar Bootstrap + 6-DOF PnP tracking
        size_t total_mono_pts = 0;
        for (int i = 0; i < 12; ++i) {
            const double y = i * 0.055;
            math::SE3d T_gt(math::SO3d::exp(math::Vec3d(0.0, 0.0, 0.09)), math::Vec3d(0.0, y, 0.0));
            slam::UniversalSensorBundle b;
            b.sequence_id = static_cast<uint64_t>(10 + i);
            b.timestamp_sec = 0.25 + i * 0.05;
            b.rgb_frame = renderWallView(T_gt, b.sequence_id, b.timestamp_sec);
            core::ImuMeasurement m;
            m.timestamp_sec = b.timestamp_sec;
            m.gyro_rads = {0.0, 0.0, 0.0};
            m.accel_mps2 = {0.0, 0.0, 9.80665};
            b.imu_measurements.push_back(m);
            core::LidarFrame body, world;
            slam::EstimatorMetrics met;
            CHECK(engine.processUniversalBundle(b, body, world, met));
            total_mono_pts += world.points.size();
        }
        CHECK(total_mono_pts >= 20);
        CHECK(engine.getAgnosticStatus().mode_summary == "Monocular PnP AV-SLAM");
        // Verify estimated trajectory moved smoothly along +Y (scale-normalized ~0.55m) with minimal X/Z drift
        const math::Vec3d final_t = engine.getCurrentState().T_world_body.t;
        CHECK(final_t.y > 0.35 && final_t.y < 0.85);
        CHECK(std::abs(final_t.x) < 0.15);
        CHECK(std::abs(final_t.z) < 0.15);
    }

    // 9. VIO-Guided Apple Native LiDAR Depth (iPhone 14 Pro) + Edge-Filter & Non-LiDAR VIO (iPad Air 4)
    {
        // 9A: Verify 8% depth-discontinuity flying-pixel filter removes edge bleed between 1.2m box & 3.5m wall
        sensors::DepthFrame df;
        df.width = 40; df.height = 30;
        df.timestamp_sec = 0.1;
        df.provider_type = sensors::DepthProviderType::APPLE_NATIVE_LIDAR;
        df.units = sensors::DepthUnits::METERS;
        df.is_metric_anchored = true;
        df.intrinsics = {40, 30, 30.0, 30.0, 20.0, 15.0, {0,0,0,0,0}};
        df.depth_data.assign(40 * 30, 3.5f);
        df.confidence_data.assign(40 * 30, 1.0f);
        for (int y = 8; y < 22; ++y)
            for (int x = 10; x < 24; ++x)
                df.depth_data[static_cast<size_t>(y * 40 + x)] = 1.2f;

        auto filtered = sensors::LidarAnchoredDepthAligner::backProjectToPointCloud(df, std::nullopt, 1, 0.25f, 4.8f, 0.55f);
        // Boundary pixels around the 1.2m/3.5m jump must be filtered out (< total 1200 pixels)
        CHECK(filtered.size() > 800 && filtered.size() < 1140);

        // 9B: Non-LiDAR iPad Air 4 VIO + RGB + sparse architectural plane points tracks exact metric VIO trajectory
        slam::SensorAgnosticSlamEngine air4_engine;
        size_t air4_pts = 0;
        for (int i = 0; i < 6; ++i) {
            slam::UniversalSensorBundle b;
            b.sequence_id = static_cast<uint64_t>(i + 1);
            b.timestamp_sec = i * 0.1;
            core::RgbFrame rgb;
            rgb.frame_id = b.sequence_id;
            rgb.timestamp_sec = b.timestamp_sec;
            rgb.intrinsics = {80, 60, 60.0, 60.0, 40.0, 30.0, {0,0,0,0,0}};
            rgb.gray_bytes.assign(80 * 60, 128);
            rgb.rgb_bytes.assign(80 * 60 * 3, 128);
            b.rgb_frame = rgb;
            b.external_vio_pose.valid = true;
            b.external_vio_pose.high_confidence = true;
            b.external_vio_pose.timestamp_sec = b.timestamp_sec;
            b.external_vio_pose.T_world_body = math::SE3d(math::SO3d(), math::Vec3d(i * 0.15, 0.0, 0.0));
            for (int k = 0; k < 20; ++k) {
                core::LidarPointXYZIRT sp;
                sp.x = 2.0; sp.y = -0.5 + k * 0.05; sp.z = -0.3; sp.range_m = 2.0f;
                b.auxiliary_sparse_points_body.push_back(sp);
            }
            core::LidarFrame body, world;
            slam::EstimatorMetrics met;
            CHECK(air4_engine.processUniversalBundle(b, body, world, met));
            air4_pts += world.points.size();
        }
        CHECK(air4_pts >= 100);
        CHECK(air4_engine.getAgnosticStatus().mode_summary == "VIO + Multi-View AV-SLAM");
        CHECK((air4_engine.getCurrentState().T_world_body.t - math::Vec3d(0.75, 0.0, 0.0)).norm() < 0.01);
    }

    // 10. Multi-RTK Inverse-Variance Fusion + Multipath Outlier Rejection + Dual-Antenna $GPHDT + Ethernet Parser
    {
        // 10A: Verify clean-room NetworkInertialSenseReceiver ASCII parser ($PIMU NED->FLU, $GNGGA, $GPHDT)
        sensors::NetworkInertialSenseReceiver rx;
        int parsed_imu = 0;
        int parsed_gga = 0;
        int parsed_hdt = 0;
        core::ImuMeasurement last_imu{};
        double parsed_hdt_deg = -1.0;
        rx.setCallbacks(
            [&](const core::ImuMeasurement& m) {
                last_imu = m;
                parsed_imu++;
            },
            [&](const std::string&) {
                parsed_gga++;
            },
            [&](double h_deg) {
                parsed_hdt_deg = h_deg;
                parsed_hdt++;
            });
        rx.processAsciiLine("$PIMU,10.500,0.10,-0.20,0.30,0.50,-0.25,-9.81*00", 1.0);
        rx.processAsciiLine("$GPHDT,137.45,T*00", 1.0);
        rx.processAsciiLine("$GNGGA,123519.00,3746.4940,N,12225.1640,W,4,14,0.6,12.40,M,-29.5,M,1.0,0000*00", 1.0);
        CHECK(parsed_imu == 1);
        CHECK(parsed_gga == 1);
        CHECK(parsed_hdt == 1);
        // NED -> FLU: +X=+N, +Y=-E, +Z=-D
        CHECK(std::abs(last_imu.gyro_rads.x - 0.10) < 1e-6);
        CHECK(std::abs(last_imu.gyro_rads.y - 0.20) < 1e-6);
        CHECK(std::abs(last_imu.gyro_rads.z - (-0.30)) < 1e-6);
        CHECK(std::abs(last_imu.accel_mps2.z - 9.81) < 1e-6);
        CHECK(std::abs(parsed_hdt_deg - 137.45) < 1e-4);

        // 10B: Fuse uINS-3 Dual RTK (2cm) + IMX-5 Dual RTK (2cm at 0.30m lever-arm) + multipath-spiked 3rd receiver (+4.5m)
        slam::SensorAgnosticSlamEngine rtk_engine;
        {
            auto rig = sensors::GenericSensorRigConfig::presetRoboSenseAiry();
            rig.T_imu_lidar = math::SE3d::Identity();
            rtk_engine.setSensorRigConfig(rig);
        }
        for (int i = 0; i < 10; ++i) {
            const double t_sec = i * 0.10;
            const double x_gt = i * 0.05;
            slam::UniversalSensorBundle b;
            b.sequence_id = static_cast<uint64_t>(i + 1);
            b.timestamp_sec = t_sec;
            core::LidarFrame lf = makeRoomSweep(b.sequence_id, t_sec);
            for (auto& pt : lf.points) {
                pt.x -= x_gt;
            }
            b.lidar_frame = lf;
            for (int k = 0; k < 20; ++k) {
                core::ImuMeasurement m;
                m.timestamp_sec = t_sec + k * 0.005;
                m.gyro_rads = {0.0, 0.0, 0.0};
                m.accel_mps2 = {0.0, 0.0, 9.80665};
                b.imu_measurements.push_back(m);
            }

            // Receiver 1: uINS-3 Dual RTK Fixed + Dual-Antenna HDT heading
            sensors::GnssRtkMeasurement g1;
            g1.timestamp_sec = t_sec;
            g1.source_id = "uins3_rtk";
            g1.parent_rig_id = "primary";
            g1.enu_position_m = {x_gt, 0.0, 0.0};
            g1.horizontal_sigma_m = 0.02;
            g1.vertical_sigma_m = 0.04;
            g1.fix_quality = sensors::GnssFixQuality::RTK_FIXED;
            g1.has_dual_antenna_heading = true;
            g1.heading_deg = 90.0;
            g1.heading_sigma_deg = 0.5;
            g1.valid = true;
            b.gnss_fix = g1;

            // Receiver 2: IMX-5 Dual RTK Fixed mounted 30 cm left (+0.30m Y lever-arm)
            sensors::GnssRtkMeasurement g2 = g1;
            g2.source_id = "imx5_rtk";
            g2.parent_rig_id = "lidar_2";
            g2.enu_position_m = {x_gt, 0.30, 0.05};
            g2.horizontal_sigma_m = 0.025;
            b.extra_gnss_fixes.push_back(g2);

            // Receiver 3: Degraded multipath GPS receiver jumping +4.5m on sweep >= 2 -> MUST be rejected!
            sensors::GnssRtkMeasurement g3;
            g3.timestamp_sec = t_sec;
            g3.source_id = "multipath_gps";
            g3.enu_position_m = {x_gt + (i >= 2 ? 4.5 : 0.0), (i >= 2 ? -3.0 : 0.0), 0.0};
            g3.horizontal_sigma_m = 0.25;
            g3.vertical_sigma_m = 0.50;
            g3.fix_quality = sensors::GnssFixQuality::DGPS;
            g3.valid = true;
            b.extra_gnss_fixes.push_back(g3);

            core::LidarFrame body, world;
            slam::EstimatorMetrics met;
            CHECK(rtk_engine.processUniversalBundle(b, body, world, met));
        }
        const auto rtk_st = rtk_engine.getAgnosticStatus();
        CHECK(rtk_st.gnss_rtk_locked);
        CHECK(rtk_st.dual_antenna_heading_locked);
        CHECK(rtk_st.gnss_outliers_rejected >= 8);
        CHECK(rtk_st.active_gnss_count == 3);
        const double pos_err = (rtk_engine.getCurrentState().T_world_body.t - math::Vec3d(0.45, 0.0, 0.0)).norm();
        CHECK(pos_err < 0.06);
    }

    // 11. Online Gyro-Matched External IMU Auto-Alignment (R_primary_ext via Horn 4x4 Jacobi)
    {
        slam::SensorAgnosticSlamEngine imu_engine;
        // Arbitrary unknown 3D mounting rotation of standalone IMX-5 relative to Primary Airy IMU
        const math::SO3d R_true_prim_ext =
            math::SO3d::exp(math::Vec3d(0.0, 0.0, 115.0 * math::kDegToRad)) *
            math::SO3d::exp(math::Vec3d(0.0, -22.0 * math::kDegToRad, 0.0)) *
            math::SO3d::exp(math::Vec3d(35.0 * math::kDegToRad, 0.0, 0.0));
        const math::SO3d R_ext_prim = R_true_prim_ext.inverse();

        for (int i = 0; i < 20; ++i) {
            const double t_sec = i * 0.10;
            // Excite all 3 angular velocity axes smoothly (roll, pitch, yaw) so R_primary_ext is fully observable!
            const math::Vec3d w_prim(
                0.35 * std::sin(i * 0.45),
                0.30 * std::cos(i * 0.35),
                0.40 * std::sin(i * 0.25 + 0.5));
            const math::Vec3d a_prim(0.0, 0.0, 9.80665);

            slam::UniversalSensorBundle b;
            b.sequence_id = static_cast<uint64_t>(i + 1);
            b.timestamp_sec = t_sec;
            b.lidar_frame = makeRoomSweep(b.sequence_id, t_sec);

            slam::ExtrinsicImuInput ext_imu;
            ext_imu.sensor_id = "imx5_imu";
            ext_imu.parent_rig_id = "lidar_2";
            for (int k = 0; k < 20; ++k) {
                core::ImuMeasurement mp;
                mp.timestamp_sec = t_sec + k * 0.005;
                mp.gyro_rads = w_prim;
                mp.accel_mps2 = a_prim;
                b.imu_measurements.push_back(mp);

                core::ImuMeasurement me;
                me.timestamp_sec = mp.timestamp_sec;
                me.gyro_rads = R_ext_prim * w_prim;
                me.accel_mps2 = R_ext_prim * a_prim;
                ext_imu.samples.push_back(me);
            }
            b.extra_imu_frames.push_back(std::move(ext_imu));

            core::LidarFrame body, world;
            slam::EstimatorMetrics met;
            CHECK(imu_engine.processUniversalBundle(b, body, world, met));
        }

        const auto ext_statuses = imu_engine.getExternalImuStatuses();
        auto it = ext_statuses.find("imx5_imu");
        CHECK(it != ext_statuses.end());
        CHECK(it->second.locked);
        CHECK(it->second.residual_deg < 1.0);
        const double rot_err_deg =
            (R_true_prim_ext.inverse() * it->second.R_primary_ext).log().norm() * math::kRadToDeg;
        CHECK(rot_err_deg < 1.5);
        CHECK(imu_engine.getAgnosticStatus().external_imus_locked >= 1);
    }

    std::printf("[PASS] Unified Sensor-Agnostic AV-SLAM Test (LiDAR+IMU+RTK, Multi-RTK+Multipath+HDT, Gyro External-IMU Sync, Depth-Only, Mono PnP, VIO-Depth, Standalone LiDAR-2, Dual-LiDAR 3D Lock, %zu profiles)\n",
                catalog.size());
    return 0;
}
