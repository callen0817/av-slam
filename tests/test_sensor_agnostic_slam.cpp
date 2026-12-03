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

    std::printf("[PASS] Unified Sensor-Agnostic AV-SLAM Test (LiDAR+IMU+RTK, Depth-Only, Mono, Standalone LiDAR-2, Dual-LiDAR 3D Lock, Late-IMU Gravity, %zu profiles)\n",
                catalog.size());
    return 0;
}
